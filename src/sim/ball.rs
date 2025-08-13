//! Ball physics implementation using Rapier3D.
//!
//! This module provides the Ball struct that manages the physics simulation
//! of the ball entity in Rocket League, ported from the C++ implementation
//! to use Rapier3D instead of Bullet Physics.

use crate::math::Vec3;
use crate::rl_const;
use crate::sim::{BallState, GameMode};
use crate::sim::mutator_config::MutatorConfig;
use rapier3d::prelude::*;
use nalgebra::{Isometry3, Vector3, Quaternion, UnitQuaternion};

/// A physics-simulated ball entity in the RocketSim arena.
///
/// The Ball manages its own collision shape, rigid body, and state synchronization
/// with the Rapier3D physics world. It supports different collision shapes for
/// different game modes (sphere for Soccar/Hoops, puck for Snowday).
pub struct Ball {
    /// Internal state of the ball (position, velocity, game mode specific data)
    internal_state: BallState,
    
    /// Handle to the rigid body in the Rapier physics world
    rigid_body_handle: RigidBodyHandle,
    
    /// Handle to the collider in the Rapier physics world
    collider_handle: ColliderHandle,
    
    /// Cached velocity impulse to apply after physics step
    velocity_impulse_cache: Vec3,
    
    /// Whether ground stick is currently applied
    ground_stick_applied: bool,
}

impl Ball {
    /// Creates a new Ball instance for the specified game mode.
    ///
    /// This function sets up the appropriate collision shape and physics properties
    /// based on the game mode and mutator configuration.
    pub fn new(
        game_mode: GameMode,
        mutator_config: &MutatorConfig,
        rigid_body_set: &mut RigidBodySet,
        collider_set: &mut ColliderSet,
    ) -> Self {
        let mut ball_state = BallState::for_game_mode(game_mode);
        ball_state.phys_state.pos.z = mutator_config.ball_radius;
        
        // Create the collision shape based on game mode
        let collider = Self::create_collision_shape(game_mode, mutator_config);
        
        // Create the rigid body
        let rigid_body = RigidBodyBuilder::dynamic()
            .translation(vector![
                ball_state.phys_state.pos.x,
                ball_state.phys_state.pos.y,
                ball_state.phys_state.pos.z
            ])
            .linear_damping(mutator_config.ball_drag)
            .angular_damping(0.0) // Ball should maintain angular velocity
            .ccd_enabled(true) // Enable continuous collision detection for fast-moving ball
            .build();
        
        let rigid_body_handle = rigid_body_set.insert(rigid_body);
        let collider_handle = collider_set.insert_with_parent(collider, rigid_body_handle, rigid_body_set);
        
        Self {
            internal_state: ball_state,
            rigid_body_handle,
            collider_handle,
            velocity_impulse_cache: Vec3::ZERO,
            ground_stick_applied: false,
        }
    }
    
    /// Creates the appropriate collision shape for the ball based on game mode.
    fn create_collision_shape(game_mode: GameMode, mutator_config: &MutatorConfig) -> Collider {
        match game_mode {
            GameMode::Snowday => {
                // Create a puck shape (cylinder-like convex hull)
                Self::create_puck_collider(mutator_config)
            }
            _ => {
                // Create a sphere for all other game modes
                Self::create_sphere_collider(mutator_config)
            }
        }
    }
    
    /// Creates a sphere collider for the ball.
    fn create_sphere_collider(mutator_config: &MutatorConfig) -> Collider {
        ColliderBuilder::ball(mutator_config.ball_radius)
            .mass(mutator_config.ball_mass)
            .friction(mutator_config.ball_world_friction)
            .restitution(mutator_config.ball_world_restitution)
            .build()
    }
    
    /// Creates a puck collider for Snowday mode.
    fn create_puck_collider(mutator_config: &MutatorConfig) -> Collider {
        // Create a convex hull approximating a puck shape
        let radius = mutator_config.ball_radius;
        let height = rl_const::snowday::PUCK_HEIGHT;
        
        // Create points around the circumference at top and bottom
        let mut points = Vec::new();
        let num_points = rl_const::snowday::PUCK_CIRCLE_POINT_AMOUNT as usize;
        let angle_step = 2.0 * std::f32::consts::PI / num_points as f32;
        
        for i in 0..num_points {
            let angle = i as f32 * angle_step;
            let x = angle.cos() * radius;
            let y = angle.sin() * radius;
            
            // Add top point
            points.push(Point::new(x, y, height / 2.0));
            // Add bottom point
            points.push(Point::new(x, y, -height / 2.0));
        }
        
        ColliderBuilder::convex_hull(&points)
            .expect("Failed to create puck collision shape")
            .mass(mutator_config.ball_mass)
            .friction(mutator_config.ball_world_friction)
            .restitution(mutator_config.ball_world_restitution)
            .build()
    }
    
    /// Gets the cached internal state of the ball without physics synchronization.
    /// 
    /// This returns the last synchronized state and is useful for read-only access
    /// when you don't need the most up-to-date physics information.
    #[inline]
    pub fn get_cached_state(&self) -> BallState {
        self.internal_state
    }

    /// Gets the current state of the ball.
    ///
    /// This synchronizes the internal state with the physics world, updating
    /// position, rotation, and velocities from the rigid body.
    pub fn get_state(
        &mut self,
        rigid_body_set: &RigidBodySet,
    ) -> BallState {
        if let Some(rigid_body) = rigid_body_set.get(self.rigid_body_handle) {
            let translation = rigid_body.translation();
            let rotation = rigid_body.rotation();
            let linvel = rigid_body.linvel();
            let angvel = rigid_body.angvel();
            
            // Update internal state from physics
            self.internal_state.phys_state.pos = Vec3::new(translation.x, translation.y, translation.z);
            // Convert rapier rotation to nalgebra::UnitQuaternion
            let nalgebra_quat = nalgebra::UnitQuaternion::new_normalize(
                nalgebra::Quaternion::new(rotation.w, rotation.i, rotation.j, rotation.k)
            );
            self.internal_state.phys_state.rot_mat = crate::math::RotMat::from_quat(nalgebra_quat);
            self.internal_state.phys_state.vel = Vec3::new(linvel.x, linvel.y, linvel.z);
            self.internal_state.phys_state.ang_vel = Vec3::new(angvel.x, angvel.y, angvel.z);
        }
        
        self.internal_state
    }
    
    /// Sets the state of the ball.
    ///
    /// This updates the physics world to match the provided state, setting
    /// position, rotation, and velocities on the rigid body.
    pub fn set_state(
        &mut self,
        state: BallState,
        rigid_body_set: &mut RigidBodySet,
    ) {
        self.internal_state = state;
        
        if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
            // Convert rotation matrix to quaternion
            let quat = state.phys_state.rot_mat.to_quat();
            let rotation = quat;
            
            // Set position and rotation
            rigid_body.set_position(
                Isometry3::from_parts(
                    nalgebra::Translation3::new(
                        state.phys_state.pos.x,
                        state.phys_state.pos.y,
                        state.phys_state.pos.z,
                    ),
                    rotation,
                ),
                true, // Wake up the body
            );
            
            // Set velocities
            rigid_body.set_linvel(
                Vector3::new(
                    state.phys_state.vel.x,
                    state.phys_state.vel.y,
                    state.phys_state.vel.z,
                ),
                true,
            );
            rigid_body.set_angvel(
                Vector3::new(
                    state.phys_state.ang_vel.x,
                    state.phys_state.ang_vel.y,
                    state.phys_state.ang_vel.z,
                ),
                true,
            );
        }
        
        // Reset internal tracking
        self.velocity_impulse_cache = Vec3::ZERO;
        self.internal_state.tick_count_since_update = 0;
    }
    
    /// Returns true if the ball is spherical (not a puck or cube).
    pub fn is_sphere(&self) -> bool {
        self.internal_state.is_sphere()
    }
    
    /// Gets the collision radius of the ball.
    pub fn get_radius(&self, game_mode: GameMode) -> f32 {
        self.internal_state.get_collision_radius(game_mode)
    }
    
    /// Gets the mass of the ball.
    pub fn get_mass(&self, collider_set: &ColliderSet) -> f32 {
        if let Some(collider) = collider_set.get(self.collider_handle) {
            collider.mass()
        } else {
            rl_const::BALL_MASS_DEFAULT
        }
    }
    
    /// Pre-tick update called before physics simulation.
    ///
    /// This handles game mode specific behaviors like Heatseeker targeting
    /// and Dropshot charge level updates.
    pub fn pre_tick_update(
        &mut self,
        game_mode: GameMode,
        tick_time: f32,
        rigid_body_set: &mut RigidBodySet,
    ) {
        self.internal_state.tick_count_since_update += 1;
        
        match game_mode {
            GameMode::Heatseeker => {
                self.update_heatseeker_behavior(tick_time, rigid_body_set);
            }
            GameMode::Dropshot => {
                self.update_dropshot_behavior(tick_time);
            }
            _ => {}
        }
    }
    
    /// Updates Heatseeker ball behavior (homing towards goals).
    fn update_heatseeker_behavior(
        &mut self,
        tick_time: f32,
        rigid_body_set: &mut RigidBodySet,
    ) {
        let hs_info = &mut self.internal_state.heatseeker_info;
        
        if hs_info.y_target_dir != 0.0 {
            hs_info.time_since_hit += tick_time;
            
            // Apply homing force towards the target goal
            if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
                let current_vel = rigid_body.linvel();
                let target_vel_y = hs_info.y_target_dir * hs_info.cur_target_speed;
                
                // Calculate force needed to reach target velocity
                let vel_diff_y = target_vel_y - current_vel.y;
                let force_y = vel_diff_y * rl_const::heatseeker::HOMING_FORCE_MULTIPLIER;
                
                // Apply the force
                rigid_body.add_force(Vector3::new(0.0, force_y, 0.0), true);
            }
        }
    }
    
    /// Updates Dropshot ball behavior (charge accumulation).
    fn update_dropshot_behavior(&mut self, _tick_time: f32) {
        // Update charge level based on accumulated force
        self.internal_state.dropshot_info.update_charge_level();
    }
    
    /// Called when the ball collides with a car.
    ///
    /// This updates ball hit info and applies game mode specific effects.
    pub fn on_car_collision(
        &mut self,
        car_id: u32,
        relative_position: Vec3,
        game_mode: GameMode,
        mutator_config: &MutatorConfig,
        tick_count: u64,
        rigid_body_set: &mut RigidBodySet,
    ) -> (f32, f32) {
        match game_mode {
            GameMode::Heatseeker => {
                // Ball changes direction in Heatseeker
                let car_y = relative_position.y; // Assuming we can get car position
                let new_target_dir = if car_y < 0.0 { 1.0 } else { -1.0 };
                
                self.internal_state.heatseeker_info.y_target_dir = new_target_dir;
                self.internal_state.heatseeker_info.time_since_hit = 0.0;
                
                // Increase target speed
                self.internal_state.heatseeker_info.cur_target_speed = 
                    (self.internal_state.heatseeker_info.cur_target_speed + rl_const::heatseeker::SPEED_INCREASE_PER_HIT)
                    .min(rl_const::heatseeker::MAX_SPEED);
            }
            GameMode::Dropshot => {
                // TODO: Calculate hit force and accumulate for charge level
                let hit_force = 1000.0; // Placeholder calculation
                self.internal_state.dropshot_info.accumulated_hit_force += hit_force;
            }
            _ => {}
        }
        
        // Return friction and restitution values
        (mutator_config.ball_car_friction, mutator_config.ball_car_restitution)
    }
    
    /// Called when the ball collides with the world (walls, floor, ceiling).
    pub fn on_world_collision(
        &mut self,
        contact_normal: Vec3,
        game_mode: GameMode,
        tick_time: f32,
        rigid_body_set: &mut RigidBodySet,
    ) {
        match game_mode {
            GameMode::Soccar | GameMode::Hoops => {
                // Apply ball bounce effects if needed
                self.apply_world_bounce_effects(contact_normal, rigid_body_set);
            }
            _ => {}
        }
    }
    
    /// Applies world bounce effects for ball-world collisions.
    fn apply_world_bounce_effects(
        &mut self,
        _contact_normal: Vec3,
        _rigid_body_set: &mut RigidBodySet,
    ) {
        // TODO: Implement specific bounce behavior matching RocketSim
        // This could include speed preservation, spin effects, etc.
    }
    
    /// Finishes the physics tick by applying cached impulses.
    pub fn finish_physics_tick(
        &mut self,
        mutator_config: &MutatorConfig,
        rigid_body_set: &mut RigidBodySet,
    ) {
        if !self.velocity_impulse_cache.is_zero() {
            if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
                let impulse = Vector3::new(
                    self.velocity_impulse_cache.x,
                    self.velocity_impulse_cache.y,
                    self.velocity_impulse_cache.z,
                );
                rigid_body.apply_impulse(impulse, true);
            }
            self.velocity_impulse_cache = Vec3::ZERO;
        }
        
        // Apply any mutator-specific effects
        if mutator_config.boost_accel_modification != 1.0 {
            // TODO: Apply boost accel modifications if applicable to ball
        }
    }
    
    /// Gets the rigid body handle for this ball.
    pub fn rigid_body_handle(&self) -> RigidBodyHandle {
        self.rigid_body_handle
    }
    
    /// Gets the collider handle for this ball.
    pub fn collider_handle(&self) -> ColliderHandle {
        self.collider_handle
    }
    
    /// Adds a velocity impulse to be applied at the end of the physics tick.
    pub fn add_velocity_impulse(&mut self, impulse: Vec3) {
        self.velocity_impulse_cache += impulse;
    }

    /// Get the last ball hit info (for event tracking)
    pub fn get_last_hit_info(&self) -> Option<&crate::sim::BallHitInfo> {
        self.internal_state.last_hit_info.as_ref()
    }

    /// Get the update count for state change detection
    pub fn get_update_count(&self) -> u64 {
        // For now, return a simple counter based on the ball state
        // In a full implementation, this would track actual updates
        0 // TODO: Implement proper update counting
    }
}

impl Drop for Ball {
    fn drop(&mut self) {
        // Note: In the actual arena implementation, we need to remove the rigid body 
        // and collider from their respective sets when the ball is dropped.
        // This would typically be handled by the Arena which owns the sets.
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::mutator_config::MutatorConfig;
    use approx::assert_relative_eq;
    
    fn create_test_physics_world() -> (RigidBodySet, ColliderSet) {
        (RigidBodySet::new(), ColliderSet::new())
    }
    
    #[test]
    fn test_ball_creation() {
        let (mut rigid_body_set, mut collider_set) = create_test_physics_world();
        let mutator_config = MutatorConfig::default();
        
        let ball = Ball::new(
            GameMode::Soccar,
            &mutator_config,
            &mut rigid_body_set,
            &mut collider_set,
        );
        
        assert!(ball.is_sphere());
        assert_eq!(ball.get_radius(GameMode::Soccar), mutator_config.ball_radius);
    }
    
    #[test]
    fn test_ball_state_sync() {
        let (mut rigid_body_set, mut collider_set) = create_test_physics_world();
        let mutator_config = MutatorConfig::default();
        
        let mut ball = Ball::new(
            GameMode::Soccar,
            &mutator_config,
            &mut rigid_body_set,
            &mut collider_set,
        );
        
        // Test getting initial state
        let initial_state = ball.get_state(&rigid_body_set);
        assert_relative_eq!(initial_state.phys_state.pos.z, mutator_config.ball_radius, epsilon = 0.1);
        
        // Test setting new state
        let new_state = BallState::with_pos_vel(
            Vec3::new(100.0, 200.0, 300.0),
            Vec3::new(10.0, 20.0, 30.0),
        );
        ball.set_state(new_state, &mut rigid_body_set);
        
        let updated_state = ball.get_state(&rigid_body_set);
        assert_relative_eq!(updated_state.phys_state.pos.x, 100.0, epsilon = 0.1);
        assert_relative_eq!(updated_state.phys_state.pos.y, 200.0, epsilon = 0.1);
        assert_relative_eq!(updated_state.phys_state.pos.z, 300.0, epsilon = 0.1);
    }
    
    #[test]
    fn test_snowday_puck_creation() {
        let (mut rigid_body_set, mut collider_set) = create_test_physics_world();
        let mutator_config = MutatorConfig::default();
        
        let ball = Ball::new(
            GameMode::Snowday,
            &mutator_config,
            &mut rigid_body_set,
            &mut collider_set,
        );
        
        assert!(!ball.is_sphere());
        let state = ball.internal_state;
        assert!(state.is_puck());
    }
    
    #[test]
    fn test_heatseeker_behavior() {
        let (mut rigid_body_set, mut collider_set) = create_test_physics_world();
        let mutator_config = MutatorConfig::default();
        
        let mut ball = Ball::new(
            GameMode::Heatseeker,
            &mutator_config,
            &mut rigid_body_set,
            &mut collider_set,
        );
        
        // Set up heatseeker targeting
        ball.internal_state.heatseeker_info.y_target_dir = 1.0;
        ball.internal_state.heatseeker_info.cur_target_speed = 1000.0;
        
        // Test pre-tick update
        ball.pre_tick_update(GameMode::Heatseeker, 1.0 / 120.0, &mut rigid_body_set);
        
        assert!(ball.internal_state.heatseeker_info.time_since_hit > 0.0);
    }
    
    #[test]
    fn test_dropshot_charge_accumulation() {
        let (mut rigid_body_set, mut collider_set) = create_test_physics_world();
        let mutator_config = MutatorConfig::default();
        
        let mut ball = Ball::new(
            GameMode::Dropshot,
            &mutator_config,
            &mut rigid_body_set,
            &mut collider_set,
        );
        
        // Simulate car collision that accumulates force
        ball.on_car_collision(
            1,
            Vec3::new(0.0, 100.0, 0.0),
            GameMode::Dropshot,
            &mutator_config,
            100,
            &mut rigid_body_set,
        );
        
        assert!(ball.internal_state.dropshot_info.accumulated_hit_force > 0.0);
    }
}