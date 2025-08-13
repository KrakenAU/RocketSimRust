//! Car physics implementation using Rapier3D.
//!
//! This module provides the Car struct that manages the physics simulation
//! of car entities in Rocket League, ported from the C++ implementation
//! to use Rapier3D instead of Bullet Physics and btVehicleRL.

use crate::math::{Vec3, RotMat, Angle};
use crate::rl_const;
use crate::rl_const::{JUMP_IMMEDIATE_FORCE, JUMP_ACCEL, JUMP_MAX_TIME, RECHARGE_BOOST_PER_SECOND};
use crate::sim::{CarState, CarControls, CarConfig, GameMode, Team, BallHitInfo};
use crate::sim::mutator_config::MutatorConfig;
use crate::sim::vehicle_dynamics::VehicleDynamics;
use rapier3d::prelude::*;
use nalgebra::{Isometry3, Vector3};

/// Wheel contact information for vehicle physics
#[derive(Debug, Clone, Copy)]
pub struct WheelContact {
    /// Whether this wheel is in contact with the ground
    pub has_contact: bool,
    
    /// Contact point in world coordinates
    pub contact_point: Vec3,
    
    /// Contact normal vector
    pub contact_normal: Vec3,
    
    /// Distance from wheel center to contact point
    pub contact_distance: f32,
    
    /// Friction coefficient at the contact
    pub friction: f32,
}

impl Default for WheelContact {
    fn default() -> Self {
        Self {
            has_contact: false,
            contact_point: Vec3::ZERO,
            contact_normal: Vec3::UP,
            contact_distance: 0.0,
            friction: 1.0,
        }
    }
}

/// A physics-simulated car entity in the RocketSim arena.
///
/// The Car manages its own collision shape, rigid body, wheel physics, and vehicle dynamics
/// using Rapier3D. It implements complex vehicle behavior including jumping, flipping,
/// boost mechanics, and car-specific physics interactions.
pub struct Car {
    /// Unique identifier for this car
    pub id: u32,
    
    /// Team assignment (Blue or Orange)
    pub team: Team,
    
    /// Car configuration (hitbox dimensions, wheel positions, etc.)
    pub config: CarConfig,
    
    /// Current control inputs
    pub controls: CarControls,
    
    /// Internal state of the car (position, velocity, gameplay state)
    internal_state: CarState,
    
    /// Handle to the main rigid body in the Rapier physics world
    rigid_body_handle: RigidBodyHandle,
    
    /// Handle to the main collider (hitbox) in the Rapier physics world
    collider_handle: ColliderHandle,
    
    /// Wheel contact information (4 wheels maximum)
    wheel_contacts: [WheelContact; 4],
    
    /// Vehicle dynamics system for accurate wheel physics
    vehicle_dynamics: VehicleDynamics,
    
    /// Cached velocity impulse to apply after physics step
    velocity_impulse_cache: Vec3,
    
    /// Whether ground stick is currently applied
    ground_stick_applied: bool,
}

impl Car {
    /// Creates a new Car instance with the specified configuration.
    pub fn new(
        id: u32,
        team: Team,
        config: CarConfig,
        game_mode: GameMode,
        rigid_body_set: &mut RigidBodySet,
        collider_set: &mut ColliderSet,
    ) -> Self {
        let car_state = CarState::new();
        
        // Create the car's hitbox collision shape
        let collider = Self::create_car_collider(&config);
        
        // Create the rigid body
        let rigid_body = RigidBodyBuilder::dynamic()
            .translation(vector![
                car_state.phys_state.pos.x,
                car_state.phys_state.pos.y,
                car_state.phys_state.pos.z
            ])
            .linear_damping(rl_const::CAR_LINEAR_DAMPING)
            .angular_damping(rl_const::CAR_ANGULAR_DAMPING)
            .ccd_enabled(true)
            .can_sleep(false) // Cars should always stay active
            .build();
        
        let rigid_body_handle = rigid_body_set.insert(rigid_body);
        let collider_handle = collider_set.insert_with_parent(collider, rigid_body_handle, rigid_body_set);
        
        // Initialize vehicle dynamics
        let vehicle_dynamics = VehicleDynamics::new(&config);
        
        Self {
            id,
            team,
            config,
            controls: CarControls::default(),
            internal_state: car_state,
            rigid_body_handle,
            collider_handle,
            wheel_contacts: [WheelContact::default(); 4],
            vehicle_dynamics,
            velocity_impulse_cache: Vec3::ZERO,
            ground_stick_applied: false,
        }
    }
    
    /// Creates the collision shape for the car based on its configuration.
    fn create_car_collider(config: &CarConfig) -> Collider {
        // Create a box collider based on the car's hitbox dimensions
        let half_extents = vector![
            config.hitbox_size.x / 2.0,
            config.hitbox_size.y / 2.0,
            config.hitbox_size.z / 2.0
        ];
        
        ColliderBuilder::cuboid(half_extents.x, half_extents.y, half_extents.z)
            .mass(config.mass)
            .friction(rl_const::CAR_WORLD_FRICTION)
            .restitution(rl_const::CAR_WORLD_RESTITUTION)
            .translation(vector![
                config.hitbox_pos_offset.x,
                config.hitbox_pos_offset.y,
                config.hitbox_pos_offset.z
            ])
            .build()
    }
    
    /// Gets the current state of the car.
    pub fn get_state(&mut self, rigid_body_set: &RigidBodySet) -> CarState {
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
            self.internal_state.phys_state.rot_mat = RotMat::from_quat(nalgebra_quat);
            self.internal_state.phys_state.vel = Vec3::new(linvel.x, linvel.y, linvel.z);
            self.internal_state.phys_state.ang_vel = Vec3::new(angvel.x, angvel.y, angvel.z);
        }
        
        self.internal_state
    }
    
    /// Sets the state of the car.
    pub fn set_state(&mut self, state: CarState, rigid_body_set: &mut RigidBodySet) {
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
                true,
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
    
    /// Demolishes the car, making it inactive for a specified time.
    pub fn demolish(&mut self, respawn_delay: f32) {
        self.internal_state.is_demoed = true;
        self.internal_state.demo_respawn_timer = respawn_delay;
    }
    
    /// Respawns the car at a random spawn location.
    pub fn respawn(
        &mut self,
        game_mode: GameMode,
        seed: Option<i32>,
        boost_amount: f32,
        rigid_body_set: &mut RigidBodySet,
    ) {
        let mut new_state = CarState::new();
        
        // Select spawn position based on game mode and team
        let spawn_locations = match game_mode {
            GameMode::Hoops => &rl_const::CAR_RESPAWN_LOCATIONS_HOOPS,
            _ => &rl_const::CAR_RESPAWN_LOCATIONS_SOCCAR,
        };
        
        let spawn_index = if let Some(seed) = seed {
            (seed as usize) % spawn_locations.len()
        } else {
            0 // TODO: Use proper random number generation
        };
        
        let spawn_pos = spawn_locations[spawn_index];
        let team_sign = self.team.sign();
        
        new_state.phys_state.pos = Vec3::new(
            spawn_pos.x,
            spawn_pos.y * team_sign,
            rl_const::CAR_RESPAWN_Z,
        );
        
        let yaw_angle = spawn_pos.yaw_ang + if self.team == Team::Blue { 0.0 } else { std::f32::consts::PI };
        new_state.phys_state.rot_mat = Angle::new(yaw_angle, 0.0, 0.0).to_rot_mat();
        new_state.boost = boost_amount;
        
        self.set_state(new_state, rigid_body_set);
    }
    
    /// Pre-tick update called before physics simulation.
    pub fn pre_tick_update(
        &mut self,
        game_mode: GameMode,
        tick_time: f32,
        mutator_config: &MutatorConfig,
        rigid_body_set: &mut RigidBodySet,
        query_pipeline: &QueryPipeline,
        collider_set: &ColliderSet,
    ) {
        self.internal_state.tick_count_since_update += 1;
        
        // Clamp and fix control inputs
        self.controls.clamp_fix();
        
        // Handle demo state
        if self.internal_state.is_demoed {
            self.internal_state.demo_respawn_timer = 
                (self.internal_state.demo_respawn_timer - tick_time).max(0.0);
            
            if self.internal_state.demo_respawn_timer == 0.0 {
                self.respawn(game_mode, None, mutator_config.car_spawn_boost_amount, rigid_body_set);
            }
            
            // Disable physics interaction while demoed
            if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
                rigid_body.set_body_type(RigidBodyType::KinematicPositionBased, true);
            }
            
            return; // Skip all other updates
        }
        
        // Ensure the car stays active
        if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
            rigid_body.set_body_type(RigidBodyType::Dynamic, true);
            rigid_body.wake_up(true);
        }
        
        // Update wheel contact information using vehicle dynamics
        self.update_wheel_contacts_with_dynamics(query_pipeline, rigid_body_set, collider_set);
        
        let num_wheels_in_contact = self.wheel_contacts.iter().filter(|w| w.has_contact).count();
        self.internal_state.is_on_ground = num_wheels_in_contact >= 3;
        
        // Update wheels with contact state
        for (i, wheel_contact) in self.wheel_contacts.iter().enumerate() {
            if i < 4 {
                self.internal_state.wheels_with_contact[i] = wheel_contact.has_contact;
            }
        }
        
        let jump_pressed = self.controls.jump && !self.internal_state.last_controls.jump;
        let forward_speed = self.get_forward_speed(rigid_body_set);
        
        // Update vehicle subsystems
        self.update_wheels(tick_time, mutator_config, num_wheels_in_contact, forward_speed, rigid_body_set, collider_set);
        
        if num_wheels_in_contact < 3 {
            self.update_air_torque(tick_time, mutator_config, num_wheels_in_contact == 0, rigid_body_set);
        } else {
            self.internal_state.is_flipping = false;
        }
        
        self.update_jump(tick_time, mutator_config, jump_pressed, rigid_body_set);
        self.update_auto_flip(tick_time, mutator_config, jump_pressed, rigid_body_set);
        self.update_double_jump_or_flip(tick_time, mutator_config, jump_pressed, forward_speed, rigid_body_set);
        
        if self.controls.throttle != 0.0 && 
           ((num_wheels_in_contact > 0 && num_wheels_in_contact < 4) || self.internal_state.world_contact.has_contact) {
            self.update_auto_roll(tick_time, mutator_config, num_wheels_in_contact, rigid_body_set);
        }
        
        self.internal_state.world_contact.has_contact = false;
        
        self.update_boost(tick_time, mutator_config, forward_speed, rigid_body_set);
    }
    
    /// Post-tick update called after physics simulation.
    pub fn post_tick_update(
        &mut self,
        game_mode: GameMode,
        tick_time: f32,
        mutator_config: &MutatorConfig,
        rigid_body_set: &RigidBodySet,
    ) {
        if self.internal_state.is_demoed {
            return;
        }
        
        // Update rotation matrix from physics
        if let Some(rigid_body) = rigid_body_set.get(self.rigid_body_handle) {
            let rotation = rigid_body.rotation();
            // Convert rapier rotation to nalgebra::UnitQuaternion
            let nalgebra_quat = nalgebra::UnitQuaternion::new_normalize(
                nalgebra::Quaternion::new(rotation.w, rotation.i, rotation.j, rotation.k)
            );
            self.internal_state.phys_state.rot_mat = RotMat::from_quat(nalgebra_quat);
            
            // Update supersonic state
            let speed_squared = rigid_body.linvel().magnitude_squared();
            
            if self.internal_state.is_supersonic && 
               self.internal_state.supersonic_time < rl_const::SUPERSONIC_MAINTAIN_MAX_TIME {
                self.internal_state.is_supersonic = 
                    speed_squared >= rl_const::SUPERSONIC_MAINTAIN_MIN_SPEED * rl_const::SUPERSONIC_MAINTAIN_MIN_SPEED;
            } else {
                self.internal_state.is_supersonic = 
                    speed_squared >= rl_const::SUPERSONIC_START_SPEED * rl_const::SUPERSONIC_START_SPEED;
            }
            
            if self.internal_state.is_supersonic {
                self.internal_state.supersonic_time += tick_time;
            } else {
                self.internal_state.supersonic_time = 0.0;
            }
        }
        
        // Store controls for next frame
        self.internal_state.last_controls = self.controls;
    }
    
    /// Updates wheel contact information using the vehicle dynamics system.
    fn update_wheel_contacts_with_dynamics(
        &mut self,
        query_pipeline: &QueryPipeline,
        rigid_body_set: &RigidBodySet,
        collider_set: &ColliderSet,
    ) {
        if let Some(rigid_body) = rigid_body_set.get(self.rigid_body_handle) {
            let car_transform = rigid_body.position();
            
            // Update wheel transforms in vehicle dynamics
            self.vehicle_dynamics.update_wheel_transforms_ws(car_transform);
            
            // Cast rays for each wheel and update contacts
            for i in 0..self.vehicle_dynamics.num_wheels() {
                if i >= 4 { break; }
                
                let _depth = self.vehicle_dynamics.ray_cast_wheel(
                    i,
                    query_pipeline,
                    rigid_body_set,
                    collider_set,
                    self.collider_handle,
                    rigid_body,
                );
                
                // Update simplified wheel contact info for compatibility
                if let Some(wheel_info) = self.vehicle_dynamics.get_wheel_info(i) {
                    self.wheel_contacts[i] = WheelContact {
                        has_contact: wheel_info.is_in_contact,
                        contact_point: wheel_info.contact_point_ws,
                        contact_normal: wheel_info.contact_normal_ws,
                        contact_distance: wheel_info.suspension_length,
                        friction: wheel_info.friction_slip,
                    };
                }
            }
        }
    }
    
    /// Gets the forward speed of the car.
    fn get_forward_speed(&self, rigid_body_set: &RigidBodySet) -> f32 {
        if let Some(rigid_body) = rigid_body_set.get(self.rigid_body_handle) {
            let forward_dir = self.internal_state.phys_state.rot_mat.forward;
            let velocity = Vec3::new(rigid_body.linvel().x, rigid_body.linvel().y, rigid_body.linvel().z);
            velocity.dot(forward_dir)
        } else {
            0.0
        }
    }
    
    /// Updates wheel physics and applies driving forces using vehicle dynamics.
    fn update_wheels(
        &mut self,
        tick_time: f32,
        mutator_config: &MutatorConfig,
        num_wheels_in_contact: usize,
        forward_speed: f32,
        rigid_body_set: &mut RigidBodySet,
        collider_set: &ColliderSet,
    ) {
        if num_wheels_in_contact == 0 {
            return;
        }
        
        if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
            let throttle = self.controls.throttle;
            let steer = self.controls.steer;
            let brake = if self.controls.handbrake { 1.0 } else { 0.0 };
            
            // Update vehicle dynamics controls
            self.vehicle_dynamics.set_steering(steer);
            
            // Calculate and apply engine force
            let max_torque = mutator_config.car_torque * mutator_config.car_torque_modification;
            let engine_force = throttle * max_torque;
            self.vehicle_dynamics.apply_engine_force(engine_force);
            
            // Apply brake force
            let brake_force = brake * rl_const::BRAKE_TORQUE_AMOUNT * mutator_config.car_torque_modification;
            self.vehicle_dynamics.set_brake(brake_force);
            
            // Update suspension forces
            self.vehicle_dynamics.update_suspension(tick_time, rigid_body);
            
            // Calculate friction impulses
            self.vehicle_dynamics.calc_friction_impulses(tick_time, rigid_body, collider_set);
        }
        
        // Apply friction impulses in separate scope to avoid borrowing conflict
        if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
            self.vehicle_dynamics.apply_friction_impulses(tick_time, rigid_body);
            
            // Update wheel transforms for rendering
            for i in 0..self.vehicle_dynamics.num_wheels() {
                self.vehicle_dynamics.update_wheel_transform(i);
            }
        }
    }
    
    /// Updates air control torque when the car is airborne with improved physics.
    fn update_air_torque(
        &mut self,
        tick_time: f32,
        mutator_config: &MutatorConfig,
        do_air_control: bool,
        rigid_body_set: &mut RigidBodySet,
    ) {
        if !do_air_control {
            return;
        }
        
        if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
            let pitch = self.controls.pitch;
            let yaw = self.controls.yaw;
            let roll = self.controls.roll;
            
            // Apply air control torque with damping
            let mut air_torque = Vec3::new(
                pitch * rl_const::CAR_AIR_CONTROL_TORQUE.x,
                yaw * rl_const::CAR_AIR_CONTROL_TORQUE.y,
                roll * rl_const::CAR_AIR_CONTROL_TORQUE.z,
            ) * mutator_config.car_torque_modification;
            
            // Apply air control damping to prevent over-spinning
            let current_ang_vel = Vec3::new(
                rigid_body.angvel().x,
                rigid_body.angvel().y,
                rigid_body.angvel().z,
            );
            
            let damping_torque = Vec3::new(
                -current_ang_vel.x * rl_const::CAR_AIR_CONTROL_DAMPING.x,
                -current_ang_vel.y * rl_const::CAR_AIR_CONTROL_DAMPING.y,
                -current_ang_vel.z * rl_const::CAR_AIR_CONTROL_DAMPING.z,
            ) * mutator_config.car_torque_modification;
            
            air_torque = air_torque + damping_torque;
            
            // Apply throttle-based air acceleration (similar to boost in air)
            if self.controls.throttle.abs() > 0.01 {
                let forward_dir = self.internal_state.phys_state.rot_mat.forward;
                let air_accel = self.controls.throttle * rl_const::THROTTLE_AIR_ACCEL * mutator_config.car_torque_modification;
                let air_force = forward_dir * air_accel;
                
                rigid_body.add_force(
                    Vector3::new(air_force.x, air_force.y, air_force.z),
                    true,
                );
            }
            
            rigid_body.add_torque(
                Vector3::new(air_torque.x, air_torque.y, air_torque.z),
                true,
            );
        }
    }
    
    /// Updates jump mechanics.
    fn update_jump(
        &mut self,
        tick_time: f32,
        mutator_config: &MutatorConfig,
        jump_pressed: bool,
        rigid_body_set: &mut RigidBodySet,
    ) {
        if jump_pressed && self.internal_state.is_on_ground && !self.internal_state.has_jumped {
            // Start jumping
            self.internal_state.is_jumping = true;
            self.internal_state.has_jumped = true;
            self.internal_state.jump_time = 0.0;
            
            // Apply initial jump impulse
            if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
                let jump_impulse = JUMP_IMMEDIATE_FORCE * mutator_config.car_torque_modification;
                rigid_body.apply_impulse(
                    Vector3::new(0.0, 0.0, jump_impulse),
                    true,
                );
            }
        }
        
        if self.internal_state.is_jumping {
            self.internal_state.jump_time += tick_time;
            
            if self.controls.jump && self.internal_state.jump_time <= JUMP_MAX_TIME {
                // Continue applying jump force
                if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
                    let jump_force = JUMP_ACCEL * mutator_config.car_torque_modification;
                    rigid_body.add_force(
                        Vector3::new(0.0, 0.0, jump_force),
                        true,
                    );
                }
            } else {
                // Stop jumping
                self.internal_state.is_jumping = false;
            }
        }
        
        // Reset jump state when on ground
        if self.internal_state.is_on_ground {
            self.internal_state.has_jumped = false;
            self.internal_state.has_double_jumped = false;
            self.internal_state.has_flipped = false;
            self.internal_state.is_jumping = false;
            self.internal_state.jump_time = 0.0;
            self.internal_state.air_time = 0.0;
            self.internal_state.air_time_since_jump = 0.0;
        } else {
            self.internal_state.air_time += tick_time;
            if !self.internal_state.is_jumping {
                self.internal_state.air_time_since_jump += tick_time;
            }
        }
    }
    
    /// Updates auto-flip behavior for cars that fall upside down.
    fn update_auto_flip(
        &mut self,
        tick_time: f32,
        mutator_config: &MutatorConfig,
        jump_pressed: bool,
        rigid_body_set: &mut RigidBodySet,
    ) {
        if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
            // Check if car is upside down and should auto-flip
            let up_vector = self.internal_state.phys_state.rot_mat.up;
            let world_up = Vec3::new(0.0, 0.0, 1.0);
            let dot_product = up_vector.dot(world_up);
            
            // If the car's up vector is pointing significantly downward, trigger auto-flip
            if dot_product < -rl_const::CAR_AUTOFLIP_NORMZ_THRESH && 
               !self.internal_state.is_on_ground &&
               self.internal_state.air_time > rl_const::CAR_AUTOFLIP_TIME {
                
                // Apply auto-flip impulse upward
                let flip_impulse = rl_const::CAR_AUTOFLIP_IMPULSE * mutator_config.car_torque_modification;
                rigid_body.apply_impulse(
                    Vector3::new(0.0, 0.0, flip_impulse),
                    true,
                );
                
                // Apply auto-flip torque to right the car
                let flip_torque = rl_const::CAR_AUTOFLIP_TORQUE * mutator_config.car_torque_modification;
                let torque_direction = self.internal_state.phys_state.rot_mat.right;
                rigid_body.add_torque(
                    Vector3::new(
                        torque_direction.x * flip_torque,
                        torque_direction.y * flip_torque,
                        torque_direction.z * flip_torque,
                    ),
                    true,
                );
            }
        }
    }
    
    /// Updates double jump and flip mechanics with accurate physics.
    fn update_double_jump_or_flip(
        &mut self,
        tick_time: f32,
        mutator_config: &MutatorConfig,
        jump_pressed: bool,
        forward_speed: f32,
        rigid_body_set: &mut RigidBodySet,
    ) {
        if jump_pressed && !self.internal_state.is_on_ground && 
           !self.internal_state.has_double_jumped && !self.internal_state.is_jumping &&
           self.internal_state.air_time_since_jump <= rl_const::DOUBLEJUMP_MAX_DELAY {
            
            let has_flip_input = self.controls.pitch.abs() > 0.5 || 
                                self.controls.yaw.abs() > 0.5 || 
                                self.controls.roll.abs() > 0.5;
            
            if has_flip_input {
                // Start flip with more accurate physics
                self.internal_state.is_flipping = true;
                self.internal_state.has_flipped = true;
                self.internal_state.flip_time = 0.0;
                
                // Calculate flip direction and magnitude
                let pitch_input = self.controls.pitch;
                let yaw_input = self.controls.yaw;
                let roll_input = self.controls.roll;
                
                // Determine flip type and apply appropriate torque
                let mut flip_torque = Vec3::ZERO;
                let mut velocity_impulse = Vec3::ZERO;
                
                if pitch_input.abs() > yaw_input.abs() && pitch_input.abs() > roll_input.abs() {
                    // Forward/backward flip
                    flip_torque.x = pitch_input * rl_const::FLIP_TORQUE_X;
                    
                    if pitch_input > 0.0 {
                        // Forward flip - less velocity boost
                        velocity_impulse = self.internal_state.phys_state.rot_mat.forward * 
                            (rl_const::FLIP_INITIAL_VEL_SCALE * rl_const::FLIP_FORWARD_IMPULSE_MAX_SPEED_SCALE);
                    } else {
                        // Backward flip - more velocity boost with X scaling
                        velocity_impulse = self.internal_state.phys_state.rot_mat.forward * 
                            (-rl_const::FLIP_INITIAL_VEL_SCALE * rl_const::FLIP_BACKWARD_IMPULSE_MAX_SPEED_SCALE * rl_const::FLIP_BACKWARD_IMPULSE_SCALE_X);
                    }
                } else if yaw_input.abs() > roll_input.abs() {
                    // Left/right flip
                    flip_torque.y = yaw_input * rl_const::FLIP_TORQUE_Y;
                    velocity_impulse = self.internal_state.phys_state.rot_mat.right * 
                        (yaw_input * rl_const::FLIP_INITIAL_VEL_SCALE * rl_const::FLIP_SIDE_IMPULSE_MAX_SPEED_SCALE);
                } else {
                    // Roll flip
                    flip_torque.z = roll_input * rl_const::FLIP_TORQUE_Y; // Using Y torque for roll
                }
                
                self.internal_state.flip_rel_torque = flip_torque * mutator_config.car_torque_modification;
                
                // Apply flip impulses
                if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
                    // Vertical impulse (always upward)
                    let flip_impulse_z = rl_const::CAR_FLIP_INITIAL_VELOCITY_Z * mutator_config.car_torque_modification;
                    rigid_body.apply_impulse(
                        Vector3::new(velocity_impulse.x, velocity_impulse.y, flip_impulse_z),
                        true,
                    );
                }
            } else {
                // Double jump
                self.internal_state.has_double_jumped = true;
                
                if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
                    let double_jump_impulse = rl_const::CAR_DOUBLE_JUMP_IMPULSE * mutator_config.car_torque_modification;
                    rigid_body.apply_impulse(
                        Vector3::new(0.0, 0.0, double_jump_impulse),
                        true,
                    );
                }
            }
        }
        
        // Update flip behavior with damping
        if self.internal_state.is_flipping {
            self.internal_state.flip_time += tick_time;
            
            if self.internal_state.flip_time <= rl_const::FLIP_TORQUE_TIME {
                // Apply flip torque with time-based scaling
                if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
                    let torque_scale = if self.internal_state.flip_time < rl_const::FLIP_TORQUE_MIN_TIME {
                        1.0
                    } else {
                        // Fade out torque after minimum time
                        1.0 - ((self.internal_state.flip_time - rl_const::FLIP_TORQUE_MIN_TIME) / 
                               (rl_const::FLIP_TORQUE_TIME - rl_const::FLIP_TORQUE_MIN_TIME))
                    };
                    
                    let torque = self.internal_state.flip_rel_torque * torque_scale;
                    rigid_body.add_torque(
                        Vector3::new(torque.x, torque.y, torque.z),
                        true,
                    );
                    
                    // Apply Z-axis damping during flip
                    let flip_progress = self.internal_state.flip_time / rl_const::FLIP_TORQUE_TIME;
                    let z_damping = if flip_progress < 0.33 {
                        rl_const::FLIP_Z_DAMP_START
                    } else if flip_progress < 0.67 {
                        rl_const::FLIP_Z_DAMP_120
                    } else {
                        rl_const::FLIP_Z_DAMP_END
                    };
                    
                    let current_ang_vel = Vec3::new(
                        rigid_body.angvel().x,
                        rigid_body.angvel().y,
                        rigid_body.angvel().z,
                    );
                    let z_damp_torque = -current_ang_vel.z * z_damping;
                    rigid_body.add_torque(
                        Vector3::new(0.0, 0.0, z_damp_torque),
                        true,
                    );
                }
            } else {
                // Stop flipping
                self.internal_state.is_flipping = false;
            }
        }
    }
    
    /// Updates auto-roll behavior to help car land wheels-down.
    fn update_auto_roll(
        &mut self,
        tick_time: f32,
        mutator_config: &MutatorConfig,
        num_wheels_in_contact: usize,
        rigid_body_set: &mut RigidBodySet,
    ) {
        if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
            // Auto-roll helps cars land wheels-down when airborne or partially grounded
            if num_wheels_in_contact < 4 && !self.internal_state.is_flipping {
                let up_vector = self.internal_state.phys_state.rot_mat.up;
                let world_up = Vec3::new(0.0, 0.0, 1.0);
                let right_vector = self.internal_state.phys_state.rot_mat.right;
                
                // Calculate roll angle from desired orientation
                let roll_error = right_vector.cross(world_up).magnitude();
                
                if roll_error > 0.1 {
                    // Apply corrective roll torque
                    let auto_roll_torque = rl_const::CAR_AUTOROLL_TORQUE * mutator_config.car_torque_modification;
                    let torque_factor = (roll_error * 2.0).min(1.0);
                    
                    // Determine roll direction
                    let roll_direction = if right_vector.z > 0.0 { -1.0 } else { 1.0 };
                    
                    let forward_vector = self.internal_state.phys_state.rot_mat.forward;
                    rigid_body.add_torque(
                        Vector3::new(
                            forward_vector.x * auto_roll_torque * roll_direction * torque_factor,
                            forward_vector.y * auto_roll_torque * roll_direction * torque_factor,
                            forward_vector.z * auto_roll_torque * roll_direction * torque_factor,
                        ),
                        true,
                    );
                    
                    // Apply slight upward force to help with landing
                    let auto_roll_force = rl_const::CAR_AUTOROLL_FORCE * mutator_config.car_torque_modification;
                    rigid_body.add_force(
                        Vector3::new(0.0, 0.0, auto_roll_force * torque_factor),
                        true,
                    );
                }
            }
        }
    }
    
    /// Updates boost mechanics with ground/air acceleration differences.
    fn update_boost(
        &mut self,
        tick_time: f32,
        mutator_config: &MutatorConfig,
        forward_speed: f32,
        rigid_body_set: &mut RigidBodySet,
    ) {
        // Update boost amount and timer
        self.internal_state.time_since_boosted += tick_time;
        
        let should_boost = self.controls.boost && self.internal_state.boost > 0.0;
        
        if should_boost {
            self.internal_state.is_boosting = true;
            self.internal_state.boosting_time += tick_time;
            
            // Consume boost
            let boost_consumption = rl_const::BOOST_CONSUMPTION_RATE * mutator_config.boost_consumption_modification * tick_time;
            self.internal_state.boost = (self.internal_state.boost - boost_consumption).max(0.0);
            
            // Apply boost force with different acceleration for ground vs air
            if let Some(rigid_body) = rigid_body_set.get_mut(self.rigid_body_handle) {
                let forward_dir = self.internal_state.phys_state.rot_mat.forward;
                
                // Use different boost acceleration based on ground contact
                let boost_accel = if self.internal_state.is_on_ground {
                    rl_const::BOOST_ACCEL_GROUND
                } else {
                    rl_const::BOOST_ACCEL_AIR
                };
                
                let boost_force = boost_accel * mutator_config.boost_accel_modification;
                let force = forward_dir * boost_force;
                
                rigid_body.add_force(
                    Vector3::new(force.x, force.y, force.z),
                    true,
                );
                
                // Add slight upward component when boosting on ground (for realistic behavior)
                if self.internal_state.is_on_ground {
                    let upward_boost = boost_force * 0.1; // 10% upward component
                    rigid_body.add_force(
                        Vector3::new(0.0, 0.0, upward_boost),
                        true,
                    );
                }
            }
            
            self.internal_state.time_since_boosted = 0.0;
        } else {
            if self.internal_state.is_boosting {
                self.internal_state.boosting_time = 0.0;
            }
            self.internal_state.is_boosting = false;
        }
        
        // Boost recharge (if enabled by mutator)
        if mutator_config.boost_pad_cooldown_modifier > 0.0 {
            let recharge_rate = RECHARGE_BOOST_PER_SECOND * mutator_config.boost_pad_cooldown_modifier;
            self.internal_state.boost = (self.internal_state.boost + recharge_rate * tick_time).min(100.0);
        }
    }
    
    /// Applies cached velocity impulses at the end of the physics tick.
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
    }
    
    /// Gets the forward direction vector of the car.
    pub fn get_forward_dir(&self) -> Vec3 {
        self.internal_state.phys_state.rot_mat.forward
    }
    
    /// Gets the right direction vector of the car.
    pub fn get_right_dir(&self) -> Vec3 {
        self.internal_state.phys_state.rot_mat.right
    }
    
    /// Gets the up direction vector of the car.
    pub fn get_up_dir(&self) -> Vec3 {
        self.internal_state.phys_state.rot_mat.up
    }
    
    /// Gets the rigid body handle for this car.
    pub fn rigid_body_handle(&self) -> RigidBodyHandle {
        self.rigid_body_handle
    }
    
    /// Gets the collider handle for this car.
    pub fn collider_handle(&self) -> ColliderHandle {
        self.collider_handle
    }
    
    /// Gets the car's current boost level.
    pub fn get_boost(&self) -> f32 {
        self.internal_state.boost
    }
    
    /// Sets the car's boost level (clamped to 0-100).
    pub fn set_boost(&mut self, boost: f32) {
        self.internal_state.boost = boost.clamp(0.0, 100.0);
    }
    
    /// Adds boost to the car (clamped to maximum).
    pub fn add_boost(&mut self, boost_amount: f32) {
        self.internal_state.boost = (self.internal_state.boost + boost_amount).min(100.0);
    }
    
    /// Gets whether the car is demoed.
    pub fn is_demoed(&self) -> bool {
        self.internal_state.is_demoed
    }
    
    /// Resets the car's boost timer.
    pub fn reset_boost_timer(&mut self) {
        self.internal_state.time_since_boosted = 0.0;
    }
    
    /// Gets the car's current position.
    pub fn get_position(&self) -> Vec3 {
        self.internal_state.phys_state.pos
    }
    
    /// Adds a velocity impulse to be applied at the end of the physics tick.
    pub fn add_velocity_impulse(&mut self, impulse: Vec3) {
        self.velocity_impulse_cache += impulse;
    }
    
    /// Handles collision with the ball.
    pub fn on_ball_collision(
        &mut self,
        ball_relative_pos: Vec3,
        ball_relative_vel: Vec3,
        game_mode: GameMode,
        mutator_config: &MutatorConfig,
        tick_count: u64,
    ) -> (f32, f32) {
        // Update ball hit info
        self.internal_state.ball_hit_info = BallHitInfo {
            is_valid: true,
            car_id: self.id,
            relative_pos_on_ball: ball_relative_pos,
            ball_pos: self.internal_state.phys_state.pos + ball_relative_pos,
            extra_hit_vel: Vec3::ZERO, // TODO: Calculate based on car movement
            tick_count_when_hit: tick_count,
            tick_count_when_extra_impulse_applied: tick_count,
        };
        
        // Return friction and restitution for the collision
        (mutator_config.ball_car_friction, mutator_config.ball_car_restitution)
    }
    
    /// Handles collision with another car.
    pub fn on_car_collision(
        &mut self,
        other_car: &mut Car,
        contact_point: Vec3,
        contact_normal: Vec3,
        mutator_config: &MutatorConfig,
        tick_count: u64,
    ) {
        // Update car contact info
        self.internal_state.car_contact.other_car_id = other_car.id;
        self.internal_state.car_contact.cooldown_timer = rl_const::CAR_CAR_COLLISION_COOLDOWN;
        
        // TODO: Implement bump/demo logic based on relative velocities
    }
    
    /// Handles collision with the world.
    pub fn on_world_collision(&mut self, contact_normal: Vec3) {
        self.internal_state.world_contact.has_contact = true;
        self.internal_state.world_contact.contact_normal = contact_normal;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    
    fn create_test_physics_world() -> (RigidBodySet, ColliderSet, QueryPipeline) {
        (RigidBodySet::new(), ColliderSet::new(), QueryPipeline::new())
    }
    
    #[test]
    fn test_car_creation() {
        let (mut rigid_body_set, mut collider_set, _) = create_test_physics_world();
        let config = CarConfig::octane();
        
        let car = Car::new(
            1,
            Team::Blue,
            config,
            GameMode::Soccar,
            &mut rigid_body_set,
            &mut collider_set,
        );
        
        assert_eq!(car.id, 1);
        assert_eq!(car.team, Team::Blue);
        assert_eq!(car.config.car_type, crate::sim::CarType::Octane);
    }
    
    #[test]
    fn test_car_state_sync() {
        let (mut rigid_body_set, mut collider_set, _) = create_test_physics_world();
        let config = CarConfig::octane();
        
        let mut car = Car::new(
            1,
            Team::Blue,
            config,
            GameMode::Soccar,
            &mut rigid_body_set,
            &mut collider_set,
        );
        
        // Test getting initial state
        let initial_state = car.get_state(&rigid_body_set);
        assert_relative_eq!(initial_state.phys_state.pos.z, rl_const::CAR_SPAWN_REST_Z, epsilon = 0.1);
        
        // Test setting new state
        let new_state = CarState::with_pos_vel(
            Vec3::new(100.0, 200.0, 300.0),
            Vec3::new(10.0, 20.0, 30.0),
        );
        car.set_state(new_state, &mut rigid_body_set);
        
        let updated_state = car.get_state(&rigid_body_set);
        assert_relative_eq!(updated_state.phys_state.pos.x, 100.0, epsilon = 0.1);
        assert_relative_eq!(updated_state.phys_state.pos.y, 200.0, epsilon = 0.1);
        assert_relative_eq!(updated_state.phys_state.pos.z, 300.0, epsilon = 0.1);
    }
    
    #[test]
    fn test_car_demolish_and_respawn() {
        let (mut rigid_body_set, mut collider_set, _) = create_test_physics_world();
        let config = CarConfig::octane();
        
        let mut car = Car::new(
            1,
            Team::Blue,
            config,
            GameMode::Soccar,
            &mut rigid_body_set,
            &mut collider_set,
        );
        
        // Test demolish
        car.demolish(3.0);
        assert!(car.internal_state.is_demoed);
        assert_eq!(car.internal_state.demo_respawn_timer, 3.0);
        
        // Test respawn
        car.respawn(GameMode::Soccar, Some(0), 33.0, &mut rigid_body_set);
        assert!(!car.internal_state.is_demoed);
        assert_eq!(car.internal_state.boost, 33.0);
    }
}