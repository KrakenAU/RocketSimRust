//! Ball state representation for different game modes.
//! 
//! This module defines the `BallState` struct and related types for tracking
//! the ball's physical state and game mode specific information.

use crate::math::Vec3;
use crate::rl_const;
use crate::sim::PhysState;
use serde::{Deserialize, Serialize};

/// Ball shape types for different game modes
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BallShape {
    /// Sphere shape used in Soccar, Hoops, Heatseeker, and Dropshot
    Sphere,
    /// Puck shape used in Snowday (Hockey) mode
    Puck,
    /// Cube shape (currently unused but available for future modes)
    Cube,
}

impl Default for BallShape {
    fn default() -> Self {
        Self::Sphere
    }
}

impl BallShape {
    /// Returns the collision radius for this shape in the given game mode
    pub fn get_collision_radius(&self, game_mode: crate::sim::GameMode) -> f32 {
        match self {
            BallShape::Sphere => match game_mode {
                crate::sim::GameMode::Soccar => rl_const::BALL_COLLISION_RADIUS_SOCCAR,
                crate::sim::GameMode::Hoops => rl_const::BALL_COLLISION_RADIUS_HOOPS,
                crate::sim::GameMode::Dropshot => rl_const::BALL_COLLISION_RADIUS_DROPSHOT,
                crate::sim::GameMode::Heatseeker => rl_const::BALL_COLLISION_RADIUS_SOCCAR,
                crate::sim::GameMode::Snowday => rl_const::snowday::PUCK_RADIUS,
                crate::sim::GameMode::TheVoid => rl_const::BALL_COLLISION_RADIUS_SOCCAR,
            },
            BallShape::Puck => rl_const::snowday::PUCK_RADIUS,
            BallShape::Cube => rl_const::BALL_COLLISION_RADIUS_SOCCAR, // Default to sphere radius
        }
    }
}

/// Heatseeker-specific ball information
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct HeatseekerInfo {
    /// Which net the ball should seek towards (0 = no target, -1 = blue goal, 1 = orange goal)
    pub y_target_dir: f32,
    
    /// Current target speed for homing behavior
    pub cur_target_speed: f32,
    
    /// Time since the ball was last hit by a car
    pub time_since_hit: f32,
}

impl HeatseekerInfo {
    /// Creates new HeatseekerInfo with default values
    #[inline]
    pub fn new() -> Self {
        Self {
            y_target_dir: 0.0,
            cur_target_speed: rl_const::heatseeker::INITIAL_TARGET_SPEED,
            time_since_hit: 0.0,
        }
    }
    
    /// Creates HeatseekerInfo with specified target direction
    #[inline]
    pub fn with_target_dir(y_target_dir: f32) -> Self {
        Self {
            y_target_dir,
            cur_target_speed: rl_const::heatseeker::INITIAL_TARGET_SPEED,
            time_since_hit: 0.0,
        }
    }
    
    /// Returns true if the ball is currently seeking a target
    #[inline]
    pub fn is_seeking(&self) -> bool {
        self.y_target_dir != 0.0
    }
    
    /// Returns true if seeking the blue goal
    #[inline]
    pub fn is_seeking_blue(&self) -> bool {
        self.y_target_dir < 0.0
    }
    
    /// Returns true if seeking the orange goal
    #[inline]
    pub fn is_seeking_orange(&self) -> bool {
        self.y_target_dir > 0.0
    }
}

/// Dropshot-specific ball information
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DropshotInfo {
    /// Charge level number, which controls the radius of damage when hitting tiles
    /// 1 = damages r=1 -> 1 tile
    /// 2 = damages r=2 -> 7 tiles  
    /// 3 = damages r=3 -> 19 tiles
    pub charge_level: i32,
    
    /// Accumulated hit force that resets when a tile is damaged
    pub accumulated_hit_force: f32,
    
    /// Which side of the field the ball can damage (0=none, -1=blue, 1=orange)
    pub y_target_dir: f32,
    
    /// Whether the ball has damaged tiles on this activation
    pub has_damaged: bool,
    
    /// Arena tick when the last damage occurred (only valid if has_damaged is true)
    pub last_damage_tick: u64,
}

impl Default for DropshotInfo {
    fn default() -> Self {
        Self {
            charge_level: 1,
            accumulated_hit_force: 0.0,
            y_target_dir: 0.0,
            has_damaged: false,
            last_damage_tick: 0,
        }
    }
}

impl DropshotInfo {
    /// Creates new DropshotInfo with default values
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }
    
    /// Returns true if the ball is charged and can damage tiles
    #[inline]
    pub fn is_charged(&self) -> bool {
        self.charge_level > 1
    }
    
    /// Returns true if the ball is super charged (level 3)
    #[inline]
    pub fn is_super_charged(&self) -> bool {
        self.charge_level >= 3
    }
    
    /// Returns true if the ball can damage the blue team's tiles
    #[inline]
    pub fn can_damage_blue(&self) -> bool {
        self.y_target_dir < 0.0
    }
    
    /// Returns true if the ball can damage the orange team's tiles
    #[inline]
    pub fn can_damage_orange(&self) -> bool {
        self.y_target_dir > 0.0
    }
    
    /// Returns the number of tiles this charge level can damage
    pub fn damage_radius(&self) -> i32 {
        match self.charge_level {
            1 => 1,   // 1 tile
            2 => 2,   // 7 tiles (r=2)
            3 => 3,   // 19 tiles (r=3)
            _ => 1,   // Default to minimum
        }
    }
    
    /// Updates charge level based on accumulated force
    pub fn update_charge_level(&mut self) {
        if self.accumulated_hit_force >= rl_const::dropshot::MIN_ABSORBED_FORCE_FOR_SUPERCHARGE {
            self.charge_level = 3;
        } else if self.accumulated_hit_force >= rl_const::dropshot::MIN_ABSORBED_FORCE_FOR_CHARGE {
            self.charge_level = 2;
        } else {
            self.charge_level = 1;
        }
    }
    
    /// Resets the accumulated force and charge level
    pub fn reset_charge(&mut self) {
        self.accumulated_hit_force = 0.0;
        self.charge_level = 1;
    }
    
    /// Marks that damage was dealt at the given tick
    pub fn mark_damage_dealt(&mut self, tick: u64) {
        self.has_damaged = true;
        self.last_damage_tick = tick;
        self.reset_charge();
    }
}

/// Complete ball state including physics and game mode specific information.
/// 
/// This struct extends PhysState with ball-specific data and matches the
/// C++ BallState implementation exactly.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BallState {
    /// Base physical state (position, rotation, velocities)
    #[serde(flatten)]
    pub phys_state: PhysState,
    
    /// Incremented every update, reset when SetState() is called.
    /// Used for telling if a stateset occurred.
    /// Not serialized in the C++ version.
    #[serde(skip)]
    pub tick_count_since_update: u64,
    
    /// Ball shape (sphere, puck, cube)
    pub shape: BallShape,
    
    /// Information about the last ball hit by a car
    pub last_hit_info: Option<crate::sim::BallHitInfo>,
    
    /// Heatseeker-specific information
    pub heatseeker_info: HeatseekerInfo,
    
    /// Dropshot-specific information  
    pub dropshot_info: DropshotInfo,
}

impl Default for BallState {
    fn default() -> Self {
        Self {
            phys_state: PhysState::with_pos(Vec3::new(0.0, 0.0, rl_const::BALL_REST_Z)),
            tick_count_since_update: 0,
            shape: BallShape::default(),
            last_hit_info: None,
            heatseeker_info: HeatseekerInfo::new(),
            dropshot_info: DropshotInfo::new(),
        }
    }
}

impl BallState {
    /// Creates a new BallState with the ball at rest position
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }
    
    /// Gets the current state (returns a copy of self for compatibility)
    #[inline]
    pub fn get_state(&self) -> BallState {
        *self
    }
    
    /// Gets the current update count
    #[inline]
    pub fn get_update_count(&self) -> u64 {
        self.tick_count_since_update
    }
    
    /// Creates a BallState for a specific game mode
    pub fn for_game_mode(game_mode: crate::sim::GameMode) -> Self {
        let mut state = Self::new();
        
        match game_mode {
            crate::sim::GameMode::Soccar => {
                state.shape = BallShape::Sphere;
            }
            crate::sim::GameMode::Hoops => {
                state.shape = BallShape::Sphere;
                // Hoops ball starts higher
                state.phys_state.pos.z = rl_const::BALL_REST_Z + 100.0;
            }
            crate::sim::GameMode::Heatseeker => {
                state.shape = BallShape::Sphere;
                state.phys_state.pos = rl_const::heatseeker::BALL_START_POS;
                state.phys_state.vel = rl_const::heatseeker::BALL_START_VEL;
                state.heatseeker_info.y_target_dir = 1.0; // Start seeking orange goal
            }
            crate::sim::GameMode::Snowday => {
                state.shape = BallShape::Puck;
                // Puck stays on ground
                state.phys_state.pos.z = rl_const::snowday::PUCK_HEIGHT / 2.0;
            }
            crate::sim::GameMode::Dropshot => {
                state.shape = BallShape::Sphere;
            }
            crate::sim::GameMode::TheVoid => {
                state.shape = BallShape::Sphere;
            }
        }
        
        state
    }
    
    /// Creates a BallState with specified position
    #[inline]
    pub fn with_pos(pos: Vec3) -> Self {
        Self {
            phys_state: PhysState::with_pos(pos),
            ..Default::default()
        }
    }
    
    /// Creates a BallState with specified position and velocity
    #[inline]
    pub fn with_pos_vel(pos: Vec3, vel: Vec3) -> Self {
        let mut phys_state = PhysState::with_pos(pos);
        phys_state.vel = vel;
        Self {
            phys_state,
            ..Default::default()
        }
    }
    
    /// Returns the collision radius for this ball in the given game mode
    #[inline]
    pub fn get_collision_radius(&self, game_mode: crate::sim::GameMode) -> f32 {
        self.shape.get_collision_radius(game_mode)
    }
    
    /// Returns true if this is a sphere (not puck or cube)
    #[inline]
    pub fn is_sphere(&self) -> bool {
        matches!(self.shape, BallShape::Sphere)
    }
    
    /// Returns true if this is a puck (Snowday mode)
    #[inline]
    pub fn is_puck(&self) -> bool {
        matches!(self.shape, BallShape::Puck)
    }
    
    /// Returns true if this is a cube
    #[inline]
    pub fn is_cube(&self) -> bool {
        matches!(self.shape, BallShape::Cube)
    }
    
    /// Gets the ball's speed (magnitude of velocity)
    #[inline]
    pub fn speed(&self) -> f32 {
        self.phys_state.speed()
    }
    
    /// Gets the ball's angular speed (magnitude of angular velocity)
    #[inline]
    pub fn ang_speed(&self) -> f32 {
        self.phys_state.ang_speed()
    }
    
    /// Compares this ball state with another within specified tolerances.
    /// 
    /// This matches the C++ `Matches` method for determining if two ball states
    /// are close enough to be considered equivalent.
    pub fn matches(
        &self,
        other: &BallState,
        margin_pos: f32,
        margin_vel: f32,
        margin_ang_vel: f32,
    ) -> bool {
        let pos_diff = self.phys_state.pos.dist(other.phys_state.pos);
        let vel_diff = self.phys_state.vel.dist(other.phys_state.vel);
        let ang_vel_diff = self.phys_state.ang_vel.dist(other.phys_state.ang_vel);
        
        pos_diff <= margin_pos && vel_diff <= margin_vel && ang_vel_diff <= margin_ang_vel
    }
    
    /// Matches with default tolerances (same as C++ default parameters)
    #[inline]
    pub fn matches_default(&self, other: &BallState) -> bool {
        self.matches(other, 0.8, 0.4, 0.02)
    }
    
    /// Gets a copy of this state rotated 180 degrees around Z axis
    pub fn get_inverted_y(&self) -> Self {
        Self {
            phys_state: self.phys_state.get_inverted_y(),
            tick_count_since_update: self.tick_count_since_update,
            shape: self.shape,
            last_hit_info: self.last_hit_info, // Hit info doesn't need inversion
            heatseeker_info: HeatseekerInfo {
                y_target_dir: -self.heatseeker_info.y_target_dir,
                cur_target_speed: self.heatseeker_info.cur_target_speed,
                time_since_hit: self.heatseeker_info.time_since_hit,
            },
            dropshot_info: DropshotInfo {
                charge_level: self.dropshot_info.charge_level,
                accumulated_hit_force: self.dropshot_info.accumulated_hit_force,
                y_target_dir: -self.dropshot_info.y_target_dir,
                has_damaged: self.dropshot_info.has_damaged,
                last_damage_tick: self.dropshot_info.last_damage_tick,
            },
        }
    }
}

// Implement std::ops::Deref to access PhysState fields directly
impl std::ops::Deref for BallState {
    type Target = PhysState;
    
    fn deref(&self) -> &Self::Target {
        &self.phys_state
    }
}

impl std::ops::DerefMut for BallState {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.phys_state
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    
    #[test]
    fn test_ball_shape_collision_radius() {
        let sphere = BallShape::Sphere;
        let puck = BallShape::Puck;
        
        assert_eq!(
            sphere.get_collision_radius(crate::sim::GameMode::Soccar),
            rl_const::BALL_COLLISION_RADIUS_SOCCAR
        );
        assert_eq!(
            sphere.get_collision_radius(crate::sim::GameMode::Hoops),
            rl_const::BALL_COLLISION_RADIUS_HOOPS
        );
        assert_eq!(
            puck.get_collision_radius(crate::sim::GameMode::Snowday),
            rl_const::snowday::PUCK_RADIUS
        );
    }
    
    #[test]
    fn test_heatseeker_info() {
        let mut info = HeatseekerInfo::new();
        assert!(!info.is_seeking());
        assert!(!info.is_seeking_blue());
        assert!(!info.is_seeking_orange());
        
        info.y_target_dir = -1.0;
        assert!(info.is_seeking());
        assert!(info.is_seeking_blue());
        assert!(!info.is_seeking_orange());
        
        info.y_target_dir = 1.0;
        assert!(info.is_seeking());
        assert!(!info.is_seeking_blue());
        assert!(info.is_seeking_orange());
    }
    
    #[test]
    fn test_dropshot_info() {
        let mut info = DropshotInfo::new();
        assert_eq!(info.charge_level, 1);
        assert!(!info.is_charged());
        assert!(!info.is_super_charged());
        assert_eq!(info.damage_radius(), 1);
        
        info.accumulated_hit_force = rl_const::dropshot::MIN_ABSORBED_FORCE_FOR_CHARGE;
        info.update_charge_level();
        assert_eq!(info.charge_level, 2);
        assert!(info.is_charged());
        assert!(!info.is_super_charged());
        assert_eq!(info.damage_radius(), 2);
        
        info.accumulated_hit_force = rl_const::dropshot::MIN_ABSORBED_FORCE_FOR_SUPERCHARGE;
        info.update_charge_level();
        assert_eq!(info.charge_level, 3);
        assert!(info.is_charged());
        assert!(info.is_super_charged());
        assert_eq!(info.damage_radius(), 3);
        
        info.mark_damage_dealt(1000);
        assert!(info.has_damaged);
        assert_eq!(info.last_damage_tick, 1000);
        assert_eq!(info.charge_level, 1);
        assert_eq!(info.accumulated_hit_force, 0.0);
    }
    
    #[test]
    fn test_ball_state_creation() {
        let state = BallState::new();
        assert_eq!(state.phys_state.pos.z, rl_const::BALL_REST_Z);
        assert_eq!(state.shape, BallShape::Sphere);
        assert_eq!(state.tick_count_since_update, 0);
    }
    
    #[test]
    fn test_ball_state_for_game_mode() {
        let soccar_state = BallState::for_game_mode(crate::sim::GameMode::Soccar);
        assert!(soccar_state.is_sphere());
        
        let snowday_state = BallState::for_game_mode(crate::sim::GameMode::Snowday);
        assert!(snowday_state.is_puck());
        assert_eq!(snowday_state.phys_state.pos.z, rl_const::snowday::PUCK_HEIGHT / 2.0);
        
        let heatseeker_state = BallState::for_game_mode(crate::sim::GameMode::Heatseeker);
        assert!(heatseeker_state.is_sphere());
        assert_eq!(heatseeker_state.phys_state.pos, rl_const::heatseeker::BALL_START_POS);
        assert_eq!(heatseeker_state.phys_state.vel, rl_const::heatseeker::BALL_START_VEL);
        assert!(heatseeker_state.heatseeker_info.is_seeking_orange());
    }
    
    #[test]
    fn test_ball_state_with_pos() {
        let pos = Vec3::new(100.0, 200.0, 300.0);
        let state = BallState::with_pos(pos);
        assert_eq!(state.phys_state.pos, pos);
    }
    
    #[test]
    fn test_ball_state_with_pos_vel() {
        let pos = Vec3::new(100.0, 200.0, 300.0);
        let vel = Vec3::new(10.0, 20.0, 30.0);
        let state = BallState::with_pos_vel(pos, vel);
        assert_eq!(state.phys_state.pos, pos);
        assert_eq!(state.phys_state.vel, vel);
    }
    
    #[test]
    fn test_ball_state_matches() {
        let state1 = BallState::with_pos_vel(
            Vec3::new(100.0, 200.0, 300.0),
            Vec3::new(10.0, 20.0, 30.0),
        );
        let state2 = BallState::with_pos_vel(
            Vec3::new(100.5, 200.3, 300.1),
            Vec3::new(10.2, 20.1, 30.0),
        );
        
        assert!(state1.matches(&state2, 1.0, 1.0, 1.0));
        assert!(!state1.matches(&state2, 0.1, 0.1, 0.1));
        assert!(state1.matches_default(&state1)); // Same state should always match
    }
    
    #[test]
    fn test_ball_state_get_inverted_y() {
        let mut state = BallState::with_pos_vel(
            Vec3::new(100.0, 200.0, 300.0),
            Vec3::new(10.0, 20.0, 30.0),
        );
        state.heatseeker_info.y_target_dir = 1.0;
        state.dropshot_info.y_target_dir = -1.0;
        
        let inverted = state.get_inverted_y();
        
        assert_eq!(inverted.phys_state.pos, Vec3::new(-100.0, -200.0, 300.0));
        assert_eq!(inverted.phys_state.vel, Vec3::new(-10.0, -20.0, 30.0));
        assert_eq!(inverted.heatseeker_info.y_target_dir, -1.0);
        assert_eq!(inverted.dropshot_info.y_target_dir, 1.0);
    }
    
    #[test]
    fn test_ball_state_deref() {
        let mut state = BallState::with_pos(Vec3::new(100.0, 200.0, 300.0));
        
        // Test deref to access PhysState fields
        assert_eq!(state.pos, Vec3::new(100.0, 200.0, 300.0));
        
        // Test deref_mut to modify PhysState fields
        state.pos.x = 150.0;
        assert_eq!(state.pos.x, 150.0);
        assert_eq!(state.phys_state.pos.x, 150.0);
    }
    
    #[test]
    fn test_serialization() {
        let state = BallState::for_game_mode(crate::sim::GameMode::Heatseeker);
        
        // Use JSON serialization for testing since bincode has issues with flattened structs
        let serialized = serde_json::to_string(&state).unwrap();
        let deserialized: BallState = serde_json::from_str(&serialized).unwrap();
        
        // Note: tick_count_since_update is not serialized
        assert_eq!(state.phys_state, deserialized.phys_state);
        assert_eq!(state.shape, deserialized.shape);
        assert_eq!(state.heatseeker_info, deserialized.heatseeker_info);
        assert_eq!(state.dropshot_info, deserialized.dropshot_info);
    }
}