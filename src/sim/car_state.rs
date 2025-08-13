//! Car state representation including physics and gameplay state.
//! 
//! This module defines the `CarState` struct and `Team` enum for tracking
//! all car-specific state information during simulation.

use crate::math::Vec3;
use crate::rl_const;
use crate::sim::{PhysState, CarControls, BallHitInfo};
use serde::{Deserialize, Serialize};

/// Team enumeration matching the C++ implementation
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(u8)]
pub enum Team {
    Blue = 0,
    Orange = 1,
}

impl Default for Team {
    fn default() -> Self {
        Self::Blue
    }
}

impl Team {
    /// Returns the opposite team
    #[inline]
    pub fn opposite(self) -> Self {
        match self {
            Team::Blue => Team::Orange,
            Team::Orange => Team::Blue,
        }
    }
    
    /// Returns the team based on Y coordinate (negative = blue, positive = orange)
    #[inline]
    pub fn from_y(y: f32) -> Self {
        if y < 0.0 {
            Team::Blue
        } else {
            Team::Orange
        }
    }
    
    /// Returns -1 for blue team, 1 for orange team (useful for coordinate calculations)
    #[inline]
    pub fn sign(self) -> f32 {
        match self {
            Team::Blue => -1.0,
            Team::Orange => 1.0,
        }
    }
}

/// World contact information for the car
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct WorldContact {
    /// Whether the car is in contact with the world (walls, ground, ceiling)
    pub has_contact: bool,
    
    /// Normal vector of the contact surface
    pub contact_normal: Vec3,
}

impl WorldContact {
    /// Creates a new WorldContact with no contact
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }
    
    /// Creates a WorldContact with the specified contact normal
    #[inline]
    pub fn with_normal(contact_normal: Vec3) -> Self {
        Self {
            has_contact: true,
            contact_normal,
        }
    }
    
    /// Clears the contact information
    #[inline]
    pub fn clear(&mut self) {
        self.has_contact = false;
        self.contact_normal = Vec3::zero();
    }
}

/// Car-to-car contact information
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct CarContact {
    /// ID of the other car that was contacted (0 = no contact)
    pub other_car_id: u32,
    
    /// Cooldown timer until next collision can be registered
    pub cooldown_timer: f32,
}

impl CarContact {
    /// Creates a new CarContact with no contact
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }
    
    /// Creates a CarContact with the specified other car ID
    #[inline]
    pub fn with_other_car(other_car_id: u32, cooldown_timer: f32) -> Self {
        Self {
            other_car_id,
            cooldown_timer,
        }
    }
    
    /// Returns true if there is an active contact
    #[inline]
    pub fn has_contact(&self) -> bool {
        self.other_car_id != 0
    }
    
    /// Clears the contact information
    #[inline]
    pub fn clear(&mut self) {
        self.other_car_id = 0;
        self.cooldown_timer = 0.0;
    }
    
    /// Updates the cooldown timer by the given delta time
    #[inline]
    pub fn update_cooldown(&mut self, dt: f32) {
        if self.cooldown_timer > 0.0 {
            self.cooldown_timer -= dt;
            if self.cooldown_timer <= 0.0 {
                self.clear();
            }
        }
    }
}

/// Complete car state including physics and all gameplay-related state.
/// 
/// This struct extends PhysState with car-specific data and matches the
/// C++ CarState implementation exactly, including all complex state tracking
/// for jumps, flips, boosts, and contacts.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CarState {
    /// Base physical state (position, rotation, velocities)
    #[serde(flatten)]
    pub phys_state: PhysState,
    
    /// Incremented every update, reset when SetState() is called.
    /// Used for telling if a stateset occurred.
    /// Not serialized in the C++ version.
    #[serde(skip)]
    pub tick_count_since_update: u64,
    
    /// True if 3 or more wheels have contact with the ground
    pub is_on_ground: bool,
    
    /// Whether each of the 4 wheels have contact.
    /// First two are front wheels.
    /// If your car has 3 wheels, the 4th bool will always be false.
    pub wheels_with_contact: [bool; 4],
    
    /// Whether we jumped to get into the air.
    /// Can be false while airborne if we left the ground with a flip reset.
    pub has_jumped: bool,
    
    /// True if we have double jumped and are still in the air.
    /// NOTE: Flips DO NOT COUNT as double jumps! This is not RLBot.
    pub has_double_jumped: bool,
    
    /// True if we are in the air and (have flipped or are currently flipping)
    pub has_flipped: bool,
    
    /// Relative torque direction of the flip.
    /// Forward flip will have positive Y.
    pub flip_rel_torque: Vec3,
    
    /// When currently jumping, the time since we started jumping, else 0
    pub jump_time: f32,
    
    /// When currently flipping, the time since we started flipping, else 0
    pub flip_time: f32,
    
    /// True during a flip (not an auto-flip, and not after a flip)
    pub is_flipping: bool,
    
    /// True during a jump
    pub is_jumping: bool,
    
    /// Total time spent in the air
    pub air_time: f32,
    
    /// Time spent in the air once !is_jumping.
    /// If we never jumped, it is 0.
    pub air_time_since_jump: f32,
    
    /// Boost amount (0 to 100)
    pub boost: f32,
    
    /// Used for recharge boost, counts up from 0 on spawn (in seconds)
    pub time_since_boosted: f32,
    
    /// True if we boosted that tick.
    /// There exists a minimum boosting time, thus why we must track boosting time.
    pub is_boosting: bool,
    
    /// Time spent boosting continuously
    pub boosting_time: f32,
    
    /// True if the car is currently supersonic
    pub is_supersonic: bool,
    
    /// Time spent supersonic, for checking with the supersonic maintain time
    pub supersonic_time: f32,
    
    /// This is a state variable due to the rise/fall rate of handbrake inputs
    pub handbrake_val: f32,
    
    /// True if the car is currently auto-flipping to land right-side up
    pub is_auto_flipping: bool,
    
    /// Counts down when auto-flipping
    pub auto_flip_timer: f32,
    
    /// Scale factor for auto-flip torque
    pub auto_flip_torque_scale: f32,
    
    /// Contact information with world surfaces
    pub world_contact: WorldContact,
    
    /// Contact information with other cars
    pub car_contact: CarContact,
    
    /// Whether the car is currently demolished
    pub is_demoed: bool,
    
    /// Time until respawn after being demolished
    pub demo_respawn_timer: f32,
    
    /// Information about the last ball hit
    pub ball_hit_info: BallHitInfo,
    
    /// Controls from the last tick, set after simulation
    pub last_controls: CarControls,
}

impl Default for CarState {
    fn default() -> Self {
        Self {
            phys_state: PhysState::with_pos(Vec3::new(0.0, 0.0, rl_const::CAR_SPAWN_REST_Z)),
            tick_count_since_update: 0,
            is_on_ground: true,
            wheels_with_contact: [false; 4],
            has_jumped: false,
            has_double_jumped: false,
            has_flipped: false,
            flip_rel_torque: Vec3::zero(),
            jump_time: 0.0,
            flip_time: 0.0,
            is_flipping: false,
            is_jumping: false,
            air_time: 0.0,
            air_time_since_jump: 0.0,
            boost: rl_const::BOOST_SPAWN_AMOUNT,
            time_since_boosted: 0.0,
            is_boosting: false,
            boosting_time: 0.0,
            is_supersonic: false,
            supersonic_time: 0.0,
            handbrake_val: 0.0,
            is_auto_flipping: false,
            auto_flip_timer: 0.0,
            auto_flip_torque_scale: 0.0,
            world_contact: WorldContact::new(),
            car_contact: CarContact::new(),
            is_demoed: false,
            demo_respawn_timer: 0.0,
            ball_hit_info: BallHitInfo::new(),
            last_controls: CarControls::new(),
        }
    }
}

impl CarState {
    /// Creates a new CarState with default values
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }
    
    /// Creates a CarState with specified position
    #[inline]
    pub fn with_pos(pos: Vec3) -> Self {
        Self {
            phys_state: PhysState::with_pos(pos),
            ..Default::default()
        }
    }
    
    /// Creates a CarState for spawning at a specific position with rotation
    #[inline]
    pub fn spawn_at(pos: Vec3, yaw: f32) -> Self {
        let rot_mat = crate::math::RotMat::from_euler(yaw, 0.0, 0.0);
        let mut phys_state = PhysState::with_pos(pos);
        phys_state.rot_mat = rot_mat;
        
        Self {
            phys_state,
            ..Default::default()
        }
    }
    
    /// Returns true if the car is currently able to jump, double-jump, or flip.
    /// 
    /// This matches the C++ `HasFlipOrJump()` method exactly.
    pub fn has_flip_or_jump(&self) -> bool {
        if self.is_on_ground {
            // On ground: can always jump
            true
        } else {
            // In air: can flip/double jump if we haven't done both
            !self.has_double_jumped || !self.has_flipped
        }
    }
    
    /// Returns true if we currently have a flip, and got it from a flip reset (instead of a jump).
    /// 
    /// This matches the C++ `HasFlipReset()` method exactly.
    pub fn has_flip_reset(&self) -> bool {
        !self.is_on_ground && !self.has_jumped && self.has_flip_or_jump()
    }
    
    /// Returns true if we are in the air, and became airborne from a flip reset.
    /// This returns true regardless of whether or not we still have the flip.
    /// 
    /// This matches the C++ `GotFlipReset()` method exactly.
    pub fn got_flip_reset(&self) -> bool {
        !self.is_on_ground && !self.has_jumped
    }
    
    /// Returns the number of wheels currently in contact with the ground
    #[inline]
    pub fn wheels_in_contact_count(&self) -> u32 {
        self.wheels_with_contact.iter().map(|&contact| contact as u32).sum()
    }
    
    /// Returns true if the car is currently airborne
    #[inline]
    pub fn is_airborne(&self) -> bool {
        !self.is_on_ground
    }
    
    /// Returns the car's forward speed (velocity projected onto forward direction)
    #[inline]
    pub fn forward_speed(&self) -> f32 {
        self.phys_state.vel.dot(self.phys_state.forward())
    }
    
    /// Returns the car's rightward speed (velocity projected onto right direction)
    #[inline]
    pub fn right_speed(&self) -> f32 {
        self.phys_state.vel.dot(self.phys_state.right())
    }
    
    /// Returns the car's upward speed (velocity projected onto up direction)
    #[inline]
    pub fn up_speed(&self) -> f32 {
        self.phys_state.vel.dot(self.phys_state.up())
    }
    
    /// Returns true if the car has boost available
    #[inline]
    pub fn has_boost(&self) -> bool {
        self.boost > 0.0
    }
    
    /// Returns true if the car is at maximum boost
    #[inline]
    pub fn is_boost_full(&self) -> bool {
        self.boost >= rl_const::BOOST_MAX
    }
    
    /// Returns the boost percentage (0.0 to 1.0)
    #[inline]
    pub fn boost_percentage(&self) -> f32 {
        self.boost / rl_const::BOOST_MAX
    }
    
    /// Sets the boost amount, clamping to valid range
    #[inline]
    pub fn set_boost(&mut self, amount: f32) {
        self.boost = amount.clamp(0.0, rl_const::BOOST_MAX);
    }
    
    /// Adds boost amount, clamping to valid range
    #[inline]
    pub fn add_boost(&mut self, amount: f32) {
        self.set_boost(self.boost + amount);
    }
    
    /// Consumes boost amount, clamping to valid range
    #[inline]
    pub fn consume_boost(&mut self, amount: f32) {
        self.set_boost(self.boost - amount);
    }
    
    /// Returns true if the car can be demolished (not already demoed and not respawning)
    #[inline]
    pub fn can_be_demoed(&self) -> bool {
        !self.is_demoed
    }
    
    /// Demolishes the car with the specified respawn delay
    pub fn demolish(&mut self, respawn_delay: f32) {
        self.is_demoed = true;
        self.demo_respawn_timer = respawn_delay;
        
        // Reset various state when demolished
        self.phys_state.vel = Vec3::zero();
        self.phys_state.ang_vel = Vec3::zero();
        self.is_boosting = false;
        self.boosting_time = 0.0;
        self.is_supersonic = false;
        self.supersonic_time = 0.0;
    }
    
    /// Returns true if the car is ready to respawn after being demolished
    #[inline]
    pub fn is_ready_to_respawn(&self) -> bool {
        self.is_demoed && self.demo_respawn_timer <= 0.0
    }
    
    /// Respawns the car, resetting demo state and various other states
    pub fn respawn(&mut self, spawn_pos: Vec3, spawn_yaw: f32, boost_amount: f32) {
        // Reset demo state
        self.is_demoed = false;
        self.demo_respawn_timer = 0.0;
        
        // Set spawn position and rotation
        self.phys_state.pos = spawn_pos;
        self.phys_state.rot_mat = crate::math::RotMat::from_euler(spawn_yaw, 0.0, 0.0);
        self.phys_state.vel = Vec3::zero();
        self.phys_state.ang_vel = Vec3::zero();
        
        // Reset movement state
        self.is_on_ground = true;
        self.wheels_with_contact = [true, true, true, false]; // Assume 3-wheel contact on spawn
        self.has_jumped = false;
        self.has_double_jumped = false;
        self.has_flipped = false;
        self.flip_rel_torque = Vec3::zero();
        self.jump_time = 0.0;
        self.flip_time = 0.0;
        self.is_flipping = false;
        self.is_jumping = false;
        self.air_time = 0.0;
        self.air_time_since_jump = 0.0;
        
        // Reset boost and supersonic state
        self.set_boost(boost_amount);
        self.time_since_boosted = 0.0;
        self.is_boosting = false;
        self.boosting_time = 0.0;
        self.is_supersonic = false;
        self.supersonic_time = 0.0;
        
        // Reset other state
        self.handbrake_val = 0.0;
        self.is_auto_flipping = false;
        self.auto_flip_timer = 0.0;
        self.auto_flip_torque_scale = 0.0;
        self.world_contact.clear();
        self.car_contact.clear();
        self.ball_hit_info.invalidate();
    }
    
    /// Gets a copy of this state rotated 180 degrees around Z axis (for team perspective)
    pub fn get_inverted_y(&self) -> Self {
        Self {
            phys_state: self.phys_state.get_inverted_y(),
            tick_count_since_update: self.tick_count_since_update,
            is_on_ground: self.is_on_ground,
            wheels_with_contact: self.wheels_with_contact,
            has_jumped: self.has_jumped,
            has_double_jumped: self.has_double_jumped,
            has_flipped: self.has_flipped,
            flip_rel_torque: Vec3::new(
                -self.flip_rel_torque.x,
                -self.flip_rel_torque.y,
                self.flip_rel_torque.z,
            ),
            jump_time: self.jump_time,
            flip_time: self.flip_time,
            is_flipping: self.is_flipping,
            is_jumping: self.is_jumping,
            air_time: self.air_time,
            air_time_since_jump: self.air_time_since_jump,
            boost: self.boost,
            time_since_boosted: self.time_since_boosted,
            is_boosting: self.is_boosting,
            boosting_time: self.boosting_time,
            is_supersonic: self.is_supersonic,
            supersonic_time: self.supersonic_time,
            handbrake_val: self.handbrake_val,
            is_auto_flipping: self.is_auto_flipping,
            auto_flip_timer: self.auto_flip_timer,
            auto_flip_torque_scale: self.auto_flip_torque_scale,
            world_contact: WorldContact {
                has_contact: self.world_contact.has_contact,
                contact_normal: Vec3::new(
                    -self.world_contact.contact_normal.x,
                    -self.world_contact.contact_normal.y,
                    self.world_contact.contact_normal.z,
                ),
            },
            car_contact: self.car_contact, // Car contact doesn't need inversion
            is_demoed: self.is_demoed,
            demo_respawn_timer: self.demo_respawn_timer,
            ball_hit_info: self.ball_hit_info, // BallHitInfo handles its own inversion if needed
            last_controls: self.last_controls, // Controls don't need inversion
        }
    }
}

// Implement std::ops::Deref to access PhysState fields directly
impl std::ops::Deref for CarState {
    type Target = PhysState;
    
    fn deref(&self) -> &Self::Target {
        &self.phys_state
    }
}

impl std::ops::DerefMut for CarState {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.phys_state
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use std::f32::consts::FRAC_PI_2;
    
    #[test]
    fn test_team() {
        assert_eq!(Team::Blue.opposite(), Team::Orange);
        assert_eq!(Team::Orange.opposite(), Team::Blue);
        
        assert_eq!(Team::from_y(-100.0), Team::Blue);
        assert_eq!(Team::from_y(100.0), Team::Orange);
        assert_eq!(Team::from_y(0.0), Team::Orange);
        
        assert_eq!(Team::Blue.sign(), -1.0);
        assert_eq!(Team::Orange.sign(), 1.0);
    }
    
    #[test]
    fn test_world_contact() {
        let mut contact = WorldContact::new();
        assert!(!contact.has_contact);
        
        let normal = Vec3::new(0.0, 0.0, 1.0);
        contact = WorldContact::with_normal(normal);
        assert!(contact.has_contact);
        assert_eq!(contact.contact_normal, normal);
        
        contact.clear();
        assert!(!contact.has_contact);
        assert_eq!(contact.contact_normal, Vec3::zero());
    }
    
    #[test]
    fn test_car_contact() {
        let mut contact = CarContact::new();
        assert!(!contact.has_contact());
        
        contact = CarContact::with_other_car(42, 1.0);
        assert!(contact.has_contact());
        assert_eq!(contact.other_car_id, 42);
        assert_eq!(contact.cooldown_timer, 1.0);
        
        contact.update_cooldown(0.5);
        assert_eq!(contact.cooldown_timer, 0.5);
        assert!(contact.has_contact());
        
        contact.update_cooldown(0.6);
        assert!(!contact.has_contact());
        assert_eq!(contact.other_car_id, 0);
    }
    
    #[test]
    fn test_car_state_creation() {
        let state = CarState::new();
        assert_eq!(state.phys_state.pos.z, rl_const::CAR_SPAWN_REST_Z);
        assert!(state.is_on_ground);
        assert_eq!(state.boost, rl_const::BOOST_SPAWN_AMOUNT);
        assert!(!state.has_jumped);
        assert!(!state.has_double_jumped);
        assert!(!state.has_flipped);
    }
    
    #[test]
    fn test_spawn_at() {
        let pos = Vec3::new(100.0, 200.0, 50.0);
        let yaw = FRAC_PI_2;
        let state = CarState::spawn_at(pos, yaw);
        
        assert_eq!(state.phys_state.pos, pos);
        // Forward should be pointing in Y direction after 90-degree yaw
        assert_relative_eq!(state.phys_state.forward().y, 1.0, epsilon = 1e-6);
        assert_relative_eq!(state.phys_state.forward().x, 0.0, epsilon = 1e-6);
    }
    
    #[test]
    fn test_has_flip_or_jump() {
        let mut state = CarState::new();
        
        // On ground: always has flip/jump
        assert!(state.is_on_ground);
        assert!(state.has_flip_or_jump());
        
        // In air without jumping or flipping: has flip/jump (flip reset)
        state.is_on_ground = false;
        assert!(state.has_flip_or_jump());
        
        // In air, has jumped but not flipped: has flip
        state.has_jumped = true;
        assert!(state.has_flip_or_jump());
        
        // In air, has flipped but not double jumped: has double jump
        state.has_jumped = false;
        state.has_flipped = true;
        assert!(state.has_flip_or_jump());
        
        // In air, has both jumped/double jumped and flipped: no more abilities
        state.has_jumped = true;
        state.has_double_jumped = true;
        state.has_flipped = true;
        assert!(!state.has_flip_or_jump());
    }
    
    #[test]
    fn test_has_flip_reset() {
        let mut state = CarState::new();
        
        // On ground: no flip reset
        assert!(!state.has_flip_reset());
        
        // In air without jumping: has flip reset
        state.is_on_ground = false;
        assert!(state.has_flip_reset());
        
        // In air but has jumped: no flip reset
        state.has_jumped = true;
        assert!(!state.has_flip_reset());
    }
    
    #[test]
    fn test_got_flip_reset() {
        let mut state = CarState::new();
        
        // On ground: no flip reset
        assert!(!state.got_flip_reset());
        
        // In air without jumping: got flip reset
        state.is_on_ground = false;
        assert!(state.got_flip_reset());
        
        // In air but has jumped: didn't get flip reset
        state.has_jumped = true;
        assert!(!state.got_flip_reset());
    }
    
    #[test]
    fn test_wheels_in_contact() {
        let mut state = CarState::new();
        assert_eq!(state.wheels_in_contact_count(), 0);
        
        state.wheels_with_contact[0] = true;
        state.wheels_with_contact[2] = true;
        assert_eq!(state.wheels_in_contact_count(), 2);
        
        state.wheels_with_contact[1] = true;
        state.wheels_with_contact[3] = true;
        assert_eq!(state.wheels_in_contact_count(), 4);
    }
    
    #[test]
    fn test_directional_speeds() {
        let mut state = CarState::new();
        
        // Set velocity and rotation
        state.phys_state.vel = Vec3::new(10.0, 20.0, 30.0);
        state.phys_state.rot_mat = crate::math::RotMat::identity();
        
        assert_relative_eq!(state.forward_speed(), 10.0); // Forward is X
        assert_relative_eq!(state.right_speed(), 20.0);   // Right is Y
        assert_relative_eq!(state.up_speed(), 30.0);      // Up is Z
    }
    
    #[test]
    fn test_boost_management() {
        let mut state = CarState::new();
        
        assert!(state.has_boost());
        assert!(!state.is_boost_full());
        assert_relative_eq!(state.boost_percentage(), 1.0 / 3.0);
        
        state.set_boost(150.0); // Should clamp to 100
        assert_eq!(state.boost, rl_const::BOOST_MAX);
        assert!(state.is_boost_full());
        assert_eq!(state.boost_percentage(), 1.0);
        
        state.consume_boost(50.0);
        assert_eq!(state.boost, 50.0);
        assert!(state.has_boost());
        
        state.consume_boost(100.0); // Should clamp to 0
        assert_eq!(state.boost, 0.0);
        assert!(!state.has_boost());
        
        state.add_boost(25.0);
        assert_eq!(state.boost, 25.0);
    }
    
    #[test]
    fn test_demolish_and_respawn() {
        let mut state = CarState::new();
        state.phys_state.vel = Vec3::new(100.0, 200.0, 300.0);
        state.is_boosting = true;
        state.is_supersonic = true;
        
        assert!(state.can_be_demoed());
        assert!(!state.is_demoed);
        
        state.demolish(3.0);
        assert!(state.is_demoed);
        assert_eq!(state.demo_respawn_timer, 3.0);
        assert_eq!(state.phys_state.vel, Vec3::zero());
        assert!(!state.is_boosting);
        assert!(!state.is_supersonic);
        assert!(!state.can_be_demoed());
        assert!(!state.is_ready_to_respawn());
        
        // Simulate time passing
        state.demo_respawn_timer = 0.0;
        assert!(state.is_ready_to_respawn());
        
        let spawn_pos = Vec3::new(1000.0, 2000.0, 50.0);
        let spawn_yaw = FRAC_PI_2;
        state.respawn(spawn_pos, spawn_yaw, 50.0);
        
        assert!(!state.is_demoed);
        assert_eq!(state.demo_respawn_timer, 0.0);
        assert_eq!(state.phys_state.pos, spawn_pos);
        assert_eq!(state.boost, 50.0);
        assert!(state.is_on_ground);
        assert!(!state.has_jumped);
    }
    
    #[test]
    fn test_get_inverted_y() {
        let mut state = CarState::new();
        state.phys_state.pos = Vec3::new(100.0, 200.0, 300.0);
        state.phys_state.vel = Vec3::new(10.0, 20.0, 30.0);
        state.flip_rel_torque = Vec3::new(1.0, 2.0, 3.0);
        state.world_contact = WorldContact::with_normal(Vec3::new(0.5, 0.5, 0.707));
        
        let inverted = state.get_inverted_y();
        
        // Position and velocity should be inverted in X and Y
        assert_eq!(inverted.phys_state.pos, Vec3::new(-100.0, -200.0, 300.0));
        assert_eq!(inverted.phys_state.vel, Vec3::new(-10.0, -20.0, 30.0));
        
        // Flip torque should be inverted in X and Y
        assert_eq!(inverted.flip_rel_torque, Vec3::new(-1.0, -2.0, 3.0));
        
        // World contact normal should be inverted in X and Y
        assert_eq!(inverted.world_contact.contact_normal, Vec3::new(-0.5, -0.5, 0.707));
        
        // Other fields should be unchanged
        assert_eq!(inverted.boost, state.boost);
        assert_eq!(inverted.is_on_ground, state.is_on_ground);
    }
    
    #[test]
    fn test_deref() {
        let mut state = CarState::with_pos(Vec3::new(100.0, 200.0, 300.0));
        
        // Test deref to access PhysState fields
        assert_eq!(state.pos, Vec3::new(100.0, 200.0, 300.0));
        
        // Test deref_mut to modify PhysState fields
        state.pos.x = 150.0;
        assert_eq!(state.pos.x, 150.0);
        assert_eq!(state.phys_state.pos.x, 150.0);
    }
    
    #[test]
    fn test_serialization() {
        let state = CarState::spawn_at(Vec3::new(100.0, 200.0, 50.0), FRAC_PI_2);
        
        // Use JSON serialization for testing since bincode has issues with flattened structs
        let serialized = serde_json::to_string(&state).unwrap();
        let deserialized: CarState = serde_json::from_str(&serialized).unwrap();
        
        // Note: tick_count_since_update is not serialized
        assert_eq!(state.phys_state, deserialized.phys_state);
        assert_eq!(state.is_on_ground, deserialized.is_on_ground);
        assert_eq!(state.boost, deserialized.boost);
        assert_eq!(state.wheels_with_contact, deserialized.wheels_with_contact);
    }
}