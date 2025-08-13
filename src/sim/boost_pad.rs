//! Boost pad system implementation.
//!
//! This module provides the BoostPad struct that manages boost collection
//! mechanics, including collision detection with cars, cooldown timers,
//! and boost amount distribution.

use crate::math::Vec3;
use crate::rl_const;
use crate::rl_const::boost_pads::{
    BOOST_PAD_HEIGHT, BOOST_PAD_RADIUS_BIG, BOOST_PAD_RADIUS_SMALL,
    BOOST_AMOUNT_BIG, BOOST_AMOUNT_SMALL, COOLDOWN_BIG, COOLDOWN_SMALL
};
use crate::sim::{BoostPadConfig, BoostPadState, MutatorConfig};
use crate::sim::car::Car;
// use serde::{Deserialize, Serialize};  // For future serialization

/// A boost pad that cars can collect boost from.
///
/// BoostPads are static entities in the arena that provide boost to cars
/// when they drive over them. They have cooldown periods and can be either
/// small (12 boost) or big (100 boost) pads.
#[derive(Debug, Clone)]
pub struct BoostPad {
    /// Configuration for this boost pad (position, size, etc.)
    pub config: BoostPadConfig,
    
    /// Current state of the boost pad (active, cooldown, etc.)
    internal_state: BoostPadState,
    
    /// Collision detection bounds in world space
    collision_box: CollisionBox,
}

/// Simple axis-aligned bounding box for boost pad collision detection.
#[derive(Debug, Clone, Copy)]
struct CollisionBox {
    /// Minimum corner of the box
    min: Vec3,
    /// Maximum corner of the box
    max: Vec3,
}

impl CollisionBox {
    /// Creates a new collision box centered at the given position.
    fn new(center: Vec3, half_extents: Vec3) -> Self {
        Self {
            min: center - half_extents,
            max: center + half_extents,
        }
    }
    
    /// Tests if a point is inside this collision box.
    fn contains_point(&self, point: Vec3) -> bool {
        point.x >= self.min.x && point.x <= self.max.x &&
        point.y >= self.min.y && point.y <= self.max.y &&
        point.z >= self.min.z && point.z <= self.max.z
    }
    
    /// Tests if this box intersects with another box.
    fn intersects(&self, other: &CollisionBox) -> bool {
        self.min.x <= other.max.x && self.max.x >= other.min.x &&
        self.min.y <= other.max.y && self.max.y >= other.min.y &&
        self.min.z <= other.max.z && self.max.z >= other.min.z
    }
}

impl BoostPad {
    /// Creates a new BoostPad with the specified configuration.
    pub fn new(config: BoostPadConfig) -> Self {
        let collision_radius = if config.is_big {
            BOOST_PAD_RADIUS_BIG
        } else {
            BOOST_PAD_RADIUS_SMALL
        };
        
        let collision_height = BOOST_PAD_HEIGHT;
        let half_extents = Vec3::new(collision_radius, collision_radius, collision_height / 2.0);
        
        let collision_box = CollisionBox::new(
            Vec3::new(config.pos.x, config.pos.y, collision_height / 2.0),
            half_extents,
        );
        
        Self {
            config,
            internal_state: BoostPadState::default(),
            collision_box,
        }
    }
    
    /// Gets the current state of the boost pad.
    pub fn get_state(&self) -> BoostPadState {
        self.internal_state
    }
    
    /// Sets the state of the boost pad.
    pub fn set_state(&mut self, state: BoostPadState) {
        self.internal_state = state;
    }
    
    /// Returns true if the boost pad is currently active and can be collected.
    pub fn is_active(&self) -> bool {
        self.internal_state.is_active && self.internal_state.cooldown <= 0.0
    }
    
    /// Returns the amount of boost this pad provides when collected.
    pub fn get_boost_amount(&self) -> f32 {
        if self.config.is_big {
            BOOST_AMOUNT_BIG
        } else {
            BOOST_AMOUNT_SMALL
        }
    }
    
    /// Returns the cooldown time for this boost pad type.
    pub fn get_cooldown_time(&self) -> f32 {
        if self.config.is_big {
            COOLDOWN_BIG
        } else {
            COOLDOWN_SMALL
        }
    }
    
    /// Pre-tick update called before collision checking.
    pub fn pre_tick_update(&mut self, tick_time: f32) {
        // Update cooldown timer
        if self.internal_state.cooldown > 0.0 {
            self.internal_state.cooldown -= tick_time;
            if self.internal_state.cooldown <= 0.0 {
                self.internal_state.cooldown = 0.0;
                self.internal_state.is_active = true;
            }
        }
    }
    
    /// Checks for collision with a car and handles boost collection.
    pub fn check_collision(&mut self, car: &mut Car) -> bool {
        if !self.is_active() {
            return false;
        }
        
        // Skip if car is demoed
        if car.is_demoed() {
            return false;
        }
        
        // Skip if car already has full boost (for optimization)
        if car.get_boost() >= 100.0 {
            return false;
        }
        
        // Create collision box for the car
        let car_half_extents = Vec3::new(
            car.config.hitbox_size.x / 2.0,
            car.config.hitbox_size.y / 2.0,
            car.config.hitbox_size.z / 2.0,
        );
        let car_collision_box = CollisionBox::new(
            car.get_position() + car.config.hitbox_pos_offset,
            car_half_extents,
        );
        
        // Check for collision
        if self.collision_box.intersects(&car_collision_box) {
            // Collect boost
            self.collect_boost(car);
            return true;
        }
        
        false
    }
    
    /// Handles boost collection by a car.
    fn collect_boost(&mut self, car: &mut Car) {
        let boost_amount = self.get_boost_amount();
        
        // Add boost to car (clamped to maximum)
        car.add_boost(boost_amount);
        
        // Reset car's boost timer
        car.reset_boost_timer();
        
        // Deactivate boost pad and start cooldown
        self.internal_state.is_active = false;
        self.internal_state.cooldown = self.get_cooldown_time();
        
        // Track which car collected this pad
        self.internal_state.prev_locked_car_id = car.id;
        self.internal_state.cur_locked_car = None; // This would be a pointer in C++, we use ID instead
        
        // TODO: Add visual/audio effects for boost collection
    }
    
    /// Post-tick update called after collision checking.
    pub fn post_tick_update(&mut self, tick_time: f32, mutator_config: &MutatorConfig) {
        // Apply mutator modifications to cooldown based on pad type
        if self.internal_state.cooldown > 0.0 {
            let cooldown_modifier = if self.config.is_big {
                mutator_config.boost_pad_cooldown_big / self.get_cooldown_time()
            } else {
                mutator_config.boost_pad_cooldown_small / self.get_cooldown_time()
            };
            
            if cooldown_modifier != 1.0 {
                // Adjust cooldown based on mutator
                let cooldown_adjustment = tick_time * (1.0 - cooldown_modifier);
                self.internal_state.cooldown = (self.internal_state.cooldown - cooldown_adjustment).max(0.0);
            }
        }
        
        // Handle infinite boost mutator (cooldown of 0 means infinite)
        if (self.config.is_big && mutator_config.boost_pad_cooldown_big <= 0.0) ||
           (!self.config.is_big && mutator_config.boost_pad_cooldown_small <= 0.0) {
            // Infinite boost - pads are always active
            self.internal_state.is_active = true;
            self.internal_state.cooldown = 0.0;
        }
    }
    
    /// Gets the position of this boost pad.
    pub fn get_position(&self) -> Vec3 {
        self.config.pos
    }
    
    /// Returns true if this is a big boost pad.
    pub fn is_big(&self) -> bool {
        self.config.is_big
    }
    
    /// Returns true if this is a small boost pad.
    pub fn is_small(&self) -> bool {
        !self.config.is_big
    }
    
    /// Gets the visual radius for this boost pad (for rendering).
    pub fn get_visual_radius(&self) -> f32 {
        if self.config.is_big {
            BOOST_PAD_RADIUS_BIG
        } else {
            BOOST_PAD_RADIUS_SMALL
        }
    }
    
    /// Gets the collision box for this boost pad.
    pub fn get_collision_box(&self) -> (Vec3, Vec3) {
        (self.collision_box.min, self.collision_box.max)
    }
    
    /// Checks if a point is within the boost pad's collection area.
    pub fn contains_point(&self, point: Vec3) -> bool {
        self.collision_box.contains_point(point)
    }
    
    /// Forces the boost pad to become active (for debugging/testing).
    pub fn force_activate(&mut self) {
        self.internal_state.is_active = true;
        self.internal_state.cooldown = 0.0;
    }
    
    /// Forces the boost pad to start cooldown (for debugging/testing).
    pub fn force_cooldown(&mut self, cooldown_time: Option<f32>) {
        self.internal_state.is_active = false;
        self.internal_state.cooldown = cooldown_time.unwrap_or_else(|| self.get_cooldown_time());
    }
    
    /// Gets the remaining cooldown time.
    pub fn get_remaining_cooldown(&self) -> f32 {
        self.internal_state.cooldown
    }
    
    /// Gets the cooldown progress as a percentage (0.0 = just collected, 1.0 = ready).
    pub fn get_cooldown_progress(&self) -> f32 {
        let total_cooldown = self.get_cooldown_time();
        if total_cooldown <= 0.0 {
            1.0
        } else {
            1.0 - (self.internal_state.cooldown / total_cooldown).clamp(0.0, 1.0)
        }
    }
}

/// Helper function to create all boost pads for Soccar mode.
pub fn create_soccar_boost_pads() -> Vec<BoostPad> {
    let mut boost_pads = Vec::new();
    
    // Add small boost pads
    for &pos in &rl_const::BOOST_PADS_SMALL_SOCCAR {
        boost_pads.push(BoostPad::new(BoostPadConfig {
            pos,
            is_big: false,
        }));
    }
    
    // Add big boost pads
    for &pos in &rl_const::BOOST_PADS_BIG_SOCCAR {
        boost_pads.push(BoostPad::new(BoostPadConfig {
            pos,
            is_big: true,
        }));
    }
    
    boost_pads
}

/// Helper function to create all boost pads for Hoops mode.
pub fn create_hoops_boost_pads() -> Vec<BoostPad> {
    let mut boost_pads = Vec::new();
    
    // Add small boost pads
    for &pos in &rl_const::BOOST_PADS_SMALL_HOOPS {
        boost_pads.push(BoostPad::new(BoostPadConfig {
            pos,
            is_big: false,
        }));
    }
    
    // Add big boost pads
    for &pos in &rl_const::BOOST_PADS_BIG_HOOPS {
        boost_pads.push(BoostPad::new(BoostPadConfig {
            pos,
            is_big: true,
        }));
    }
    
    boost_pads
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{CarConfig, CarState, Team};
    use approx::assert_relative_eq;
    
    #[test]
    fn test_boost_pad_creation() {
        let config = BoostPadConfig {
            pos: Vec3::new(0.0, 0.0, 0.0),
            is_big: false,
        };
        
        let boost_pad = BoostPad::new(config);
        
        assert!(!boost_pad.is_big());
        assert!(boost_pad.is_small());
        assert!(boost_pad.is_active());
        assert_relative_eq!(boost_pad.get_boost_amount(), BOOST_AMOUNT_SMALL);
    }
    
    #[test]
    fn test_big_boost_pad() {
        let config = BoostPadConfig {
            pos: Vec3::new(0.0, 0.0, 0.0),
            is_big: true,
        };
        
        let boost_pad = BoostPad::new(config);
        
        assert!(boost_pad.is_big());
        assert!(!boost_pad.is_small());
        assert_relative_eq!(boost_pad.get_boost_amount(), BOOST_AMOUNT_BIG);
        assert_relative_eq!(boost_pad.get_cooldown_time(), COOLDOWN_BIG);
    }
    
    #[test]
    fn test_cooldown_mechanism() {
        let config = BoostPadConfig {
            pos: Vec3::new(0.0, 0.0, 0.0),
            is_big: false,
        };
        
        let mut boost_pad = BoostPad::new(config);
        
        // Initially active
        assert!(boost_pad.is_active());
        assert_eq!(boost_pad.get_remaining_cooldown(), 0.0);
        assert_eq!(boost_pad.get_cooldown_progress(), 1.0);
        
        // Force cooldown
        boost_pad.force_cooldown(Some(5.0));
        assert!(!boost_pad.is_active());
        assert_eq!(boost_pad.get_remaining_cooldown(), 5.0);
        assert_eq!(boost_pad.get_cooldown_progress(), 0.0);
        
        // Update cooldown
        boost_pad.pre_tick_update(1.0);
        assert!(!boost_pad.is_active());
        assert_eq!(boost_pad.get_remaining_cooldown(), 4.0);
        assert_relative_eq!(boost_pad.get_cooldown_progress(), 0.2, epsilon = 0.01);
        
        // Finish cooldown
        boost_pad.pre_tick_update(4.0);
        assert!(boost_pad.is_active());
        assert_eq!(boost_pad.get_remaining_cooldown(), 0.0);
        assert_eq!(boost_pad.get_cooldown_progress(), 1.0);
    }
    
    #[test]
    fn test_collision_detection() {
        let config = BoostPadConfig {
            pos: Vec3::new(0.0, 0.0, 0.0),
            is_big: false,
        };
        
        let boost_pad = BoostPad::new(config);
        
        // Test point inside
        assert!(boost_pad.contains_point(Vec3::new(0.0, 0.0, 10.0)));
        
        // Test point outside
        assert!(!boost_pad.contains_point(Vec3::new(1000.0, 1000.0, 1000.0)));
    }
    
    #[test]
    fn test_mutator_effects() {
        let config = BoostPadConfig {
            pos: Vec3::new(0.0, 0.0, 0.0),
            is_big: false,
        };
        
        let mut boost_pad = BoostPad::new(config);
        let mut mutator_config = MutatorConfig::default();
        
        // Set cooldown
        boost_pad.force_cooldown(Some(10.0));
        
        // Test faster cooldown
        mutator_config.boost_pad_cooldown_modifier = 0.5; // 50% faster
        boost_pad.post_tick_update(1.0, &mutator_config);
        assert_relative_eq!(boost_pad.get_remaining_cooldown(), 9.5, epsilon = 0.01);
        
        // Test infinite boost
        mutator_config.boost_pad_cooldown_modifier = 0.0;
        boost_pad.post_tick_update(1.0, &mutator_config);
        assert!(boost_pad.is_active());
        assert_eq!(boost_pad.get_remaining_cooldown(), 0.0);
    }
    
    #[test]
    fn test_soccar_boost_pad_creation() {
        let boost_pads = create_soccar_boost_pads();
        
        // Should have correct number of boost pads
        let expected_count = rl_const::BOOST_PADS_SMALL_SOCCAR.len() + rl_const::BOOST_PADS_BIG_SOCCAR.len();
        assert_eq!(boost_pads.len(), expected_count);
        
        // Check that big pads are actually big
        let big_pads: Vec<_> = boost_pads.iter().filter(|pad| pad.is_big()).collect();
        assert_eq!(big_pads.len(), rl_const::BOOST_PADS_BIG_SOCCAR.len());
        
        // Check that small pads are actually small
        let small_pads: Vec<_> = boost_pads.iter().filter(|pad| pad.is_small()).collect();
        assert_eq!(small_pads.len(), rl_const::BOOST_PADS_SMALL_SOCCAR.len());
    }
}