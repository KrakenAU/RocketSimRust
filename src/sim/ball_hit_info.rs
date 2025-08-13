//! Ball hit information for tracking car-ball interactions.
//! 
//! This module defines the `BallHitInfo` struct which stores information
//! about the last time a car hit the ball, used for extra impulse calculations.

use crate::math::Vec3;
use serde::{Deserialize, Serialize};

/// Information about the last ball hit by a car.
/// 
/// This struct matches the C++ BallHitInfo implementation exactly and is used
/// to track ball-car interactions for applying extra impulses and managing
/// hit timing constraints.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct BallHitInfo {
    /// If false, all other fields within this struct should not be trusted
    pub is_valid: bool,
    
    /// ID of the car that hit the ball
    pub car_id: u32,
    
    /// Position of the hit relative to the ball's position
    pub relative_pos_on_ball: Vec3,
    
    /// World position of the ball when the hit occurred
    pub ball_pos: Vec3,
    
    /// Extra velocity added to base collision velocity
    pub extra_hit_vel: Vec3,
    
    /// Arena tick count when the hit occurred
    pub tick_count_when_hit: u64,
    
    /// Arena tick count when the last extra ball-car hit impulse was applied.
    /// This is needed since the extra ball-car hit impulse cannot be applied
    /// on two consecutive ticks.
    pub tick_count_when_extra_impulse_applied: u64,
}

impl BallHitInfo {
    /// Creates a new invalid BallHitInfo
    #[inline]
    pub fn new() -> Self {
        Self {
            is_valid: false,
            car_id: u32::MAX,
            relative_pos_on_ball: Vec3::zero(),
            ball_pos: Vec3::zero(),
            extra_hit_vel: Vec3::zero(),
            tick_count_when_hit: u64::MAX,
            tick_count_when_extra_impulse_applied: u64::MAX,
        }
    }
    
    /// Creates a new valid BallHitInfo with the specified parameters
    #[inline]
    pub fn new_valid(
        car_id: u32,
        relative_pos_on_ball: Vec3,
        ball_pos: Vec3,
        extra_hit_vel: Vec3,
        tick_count_when_hit: u64,
    ) -> Self {
        Self {
            is_valid: true,
            car_id,
            relative_pos_on_ball,
            ball_pos,
            extra_hit_vel,
            tick_count_when_hit,
            tick_count_when_extra_impulse_applied: u64::MAX,
        }
    }
    
    /// Invalidates this hit info
    #[inline]
    pub fn invalidate(&mut self) {
        self.is_valid = false;
    }
    
    /// Returns true if this hit info is valid and can be used
    #[inline]
    pub fn is_valid(&self) -> bool {
        self.is_valid
    }
    
    /// Returns the number of ticks since the hit occurred
    #[inline]
    pub fn ticks_since_hit(&self, current_tick: u64) -> u64 {
        if self.is_valid && current_tick >= self.tick_count_when_hit {
            current_tick - self.tick_count_when_hit
        } else {
            u64::MAX
        }
    }
    
    /// Returns the number of ticks since the extra impulse was applied
    #[inline]
    pub fn ticks_since_extra_impulse(&self, current_tick: u64) -> u64 {
        if self.tick_count_when_extra_impulse_applied != u64::MAX 
            && current_tick >= self.tick_count_when_extra_impulse_applied {
            current_tick - self.tick_count_when_extra_impulse_applied
        } else {
            u64::MAX
        }
    }
    
    /// Returns true if enough time has passed to allow another extra impulse
    #[inline]
    pub fn can_apply_extra_impulse(&self, current_tick: u64) -> bool {
        self.is_valid && self.ticks_since_extra_impulse(current_tick) > 0
    }
    
    /// Marks that an extra impulse was applied at the given tick
    #[inline]
    pub fn mark_extra_impulse_applied(&mut self, current_tick: u64) {
        self.tick_count_when_extra_impulse_applied = current_tick;
    }
    
    /// Updates the hit information with new hit data
    pub fn update_hit(
        &mut self,
        relative_pos_on_ball: Vec3,
        ball_pos: Vec3,
        extra_hit_vel: Vec3,
        tick_count_when_hit: u64,
    ) {
        self.is_valid = true;
        self.relative_pos_on_ball = relative_pos_on_ball;
        self.ball_pos = ball_pos;
        self.extra_hit_vel = extra_hit_vel;
        self.tick_count_when_hit = tick_count_when_hit;
        // Don't reset tick_count_when_extra_impulse_applied - let it carry over
    }
    
    /// Returns the magnitude of the extra hit velocity
    #[inline]
    pub fn extra_hit_speed(&self) -> f32 {
        self.extra_hit_vel.length()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    
    #[test]
    fn test_ball_hit_info_creation() {
        let hit_info = BallHitInfo::new();
        assert!(!hit_info.is_valid());
        assert_eq!(hit_info.relative_pos_on_ball, Vec3::zero());
        assert_eq!(hit_info.ball_pos, Vec3::zero());
        assert_eq!(hit_info.extra_hit_vel, Vec3::zero());
        assert_eq!(hit_info.tick_count_when_hit, u64::MAX);
        assert_eq!(hit_info.tick_count_when_extra_impulse_applied, u64::MAX);
    }
    
    #[test]
    fn test_new_valid() {
        let rel_pos = Vec3::new(1.0, 2.0, 3.0);
        let ball_pos = Vec3::new(100.0, 200.0, 300.0);
        let extra_vel = Vec3::new(10.0, 20.0, 30.0);
        let tick = 1000;
        
        let hit_info = BallHitInfo::new_valid(123, rel_pos, ball_pos, extra_vel, tick);
        
        assert!(hit_info.is_valid());
        assert_eq!(hit_info.relative_pos_on_ball, rel_pos);
        assert_eq!(hit_info.ball_pos, ball_pos);
        assert_eq!(hit_info.extra_hit_vel, extra_vel);
        assert_eq!(hit_info.tick_count_when_hit, tick);
        assert_eq!(hit_info.tick_count_when_extra_impulse_applied, u64::MAX);
    }
    
    #[test]
    fn test_invalidate() {
        let mut hit_info = BallHitInfo::new_valid(
            456,
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(100.0, 200.0, 300.0),
            Vec3::new(10.0, 20.0, 30.0),
            1000,
        );
        
        assert!(hit_info.is_valid());
        hit_info.invalidate();
        assert!(!hit_info.is_valid());
    }
    
    #[test]
    fn test_ticks_since_hit() {
        let hit_info = BallHitInfo::new_valid(
            1,  // car_id
            Vec3::zero(),  // relative_pos_on_ball
            Vec3::zero(),  // ball_pos
            Vec3::zero(),  // extra_hit_vel
            1000,  // tick_count
        );
        
        assert_eq!(hit_info.ticks_since_hit(1000), 0);
        assert_eq!(hit_info.ticks_since_hit(1005), 5);
        assert_eq!(hit_info.ticks_since_hit(999), u64::MAX); // Before hit
        
        let invalid_hit_info = BallHitInfo::new();
        assert_eq!(invalid_hit_info.ticks_since_hit(1000), u64::MAX);
    }
    
    #[test]
    fn test_ticks_since_extra_impulse() {
        let mut hit_info = BallHitInfo::new_valid(
            1,  // car_id
            Vec3::zero(),  // relative_pos_on_ball
            Vec3::zero(),  // ball_pos
            Vec3::zero(),  // extra_hit_vel
            1000,  // tick_count
        );
        
        // Initially no extra impulse applied
        assert_eq!(hit_info.ticks_since_extra_impulse(1005), u64::MAX);
        
        // Mark extra impulse applied
        hit_info.mark_extra_impulse_applied(1002);
        assert_eq!(hit_info.ticks_since_extra_impulse(1002), 0);
        assert_eq!(hit_info.ticks_since_extra_impulse(1007), 5);
        assert_eq!(hit_info.ticks_since_extra_impulse(1001), u64::MAX); // Before impulse
    }
    
    #[test]
    fn test_can_apply_extra_impulse() {
        let mut hit_info = BallHitInfo::new_valid(
            1,  // car_id
            Vec3::zero(),  // relative_pos_on_ball
            Vec3::zero(),  // ball_pos
            Vec3::zero(),  // extra_hit_vel
            1000,  // tick_count
        );
        
        // Can apply initially (no previous impulse)
        assert!(hit_info.can_apply_extra_impulse(1000));
        
        // Mark impulse applied at tick 1002
        hit_info.mark_extra_impulse_applied(1002);
        
        // Cannot apply on same tick
        assert!(!hit_info.can_apply_extra_impulse(1002));
        
        // Can apply on next tick
        assert!(hit_info.can_apply_extra_impulse(1003));
        
        // Invalid hit info cannot apply
        let invalid_hit_info = BallHitInfo::new();
        assert!(!invalid_hit_info.can_apply_extra_impulse(1000));
    }
    
    #[test]
    fn test_update_hit() {
        let mut hit_info = BallHitInfo::new();
        
        let rel_pos = Vec3::new(1.0, 2.0, 3.0);
        let ball_pos = Vec3::new(100.0, 200.0, 300.0);
        let extra_vel = Vec3::new(10.0, 20.0, 30.0);
        let tick = 1000;
        
        hit_info.update_hit(rel_pos, ball_pos, extra_vel, tick);
        
        assert!(hit_info.is_valid());
        assert_eq!(hit_info.relative_pos_on_ball, rel_pos);
        assert_eq!(hit_info.ball_pos, ball_pos);
        assert_eq!(hit_info.extra_hit_vel, extra_vel);
        assert_eq!(hit_info.tick_count_when_hit, tick);
    }
    
    #[test]
    fn test_extra_hit_speed() {
        let hit_info = BallHitInfo::new_valid(
            1,  // car_id
            Vec3::zero(),  // relative_pos_on_ball
            Vec3::zero(),  // ball_pos
            Vec3::new(3.0, 4.0, 0.0),  // extra_hit_vel
            1000,  // tick_count
        );
        
        assert_relative_eq!(hit_info.extra_hit_speed(), 5.0);
    }
    
    #[test]
    fn test_update_preserves_extra_impulse_tick() {
        let mut hit_info = BallHitInfo::new_valid(
            1,  // car_id
            Vec3::zero(),  // relative_pos_on_ball
            Vec3::zero(),  // ball_pos
            Vec3::zero(),  // extra_hit_vel
            1000,  // tick_count
        );
        
        // Apply extra impulse at tick 1002
        hit_info.mark_extra_impulse_applied(1002);
        
        // Update hit info
        hit_info.update_hit(
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(5.0, 0.0, 0.0),
            1005,
        );
        
        // Extra impulse tick should be preserved
        assert_eq!(hit_info.tick_count_when_extra_impulse_applied, 1002);
        assert_eq!(hit_info.tick_count_when_hit, 1005);
    }
    
    #[test]
    fn test_serialization() {
        let hit_info = BallHitInfo::new_valid(
            1,  // car_id
            Vec3::new(1.0, 2.0, 3.0),  // relative_pos_on_ball
            Vec3::new(100.0, 200.0, 300.0),  // ball_pos
            Vec3::new(10.0, 20.0, 30.0),  // extra_hit_vel
            1000,  // tick_count
        );
        
        let serialized = bincode::serialize(&hit_info).unwrap();
        let deserialized: BallHitInfo = bincode::deserialize(&serialized).unwrap();
        
        assert_eq!(hit_info, deserialized);
    }
}