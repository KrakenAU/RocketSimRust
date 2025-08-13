//! Physical state representation for all rigid bodies in the simulation.
//! 
//! This module defines the `PhysState` struct which contains position, rotation,
//! linear velocity, and angular velocity for any physical object in the simulation.

use crate::math::{Vec3, RotMat};
use serde::{Deserialize, Serialize};

/// Physical state of a rigid body containing position, rotation, and velocities.
/// 
/// This struct matches the C++ PhysState implementation exactly, including
/// the GetInvertedY method for flipping coordinates between teams.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct PhysState {
    /// Position in world space (Unreal Units)
    pub pos: Vec3,
    
    /// Rotation matrix (column-major)
    pub rot_mat: RotMat,
    
    /// Linear velocity (Unreal Units per second)
    pub vel: Vec3,
    
    /// Angular velocity (radians per second)
    pub ang_vel: Vec3,
}

impl PhysState {
    /// Creates a new PhysState with default values
    #[inline]
    pub fn new() -> Self {
        Self {
            pos: Vec3::zero(),
            rot_mat: RotMat::identity(),
            vel: Vec3::zero(),
            ang_vel: Vec3::zero(),
        }
    }
    
    /// Creates a PhysState with specified position
    #[inline]
    pub fn with_pos(pos: Vec3) -> Self {
        Self {
            pos,
            rot_mat: RotMat::identity(),
            vel: Vec3::zero(),
            ang_vel: Vec3::zero(),
        }
    }
    
    /// Creates a PhysState with specified position and rotation
    #[inline]
    pub fn with_pos_rot(pos: Vec3, rot_mat: RotMat) -> Self {
        Self {
            pos,
            rot_mat,
            vel: Vec3::zero(),
            ang_vel: Vec3::zero(),
        }
    }
    
    /// Gets a copy of this state rotated 180 degrees around Z axis.
    /// 
    /// This is achieved by multiplying all vectors by (-1, -1, 1) as per
    /// the C++ implementation. Used for converting between team perspectives.
    pub fn get_inverted_y(self) -> Self {
        Self {
            pos: Vec3::new(-self.pos.x, -self.pos.y, self.pos.z),
            rot_mat: RotMat::new(
                Vec3::new(-self.rot_mat.forward.x, -self.rot_mat.forward.y, self.rot_mat.forward.z),
                Vec3::new(-self.rot_mat.right.x, -self.rot_mat.right.y, self.rot_mat.right.z),
                Vec3::new(-self.rot_mat.up.x, -self.rot_mat.up.y, self.rot_mat.up.z),
            ),
            vel: Vec3::new(-self.vel.x, -self.vel.y, self.vel.z),
            ang_vel: Vec3::new(-self.ang_vel.x, -self.ang_vel.y, self.ang_vel.z),
        }
    }
    
    /// Returns true if this state represents a stationary object
    #[inline]
    pub fn is_stationary(&self) -> bool {
        self.vel.is_zero() && self.ang_vel.is_zero()
    }
    
    /// Returns the forward direction vector from the rotation matrix
    #[inline]
    pub fn forward(&self) -> Vec3 {
        self.rot_mat.forward
    }
    
    /// Returns the right direction vector from the rotation matrix
    #[inline]
    pub fn right(&self) -> Vec3 {
        self.rot_mat.right
    }
    
    /// Returns the up direction vector from the rotation matrix
    #[inline]
    pub fn up(&self) -> Vec3 {
        self.rot_mat.up
    }
    
    /// Gets the speed (magnitude of linear velocity)
    #[inline]
    pub fn speed(&self) -> f32 {
        self.vel.length()
    }
    
    /// Gets the angular speed (magnitude of angular velocity)
    #[inline]
    pub fn ang_speed(&self) -> f32 {
        self.ang_vel.length()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use std::f32::consts::FRAC_PI_2;
    
    #[test]
    fn test_phys_state_creation() {
        let state = PhysState::new();
        assert_eq!(state.pos, Vec3::zero());
        assert_eq!(state.rot_mat, RotMat::identity());
        assert_eq!(state.vel, Vec3::zero());
        assert_eq!(state.ang_vel, Vec3::zero());
    }
    
    #[test]
    fn test_with_pos() {
        let pos = Vec3::new(100.0, 200.0, 300.0);
        let state = PhysState::with_pos(pos);
        assert_eq!(state.pos, pos);
        assert_eq!(state.rot_mat, RotMat::identity());
    }
    
    #[test]
    fn test_get_inverted_y() {
        let mut state = PhysState::new();
        state.pos = Vec3::new(100.0, 200.0, 300.0);
        state.vel = Vec3::new(10.0, 20.0, 30.0);
        state.ang_vel = Vec3::new(1.0, 2.0, 3.0);
        
        let inverted = state.get_inverted_y();
        
        // Position and velocities should have X and Y negated, Z unchanged
        assert_eq!(inverted.pos, Vec3::new(-100.0, -200.0, 300.0));
        assert_eq!(inverted.vel, Vec3::new(-10.0, -20.0, 30.0));
        assert_eq!(inverted.ang_vel, Vec3::new(-1.0, -2.0, 3.0));
        
        // Rotation matrix columns should have X and Y negated, Z unchanged
        assert_eq!(inverted.rot_mat.forward, Vec3::new(-1.0, 0.0, 0.0));
        assert_eq!(inverted.rot_mat.right, Vec3::new(0.0, -1.0, 0.0));
        assert_eq!(inverted.rot_mat.up, Vec3::new(0.0, 0.0, 1.0));
    }
    
    #[test]
    fn test_is_stationary() {
        let mut state = PhysState::new();
        assert!(state.is_stationary());
        
        state.vel = Vec3::new(1.0, 0.0, 0.0);
        assert!(!state.is_stationary());
        
        state.vel = Vec3::zero();
        state.ang_vel = Vec3::new(0.0, 0.0, 1.0);
        assert!(!state.is_stationary());
    }
    
    #[test]
    fn test_direction_vectors() {
        let state = PhysState::new();
        assert_eq!(state.forward(), Vec3::new(1.0, 0.0, 0.0));
        assert_eq!(state.right(), Vec3::new(0.0, 1.0, 0.0));
        assert_eq!(state.up(), Vec3::new(0.0, 0.0, 1.0));
    }
    
    #[test]
    fn test_speed_calculations() {
        let mut state = PhysState::new();
        state.vel = Vec3::new(3.0, 4.0, 0.0);
        state.ang_vel = Vec3::new(1.0, 1.0, 1.0);
        
        assert_relative_eq!(state.speed(), 5.0);
        assert_relative_eq!(state.ang_speed(), 3.0_f32.sqrt());
    }
    
    #[test]
    fn test_serialization() {
        let state = PhysState {
            pos: Vec3::new(1.0, 2.0, 3.0),
            rot_mat: RotMat::identity(),
            vel: Vec3::new(4.0, 5.0, 6.0),
            ang_vel: Vec3::new(7.0, 8.0, 9.0),
        };
        
        let serialized = bincode::serialize(&state).unwrap();
        let deserialized: PhysState = bincode::deserialize(&serialized).unwrap();
        
        assert_eq!(state, deserialized);
    }
}