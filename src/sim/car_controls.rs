//! Car control inputs for driving and aerial maneuvers.
//! 
//! This module defines the `CarControls` struct which stores all input values
//! that a player or bot can provide to control a car in the simulation.

use serde::{Deserialize, Serialize};

/// Stores all control inputs to a car, matching the C++ CarControls struct exactly.
/// 
/// All analog inputs (throttle, steer, pitch, yaw, roll) should be in the range [-1, 1].
/// The `clamp_fix` method can be used to ensure values are within valid ranges.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct CarControls {
    /// Driving control: forward (+1) / reverse (-1)
    pub throttle: f32,
    
    /// Steering control: left (-1) / right (+1)
    pub steer: f32,
    
    /// Air orientation control: nose down (-1) / nose up (+1)
    pub pitch: f32,
    
    /// Air orientation control: turn left (-1) / turn right (+1)
    pub yaw: f32,
    
    /// Air orientation control: roll left (-1) / roll right (+1)
    pub roll: f32,
    
    /// Boolean action: jump/dodge
    pub jump: bool,
    
    /// Boolean action: boost
    pub boost: bool,
    
    /// Boolean action: handbrake/powerslide
    pub handbrake: bool,
}

impl CarControls {
    /// Creates a new CarControls with all inputs set to zero/false
    #[inline]
    pub fn new() -> Self {
        Self::default()
    }
    
    /// Creates CarControls with only throttle set
    #[inline]
    pub fn with_throttle(throttle: f32) -> Self {
        Self {
            throttle,
            ..Default::default()
        }
    }
    
    /// Creates CarControls with throttle and steer set
    #[inline]
    pub fn with_throttle_steer(throttle: f32, steer: f32) -> Self {
        Self {
            throttle,
            steer,
            ..Default::default()
        }
    }
    
    /// Creates CarControls for basic aerial control
    #[inline]
    pub fn with_aerial(pitch: f32, yaw: f32, roll: f32) -> Self {
        Self {
            pitch,
            yaw,
            roll,
            ..Default::default()
        }
    }
    
    /// Makes all analog values range-valid by clamping from -1 to 1.
    /// 
    /// This matches the C++ `ClampFix()` method exactly.
    pub fn clamp_fix(&mut self) {
        self.throttle = self.throttle.clamp(-1.0, 1.0);
        self.steer = self.steer.clamp(-1.0, 1.0);
        self.pitch = self.pitch.clamp(-1.0, 1.0);
        self.yaw = self.yaw.clamp(-1.0, 1.0);
        self.roll = self.roll.clamp(-1.0, 1.0);
    }
    
    /// Returns a clamped copy of these controls
    #[inline]
    pub fn clamped(mut self) -> Self {
        self.clamp_fix();
        self
    }
    
    /// Returns true if all controls are at their default values
    #[inline]
    pub fn is_idle(&self) -> bool {
        self.throttle == 0.0
            && self.steer == 0.0
            && self.pitch == 0.0
            && self.yaw == 0.0
            && self.roll == 0.0
            && !self.jump
            && !self.boost
            && !self.handbrake
    }
    
    /// Returns true if any driving controls are active
    #[inline]
    pub fn is_driving(&self) -> bool {
        self.throttle != 0.0 || self.steer != 0.0 || self.handbrake
    }
    
    /// Returns true if any aerial controls are active
    #[inline]
    pub fn is_aerial_controlling(&self) -> bool {
        self.pitch != 0.0 || self.yaw != 0.0 || self.roll != 0.0
    }
    
    /// Returns the magnitude of the aerial control vector
    #[inline]
    pub fn aerial_magnitude(&self) -> f32 {
        (self.pitch * self.pitch + self.yaw * self.yaw + self.roll * self.roll).sqrt()
    }
    
    /// Returns the magnitude of the driving control vector
    #[inline]
    pub fn driving_magnitude(&self) -> f32 {
        (self.throttle * self.throttle + self.steer * self.steer).sqrt()
    }
}

/// Convenience methods for common control patterns
impl CarControls {
    /// Full forward throttle
    pub const FORWARD_FULL: Self = Self {
        throttle: 1.0,
        steer: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        roll: 0.0,
        jump: false,
        boost: false,
        handbrake: false,
    };
    
    /// Full reverse throttle
    pub const REVERSE_FULL: Self = Self {
        throttle: -1.0,
        steer: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        roll: 0.0,
        jump: false,
        boost: false,
        handbrake: false,
    };
    
    /// Full left steer
    pub const STEER_LEFT_FULL: Self = Self {
        throttle: 0.0,
        steer: -1.0,
        pitch: 0.0,
        yaw: 0.0,
        roll: 0.0,
        jump: false,
        boost: false,
        handbrake: false,
    };
    
    /// Full right steer
    pub const STEER_RIGHT_FULL: Self = Self {
        throttle: 0.0,
        steer: 1.0,
        pitch: 0.0,
        yaw: 0.0,
        roll: 0.0,
        jump: false,
        boost: false,
        handbrake: false,
    };
    
    /// Jump only
    pub const JUMP: Self = Self {
        throttle: 0.0,
        steer: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        roll: 0.0,
        jump: true,
        boost: false,
        handbrake: false,
    };
    
    /// Boost only
    pub const BOOST: Self = Self {
        throttle: 0.0,
        steer: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        roll: 0.0,
        jump: false,
        boost: true,
        handbrake: false,
    };
    
    /// Handbrake only
    pub const HANDBRAKE: Self = Self {
        throttle: 0.0,
        steer: 0.0,
        pitch: 0.0,
        yaw: 0.0,
        roll: 0.0,
        jump: false,
        boost: false,
        handbrake: true,
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    
    #[test]
    fn test_car_controls_creation() {
        let controls = CarControls::new();
        assert_eq!(controls.throttle, 0.0);
        assert_eq!(controls.steer, 0.0);
        assert_eq!(controls.pitch, 0.0);
        assert_eq!(controls.yaw, 0.0);
        assert_eq!(controls.roll, 0.0);
        assert!(!controls.jump);
        assert!(!controls.boost);
        assert!(!controls.handbrake);
    }
    
    #[test]
    fn test_with_throttle() {
        let controls = CarControls::with_throttle(0.5);
        assert_eq!(controls.throttle, 0.5);
        assert_eq!(controls.steer, 0.0);
    }
    
    #[test]
    fn test_with_throttle_steer() {
        let controls = CarControls::with_throttle_steer(0.8, -0.3);
        assert_eq!(controls.throttle, 0.8);
        assert_eq!(controls.steer, -0.3);
        assert_eq!(controls.pitch, 0.0);
    }
    
    #[test]
    fn test_with_aerial() {
        let controls = CarControls::with_aerial(0.5, -0.2, 0.8);
        assert_eq!(controls.throttle, 0.0);
        assert_eq!(controls.pitch, 0.5);
        assert_eq!(controls.yaw, -0.2);
        assert_eq!(controls.roll, 0.8);
    }
    
    #[test]
    fn test_clamp_fix() {
        let mut controls = CarControls {
            throttle: 2.0,
            steer: -1.5,
            pitch: 0.5,
            yaw: -2.5,
            roll: 1.2,
            jump: true,
            boost: false,
            handbrake: true,
        };
        
        controls.clamp_fix();
        
        assert_eq!(controls.throttle, 1.0);
        assert_eq!(controls.steer, -1.0);
        assert_eq!(controls.pitch, 0.5);
        assert_eq!(controls.yaw, -1.0);
        assert_eq!(controls.roll, 1.0);
        // Boolean values should be unchanged
        assert!(controls.jump);
        assert!(!controls.boost);
        assert!(controls.handbrake);
    }
    
    #[test]
    fn test_clamped() {
        let controls = CarControls {
            throttle: 2.0,
            steer: -1.5,
            pitch: 0.5,
            yaw: -2.5,
            roll: 1.2,
            jump: true,
            boost: false,
            handbrake: true,
        };
        
        let clamped = controls.clamped();
        
        // Original should be unchanged
        assert_eq!(controls.throttle, 2.0);
        assert_eq!(controls.steer, -1.5);
        
        // Clamped should be fixed
        assert_eq!(clamped.throttle, 1.0);
        assert_eq!(clamped.steer, -1.0);
        assert_eq!(clamped.pitch, 0.5);
        assert_eq!(clamped.yaw, -1.0);
        assert_eq!(clamped.roll, 1.0);
    }
    
    #[test]
    fn test_is_idle() {
        assert!(CarControls::new().is_idle());
        assert!(!CarControls::with_throttle(0.1).is_idle());
        
        let mut controls = CarControls::new();
        controls.jump = true;
        assert!(!controls.is_idle());
    }
    
    #[test]
    fn test_is_driving() {
        assert!(!CarControls::new().is_driving());
        assert!(CarControls::with_throttle(0.5).is_driving());
        assert!(CarControls::with_throttle_steer(0.0, 0.5).is_driving());
        
        let mut controls = CarControls::new();
        controls.handbrake = true;
        assert!(controls.is_driving());
    }
    
    #[test]
    fn test_is_aerial_controlling() {
        assert!(!CarControls::new().is_aerial_controlling());
        assert!(CarControls::with_aerial(0.5, 0.0, 0.0).is_aerial_controlling());
        assert!(CarControls::with_aerial(0.0, 0.3, 0.0).is_aerial_controlling());
        assert!(CarControls::with_aerial(0.0, 0.0, -0.8).is_aerial_controlling());
    }
    
    #[test]
    fn test_magnitudes() {
        let controls = CarControls {
            throttle: 0.6,
            steer: 0.8,
            pitch: 1.0,
            yaw: 0.0,
            roll: 0.0,
            jump: false,
            boost: false,
            handbrake: false,
        };
        
        assert_relative_eq!(controls.driving_magnitude(), 1.0);
        assert_relative_eq!(controls.aerial_magnitude(), 1.0);
        
        let controls2 = CarControls::with_aerial(0.6, 0.8, 0.0);
        assert_relative_eq!(controls2.aerial_magnitude(), 1.0);
    }
    
    #[test]
    fn test_constants() {
        assert_eq!(CarControls::FORWARD_FULL.throttle, 1.0);
        assert_eq!(CarControls::REVERSE_FULL.throttle, -1.0);
        assert_eq!(CarControls::STEER_LEFT_FULL.steer, -1.0);
        assert_eq!(CarControls::STEER_RIGHT_FULL.steer, 1.0);
        assert!(CarControls::JUMP.jump);
        assert!(CarControls::BOOST.boost);
        assert!(CarControls::HANDBRAKE.handbrake);
    }
    
    #[test]
    fn test_serialization() {
        let controls = CarControls {
            throttle: 0.5,
            steer: -0.3,
            pitch: 0.8,
            yaw: -0.2,
            roll: 0.1,
            jump: true,
            boost: false,
            handbrake: true,
        };
        
        let serialized = bincode::serialize(&controls).unwrap();
        let deserialized: CarControls = bincode::deserialize(&serialized).unwrap();
        
        assert_eq!(controls, deserialized);
    }
}