//! High-performance math module for RocketSim Rust implementation.
//! 
//! This module provides SIMD-optimized mathematical types and operations
//! that match the behavior of the C++ RocketSim implementation.

pub mod vec3;
pub mod rotmat;
pub mod angle;

pub use vec3::Vec3;
pub use rotmat::RotMat;
pub use angle::Angle;

// use std::f32::consts::PI;

/// Unit conversion constants matching the C++ implementation
pub mod units {
    /// Bullet units to Unreal units conversion factor (50.0)
    pub const BT_TO_UU: f32 = 50.0;
    
    /// Unreal units to Bullet units conversion factor (1.0/50.0 = 0.02)
    pub const UU_TO_BT: f32 = 1.0 / 50.0;
}

/// Mathematical utilities and helper functions
pub mod utils {
    use super::*;
    
    /// Wraps and normalizes a float value to [-limit, limit] range
    /// This matches the C++ implementation behavior
    pub fn wrap_normalize_float(val: f32, limit: f32) -> f32 {
        let two_limit = 2.0 * limit;
        let mut result = val;
        
        // Handle the case where val is exactly a multiple of two_limit
        if result.abs() >= two_limit {
            result = result % two_limit;
        }
        
        if result > limit {
            result -= two_limit;
        } else if result <= -limit {
            result += two_limit;
        }
        
        result
    }
    
    /// Rounds a vector to specified precision
    pub fn round_vec(vec: Vec3, precision: f32) -> Vec3 {
        let inv_precision = 1.0 / precision;
        Vec3::new(
            (vec.x * inv_precision).round() * precision,
            (vec.y * inv_precision).round() * precision,
            (vec.z * inv_precision).round() * precision,
        )
    }
    
    /// Clamps a value between min and max
    #[inline]
    pub fn clamp(val: f32, min: f32, max: f32) -> f32 {
        if val < min {
            min
        } else if val > max {
            max
        } else {
            val
        }
    }
    
    /// Returns the sign of a number (-1, 0, or 1)
    #[inline]
    pub fn sign(val: f32) -> f32 {
        if val > 0.0 {
            1.0
        } else if val < 0.0 {
            -1.0
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use std::f32::consts::PI;
    
    #[test]
    fn test_unit_conversion() {
        assert_eq!(units::BT_TO_UU, 50.0);
        assert_eq!(units::UU_TO_BT, 0.02);
        assert_relative_eq!(units::BT_TO_UU * units::UU_TO_BT, 1.0);
    }
    
    #[test]
    fn test_wrap_normalize_float() {
        use utils::wrap_normalize_float;
        
        // Test wrapping within range
        assert_relative_eq!(wrap_normalize_float(PI / 4.0, PI), PI / 4.0);
        assert_relative_eq!(wrap_normalize_float(-PI / 4.0, PI), -PI / 4.0);
        
        // Test wrapping beyond range
        assert_relative_eq!(wrap_normalize_float(PI * 1.5, PI), -PI / 2.0);
        assert_relative_eq!(wrap_normalize_float(-PI * 1.5, PI), PI / 2.0);
        
        // Test wrapping multiple times
        assert_relative_eq!(wrap_normalize_float(PI * 3.0, PI), PI, epsilon = 1e-6);
        assert_relative_eq!(wrap_normalize_float(-PI * 3.0, PI), -PI, epsilon = 1e-6);
    }
    
    #[test]
    fn test_utils() {
        use utils::*;
        
        assert_eq!(clamp(5.0, 0.0, 10.0), 5.0);
        assert_eq!(clamp(-1.0, 0.0, 10.0), 0.0);
        assert_eq!(clamp(15.0, 0.0, 10.0), 10.0);
        
        assert_eq!(sign(5.0), 1.0);
        assert_eq!(sign(-3.0), -1.0);
        assert_eq!(sign(0.0), 0.0);
    }
}