//! Car configuration structures for RocketSim physics simulation.
//!
//! This module contains the car configuration data structures that define
//! hitbox dimensions, wheel settings, and predefined car configurations
//! matching the C++ implementation.

use crate::math::Vec3;
use serde::{Deserialize, Serialize};

/// Configuration for a pair of wheels (front or back).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct WheelPairConfig {
    /// Radius of both wheels
    pub wheel_radius: f32,
    
    /// How far out the suspension rests
    pub suspension_rest_length: f32,
    
    /// Where the wheel actually connects (suspension start position).
    /// NOTE: Y should ALWAYS be positive. It will be automatically negated when creating the second wheel.
    pub connection_point_offset: Vec3,
}

impl WheelPairConfig {
    /// Creates a new wheel pair configuration
    pub const fn new(wheel_radius: f32, suspension_rest_length: f32, connection_point_offset: Vec3) -> Self {
        Self {
            wheel_radius,
            suspension_rest_length,
            connection_point_offset,
        }
    }
}

impl Default for WheelPairConfig {
    fn default() -> Self {
        Self::new(12.5, 38.755, Vec3::new(51.25, 25.90, 20.755))
    }
}

/// Car configuration defining hitbox dimensions, wheel settings, and special behaviors.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CarConfig {
    /// Full size of hitbox (NOT the half-size/extent)
    pub hitbox_size: Vec3,
    
    /// Offset of the hitbox (from its origin).
    /// NOTE: Does not affect car's center of mass, that's always at local (0,0,0)
    pub hitbox_pos_offset: Vec3,
    
    /// Front wheel pair configuration
    pub front_wheels: WheelPairConfig,
    
    /// Back wheel pair configuration
    pub back_wheels: WheelPairConfig,
    
    /// Car has three-wheel behavior (Psyclops).
    /// NOTE: The Psyclops actually has 4 wheels, the front two are combined.
    /// No car actually has only 3 simulated wheels.
    pub three_wheels: bool,
    
    /// (|yaw| + |pitch| + |roll|) will need to be >= this in order to flip
    pub dodge_deadzone: f32,
    
    /// Car mass in bullet physics units
    pub mass: f32,
}

impl CarConfig {
    /// Creates a new car configuration
    pub const fn new(
        hitbox_size: Vec3,
        hitbox_pos_offset: Vec3,
        front_wheels: WheelPairConfig,
        back_wheels: WheelPairConfig,
        three_wheels: bool,
        dodge_deadzone: f32,
        mass: f32,
    ) -> Self {
        Self {
            hitbox_size,
            hitbox_pos_offset,
            front_wheels,
            back_wheels,
            three_wheels,
            dodge_deadzone,
            mass,
        }
    }
    
    /// Returns the wheel positions for this car configuration.
    /// Returns [front_left, front_right, back_left, back_right]
    pub fn wheel_positions(&self) -> [Vec3; 4] {
        [
            // Front left
            Vec3::new(
                self.front_wheels.connection_point_offset.x,
                self.front_wheels.connection_point_offset.y,
                self.front_wheels.connection_point_offset.z,
            ),
            // Front right (negate y)
            Vec3::new(
                self.front_wheels.connection_point_offset.x,
                -self.front_wheels.connection_point_offset.y,
                self.front_wheels.connection_point_offset.z,
            ),
            // Back left
            Vec3::new(
                self.back_wheels.connection_point_offset.x,
                self.back_wheels.connection_point_offset.y,
                self.back_wheels.connection_point_offset.z,
            ),
            // Back right (negate y)
            Vec3::new(
                self.back_wheels.connection_point_offset.x,
                -self.back_wheels.connection_point_offset.y,
                self.back_wheels.connection_point_offset.z,
            ),
        ]
    }
    
    /// Returns the Octane car configuration (most common hitbox)
    pub const fn octane() -> Self {
        CAR_CONFIG_OCTANE
    }
}

impl Default for CarConfig {
    fn default() -> Self {
        CAR_CONFIG_OCTANE
    }
}

// Predefined car configurations matching the C++ implementation

/// Hitbox sizes for all car types
const HITBOX_SIZES: [Vec3; 7] = [
    Vec3::new(120.507, 86.6994, 38.6591),      // OCTANE
    Vec3::new(130.427, 85.7799, 33.8),         // DOMINUS
    Vec3::new(131.32, 87.1704, 31.8944),       // PLANK
    Vec3::new(133.992, 83.021, 32.8),          // BREAKOUT
    Vec3::new(129.519, 84.6879, 36.6591),      // HYBRID
    Vec3::new(123.22, 79.2103, 44.1591),       // MERC
    Vec3::new(120.507 + 0.134, 86.6994 + 0.134, 38.6591 + 0.134), // PSYCLOPS
];

/// Hitbox position offsets for all car types
const HITBOX_OFFSETS: [Vec3; 7] = [
    Vec3::new(13.8757, 0.0, 20.755),   // OCTANE
    Vec3::new(9.0, 0.0, 15.75),        // DOMINUS
    Vec3::new(9.00857, 0.0, 12.0942),  // PLANK
    Vec3::new(12.5, 0.0, 11.75),       // BREAKOUT
    Vec3::new(13.8757, 0.0, 20.755),   // HYBRID
    Vec3::new(11.3757, 0.0, 21.505),   // MERC
    Vec3::new(13.8757, 0.0, 15.0),     // PSYCLOPS
];

/// Front wheel radii for all car types
const FRONT_WHEEL_RADS: [f32; 7] = [
    12.50, 12.00, 12.50, 13.50, 12.50, 15.00, 12.50,
];

/// Back wheel radii for all car types
const BACK_WHEEL_RADS: [f32; 7] = [
    15.00, 13.50, 17.00, 15.00, 15.00, 15.00, 15.00,
];

/// Front wheel suspension rest lengths for all car types
const FRONT_WHEEL_SUS_REST: [f32; 7] = [
    38.755, 33.95, 31.9242, 29.7, 38.755, 39.505, 33.0,
];

/// Back wheel suspension rest lengths for all car types
const BACK_WHEEL_SUS_REST: [f32; 7] = [
    37.055, 33.85, 27.9242, 29.666, 37.055, 39.105, 31.3,
];

/// Front wheel connection point offsets for all car types
const FRONT_WHEELS_OFFSET: [Vec3; 7] = [
    Vec3::new(51.25, 25.90, 20.755),   // OCTANE
    Vec3::new(50.30, 31.10, 15.75),    // DOMINUS
    Vec3::new(49.97, 27.80, 12.0942),  // PLANK
    Vec3::new(51.50, 26.67, 11.75),    // BREAKOUT
    Vec3::new(51.25, 25.90, 20.755),   // HYBRID
    Vec3::new(51.25, 25.90, 21.505),   // MERC
    Vec3::new(51.25, 5.000, 15.000),   // PSYCLOPS
];

/// Back wheel connection point offsets for all car types
const BACK_WHEELS_OFFSET: [Vec3; 7] = [
    Vec3::new(-33.75, 29.50, 20.755),  // OCTANE
    Vec3::new(-34.75, 33.00, 15.75),   // DOMINUS
    Vec3::new(-35.43, 20.28, 12.0942), // PLANK
    Vec3::new(-35.75, 35.00, 11.75),   // BREAKOUT
    Vec3::new(-34.00, 29.50, 20.755),  // HYBRID
    Vec3::new(-33.75, 29.50, 21.505),  // MERC
    Vec3::new(-33.75, 29.50, 15.000),  // PSYCLOPS
];

/// Helper function to create a car configuration from index and three_wheels flag
const fn make_car_config(index: usize, three_wheels: bool) -> CarConfig {
    CarConfig::new(
        HITBOX_SIZES[index],
        HITBOX_OFFSETS[index],
        WheelPairConfig::new(
            FRONT_WHEEL_RADS[index],
            FRONT_WHEEL_SUS_REST[index],
            FRONT_WHEELS_OFFSET[index],
        ),
        WheelPairConfig::new(
            BACK_WHEEL_RADS[index],
            BACK_WHEEL_SUS_REST[index],
            BACK_WHEELS_OFFSET[index],
        ),
        three_wheels,
        0.5, // Default dodge deadzone
        crate::rl_const::CAR_MASS_BT, // Default mass
    )
}

/// Octane car configuration
pub const CAR_CONFIG_OCTANE: CarConfig = make_car_config(0, false);

/// Dominus car configuration
pub const CAR_CONFIG_DOMINUS: CarConfig = make_car_config(1, false);

/// Plank car configuration (also known as Batmobile)
pub const CAR_CONFIG_PLANK: CarConfig = make_car_config(2, false);

/// Breakout car configuration
pub const CAR_CONFIG_BREAKOUT: CarConfig = make_car_config(3, false);

/// Hybrid car configuration
pub const CAR_CONFIG_HYBRID: CarConfig = make_car_config(4, false);

/// Merc car configuration
pub const CAR_CONFIG_MERC: CarConfig = make_car_config(5, false);

/// Psyclops car configuration (three-wheel behavior)
pub const CAR_CONFIG_PSYCLOPS: CarConfig = make_car_config(6, true);

/// Enumeration of all available car types
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CarType {
    Octane,
    Dominus,
    Plank,
    Breakout,
    Hybrid,
    Merc,
    Psyclops,
}

impl CarType {
    /// Gets the car configuration for this car type
    pub const fn config(self) -> CarConfig {
        match self {
            Self::Octane => CAR_CONFIG_OCTANE,
            Self::Dominus => CAR_CONFIG_DOMINUS,
            Self::Plank => CAR_CONFIG_PLANK,
            Self::Breakout => CAR_CONFIG_BREAKOUT,
            Self::Hybrid => CAR_CONFIG_HYBRID,
            Self::Merc => CAR_CONFIG_MERC,
            Self::Psyclops => CAR_CONFIG_PSYCLOPS,
        }
    }

    /// Returns all available car types
    pub const fn all() -> &'static [CarType] {
        &[
            Self::Octane,
            Self::Dominus,
            Self::Plank,
            Self::Breakout,
            Self::Hybrid,
            Self::Merc,
            Self::Psyclops,
        ]
    }

    /// Returns the string representation of the car type
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Octane => "octane",
            Self::Dominus => "dominus",
            Self::Plank => "plank",
            Self::Breakout => "breakout",
            Self::Hybrid => "hybrid",
            Self::Merc => "merc",
            Self::Psyclops => "psyclops",
        }
    }
}

impl Default for CarType {
    fn default() -> Self {
        Self::Octane
    }
}

impl std::fmt::Display for CarType {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.as_str())
    }
}

impl std::str::FromStr for CarType {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.to_lowercase().as_str() {
            "octane" => Ok(Self::Octane),
            "dominus" => Ok(Self::Dominus),
            "plank" | "batmobile" => Ok(Self::Plank),
            "breakout" => Ok(Self::Breakout),
            "hybrid" => Ok(Self::Hybrid),
            "merc" => Ok(Self::Merc),
            "psyclops" => Ok(Self::Psyclops),
            _ => Err(format!("Unknown car type: {}", s)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn test_car_config_constants() {
        // Test Octane configuration values
        let octane = CAR_CONFIG_OCTANE;
        assert_relative_eq!(octane.hitbox_size.x, 120.507);
        assert_relative_eq!(octane.hitbox_size.y, 86.6994);
        assert_relative_eq!(octane.hitbox_size.z, 38.6591);
        
        assert_relative_eq!(octane.hitbox_pos_offset.x, 13.8757);
        assert_relative_eq!(octane.hitbox_pos_offset.y, 0.0);
        assert_relative_eq!(octane.hitbox_pos_offset.z, 20.755);
        
        assert_relative_eq!(octane.front_wheels.wheel_radius, 12.50);
        assert_relative_eq!(octane.back_wheels.wheel_radius, 15.00);
        
        assert!(!octane.three_wheels);
        assert_relative_eq!(octane.dodge_deadzone, 0.5);
    }

    #[test]
    fn test_psyclops_three_wheels() {
        let psyclops = CAR_CONFIG_PSYCLOPS;
        assert!(psyclops.three_wheels);
    }

    #[test]
    fn test_car_type_config() {
        assert_eq!(CarType::Octane.config(), CAR_CONFIG_OCTANE);
        assert_eq!(CarType::Dominus.config(), CAR_CONFIG_DOMINUS);
        assert_eq!(CarType::Plank.config(), CAR_CONFIG_PLANK);
        assert_eq!(CarType::Breakout.config(), CAR_CONFIG_BREAKOUT);
        assert_eq!(CarType::Hybrid.config(), CAR_CONFIG_HYBRID);
        assert_eq!(CarType::Merc.config(), CAR_CONFIG_MERC);
        assert_eq!(CarType::Psyclops.config(), CAR_CONFIG_PSYCLOPS);
    }

    #[test]
    fn test_car_type_string_conversion() {
        assert_eq!(CarType::Octane.as_str(), "octane");
        assert_eq!(CarType::Plank.as_str(), "plank");
        
        assert_eq!("octane".parse::<CarType>().unwrap(), CarType::Octane);
        assert_eq!("batmobile".parse::<CarType>().unwrap(), CarType::Plank);
        assert!("invalid".parse::<CarType>().is_err());
    }

    #[test]
    fn test_wheel_pair_config() {
        let config = WheelPairConfig::new(
            15.0,
            35.0,
            Vec3::new(50.0, 30.0, 20.0),
        );
        
        assert_relative_eq!(config.wheel_radius, 15.0);
        assert_relative_eq!(config.suspension_rest_length, 35.0);
        assert_relative_eq!(config.connection_point_offset.x, 50.0);
        assert_relative_eq!(config.connection_point_offset.y, 30.0);
        assert_relative_eq!(config.connection_point_offset.z, 20.0);
    }
}