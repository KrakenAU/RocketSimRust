//! Arena configuration structures for RocketSim physics simulation.
//!
//! This module contains the arena configuration data structures that define
//! memory optimization modes, spatial bounds, and boost pad configurations
//! matching the C++ implementation.

use crate::math::Vec3;
use serde::{Deserialize, Serialize};

/// Mode of speed/memory optimization for the arena.
/// Will affect whether high memory consumption is used to slightly increase speed or not.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ArenaMemWeightMode {
    /// High memory usage (~1,263KB per arena with 4 cars) for better performance
    Heavy,
    /// Low memory usage (~383KB per arena with 4 cars) with slightly reduced performance
    Light,
}

impl Default for ArenaMemWeightMode {
    fn default() -> Self {
        Self::Heavy
    }
}

impl ArenaMemWeightMode {
    /// Returns the approximate memory usage in KB for an arena with 4 cars
    pub const fn memory_usage_kb(self) -> usize {
        match self {
            Self::Heavy => 1263,
            Self::Light => 383,
        }
    }

    /// Returns the string representation of the memory weight mode
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Heavy => "heavy",
            Self::Light => "light",
        }
    }
}

impl std::fmt::Display for ArenaMemWeightMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.as_str())
    }
}

impl std::str::FromStr for ArenaMemWeightMode {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.to_lowercase().as_str() {
            "heavy" => Ok(Self::Heavy),
            "light" => Ok(Self::Light),
            _ => Err(format!("Unknown arena memory weight mode: {}", s)),
        }
    }
}

/// Configuration for a boost pad.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BoostPadConfig {
    /// Position of the boost pad
    pub pos: Vec3,
    
    /// Whether this is a big boost pad (100 boost) or small (12 boost)
    pub is_big: bool,
}

impl BoostPadConfig {
    /// Creates a new boost pad configuration
    pub const fn new(pos: Vec3, is_big: bool) -> Self {
        Self { pos, is_big }
    }

    /// Creates a small boost pad configuration
    pub const fn small(pos: Vec3) -> Self {
        Self::new(pos, false)
    }

    /// Creates a big boost pad configuration
    pub const fn big(pos: Vec3) -> Self {
        Self::new(pos, true)
    }

    /// Returns the boost amount this pad provides
    pub const fn boost_amount(self) -> f32 {
        if self.is_big {
            100.0
        } else {
            12.0
        }
    }

    /// Returns the cooldown time for this boost pad
    pub const fn cooldown_time(self) -> f32 {
        if self.is_big {
            10.0
        } else {
            4.0
        }
    }

    /// Returns the cylinder radius for collision detection
    pub const fn cylinder_radius(self) -> f32 {
        if self.is_big {
            208.0
        } else {
            144.0
        }
    }

    /// Returns the box radius for collision detection
    pub const fn box_radius(self) -> f32 {
        if self.is_big {
            160.0
        } else {
            120.0
        }
    }
}

impl Default for BoostPadConfig {
    fn default() -> Self {
        Self::small(Vec3::zero())
    }
}

/// Runtime state of a boost pad
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BoostPadState {
    /// Whether the boost pad is currently active and can be collected
    pub is_active: bool,
    
    /// Cooldown timer until the boost pad becomes active again
    pub cooldown: f32,
    
    /// ID of the car that is currently locked to this boost pad
    pub cur_locked_car: Option<u32>,
    
    /// ID of the car that previously collected this boost pad
    pub prev_locked_car_id: u32,
}

impl Default for BoostPadState {
    fn default() -> Self {
        Self {
            is_active: true,
            cooldown: 0.0,
            cur_locked_car: None,
            prev_locked_car_id: 0,
        }
    }
}

/// Arena configuration defining spatial bounds, optimization settings, and boost pad layout.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ArenaConfig {
    /// Memory/speed optimization mode
    pub mem_weight_mode: ArenaMemWeightMode,

    /// Minimum position for all physics objects
    pub min_pos: Vec3,

    /// Maximum position for all physics objects
    pub max_pos: Vec3,

    /// Maximum length of any object.
    /// Calculated as the distance from AABB min to AABB max.
    pub max_aabb_len: f32,

    /// Ball rotation updates are skipped to improve performance.
    /// Disabled in snowday mode.
    pub no_ball_rot: bool,

    /// Use a custom broadphase designed for RocketSim.
    /// Improves performance, but becomes inefficient on giant maps.
    /// Turn this off if you want to use a giant map.
    pub use_custom_broadphase: bool,

    /// Maximum number of objects in the simulation
    pub max_objects: i32,

    /// Use a custom list of boost pads instead of the normal one.
    /// NOTE: This will disable the boost pad grid and will thus worsen performance.
    pub use_custom_boost_pads: bool,

    /// Custom boost pads to use, if use_custom_boost_pads is true
    pub custom_boost_pads: Vec<BoostPadConfig>,
}

impl ArenaConfig {
    /// Creates a new arena configuration with default values
    pub fn new() -> Self {
        Self::default()
    }

    /// Creates an arena configuration with custom spatial bounds
    pub fn with_bounds(min_pos: Vec3, max_pos: Vec3) -> Self {
        Self {
            min_pos,
            max_pos,
            ..Default::default()
        }
    }

    /// Creates an arena configuration with custom boost pads
    pub fn with_custom_boost_pads(boost_pads: Vec<BoostPadConfig>) -> Self {
        Self {
            use_custom_boost_pads: true,
            custom_boost_pads: boost_pads,
            ..Default::default()
        }
    }

    /// Sets the memory weight mode
    pub fn with_mem_weight_mode(mut self, mode: ArenaMemWeightMode) -> Self {
        self.mem_weight_mode = mode;
        self
    }

    /// Sets whether to use ball rotation
    pub fn with_ball_rotation(mut self, enabled: bool) -> Self {
        self.no_ball_rot = !enabled;
        self
    }

    /// Sets whether to use custom broadphase
    pub fn with_custom_broadphase(mut self, enabled: bool) -> Self {
        self.use_custom_broadphase = enabled;
        self
    }

    /// Sets the maximum number of objects
    pub fn with_max_objects(mut self, max_objects: i32) -> Self {
        self.max_objects = max_objects;
        self
    }

    /// Returns the arena bounds as (min, max)
    pub fn bounds(&self) -> (Vec3, Vec3) {
        (self.min_pos, self.max_pos)
    }

    /// Returns the arena size
    pub fn size(&self) -> Vec3 {
        self.max_pos - self.min_pos
    }

    /// Returns the arena center point
    pub fn center(&self) -> Vec3 {
        (self.min_pos + self.max_pos) * 0.5
    }

    /// Checks if a position is within the arena bounds
    pub fn contains_position(&self, pos: Vec3) -> bool {
        pos.x >= self.min_pos.x && pos.x <= self.max_pos.x &&
        pos.y >= self.min_pos.y && pos.y <= self.max_pos.y &&
        pos.z >= self.min_pos.z && pos.z <= self.max_pos.z
    }
}

impl Default for ArenaConfig {
    fn default() -> Self {
        Self {
            mem_weight_mode: ArenaMemWeightMode::Heavy,
            min_pos: Vec3::new(-5600.0, -6000.0, 0.0),
            max_pos: Vec3::new(5600.0, 6000.0, 2200.0),
            max_aabb_len: 370.0,
            no_ball_rot: true,
            use_custom_broadphase: true,
            max_objects: 512,
            use_custom_boost_pads: false,
            custom_boost_pads: Vec::new(),
        }
    }
}

// Predefined boost pad locations from RLConst.h

/// Small boost pad locations for Soccar
pub const BOOST_PADS_SMALL_SOCCAR: [Vec3; 28] = [
    Vec3::new(0.0, -4240.0, 70.0),
    Vec3::new(-1792.0, -4184.0, 70.0),
    Vec3::new(1792.0, -4184.0, 70.0),
    Vec3::new(-940.0, -3308.0, 70.0),
    Vec3::new(940.0, -3308.0, 70.0),
    Vec3::new(0.0, -2816.0, 70.0),
    Vec3::new(-3584.0, -2484.0, 70.0),
    Vec3::new(3584.0, -2484.0, 70.0),
    Vec3::new(-1788.0, -2300.0, 70.0),
    Vec3::new(1788.0, -2300.0, 70.0),
    Vec3::new(-2048.0, -1036.0, 70.0),
    Vec3::new(0.0, -1024.0, 70.0),
    Vec3::new(2048.0, -1036.0, 70.0),
    Vec3::new(-1024.0, 0.0, 70.0),
    Vec3::new(1024.0, 0.0, 70.0),
    Vec3::new(-2048.0, 1036.0, 70.0),
    Vec3::new(0.0, 1024.0, 70.0),
    Vec3::new(2048.0, 1036.0, 70.0),
    Vec3::new(-1788.0, 2300.0, 70.0),
    Vec3::new(1788.0, 2300.0, 70.0),
    Vec3::new(-3584.0, 2484.0, 70.0),
    Vec3::new(3584.0, 2484.0, 70.0),
    Vec3::new(0.0, 2816.0, 70.0),
    Vec3::new(-940.0, 3308.0, 70.0),
    Vec3::new(940.0, 3308.0, 70.0),
    Vec3::new(-1792.0, 4184.0, 70.0),
    Vec3::new(1792.0, 4184.0, 70.0),
    Vec3::new(0.0, 4240.0, 70.0),
];

/// Big boost pad locations for Soccar
pub const BOOST_PADS_BIG_SOCCAR: [Vec3; 6] = [
    Vec3::new(-3584.0, 0.0, 73.0),
    Vec3::new(3584.0, 0.0, 73.0),
    Vec3::new(-3072.0, 4096.0, 73.0),
    Vec3::new(3072.0, 4096.0, 73.0),
    Vec3::new(-3072.0, -4096.0, 73.0),
    Vec3::new(3072.0, -4096.0, 73.0),
];

/// Small boost pad locations for Hoops
pub const BOOST_PADS_SMALL_HOOPS: [Vec3; 14] = [
    Vec3::new(1536.0, -1024.0, 64.0),
    Vec3::new(-1280.0, -2304.0, 64.0),
    Vec3::new(0.0, -2816.0, 64.0),
    Vec3::new(-1536.0, -1024.0, 64.0),
    Vec3::new(1280.0, -2304.0, 64.0),
    Vec3::new(-512.0, 512.0, 64.0),
    Vec3::new(-1536.0, 1024.0, 64.0),
    Vec3::new(1536.0, 1024.0, 64.0),
    Vec3::new(1280.0, 2304.0, 64.0),
    Vec3::new(0.0, 2816.0, 64.0),
    Vec3::new(512.0, 512.0, 64.0),
    Vec3::new(512.0, -512.0, 64.0),
    Vec3::new(-512.0, -512.0, 64.0),
    Vec3::new(-1280.0, 2304.0, 64.0),
];

/// Big boost pad locations for Hoops
pub const BOOST_PADS_BIG_HOOPS: [Vec3; 6] = [
    Vec3::new(-2176.0, 2944.0, 72.0),
    Vec3::new(2176.0, -2944.0, 72.0),
    Vec3::new(-2176.0, -2944.0, 72.0),
    Vec3::new(-2432.0, 0.0, 72.0),
    Vec3::new(2432.0, 0.0, 72.0),
    Vec3::new(2175.99, 2944.0, 72.0),
];

/// Creates the default boost pad configuration for Soccar
pub fn default_boost_pads_soccar() -> Vec<BoostPadConfig> {
    let mut pads = Vec::new();
    
    // Add small boost pads
    for &pos in &BOOST_PADS_SMALL_SOCCAR {
        pads.push(BoostPadConfig::small(pos));
    }
    
    // Add big boost pads
    for &pos in &BOOST_PADS_BIG_SOCCAR {
        pads.push(BoostPadConfig::big(pos));
    }
    
    pads
}

/// Creates the default boost pad configuration for Hoops
pub fn default_boost_pads_hoops() -> Vec<BoostPadConfig> {
    let mut pads = Vec::new();
    
    // Add small boost pads
    for &pos in &BOOST_PADS_SMALL_HOOPS {
        pads.push(BoostPadConfig::small(pos));
    }
    
    // Add big boost pads
    for &pos in &BOOST_PADS_BIG_HOOPS {
        pads.push(BoostPadConfig::big(pos));
    }
    
    pads
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn test_arena_config_default() {
        let config = ArenaConfig::default();
        
        assert_eq!(config.mem_weight_mode, ArenaMemWeightMode::Heavy);
        assert_relative_eq!(config.min_pos.x, -5600.0);
        assert_relative_eq!(config.min_pos.y, -6000.0);
        assert_relative_eq!(config.min_pos.z, 0.0);
        assert_relative_eq!(config.max_pos.x, 5600.0);
        assert_relative_eq!(config.max_pos.y, 6000.0);
        assert_relative_eq!(config.max_pos.z, 2200.0);
        assert_relative_eq!(config.max_aabb_len, 370.0);
        assert!(config.no_ball_rot);
        assert!(config.use_custom_broadphase);
        assert_eq!(config.max_objects, 512);
        assert!(!config.use_custom_boost_pads);
        assert!(config.custom_boost_pads.is_empty());
    }

    #[test]
    fn test_arena_config_bounds() {
        let config = ArenaConfig::default();
        let (min, max) = config.bounds();
        let size = config.size();
        let center = config.center();
        
        assert_eq!(min, config.min_pos);
        assert_eq!(max, config.max_pos);
        assert_relative_eq!(size.x, 11200.0);
        assert_relative_eq!(size.y, 12000.0);
        assert_relative_eq!(size.z, 2200.0);
        assert_relative_eq!(center.x, 0.0);
        assert_relative_eq!(center.y, 0.0);
        assert_relative_eq!(center.z, 1100.0);
    }

    #[test]
    fn test_arena_config_contains_position() {
        let config = ArenaConfig::default();
        
        assert!(config.contains_position(Vec3::zero()));
        assert!(config.contains_position(Vec3::new(1000.0, 1000.0, 1000.0)));
        assert!(!config.contains_position(Vec3::new(10000.0, 0.0, 0.0)));
        assert!(!config.contains_position(Vec3::new(0.0, 10000.0, 0.0)));
        assert!(!config.contains_position(Vec3::new(0.0, 0.0, 5000.0)));
    }

    #[test]
    fn test_arena_mem_weight_mode() {
        assert_eq!(ArenaMemWeightMode::Heavy.memory_usage_kb(), 1263);
        assert_eq!(ArenaMemWeightMode::Light.memory_usage_kb(), 383);
        
        assert_eq!(ArenaMemWeightMode::Heavy.as_str(), "heavy");
        assert_eq!(ArenaMemWeightMode::Light.as_str(), "light");
        
        assert_eq!("heavy".parse::<ArenaMemWeightMode>().unwrap(), ArenaMemWeightMode::Heavy);
        assert_eq!("light".parse::<ArenaMemWeightMode>().unwrap(), ArenaMemWeightMode::Light);
        assert!("invalid".parse::<ArenaMemWeightMode>().is_err());
    }

    #[test]
    fn test_boost_pad_config() {
        let small_pad = BoostPadConfig::small(Vec3::new(100.0, 200.0, 70.0));
        let big_pad = BoostPadConfig::big(Vec3::new(3584.0, 0.0, 73.0));
        
        assert!(!small_pad.is_big);
        assert!(big_pad.is_big);
        
        assert_relative_eq!(small_pad.boost_amount(), 12.0);
        assert_relative_eq!(big_pad.boost_amount(), 100.0);
        
        assert_relative_eq!(small_pad.cooldown_time(), 4.0);
        assert_relative_eq!(big_pad.cooldown_time(), 10.0);
        
        assert_relative_eq!(small_pad.cylinder_radius(), 144.0);
        assert_relative_eq!(big_pad.cylinder_radius(), 208.0);
    }

    #[test]
    fn test_boost_pad_locations() {
        assert_eq!(BOOST_PADS_SMALL_SOCCAR.len(), 28);
        assert_eq!(BOOST_PADS_BIG_SOCCAR.len(), 6);
        assert_eq!(BOOST_PADS_SMALL_HOOPS.len(), 14);
        assert_eq!(BOOST_PADS_BIG_HOOPS.len(), 6);
    }

    #[test]
    fn test_default_boost_pads_functions() {
        let soccar_pads = default_boost_pads_soccar();
        let hoops_pads = default_boost_pads_hoops();
        
        assert_eq!(soccar_pads.len(), 34); // 28 small + 6 big
        assert_eq!(hoops_pads.len(), 20);  // 14 small + 6 big
        
        // Count small and big pads in soccar
        let small_count = soccar_pads.iter().filter(|p| !p.is_big).count();
        let big_count = soccar_pads.iter().filter(|p| p.is_big).count();
        assert_eq!(small_count, 28);
        assert_eq!(big_count, 6);
    }

    #[test]
    fn test_arena_config_builder_methods() {
        let config = ArenaConfig::new()
            .with_mem_weight_mode(ArenaMemWeightMode::Light)
            .with_ball_rotation(false)
            .with_custom_broadphase(false)
            .with_max_objects(256);
        
        assert_eq!(config.mem_weight_mode, ArenaMemWeightMode::Light);
        assert!(config.no_ball_rot);
        assert!(!config.use_custom_broadphase);
        assert_eq!(config.max_objects, 256);
    }
}