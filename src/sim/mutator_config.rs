//! Mutator configuration structures for RocketSim physics simulation.
//!
//! This module contains the mutator configuration data structures that define
//! game rule modifications, physics constants, and demo behaviors
//! matching the C++ implementation.

use crate::math::Vec3;
use crate::sim::GameMode;
use crate::rl_const;
use serde::{Deserialize, Serialize};

/// Demo behavior mode for car collisions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DemoMode {
    /// Normal demo behavior (default Rocket League rules)
    Normal,
    /// Demo on any contact between cars
    OnContact,
    /// Demos are completely disabled
    Disabled,
}

impl Default for DemoMode {
    fn default() -> Self {
        Self::Normal
    }
}

impl DemoMode {
    /// Returns the string representation of the demo mode
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Normal => "normal",
            Self::OnContact => "on_contact",
            Self::Disabled => "disabled",
        }
    }
}

impl std::fmt::Display for DemoMode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.as_str())
    }
}

impl std::str::FromStr for DemoMode {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.to_lowercase().as_str() {
            "normal" => Ok(Self::Normal),
            "on_contact" | "oncontact" => Ok(Self::OnContact),
            "disabled" | "off" => Ok(Self::Disabled),
            _ => Err(format!("Unknown demo mode: {}", s)),
        }
    }
}

/// Mutator configuration defining game rule modifications and physics constants.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MutatorConfig {
    /// Gravity vector (typically negative Z)
    pub gravity: Vec3,

    /// Car mass in bullet physics units
    pub car_mass: f32,

    /// Friction between car and world (arena)
    pub car_world_friction: f32,

    /// Restitution (bounciness) between car and world (arena)
    pub car_world_restitution: f32,

    /// Ball mass in bullet physics units
    pub ball_mass: f32,

    /// Maximum ball speed
    pub ball_max_speed: f32,

    /// Ball drag coefficient
    pub ball_drag: f32,

    /// Friction between ball and world (arena)
    pub ball_world_friction: f32,

    /// Restitution (bounciness) between ball and world (arena)
    pub ball_world_restitution: f32,

    /// Jump acceleration
    pub jump_accel: f32,

    /// Immediate force applied when jumping
    pub jump_immediate_force: f32,

    /// Boost acceleration on the ground
    pub boost_accel_ground: f32,

    /// Boost acceleration in the air
    pub boost_accel_air: f32,

    /// Boost used per second when boosting
    pub boost_used_per_second: f32,

    /// Time to wait before respawning after demo
    pub respawn_delay: f32,

    /// Cooldown time after bumping before another bump can occur
    pub bump_cooldown_time: f32,

    /// Cooldown time for big boost pads
    pub boost_pad_cooldown_big: f32,

    /// Cooldown time for small boost pads
    pub boost_pad_cooldown_small: f32,

    /// Amount of boost cars spawn with
    pub car_spawn_boost_amount: f32,

    /// Extra force scale for ball hits
    pub ball_hit_extra_force_scale: f32,

    /// Force scale for bumps
    pub bump_force_scale: f32,

    /// Ball radius for collision detection
    pub ball_radius: f32,

    /// Friction between ball and car
    pub ball_car_friction: f32,

    /// Restitution between ball and car
    pub ball_car_restitution: f32,

    /// Base car torque force
    pub car_torque: f32,

    /// Car torque modification factor
    pub car_torque_modification: f32,

    /// Boost acceleration modification factor
    pub boost_accel_modification: f32,

    /// Boost consumption modification factor
    pub boost_consumption_modification: f32,

    /// Boost pad cooldown modifier
    pub boost_pad_cooldown_modifier: f32,

    /// Whether cars can flip infinitely
    pub unlimited_flips: bool,

    /// Whether cars can double jump infinitely
    pub unlimited_double_jumps: bool,

    /// Whether boost recharging is enabled
    pub recharge_boost_enabled: bool,

    /// Boost recharged per second when recharging
    pub recharge_boost_per_second: f32,

    /// Delay before boost starts recharging after stopping boost
    pub recharge_boost_delay: f32,

    /// Demo behavior mode
    pub demo_mode: DemoMode,

    /// Whether team demos are enabled (teammates can demo each other)
    pub enable_team_demos: bool,

    /// Only used if the game mode has soccar goals (i.e. soccar, heatseeker, snowday)
    pub goal_base_threshold_y: f32,
}

impl MutatorConfig {
    /// Creates a new mutator configuration for the specified game mode
    pub fn new(game_mode: GameMode) -> Self {
        let mut config = Self::default();
        config.apply_game_mode_defaults(game_mode);
        config
    }

    /// Applies game mode specific default values
    pub fn apply_game_mode_defaults(&mut self, game_mode: GameMode) {
        // Set ball radius based on game mode
        self.ball_radius = match game_mode {
            GameMode::Hoops => rl_const::BALL_COLLISION_RADIUS_HOOPS,
            GameMode::Snowday => rl_const::snowday::PUCK_RADIUS,
            GameMode::Dropshot => rl_const::BALL_COLLISION_RADIUS_DROPSHOT,
            _ => rl_const::BALL_COLLISION_RADIUS_SOCCAR,
        };

        // Set ball physics based on game mode
        if game_mode == GameMode::Snowday {
            self.ball_world_friction = rl_const::snowday::PUCK_FRICTION;
            self.ball_world_restitution = rl_const::snowday::PUCK_RESTITUTION;
            self.ball_mass = rl_const::snowday::PUCK_MASS_BT;
        } else {
            self.ball_world_friction = rl_const::BALL_FRICTION;
            self.ball_world_restitution = rl_const::BALL_RESTITUTION;
            self.ball_mass = rl_const::BALL_MASS_BT;
        }

        // Set boost behavior based on game mode
        if game_mode == GameMode::Heatseeker {
            // Infinite boost
            self.car_spawn_boost_amount = 100.0;
            self.boost_used_per_second = 0.0;
        } else if game_mode == GameMode::Dropshot {
            // Spawn with 100, and recharge
            self.car_spawn_boost_amount = 100.0;
            self.recharge_boost_enabled = true;
        }
    }

    /// Sets gravity
    pub fn with_gravity(mut self, gravity: Vec3) -> Self {
        self.gravity = gravity;
        self
    }

    /// Sets car mass
    pub fn with_car_mass(mut self, mass: f32) -> Self {
        self.car_mass = mass;
        self
    }

    /// Sets ball mass
    pub fn with_ball_mass(mut self, mass: f32) -> Self {
        self.ball_mass = mass;
        self
    }

    /// Sets ball max speed
    pub fn with_ball_max_speed(mut self, speed: f32) -> Self {
        self.ball_max_speed = speed;
        self
    }

    /// Sets ball radius
    pub fn with_ball_radius(mut self, radius: f32) -> Self {
        self.ball_radius = radius;
        self
    }

    /// Sets boost acceleration
    pub fn with_boost_accel(mut self, ground: f32, air: f32) -> Self {
        self.boost_accel_ground = ground;
        self.boost_accel_air = air;
        self
    }

    /// Sets boost usage rate
    pub fn with_boost_usage(mut self, per_second: f32) -> Self {
        self.boost_used_per_second = per_second;
        self
    }

    /// Sets car spawn boost amount
    pub fn with_spawn_boost(mut self, amount: f32) -> Self {
        self.car_spawn_boost_amount = amount;
        self
    }

    /// Sets unlimited flips
    pub fn with_unlimited_flips(mut self, enabled: bool) -> Self {
        self.unlimited_flips = enabled;
        self
    }

    /// Sets unlimited double jumps
    pub fn with_unlimited_double_jumps(mut self, enabled: bool) -> Self {
        self.unlimited_double_jumps = enabled;
        self
    }

    /// Sets boost recharging
    pub fn with_boost_recharge(mut self, enabled: bool, per_second: f32, delay: f32) -> Self {
        self.recharge_boost_enabled = enabled;
        self.recharge_boost_per_second = per_second;
        self.recharge_boost_delay = delay;
        self
    }

    /// Sets demo mode
    pub fn with_demo_mode(mut self, mode: DemoMode) -> Self {
        self.demo_mode = mode;
        self
    }

    /// Sets team demos
    pub fn with_team_demos(mut self, enabled: bool) -> Self {
        self.enable_team_demos = enabled;
        self
    }

    /// Sets respawn delay
    pub fn with_respawn_delay(mut self, delay: f32) -> Self {
        self.respawn_delay = delay;
        self
    }

    /// Sets bump cooldown time
    pub fn with_bump_cooldown(mut self, cooldown: f32) -> Self {
        self.bump_cooldown_time = cooldown;
        self
    }

    /// Sets boost pad cooldowns
    pub fn with_boost_pad_cooldowns(mut self, big: f32, small: f32) -> Self {
        self.boost_pad_cooldown_big = big;
        self.boost_pad_cooldown_small = small;
        self
    }

    /// Sets ball hit force scaling
    pub fn with_ball_hit_force_scale(mut self, scale: f32) -> Self {
        self.ball_hit_extra_force_scale = scale;
        self
    }

    /// Sets bump force scaling
    pub fn with_bump_force_scale(mut self, scale: f32) -> Self {
        self.bump_force_scale = scale;
        self
    }

    /// Checks if boost is unlimited (usage is zero)
    pub fn is_boost_unlimited(&self) -> bool {
        self.boost_used_per_second <= 0.0
    }

    /// Checks if demos are enabled
    pub fn are_demos_enabled(&self) -> bool {
        self.demo_mode != DemoMode::Disabled
    }

    /// Checks if boost recharging is active
    pub fn is_boost_recharge_active(&self) -> bool {
        self.recharge_boost_enabled && self.recharge_boost_per_second > 0.0
    }
}

impl Default for MutatorConfig {
    fn default() -> Self {
        Self {
            gravity: Vec3::new(0.0, 0.0, rl_const::GRAVITY_Z),
            car_mass: rl_const::CAR_MASS_BT,
            car_world_friction: rl_const::CARWORLD_COLLISION_FRICTION,
            car_world_restitution: rl_const::CARWORLD_COLLISION_RESTITUTION,
            ball_mass: rl_const::BALL_MASS_BT,
            ball_max_speed: rl_const::BALL_MAX_SPEED,
            ball_drag: rl_const::BALL_DRAG,
            ball_world_friction: rl_const::BALL_FRICTION,
            ball_world_restitution: rl_const::BALL_RESTITUTION,
            jump_accel: rl_const::JUMP_ACCEL,
            jump_immediate_force: rl_const::JUMP_IMMEDIATE_FORCE,
            boost_accel_ground: rl_const::BOOST_ACCEL_GROUND,
            boost_accel_air: rl_const::BOOST_ACCEL_AIR,
            boost_used_per_second: rl_const::BOOST_USED_PER_SECOND,
            respawn_delay: rl_const::DEMO_RESPAWN_TIME,
            bump_cooldown_time: rl_const::BUMP_COOLDOWN_TIME,
            boost_pad_cooldown_big: rl_const::boost_pads::COOLDOWN_BIG,
            boost_pad_cooldown_small: rl_const::boost_pads::COOLDOWN_SMALL,
            car_spawn_boost_amount: rl_const::BOOST_SPAWN_AMOUNT,
            ball_hit_extra_force_scale: 1.0,
            bump_force_scale: 1.0,
            ball_radius: rl_const::BALL_COLLISION_RADIUS_SOCCAR,
            ball_car_friction: rl_const::CARBALL_COLLISION_FRICTION,
            ball_car_restitution: rl_const::CARBALL_COLLISION_RESTITUTION,
            car_torque: rl_const::THROTTLE_TORQUE_AMOUNT,
            car_torque_modification: 1.0,
            boost_accel_modification: 1.0,
            boost_consumption_modification: 1.0,
            boost_pad_cooldown_modifier: 1.0,
            unlimited_flips: false,
            unlimited_double_jumps: false,
            recharge_boost_enabled: false,
            recharge_boost_per_second: rl_const::RECHARGE_BOOST_PER_SECOND,
            recharge_boost_delay: rl_const::RECHARGE_BOOST_DELAY,
            demo_mode: DemoMode::Normal,
            enable_team_demos: false,
            goal_base_threshold_y: rl_const::SOCCAR_GOAL_SCORE_BASE_THRESHOLD_Y,
        }
    }
}

// Preset mutator configurations for different game modes and scenarios

/// Creates a mutator config for infinite boost
pub fn infinite_boost_mutator() -> MutatorConfig {
    MutatorConfig::default()
        .with_boost_usage(0.0)
        .with_spawn_boost(100.0)
}

/// Creates a mutator config for unlimited flips and double jumps
pub fn unlimited_movement_mutator() -> MutatorConfig {
    MutatorConfig::default()
        .with_unlimited_flips(true)
        .with_unlimited_double_jumps(true)
}

/// Creates a mutator config for low gravity
pub fn low_gravity_mutator() -> MutatorConfig {
    MutatorConfig::default()
        .with_gravity(Vec3::new(0.0, 0.0, rl_const::GRAVITY_Z * 0.5))
}

/// Creates a mutator config for high gravity
pub fn high_gravity_mutator() -> MutatorConfig {
    MutatorConfig::default()
        .with_gravity(Vec3::new(0.0, 0.0, rl_const::GRAVITY_Z * 2.0))
}

/// Creates a mutator config for super speed
pub fn super_speed_mutator() -> MutatorConfig {
    MutatorConfig::default()
        .with_ball_max_speed(rl_const::BALL_MAX_SPEED * 2.0)
        .with_boost_accel(
            rl_const::BOOST_ACCEL_GROUND * 2.0,
            rl_const::BOOST_ACCEL_AIR * 2.0,
        )
}

/// Creates a mutator config for demo mode variations
pub fn demo_mode_mutator(mode: DemoMode, team_demos: bool) -> MutatorConfig {
    MutatorConfig::default()
        .with_demo_mode(mode)
        .with_team_demos(team_demos)
}

/// Creates a mutator config for boost recharge gameplay
pub fn boost_recharge_mutator() -> MutatorConfig {
    MutatorConfig::default()
        .with_boost_recharge(true, 25.0, 0.1)
        .with_spawn_boost(100.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn test_mutator_config_default() {
        let config = MutatorConfig::default();
        
        assert_relative_eq!(config.gravity.z, rl_const::GRAVITY_Z);
        assert_relative_eq!(config.car_mass, rl_const::CAR_MASS_BT);
        assert_relative_eq!(config.ball_mass, rl_const::BALL_MASS_BT);
        assert_relative_eq!(config.ball_max_speed, rl_const::BALL_MAX_SPEED);
        assert_relative_eq!(config.ball_radius, rl_const::BALL_COLLISION_RADIUS_SOCCAR);
        assert_relative_eq!(config.boost_used_per_second, rl_const::BOOST_USED_PER_SECOND);
        assert_relative_eq!(config.car_spawn_boost_amount, rl_const::BOOST_SPAWN_AMOUNT);
        
        assert!(!config.unlimited_flips);
        assert!(!config.unlimited_double_jumps);
        assert!(!config.recharge_boost_enabled);
        assert!(!config.enable_team_demos);
        assert_eq!(config.demo_mode, DemoMode::Normal);
    }

    #[test]
    fn test_mutator_config_game_mode_defaults() {
        let mut config = MutatorConfig::default();
        
        // Test Hoops
        config.apply_game_mode_defaults(GameMode::Hoops);
        assert_relative_eq!(config.ball_radius, rl_const::BALL_COLLISION_RADIUS_HOOPS);
        
        // Test Snowday
        config.apply_game_mode_defaults(GameMode::Snowday);
        assert_relative_eq!(config.ball_radius, rl_const::snowday::PUCK_RADIUS);
        assert_relative_eq!(config.ball_mass, rl_const::snowday::PUCK_MASS_BT);
        assert_relative_eq!(config.ball_world_friction, rl_const::snowday::PUCK_FRICTION);
        
        // Test Heatseeker
        config.apply_game_mode_defaults(GameMode::Heatseeker);
        assert_relative_eq!(config.car_spawn_boost_amount, 100.0);
        assert_relative_eq!(config.boost_used_per_second, 0.0);
        
        // Test Dropshot
        config.apply_game_mode_defaults(GameMode::Dropshot);
        assert_relative_eq!(config.car_spawn_boost_amount, 100.0);
        assert!(config.recharge_boost_enabled);
    }

    #[test]
    fn test_demo_mode() {
        assert_eq!(DemoMode::Normal.as_str(), "normal");
        assert_eq!(DemoMode::OnContact.as_str(), "on_contact");
        assert_eq!(DemoMode::Disabled.as_str(), "disabled");
        
        assert_eq!("normal".parse::<DemoMode>().unwrap(), DemoMode::Normal);
        assert_eq!("on_contact".parse::<DemoMode>().unwrap(), DemoMode::OnContact);
        assert_eq!("disabled".parse::<DemoMode>().unwrap(), DemoMode::Disabled);
        assert!("invalid".parse::<DemoMode>().is_err());
    }

    #[test]
    fn test_mutator_config_builder_methods() {
        let config = MutatorConfig::default()
            .with_gravity(Vec3::new(0.0, 0.0, -300.0))
            .with_car_mass(200.0)
            .with_ball_mass(50.0)
            .with_unlimited_flips(true)
            .with_demo_mode(DemoMode::OnContact);
        
        assert_relative_eq!(config.gravity.z, -300.0);
        assert_relative_eq!(config.car_mass, 200.0);
        assert_relative_eq!(config.ball_mass, 50.0);
        assert!(config.unlimited_flips);
        assert_eq!(config.demo_mode, DemoMode::OnContact);
    }

    #[test]
    fn test_mutator_config_query_methods() {
        let mut config = MutatorConfig::default();
        
        assert!(!config.is_boost_unlimited());
        assert!(config.are_demos_enabled());
        assert!(!config.is_boost_recharge_active());
        
        config.boost_used_per_second = 0.0;
        config.demo_mode = DemoMode::Disabled;
        config.recharge_boost_enabled = true;
        config.recharge_boost_per_second = 10.0;
        
        assert!(config.is_boost_unlimited());
        assert!(!config.are_demos_enabled());
        assert!(config.is_boost_recharge_active());
    }

    #[test]
    fn test_preset_mutators() {
        let infinite_boost = infinite_boost_mutator();
        assert!(infinite_boost.is_boost_unlimited());
        assert_relative_eq!(infinite_boost.car_spawn_boost_amount, 100.0);
        
        let unlimited_movement = unlimited_movement_mutator();
        assert!(unlimited_movement.unlimited_flips);
        assert!(unlimited_movement.unlimited_double_jumps);
        
        let low_gravity = low_gravity_mutator();
        assert_relative_eq!(low_gravity.gravity.z, rl_const::GRAVITY_Z * 0.5);
        
        let demo_on_contact = demo_mode_mutator(DemoMode::OnContact, true);
        assert_eq!(demo_on_contact.demo_mode, DemoMode::OnContact);
        assert!(demo_on_contact.enable_team_demos);
        
        let boost_recharge = boost_recharge_mutator();
        assert!(boost_recharge.is_boost_recharge_active());
        assert_relative_eq!(boost_recharge.car_spawn_boost_amount, 100.0);
    }
}