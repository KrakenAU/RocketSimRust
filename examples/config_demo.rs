//! Demo showcasing the new configuration structures.
//!
//! This example demonstrates how to use the CarConfig, ArenaConfig, and MutatorConfig
//! structures to set up various game configurations.

use rocketsim_rust::math::Vec3;
use rocketsim_rust::sim::{
    CarConfig, CarType, ArenaConfig, ArenaMemWeightMode, BoostPadConfig,
    MutatorConfig, DemoMode, GameMode,
    CAR_CONFIG_OCTANE, CAR_CONFIG_DOMINUS, 
    infinite_boost_mutator, low_gravity_mutator,
    default_boost_pads_soccar,
};

fn main() {
    println!("=== RocketSim Configuration Demo ===\n");

    // Demonstrate car configurations
    demo_car_configs();
    
    // Demonstrate arena configurations
    demo_arena_configs();
    
    // Demonstrate mutator configurations
    demo_mutator_configs();
    
    // Demonstrate integration usage
    demo_integration();
}

fn demo_car_configs() {
    println!("🚗 Car Configurations:");
    
    // Using predefined configurations
    let octane = CAR_CONFIG_OCTANE;
    let dominus = CAR_CONFIG_DOMINUS;
    
    println!("  Octane hitbox: {:.1}x{:.1}x{:.1}", 
        octane.hitbox_size.x, octane.hitbox_size.y, octane.hitbox_size.z);
    println!("  Dominus hitbox: {:.1}x{:.1}x{:.1}", 
        dominus.hitbox_size.x, dominus.hitbox_size.y, dominus.hitbox_size.z);
    
    // Using CarType enum
    println!("  Available car types:");
    for &car_type in CarType::all() {
        let config = car_type.config();
        println!("    {}: front wheel radius = {:.1}, three wheels = {}", 
            car_type, config.front_wheels.wheel_radius, config.three_wheels);
    }
    
    // Custom configuration
    let custom_config = CarConfig {
        hitbox_size: Vec3::new(130.0, 90.0, 40.0),
        front_wheels: octane.front_wheels,
        back_wheels: octane.back_wheels,
        dodge_deadzone: 0.3,
        ..octane
    };
    println!("  Custom config dodge deadzone: {:.1}", custom_config.dodge_deadzone);
    
    println!();
}

fn demo_arena_configs() {
    println!("🏟️  Arena Configurations:");
    
    // Default arena configuration
    let default_arena = ArenaConfig::default();
    let (min, max) = default_arena.bounds();
    let center = default_arena.center();
    
    println!("  Default arena bounds: ({:.0}, {:.0}, {:.0}) to ({:.0}, {:.0}, {:.0})", 
        min.x, min.y, min.z, max.x, max.y, max.z);
    println!("  Arena center: ({:.0}, {:.0}, {:.0})", center.x, center.y, center.z);
    println!("  Memory mode: {} (~{}KB)", 
        default_arena.mem_weight_mode, default_arena.mem_weight_mode.memory_usage_kb());
    
    // Custom arena with light memory mode
    let light_arena = ArenaConfig::new()
        .with_mem_weight_mode(ArenaMemWeightMode::Light)
        .with_ball_rotation(true)
        .with_max_objects(256);
    
    println!("  Light arena memory: ~{}KB", light_arena.mem_weight_mode.memory_usage_kb());
    
    // Arena with custom boost pads
    let custom_pads = vec![
        BoostPadConfig::big(Vec3::new(0.0, 0.0, 100.0)),
        BoostPadConfig::small(Vec3::new(1000.0, 1000.0, 70.0)),
        BoostPadConfig::small(Vec3::new(-1000.0, -1000.0, 70.0)),
    ];
    
    let custom_arena = ArenaConfig::with_custom_boost_pads(custom_pads);
    println!("  Custom arena has {} boost pads", custom_arena.custom_boost_pads.len());
    
    // Default boost pad layouts
    let soccar_pads = default_boost_pads_soccar();
    println!("  Default Soccar has {} boost pads", soccar_pads.len());
    
    println!();
}

fn demo_mutator_configs() {
    println!("⚙️  Mutator Configurations:");
    
    // Default mutator for Soccar
    let soccar_mutator = MutatorConfig::new(GameMode::Soccar);
    println!("  Soccar ball radius: {:.1}", soccar_mutator.ball_radius);
    println!("  Soccar ball mass: {:.1}", soccar_mutator.ball_mass);
    println!("  Boost unlimited: {}", soccar_mutator.is_boost_unlimited());
    
    // Game mode specific configurations
    let heatseeker_mutator = MutatorConfig::new(GameMode::Heatseeker);
    println!("  Heatseeker boost unlimited: {}", heatseeker_mutator.is_boost_unlimited());
    
    let snowday_mutator = MutatorConfig::new(GameMode::Snowday);
    println!("  Snowday ball radius (puck): {:.1}", snowday_mutator.ball_radius);
    println!("  Snowday ball mass: {:.1}", snowday_mutator.ball_mass);
    
    // Preset mutators
    let infinite_boost = infinite_boost_mutator();
    println!("  Infinite boost usage: {:.1}/s", infinite_boost.boost_used_per_second);
    
    let low_gravity = low_gravity_mutator();
    println!("  Low gravity Z: {:.1}", low_gravity.gravity.z);
    
    // Custom mutator
    let custom_mutator = MutatorConfig::default()
        .with_gravity(Vec3::new(0.0, 0.0, -1000.0))
        .with_ball_max_speed(10000.0)
        .with_unlimited_flips(true)
        .with_demo_mode(DemoMode::OnContact)
        .with_team_demos(true);
    
    println!("  Custom mutator:");
    println!("    Gravity: {:.0}", custom_mutator.gravity.z);
    println!("    Ball max speed: {:.0}", custom_mutator.ball_max_speed);
    println!("    Unlimited flips: {}", custom_mutator.unlimited_flips);
    println!("    Demo mode: {}", custom_mutator.demo_mode);
    println!("    Team demos: {}", custom_mutator.enable_team_demos);
    
    println!();
}

fn demo_integration() {
    println!("🔗 Integration Example:");
    
    // Create a complete game setup
    let car_config = CarType::Octane.config();
    let arena_config = ArenaConfig::new()
        .with_mem_weight_mode(ArenaMemWeightMode::Heavy);
    let mutator_config = MutatorConfig::new(GameMode::Soccar)
        .with_unlimited_flips(true)
        .with_boost_recharge(true, 20.0, 0.2);
    
    println!("  Game setup:");
    println!("    Car: {} (hitbox: {:.1}x{:.1}x{:.1})", 
        CarType::Octane, 
        car_config.hitbox_size.x, 
        car_config.hitbox_size.y, 
        car_config.hitbox_size.z);
    println!("    Arena: {} memory mode", arena_config.mem_weight_mode);
    println!("    Mutator: {} ball radius, unlimited flips: {}, boost recharge: {}", 
        mutator_config.ball_radius,
        mutator_config.unlimited_flips,
        mutator_config.is_boost_recharge_active());
    
    // Validate configuration compatibility
    let arena_contains_spawn = arena_config.contains_position(Vec3::new(0.0, 0.0, 50.0));
    println!("    Arena contains spawn point: {}", arena_contains_spawn);
    
    // Check if car fits in arena
    let car_max_dimension = car_config.hitbox_size.abs_max_component();
    let arena_fits_car = car_max_dimension < arena_config.max_aabb_len;
    println!("    Car fits in arena: {} (max dimension: {:.1}, arena limit: {:.1})", 
        arena_fits_car, car_max_dimension, arena_config.max_aabb_len);
    
    println!("\n✅ Configuration demo completed successfully!");
}