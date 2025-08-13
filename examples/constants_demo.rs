//! Demo of using RocketSim constants
//! 
//! This example shows how to use the ported constants from the rl_const module.

use rocketsim_rust::rl_const::*;

fn main() {
    println!("RocketSim Rust Constants Demo");
    println!("============================");
    println!();

    // Physics constants
    println!("Physics Constants:");
    println!("  Gravity Z: {} UU/s²", GRAVITY_Z);
    println!("  Car Mass (BT): {} units", CAR_MASS_BT);
    println!("  Ball Mass (BT): {} units", BALL_MASS_BT);
    println!("  Car Max Speed: {} UU/s", CAR_MAX_SPEED);
    println!("  Ball Max Speed: {} UU/s", BALL_MAX_SPEED);
    println!();

    // Arena dimensions
    println!("Arena Dimensions (Soccar):");
    println!("  X Extent: {} UU", ARENA_EXTENT_X);
    println!("  Y Extent: {} UU", ARENA_EXTENT_Y);
    println!("  Height: {} UU", ARENA_HEIGHT);
    println!();

    // Boost constants
    println!("Boost Constants:");
    println!("  Max Boost: {}", BOOST_MAX);
    println!("  Usage Rate: {}/s", BOOST_USED_PER_SECOND);
    println!("  Ground Accel: {} UU/s²", BOOST_ACCEL_GROUND);
    println!("  Air Accel: {} UU/s²", BOOST_ACCEL_AIR);
    println!();

    // Jump constants
    println!("Jump Constants:");
    println!("  Jump Accel: {} UU/s²", JUMP_ACCEL);
    println!("  Jump Max Time: {}s", JUMP_MAX_TIME);
    println!("  Double Jump Max Delay: {}s", DOUBLEJUMP_MAX_DELAY);
    println!();

    // Ball collision radii for different modes
    println!("Ball Collision Radii:");
    println!("  Soccar: {} UU", BALL_COLLISION_RADIUS_SOCCAR);
    println!("  Hoops: {} UU", BALL_COLLISION_RADIUS_HOOPS);
    println!("  Dropshot: {} UU", BALL_COLLISION_RADIUS_DROPSHOT);
    println!();

    // Car spawn positions for Soccar (blue team)
    println!("Car Spawn Positions (Soccar - Blue Team):");
    for (i, spawn) in CAR_SPAWN_LOCATIONS_SOCCAR.iter().enumerate() {
        println!("  Position {}: ({:.0}, {:.0}) @ {:.2} rad", 
                 i + 1, spawn.x, spawn.y, spawn.yaw_ang);
    }
    println!();

    // Boost pad locations
    println!("Big Boost Pad Locations (Soccar):");
    for (i, pos) in boost_pads::LOCS_BIG_SOCCAR.iter().enumerate() {
        println!("  Pad {}: ({:.0}, {:.0}, {:.0})", 
                 i + 1, pos.x, pos.y, pos.z);
    }
    println!();

    // Game mode specific constants
    println!("Game Mode Specific Constants:");
    println!("  Heatseeker Initial Speed: {} UU/s", heatseeker::INITIAL_TARGET_SPEED);
    println!("  Snowday Puck Mass: {} units", snowday::PUCK_MASS_BT);
    println!("  Dropshot Min Damage Speed: {} UU/s", dropshot::MIN_DOWNWARD_SPEED_TO_DAMAGE);
    println!();

    // Demonstrate curve usage
    println!("Performance Curve Example:");
    let steer_curve = steer_angle_from_speed_curve();
    let speeds = [0.0, 500.0, 1000.0, 1500.0, 2000.0, 2500.0];
    
    println!("  Speed (UU/s) -> Max Steer Angle (rad):");
    for &speed in &speeds {
        let angle = steer_curve.get_output(speed, 0.0);
        println!("    {:>4.0} -> {:.5}", speed, angle);
    }
    println!();

    // Show conversion between different units
    println!("Unit Conversions:");
    println!("  Ball rest height in BT units: {:.3}", BALL_REST_Z / BT_TO_UU);
    println!("  Car spawn Z in BT units: {:.3}", CAR_SPAWN_REST_Z / BT_TO_UU);
    println!("  Gravity in BT units: {:.3}", GRAVITY_Z / BT_TO_UU);
    println!();

    // Air control constants
    println!("Car Air Control (Pitch, Yaw, Roll):");
    println!("  Torque: {:?}", CAR_AIR_CONTROL_TORQUE);
    println!("  Damping: {:?}", CAR_AIR_CONTROL_DAMPING);
    println!();

    println!("All constants are directly ported from the C++ RocketSim implementation!");
}