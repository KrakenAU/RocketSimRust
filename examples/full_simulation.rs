use rocketsim::*;
use rocketsim::sim::*;
use rocketsim::math::*;
use std::time::Instant;

fn main() {
    env_logger::init();
    
    println!("=== RocketSim Rust - Full Simulation Demo ===\n");
    
    // Initialize RocketSim (would normally load collision meshes)
    println!("Initializing RocketSim...");
    match RocketSim::init("./collision_meshes", false) {
        Ok(_) => println!("RocketSim initialized successfully"),
        Err(e) => println!("Note: Collision meshes not found ({}), continuing with default geometry", e),
    }
    
    // Create arena with standard settings
    println!("\nCreating Soccar arena with 120Hz tick rate...");
    let mut arena = Arena::new(GameMode::Soccar, 120.0);
    
    // Add two cars
    println!("Adding cars...");
    let blue_car = arena.add_car(Team::Blue, CarConfig::octane());
    let orange_car = arena.add_car(Team::Orange, CarConfig::dominus());
    println!("  Blue car (Octane) ID: {}", blue_car);
    println!("  Orange car (Dominus) ID: {}", orange_car);
    
    // Set initial positions
    let mut blue_state = arena.get_car(blue_car).unwrap().get_state();
    blue_state.pos = Vec3::new(-2048.0, -2560.0, 17.0);
    blue_state.rot = RotMat::from_angles(&Angle::new(0.0, 0.0, std::f32::consts::PI * 0.5));
    blue_state.boost = 33.0;
    arena.get_car_mut(blue_car).unwrap().set_state(&blue_state);
    
    let mut orange_state = arena.get_car(orange_car).unwrap().get_state();
    orange_state.pos = Vec3::new(2048.0, 2560.0, 17.0);
    orange_state.rot = RotMat::from_angles(&Angle::new(0.0, 0.0, -std::f32::consts::PI * 0.5));
    orange_state.boost = 33.0;
    arena.get_car_mut(orange_car).unwrap().set_state(&orange_state);
    
    // Set ball initial state
    let mut ball_state = arena.get_ball().get_state();
    ball_state.pos = Vec3::new(0.0, 0.0, 93.0);
    ball_state.vel = Vec3::new(0.0, 0.0, 200.0);
    arena.get_ball_mut().set_state(&ball_state);
    
    println!("\n=== Starting Simulation ===");
    println!("Simulating 5 seconds of gameplay...\n");
    
    let start_time = Instant::now();
    let total_ticks = 600; // 5 seconds at 120Hz
    
    for tick in 0..total_ticks {
        // Blue car controls - drive forward and boost toward ball
        let ball_pos = arena.get_ball().get_state().pos;
        let blue_pos = arena.get_car(blue_car).unwrap().get_state().pos;
        let to_ball = (ball_pos - blue_pos).normalized();
        
        let blue_controls = CarControls {
            throttle: 1.0,
            steer: to_ball.y.clamp(-1.0, 1.0) * 0.5,
            pitch: 0.0,
            yaw: to_ball.x.clamp(-1.0, 1.0) * 0.3,
            roll: 0.0,
            jump: tick == 240, // Jump at 2 seconds
            boost: tick > 120 && tick < 360, // Boost from 1-3 seconds
            handbrake: false,
        };
        arena.set_car_controls(blue_car, blue_controls);
        
        // Orange car controls - defensive positioning
        let orange_controls = CarControls {
            throttle: -0.8,
            steer: -to_ball.y.clamp(-1.0, 1.0) * 0.3,
            pitch: 0.0,
            yaw: 0.0,
            roll: 0.0,
            jump: tick == 300,
            boost: tick > 200 && tick < 400,
            handbrake: tick > 400 && tick < 450,
        };
        arena.set_car_controls(orange_car, orange_controls);
        
        // Step simulation
        arena.step(1);
        
        // Print status every second
        if tick % 120 == 0 {
            let seconds = tick as f32 / 120.0;
            let ball = arena.get_ball().get_state();
            let blue = arena.get_car(blue_car).unwrap().get_state();
            let orange = arena.get_car(orange_car).unwrap().get_state();
            
            println!("Time: {:.1}s", seconds);
            println!("  Ball position: ({:.0}, {:.0}, {:.0})", ball.pos.x, ball.pos.y, ball.pos.z);
            println!("  Ball velocity: {:.0} uu/s", ball.vel.length());
            println!("  Blue car: pos=({:.0}, {:.0}, {:.0}), boost={:.0}%", 
                blue.pos.x, blue.pos.y, blue.pos.z, blue.boost);
            println!("  Orange car: pos=({:.0}, {:.0}, {:.0}), boost={:.0}%", 
                orange.pos.x, orange.pos.y, orange.pos.z, orange.boost);
            
            if blue.is_jumping {
                println!("  [Blue car is jumping!]");
            }
            if orange.is_jumping {
                println!("  [Orange car is jumping!]");
            }
            if blue.has_flipped {
                println!("  [Blue car has flipped!]");
            }
            println!();
        }
    }
    
    let elapsed = start_time.elapsed();
    println!("=== Simulation Complete ===");
    println!("Simulated {} ticks in {:.3}s", total_ticks, elapsed.as_secs_f32());
    println!("Performance: {:.0} ticks/second", total_ticks as f32 / elapsed.as_secs_f32());
    println!("Real-time factor: {:.2}x", (5.0 / elapsed.as_secs_f32()));
    
    // Test serialization
    println!("\n=== Testing Serialization ===");
    let final_ball_state = arena.get_ball().get_state();
    let serialized = bincode::serialize(&final_ball_state).unwrap();
    println!("Serialized ball state to {} bytes", serialized.len());
    
    let deserialized: BallState = bincode::deserialize(&serialized).unwrap();
    assert_eq!(final_ball_state, deserialized);
    println!("Successfully deserialized ball state");
    
    // Display final statistics
    println!("\n=== Final Statistics ===");
    println!("Total ticks simulated: {}", arena.get_tick_count());
    println!("Blue car stats:");
    let blue_final = arena.get_car(blue_car).unwrap().get_state();
    println!("  Speed: {:.0} uu/s", blue_final.vel.length());
    println!("  On ground: {}", blue_final.is_on_ground);
    println!("  Boost remaining: {:.0}%", blue_final.boost);
    
    println!("Orange car stats:");
    let orange_final = arena.get_car(orange_car).unwrap().get_state();
    println!("  Speed: {:.0} uu/s", orange_final.vel.length());
    println!("  On ground: {}", orange_final.is_on_ground);
    println!("  Boost remaining: {:.0}%", orange_final.boost);
    
    println!("\n✅ RocketSim Rust demo completed successfully!");
}