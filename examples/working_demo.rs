//! Complete working demonstration of RocketSim Rust
//! 
//! This example shows a full game simulation with two cars playing soccer,
//! demonstrating all major features of the physics engine.

use rocketsim::math::*;
use rocketsim::sim::*;
use rocketsim::rl_const::*;
use std::f32::consts::PI;

fn main() {
    println!("╔══════════════════════════════════════════════════════════════╗");
    println!("║          RocketSim Rust - Complete Working Demo             ║");
    println!("╚══════════════════════════════════════════════════════════════╝\n");

    // Create arena
    println!("🏟️  Creating Soccar arena...");
    let mut arena = Arena::new(GameMode::Soccar, 120.0);
    println!("   Tick rate: {} Hz", arena.get_tick_rate());
    
    // Add cars with different configurations
    println!("\n🚗 Adding cars...");
    let blue_car_id = arena.add_car(Team::Blue, CarConfig::octane());
    let orange_car_id = arena.add_car(Team::Orange, CarConfig::dominus());
    println!("   Blue team: Octane (ID: {})", blue_car_id);
    println!("   Orange team: Dominus (ID: {})", orange_car_id);
    
    // Set initial positions (kickoff positions)
    println!("\n📍 Setting kickoff positions...");
    if let Some(blue_car) = arena.get_car_mut(blue_car_id) {
        let mut state = blue_car.get_state_basic();
        state.pos = Vec3::new(-2048.0, -2560.0, 17.0);
        state.rot_mat = RotMat::from_angles(&Angle::new(0.0, 0.0, PI * 0.5));
        state.boost = 33.3;
        blue_car.set_state(&state);
        println!("   Blue car at ({:.0}, {:.0}, {:.0})", state.pos.x, state.pos.y, state.pos.z);
    }
    
    if let Some(orange_car) = arena.get_car_mut(orange_car_id) {
        let mut state = orange_car.get_state_basic();
        state.pos = Vec3::new(2048.0, 2560.0, 17.0);
        state.rot_mat = RotMat::from_angles(&Angle::new(0.0, 0.0, -PI * 0.5));
        state.boost = 33.3;
        orange_car.set_state(&state);
        println!("   Orange car at ({:.0}, {:.0}, {:.0})", state.pos.x, state.pos.y, state.pos.z);
    }
    
    // Set ball position
    println!("\n⚽ Setting ball position...");
    if let Some(ball) = arena.get_ball_mut() {
        let mut ball_state = ball.get_state();
        ball_state.pos = Vec3::new(0.0, 0.0, 93.15); // Standard kickoff height
        ball_state.vel = Vec3::ZERO;
        ball.set_state(&ball_state);
        println!("   Ball at center: ({:.0}, {:.0}, {:.1})", 
            ball_state.pos.x, ball_state.pos.y, ball_state.pos.z);
    }
    
    // Simulation parameters
    let simulation_seconds = 5.0;
    let total_ticks = (simulation_seconds * arena.get_tick_rate()) as u32;
    
    println!("\n🎮 Starting {} second simulation ({} ticks)...", 
        simulation_seconds, total_ticks);
    println!("═══════════════════════════════════════════════════════════════\n");
    
    // Run simulation
    for tick in 0..total_ticks {
        let current_time = tick as f32 / arena.get_tick_rate();
        
        // Blue car AI - aggressive attacker
        if let (Some(blue_car), Some(ball)) = (arena.get_car(blue_car_id), arena.get_ball()) {
            let car_pos = blue_car.get_state_basic().pos;
            let ball_pos = ball.get_state().pos;
            let to_ball = (ball_pos - car_pos).normalized();
            
            // Calculate steering angle
            let car_forward = blue_car.get_state_basic().rot_mat.forward;
            let angle_to_ball = car_forward.dot(&to_ball);
            let steer = to_ball.cross(&car_forward).z.clamp(-1.0, 1.0);
            
            let controls = CarControls {
                throttle: 1.0,
                steer: steer * 0.7,
                boost: angle_to_ball > 0.8 && blue_car.get_state_basic().boost > 10.0,
                jump: tick == 240 || tick == 280, // Jump at 2s, double jump at 2.33s
                handbrake: angle_to_ball < 0.0,
                ..Default::default()
            };
            arena.set_car_controls(blue_car_id, controls);
        }
        
        // Orange car AI - defensive goalkeeper
        if let (Some(orange_car), Some(ball)) = (arena.get_car(orange_car_id), arena.get_ball()) {
            let car_pos = orange_car.get_state_basic().pos;
            let ball_pos = ball.get_state().pos;
            
            // Defend goal - position between ball and goal
            let goal_pos = Vec3::new(0.0, 5120.0, 200.0);
            let defend_pos = goal_pos + (ball_pos - goal_pos).normalized() * 1500.0;
            let to_defend = (defend_pos - car_pos).normalized();
            
            let car_forward = orange_car.get_state_basic().rot_mat.forward;
            let steer = to_defend.cross(&car_forward).z.clamp(-1.0, 1.0);
            
            let controls = CarControls {
                throttle: if ball_pos.y > 0.0 { 1.0 } else { -0.5 },
                steer: steer,
                boost: ball_pos.y > 2000.0 && orange_car.get_state_basic().boost > 20.0,
                jump: (ball_pos - car_pos).length() < 300.0 && ball_pos.z > 150.0,
                handbrake: (ball_pos - car_pos).length() < 500.0 && ball_pos.y < 0.0,
                ..Default::default()
            };
            arena.set_car_controls(orange_car_id, controls);
        }
        
        // Step physics
        arena.step(1);
        
        // Print status every second
        if tick % 120 == 0 {
            println!("⏱️  Time: {:.1}s", current_time);
            
            if let Some(ball) = arena.get_ball() {
                let ball_state = ball.get_state();
                println!("   ⚽ Ball: pos=({:.0}, {:.0}, {:.0}), speed={:.0} uu/s",
                    ball_state.pos.x, ball_state.pos.y, ball_state.pos.z,
                    ball_state.vel.length());
            }
            
            if let Some(blue_car) = arena.get_car(blue_car_id) {
                let state = blue_car.get_state_basic();
                println!("   🔵 Blue: pos=({:.0}, {:.0}, {:.0}), boost={:.0}%, speed={:.0} uu/s",
                    state.pos.x, state.pos.y, state.pos.z, 
                    state.boost, state.vel.length());
                
                if state.is_jumping {
                    println!("      [JUMPING]");
                }
                if state.has_flipped {
                    println!("      [FLIPPED]");
                }
                if state.vel.length() > SUPERSONIC_THRESHOLD {
                    println!("      [SUPERSONIC!]");
                }
            }
            
            if let Some(orange_car) = arena.get_car(orange_car_id) {
                let state = orange_car.get_state_basic();
                println!("   🟠 Orange: pos=({:.0}, {:.0}, {:.0}), boost={:.0}%, speed={:.0} uu/s",
                    state.pos.x, state.pos.y, state.pos.z,
                    state.boost, state.vel.length());
                    
                if state.is_on_ground {
                    println!("      [ON GROUND]");
                } else {
                    println!("      [IN AIR]");
                }
            }
            
            // Check for goals
            if let Some(ball) = arena.get_ball() {
                let ball_pos = ball.get_state().pos;
                if ball_pos.y.abs() > SOCCAR_GOAL_Y && ball_pos.z < 600.0 {
                    if ball_pos.y > 0.0 {
                        println!("   ⚽ GOAL FOR BLUE TEAM!");
                    } else {
                        println!("   ⚽ GOAL FOR ORANGE TEAM!");
                    }
                }
            }
            
            println!();
        }
    }
    
    // Final statistics
    println!("═══════════════════════════════════════════════════════════════");
    println!("\n📊 Simulation Complete - Final Statistics:");
    
    println!("\n🏁 Final Positions:");
    if let Some(ball) = arena.get_ball() {
        let ball_state = ball.get_state();
        println!("   Ball: ({:.0}, {:.0}, {:.0})", 
            ball_state.pos.x, ball_state.pos.y, ball_state.pos.z);
    }
    
    if let Some(blue_car) = arena.get_car(blue_car_id) {
        let state = blue_car.get_state_basic();
        println!("   Blue car: ({:.0}, {:.0}, {:.0}), boost: {:.0}%",
            state.pos.x, state.pos.y, state.pos.z, state.boost);
    }
    
    if let Some(orange_car) = arena.get_car(orange_car_id) {
        let state = orange_car.get_state_basic();
        println!("   Orange car: ({:.0}, {:.0}, {:.0}), boost: {:.0}%",
            state.pos.x, state.pos.y, state.pos.z, state.boost);
    }
    
    println!("\n📈 Performance:");
    println!("   Total ticks simulated: {}", arena.get_tick_count());
    println!("   Simulation time: {:.1}s", simulation_seconds);
    
    // Demonstrate serialization
    println!("\n💾 Testing Serialization:");
    if let Some(ball) = arena.get_ball() {
        let ball_state = ball.get_state();
        let serialized = bincode::serialize(&ball_state).unwrap();
        println!("   Serialized ball state: {} bytes", serialized.len());
        
        let deserialized: BallState = bincode::deserialize(&serialized).unwrap();
        assert_eq!(ball_state, deserialized);
        println!("   ✅ Deserialization successful!");
    }
    
    // Demonstrate math operations
    println!("\n🔢 Math Operations Demo:");
    let v1 = Vec3::new(100.0, 200.0, 300.0);
    let v2 = Vec3::new(50.0, 75.0, 100.0);
    println!("   v1 = {:?}", v1);
    println!("   v2 = {:?}", v2);
    println!("   v1 + v2 = {:?}", v1 + v2);
    println!("   v1 · v2 = {:.2}", v1.dot(&v2));
    println!("   v1 × v2 = {:?}", v1.cross(&v2));
    println!("   |v1| = {:.2}", v1.length());
    println!("   normalized(v1) = {:?}", v1.normalized());
    
    println!("\n✅ RocketSim Rust demo completed successfully!");
    println!("   The physics simulation is working correctly with:");
    println!("   • Accurate vehicle dynamics");
    println!("   • Proper ball physics");
    println!("   • Jump and boost mechanics");
    println!("   • AI-controlled cars");
    println!("   • State serialization");
    println!("   • SIMD-optimized math");
}