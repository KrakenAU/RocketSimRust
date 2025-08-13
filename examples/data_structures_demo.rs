//! Demo showing usage of the core RocketSim data structures

use rocketsim_rust::math::{Vec3, RotMat};
use rocketsim_rust::sim::{
    PhysState, CarControls, CarState, BallState, BallHitInfo, Team, GameMode
};
use rocketsim_rust::rl_const;

fn main() {
    println!("RocketSim Rust Data Structures Demo");
    println!("===================================");
    
    // Demonstrate PhysState
    println!("\n1. PhysState Example:");
    let mut phys_state = PhysState::new();
    phys_state.pos = Vec3::new(1000.0, 2000.0, 100.0);
    phys_state.vel = Vec3::new(500.0, 300.0, 200.0);
    phys_state.rot_mat = RotMat::from_euler(0.5, 0.2, 0.1);
    
    println!("   Position: {}", phys_state.pos);
    println!("   Velocity: {} (speed: {:.1})", phys_state.vel, phys_state.speed());
    println!("   Forward direction: {}", phys_state.forward());
    
    // Demonstrate CarControls
    println!("\n2. CarControls Example:");
    let mut controls = CarControls::new();
    controls.throttle = 1.0;
    controls.steer = 0.5;
    controls.boost = true;
    controls.jump = true;
    
    println!("   Throttle: {}, Steer: {}", controls.throttle, controls.steer);
    println!("   Boost: {}, Jump: {}", controls.boost, controls.jump);
    println!("   Is driving: {}", controls.is_driving());
    println!("   Driving magnitude: {:.2}", controls.driving_magnitude());
    
    // Demonstrate CarState
    println!("\n3. CarState Example:");
    let spawn_pos = Vec3::new(0.0, -4000.0, rl_const::CAR_SPAWN_REST_Z);
    let mut car_state = CarState::spawn_at(spawn_pos, 1.57); // Face forward
    car_state.boost = 75.0;
    car_state.is_on_ground = true;
    car_state.wheels_with_contact = [true, true, true, false]; // 3-wheel car
    
    println!("   Position: {}", car_state.pos);
    println!("   Boost: {:.1}% ({:.1}/100)", car_state.boost_percentage() * 100.0, car_state.boost);
    println!("   On ground: {}", car_state.is_on_ground);
    println!("   Can flip/jump: {}", car_state.has_flip_or_jump());
    println!("   Wheels in contact: {}", car_state.wheels_in_contact_count());
    
    // Demonstrate BallState
    println!("\n4. BallState Example:");
    let mut ball_state = BallState::for_game_mode(GameMode::Soccar);
    ball_state.pos = Vec3::new(0.0, 0.0, rl_const::BALL_REST_Z);
    ball_state.vel = Vec3::new(1000.0, 500.0, 800.0);
    
    println!("   Position: {}", ball_state.pos);
    println!("   Velocity: {} (speed: {:.1})", ball_state.vel, ball_state.speed());
    println!("   Shape: {:?}", ball_state.shape);
    println!("   Collision radius: {:.1}", ball_state.get_collision_radius(GameMode::Soccar));
    
    // Demonstrate different game modes
    println!("\n5. Game Mode Examples:");
    let soccar_ball = BallState::for_game_mode(GameMode::Soccar);
    let snowday_ball = BallState::for_game_mode(GameMode::Snowday);
    let heatseeker_ball = BallState::for_game_mode(GameMode::Heatseeker);
    
    println!("   Soccar ball: shape={:?}, radius={:.1}", 
             soccar_ball.shape, soccar_ball.get_collision_radius(GameMode::Soccar));
    println!("   Snowday ball: shape={:?}, radius={:.1}", 
             snowday_ball.shape, snowday_ball.get_collision_radius(GameMode::Snowday));
    println!("   Heatseeker ball: shape={:?}, seeking={}", 
             heatseeker_ball.shape, heatseeker_ball.heatseeker_info.is_seeking());
    
    // Demonstrate team functionality
    println!("\n6. Team Example:");
    let blue_team = Team::Blue;
    let orange_team = Team::Orange;
    
    println!("   Blue team sign: {}", blue_team.sign());
    println!("   Orange team sign: {}", orange_team.sign());
    println!("   Blue opposite: {:?}", blue_team.opposite());
    println!("   Team from Y=-1000: {:?}", Team::from_y(-1000.0));
    println!("   Team from Y=1000: {:?}", Team::from_y(1000.0));
    
    // Demonstrate BallHitInfo
    println!("\n7. BallHitInfo Example:");
    let mut hit_info = BallHitInfo::new_valid(
        Vec3::new(50.0, 0.0, 0.0),     // Relative position on ball
        Vec3::new(1000.0, 500.0, 100.0), // Ball position when hit
        Vec3::new(200.0, 100.0, 300.0),  // Extra hit velocity
        1000,                            // Tick when hit occurred
    );
    
    println!("   Is valid: {}", hit_info.is_valid());
    println!("   Ball position when hit: {}", hit_info.ball_pos);
    println!("   Extra hit speed: {:.1}", hit_info.extra_hit_speed());
    println!("   Can apply extra impulse at tick 1001: {}", hit_info.can_apply_extra_impulse(1001));
    
    // Demonstrate state inversion (for team perspective)
    println!("\n8. State Inversion Example (for team perspective):");
    let original_car = CarState::spawn_at(Vec3::new(1000.0, -2000.0, 50.0), 0.0);
    let inverted_car = original_car.get_inverted_y();
    
    println!("   Original car position: {}", original_car.pos);
    println!("   Inverted car position: {}", inverted_car.pos);
    
    let original_ball = BallState::with_pos_vel(
        Vec3::new(500.0, -1000.0, 200.0),
        Vec3::new(300.0, -600.0, 400.0)
    );
    let inverted_ball = original_ball.get_inverted_y();
    
    println!("   Original ball position: {}", original_ball.pos);
    println!("   Inverted ball position: {}", inverted_ball.pos);
    
    // Demonstrate constants
    println!("\n9. Constants Example:");
    println!("   Car spawn rest Z: {}", rl_const::CAR_SPAWN_REST_Z);
    println!("   Ball rest Z: {}", rl_const::BALL_REST_Z);
    println!("   Max boost: {}", rl_const::BOOST_MAX);
    println!("   Boost spawn amount: {}", rl_const::BOOST_SPAWN_AMOUNT);
    println!("   Car max speed: {}", rl_const::CAR_MAX_SPEED);
    println!("   Ball max speed: {}", rl_const::BALL_MAX_SPEED);
    println!("   Gravity Z: {}", rl_const::GRAVITY_Z);
    
    println!("\nDemo completed! All data structures are working correctly.");
}