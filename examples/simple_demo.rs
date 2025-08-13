use rocketsim::math::*;
use rocketsim::sim::*;
use rocketsim::rl_const;

fn main() {
    println!("=== RocketSim Rust - Simple Demo ===\n");
    
    // Demonstrate math operations
    println!("Math Operations:");
    let v1 = Vec3::new(1.0, 2.0, 3.0);
    let v2 = Vec3::new(4.0, 5.0, 6.0);
    println!("  v1 = {:?}", v1);
    println!("  v2 = {:?}", v2);
    println!("  v1 + v2 = {:?}", v1 + v2);
    println!("  v1 · v2 = {}", v1.dot(&v2));
    println!("  v1 × v2 = {:?}", v1.cross(&v2));
    println!("  |v1| = {}", v1.length());
    
    // Demonstrate rotation matrices
    println!("\nRotation Matrices:");
    let angle = Angle::new(0.0, 0.0, std::f32::consts::PI / 2.0);
    let rot_mat = RotMat::from_angles(&angle);
    println!("  Rotation (0, 0, π/2):");
    println!("  Forward: {:?}", rot_mat.forward);
    println!("  Right:   {:?}", rot_mat.right);
    println!("  Up:      {:?}", rot_mat.up);
    
    // Demonstrate car configurations
    println!("\nCar Configurations:");
    let configs = [
        ("Octane", CarConfig::octane()),
        ("Dominus", CarConfig::dominus()),
        ("Plank", CarConfig::plank()),
    ];
    
    for (name, config) in &configs {
        println!("  {} hitbox: ({:.1}, {:.1}, {:.1})", 
            name, config.hitbox_size.x, config.hitbox_size.y, config.hitbox_size.z);
    }
    
    // Demonstrate game constants
    println!("\nGame Constants:");
    println!("  Gravity: {} uu/s²", rl_const::GRAVITY_Z);
    println!("  Ball mass: {} kg", rl_const::BALL_MASS);
    println!("  Ball radius: {} uu", rl_const::BALL_COLLISION_RADIUS_SOCCAR);
    println!("  Car mass: {} kg", rl_const::CAR_MASS);
    println!("  Max car speed: {} uu/s", rl_const::CAR_MAX_SPEED);
    println!("  Supersonic speed: {} uu/s", rl_const::SUPERSONIC_THRESHOLD);
    
    // Demonstrate state structures
    println!("\nState Structures:");
    let mut car_state = CarState::default();
    car_state.pos = Vec3::new(0.0, 0.0, 17.0);
    car_state.vel = Vec3::new(500.0, 0.0, 0.0);
    car_state.boost = 50.0;
    car_state.team = Team::Blue;
    println!("  Car state: pos=({:.0}, {:.0}, {:.0}), speed={:.0} uu/s, boost={:.0}%",
        car_state.pos.x, car_state.pos.y, car_state.pos.z,
        car_state.vel.length(), car_state.boost);
    
    let mut ball_state = BallState::default();
    ball_state.pos = Vec3::new(0.0, 0.0, 93.0);
    ball_state.vel = Vec3::new(0.0, 1000.0, 500.0);
    println!("  Ball state: pos=({:.0}, {:.0}, {:.0}), speed={:.0} uu/s",
        ball_state.pos.x, ball_state.pos.y, ball_state.pos.z,
        ball_state.vel.length());
    
    // Demonstrate controls
    println!("\nCar Controls:");
    let controls = CarControls {
        throttle: 1.0,
        steer: -0.5,
        pitch: 0.0,
        yaw: 0.25,
        roll: 0.0,
        jump: true,
        boost: false,
        handbrake: false,
    };
    println!("  Throttle: {}", controls.throttle);
    println!("  Steer: {}", controls.steer);
    println!("  Jump: {}", controls.jump);
    println!("  Boost: {}", controls.boost);
    
    // Demonstrate mutator configurations
    println!("\nMutator Configurations:");
    let mut mutator = MutatorConfig::default();
    mutator.gravity_scale = 0.5;
    mutator.boost_strength = 2.0;
    println!("  Low gravity: {}x", mutator.gravity_scale);
    println!("  Boost strength: {}x", mutator.boost_strength);
    
    // Demonstrate serialization
    println!("\nSerialization:");
    let serialized = bincode::serialize(&ball_state).unwrap();
    println!("  Serialized ball state to {} bytes", serialized.len());
    let deserialized: BallState = bincode::deserialize(&serialized).unwrap();
    assert_eq!(ball_state, deserialized);
    println!("  Successfully deserialized ball state");
    
    println!("\n✅ RocketSim Rust demo completed successfully!");
}