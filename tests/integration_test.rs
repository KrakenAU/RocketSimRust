use rocketsim::*;
use rocketsim::sim::*;
use rocketsim::math::*;

#[test]
fn test_arena_creation() {
    let arena = Arena::new(GameMode::Soccar, 120.0);
    assert_eq!(arena.get_tick_rate(), 120.0);
    assert_eq!(arena.get_tick_count(), 0);
}

#[test]
fn test_car_creation() {
    let mut arena = Arena::new(GameMode::Soccar, 120.0);
    let car_id = arena.add_car(Team::Blue, CarConfig::octane());
    assert!(car_id > 0);
    
    let car = arena.get_car(car_id).unwrap();
    assert_eq!(car.get_state().team, Team::Blue);
}

#[test]
fn test_ball_state() {
    let mut arena = Arena::new(GameMode::Soccar, 120.0);
    
    let initial_state = arena.get_ball().get_state();
    assert_eq!(initial_state.pos, Vec3::ZERO);
    
    let mut new_state = initial_state;
    new_state.pos = Vec3::new(100.0, 200.0, 300.0);
    arena.get_ball_mut().set_state(&new_state);
    
    let updated_state = arena.get_ball().get_state();
    assert_eq!(updated_state.pos, Vec3::new(100.0, 200.0, 300.0));
}

#[test]
fn test_simulation_step() {
    let mut arena = Arena::new(GameMode::Soccar, 120.0);
    let car_id = arena.add_car(Team::Blue, CarConfig::octane());
    
    let initial_tick = arena.get_tick_count();
    arena.step(1);
    assert_eq!(arena.get_tick_count(), initial_tick + 1);
    
    arena.step(10);
    assert_eq!(arena.get_tick_count(), initial_tick + 11);
}

#[test]
fn test_car_controls() {
    let mut arena = Arena::new(GameMode::Soccar, 120.0);
    let car_id = arena.add_car(Team::Blue, CarConfig::octane());
    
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
    
    arena.set_car_controls(car_id, controls);
    arena.step(1);
    
    let car = arena.get_car(car_id).unwrap();
    let state = car.get_state();
    assert!(state.is_jumping);
}

#[test]
fn test_boost_pads() {
    let arena = Arena::new(GameMode::Soccar, 120.0);
    let boost_pads = arena.get_boost_pads();
    
    assert!(boost_pads.len() > 0);
    
    for pad in boost_pads {
        assert!(pad.get_boost_amount() == 12.0 || pad.get_boost_amount() == 100.0);
    }
}

#[test]
fn test_game_modes() {
    let modes = vec![
        GameMode::Soccar,
        GameMode::Hoops,
        GameMode::Snowday,
        GameMode::Dropshot,
        GameMode::Heatseeker,
    ];
    
    for mode in modes {
        let arena = Arena::new(mode, 120.0);
        assert_eq!(arena.get_tick_rate(), 120.0);
        
        let ball = arena.get_ball();
        match mode {
            GameMode::Snowday => assert_eq!(ball.get_state().ball_shape, BallShape::Puck),
            _ => assert_eq!(ball.get_state().ball_shape, BallShape::Sphere),
        }
    }
}

#[test]
fn test_mutator_config() {
    let mut config = MutatorConfig::default();
    config.boost_strength = 2.0;
    config.gravity_scale = 0.5;
    
    let arena = Arena::with_mutator(GameMode::Soccar, config, 120.0);
    assert_eq!(arena.get_tick_rate(), 120.0);
}

#[test]
fn test_car_configs() {
    let configs = vec![
        ("Octane", CarConfig::octane()),
        ("Dominus", CarConfig::dominus()),
        ("Plank", CarConfig::plank()),
        ("Breakout", CarConfig::breakout()),
        ("Hybrid", CarConfig::hybrid()),
        ("Merc", CarConfig::merc()),
    ];
    
    for (name, config) in configs {
        let mut arena = Arena::new(GameMode::Soccar, 120.0);
        let car_id = arena.add_car(Team::Blue, config);
        assert!(car_id > 0, "Failed to create car with config: {}", name);
    }
}

#[test]
fn test_math_operations() {
    let v1 = Vec3::new(1.0, 2.0, 3.0);
    let v2 = Vec3::new(4.0, 5.0, 6.0);
    
    let dot = v1.dot(&v2);
    assert_eq!(dot, 32.0);
    
    let cross = v1.cross(&v2);
    assert_eq!(cross, Vec3::new(-3.0, 6.0, -3.0));
    
    let normalized = v1.normalized();
    assert!((normalized.length() - 1.0).abs() < 0.001);
}

#[test]
fn test_rotation_matrix() {
    let angle = Angle::new(0.0, 0.0, std::f32::consts::PI / 2.0);
    let rot_mat = RotMat::from_angles(&angle);
    
    let forward = rot_mat.forward();
    assert!((forward.x - 0.0).abs() < 0.001);
    assert!((forward.y - 1.0).abs() < 0.001);
    assert!((forward.z - 0.0).abs() < 0.001);
}