use criterion::{black_box, criterion_group, criterion_main, Criterion};
use rocketsim::*;
use rocketsim::sim::*;
use rocketsim::math::*;

fn bench_arena_step(c: &mut Criterion) {
    c.bench_function("arena_step_single", |b| {
        let mut arena = Arena::new(GameMode::Soccar, 120.0);
        arena.add_car(Team::Blue, CarConfig::octane());
        arena.add_car(Team::Orange, CarConfig::octane());
        
        b.iter(|| {
            arena.step(black_box(1));
        });
    });
    
    c.bench_function("arena_step_batch", |b| {
        let mut arena = Arena::new(GameMode::Soccar, 120.0);
        arena.add_car(Team::Blue, CarConfig::octane());
        arena.add_car(Team::Orange, CarConfig::octane());
        
        b.iter(|| {
            arena.step(black_box(120)); // Simulate 1 second
        });
    });
}

fn bench_car_physics(c: &mut Criterion) {
    c.bench_function("car_update", |b| {
        let mut arena = Arena::new(GameMode::Soccar, 120.0);
        let car_id = arena.add_car(Team::Blue, CarConfig::octane());
        
        let controls = CarControls {
            throttle: 1.0,
            steer: 0.5,
            pitch: 0.0,
            yaw: 0.0,
            roll: 0.0,
            jump: false,
            boost: true,
            handbrake: false,
        };
        
        b.iter(|| {
            arena.set_car_controls(car_id, controls);
            arena.step(black_box(1));
        });
    });
}

fn bench_ball_physics(c: &mut Criterion) {
    c.bench_function("ball_update", |b| {
        let mut arena = Arena::new(GameMode::Soccar, 120.0);
        
        let mut ball_state = arena.get_ball().get_state();
        ball_state.vel = Vec3::new(1000.0, 1000.0, 500.0);
        arena.get_ball_mut().set_state(&ball_state);
        
        b.iter(|| {
            arena.step(black_box(1));
        });
    });
}

fn bench_collision_detection(c: &mut Criterion) {
    c.bench_function("car_ball_collision", |b| {
        let mut arena = Arena::new(GameMode::Soccar, 120.0);
        let car_id = arena.add_car(Team::Blue, CarConfig::octane());
        
        let mut car_state = arena.get_car(car_id).unwrap().get_state();
        car_state.pos = Vec3::new(0.0, 0.0, 50.0);
        arena.get_car_mut(car_id).unwrap().set_state(&car_state);
        
        let mut ball_state = arena.get_ball().get_state();
        ball_state.pos = Vec3::new(100.0, 0.0, 50.0);
        arena.get_ball_mut().set_state(&ball_state);
        
        b.iter(|| {
            arena.step(black_box(1));
        });
    });
}

fn bench_boost_pad_collection(c: &mut Criterion) {
    c.bench_function("boost_pad_collection", |b| {
        let mut arena = Arena::new(GameMode::Soccar, 120.0);
        let car_id = arena.add_car(Team::Blue, CarConfig::octane());
        
        let boost_pad_pos = arena.get_boost_pads()[0].get_pos();
        
        b.iter(|| {
            let mut car_state = arena.get_car(car_id).unwrap().get_state();
            car_state.pos = boost_pad_pos;
            car_state.boost = 0.0;
            arena.get_car_mut(car_id).unwrap().set_state(&car_state);
            arena.step(black_box(1));
        });
    });
}

fn bench_math_operations(c: &mut Criterion) {
    c.bench_function("vec3_operations", |b| {
        let v1 = Vec3::new(1.0, 2.0, 3.0);
        let v2 = Vec3::new(4.0, 5.0, 6.0);
        
        b.iter(|| {
            let sum = black_box(v1 + v2);
            let dot = black_box(v1.dot(&v2));
            let cross = black_box(v1.cross(&v2));
            let normalized = black_box(v1.normalized());
            black_box((sum, dot, cross, normalized))
        });
    });
    
    c.bench_function("rotmat_operations", |b| {
        let angle = Angle::new(0.1, 0.2, 0.3);
        
        b.iter(|| {
            let mat = black_box(RotMat::from_angles(&angle));
            let forward = black_box(mat.forward());
            let right = black_box(mat.right());
            let up = black_box(mat.up());
            black_box((forward, right, up))
        });
    });
}

fn bench_serialization(c: &mut Criterion) {
    c.bench_function("arena_serialize", |b| {
        let mut arena = Arena::new(GameMode::Soccar, 120.0);
        arena.add_car(Team::Blue, CarConfig::octane());
        arena.add_car(Team::Orange, CarConfig::octane());
        
        b.iter(|| {
            let serialized = black_box(bincode::serialize(&arena.get_ball().get_state()).unwrap());
            black_box(serialized)
        });
    });
    
    c.bench_function("arena_deserialize", |b| {
        let ball_state = BallState::default();
        let serialized = bincode::serialize(&ball_state).unwrap();
        
        b.iter(|| {
            let deserialized: BallState = black_box(bincode::deserialize(&serialized).unwrap());
            black_box(deserialized)
        });
    });
}

fn bench_game_modes(c: &mut Criterion) {
    c.bench_function("heatseeker_simulation", |b| {
        let mut config = MutatorConfig::default();
        config.boost_strength = 1.5;
        let mut arena = Arena::with_mutator(GameMode::Heatseeker, config, 120.0);
        arena.add_car(Team::Blue, CarConfig::octane());
        arena.add_car(Team::Orange, CarConfig::octane());
        
        b.iter(|| {
            arena.step(black_box(10));
        });
    });
    
    c.bench_function("dropshot_simulation", |b| {
        let mut arena = Arena::new(GameMode::Dropshot, 120.0);
        arena.add_car(Team::Blue, CarConfig::octane());
        arena.add_car(Team::Orange, CarConfig::octane());
        
        b.iter(|| {
            arena.step(black_box(10));
        });
    });
}

criterion_group!(
    benches,
    bench_arena_step,
    bench_car_physics,
    bench_ball_physics,
    bench_collision_detection,
    bench_boost_pad_collection,
    bench_math_operations,
    bench_serialization,
    bench_game_modes
);

criterion_main!(benches);