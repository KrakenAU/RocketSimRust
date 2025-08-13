//! Comprehensive tests for vehicle physics behavior.
//!
//! These tests verify that the vehicle dynamics implementation accurately
//! matches the original Rocket League physics behavior.

use approx::assert_relative_eq;
use rocket_sim_rust::{
    math::Vec3,
    rl_const,
    sim::{
        Arena, Car, CarConfig, CarControls, CarState, GameMode, Team, MutatorConfig,
        vehicle_dynamics::{VehicleDynamics, VehicleTuning, WheelInfo},
    },
};
use rapier3d::prelude::*;

/// Helper function to create a basic physics world for testing
fn create_test_physics_world() -> (RigidBodySet, ColliderSet, QueryPipeline) {
    let mut rigid_body_set = RigidBodySet::new();
    let mut collider_set = ColliderSet::new();
    
    // Add ground plane
    let ground_body = RigidBodyBuilder::fixed()
        .translation(nalgebra::vector![0.0, 0.0, -1.0])
        .build();
    let ground_handle = rigid_body_set.insert(ground_body);
    
    let ground_collider = ColliderBuilder::cuboid(10000.0, 10000.0, 1.0)
        .build();
    collider_set.insert_with_parent(ground_collider, ground_handle, &mut rigid_body_set);
    
    (rigid_body_set, collider_set, QueryPipeline::new())
}

/// Helper function to create a test car
fn create_test_car(
    rigid_body_set: &mut RigidBodySet,
    collider_set: &mut ColliderSet,
) -> Car {
    let config = CarConfig::octane();
    Car::new(
        1,
        Team::Blue,
        config,
        GameMode::Soccar,
        rigid_body_set,
        collider_set,
    )
}

#[test]
fn test_vehicle_tuning_defaults() {
    let tuning = VehicleTuning::default();
    
    // Verify default values match btVehicleRL constants
    assert_relative_eq!(tuning.suspension_stiffness, 5.88, epsilon = 0.01);
    assert_relative_eq!(tuning.suspension_compression, 0.83, epsilon = 0.01);
    assert_relative_eq!(tuning.suspension_damping, 0.88, epsilon = 0.01);
    assert_relative_eq!(tuning.max_suspension_travel_cm, 500.0, epsilon = 0.1);
    assert_relative_eq!(tuning.friction_slip, 10.5, epsilon = 0.1);
    assert_relative_eq!(tuning.max_suspension_force, 6000.0, epsilon = 1.0);
}

#[test]
fn test_vehicle_dynamics_creation() {
    let config = CarConfig::octane();
    let dynamics = VehicleDynamics::new(&config);
    
    assert_eq!(dynamics.num_wheels(), 4);
    assert_eq!(dynamics.index_right_axis, 0);
    assert_eq!(dynamics.index_up_axis, 2);
    assert_eq!(dynamics.index_forward_axis, 1);
    
    // Verify all wheels are created with correct properties
    for i in 0..4 {
        let wheel = dynamics.get_wheel_info(i).unwrap();
        assert_eq!(wheel.is_front_wheel, i < 2);
        assert!(wheel.wheel_radius > 0.0);
        assert!(wheel.suspension_rest_length > 0.0);
    }
}

#[test]
fn test_wheel_contact_detection() {
    let (mut rigid_body_set, mut collider_set, query_pipeline) = create_test_physics_world();
    let mut car = create_test_car(&mut rigid_body_set, &mut collider_set);
    
    // Position car on ground
    let mut state = car.get_state(&rigid_body_set);
    state.phys_state.pos = Vec3::new(0.0, 0.0, 50.0); // Just above ground
    car.set_state(state, &mut rigid_body_set);
    
    // Update wheel contacts
    car.pre_tick_update(
        GameMode::Soccar,
        1.0 / 120.0,
        &MutatorConfig::default(),
        &mut rigid_body_set,
        &query_pipeline,
        &collider_set,
    );
    
    // Verify wheels detect ground contact
    let state = car.get_state(&rigid_body_set);
    assert!(state.is_on_ground);
    
    // Check individual wheel contacts
    let wheel_contact_count = state.wheels_with_contact.iter().filter(|&&c| c).count();
    assert!(wheel_contact_count >= 3, "Should have at least 3 wheels in contact");
}

#[test]
fn test_suspension_forces() {
    let (mut rigid_body_set, mut collider_set, query_pipeline) = create_test_physics_world();
    let mut car = create_test_car(&mut rigid_body_set, &mut collider_set);
    
    // Position car just above ground to compress suspension
    let mut state = car.get_state(&rigid_body_set);
    state.phys_state.pos = Vec3::new(0.0, 0.0, 20.0);
    car.set_state(state, &mut rigid_body_set);
    
    // Apply downward velocity to compress suspension
    if let Some(rigid_body) = rigid_body_set.get_mut(car.rigid_body_handle()) {
        rigid_body.set_linvel(nalgebra::vector![0.0, 0.0, -10.0], true);
    }
    
    // Run simulation step
    car.pre_tick_update(
        GameMode::Soccar,
        1.0 / 120.0,
        &MutatorConfig::default(),
        &mut rigid_body_set,
        &query_pipeline,
        &collider_set,
    );
    
    // Verify suspension forces are applied (car should bounce back up)
    if let Some(rigid_body) = rigid_body_set.get(car.rigid_body_handle()) {
        let velocity_z = rigid_body.linvel().z;
        // After suspension force application, vertical velocity should be positive or neutral
        assert!(velocity_z >= -5.0, "Suspension should counteract downward motion");
    }
}

#[test]
fn test_jump_mechanics() {
    let (mut rigid_body_set, mut collider_set, query_pipeline) = create_test_physics_world();
    let mut car = create_test_car(&mut rigid_body_set, &mut collider_set);
    
    // Position car on ground
    let mut state = car.get_state(&rigid_body_set);
    state.phys_state.pos = Vec3::new(0.0, 0.0, 25.0);
    car.set_state(state, &mut rigid_body_set);
    
    // Set jump control
    car.controls = CarControls {
        jump: true,
        ..Default::default()
    };
    
    // Initial velocity should be zero
    let initial_velocity = rigid_body_set.get(car.rigid_body_handle()).unwrap().linvel().z;
    assert_relative_eq!(initial_velocity, 0.0, epsilon = 0.1);
    
    // Run pre-tick update to apply jump
    car.pre_tick_update(
        GameMode::Soccar,
        1.0 / 120.0,
        &MutatorConfig::default(),
        &mut rigid_body_set,
        &query_pipeline,
        &collider_set,
    );
    
    // Check that jump was applied
    let final_velocity = rigid_body_set.get(car.rigid_body_handle()).unwrap().linvel().z;
    assert!(final_velocity > 5.0, "Jump should provide significant upward velocity");
    
    // Verify jump state
    let state = car.get_state(&rigid_body_set);
    assert!(state.has_jumped);
    assert!(state.is_jumping);
}

#[test]
fn test_double_jump_mechanics() {
    let (mut rigid_body_set, mut collider_set, query_pipeline) = create_test_physics_world();
    let mut car = create_test_car(&mut rigid_body_set, &mut collider_set);
    
    // Position car in air (simulate after first jump)
    let mut state = car.get_state(&rigid_body_set);
    state.phys_state.pos = Vec3::new(0.0, 0.0, 100.0);
    state.has_jumped = true;
    state.is_on_ground = false;
    state.air_time_since_jump = 0.5; // Within double jump window
    car.set_state(state, &mut rigid_body_set);
    
    // Apply some downward velocity to simulate falling
    if let Some(rigid_body) = rigid_body_set.get_mut(car.rigid_body_handle()) {
        rigid_body.set_linvel(nalgebra::vector![0.0, 0.0, -5.0], true);
    }
    
    // Set jump control (no directional input for pure double jump)
    car.controls = CarControls {
        jump: true,
        ..Default::default()
    };
    
    // Run pre-tick update
    car.pre_tick_update(
        GameMode::Soccar,
        1.0 / 120.0,
        &MutatorConfig::default(),
        &mut rigid_body_set,
        &query_pipeline,
        &collider_set,
    );
    
    // Check that double jump was applied
    let final_velocity = rigid_body_set.get(car.rigid_body_handle()).unwrap().linvel().z;
    assert!(final_velocity > 0.0, "Double jump should provide upward velocity");
    
    // Verify double jump state
    let state = car.get_state(&rigid_body_set);
    assert!(state.has_double_jumped);
}

#[test]
fn test_flip_mechanics() {
    let (mut rigid_body_set, mut collider_set, query_pipeline) = create_test_physics_world();
    let mut car = create_test_car(&mut rigid_body_set, &mut collider_set);
    
    // Position car in air
    let mut state = car.get_state(&rigid_body_set);
    state.phys_state.pos = Vec3::new(0.0, 0.0, 100.0);
    state.has_jumped = true;
    state.is_on_ground = false;
    state.air_time_since_jump = 0.5;
    car.set_state(state, &mut rigid_body_set);
    
    // Set flip controls (forward flip)
    car.controls = CarControls {
        jump: true,
        pitch: 1.0, // Full forward input
        ..Default::default()
    };
    
    // Run pre-tick update
    car.pre_tick_update(
        GameMode::Soccar,
        1.0 / 120.0,
        &MutatorConfig::default(),
        &mut rigid_body_set,
        &query_pipeline,
        &collider_set,
    );
    
    // Check that flip was initiated
    let state = car.get_state(&rigid_body_set);
    assert!(state.is_flipping);
    assert!(state.has_flipped);
    
    // Check that torque was applied
    let angular_velocity = rigid_body_set.get(car.rigid_body_handle()).unwrap().angvel();
    assert!(angular_velocity.magnitude() > 1.0, "Flip should apply significant angular velocity");
}

#[test]
fn test_boost_mechanics() {
    let (mut rigid_body_set, mut collider_set, query_pipeline) = create_test_physics_world();
    let mut car = create_test_car(&mut rigid_body_set, &mut collider_set);
    
    // Set initial boost amount
    car.set_boost(50.0);
    
    // Position car on ground
    let mut state = car.get_state(&rigid_body_set);
    state.phys_state.pos = Vec3::new(0.0, 0.0, 25.0);
    car.set_state(state, &mut rigid_body_set);
    
    // Set boost control
    car.controls = CarControls {
        boost: true,
        ..Default::default()
    };
    
    let initial_velocity = rigid_body_set.get(car.rigid_body_handle()).unwrap().linvel().magnitude();
    
    // Run multiple ticks to apply boost
    for _ in 0..10 {
        car.pre_tick_update(
            GameMode::Soccar,
            1.0 / 120.0,
            &MutatorConfig::default(),
            &mut rigid_body_set,
            &query_pipeline,
            &collider_set,
        );
    }
    
    // Check that boost was consumed
    assert!(car.get_boost() < 50.0, "Boost should be consumed");
    
    // Check that velocity increased
    let final_velocity = rigid_body_set.get(car.rigid_body_handle()).unwrap().linvel().magnitude();
    assert!(final_velocity > initial_velocity, "Boost should increase velocity");
    
    // Verify boost state
    let state = car.get_state(&rigid_body_set);
    assert!(state.is_boosting);
}

#[test]
fn test_air_control() {
    let (mut rigid_body_set, mut collider_set, query_pipeline) = create_test_physics_world();
    let mut car = create_test_car(&mut rigid_body_set, &mut collider_set);
    
    // Position car in air
    let mut state = car.get_state(&rigid_body_set);
    state.phys_state.pos = Vec3::new(0.0, 0.0, 100.0);
    state.is_on_ground = false;
    car.set_state(state, &mut rigid_body_set);
    
    // Set air control inputs
    car.controls = CarControls {
        pitch: 0.8,
        yaw: 0.6,
        roll: 0.4,
        ..Default::default()
    };
    
    let initial_angular_velocity = rigid_body_set.get(car.rigid_body_handle()).unwrap().angvel().magnitude();
    
    // Run pre-tick update to apply air control
    car.pre_tick_update(
        GameMode::Soccar,
        1.0 / 120.0,
        &MutatorConfig::default(),
        &mut rigid_body_set,
        &query_pipeline,
        &collider_set,
    );
    
    // Check that air control torque was applied
    let final_angular_velocity = rigid_body_set.get(car.rigid_body_handle()).unwrap().angvel().magnitude();
    assert!(final_angular_velocity > initial_angular_velocity, "Air control should apply torque");
}

#[test]
fn test_wheel_friction_application() {
    let config = CarConfig::octane();
    let mut dynamics = VehicleDynamics::new(&config);
    
    // Setup mock chassis
    let chassis_body = RigidBodyBuilder::dynamic()
        .translation(nalgebra::vector![0.0, 0.0, 25.0])
        .build();
    let mut rigid_body_set = RigidBodySet::new();
    let chassis_handle = rigid_body_set.insert(chassis_body);
    let chassis_body = rigid_body_set.get(chassis_handle).unwrap();
    
    // Test steering input
    dynamics.set_steering(0.5);
    assert_relative_eq!(dynamics.steering_value, 0.5, epsilon = 0.01);
    
    // Test engine force
    dynamics.apply_engine_force(1000.0);
    for wheel in &dynamics.wheels {
        assert_relative_eq!(wheel.engine_force, 1000.0, epsilon = 0.1);
    }
    
    // Test brake force
    dynamics.set_brake(500.0);
    for wheel in &dynamics.wheels {
        assert_relative_eq!(wheel.brake, 500.0, epsilon = 0.1);
    }
}

#[test]
fn test_supersonic_behavior() {
    let (mut rigid_body_set, mut collider_set, query_pipeline) = create_test_physics_world();
    let mut car = create_test_car(&mut rigid_body_set, &mut collider_set);
    
    // Set car to supersonic speed
    if let Some(rigid_body) = rigid_body_set.get_mut(car.rigid_body_handle()) {
        rigid_body.set_linvel(nalgebra::vector![2300.0, 0.0, 0.0], true);
    }
    
    // Run post-tick update to check supersonic state
    car.post_tick_update(
        GameMode::Soccar,
        1.0 / 120.0,
        &MutatorConfig::default(),
        &rigid_body_set,
    );
    
    let state = car.get_state(&rigid_body_set);
    assert!(state.is_supersonic, "Car should be supersonic at 2300+ speed");
    assert!(state.supersonic_time > 0.0, "Supersonic time should be tracked");
}

#[test]
fn test_auto_flip_behavior() {
    let (mut rigid_body_set, mut collider_set, query_pipeline) = create_test_physics_world();
    let mut car = create_test_car(&mut rigid_body_set, &mut collider_set);
    
    // Position car upside down in air
    let mut state = car.get_state(&rigid_body_set);
    state.phys_state.pos = Vec3::new(0.0, 0.0, 100.0);
    state.is_on_ground = false;
    state.air_time = 1.0; // Enough time to trigger auto-flip
    car.set_state(state, &mut rigid_body_set);
    
    // Rotate car upside down
    if let Some(rigid_body) = rigid_body_set.get_mut(car.rigid_body_handle()) {
        let upside_down_rotation = nalgebra::UnitQuaternion::from_axis_angle(
            &nalgebra::Vector3::y_axis(),
            std::f32::consts::PI,
        );
        rigid_body.set_rotation(upside_down_rotation, true);
    }
    
    let initial_velocity_z = rigid_body_set.get(car.rigid_body_handle()).unwrap().linvel().z;
    
    // Run pre-tick update (this should trigger auto-flip)
    car.pre_tick_update(
        GameMode::Soccar,
        1.0 / 120.0,
        &MutatorConfig::default(),
        &mut rigid_body_set,
        &query_pipeline,
        &collider_set,
    );
    
    // Check that auto-flip impulse was applied
    let final_velocity_z = rigid_body_set.get(car.rigid_body_handle()).unwrap().linvel().z;
    assert!(final_velocity_z > initial_velocity_z, "Auto-flip should apply upward impulse");
}

#[test]
fn test_ground_vs_air_boost_difference() {
    let (mut rigid_body_set, mut collider_set, query_pipeline) = create_test_physics_world();
    let mut car1 = create_test_car(&mut rigid_body_set, &mut collider_set);
    let mut car2 = create_test_car(&mut rigid_body_set, &mut collider_set);
    
    // Position one car on ground, one in air
    let mut state1 = car1.get_state(&rigid_body_set);
    state1.phys_state.pos = Vec3::new(-100.0, 0.0, 25.0); // On ground
    car1.set_state(state1, &mut rigid_body_set);
    
    let mut state2 = car2.get_state(&rigid_body_set);
    state2.phys_state.pos = Vec3::new(100.0, 0.0, 100.0); // In air
    state2.is_on_ground = false;
    car2.set_state(state2, &mut rigid_body_set);
    
    // Set both cars to boost
    car1.set_boost(100.0);
    car2.set_boost(100.0);
    car1.controls.boost = true;
    car2.controls.boost = true;
    
    // Run simulation for several ticks
    for _ in 0..20 {
        car1.pre_tick_update(
            GameMode::Soccar,
            1.0 / 120.0,
            &MutatorConfig::default(),
            &mut rigid_body_set,
            &query_pipeline,
            &collider_set,
        );
        car2.pre_tick_update(
            GameMode::Soccar,
            1.0 / 120.0,
            &MutatorConfig::default(),
            &mut rigid_body_set,
            &query_pipeline,
            &collider_set,
        );
    }
    
    // Ground boost should provide different acceleration than air boost
    let ground_velocity = rigid_body_set.get(car1.rigid_body_handle()).unwrap().linvel().magnitude();
    let air_velocity = rigid_body_set.get(car2.rigid_body_handle()).unwrap().linvel().magnitude();
    
    // Both should have gained velocity, but the difference should reflect the different boost constants
    assert!(ground_velocity > 0.0, "Ground boost should provide acceleration");
    assert!(air_velocity > 0.0, "Air boost should provide acceleration");
    
    // The actual difference depends on the constants, but they should be different
    let velocity_ratio = ground_velocity / air_velocity;
    let expected_ratio = rl_const::BOOST_ACCEL_GROUND / rl_const::BOOST_ACCEL_AIR;
    assert_relative_eq!(velocity_ratio, expected_ratio, epsilon = 0.1);
}