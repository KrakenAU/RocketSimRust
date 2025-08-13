//! Arena physics simulation core using Rapier3D.
//!
//! This module provides the Arena struct that manages the complete physics
//! simulation environment, including cars, ball, collision shapes, and
//! game logic. It replaces the Bullet Physics implementation with Rapier3D.

use crate::math::Vec3;
use crate::rl_const;
use crate::sim::{GameMode, Team, ArenaConfig, MutatorConfig};
use log::{info, debug, warn, error};
use crate::sim::ball::Ball;
use crate::sim::car::Car;
use crate::sim::boost_pad::BoostPad;
use crate::sim::{CarConfig, BallState};
use rapier3d::prelude::*;
// use rapier3d::pipeline::ContactEvent;  // Not used currently
use nalgebra::Vector3;
use std::collections::HashMap;

/// Callback function type for goal score events
pub type GoalScoreEventFn = Box<dyn Fn(&Arena, Team) + Send + Sync>;

/// Callback function type for car bump events  
pub type CarBumpEventFn = Box<dyn Fn(&Arena, u32, u32, bool) + Send + Sync>;

/// The main physics simulation container for RocketSim.
///
/// Arena manages the complete game simulation including:
/// - Physics world (Rapier3D)
/// - Cars and their interactions
/// - Ball physics and game mode behaviors
/// - Boost pads and their mechanics
/// - Arena collision geometry
/// - Game mode specific logic
pub struct Arena {
    /// Current game mode being simulated
    pub game_mode: GameMode,
    
    /// Configuration for arena-specific settings
    config: ArenaConfig,
    
    /// Configuration for mutator/gameplay modifiers
    mutator_config: MutatorConfig,
    
    /// Time step for each physics simulation tick (1/tickrate)
    pub tick_time: f32,
    
    /// Total number of ticks this arena has been simulated
    pub tick_count: u64,
    
    /// Physics world components
    rigid_body_set: RigidBodySet,
    collider_set: ColliderSet,
    gravity: Vector3<Real>,
    integration_parameters: IntegrationParameters,
    physics_pipeline: PhysicsPipeline,
    island_manager: IslandManager,
    broad_phase: BroadPhaseMultiSap,
    narrow_phase: NarrowPhase,
    impulse_joint_set: ImpulseJointSet,
    multibody_joint_set: MultibodyJointSet,
    ccd_solver: CCDSolver,
    query_pipeline: QueryPipeline,
    physics_hooks: (),
    event_handler: ChannelEventCollector,
    
    /// Ball instance
    ball: Option<Ball>,
    
    /// All cars in the arena
    cars: HashMap<u32, Car>,
    
    /// Next car ID to assign
    last_car_id: u32,
    
    /// Boost pads in the arena
    boost_pads: Vec<BoostPad>,
    
    /// Arena collision rigid bodies (walls, floor, ceiling)
    world_collision_bodies: Vec<RigidBodyHandle>,
    
    /// Goal score event callback
    goal_score_callback: Option<GoalScoreEventFn>,
    
    /// Car bump event callback
    car_bump_callback: Option<CarBumpEventFn>,
}

impl Arena {
    /// Creates a new Arena instance for the specified game mode.
    pub fn new(
        game_mode: GameMode,
        config: ArenaConfig,
        tick_rate: f32,
    ) -> Self {
        info!("Creating new Arena for game mode: {:?} with tick rate: {:.1} Hz", game_mode, tick_rate);
        let mut arena = Self {
            game_mode,
            config: config.clone(),
            mutator_config: MutatorConfig::default(),
            tick_time: 1.0 / tick_rate,
            tick_count: 0,
            
            rigid_body_set: RigidBodySet::new(),
            collider_set: ColliderSet::new(),
            gravity: vector![0.0, 0.0, -rl_const::GRAVITY_Z],
            integration_parameters: IntegrationParameters::default(),
            physics_pipeline: PhysicsPipeline::new(),
            island_manager: IslandManager::new(),
            broad_phase: BroadPhaseMultiSap::new(),
            narrow_phase: NarrowPhase::new(),
            impulse_joint_set: ImpulseJointSet::new(),
            multibody_joint_set: MultibodyJointSet::new(),
            ccd_solver: CCDSolver::new(),
            query_pipeline: QueryPipeline::new(),
            physics_hooks: (),
            event_handler: {
                let (collision_send, _collision_recv) = crossbeam::channel::unbounded();
                let (contact_force_send, _contact_force_recv) = crossbeam::channel::unbounded();
                ChannelEventCollector::new(collision_send, contact_force_send)
            },
            
            ball: None,
            cars: HashMap::new(),
            last_car_id: 0,
            boost_pads: Vec::new(),
            world_collision_bodies: Vec::new(),
            goal_score_callback: None,
            car_bump_callback: None,
        };
        
        // Set up arena collision geometry
        arena.setup_arena_collision_shapes();
        
        // Create the ball
        arena.create_ball();
        
        // Create boost pads
        arena.setup_boost_pads();
        
        debug!("Arena initialization completed. Cars: {}, Boost pads: {}", 
               arena.cars.len(), arena.boost_pads.len());
        
        arena
    }
    
    /// Sets up the collision shapes for the arena (walls, floor, ceiling, goals).
    fn setup_arena_collision_shapes(&mut self) {
        match self.game_mode {
            GameMode::Soccar => self.setup_soccar_collision(),
            GameMode::Hoops => self.setup_hoops_collision(),
            GameMode::Dropshot => self.setup_dropshot_collision(),
            GameMode::Snowday => self.setup_snowday_collision(),
            GameMode::Heatseeker => self.setup_heatseeker_collision(),
            GameMode::TheVoid => {}, // No collision shapes for THE_VOID
        }
    }
    
    /// Sets up collision shapes for Soccar mode.
    fn setup_soccar_collision(&mut self) {
        // Floor
        let floor_collider = ColliderBuilder::cuboid(
            rl_const::SOCCAR_FIELD_LENGTH / 2.0,
            rl_const::SOCCAR_FIELD_WIDTH / 2.0,
            10.0, // Thickness
        )
        .translation(vector![0.0, 0.0, -10.0])
        .friction(rl_const::ARENA_FRICTION)
        .restitution(rl_const::ARENA_RESTITUTION)
        .build();
        
        let floor_body = RigidBodyBuilder::fixed().build();
        let floor_handle = self.rigid_body_set.insert(floor_body);
        self.collider_set.insert_with_parent(floor_collider, floor_handle, &mut self.rigid_body_set);
        self.world_collision_bodies.push(floor_handle);
        
        // Side walls
        self.add_arena_wall(
            rl_const::SOCCAR_FIELD_LENGTH / 2.0 + 50.0, 0.0, rl_const::SOCCAR_WALL_HEIGHT / 2.0,
            100.0, rl_const::SOCCAR_FIELD_WIDTH / 2.0 + 100.0, rl_const::SOCCAR_WALL_HEIGHT / 2.0,
        );
        self.add_arena_wall(
            -rl_const::SOCCAR_FIELD_LENGTH / 2.0 - 50.0, 0.0, rl_const::SOCCAR_WALL_HEIGHT / 2.0,
            100.0, rl_const::SOCCAR_FIELD_WIDTH / 2.0 + 100.0, rl_const::SOCCAR_WALL_HEIGHT / 2.0,
        );
        
        // End walls
        self.add_arena_wall(
            0.0, rl_const::SOCCAR_FIELD_WIDTH / 2.0 + 50.0, rl_const::SOCCAR_WALL_HEIGHT / 2.0,
            rl_const::SOCCAR_FIELD_LENGTH / 2.0 + 100.0, 100.0, rl_const::SOCCAR_WALL_HEIGHT / 2.0,
        );
        self.add_arena_wall(
            0.0, -rl_const::SOCCAR_FIELD_WIDTH / 2.0 - 50.0, rl_const::SOCCAR_WALL_HEIGHT / 2.0,
            rl_const::SOCCAR_FIELD_LENGTH / 2.0 + 100.0, 100.0, rl_const::SOCCAR_WALL_HEIGHT / 2.0,
        );
        
        // TODO: Add goals, curved corners, ceiling
    }
    
    /// Sets up collision shapes for other game modes (simplified).
    fn setup_hoops_collision(&mut self) {
        // TODO: Implement Hoops-specific collision geometry
        self.setup_soccar_collision(); // Use Soccar as base for now
    }
    
    fn setup_dropshot_collision(&mut self) {
        // TODO: Implement Dropshot-specific collision geometry with tiles
        self.setup_soccar_collision(); // Use Soccar as base for now
    }
    
    fn setup_snowday_collision(&mut self) {
        // TODO: Implement Snowday-specific collision geometry
        self.setup_soccar_collision(); // Use Soccar as base for now
    }
    
    fn setup_heatseeker_collision(&mut self) {
        // TODO: Implement Heatseeker-specific collision geometry
        self.setup_soccar_collision(); // Use Soccar as base for now
    }
    
    /// Helper function to add a wall to the arena.
    fn add_arena_wall(&mut self, x: f32, y: f32, z: f32, half_x: f32, half_y: f32, half_z: f32) {
        let wall_collider = ColliderBuilder::cuboid(half_x, half_y, half_z)
            .translation(vector![x, y, z])
            .friction(rl_const::ARENA_FRICTION)
            .restitution(rl_const::ARENA_RESTITUTION)
            .build();
        
        let wall_body = RigidBodyBuilder::fixed().build();
        let wall_handle = self.rigid_body_set.insert(wall_body);
        self.collider_set.insert_with_parent(wall_collider, wall_handle, &mut self.rigid_body_set);
        self.world_collision_bodies.push(wall_handle);
    }
    
    /// Creates the ball for this arena.
    fn create_ball(&mut self) {
        let ball = Ball::new(
            self.game_mode,
            &self.mutator_config,
            &mut self.rigid_body_set,
            &mut self.collider_set,
        );
        self.ball = Some(ball);
    }
    
    /// Sets up boost pads based on the game mode.
    fn setup_boost_pads(&mut self) {
        match self.game_mode {
            GameMode::Soccar | GameMode::Heatseeker | GameMode::Snowday => {
                // Add small boost pads
                for &pos in &rl_const::BOOST_PADS_SMALL_SOCCAR {
                    let boost_pad = BoostPad::new(crate::sim::BoostPadConfig {
                        pos,
                        is_big: false,
                    });
                    self.boost_pads.push(boost_pad);
                }
                
                // Add big boost pads
                for &pos in &rl_const::BOOST_PADS_BIG_SOCCAR {
                    let boost_pad = BoostPad::new(crate::sim::BoostPadConfig {
                        pos,
                        is_big: true,
                    });
                    self.boost_pads.push(boost_pad);
                }
            }
            GameMode::Hoops => {
                // Add small boost pads
                for &pos in &rl_const::BOOST_PADS_SMALL_HOOPS {
                    let boost_pad = BoostPad::new(crate::sim::BoostPadConfig {
                        pos,
                        is_big: false,
                    });
                    self.boost_pads.push(boost_pad);
                }
                
                // Add big boost pads
                for &pos in &rl_const::BOOST_PADS_BIG_HOOPS {
                    let boost_pad = BoostPad::new(crate::sim::BoostPadConfig {
                        pos,
                        is_big: true,
                    });
                    self.boost_pads.push(boost_pad);
                }
            }
            GameMode::Dropshot => {
                // TODO: Implement Dropshot boost pad layout
            }
            GameMode::TheVoid => {}
        }
    }
    
    /// Gets the current mutator configuration.
    pub fn get_mutator_config(&self) -> &MutatorConfig {
        &self.mutator_config
    }
    
    /// Sets a new mutator configuration and updates physics accordingly.
    pub fn set_mutator_config(&mut self, mutator_config: MutatorConfig) {
        let ball_changed = mutator_config.ball_radius != self.mutator_config.ball_radius ||
                          mutator_config.ball_mass != self.mutator_config.ball_mass;
        let gravity_changed = mutator_config.gravity != self.mutator_config.gravity;
        
        self.mutator_config = mutator_config.clone();
        
        // Update gravity
        if gravity_changed {
            self.gravity = vector![mutator_config.gravity.x, mutator_config.gravity.y, mutator_config.gravity.z];
        }
        
        // Recreate ball if its properties changed
        if ball_changed {
            self.create_ball();
        }
        
        // TODO: Update car masses if changed
    }
    
    /// Gets the tick rate (1 / tick_time).
    pub fn get_tick_rate(&self) -> f32 {
        1.0 / self.tick_time
    }
    
    /// Adds a new car to the arena.
    pub fn add_car(&mut self, team: Team, config: CarConfig) -> u32 {
        self.last_car_id += 1;
        let car_id = self.last_car_id;
        
        debug!("Adding car {} to team {:?}", car_id, team);
        
        let car = Car::new(
            car_id,
            team,
            config,
            self.game_mode,
            &mut self.rigid_body_set,
            &mut self.collider_set,
        );
        
        self.cars.insert(car_id, car);
        info!("Car {} added successfully. Total cars: {}", car_id, self.cars.len());
        car_id
    }
    
    /// Removes a car from the arena.
    pub fn remove_car(&mut self, car_id: u32) -> bool {
        debug!("Attempting to remove car {}", car_id);
        if let Some(car) = self.cars.remove(&car_id) {
            // Remove physics bodies
            self.rigid_body_set.remove(
                car.rigid_body_handle(),
                &mut self.island_manager,
                &mut self.collider_set,
                &mut self.impulse_joint_set,
                &mut self.multibody_joint_set,
                true,
            );
            info!("Car {} removed successfully. Remaining cars: {}", car_id, self.cars.len());
            true
        } else {
            warn!("Failed to remove car {}: car not found", car_id);
            false
        }
    }
    
    /// Gets a reference to a car by ID.
    pub fn get_car(&self, car_id: u32) -> Option<&Car> {
        self.cars.get(&car_id)
    }
    
    /// Gets a mutable reference to a car by ID.
    pub fn get_car_mut(&mut self, car_id: u32) -> Option<&mut Car> {
        self.cars.get_mut(&car_id)
    }
    
    /// Gets all cars in the arena.
    pub fn get_cars(&self) -> &HashMap<u32, Car> {
        &self.cars
    }
    
    /// Gets the ball state.
    pub fn get_ball_state(&mut self) -> Option<BallState> {
        self.ball.as_mut().map(|ball| ball.get_state(&self.rigid_body_set))
    }
    
    /// Sets the ball state.
    pub fn set_ball_state(&mut self, state: BallState) {
        if let Some(ball) = &mut self.ball {
            ball.set_state(state, &mut self.rigid_body_set);
        }
    }
    
    /// Gets all boost pads in the arena.
    pub fn get_boost_pads(&self) -> &[BoostPad] {
        &self.boost_pads
    }
    
    /// Sets the goal score event callback.
    pub fn set_goal_score_callback(&mut self, callback: GoalScoreEventFn) {
        if self.game_mode == GameMode::TheVoid {
            panic!("Cannot set goal score callback in THE_VOID game mode");
        }
        self.goal_score_callback = Some(callback);
    }
    
    /// Sets the car bump event callback.
    pub fn set_car_bump_callback(&mut self, callback: CarBumpEventFn) {
        self.car_bump_callback = Some(callback);
    }
    
    /// Advances the simulation by the specified number of ticks.
    pub fn step(&mut self, ticks_to_simulate: u64) {
        for _ in 0..ticks_to_simulate {
            self.step_once();
        }
    }
    
    /// Advances the simulation by one tick.
    fn step_once(&mut self) {
        // Pre-tick updates for all entities
        self.pre_tick_update();
        
        // Run physics simulation
        self.physics_pipeline.step(
            &self.gravity,
            &self.integration_parameters,
            &mut self.island_manager,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.rigid_body_set,
            &mut self.collider_set,
            &mut self.impulse_joint_set,
            &mut self.multibody_joint_set,
            &mut self.ccd_solver,
            Some(&mut self.query_pipeline),
            &self.physics_hooks,
            &self.event_handler,
        );
        
        // Process collision events
        self.process_collision_events();
        
        // Post-tick updates for all entities
        self.post_tick_update();
        
        // Update boost pads
        self.update_boost_pads();
        
        // Check for goals and other game events
        self.check_game_events();
        
        // Finish physics tick (apply cached impulses)
        self.finish_physics_tick();
        
        self.tick_count += 1;
    }
    
    /// Performs pre-tick updates for all entities.
    fn pre_tick_update(&mut self) {
        // Update ball
        if let Some(ball) = &mut self.ball {
            ball.pre_tick_update(
                self.game_mode,
                self.tick_time,
                &mut self.rigid_body_set,
            );
        }
        
        // Update cars
        let car_ids: Vec<u32> = self.cars.keys().cloned().collect();
        for car_id in car_ids {
            if let Some(car) = self.cars.get_mut(&car_id) {
                car.pre_tick_update(
                    self.game_mode,
                    self.tick_time,
                    &self.mutator_config,
                    &mut self.rigid_body_set,
                    &self.query_pipeline,
                    &self.collider_set,
                );
            }
        }
    }
    
    /// Processes collision events from the physics simulation.
    fn process_collision_events(&mut self) {
        // Drain collision events and process them
        // TODO: Implement contact event handling when collision callbacks are needed
        // while let Ok(contact_event) = self.event_handler.contact_events.try_recv() {
        //     self.handle_contact_event(contact_event);
        // }
    }
    
    /// Handles a single contact event.
    #[allow(dead_code)]
    fn handle_contact_event(&mut self, _event: ContactForceEvent) {
        // For now, just handle the basic collision detection
        // TODO: Implement proper contact event handling when needed
    }
    
    /// Handles when a collision starts between two colliders.
    #[allow(dead_code)]
    fn handle_collision_started(&mut self, collider1: ColliderHandle, collider2: ColliderHandle) {
        // Determine what types of objects are colliding
        let ball_collider = self.ball.as_ref().map(|b| b.collider_handle());
        let car_colliders: HashMap<ColliderHandle, u32> = self.cars.iter()
            .map(|(id, car)| (car.collider_handle(), *id))
            .collect();
        
        // Check for ball-car collision
        if Some(collider1) == ball_collider {
            if let Some(&car_id) = car_colliders.get(&collider2) {
                self.handle_ball_car_collision(car_id);
            }
        } else if Some(collider2) == ball_collider {
            if let Some(&car_id) = car_colliders.get(&collider1) {
                self.handle_ball_car_collision(car_id);
            }
        }
        
        // Check for car-car collision
        if let (Some(&car1_id), Some(&car2_id)) = (
            car_colliders.get(&collider1),
            car_colliders.get(&collider2),
        ) {
            self.handle_car_car_collision(car1_id, car2_id);
        }
        
        // Check for ball-world collision
        if Some(collider1) == ball_collider && self.is_world_collider(collider2) {
            self.handle_ball_world_collision();
        } else if Some(collider2) == ball_collider && self.is_world_collider(collider1) {
            self.handle_ball_world_collision();
        }
        
        // Check for car-world collision
        if let Some(&car_id) = car_colliders.get(&collider1) {
            if self.is_world_collider(collider2) {
                self.handle_car_world_collision(car_id);
            }
        } else if let Some(&car_id) = car_colliders.get(&collider2) {
            if self.is_world_collider(collider1) {
                self.handle_car_world_collision(car_id);
            }
        }
    }
    
    /// Handles when a collision stops between two colliders.
    fn handle_collision_stopped(&mut self, _collider1: ColliderHandle, _collider2: ColliderHandle) {
        // TODO: Handle collision end events if needed
    }
    
    /// Handles ball-car collision.
    fn handle_ball_car_collision(&mut self, car_id: u32) {
        // TODO: Implement ball-car collision response
        // This should update ball hit info, apply game mode specific effects, etc.
    }
    
    /// Handles car-car collision.
    fn handle_car_car_collision(&mut self, car1_id: u32, car2_id: u32) {
        // TODO: Implement car-car collision response
        // This should handle bumping, demolition, etc.
        
        if let Some(callback) = &self.car_bump_callback {
            callback(self, car1_id, car2_id, false); // false = not a demo
        }
    }
    
    /// Handles ball-world collision.
    fn handle_ball_world_collision(&mut self) {
        // TODO: Implement ball-world collision response
    }
    
    /// Handles car-world collision.
    fn handle_car_world_collision(&mut self, car_id: u32) {
        if let Some(car) = self.cars.get_mut(&car_id) {
            car.on_world_collision(Vec3::UP); // Simplified normal
        }
    }
    
    /// Checks if a collider belongs to the world (arena geometry).
    fn is_world_collider(&self, collider_handle: ColliderHandle) -> bool {
        // Check if this collider belongs to any of our world collision bodies
        if let Some(collider) = self.collider_set.get(collider_handle) {
            if let Some(body_handle) = collider.parent() {
                return self.world_collision_bodies.contains(&body_handle);
            }
        }
        false
    }
    
    /// Performs post-tick updates for all entities.
    fn post_tick_update(&mut self) {
        // Update cars
        let car_ids: Vec<u32> = self.cars.keys().cloned().collect();
        for car_id in car_ids {
            if let Some(car) = self.cars.get_mut(&car_id) {
                car.post_tick_update(
                    self.game_mode,
                    self.tick_time,
                    &self.mutator_config,
                    &self.rigid_body_set,
                );
            }
        }
    }
    
    /// Updates boost pad states and car interactions.
    fn update_boost_pads(&mut self) {
        for boost_pad in &mut self.boost_pads {
            boost_pad.pre_tick_update(self.tick_time);
            
            // Check for car collisions with boost pads
            for car in self.cars.values_mut() {
                boost_pad.check_collision(car);
            }
            
            boost_pad.post_tick_update(self.tick_time, &self.mutator_config);
        }
    }
    
    /// Checks for game events like goals.
    fn check_game_events(&mut self) {
        if self.game_mode == GameMode::TheVoid {
            return;
        }
        
        // Check if ball is scored
        if self.is_ball_scored() {
            if let Some(scoring_team) = self.get_scoring_team() {
                if let Some(callback) = &self.goal_score_callback {
                    callback(self, scoring_team);
                }
            }
        }
    }
    
    /// Returns true if the ball has scored a goal.
    fn is_ball_scored(&mut self) -> bool {
        if let Some(ball) = self.ball.as_mut() {
            let ball_state = ball.get_state(&self.rigid_body_set);
            match self.game_mode {
                GameMode::Soccar | GameMode::Heatseeker | GameMode::Snowday => {
                    // Check if ball is past goal line and within goal width/height
                    let goal_line_z = rl_const::SOCCAR_GOAL_LINE_Z;
                    let goal_width = rl_const::SOCCAR_GOAL_WIDTH;
                    let goal_height = rl_const::SOCCAR_GOAL_HEIGHT;
                    
                    ball_state.phys_state.pos.z < goal_height &&
                    ball_state.phys_state.pos.y.abs() < goal_width / 2.0 &&
                    (ball_state.phys_state.pos.x.abs() > goal_line_z)
                }
                GameMode::Hoops => {
                    // TODO: Implement Hoops goal detection (ball through hoop)
                    false
                }
                GameMode::Dropshot => {
                    // TODO: Implement Dropshot goal detection (ball through floor)
                    false
                }
                GameMode::TheVoid => false,
            }
        } else {
            false
        }
    }
    
    /// Gets the team that scored (if any).
    fn get_scoring_team(&mut self) -> Option<Team> {
        if let Some(ball) = self.ball.as_mut() {
            let ball_state = ball.get_state(&self.rigid_body_set);
            let ball_pos = ball_state.phys_state.pos;
            if ball_pos.x > 0.0 {
                Some(Team::Blue) // Ball in orange goal
            } else {
                Some(Team::Orange) // Ball in blue goal
            }
        } else {
            None
        }
    }
    
    /// Applies cached impulses and finishes the physics tick.
    fn finish_physics_tick(&mut self) {
        // Finish ball physics tick
        if let Some(ball) = &mut self.ball {
            ball.finish_physics_tick(&self.mutator_config, &mut self.rigid_body_set);
        }
        
        // Finish car physics ticks
        for car in self.cars.values_mut() {
            car.finish_physics_tick(&self.mutator_config, &mut self.rigid_body_set);
        }
    }
    
    /// Resets the arena to a random kickoff configuration.
    pub fn reset_to_random_kickoff(&mut self, seed: Option<i32>) {
        // TODO: Implement kickoff reset logic
        // This should position cars and ball for kickoff based on game mode
        
        // Reset ball to center
        if let Some(ball) = &mut self.ball {
            let ball_state = BallState::for_game_mode(self.game_mode);
            ball.set_state(ball_state, &mut self.rigid_body_set);
        }
        
        // Reset car positions
        // TODO: Implement proper kickoff positioning
    }
}

// Implementation of ArenaEventTracking trait to support game event tracking
impl crate::sim::game_event_tracker::ArenaEventTracking for Arena {
    fn get_ball(&self) -> Option<&crate::sim::ball::Ball> {
        self.ball.as_ref()
    }
    
    fn get_car(&self, car_id: u32) -> Option<&Car> {
        self.cars.get(&car_id)
    }
    
    fn get_tick_time(&self) -> f32 {
        self.tick_time
    }
}

impl Drop for Arena {
    fn drop(&mut self) {
        // Physics resources are automatically cleaned up by Rapier
        // when the sets go out of scope
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::CarConfig;
    
    #[test]
    fn test_arena_creation() {
        let config = ArenaConfig::default();
        let arena = Arena::new(GameMode::Soccar, config, 120.0);
        
        assert_eq!(arena.game_mode, GameMode::Soccar);
        assert_eq!(arena.get_tick_rate(), 120.0);
        assert_eq!(arena.tick_count, 0);
        assert!(arena.ball.is_some());
    }
    
    #[test]
    fn test_car_management() {
        let config = ArenaConfig::default();
        let mut arena = Arena::new(GameMode::Soccar, config, 120.0);
        
        // Add cars
        let car1_id = arena.add_car(Team::Blue, CarConfig::octane());
        let car2_id = arena.add_car(Team::Orange, CarConfig::octane());
        
        assert_eq!(arena.cars.len(), 2);
        assert!(arena.get_car(car1_id).is_some());
        assert!(arena.get_car(car2_id).is_some());
        
        // Remove car
        assert!(arena.remove_car(car1_id));
        assert_eq!(arena.cars.len(), 1);
        assert!(arena.get_car(car1_id).is_none());
        assert!(arena.get_car(car2_id).is_some());
    }
    
    #[test]
    fn test_simulation_step() {
        let config = ArenaConfig::default();
        let mut arena = Arena::new(GameMode::Soccar, config, 120.0);
        
        let initial_tick_count = arena.tick_count;
        arena.step(10);
        assert_eq!(arena.tick_count, initial_tick_count + 10);
    }
    
    #[test]
    fn test_ball_state_management() {
        let config = ArenaConfig::default();
        let mut arena = Arena::new(GameMode::Soccar, config, 120.0);
        
        // Get initial ball state
        let initial_state = arena.get_ball_state().unwrap();
        
        // Set new ball state
        let new_state = BallState::with_pos_vel(
            Vec3::new(100.0, 200.0, 300.0),
            Vec3::new(10.0, 20.0, 30.0),
        );
        arena.set_ball_state(new_state);
        
        // Verify state was set
        let updated_state = arena.get_ball_state().unwrap();
        assert!((updated_state.phys_state.pos - new_state.phys_state.pos).length() < 0.1);
    }
}