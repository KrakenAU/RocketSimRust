//! Simulation module containing all physics state and control structures.
//! 
//! This module provides the core data structures for RocketSim physics simulation,
//! ported from the C++ implementation to maintain exact compatibility.

pub mod phys_state;
pub mod car_controls;
pub mod car_state;
pub mod ball_state;
pub mod ball_hit_info;
pub mod car_config;
pub mod arena_config;
pub mod mutator_config;

// Physics implementation modules using Rapier3D
#[cfg(feature = "rapier")]
pub mod ball;
#[cfg(feature = "rapier")]
pub mod car;
#[cfg(feature = "rapier")]
pub mod arena;
#[cfg(feature = "rapier")]
pub mod boost_pad;
#[cfg(feature = "rapier")]
pub mod boost_pad_grid;
#[cfg(feature = "rapier")]
pub mod game_event_tracker;
#[cfg(feature = "rapier")]
pub mod vehicle_dynamics;

pub use phys_state::PhysState;
pub use car_controls::CarControls;
pub use car_state::{CarState, Team};
pub use ball_state::{BallState, BallShape, HeatseekerInfo, DropshotInfo};
pub use ball_hit_info::BallHitInfo;
pub use car_config::{
    CarConfig, WheelPairConfig, CarType,
    CAR_CONFIG_OCTANE, CAR_CONFIG_DOMINUS, CAR_CONFIG_PLANK, 
    CAR_CONFIG_BREAKOUT, CAR_CONFIG_HYBRID, CAR_CONFIG_MERC, CAR_CONFIG_PSYCLOPS,
};
pub use arena_config::{
    ArenaConfig, ArenaMemWeightMode, BoostPadConfig, BoostPadState,
    BOOST_PADS_SMALL_SOCCAR, BOOST_PADS_BIG_SOCCAR,
    BOOST_PADS_SMALL_HOOPS, BOOST_PADS_BIG_HOOPS,
    default_boost_pads_soccar, default_boost_pads_hoops,
};
pub use mutator_config::{
    MutatorConfig, DemoMode,
    infinite_boost_mutator, unlimited_movement_mutator,
    low_gravity_mutator, high_gravity_mutator, super_speed_mutator,
    demo_mode_mutator, boost_recharge_mutator,
};

// Re-export physics implementation types when Rapier feature is enabled
#[cfg(feature = "rapier")]
pub use ball::Ball;
#[cfg(feature = "rapier")]
pub use car::Car;
#[cfg(feature = "rapier")]
pub use arena::{Arena, GoalScoreEventFn, CarBumpEventFn};
#[cfg(feature = "rapier")]
pub use boost_pad::{BoostPad, create_soccar_boost_pads, create_hoops_boost_pads};
#[cfg(feature = "rapier")]
pub use boost_pad_grid::{BoostPadGrid, BoostPadGridStats};
#[cfg(feature = "rapier")]
pub use game_event_tracker::{
    GameEventTracker, GameEventTrackerConfig, ShotEventFn, GoalEventFn, SaveEventFn
};

/// Game mode enumeration matching the C++ implementation
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum GameMode {
    Soccar,
    Hoops,
    Heatseeker,
    Snowday,
    Dropshot,
    TheVoid,
}

impl Default for GameMode {
    fn default() -> Self {
        Self::Soccar
    }
}