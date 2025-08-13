#![allow(non_snake_case)]
#![allow(dead_code)]

pub mod math;
pub mod rl_const;
pub mod sim;
pub mod collision_mesh;
pub mod data_stream;

use once_cell::sync::OnceCell;
use parking_lot::Mutex;
use log::{info, debug, warn, error};
// use std::collections::HashMap;
// use std::path::Path;
// use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InitStage {
    Uninitialized,
    Initializing,
    Initialized,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum GameMode {
    Soccar,
    Hoops,
    Heatseeker,
    Snowday,
    Dropshot,
    TheVoid,
}

static INIT_STAGE: OnceCell<Mutex<InitStage>> = OnceCell::new();
// static COLLISION_MESHES: OnceCell<HashMap<GameMode, Arc<collision_mesh::CollisionMesh>>> = OnceCell::new();

pub struct RocketSim;

impl RocketSim {
    pub fn get_init_stage() -> InitStage {
        INIT_STAGE
            .get()
            .map(|m| *m.lock())
            .unwrap_or(InitStage::Uninitialized)
    }
    
    pub fn is_initialized() -> bool {
        Self::get_init_stage() == InitStage::Initialized
    }

    /// Initialize RocketSim with collision meshes for the specified game modes
    pub fn init(game_modes: &[GameMode]) -> Result<(), String> {
        let mut stage = INIT_STAGE.get_or_init(|| Mutex::new(InitStage::Uninitialized)).lock();
        
        if *stage != InitStage::Uninitialized {
            warn!("RocketSim already initialized or initializing");
            return Ok(());
        }

        info!("Initializing RocketSim for {} game modes", game_modes.len());
        *stage = InitStage::Initializing;

        for mode in game_modes {
            debug!("Loading collision mesh for game mode: {:?}", mode);
            // TODO: Load collision meshes when needed
        }

        *stage = InitStage::Initialized;
        info!("RocketSim initialization completed successfully");
        
        Ok(())
    }

    /// Shutdown RocketSim and clean up resources
    pub fn shutdown() {
        if let Some(stage) = INIT_STAGE.get() {
            let mut stage = stage.lock();
            if *stage == InitStage::Initialized {
                info!("Shutting down RocketSim");
                *stage = InitStage::Uninitialized;
                debug!("RocketSim shutdown completed");
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    
    #[test]
    fn test_initialization() {
        assert_eq!(RocketSim::get_init_stage(), InitStage::Uninitialized);
        assert!(!RocketSim::is_initialized());
    }
}