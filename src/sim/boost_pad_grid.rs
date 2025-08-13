//! Boost pad spatial indexing system for efficient collision detection.
//!
//! This module provides a grid-based spatial partitioning system for boost pads,
//! allowing fast collision queries for cars by only checking nearby boost pads.

use crate::math::Vec3;
// use crate::rl_const;  // May be needed for other constants
use crate::rl_const::boost_pads::BOOST_PAD_HEIGHT;
use crate::sim::boost_pad::BoostPad;
use crate::sim::car::Car;

/// Grid-based spatial indexing for boost pads
/// 
/// The BoostPadGrid divides the arena into a grid of cells, with each cell
/// containing references to boost pads that intersect that cell. This allows
/// for efficient collision queries by only checking boost pads in cells
/// that the car might intersect.
#[derive(Debug)]
pub struct BoostPadGrid {
    /// 2D grid of boost pad indices for spatial partitioning
    /// Each cell contains a vector of indices into the main boost pad list
    cells: Vec<Vec<Vec<usize>>>,
    
    /// Cached boost pad references for easy access
    boost_pads: Vec<*mut BoostPad>,
}

impl BoostPadGrid {
    // Grid configuration constants matching C++ implementation
    pub const EXTENT_X: f32 = 4096.0;
    pub const EXTENT_Y: f32 = 5120.0;
    pub const EXTENT_Z: f32 = BOOST_PAD_HEIGHT + 250.0;
    
    pub const CELLS_X: usize = 8;
    pub const CELLS_Y: usize = 10;
    pub const CELL_SIZE_X: f32 = Self::EXTENT_X / (Self::CELLS_X as f32 / 2.0);
    pub const CELL_SIZE_Y: f32 = Self::EXTENT_Y / (Self::CELLS_Y as f32 / 2.0);
    pub const CELL_AMOUNT: usize = Self::CELLS_X * Self::CELLS_Y;

    /// Create a new empty boost pad grid
    pub fn new() -> Self {
        let mut cells = Vec::with_capacity(Self::CELLS_X);
        for _ in 0..Self::CELLS_X {
            let mut column = Vec::with_capacity(Self::CELLS_Y);
            for _ in 0..Self::CELLS_Y {
                column.push(Vec::new());
            }
            cells.push(column);
        }

        Self {
            cells,
            boost_pads: Vec::new(),
        }
    }

    /// Add a boost pad to the grid at the appropriate cells
    /// 
    /// # Arguments
    /// * `boost_pad` - Mutable reference to the boost pad to add
    /// * `index` - Index of this boost pad in the main boost pad list
    /// 
    /// # Safety
    /// This function stores a raw pointer to the boost pad. The caller must ensure
    /// that the boost pad remains valid for the lifetime of the grid.
    pub unsafe fn add(&mut self, boost_pad: &mut BoostPad, index: usize) {
        let pad_pos = boost_pad.get_position();
        
        // Calculate which grid cells this boost pad occupies
        let (min_cell_x, max_cell_x, min_cell_y, max_cell_y) = 
            self.get_cells_for_position(pad_pos, boost_pad.get_visual_radius());
        
        // Add the boost pad index to all overlapping cells
        for x in min_cell_x..=max_cell_x {
            for y in min_cell_y..=max_cell_y {
                if x < Self::CELLS_X && y < Self::CELLS_Y {
                    self.cells[x][y].push(index);
                }
            }
        }
        
        // Store the raw pointer for quick access during collision checks
        // Extend the vector if needed
        if index >= self.boost_pads.len() {
            self.boost_pads.resize(index + 1, std::ptr::null_mut());
        }
        self.boost_pads[index] = boost_pad as *mut BoostPad;
    }

    /// Check collision between a car and all nearby boost pads
    /// 
    /// # Arguments
    /// * `car` - Mutable reference to the car to check collisions for
    /// * `boost_pads` - Slice of all boost pads in the arena
    /// 
    /// # Returns
    /// True if any boost pad was collected, false otherwise
    pub fn check_collision(&self, car: &mut Car, boost_pads: &mut [BoostPad]) -> bool {
        let car_pos = car.get_position();
        let car_size = car.config.hitbox_size;
        
        // Calculate the maximum extent of the car hitbox
        let car_radius = (car_size.x.max(car_size.y).max(car_size.z)) / 2.0;
        
        // Get the cells that this car might intersect
        let (min_cell_x, max_cell_x, min_cell_y, max_cell_y) = 
            self.get_cells_for_position(car_pos, car_radius);
        
        let mut collected_any = false;
        
        // Check boost pads in all overlapping cells
        for x in min_cell_x..=max_cell_x {
            for y in min_cell_y..=max_cell_y {
                if x < Self::CELLS_X && y < Self::CELLS_Y {
                    for &boost_pad_index in &self.cells[x][y] {
                        if boost_pad_index < boost_pads.len() {
                            let boost_pad = &mut boost_pads[boost_pad_index];
                            if boost_pad.check_collision(car) {
                                collected_any = true;
                            }
                        }
                    }
                }
            }
        }
        
        collected_any
    }

    /// Calculate which grid cells a position with radius intersects
    /// 
    /// # Arguments
    /// * `position` - World position to check
    /// * `radius` - Radius around the position
    /// 
    /// # Returns
    /// Tuple of (min_x, max_x, min_y, max_y) cell indices
    fn get_cells_for_position(&self, position: Vec3, radius: f32) -> (usize, usize, usize, usize) {
        // Convert world coordinates to grid coordinates
        let grid_x = (position.x + Self::EXTENT_X / 2.0) / Self::CELL_SIZE_X;
        let grid_y = (position.y + Self::EXTENT_Y / 2.0) / Self::CELL_SIZE_Y;
        
        // Calculate the range of cells based on radius
        let radius_cells_x = (radius / Self::CELL_SIZE_X).ceil() as usize;
        let radius_cells_y = (radius / Self::CELL_SIZE_Y).ceil() as usize;
        
        let center_x = grid_x as i32;
        let center_y = grid_y as i32;
        
        let min_cell_x = ((center_x - radius_cells_x as i32).max(0) as usize).min(Self::CELLS_X - 1);
        let max_cell_x = ((center_x + radius_cells_x as i32).max(0) as usize).min(Self::CELLS_X - 1);
        let min_cell_y = ((center_y - radius_cells_y as i32).max(0) as usize).min(Self::CELLS_Y - 1);
        let max_cell_y = ((center_y + radius_cells_y as i32).max(0) as usize).min(Self::CELLS_Y - 1);
        
        (min_cell_x, max_cell_x, min_cell_y, max_cell_y)
    }

    /// Clear all boost pads from the grid
    pub fn clear(&mut self) {
        for column in &mut self.cells {
            for cell in column {
                cell.clear();
            }
        }
        self.boost_pads.clear();
    }

    /// Get statistics about the grid for debugging/profiling
    pub fn get_stats(&self) -> BoostPadGridStats {
        let mut total_entries = 0;
        let mut non_empty_cells = 0;
        let mut max_entries_per_cell = 0;
        
        for column in &self.cells {
            for cell in column {
                total_entries += cell.len();
                if !cell.is_empty() {
                    non_empty_cells += 1;
                }
                max_entries_per_cell = max_entries_per_cell.max(cell.len());
            }
        }
        
        BoostPadGridStats {
            total_cells: Self::CELL_AMOUNT,
            non_empty_cells,
            total_entries,
            max_entries_per_cell,
            average_entries_per_non_empty_cell: if non_empty_cells > 0 {
                total_entries as f32 / non_empty_cells as f32
            } else {
                0.0
            },
        }
    }

    /// Get the boost pads in a specific cell (for debugging)
    pub fn get_cell_contents(&self, cell_x: usize, cell_y: usize) -> Option<&Vec<usize>> {
        if cell_x < Self::CELLS_X && cell_y < Self::CELLS_Y {
            Some(&self.cells[cell_x][cell_y])
        } else {
            None
        }
    }

    /// Convert world position to grid cell coordinates
    pub fn world_to_grid(&self, position: Vec3) -> (usize, usize) {
        let grid_x = ((position.x + Self::EXTENT_X / 2.0) / Self::CELL_SIZE_X) as usize;
        let grid_y = ((position.y + Self::EXTENT_Y / 2.0) / Self::CELL_SIZE_Y) as usize;
        
        (grid_x.min(Self::CELLS_X - 1), grid_y.min(Self::CELLS_Y - 1))
    }

    /// Convert grid cell coordinates to world position (center of cell)
    pub fn grid_to_world(&self, cell_x: usize, cell_y: usize) -> Vec3 {
        let world_x = (cell_x as f32 + 0.5) * Self::CELL_SIZE_X - Self::EXTENT_X / 2.0;
        let world_y = (cell_y as f32 + 0.5) * Self::CELL_SIZE_Y - Self::EXTENT_Y / 2.0;
        
        Vec3::new(world_x, world_y, 0.0)
    }
}

impl Default for BoostPadGrid {
    fn default() -> Self {
        Self::new()
    }
}

// Safety: BoostPadGrid can be safely sent between threads as long as the
// boost pads it references are also moved or properly synchronized
unsafe impl Send for BoostPadGrid {}

/// Statistics about the boost pad grid for debugging and profiling
#[derive(Debug, Clone, Copy)]
pub struct BoostPadGridStats {
    /// Total number of cells in the grid
    pub total_cells: usize,
    
    /// Number of cells that contain at least one boost pad
    pub non_empty_cells: usize,
    
    /// Total number of boost pad references across all cells
    pub total_entries: usize,
    
    /// Maximum number of boost pads in any single cell
    pub max_entries_per_cell: usize,
    
    /// Average number of boost pads per non-empty cell
    pub average_entries_per_non_empty_cell: f32,
}

impl std::fmt::Display for BoostPadGridStats {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "BoostPadGrid Stats: {}/{} cells used, {} total entries, max {} per cell, avg {:.1} per used cell",
            self.non_empty_cells,
            self.total_cells,
            self.total_entries,
            self.max_entries_per_cell,
            self.average_entries_per_non_empty_cell
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{BoostPadConfig, CarConfig, CarState, Team};
    
    #[test]
    fn test_grid_creation() {
        let grid = BoostPadGrid::new();
        let stats = grid.get_stats();
        
        assert_eq!(stats.total_cells, BoostPadGrid::CELL_AMOUNT);
        assert_eq!(stats.non_empty_cells, 0);
        assert_eq!(stats.total_entries, 0);
    }
    
    #[test]
    fn test_world_to_grid_conversion() {
        let grid = BoostPadGrid::new();
        
        // Test center of arena
        let (x, y) = grid.world_to_grid(Vec3::ZERO);
        assert!(x < BoostPadGrid::CELLS_X);
        assert!(y < BoostPadGrid::CELLS_Y);
        
        // Test conversion back
        let world_pos = grid.grid_to_world(x, y);
        let (x2, y2) = grid.world_to_grid(world_pos);
        assert_eq!(x, x2);
        assert_eq!(y, y2);
    }
    
    #[test]
    fn test_cells_for_position() {
        let grid = BoostPadGrid::new();
        
        // Test small radius at center
        let (min_x, max_x, min_y, max_y) = grid.get_cells_for_position(Vec3::ZERO, 10.0);
        assert!(min_x <= max_x);
        assert!(min_y <= max_y);
        assert!(max_x < BoostPadGrid::CELLS_X);
        assert!(max_y < BoostPadGrid::CELLS_Y);
        
        // Test large radius (should cover multiple cells)
        let (min_x2, max_x2, min_y2, max_y2) = grid.get_cells_for_position(Vec3::ZERO, 1000.0);
        assert!(max_x2 - min_x2 > max_x - min_x);
        assert!(max_y2 - min_y2 > max_y - min_y);
    }
    
    #[test]
    fn test_grid_constants() {
        // Verify grid configuration matches expected values
        assert_eq!(BoostPadGrid::CELLS_X, 8);
        assert_eq!(BoostPadGrid::CELLS_Y, 10);
        assert_eq!(BoostPadGrid::CELL_AMOUNT, 80);
        
        // Verify cell sizes
        assert_eq!(BoostPadGrid::CELL_SIZE_X, BoostPadGrid::EXTENT_X / (BoostPadGrid::CELLS_X as f32 / 2.0));
        assert_eq!(BoostPadGrid::CELL_SIZE_Y, BoostPadGrid::EXTENT_Y / (BoostPadGrid::CELLS_Y as f32 / 2.0));
    }
    
    #[test]
    fn test_cell_bounds() {
        let grid = BoostPadGrid::new();
        
        // Test extreme positions
        let extreme_pos = Vec3::new(10000.0, 10000.0, 0.0);
        let (x, y) = grid.world_to_grid(extreme_pos);
        assert!(x < BoostPadGrid::CELLS_X);
        assert!(y < BoostPadGrid::CELLS_Y);
        
        let negative_extreme = Vec3::new(-10000.0, -10000.0, 0.0);
        let (x2, y2) = grid.world_to_grid(negative_extreme);
        assert!(x2 < BoostPadGrid::CELLS_X);
        assert!(y2 < BoostPadGrid::CELLS_Y);
    }
    
    #[test]
    fn test_get_cell_contents() {
        let grid = BoostPadGrid::new();
        
        // Test valid cell
        let contents = grid.get_cell_contents(0, 0);
        assert!(contents.is_some());
        assert!(contents.unwrap().is_empty());
        
        // Test invalid cell
        let invalid = grid.get_cell_contents(100, 100);
        assert!(invalid.is_none());
    }
    
    // Note: Testing the add() and check_collision() methods would require
    // creating actual BoostPad instances with valid memory layouts,
    // which is more complex due to the unsafe raw pointer usage.
    // In a real implementation, these would be integration tests.
}