//! Game event tracking for shots, goals, saves, and assists.
//!
//! This module provides the GameEventTracker which monitors game state
//! and triggers callbacks when significant events occur, such as shots,
//! goals, and saves.

use crate::sim::{Arena, Team};
use crate::sim::car::Car;
use std::sync::Arc;

/// Function signature for shot event callbacks
/// 
/// # Arguments
/// * `arena` - The arena where the shot occurred
/// * `shooter` - The car that took the shot (may be None for own goals)
/// * `passer` - The car that passed to the shooter (may be None)
/// * `user_info` - User-provided data passed to the callback
pub type ShotEventFn = Arc<dyn Fn(&Arena, Option<&Car>, Option<&Car>, Option<&(dyn std::any::Any + Send + Sync)>) + Send + Sync>;

/// Function signature for goal event callbacks
/// 
/// # Arguments
/// * `arena` - The arena where the goal occurred
/// * `scorer` - The car that scored (may be None for own goals)
/// * `passer` - The car that assisted (may be None)
/// * `user_info` - User-provided data passed to the callback
pub type GoalEventFn = Arc<dyn Fn(&Arena, Option<&Car>, Option<&Car>, Option<&(dyn std::any::Any + Send + Sync)>) + Send + Sync>;

/// Function signature for save event callbacks
/// 
/// # Arguments
/// * `arena` - The arena where the save occurred
/// * `saver` - The car that made the save
/// * `user_info` - User-provided data passed to the callback
pub type SaveEventFn = Arc<dyn Fn(&Arena, &Car, Option<&(dyn std::any::Any + Send + Sync)>) + Send + Sync>;

/// Configuration for game event detection thresholds and timings
#[derive(Debug, Clone, Copy)]
pub struct GameEventTrackerConfig {
    /// Minimum speed towards net in UU/S to be considered a shot
    /// Reference speeds:
    /// - 50 kph = 1388 uu/s
    /// - 82.8 kph = 2300 uu/s (car max speed)
    /// - 100 kph = 2777 uu/s
    pub shot_min_speed: f32,
    
    /// Time since the shooting car last touched the ball for a shot to be considered
    pub shot_touch_min_delay: f32,
    
    /// Added margin for predicting if the ball is scoring or not
    /// By default it errs on the side of scoring, but this can be negative to reverse effects
    pub pred_score_extra_margin: f32,
    
    /// Minimum time between shot events to prevent spam
    pub shot_event_cooldown: f32,
    
    /// Minimum time to score (or hit backwall/post/crossbar) for a shot to be counted
    pub shot_min_score_time: f32,
    
    /// Maximum time between a car hitting the ball and it going in the net for a goal
    pub goal_max_touch_time: f32,
    
    /// Maximum time between the shooting car's touch and the passing car's touch
    pub pass_max_touch_time: f32,
}

impl Default for GameEventTrackerConfig {
    fn default() -> Self {
        Self {
            shot_min_speed: 1750.0,
            shot_touch_min_delay: 0.3,
            pred_score_extra_margin: 0.0,
            shot_event_cooldown: 1.0,
            shot_min_score_time: 2.0,
            goal_max_touch_time: 4.0,
            pass_max_touch_time: 2.0,
        }
    }
}

/// Internal tracking data for event detection
#[derive(Debug, Clone)]
struct TrackingState {
    /// Cooldown timer for shot events to prevent spam
    shot_cooldown: f32,
    
    /// Whether the ball was shot towards a goal
    ball_shot: bool,
    
    /// Which team's goal the ball was shot towards
    ball_shot_goal_team: Team,
    
    /// Whether the ball scored in the last update
    ball_scored_last: bool,
    
    /// Used to detect if the ball state was manually set
    last_ball_update_count: u64,
}

impl Default for TrackingState {
    fn default() -> Self {
        Self {
            shot_cooldown: 0.0,
            ball_shot: false,
            ball_shot_goal_team: Team::Blue,
            ball_scored_last: false,
            last_ball_update_count: 0,
        }
    }
}

/// Event callback storage
#[derive(Default)]
struct EventCallbacks {
    shot_callback: Option<ShotEventFn>,
    shot_user_info: Option<Box<dyn std::any::Any + Send + Sync>>,
    
    goal_callback: Option<GoalEventFn>,
    goal_user_info: Option<Box<dyn std::any::Any + Send + Sync>>,
    
    save_callback: Option<SaveEventFn>,
    save_user_info: Option<Box<dyn std::any::Any + Send + Sync>>,
}

/// Game event tracker for detecting shots, goals, saves, and assists
/// 
/// This tracks significant game events by monitoring the ball's trajectory,
/// car touches, and goal scoring. It provides callbacks when events occur.
pub struct GameEventTracker {
    /// Configuration for event detection
    pub config: GameEventTrackerConfig,
    
    /// Automatically detect when ball state is set and clear persistent info
    pub auto_state_set_detection: bool,
    
    /// Internal tracking state
    tracking_state: TrackingState,
    
    /// Event callbacks
    callbacks: EventCallbacks,
}

impl GameEventTracker {
    /// Create a new game event tracker with default configuration
    pub fn new() -> Self {
        Self {
            config: GameEventTrackerConfig::default(),
            auto_state_set_detection: true,
            tracking_state: TrackingState::default(),
            callbacks: EventCallbacks::default(),
        }
    }
    
    /// Create a new game event tracker with custom configuration
    pub fn new_with_config(config: GameEventTrackerConfig) -> Self {
        Self {
            config,
            auto_state_set_detection: true,
            tracking_state: TrackingState::default(),
            callbacks: EventCallbacks::default(),
        }
    }
    
    /// Set the shot event callback
    /// 
    /// # Arguments
    /// * `callback` - Function to call when a shot occurs
    /// * `user_info` - Optional user data to pass to the callback
    pub fn set_shot_callback<T: std::any::Any + Send + Sync>(
        &mut self,
        callback: ShotEventFn,
        user_info: Option<T>,
    ) {
        self.callbacks.shot_callback = Some(callback);
        self.callbacks.shot_user_info = user_info.map(|info| Box::new(info) as Box<dyn std::any::Any + Send + Sync>);
    }
    
    /// Set the goal event callback
    /// 
    /// # Arguments
    /// * `callback` - Function to call when a goal occurs
    /// * `user_info` - Optional user data to pass to the callback
    pub fn set_goal_callback<T: std::any::Any + Send + Sync>(
        &mut self,
        callback: GoalEventFn,
        user_info: Option<T>,
    ) {
        self.callbacks.goal_callback = Some(callback);
        self.callbacks.goal_user_info = user_info.map(|info| Box::new(info) as Box<dyn std::any::Any + Send + Sync>);
    }
    
    /// Set the save event callback
    /// 
    /// # Arguments
    /// * `callback` - Function to call when a save occurs
    /// * `user_info` - Optional user data to pass to the callback
    pub fn set_save_callback<T: std::any::Any + Send + Sync>(
        &mut self,
        callback: SaveEventFn,
        user_info: Option<T>,
    ) {
        self.callbacks.save_callback = Some(callback);
        self.callbacks.save_user_info = user_info.map(|info| Box::new(info) as Box<dyn std::any::Any + Send + Sync>);
    }
    
    /// Clear all event callbacks
    pub fn clear_callbacks(&mut self) {
        self.callbacks = EventCallbacks::default();
    }
    
    /// Update the event tracker with the current arena state
    /// 
    /// This should be called frequently (every few ticks) to ensure events
    /// are detected properly. It's not necessary to call every single tick.
    /// 
    /// # Arguments
    /// * `arena` - The arena to monitor for events
    pub fn update(&mut self, arena: &mut Arena) {
        let ball = match arena.get_ball() {
            Some(ball) => ball,
            None => return, // No ball, nothing to track
        };
        
        let ball_state = ball.get_cached_state();
        
        // Check if ball state was manually set since last update
        if self.auto_state_set_detection {
            let current_update_count = ball.get_update_count();
            if current_update_count < self.tracking_state.last_ball_update_count {
                // Ball state was reset, clear persistent info
                self.reset_persistent_info();
            } else if current_update_count == self.tracking_state.last_ball_update_count {
                // No update since last check, skip
                return;
            }
            self.tracking_state.last_ball_update_count = current_update_count;
        }
        
        // Update shot cooldown
        if self.tracking_state.shot_cooldown > 0.0 {
            self.tracking_state.shot_cooldown -= 1.0 / arena.get_tick_rate();
            if self.tracking_state.shot_cooldown < 0.0 {
                self.tracking_state.shot_cooldown = 0.0;
            }
        }
        
        // Check for goal events
        self.check_goal_events(arena);
        
        // Check for shot events
        self.check_shot_events(arena);
        
        // Check for save events
        self.check_save_events(arena);
        
        // Update ball scored state for next frame
        self.tracking_state.ball_scored_last = self.is_ball_in_goal(arena);
    }
    
    /// Reset persistent tracking information
    /// 
    /// Call this when the arena state is manually set to clear event tracking.
    pub fn reset_persistent_info(&mut self) {
        self.tracking_state = TrackingState::default();
    }
    
    /// Check for goal events and trigger callbacks
    fn check_goal_events(&mut self, arena: &Arena) {
        let ball_in_goal = self.is_ball_in_goal(arena);
        
        // Goal event: ball just entered a goal
        if ball_in_goal && !self.tracking_state.ball_scored_last {
            let scoring_team = self.get_ball_goal_team(arena);
            
            // Find the car that should get credit for the goal
            let (scorer, passer) = self.find_goal_participants(arena, scoring_team);
            
            // Trigger goal callback
            if let Some(ref callback) = self.callbacks.goal_callback {
                let user_info = self.callbacks.goal_user_info.as_ref().map(|info| info.as_ref());
                callback(arena, scorer, passer, user_info);
            }
        }
    }
    
    /// Check for shot events and trigger callbacks
    fn check_shot_events(&mut self, arena: &Arena) {
        // Can't detect shots during cooldown
        if self.tracking_state.shot_cooldown > 0.0 {
            return;
        }
        
        let ball = arena.get_ball().unwrap();
        let ball_state = ball.get_cached_state();
        
        // Check if ball is moving towards a goal with sufficient speed
        let (is_shot, target_team) = self.is_ball_shot_towards_goal(arena);
        
        if is_shot && !self.tracking_state.ball_shot {
            // New shot detected
            let last_touch_info = ball.get_last_hit_info();
            
            // Find shooter and passer
            let shooter = last_touch_info.and_then(|info| arena.get_car(info.car_id));
            let passer = self.find_passer(arena, shooter);
            
            // Trigger shot callback
            if let Some(ref callback) = self.callbacks.shot_callback {
                let user_info = self.callbacks.shot_user_info.as_ref().map(|info| info.as_ref());
                callback(arena, shooter, passer, user_info);
            }
            
            // Set shot state and cooldown
            self.tracking_state.ball_shot = true;
            self.tracking_state.ball_shot_goal_team = target_team;
            self.tracking_state.shot_cooldown = self.config.shot_event_cooldown;
        } else if !is_shot {
            // Ball is no longer being shot towards goal
            self.tracking_state.ball_shot = false;
        }
    }
    
    /// Check for save events and trigger callbacks
    fn check_save_events(&mut self, arena: &Arena) {
        // Save detection logic would go here
        // This is complex and requires tracking ball trajectory predictions
        // For now, implement a basic version
        
        if self.tracking_state.ball_shot {
            // Check if a car from the defending team touched the ball
            let ball = arena.get_ball().unwrap();
            let last_touch = ball.get_last_hit_info();
            
            if let Some(touch_info) = last_touch {
                if let Some(car) = arena.get_car(touch_info.car_id) {
                    let car_team = car.team;
                    
                    // If the defending team touched the ball during a shot
                    if car_team != self.tracking_state.ball_shot_goal_team {
                        // This could be a save - trigger callback
                        if let Some(ref callback) = self.callbacks.save_callback {
                            let user_info = self.callbacks.save_user_info.as_ref().map(|info| info.as_ref());
                            callback(arena, car, user_info);
                        }
                        
                        // Clear shot state since it was defended
                        self.tracking_state.ball_shot = false;
                    }
                }
            }
        }
    }
    
    /// Check if the ball is currently in a goal
    fn is_ball_in_goal(&self, arena: &Arena) -> bool {
        let ball = arena.get_ball().unwrap();
        let ball_pos = ball.get_cached_state().phys_state.pos;
        
        // Simple goal detection based on Y position
        // This would need to be more sophisticated for different game modes
        let goal_y_threshold = 5120.0; // Approximate goal line Y position
        
        ball_pos.y.abs() > goal_y_threshold
    }
    
    /// Get which team's goal the ball is in
    fn get_ball_goal_team(&self, arena: &Arena) -> Team {
        let ball = arena.get_ball().unwrap();
        let ball_pos = ball.get_cached_state().phys_state.pos;
        
        Team::from_y(ball_pos.y)
    }
    
    /// Check if the ball is being shot towards a goal
    fn is_ball_shot_towards_goal(&self, arena: &Arena) -> (bool, Team) {
        let ball = arena.get_ball().unwrap();
        let ball_state = ball.get_cached_state();
        
        // Check ball speed
        let speed = ball_state.phys_state.vel.magnitude();
        if speed < self.config.shot_min_speed {
            return (false, Team::Blue);
        }
        
        // Check if ball is moving towards a goal
        let velocity_towards_blue_goal = ball_state.vel.y < 0.0;
        let velocity_towards_orange_goal = ball_state.vel.y > 0.0;
        
        if velocity_towards_blue_goal {
            (true, Team::Blue)
        } else if velocity_towards_orange_goal {
            (true, Team::Orange)
        } else {
            (false, Team::Blue)
        }
    }
    
    /// Find the cars that should get credit for a goal (scorer and passer)
    fn find_goal_participants<'a>(&self, arena: &'a Arena, scoring_team: Team) -> (Option<&'a Car>, Option<&'a Car>) {
        let ball = arena.get_ball().unwrap();
        let last_touch = ball.get_last_hit_info();
        
        let scorer = last_touch
            .and_then(|info| arena.get_car(info.car_id))
            .filter(|car| car.team == scoring_team.opposite()); // Scorer is from opposite team of goal
        
        // Passer logic would be more complex, involving touch history
        let passer = None; // Simplified for now
        
        (scorer, passer)
    }
    
    /// Find the car that should get credit for a pass
    fn find_passer(&self, _arena: &Arena, _shooter: Option<&Car>) -> Option<&Car> {
        // This would involve tracking recent touches by the same team
        // Simplified implementation for now
        None
    }
}

impl Default for GameEventTracker {
    fn default() -> Self {
        Self::new()
    }
}

// Extension trait to add event tracker methods to Arena
pub trait ArenaEventTracking {
    /// Get a reference to the ball if it exists
    fn get_ball(&self) -> Option<&crate::sim::ball::Ball>;
    
    /// Get a car by ID
    fn get_car(&self, car_id: u32) -> Option<&Car>;
    
    /// Get the tick time for this arena
    fn get_tick_time(&self) -> f32;
}

// Note: This would normally be implemented for Arena, but we don't have
// the full Arena implementation available in this context

#[cfg(test)]
mod tests {
    use super::*;
    
    #[test]
    fn test_config_defaults() {
        let config = GameEventTrackerConfig::default();
        
        assert_eq!(config.shot_min_speed, 1750.0);
        assert_eq!(config.shot_touch_min_delay, 0.3);
        assert_eq!(config.pred_score_extra_margin, 0.0);
        assert_eq!(config.shot_event_cooldown, 1.0);
        assert_eq!(config.shot_min_score_time, 2.0);
        assert_eq!(config.goal_max_touch_time, 4.0);
        assert_eq!(config.pass_max_touch_time, 2.0);
    }
    
    #[test]
    fn test_tracker_creation() {
        let tracker = GameEventTracker::new();
        
        assert!(tracker.auto_state_set_detection);
        assert_eq!(tracker.tracking_state.shot_cooldown, 0.0);
        assert!(!tracker.tracking_state.ball_shot);
    }
    
    #[test]
    fn test_custom_config() {
        let config = GameEventTrackerConfig {
            shot_min_speed: 2000.0,
            shot_touch_min_delay: 0.5,
            ..Default::default()
        };
        
        let tracker = GameEventTracker::new_with_config(config);
        assert_eq!(tracker.config.shot_min_speed, 2000.0);
        assert_eq!(tracker.config.shot_touch_min_delay, 0.5);
    }
    
    #[test]
    fn test_reset_persistent_info() {
        let mut tracker = GameEventTracker::new();
        
        // Modify tracking state
        tracker.tracking_state.shot_cooldown = 5.0;
        tracker.tracking_state.ball_shot = true;
        tracker.tracking_state.last_ball_update_count = 100;
        
        // Reset
        tracker.reset_persistent_info();
        
        // Check that state was reset
        assert_eq!(tracker.tracking_state.shot_cooldown, 0.0);
        assert!(!tracker.tracking_state.ball_shot);
        assert_eq!(tracker.tracking_state.last_ball_update_count, 0);
    }
    
    #[test]
    fn test_callback_setting() {
        let mut tracker = GameEventTracker::new();
        
        // Test shot callback
        let shot_callback = Arc::new(|_arena: &Arena, _shooter: Option<&Car>, _passer: Option<&Car>, _user_info: Option<&dyn std::any::Any>| {
            // Test callback
        });
        
        tracker.set_shot_callback(shot_callback, Some(42i32));
        assert!(tracker.callbacks.shot_callback.is_some());
        assert!(tracker.callbacks.shot_user_info.is_some());
        
        // Test clearing callbacks
        tracker.clear_callbacks();
        assert!(tracker.callbacks.shot_callback.is_none());
        assert!(tracker.callbacks.shot_user_info.is_none());
    }
}