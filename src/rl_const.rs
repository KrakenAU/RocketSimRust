//! Rocket League game constants
//! 
//! This module contains all the physics and game constants from Rocket League
//! that are critical for accurate simulation. These values are ported from
//! the original RocketSim C++ implementation.

use crate::math::vec3::Vec3;
use std::f32::consts::{PI, FRAC_PI_2, FRAC_PI_4, SQRT_2};

// Conversion factor from Bullet Physics units to Unreal Units
/// Conversion factor from Bullet Physics units to Unreal Units (50.0)
pub const BT_TO_UU: f32 = 50.0;

// ============================================================================
// GENERAL PHYSICS CONSTANTS
// ============================================================================

/// Gravity acceleration in the Z direction (downward)
pub const GRAVITY_Z: f32 = -650.0;

// ============================================================================
// ARENA CONSTANTS
// ============================================================================

/// Arena X extent for Soccar mode
pub const ARENA_EXTENT_X: f32 = 4096.0;
/// Arena Y extent for Soccar mode (does not include inner-goal)
pub const ARENA_EXTENT_Y: f32 = 5120.0;
/// Arena height for Soccar mode
pub const ARENA_HEIGHT: f32 = 2048.0;

/// Arena X extent for Hoops mode
pub const ARENA_EXTENT_X_HOOPS: f32 = 8900.0 / 3.0;
/// Arena Y extent for Hoops mode
pub const ARENA_EXTENT_Y_HOOPS: f32 = 3581.0;
/// Arena height for Hoops mode
pub const ARENA_HEIGHT_HOOPS: f32 = 1820.0;

/// Arena height for Dropshot mode
pub const ARENA_HEIGHT_DROPSHOT: f32 = 2024.0;
/// Floor height for Dropshot mode
pub const FLOOR_HEIGHT_DROPSHOT: f32 = 1.5;

/// Base friction coefficient for arena collision
pub const ARENA_COLLISION_BASE_FRICTION: f32 = 0.6;
/// Base restitution coefficient for arena collision
pub const ARENA_COLLISION_BASE_RESTITUTION: f32 = 0.3;

/// Soccar field dimensions
pub const SOCCAR_FIELD_LENGTH: f32 = 8192.0;
pub const SOCCAR_FIELD_WIDTH: f32 = 10240.0;
pub const SOCCAR_WALL_HEIGHT: f32 = 1024.0;
pub const SOCCAR_GOAL_LINE_Z: f32 = 4096.0;
pub const SOCCAR_GOAL_WIDTH: f32 = 1786.0;
pub const SOCCAR_GOAL_HEIGHT: f32 = 642.775;

// ============================================================================
// CAR CONSTANTS
// ============================================================================

/// Car mass in Bullet Physics units
pub const CAR_MASS_BT: f32 = 180.0;
/// Maximum car speed in Unreal Units per second
pub const CAR_MAX_SPEED: f32 = 2300.0;
/// Maximum angular velocity for cars (radians per second)
pub const CAR_MAX_ANG_SPEED: f32 = 5.5;

/// Car collision friction coefficient
pub const CAR_COLLISION_FRICTION: f32 = 0.3;
/// Car collision restitution coefficient
pub const CAR_COLLISION_RESTITUTION: f32 = 0.1;

/// Car-ball collision friction coefficient
pub const CARBALL_COLLISION_FRICTION: f32 = 2.0;
/// Car-ball collision restitution coefficient
pub const CARBALL_COLLISION_RESTITUTION: f32 = 0.0;

/// Car-world collision friction coefficient
pub const CARWORLD_COLLISION_FRICTION: f32 = 0.3;
/// Car-world collision restitution coefficient
pub const CARWORLD_COLLISION_RESTITUTION: f32 = 0.3;

/// Car-car collision friction coefficient
pub const CARCAR_COLLISION_FRICTION: f32 = 0.09;
/// Car-car collision restitution coefficient
pub const CARCAR_COLLISION_RESTITUTION: f32 = 0.1;

/// Arena collision properties
pub const ARENA_FRICTION: f32 = ARENA_COLLISION_BASE_FRICTION;
pub const ARENA_RESTITUTION: f32 = ARENA_COLLISION_BASE_RESTITUTION;

/// Car spawn rest Z position
pub const CAR_SPAWN_REST_Z: f32 = 17.0;
/// Car respawn Z position
pub const CAR_RESPAWN_Z: f32 = 36.0;

/// Torque scale factor for car rotation
pub const CAR_TORQUE_SCALE: f32 = 2.0 * PI / 65536.0 * 1000.0;

// Car air control constants (angle order is Pitch, Yaw, Roll)
/// Air control torque values for pitch, yaw, and roll
pub const CAR_AIR_CONTROL_TORQUE: Vec3 = Vec3::new(130.0, 95.0, 400.0);
/// Air control damping values for pitch, yaw, and roll
pub const CAR_AIR_CONTROL_DAMPING: Vec3 = Vec3::new(30.0, 20.0, 50.0);

// Car autoflip constants
/// Impulse applied during autoflip
pub const CAR_AUTOFLIP_IMPULSE: f32 = 200.0;
/// Torque applied during autoflip
pub const CAR_AUTOFLIP_TORQUE: f32 = 50.0;
/// Duration of autoflip in seconds
pub const CAR_AUTOFLIP_TIME: f32 = 0.4;
/// Normal Z threshold to trigger autoflip
pub const CAR_AUTOFLIP_NORMZ_THRESH: f32 = SQRT_2 / 2.0; // M_SQRT1_2
/// Roll threshold to trigger autoflip
pub const CAR_AUTOFLIP_ROLL_THRESH: f32 = 2.8;

// Car autoroll constants
/// Force applied during autoroll
pub const CAR_AUTOROLL_FORCE: f32 = 100.0;
/// Torque applied during autoroll
pub const CAR_AUTOROLL_TORQUE: f32 = 80.0;

/// Car physics damping constants
pub const CAR_LINEAR_DAMPING: f32 = 0.3;
pub const CAR_ANGULAR_DAMPING: f32 = 0.3;

/// Car collision constants
pub const CAR_WORLD_FRICTION: f32 = CARWORLD_COLLISION_FRICTION;
pub const CAR_WORLD_RESTITUTION: f32 = CARWORLD_COLLISION_RESTITUTION;

/// Car steering and suspension
pub const CAR_STEERING_SENSITIVITY: f32 = 2.5;
pub const CAR_SUSPENSION_MAX_LENGTH: f32 = bt_vehicle::MAX_SUSPENSION_TRAVEL;

// ============================================================================
// BALL CONSTANTS
// ============================================================================

/// Ball mass in Bullet Physics units (1/6th of car mass)
pub const BALL_MASS_BT: f32 = CAR_MASS_BT / 6.0;
pub const BALL_MASS_DEFAULT: f32 = BALL_MASS_BT;
/// Ball rest Z position (slightly above ground due to collision margin)
pub const BALL_REST_Z: f32 = 93.15;
/// Maximum ball angular velocity (radians per second)
pub const BALL_MAX_ANG_SPEED: f32 = 6.0;
/// Ball drag coefficient (net-velocity drag multiplier)
pub const BALL_DRAG: f32 = 0.03;
/// Ball friction coefficient
pub const BALL_FRICTION: f32 = 0.35;
/// Ball restitution coefficient (bounce factor)
pub const BALL_RESTITUTION: f32 = 0.6;
/// Maximum ball speed in Unreal Units per second
pub const BALL_MAX_SPEED: f32 = 6000.0;

// Ball collision radii for different game modes
/// Ball collision radius for Soccar mode
pub const BALL_COLLISION_RADIUS_SOCCAR: f32 = 91.25;
/// Ball collision radius for Hoops mode
pub const BALL_COLLISION_RADIUS_HOOPS: f32 = 96.3831;
/// Ball collision radius for Dropshot mode
pub const BALL_COLLISION_RADIUS_DROPSHOT: f32 = 100.2565;

// Ball-car interaction constants
/// Z-direction impulse scale factor for ball-car collisions
pub const BALL_CAR_EXTRA_IMPULSE_Z_SCALE: f32 = 0.35;
/// Z-direction impulse scale factor for ball-car collisions on Hoops ground
pub const BALL_CAR_EXTRA_IMPULSE_Z_SCALE_HOOPS_GROUND: f32 = BALL_CAR_EXTRA_IMPULSE_Z_SCALE * 1.55;
/// Forward direction impulse scale factor for ball-car collisions
pub const BALL_CAR_EXTRA_IMPULSE_FORWARD_SCALE: f32 = 0.65;
/// Maximum delta velocity for ball-car extra impulse
pub const BALL_CAR_EXTRA_IMPULSE_MAXDELTAVEL_UU: f32 = 4600.0;
/// Normal Z threshold for Hoops ball-car extra impulse
pub const BALL_CAR_EXTRA_IMPULSE_Z_SCALE_HOOPS_NORMAL_Z_THRESH: f32 = 0.1;

// ============================================================================
// BOOST CONSTANTS
// ============================================================================

/// Maximum boost amount
pub const BOOST_MAX: f32 = 100.0;
/// Boost consumption rate per second
pub const BOOST_USED_PER_SECOND: f32 = BOOST_MAX / 3.0;
/// Minimum time boost can be active
pub const BOOST_MIN_TIME: f32 = 0.1;
/// Boost acceleration when on ground (Unreal Units per second squared)
pub const BOOST_ACCEL_GROUND: f32 = 2975.0 / 3.0;
/// Boost acceleration when airborne (Unreal Units per second squared)
pub const BOOST_ACCEL_AIR: f32 = 3175.0 / 3.0;
/// Boost amount given when spawning
pub const BOOST_SPAWN_AMOUNT: f32 = BOOST_MAX / 3.0;

/// Boost recharge rate per second when recharging
pub const RECHARGE_BOOST_PER_SECOND: f32 = 10.0;
/// Delay after stopping boost before recharging begins
pub const RECHARGE_BOOST_DELAY: f32 = 0.25;

/// Boost force and consumption constants
pub const BOOST_FORCE: f32 = BOOST_ACCEL_AIR; // Use air acceleration as base force
pub const BOOST_CONSUMPTION_RATE: f32 = BOOST_USED_PER_SECOND;

// ============================================================================
// SUPERSONIC CONSTANTS
// ============================================================================

/// Speed required to start being supersonic
pub const SUPERSONIC_START_SPEED: f32 = 2200.0;
/// Minimum speed to maintain supersonic status
pub const SUPERSONIC_MAINTAIN_MIN_SPEED: f32 = SUPERSONIC_START_SPEED - 100.0;
/// Maximum time to maintain supersonic status while below start speed
pub const SUPERSONIC_MAINTAIN_MAX_TIME: f32 = 1.0;

// ============================================================================
// POWERSLIDE CONSTANTS
// ============================================================================

/// Rate at which powerslide value rises (per second)
pub const POWERSLIDE_RISE_RATE: f32 = 5.0;
/// Rate at which powerslide value falls (per second)
pub const POWERSLIDE_FALL_RATE: f32 = 2.0;

// ============================================================================
// DRIVING CONSTANTS
// ============================================================================

/// Throttle torque amount
pub const THROTTLE_TORQUE_AMOUNT: f32 = CAR_MASS_BT * 400.0;
/// Brake torque amount
pub const BRAKE_TORQUE_AMOUNT: f32 = CAR_MASS_BT * (14.25 + 1.0 / 3.0);

/// Forward velocity below which full brake is applied when coasting
pub const STOPPING_FORWARD_VEL: f32 = 25.0;
/// Brake factor applied when coasting
pub const COASTING_BRAKE_FACTOR: f32 = 0.15;
/// Speed threshold below which throttle is disabled when braking
pub const BRAKING_NO_THROTTLE_SPEED_THRESH: f32 = 0.01;
/// Throttle input below this value is ignored
pub const THROTTLE_DEADZONE: f32 = 0.001;

/// Air acceleration when using throttle
pub const THROTTLE_AIR_ACCEL: f32 = 200.0 / 3.0;

// ============================================================================
// JUMP AND DODGE CONSTANTS
// ============================================================================

/// Jump acceleration force
pub const JUMP_ACCEL: f32 = 4375.0 / 3.0;
/// Immediate force applied when starting a jump
pub const JUMP_IMMEDIATE_FORCE: f32 = 875.0 / 3.0;
/// Minimum time a jump can be held
pub const JUMP_MIN_TIME: f32 = 0.025;
/// Time pad for jump reset calculations
pub const JUMP_RESET_TIME_PAD: f32 = 1.0 / 40.0;
/// Maximum time a jump can be held
pub const JUMP_MAX_TIME: f32 = 0.2;
/// Maximum delay for a double jump after first jump finishes
pub const DOUBLEJUMP_MAX_DELAY: f32 = 1.25;

// Flip/dodge constants
/// Z-axis damping at 120 degrees flip
pub const FLIP_Z_DAMP_120: f32 = 0.35;
/// Z-axis damping at flip start
pub const FLIP_Z_DAMP_START: f32 = 0.15;
/// Z-axis damping at flip end
pub const FLIP_Z_DAMP_END: f32 = 0.21;
/// Duration of flip torque application
pub const FLIP_TORQUE_TIME: f32 = 0.65;
/// Minimum time for flip torque
pub const FLIP_TORQUE_MIN_TIME: f32 = 0.41;
/// Duration of pitch lock after flip
pub const FLIP_PITCHLOCK_TIME: f32 = 1.0;
/// Extra time for pitch lock
pub const FLIP_PITCHLOCK_EXTRA_TIME: f32 = 0.3;
/// Initial velocity scale for flips
pub const FLIP_INITIAL_VEL_SCALE: f32 = 500.0;
/// Torque for left/right flips
pub const FLIP_TORQUE_X: f32 = 260.0;
/// Torque for forward/backward flips
pub const FLIP_TORQUE_Y: f32 = 224.0;
/// Forward flip impulse max speed scale
pub const FLIP_FORWARD_IMPULSE_MAX_SPEED_SCALE: f32 = 1.0;
/// Side flip impulse max speed scale
pub const FLIP_SIDE_IMPULSE_MAX_SPEED_SCALE: f32 = 1.9;
/// Backward flip impulse max speed scale
pub const FLIP_BACKWARD_IMPULSE_MAX_SPEED_SCALE: f32 = 2.5;
/// Backward flip impulse X scale
pub const FLIP_BACKWARD_IMPULSE_SCALE_X: f32 = 16.0 / 15.0;

/// Flip physics constants
pub const CAR_FLIP_TORQUE: Vec3 = Vec3::new(FLIP_TORQUE_X, FLIP_TORQUE_Y, 0.0);
pub const CAR_FLIP_INITIAL_VELOCITY_Z: f32 = FLIP_INITIAL_VEL_SCALE;
pub const CAR_FLIP_TORQUE_DURATION: f32 = FLIP_TORQUE_TIME;
pub const CAR_DOUBLE_JUMP_IMPULSE: f32 = JUMP_IMMEDIATE_FORCE;

// ============================================================================
// GOAL SCORING CONSTANTS
// ============================================================================

/// Y threshold for scoring in Soccar mode
pub const SOCCAR_GOAL_SCORE_BASE_THRESHOLD_Y: f32 = 5124.25;
/// Z threshold for scoring in Hoops mode
pub const HOOPS_GOAL_SCORE_THRESHOLD_Z: f32 = 270.0;

// ============================================================================
// BUMPING AND DEMOLITION CONSTANTS
// ============================================================================

/// Cooldown time after being bumped
pub const BUMP_COOLDOWN_TIME: f32 = 0.25;
/// Minimum forward distance to register as a bump
pub const BUMP_MIN_FORWARD_DIST: f32 = 64.5;
/// Time before respawning after demolition
pub const DEMO_RESPAWN_TIME: f32 = 3.0;

/// Car collision cooldown
pub const CAR_CAR_COLLISION_COOLDOWN: f32 = BUMP_COOLDOWN_TIME;

// ============================================================================
// VEHICLE SUSPENSION CONSTANTS (Bullet Physics)
// ============================================================================

/// Vehicle suspension constants for the btVehicle system
pub mod bt_vehicle {
    /// Suspension force scale for front wheels
    pub const SUSPENSION_FORCE_SCALE_FRONT: f32 = 36.0 - 0.25;
    /// Suspension force scale for back wheels
    pub const SUSPENSION_FORCE_SCALE_BACK: f32 = 54.0 + 0.25 + 0.015;
    /// Suspension stiffness
    pub const SUSPENSION_STIFFNESS: f32 = 500.0;
    /// Wheel damping during compression
    pub const WHEELS_DAMPING_COMPRESSION: f32 = 25.0;
    /// Wheel damping during relaxation
    pub const WHEELS_DAMPING_RELAXATION: f32 = 40.0;
    /// Maximum suspension travel distance
    pub const MAX_SUSPENSION_TRAVEL: f32 = 12.0;
    /// Suspension subtraction factor
    pub const SUSPENSION_SUBTRACTION: f32 = 0.05;
}

// ============================================================================
// GAME MODE SPECIFIC CONSTANTS
// ============================================================================

/// Heatseeker game mode constants
pub mod heatseeker {
    use crate::math::vec3::Vec3;
    use std::f32::consts::PI;

    /// Initial target speed from kickoff
    pub const INITIAL_TARGET_SPEED: f32 = 2900.0;
    /// Speed increment per ball touch
    pub const TARGET_SPEED_INCREMENT: f32 = 85.0;
    /// Minimum time between touches to increase speed
    pub const MIN_SPEEDUP_INTERVAL: f32 = 1.0;
    /// Y coordinate of target point in goal
    pub const TARGET_Y: f32 = 5120.0;
    /// Z coordinate (height) of target point in goal
    pub const TARGET_Z: f32 = 320.0;
    /// Interpolation factor for horizontal turning
    pub const HORIZONTAL_BLEND: f32 = 1.45;
    /// Interpolation factor for vertical turning
    pub const VERTICAL_BLEND: f32 = 0.78;
    /// Interpolation factor for speed acceleration
    pub const SPEED_BLEND: f32 = 0.3;
    /// Maximum pitch angle for turning
    pub const MAX_TURN_PITCH: f32 = 7000.0 * PI / 32768.0;
    /// Maximum seeking speed
    pub const MAX_SPEED: f32 = 4600.0;
    
    /// Homing force multiplier for seeking behavior
    pub const HOMING_FORCE_MULTIPLIER: f32 = 10.0;
    /// Speed increase per hit when ball changes direction
    pub const SPEED_INCREASE_PER_HIT: f32 = TARGET_SPEED_INCREMENT;
    /// Y distance threshold for wall bounce target change
    pub const WALL_BOUNCE_CHANGE_Y_THRESH: f32 = 300.0;
    /// Y normal threshold for wall bounce
    pub const WALL_BOUNCE_CHANGE_Y_NORMAL: f32 = 0.5;
    /// Scale factor for wall bounce force
    pub const WALL_BOUNCE_FORCE_SCALE: f32 = 1.0 / 3.0;
    /// Fraction of upward bounce that goes straight up
    pub const WALL_BOUNCE_UP_FRAC: f32 = 0.3;

    /// Ball starting position (flip for orange team)
    pub const BALL_START_POS: Vec3 = Vec3::new(-1000.0, -2220.0, 92.75);
    /// Ball starting velocity (flip for orange team)
    pub const BALL_START_VEL: Vec3 = Vec3::new(0.0, -65.0, 650.0);
}

/// Hoops game mode ball constants
pub mod hoops {
    /// Z velocity impulse applied to ball on kickoff
    pub const BALL_LAUNCH_Z_VEL: f32 = 1000.0;
    /// Delay before launching ball on kickoff
    pub const BALL_LAUNCH_DELAY: f32 = 0.265;
}

/// Snowday (Hockey) game mode constants
pub mod snowday {
    /// Puck radius (varies slightly but this is average)
    pub const PUCK_RADIUS: f32 = 114.25;
    /// Puck height
    pub const PUCK_HEIGHT: f32 = 62.5;
    /// Number of points on each circle of the cylinder
    pub const PUCK_CIRCLE_POINT_AMOUNT: i32 = 20;
    /// Puck mass in Bullet Physics units
    pub const PUCK_MASS_BT: f32 = 50.0;
    /// Force keeping puck on ground
    pub const PUCK_GROUND_STICK_FORCE: f32 = 70.0;
    /// Puck friction coefficient
    pub const PUCK_FRICTION: f32 = 0.1;
    /// Puck restitution coefficient
    pub const PUCK_RESTITUTION: f32 = 0.3;
}

/// Dropshot game mode constants
pub mod dropshot {
    use crate::math::vec3::Vec3;
    use crate::rl_const::BT_TO_UU;

    /// Ball launch Z velocity on kickoff
    pub const BALL_LAUNCH_Z_VEL: f32 = 985.0;
    /// Delay before launching ball on kickoff
    pub const BALL_LAUNCH_DELAY: f32 = 0.26;

    /// Minimum downward speed to damage tiles
    pub const MIN_DOWNWARD_SPEED_TO_DAMAGE: f32 = 250.0;
    /// Minimum car-ball speed to accumulate absorbed force
    pub const MIN_CHARGE_HIT_SPEED: f32 = 500.0;
    /// Minimum absorbed force to charge the ball
    pub const MIN_ABSORBED_FORCE_FOR_CHARGE: f32 = 2500.0;
    /// Minimum absorbed force to super-charge the ball
    pub const MIN_ABSORBED_FORCE_FOR_SUPERCHARGE: f32 = 11000.0;
    /// Minimum time between tile damage events
    pub const MIN_DAMAGE_INTERVAL: f32 = 0.1;

    /// Number of tiles per team
    pub const NUM_TILES_PER_TEAM: i32 = 70;
    /// Number of teams
    pub const TEAM_AMOUNT: i32 = 2;

    /// Maximum AABB of hexagon tile in 2D
    pub const TILE_HEXAGON_AABB_MAX: Vec3 = Vec3::new(7.6643, 8.85, 0.0);

    /// Hexagon vertices in Bullet Physics coordinates
    pub const TILE_HEXAGON_VERTS_BT: [Vec3; 6] = [
        Vec3::new(0.0, -8.85, 0.0),
        Vec3::new(7.6643, -4.425, 0.0),
        Vec3::new(7.6643, 4.425, 0.0),
        Vec3::new(0.0, 8.85, 0.0),
        Vec3::new(-7.6643, 4.425, 0.0),
        Vec3::new(-7.6643, -4.425, 0.0),
    ];

    /// Full tile width from end to end
    pub const TILE_WIDTH_X: f32 = TILE_HEXAGON_VERTS_BT[1].x * 2.0 * BT_TO_UU;
    /// Y offset between rows for interlocking
    pub const ROW_OFFSET_Y: f32 = (TILE_HEXAGON_VERTS_BT[3].y + TILE_HEXAGON_VERTS_BT[4].y) * BT_TO_UU;
    /// Y offset of all tiles (inverted for opposite team)
    pub const TILE_OFFSET_Y: f32 = 2.54736 * BT_TO_UU;
    /// Number of tiles in first row
    pub const TILES_IN_FIRST_ROW: i32 = 13;
    /// Number of tiles in last row
    pub const TILES_IN_LAST_ROW: i32 = 7;
    /// Total number of tile rows
    pub const NUM_TILE_ROWS: i32 = TILES_IN_FIRST_ROW - TILES_IN_LAST_ROW + 1;
}

// ============================================================================
// BOOST PAD CONSTANTS
// ============================================================================

/// Boost pad constants and locations
pub mod boost_pads {
    use crate::math::vec3::Vec3;

    /// Cylinder height for boost pads
    pub const CYL_HEIGHT: f32 = 95.0;
    /// Cylinder radius for big boost pads
    pub const CYL_RAD_BIG: f32 = 208.0;
    /// Cylinder radius for small boost pads
    pub const CYL_RAD_SMALL: f32 = 144.0;

    /// Box height for boost pads
    pub const BOX_HEIGHT: f32 = 64.0;
    /// Box radius for big boost pads
    pub const BOX_RAD_BIG: f32 = 160.0;
    /// Box radius for small boost pads
    pub const BOX_RAD_SMALL: f32 = 120.0;

    /// Cooldown time for big boost pads
    pub const COOLDOWN_BIG: f32 = 10.0;
    /// Cooldown time for small boost pads
    pub const COOLDOWN_SMALL: f32 = 4.0;

    /// Boost amount given by big pads
    pub const BOOST_AMOUNT_BIG: f32 = 100.0;
    /// Boost amount given by small pads
    pub const BOOST_AMOUNT_SMALL: f32 = 12.0;
    
    /// Boost pad heights and radiuses for collision detection
    pub const BOOST_PAD_HEIGHT: f32 = BOX_HEIGHT;
    pub const BOOST_PAD_RADIUS_BIG: f32 = BOX_RAD_BIG;
    pub const BOOST_PAD_RADIUS_SMALL: f32 = BOX_RAD_SMALL;

    /// Number of small boost pad locations in Soccar
    pub const LOCS_AMOUNT_SMALL_SOCCAR: usize = 28;
    /// Number of small boost pad locations in Hoops
    pub const LOCS_AMOUNT_SMALL_HOOPS: usize = 14;
    /// Number of big boost pad locations
    pub const LOCS_AMOUNT_BIG: usize = 6;

    /// Small boost pad locations for Soccar mode
    pub const LOCS_SMALL_SOCCAR: [Vec3; LOCS_AMOUNT_SMALL_SOCCAR] = [
        Vec3::new(0.0, -4240.0, 70.0),
        Vec3::new(-1792.0, -4184.0, 70.0),
        Vec3::new(1792.0, -4184.0, 70.0),
        Vec3::new(-940.0, -3308.0, 70.0),
        Vec3::new(940.0, -3308.0, 70.0),
        Vec3::new(0.0, -2816.0, 70.0),
        Vec3::new(-3584.0, -2484.0, 70.0),
        Vec3::new(3584.0, -2484.0, 70.0),
        Vec3::new(-1788.0, -2300.0, 70.0),
        Vec3::new(1788.0, -2300.0, 70.0),
        Vec3::new(-2048.0, -1036.0, 70.0),
        Vec3::new(0.0, -1024.0, 70.0),
        Vec3::new(2048.0, -1036.0, 70.0),
        Vec3::new(-1024.0, 0.0, 70.0),
        Vec3::new(1024.0, 0.0, 70.0),
        Vec3::new(-2048.0, 1036.0, 70.0),
        Vec3::new(0.0, 1024.0, 70.0),
        Vec3::new(2048.0, 1036.0, 70.0),
        Vec3::new(-1788.0, 2300.0, 70.0),
        Vec3::new(1788.0, 2300.0, 70.0),
        Vec3::new(-3584.0, 2484.0, 70.0),
        Vec3::new(3584.0, 2484.0, 70.0),
        Vec3::new(0.0, 2816.0, 70.0),
        Vec3::new(-940.0, 3308.0, 70.0),
        Vec3::new(940.0, 3308.0, 70.0),
        Vec3::new(-1792.0, 4184.0, 70.0),
        Vec3::new(1792.0, 4184.0, 70.0),
        Vec3::new(0.0, 4240.0, 70.0),
    ];

    /// Big boost pad locations for Soccar mode
    pub const LOCS_BIG_SOCCAR: [Vec3; LOCS_AMOUNT_BIG] = [
        Vec3::new(-3584.0, 0.0, 73.0),
        Vec3::new(3584.0, 0.0, 73.0),
        Vec3::new(-3072.0, 4096.0, 73.0),
        Vec3::new(3072.0, 4096.0, 73.0),
        Vec3::new(-3072.0, -4096.0, 73.0),
        Vec3::new(3072.0, -4096.0, 73.0),
    ];

    /// Small boost pad locations for Hoops mode
    pub const LOCS_SMALL_HOOPS: [Vec3; LOCS_AMOUNT_SMALL_HOOPS] = [
        Vec3::new(1536.0, -1024.0, 64.0),
        Vec3::new(-1280.0, -2304.0, 64.0),
        Vec3::new(0.0, -2816.0, 64.0),
        Vec3::new(-1536.0, -1024.0, 64.0),
        Vec3::new(1280.0, -2304.0, 64.0),
        Vec3::new(-512.0, 512.0, 64.0),
        Vec3::new(-1536.0, 1024.0, 64.0),
        Vec3::new(1536.0, 1024.0, 64.0),
        Vec3::new(1280.0, 2304.0, 64.0),
        Vec3::new(0.0, 2816.0, 64.0),
        Vec3::new(512.0, 512.0, 64.0),
        Vec3::new(512.0, -512.0, 64.0),
        Vec3::new(-512.0, -512.0, 64.0),
        Vec3::new(-1280.0, 2304.0, 64.0),
    ];

    /// Big boost pad locations for Hoops mode
    pub const LOCS_BIG_HOOPS: [Vec3; LOCS_AMOUNT_BIG] = [
        Vec3::new(-2176.0, 2944.0, 72.0),
        Vec3::new(2176.0, -2944.0, 72.0),
        Vec3::new(-2176.0, -2944.0, 72.0),
        Vec3::new(-2432.0, 0.0, 72.0),
        Vec3::new(2432.0, 0.0, 72.0),
        Vec3::new(2175.99, 2944.0, 72.0),
    ];
}

// ============================================================================
// CAR SPAWN POSITIONS
// ============================================================================

/// Car spawn position structure
#[derive(Debug, Clone, Copy)]
pub struct CarSpawnPos {
    /// X coordinate
    pub x: f32,
    /// Y coordinate  
    pub y: f32,
    /// Yaw angle in radians
    pub yaw_ang: f32,
}

impl CarSpawnPos {
    /// Create a new car spawn position
    pub const fn new(x: f32, y: f32, yaw_ang: f32) -> Self {
        Self { x, y, yaw_ang }
    }
}

// Aliases for boost pad locations
pub use boost_pads::{
    LOCS_SMALL_SOCCAR as BOOST_PADS_SMALL_SOCCAR,
    LOCS_BIG_SOCCAR as BOOST_PADS_BIG_SOCCAR, 
    LOCS_SMALL_HOOPS as BOOST_PADS_SMALL_HOOPS,
    LOCS_BIG_HOOPS as BOOST_PADS_BIG_HOOPS,
};

/// Number of car spawn locations for most game modes
pub const CAR_SPAWN_LOCATION_AMOUNT: usize = 5;
/// Number of car spawn locations for Heatseeker
pub const CAR_SPAWN_LOCATION_AMOUNT_HEATSEEKER: usize = 4;
/// Number of car respawn locations
pub const CAR_RESPAWN_LOCATION_AMOUNT: usize = 4;

/// Car spawn locations for Soccar mode (blue team, flip for orange)
pub const CAR_SPAWN_LOCATIONS_SOCCAR: [CarSpawnPos; CAR_SPAWN_LOCATION_AMOUNT] = [
    CarSpawnPos::new(-2048.0, -2560.0, FRAC_PI_4),
    CarSpawnPos::new(2048.0, -2560.0, FRAC_PI_4 * 3.0),
    CarSpawnPos::new(-256.0, -3840.0, FRAC_PI_2),
    CarSpawnPos::new(256.0, -3840.0, FRAC_PI_2),
    CarSpawnPos::new(0.0, -4608.0, FRAC_PI_2),
];

/// Car spawn locations for Heatseeker mode
pub const CAR_SPAWN_LOCATIONS_HEATSEEKER: [CarSpawnPos; CAR_SPAWN_LOCATION_AMOUNT_HEATSEEKER] = [
    CarSpawnPos::new(-1000.0, -4620.0, FRAC_PI_2),
    CarSpawnPos::new(1000.0, -4620.0, FRAC_PI_2),
    CarSpawnPos::new(-2000.0, -4620.0, FRAC_PI_2),
    CarSpawnPos::new(2000.0, -4620.0, FRAC_PI_2),
];

/// Car spawn locations for Hoops mode
pub const CAR_SPAWN_LOCATIONS_HOOPS: [CarSpawnPos; CAR_SPAWN_LOCATION_AMOUNT] = [
    CarSpawnPos::new(-1536.0, -3072.0, FRAC_PI_2),
    CarSpawnPos::new(1536.0, -3072.0, FRAC_PI_2),
    CarSpawnPos::new(-256.0, -2816.0, FRAC_PI_2),
    CarSpawnPos::new(256.0, -2816.0, FRAC_PI_2),
    CarSpawnPos::new(0.0, -3200.0, FRAC_PI_2),
];

/// Car spawn locations for Dropshot mode
pub const CAR_SPAWN_LOCATIONS_DROPSHOT: [CarSpawnPos; CAR_SPAWN_LOCATION_AMOUNT] = [
    CarSpawnPos::new(-1867.0, -2380.0, FRAC_PI_4),
    CarSpawnPos::new(1867.0, -2380.0, FRAC_PI_4 * 3.0),
    CarSpawnPos::new(-256.0, -3576.0, FRAC_PI_2),
    CarSpawnPos::new(256.0, -3576.0, FRAC_PI_2),
    CarSpawnPos::new(0.0, -4088.0, FRAC_PI_2),
];

/// Car respawn locations for Soccar mode (blue team, flip for orange)
pub const CAR_RESPAWN_LOCATIONS_SOCCAR: [CarSpawnPos; CAR_RESPAWN_LOCATION_AMOUNT] = [
    CarSpawnPos::new(-2304.0, -4608.0, FRAC_PI_2),
    CarSpawnPos::new(-2688.0, -4608.0, FRAC_PI_2),
    CarSpawnPos::new(2304.0, -4608.0, FRAC_PI_2),
    CarSpawnPos::new(2688.0, -4608.0, FRAC_PI_2),
];

/// Car respawn locations for Hoops mode
pub const CAR_RESPAWN_LOCATIONS_HOOPS: [CarSpawnPos; CAR_RESPAWN_LOCATION_AMOUNT] = [
    CarSpawnPos::new(-1920.0, -3072.0, FRAC_PI_2),
    CarSpawnPos::new(-1152.0, -3072.0, FRAC_PI_2),
    CarSpawnPos::new(1920.0, -3072.0, FRAC_PI_2),
    CarSpawnPos::new(1152.0, -3072.0, FRAC_PI_2),
];

/// Car respawn locations for Dropshot mode
pub const CAR_RESPAWN_LOCATIONS_DROPSHOT: [CarSpawnPos; CAR_RESPAWN_LOCATION_AMOUNT] = [
    CarSpawnPos::new(-2176.0, -3410.0, FRAC_PI_2),
    CarSpawnPos::new(-1152.0, -3100.0, FRAC_PI_2),
    CarSpawnPos::new(2176.0, -3410.0, FRAC_PI_2),
    CarSpawnPos::new(1152.0, -3100.0, FRAC_PI_2),
];

// ============================================================================
// PERFORMANCE CURVES
// ============================================================================

/// Linear piece-wise curve for various car performance calculations
#[derive(Debug, Clone)]
pub struct LinearPieceCurve {
    /// Value mappings for the curve (input -> output)
    pub value_mappings: Vec<(f32, f32)>,
}

impl LinearPieceCurve {
    /// Create a new linear piece curve
    pub fn new(mappings: Vec<(f32, f32)>) -> Self {
        Self {
            value_mappings: mappings,
        }
    }

    /// Get output value for given input, with linear interpolation
    pub fn get_output(&self, input: f32, default_output: f32) -> f32 {
        if self.value_mappings.is_empty() {
            return default_output;
        }

        // Find the appropriate segment for interpolation
        for i in 0..self.value_mappings.len() {
            let (x, y) = self.value_mappings[i];
            
            if input <= x {
                if i == 0 {
                    // Before first point, return first value
                    return y;
                } else {
                    // Interpolate between this point and previous
                    let (prev_x, prev_y) = self.value_mappings[i - 1];
                    let t = (input - prev_x) / (x - prev_x);
                    return prev_y + t * (y - prev_y);
                }
            }
        }

        // After last point, return last value
        self.value_mappings.last().unwrap().1
    }
}

/// Steering angle curve based on forward car speed
pub fn steer_angle_from_speed_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 0.53356),
        (500.0, 0.31930),
        (1000.0, 0.18203),
        (1500.0, 0.10570),
        (1750.0, 0.08507),
        (3000.0, 0.03454),
    ])
}

/// Steering angle curve for three-wheel cars
pub fn steer_angle_from_speed_curve_threewheel() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 0.342473),
        (2300.0, 0.034837),
    ])
}

/// Powerslide steering angle curve based on forward car speed
pub fn powerslide_steer_angle_from_speed_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 0.39235),
        (2500.0, 0.12610),
    ])
}

/// Drive speed torque factor curve
pub fn drive_speed_torque_factor_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 1.0),
        (1400.0, 0.1),
        (1410.0, 0.0),
    ])
}

/// Non-sticky friction factor curve
pub fn non_sticky_friction_factor_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 0.1),
        (0.7075, 0.5),
        (1.0, 1.0),
    ])
}

/// Lateral friction curve
pub fn lat_friction_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 1.0),
        (1.0, 0.2),
    ])
}

/// Lateral friction curve for three-wheel cars
pub fn lat_friction_curve_threewheel() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 0.30),
        (1.0, 0.25),
    ])
}

/// Longitudinal friction curve (empty by default)
pub fn long_friction_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![])
}

/// Handbrake lateral friction factor curve
pub fn handbrake_lat_friction_factor_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 0.1),
    ])
}

/// Handbrake longitudinal friction factor curve
pub fn handbrake_long_friction_factor_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 0.5),
        (1.0, 0.9),
    ])
}

/// Ball-car extra impulse factor curve
pub fn ball_car_extra_impulse_factor_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 0.65),
        (500.0, 0.65),
        (2300.0, 0.55),
        (4600.0, 0.30),
    ])
}

/// Bump velocity amount curve for ground collisions
pub fn bump_vel_amount_ground_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 5.0 / 6.0),
        (1400.0, 1100.0),
        (2200.0, 1530.0),
    ])
}

/// Bump velocity amount curve for air collisions
pub fn bump_vel_amount_air_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 5.0 / 6.0),
        (1400.0, 1390.0),
        (2200.0, 1945.0),
    ])
}

/// Bump upward velocity amount curve
pub fn bump_upward_vel_amount_curve() -> LinearPieceCurve {
    LinearPieceCurve::new(vec![
        (0.0, 2.0 / 6.0),
        (1400.0, 278.0),
        (2200.0, 417.0),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_constants_are_reasonable() {
        // Test that critical constants have reasonable values
        assert!(GRAVITY_Z < 0.0);
        assert!(CAR_MASS_BT > 0.0);
        assert!(BALL_MASS_BT > 0.0);
        assert!(BALL_MASS_BT < CAR_MASS_BT);
        assert!(BOOST_MAX > 0.0);
        assert!(CAR_MAX_SPEED > 0.0);
        assert!(BALL_MAX_SPEED > CAR_MAX_SPEED);
    }

    #[test]
    fn test_linear_piece_curve() {
        let curve = LinearPieceCurve::new(vec![
            (0.0, 1.0),
            (100.0, 0.5),
            (200.0, 0.0),
        ]);

        // Test exact points
        assert_eq!(curve.get_output(0.0, 999.0), 1.0);
        assert_eq!(curve.get_output(100.0, 999.0), 0.5);
        assert_eq!(curve.get_output(200.0, 999.0), 0.0);

        // Test interpolation
        assert_eq!(curve.get_output(50.0, 999.0), 0.75);
        assert_eq!(curve.get_output(150.0, 999.0), 0.25);

        // Test outside bounds
        assert_eq!(curve.get_output(-50.0, 999.0), 1.0); // Before first point
        assert_eq!(curve.get_output(300.0, 999.0), 0.0); // After last point

        // Test empty curve
        let empty_curve = LinearPieceCurve::new(vec![]);
        assert_eq!(empty_curve.get_output(50.0, 999.0), 999.0);
    }

    #[test]
    fn test_car_spawn_pos() {
        let spawn_pos = CarSpawnPos::new(100.0, 200.0, FRAC_PI_2);
        assert_eq!(spawn_pos.x, 100.0);
        assert_eq!(spawn_pos.y, 200.0);
        assert_eq!(spawn_pos.yaw_ang, FRAC_PI_2);
    }

    #[test]
    fn test_boost_pad_constants() {
        assert_eq!(boost_pads::LOCS_SMALL_SOCCAR.len(), boost_pads::LOCS_AMOUNT_SMALL_SOCCAR);
        assert_eq!(boost_pads::LOCS_BIG_SOCCAR.len(), boost_pads::LOCS_AMOUNT_BIG);
        assert_eq!(boost_pads::LOCS_SMALL_HOOPS.len(), boost_pads::LOCS_AMOUNT_SMALL_HOOPS);
        assert_eq!(boost_pads::LOCS_BIG_HOOPS.len(), boost_pads::LOCS_AMOUNT_BIG);
    }
}