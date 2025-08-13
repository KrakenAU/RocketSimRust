# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build and Development Commands

### Build
```bash
# Build in debug mode
cargo build

# Build in release mode with optimizations
cargo build --release

# Build with all features
cargo build --all-features

# Build with specific features
cargo build --features "simd parallel"
```

### Testing
```bash
# Run all tests
cargo test

# Run specific test
cargo test test_name

# Run tests with output
cargo test -- --nocapture

# Run integration tests only
cargo test --test integration_test

# Run vehicle physics tests
cargo test --test vehicle_physics_test
```

### Benchmarks
```bash
# Run all benchmarks
cargo bench

# Run specific benchmark
cargo bench physics_benchmark

# Run benchmarks with HTML reports
cargo bench --features benchmarks
```

### Code Quality
```bash
# Check code without building
cargo check

# Format code
cargo fmt

# Run clippy linter
cargo clippy -- -W clippy::all

# Fix clippy warnings
cargo clippy --fix

# Clean unused imports and warnings
cargo fix --allow-dirty
```

### Documentation
```bash
# Generate and open documentation
cargo doc --open

# Generate docs with dependencies
cargo doc --all-features --no-deps
```

### Examples
```bash
# List all examples
cargo run --example

# Run specific examples
cargo run --example simple_demo
cargo run --example full_simulation
cargo run --example config_demo
cargo run --example working_demo
cargo run --example constants_demo
cargo run --example data_structures_demo
```

## Architecture Overview

### Core Modules

**Math Module (`src/math/`)**: SIMD-optimized mathematical operations
- `Vec3`: 16-byte aligned 3D vector with SIMD optimizations
- `RotMat`: 3x3 rotation matrix for orientation
- `Angle`: Euler angles (Yaw, Pitch, Roll) matching Rocket League conventions

**Simulation Module (`src/sim/`)**: Physics simulation components
- `Arena`: Main physics world managing game state, tick rate 120Hz default
- `Car`: Vehicle with accurate suspension, friction, boost, and jump mechanics
- `Ball`: Ball physics with game mode specific behaviors
- `VehicleDynamics`: Custom wheel physics implementation matching btVehicleRL
- `BoostPadGrid`: Spatial partitioning (8x10 grid) for O(1) collision checks

**Data Structures**: Game state representations
- `CarState`: Position, velocity, angular velocity, boost amount
- `BallState`: Position, velocity, angular velocity
- `CarControls`: Throttle, steer, boost, jump, handbrake inputs
- `PhysState`: Combined position and velocity state

### Physics Implementation Details

The physics engine uses **Rapier3D** for collision detection with custom vehicle dynamics:

1. **Suspension System**: Ray-cast based with spring-damper forces
2. **Friction Model**: Separate lateral/longitudinal with proper scaling
3. **Jump Mechanics**: Immediate impulse + sustained force, double jump support
4. **Boost Forces**: Different ground (991.666f/s²) vs air (1000f/s²) acceleration
5. **Flip System**: Direction-based torque with recovery mechanics

### Performance Optimizations

- **SIMD Operations**: 16-byte aligned vectors for CPU vectorization
- **Spatial Partitioning**: Boost pad grid reduces collision checks from O(n) to O(1)
- **Force Caching**: Vehicle dynamics cache forces between calculations
- **Zero-Copy Serialization**: Direct memory access for state save/load
- **Compile-Time Constants**: Over 1000 physics constants as const values

### Game Modes

- **Soccar**: Standard soccer with normal ball physics
- **Hoops**: Basketball with elevated goals
- **Heatseeker**: Ball auto-targets opponent's goal
- **Snowday**: Hockey puck physics
- **Dropshot**: Destructible floor tiles (partial implementation)

### Car Configurations

Pre-configured hitboxes: `octane()`, `dominus()`, `plank()`, `breakout()`, `hybrid()`, `merc()`

Each configuration includes:
- Hitbox dimensions
- Center of mass offset
- Moment of inertia
- Wheel positions and radius
- Suspension settings

## Key Implementation Files

- `src/sim/arena.rs`: Main simulation loop and game state management
- `src/sim/car.rs`: Car physics and state management
- `src/sim/vehicle_dynamics.rs`: Wheel physics and suspension implementation
- `src/sim/ball.rs`: Ball physics and collision handling
- `src/math/vec3.rs`: SIMD-optimized vector operations
- `src/rl_const.rs`: Physics constants matching Rocket League

## Testing Strategy

- **Unit Tests**: Per-module tests for math operations and individual components
- **Integration Tests**: Full simulation scenarios in `tests/`
- **Physics Tests**: Vehicle dynamics validation against expected behavior
- **Benchmarks**: Performance regression testing in `benches/`

## Common Development Tasks

### Adding a New Car Configuration
1. Add configuration in `src/sim/car_config.rs`
2. Define hitbox dimensions and physics parameters
3. Add constructor method following existing patterns

### Modifying Physics Constants
1. Edit values in `src/rl_const.rs`
2. Constants are compile-time evaluated for performance
3. Run physics tests to verify behavior

### Implementing New Game Mode
1. Add variant to `GameMode` enum in `src/sim/mod.rs`
2. Implement mode-specific logic in `Arena::step()`
3. Add ball behavior modifications if needed

### Optimizing Performance
1. Use `cargo bench` to establish baseline
2. Profile with `cargo flamegraph` to identify hotspots
3. Focus on vehicle dynamics and collision detection (65% of CPU time)
4. Verify improvements with benchmarks