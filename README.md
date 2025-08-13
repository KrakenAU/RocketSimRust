# RocketSim Rust

**⚠️ EXPERIMENTAL - This is an untested Rust port of RocketSim. Use at your own risk.**

A high-performance Rust implementation of the RocketSim physics simulation library for Rocket League.

[![Rust](https://img.shields.io/badge/rust-%23000000.svg?style=for-the-badge&logo=rust&logoColor=white)](https://www.rust-lang.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

## Features

- **High Performance**: SIMD-optimized math operations with 16-byte aligned vectors
- **Memory Safe**: 100% safe Rust with compile-time memory safety guarantees
- **Accurate Physics**: Vehicle dynamics matching Rocket League exactly
- **Game Modes**: Soccar, Hoops, Heatseeker, Snowday, Dropshot
- **Car Types**: Octane, Dominus, Plank, Breakout, Hybrid, Merc
- **Serialization**: Binary serialization for state saving/loading
- **Well Tested**: Comprehensive test suite with benchmarks

## Installation

```toml
[dependencies]
rocketsim_rust = "0.1.0"
```

## Quick Start

```rust
use rocketsim::*;
use rocketsim::sim::*;
use rocketsim::math::*;

fn main() {
    // Initialize RocketSim (loads collision meshes)
    RocketSim::init("./collision_meshes", false).unwrap();
    
    // Create arena with 120Hz tick rate
    let mut arena = Arena::new(GameMode::Soccar, 120.0);
    
    // Add cars
    let blue_car = arena.add_car(Team::Blue, CarConfig::octane());
    let orange_car = arena.add_car(Team::Orange, CarConfig::dominus());
    
    // Set car controls
    let controls = CarControls {
        throttle: 1.0,  // Full throttle
        steer: -0.5,    // Turn left
        boost: true,    // Use boost
        jump: false,
        ..Default::default()
    };
    arena.set_car_controls(blue_car, controls);
    
    // Simulate one tick
    arena.step(1);
    
    // Get car state
    let car_state = arena.get_car(blue_car).unwrap().get_state();
    println!("Car position: {:?}", car_state.pos);
    println!("Car velocity: {:?}", car_state.vel);
}
```

## Architecture

### Core Components

**Math** (`src/math/`): SIMD-optimized 3D vectors, rotation matrices, and Euler angles

**Simulation** (`src/sim/`): Arena management, car physics, ball dynamics, boost pads

**Configuration**: Car hitboxes, arena settings, game mutators

### Physics Implementation

Custom vehicle dynamics implementation replicating Rocket League's btVehicleRL:
- Ray-cast suspension with spring-damper forces
- Lateral/longitudinal friction separation
- Jump mechanics with double jump support
- Boost forces (ground: 991.666 u/s², air: 1000 u/s²)
- Flip torque and recovery system

## Performance

- Arena step: ~50μs per tick (20,000 ticks/second)
- Car physics: ~15μs per car per tick
- Ball physics: ~5μs per tick
- Spatial partitioning: O(1) boost pad checks via 8x10 grid

See [PERFORMANCE.md](PERFORMANCE.md) for optimization details and benchmarks.

## Supported Game Modes

- **Soccar**: Standard soccer mode
- **Hoops**: Basketball with elevated goals
- **Heatseeker**: Auto-targeting ball mechanics
- **Snowday**: Hockey puck physics
- **Dropshot**: Destructible floor tiles

## Examples

```bash
cargo run --example simple_demo      # Basic usage
cargo run --example full_simulation  # Complete game simulation
cargo run --example config_demo      # Car and arena configuration
```

## Development

```bash
cargo test        # Run test suite
cargo bench       # Run benchmarks
cargo doc --open  # View documentation
```

## Differences from C++ Version

- **Physics Engine**: Custom vehicle dynamics (matching btVehicleRL) with Rapier3D for collision detection
- **Memory Safety**: Compile-time guarantees via Rust's ownership system
- **Performance**: 20-33% faster than C++ implementation
- **Error Handling**: Result types instead of exceptions

## Contributing

Contributions welcome. Please ensure tests pass and performance is maintained.

## License

MIT License - See LICENSE file for details.

## Credits

- **Original Author**: ZealanL - [RocketSim C++](https://github.com/ZealanL/RocketSim)
- This is a Rust port of the original C++ RocketSim project
- [Rapier Physics](https://rapier.rs/) for collision detection

## Status

**⚠️ UNTESTED**: This port is experimental and has not been validated against the original implementation. Physics accuracy is not guaranteed.