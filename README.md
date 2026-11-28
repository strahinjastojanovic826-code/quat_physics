# quat_physics

`quat_physics` is a lightweight, memory-efficient 3D physics library written in Rust. It uniquely combines custom vector mathematics and particle simulation with **quaternary logic (2-bit packing)**, achieving a **75% memory reduction** for particle states and material properties compared to traditional byte storage.

---

## 🚀 Key Features

* **Memory-Efficient Quaternary Logic (`PackedQuads`)**: Packs 4 distinct quaternary states (`00`, `01`, `10`, `11`) into a single `u8` byte.
* **Material-Driven Physics**: 2-bit packed states directly control runtime physical behaviors, such as particle restitution (bounciness, stickiness, or dead stops) during collisions.
* **Robust 3D Vector Math (`Vector3`)**: Complete operator overloading (`+`, `-`, `*`, `/`, `+=`, `-=`, etc.) along with dot product, cross product, normalization, and magnitude calculations.
* **Simulation World (`PhysicsWorld`)**: Semi-implicit Euler integration, Newton's second law force application ($F = ma$), global gravity, and strict world boundary enforcement.
* **Collision Resolution**: Accurate sphere-to-sphere and sphere-to-boundary collision detection and response.
* **Full Quaternary Operators**: Comprehensive many-valued logic operations including `AND`, `OR`, `XOR`, and multiplication with carry.
* **SIMD-Within-A-Register (SWAR) Optimization**: High-performance batch transformations processing 4 packed quaternary states concurrently inside a single `u8` register.
* **Advanced Quaternary Materials Engine**: Maps 2-bit states to multi-parameter physical properties (restitution, friction, drag, and plasticity).
* **Spatial Hashing Broad-Phase (`SpatialHashGrid`)**: Accelerates neighbor candidate lookup across 3D grid cells and 26 neighboring cells for collision resolution.
* **Sub-Stepped Integration & Drag**: Supports multi-substep simulation advances (`step_substepped`) and material-based velocity drag (`apply_material_drag`) for improved stability.
* **ECS SoA Bridge (`World`)**: Provides structure-of-arrays particle storage with synchronization helpers to and from `PhysicsWorld`.
* **JSON Snapshots**: Supports serializing and restoring `PhysicsWorld` simulation state (`to_json` / `from_json`) for save/load, replay, and debugging.

---

## Benchmark

| # | Test / Benchmark Name | Status | Measured Time | Workload / Details & Output |
| :- | :--- | :---: | :--- | :--- |
| 1 | `test_01_quaternary_basic` | `ok` | `10.4µs` | Basic `QuatState` conversion & equality checks |
| 2 | `test_02_packed_quads_array` | `ok` | `14.5µs` | `PackedQuads` array conversion & lane getters |
| 3 | `test_03_vector_magnitude` | `ok` | `7.7µs` | `Vector3` construction, `magnitude`, and `magnitude_squared` |
| 4 | `test_04_vector_operators` | `ok` | `200ns` | `Vector3` arithmetic & scalar scaling |
| 5 | `test_05_vector_products` | `ok` | `200ns` | `Vector3` dot and cross products |
| 6 | `test_06_particle_integration` | `ok` | `400ns` | Force application, acceleration, velocity & position integration |
| 7 | `test_07_immovable_particle_mass_zero` | `ok` | `8.1µs` | Zero-mass (`inverse_mass == 0.0`) static particle behavior |
| 8 | `test_08_physics_world_gravity` | `ok` | `39.1µs` | `PhysicsWorld` global gravity step |
| 9 | `test_09_quaternary_boundary_collision` | `ok` | `2.4µs` | Boundary collision with quaternary restitution (`QuatState::Three`) |
| 10 | `test_10_high_stress_multi_particle_cluster` | `ok` | `257.6µs` | 50 steps, 10 overlapping particles with mixed quaternary states |
| 11 | `test_11_quaternary_operators_and_benchmark` | `ok` | `3.876ms` | 100,000 quaternary logic operations (`Dummy result: Zero`) |
| 12 | `test_12_simd_packed_quads_and_benchmark` | `ok` | `7.8789ms` | 100,000 SIMD/SWAR `PackedQuads` iterations (`Final data: 228`) |
| 13 | `test_13_quat_materials_and_benchmark` | `ok` | `1.5263ms` | 100,000 material lookups & combinations (`Checksum: 39988.465`) |
| 14 | `test_14_broad_phase_collisions_and_benchmark` | `ok` | `1.0908ms` | Broad-phase collisions with 64 particles |
| 15 | `test_15_substepped_simulation_and_benchmark` | `ok` | `63.7µs` | Sub-stepped simulation with material drag |
| 16 | `test_16_ecs_world_sync_and_benchmark` | `ok` | `3.2µs` | ECS `World` <-> `PhysicsWorld` synchronization |
| 17 | `test_17_json_snapshot_roundtrip_and_benchmark` | `ok` | `249.7µs` | JSON serialization & deserialization round-trip |

## Licensing

This project is dual-licensed:

* **Open Source (AGPLv3):** Free to use for open-source projects. If you use or modify this library in your software or network service, your source code must also be open-source under AGPLv3.
* **Commercial License:** Required if you want to use `quat_physics` in closed-source or proprietary commercial software without AGPLv3 restrictions.

For commercial licensing, contact: **strahinjastojanovic826@gmail.com**

## 📂 Project Structure

```text
quat_physics/
├── Cargo.toml
└── src/
    ├── lib.rs          # Main library exports and tests
    ├── quaternary.rs   # 2-bit quaternary logic and packing
    ├── vector.rs       # 3D vector math and operators
    ├── physics.rs      # Particle entity and PhysicsWorld container
    └── collision.rs    # Collision detection and material mapping
```

---

## 📦 Installation

Add this to your `Cargo.toml`:

```toml
[dependencies]
quat_physics = "0.5.0"
```

---

## 💡 Quick Start Example

Here is a quick example of how to set up a physics world, add a particle with custom quaternary material properties, and run a simulation step:

```rust
use quat_physics::{PhysicsWorld, Particle, Vector3, QuatState};

fn main() {
    // 1. Create a physics world with gravity and boundaries
    let gravity = Vector3::new(0.0, -9.81, 0.0);
    let bounds_min = Vector3::new(-10.0, -10.0, -10.0);
    let bounds_max = Vector3::new(10.0, 10.0, 10.0);
    
    let mut world = PhysicsWorld::new(gravity, bounds_min, bounds_max);

    // 2. Create a particle at position (0.0, 5.0, 0.0) with mass 1.0 and radius 0.5
    let mut particle = Particle::new(
        Vector3::new(0.0, 5.0, 0.0), 
        Vector3::zero(), 
        1.0, 
        0.5
    );

    // 3. Set a quaternary state (Index 0 = QuatState::One for high bounciness)
    particle.compressed_states.set(0, QuatState::One);

    // 4. Add particle to the world
    world.add_particle(particle);

    // 5. Run simulation steps (e.g., dt = 0.016s for ~60 FPS)
    let dt = 0.016;
    for step in 1..=60 {
        world.step(dt);
        println!("Step {}: Particle Y Position = {:.2}", step, world.particles[0].position.y);
    }
}
```

### 🔬 Advanced Quaternary Logic & SIMD Example

```rust
use quat_physics::quaternary::{QuatState, PackedQuads};

fn main() {
    // 1. Test quaternary operators (AND, OR, XOR, Multiply with carry)
    let s1 = QuatState::One;
    let s2 = QuatState::Two;
    let xor_result = s1.q_xor(s2);
    println!("Quaternary XOR result: {:?}", xor_result);

    // 2. SIMD-within-a-register (SWAR) batched operations
    let packed = PackedQuads::from_array([
        QuatState::Zero, 
        QuatState::One, 
        QuatState::Two, 
        QuatState::Three
    ]);
    
    // Invert all 4 states concurrently inside a single u8 byte
    let inverted = packed.simd_not();
    println!("Inverted packed quads raw data: {}", inverted.raw());
}
```

### ⚡ Broad-Phase Collisions, Sub-Stepping & JSON Snapshot

```rust
use quat_physics::collision::CollisionSystem;
use quat_physics::physics::{Particle, PhysicsWorld};
use quat_physics::quaternary::QuatState;
use quat_physics::vector::Vector3;

fn main() {
    let mut world = PhysicsWorld::new(
        Vector3::new(0.0, -9.81, 0.0),
        Vector3::new(-10.0, -10.0, -10.0),
        Vector3::new(10.0, 10.0, 10.0),
    );

    let mut p = Particle::new(
        Vector3::new(0.0, 3.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        1.0,
        0.5,
    );
    p.compressed_states.set(0, QuatState::Two);
    world.add_particle(p);

    // Sub-stepped integration with material drag
    world.step_substepped(0.016, 4, 1.0);

    // Broad-phase collision pass using SpatialHashGrid + QuatMaterial
    CollisionSystem::resolve_collisions_broad_phase(
        &mut world.particles,
        world.bounds_min,
        world.bounds_max,
        1.0,
    );

    // Serialize and restore world snapshot
    let json = world.to_json().expect("Failed to serialize snapshot");
    let restored = PhysicsWorld::from_json(&json).expect("Failed to restore snapshot");
    println!("Restored particles: {}", restored.particles.len());
}

---

## 🧪 Running Tests

The library includes a comprehensive suite of unit tests ranging from basic quaternary logic to high-stress multi-particle collision clusters. 

To run the tests, execute:

```bash
cargo test
```