use crate::vector::Vector3;
use crate::quaternary::PackedQuads;

/// Represents an advanced physical particle with forces, radius, and compressed quaternary properties
#[derive(Debug, Clone, Copy)]
pub struct Particle {
    pub position: Vector3,
    pub velocity: Vector3,
    pub acceleration: Vector3,
    pub mass: f32,
    pub inverse_mass: f32,
    pub radius: f32,
    /// Packed quaternary flags (e.g. Index 0 controls material restitution/bounciness)
    pub compressed_states: PackedQuads,
}

impl Particle {
    pub fn new(position: Vector3, velocity: Vector3, mass: f32, radius: f32) -> Self {
        let inverse_mass = if mass > 0.0 { 1.0 / mass } else { 0.0 };
        Self {
            position,
            velocity,
            acceleration: Vector3::zero(),
            mass,
            inverse_mass,
            radius,
            compressed_states: PackedQuads::new(),
        }
    }

    pub fn apply_force(&mut self, force: Vector3) {
        if self.inverse_mass > 0.0 {
            self.acceleration += force * self.inverse_mass;
        }
    }

    pub fn integrate(&mut self, dt: f32) {
        if self.inverse_mass == 0.0 {
            return;
        }
        self.velocity += self.acceleration * dt;
        self.position += self.velocity * dt;
        self.acceleration = Vector3::zero();
    }

    /// Applies linear/quadratic drag based on material slot 0 before integration
    pub fn apply_material_drag(&mut self) {
        if self.inverse_mass == 0.0 {
            return;
        }
        let mat = crate::collision::QuatMaterial::from_qustate(self.compressed_states.get(0));
        let drag_force = self.velocity * (-mat.drag);
        self.apply_force(drag_force);
    }

}

/// A container managing particles, global gravity, and the simulation loop
pub struct PhysicsWorld {
    pub particles: Vec<Particle>,
    pub gravity: Vector3,
    pub bounds_min: Vector3,
    pub bounds_max: Vector3,
}

impl PhysicsWorld {
    pub fn new(gravity: Vector3, bounds_min: Vector3, bounds_max: Vector3) -> Self {
        Self {
            particles: Vec::new(),
            gravity,
            bounds_min,
            bounds_max,
        }
    }

    pub fn add_particle(&mut self, particle: Particle) {
        self.particles.push(particle);
    }

    /// Advances the global simulation step, applies forces, integration, and collision responses
    pub fn step(&mut self, dt: f32) {
        let g = self.gravity;
        
        // 1. Apply forces and integrate movement
        for particle in &mut self.particles {
            let gravitational_force = g * particle.mass;
            particle.apply_force(gravitational_force);
            particle.integrate(dt);
        }

        // 2. Resolve boundary and particle-to-particle collisions using advanced collision module
        crate::collision::CollisionSystem::resolve_collisions(
            &mut self.particles,
            self.bounds_min,
            self.bounds_max,
        );
    }

    /// Deterministic sub-stepped advance to reduce tunneling and penetration
    pub fn step_substepped(&mut self, dt: f32, substeps: u32, cell_size: f32) {
        let steps = substeps.max(1);
        let sub_dt = dt / (steps as f32);
        let g = self.gravity;

        for _ in 0..steps {
            for p in self.particles.iter_mut() {
                p.apply_force(g * p.mass);
                p.apply_material_drag();
                p.integrate(sub_dt);
            }
            crate::collision::CollisionSystem::resolve_collisions_broad_phase(
                &mut self.particles,
                self.bounds_min,
                self.bounds_max,
                cell_size,
            );
        }
    }

    /// Serializes current world state to JSON string
    pub fn to_json(&self) -> Result<String, serde_json::Error> {
        let payload = serde_json::json!({
            "gravity": [self.gravity.x, self.gravity.y, self.gravity.z],
            "bounds_min": [self.bounds_min.x, self.bounds_min.y, self.bounds_min.z],
            "bounds_max": [self.bounds_max.x, self.bounds_max.y, self.bounds_max.z],
            "particles": self.particles.iter().map(|p| {
                serde_json::json!({
                    "position": [p.position.x, p.position.y, p.position.z],
                    "velocity": [p.velocity.x, p.velocity.y, p.velocity.z],
                    "acceleration": [p.acceleration.x, p.acceleration.y, p.acceleration.z],
                    "mass": p.mass,
                    "inverse_mass": p.inverse_mass,
                    "radius": p.radius,
                    "compressed_states": p.compressed_states.raw(),
                })
            }).collect::<Vec<_>>(),
        });
        serde_json::to_string_pretty(&payload)
    }

    /// Restores a PhysicsWorld from a JSON snapshot created by `to_json`
    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        let v: serde_json::Value = serde_json::from_str(json)?;

        let read_vec3 = |key: &str| -> Vector3 {
            let arr = &v[key];
            Vector3::new(
                arr[0].as_f64().unwrap_or(0.0) as f32,
                arr[1].as_f64().unwrap_or(0.0) as f32,
                arr[2].as_f64().unwrap_or(0.0) as f32,
            )
        };

        let gravity = read_vec3("gravity");
        let bounds_min = read_vec3("bounds_min");
        let bounds_max = read_vec3("bounds_max");
        let mut world = PhysicsWorld::new(gravity, bounds_min, bounds_max);

        if let Some(items) = v["particles"].as_array() {
            for item in items {
                let pos = Vector3::new(
                    item["position"][0].as_f64().unwrap_or(0.0) as f32,
                    item["position"][1].as_f64().unwrap_or(0.0) as f32,
                    item["position"][2].as_f64().unwrap_or(0.0) as f32,
                );
                let vel = Vector3::new(
                    item["velocity"][0].as_f64().unwrap_or(0.0) as f32,
                    item["velocity"][1].as_f64().unwrap_or(0.0) as f32,
                    item["velocity"][2].as_f64().unwrap_or(0.0) as f32,
                );
                let acc = Vector3::new(
                    item["acceleration"][0].as_f64().unwrap_or(0.0) as f32,
                    item["acceleration"][1].as_f64().unwrap_or(0.0) as f32,
                    item["acceleration"][2].as_f64().unwrap_or(0.0) as f32,
                );
                let mass = item["mass"].as_f64().unwrap_or(1.0) as f32;
                let radius = item["radius"].as_f64().unwrap_or(0.1) as f32;
                let raw_states = item["compressed_states"].as_u64().unwrap_or(0) as u8;

                let mut p = Particle::new(pos, vel, mass, radius);
                p.acceleration = acc;
                if let Some(inv_m) = item["inverse_mass"].as_f64() {
                    p.inverse_mass = inv_m as f32;
                }
                for idx in 0..4 {
                    let shift = idx * 2;
                    let q = crate::quaternary::QuatState::from((raw_states >> shift) & 0b11);
                    p.compressed_states.set(idx, q);
                }
                world.add_particle(p);
            }
        }

        Ok(world)
    }

}

pub struct TimeStepper {
    accumulator: f32,
    fixed_dt: f32,
}

impl TimeStepper {
    pub fn new(fixed_dt: f32) -> Self {
        Self {
            accumulator: 0.0,
            fixed_dt,
        }
    }

    /// Advances the simulation loop with a fixed timestep accumulator pattern
    pub fn step<F1, F2>(&mut self, frame_dt: f32, mut update_physics: F1, mut interpolate: F2)
    where
        F1: FnMut(f32), // Called at fixed_dt intervals
        F2: FnMut(f32), // Called for rendering interpolation (alpha factor 0.0 to 1.0)
    {
        // Prevent spiral of death if frame rate drops significantly
        let clamped_dt = if frame_dt > 0.25 { 0.25 } else { frame_dt };
        self.accumulator += clamped_dt;

        while self.accumulator >= self.fixed_dt {
            update_physics(self.fixed_dt);
            self.accumulator -= self.fixed_dt;
        }

        // Alpha interpolation factor for smooth rendering between physics ticks
        let alpha = self.accumulator / self.fixed_dt;
        interpolate(alpha);
    }
}