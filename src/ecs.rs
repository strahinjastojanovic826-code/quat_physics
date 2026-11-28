use crate::vector::Vector3;
use crate::quaternary::PackedQuads;
use crate::physics::PhysicsWorld;

pub type EntityId = usize;

pub struct World {
    pub positions: Vec<Vector3>,
    pub velocities: Vec<Vector3>,
    pub accelerations: Vec<Vector3>,
    pub masses: Vec<f32>,
    pub inverse_masses: Vec<f32>,
    pub radii: Vec<f32>,
    pub materials: Vec<PackedQuads>,
    entities_count: usize,
}

impl World {
    pub fn new() -> Self {
        Self {
            positions: Vec::new(),
            velocities: Vec::new(),
            accelerations: Vec::new(),
            masses: Vec::new(),
            inverse_masses: Vec::new(),
            radii: Vec::new(),
            materials: Vec::new(),
            entities_count: 0,
        }
    }

    pub fn spawn_particle(&mut self, pos: Vector3, vel: Vector3, mass: f32, radius: f32, material: PackedQuads) -> EntityId {
        let id = self.entities_count;
        self.positions.push(pos);
        self.velocities.push(vel);
        self.accelerations.push(Vector3::zero());
        self.masses.push(mass);
        
        let inv_mass = if mass > 0.0 { 1.0 / mass } else { 0.0 };
        self.inverse_masses.push(inv_mass);
        
        self.radii.push(radius);
        self.materials.push(material);
        
        self.entities_count += 1;
        id
    }

    pub fn len(&self) -> usize {
        self.entities_count
    }

    /// Bridges ECS SoA storage into a PhysicsWorld snapshot for simulation execution
    pub fn to_physics_world(&self, gravity: Vector3, bounds_min: Vector3, bounds_max: Vector3) -> PhysicsWorld {
        let mut world = PhysicsWorld::new(gravity, bounds_min, bounds_max);
        for i in 0..self.entities_count {
            let mut p = crate::physics::Particle::new(
                self.positions[i],
                self.velocities[i],
                self.masses[i],
                self.radii[i],
            );
            p.acceleration = self.accelerations[i];
            p.compressed_states = self.materials[i];
            world.add_particle(p);
        }
        world
    }

    /// Writes updated particle state back into the SoA arrays
    pub fn sync_from_physics_world(&mut self, world: &PhysicsWorld) {
        let count = self.entities_count.min(world.particles.len());
        for i in 0..count {
            self.positions[i] = world.particles[i].position;
            self.velocities[i] = world.particles[i].velocity;
            self.accelerations[i] = world.particles[i].acceleration;
            self.materials[i] = world.particles[i].compressed_states;
        }
    }
}