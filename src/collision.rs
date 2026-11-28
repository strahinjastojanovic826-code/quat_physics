use crate::vector::Vector3;
use crate::physics::Particle;
use crate::quaternary::QuatState;
use crate::spatial::SpatialHashGrid;

pub struct CollisionSystem;

impl CollisionSystem {
    /// Resolves sphere-to-sphere and boundary collisions, factoring in quaternary material properties
    pub fn resolve_collisions(particles: &mut [Particle], bounds_min: Vector3, bounds_max: Vector3) {
        let len = particles.len();

        // 1. Boundary Collisions
        for i in 0..len {
            let radius = particles[i].radius;
            let p = &mut particles[i];
            let restitution = Self::get_restitution(p);

            // X boundaries
            if p.position.x - radius < bounds_min.x {
                p.position.x = bounds_min.x + radius;
                p.velocity.x = -p.velocity.x * restitution;
            } else if p.position.x + radius > bounds_max.x {
                p.position.x = bounds_max.x - radius;
                p.velocity.x = -p.velocity.x * restitution;
            }

            // Y boundaries
            if p.position.y - radius < bounds_min.y {
                p.position.y = bounds_min.y + radius;
                p.velocity.y = -p.velocity.y * restitution;
            } else if p.position.y + radius > bounds_max.y {
                p.position.y = bounds_max.y - radius;
                p.velocity.y = -p.velocity.y * restitution;
            }

            // Z boundaries
            if p.position.z - radius < bounds_min.z {
                p.position.z = bounds_min.z + radius;
                p.velocity.z = -p.velocity.z * restitution;
            } else if p.position.z + radius > bounds_max.z {
                p.position.z = bounds_max.z - radius;
                p.velocity.z = -p.velocity.z * restitution;
            }
        }

        // 2. Particle-to-Particle Collisions (Sphere vs Sphere)
        for i in 0..len {
            for j in (i + 1)..len {
                let (p1, p2) = if i < j {
                    let (left, right) = particles.split_at_mut(j);
                    (&mut left[i], &mut right[0])
                } else {
                    continue;
                };

                let delta = p2.position - p1.position;
                let dist_sq = delta.magnitude_squared();
                let min_dist = p1.radius + p2.radius;

                if dist_sq < min_dist * min_dist && dist_sq > 0.0 {
                    let dist = dist_sq.sqrt();
                    let normal = delta / dist;
                    let overlap = min_dist - dist;

                    let total_inv_mass = p1.inverse_mass + p2.inverse_mass;
                    if total_inv_mass > 0.0 {
                        // Positional correction to prevent sinking
                        p1.position -= normal * (overlap * (p1.inverse_mass / total_inv_mass));
                        p2.position += normal * (overlap * (p2.inverse_mass / total_inv_mass));

                        // Calculate combined material restitution from quaternary states
                        let r1 = Self::get_restitution(p1);
                        let r2 = Self::get_restitution(p2);
                        let restitution = (r1 + r2) * 0.5;

                        // Impulse response
                        let relative_velocity = p2.velocity - p1.velocity;
                        let velocity_along_normal = relative_velocity.dot(&normal);

                        if velocity_along_normal < 0.0 {
                            let impulse_scalar = -(1.0 + restitution) * velocity_along_normal / total_inv_mass;
                            let impulse = normal * impulse_scalar;

                            p1.velocity -= impulse * p1.inverse_mass;
                            p2.velocity += impulse * p2.inverse_mass;
                        }
                    }
                }
            }
        }
    }

    /// Maps the 2-bit quaternary state (Index 0) to physical material bounciness (restitution):
    /// - Zero (00): Normal bounciness (0.5)
    /// - One (01): Super bouncy / elastic (0.9)
    /// - Two (10): Damped / sticky (0.1)
    /// - Three (11): Perfectly inelastic / dead stop (0.0)
    fn get_restitution(particle: &Particle) -> f32 {
        match particle.compressed_states.get(0) {
            QuatState::Zero => 0.5,
            QuatState::One => 0.9,
            QuatState::Two => 0.1,
            QuatState::Three => 0.0,
        }
    }

    /// Resolves boundary and broad-phase sphere-to-sphere collisions using SpatialHashGrid and QuatMaterial
    pub fn resolve_collisions_broad_phase(
        particles: &mut [Particle],
        bounds_min: Vector3,
        bounds_max: Vector3,
        cell_size: f32,
    ) {
        let len = particles.len();
        if len == 0 {
            return;
        }

        // 1. Boundary collisions using material slot 0 restitution
        for p in particles.iter_mut() {
            let mat = QuatMaterial::from_qustate(p.compressed_states.get(0));
            let r = p.radius;

            if p.position.x - r < bounds_min.x {
                p.position.x = bounds_min.x + r;
                if p.velocity.x < 0.0 {
                    p.velocity.x = -p.velocity.x * mat.restitution;
                }
            } else if p.position.x + r > bounds_max.x {
                p.position.x = bounds_max.x - r;
                if p.velocity.x > 0.0 {
                    p.velocity.x = -p.velocity.x * mat.restitution;
                }
            }

            if p.position.y - r < bounds_min.y {
                p.position.y = bounds_min.y + r;
                if p.velocity.y < 0.0 {
                    p.velocity.y = -p.velocity.y * mat.restitution;
                }
            } else if p.position.y + r > bounds_max.y {
                p.position.y = bounds_max.y - r;
                if p.velocity.y > 0.0 {
                    p.velocity.y = -p.velocity.y * mat.restitution;
                }
            }

            if p.position.z - r < bounds_min.z {
                p.position.z = bounds_min.z + r;
                if p.velocity.z < 0.0 {
                    p.velocity.z = -p.velocity.z * mat.restitution;
                }
            } else if p.position.z + r > bounds_max.z {
                p.position.z = bounds_max.z - r;
                if p.velocity.z > 0.0 {
                    p.velocity.z = -p.velocity.z * mat.restitution;
                }
            }
        }

        // 2. Build spatial hash grid for current positions
        let mut grid = SpatialHashGrid::new(cell_size);
        for (idx, p) in particles.iter().enumerate() {
            grid.insert(idx, &p.position);
        }

        // 3. Narrow-phase only for candidate pairs (i < j)
        for i in 0..len {
            let pos_i = particles[i].position;
            let candidates = grid.get_unique_neighbors(&pos_i);

            for j in candidates {
                if j <= i {
                    continue;
                }

                let (left, right) = particles.split_at_mut(j);
                let p1 = &mut left[i];
                let p2 = &mut right[0];

                let delta = p2.position - p1.position;
                let dist_sq = delta.magnitude_squared();
                let min_dist = p1.radius + p2.radius;

                if dist_sq < min_dist * min_dist && dist_sq > 0.0 {
                    let dist = dist_sq.sqrt();
                    let normal = delta / dist;
                    let overlap = min_dist - dist;

                    let total_inv_mass = p1.inverse_mass + p2.inverse_mass;
                    if total_inv_mass > 0.0 {
                        p1.position -= normal * (overlap * (p1.inverse_mass / total_inv_mass));
                        p2.position += normal * (overlap * (p2.inverse_mass / total_inv_mass));

                        let mat1 = QuatMaterial::from_qustate(p1.compressed_states.get(0));
                        let mat2 = QuatMaterial::from_qustate(p2.compressed_states.get(0));
                        let combined = QuatMaterial::combine(&mat1, &mat2);

                        let rel_vel = p2.velocity - p1.velocity;
                        let vel_along_normal = rel_vel.dot(&normal);

                        if vel_along_normal < 0.0 {
                            let j_impulse = -(1.0 + combined.restitution) * vel_along_normal
                                / total_inv_mass;
                            let impulse = normal * j_impulse;

                            p1.velocity -= impulse * p1.inverse_mass;
                            p2.velocity += impulse * p2.inverse_mass;

                            // Tangential friction impulse
                            let tangent_rel = rel_vel - normal * vel_along_normal;
                            let tangent_speed = tangent_rel.magnitude();
                            if tangent_speed > 1e-6 {
                                let tangent = tangent_rel / tangent_speed;
                                let jt = (-tangent_rel.dot(&tangent) / total_inv_mass)
                                    .clamp(-j_impulse.abs() * combined.friction, j_impulse.abs() * combined.friction);
                                let friction_impulse = tangent * jt;
                                p1.velocity -= friction_impulse * p1.inverse_mass;
                                p2.velocity += friction_impulse * p2.inverse_mass;
                            }
                        }
                    }
                }
            }
        }
    }
}

pub struct QuatMaterial {
    pub restitution: f32,    // Bounciness (0.0 to 1.0)
    pub friction: f32,       // Surface sliding friction
    pub drag: f32,           // Fluid / air resistance coefficient
    pub plasticity: f32,     // Deformation energy absorption
}

impl QuatMaterial {
    /// Maps a 2-bit quaternary state to rich, multi-parameter physical material properties
    pub fn from_qustate(state: QuatState) -> Self {
        match state {
            QuatState::Zero => Self {
                restitution: 0.5,
                friction: 0.2,
                drag: 0.01,
                plasticity: 0.0, // Perfectly elastic/standard response
            },
            QuatState::One => Self {
                restitution: 0.95,
                friction: 0.05,
                drag: 0.002,
                plasticity: 0.0, // Super bouncy / frictionless rubber
            },
            QuatState::Two => Self {
                restitution: 0.15,
                friction: 0.6,
                drag: 0.05,
                plasticity: 0.3, // Damped / sticky viscous material
            },
            QuatState::Three => Self {
                restitution: 0.0,
                friction: 0.9,
                drag: 0.15,
                plasticity: 1.0, // Inelastic / dead stop / plastic crushable body
            },
        }
    }

    /// Combines two interacting materials during a collision response
    pub fn combine(mat1: &Self, mat2: &Self) -> Self {
        Self {
            restitution: (mat1.restitution + mat2.restitution) * 0.5,
            friction: (mat1.friction * mat2.friction).sqrt(), // Geometric mean for friction
            drag: (mat1.drag + mat2.drag) * 0.5,
            plasticity: std::cmp::max(mat1.plasticity.to_bits(), mat2.plasticity.to_bits()) as f32, // Simplified max plasticity
        }
    }
}