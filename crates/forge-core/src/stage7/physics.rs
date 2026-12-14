//! Authoring and simulation space: right-handed Z up, metres, seconds.
//! Use FloorContactConstraint::{engine_to_authored,authored_to_engine} at boundaries.
use super::{check, unit};
use crate::{Result, Vec3};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SpringMassConfig {
    pub mass_kg: f32,
    pub stiffness_n_m: f32,
    pub damping_ns_m: f32,
    pub bend_stiffness_n_m: f32,
    pub thickness_m: f32,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RigidContactConfig {
    /// Surface, not center, must lie on or above the ground.
    pub floor_z_m: f32,
    pub friction: f32,
    pub restitution: f32,
    /// When true, require a mesh proxy from the caller in addition to the floor.
    pub use_mesh_proxy: bool,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PhysicsSimConfig {
    pub timestep_s: f32,
    pub substeps: u16,
    pub iterations: u16,
    pub gravity_m_s2: Vec3,
    pub spring: SpringMassConfig,
    pub contact: RigidContactConfig,
}
impl Default for PhysicsSimConfig {
    fn default() -> Self {
        Self {
            timestep_s: 1.0 / 60.0,
            substeps: 4,
            iterations: 6,
            gravity_m_s2: Vec3::new(0., 0., -9.81),
            spring: SpringMassConfig {
                mass_kg: 0.025,
                stiffness_n_m: 180.,
                damping_ns_m: 0.6,
                bend_stiffness_n_m: 8.,
                thickness_m: 0.002,
            },
            contact: RigidContactConfig {
                floor_z_m: 0.,
                friction: 0.45,
                restitution: 0.05,
                use_mesh_proxy: false,
            },
        }
    }
}
impl PhysicsSimConfig {
    pub fn validate(&self) -> Result<()> {
        let s = self.spring;
        let c = self.contact;
        check(
            (1e-6..=0.1).contains(&self.timestep_s)
                && (1..=64).contains(&self.substeps)
                && (1..=64).contains(&self.iterations)
                && self.gravity_m_s2.abs().max_element() <= 1e4
                && self.gravity_m_s2.is_finite(),
            "invalid physics timing or gravity",
        )?;
        check(
            (1e-6..=1e5).contains(&s.mass_kg)
                && (1e-6..=1e7).contains(&s.stiffness_n_m)
                && (0.0..=1e7).contains(&s.bend_stiffness_n_m)
                && (0.0..=1e5).contains(&s.damping_ns_m)
                && (0.0..=10.0).contains(&s.thickness_m),
            "invalid spring parameters",
        )?;
        check(
            (0.0..=1e6).contains(&c.floor_z_m) && unit(c.friction) && unit(c.restitution),
            "invalid floor or contact parameters",
        )
    }
}
