//! Authoring and simulation space: right-handed Z up, metres, seconds.
//! Use FloorContactConstraint::{engine_to_authored,authored_to_engine} at boundaries.
use super::{check, unit};
use crate::{Result, Vec3};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SpringMassConfig {
    pub mass_kg: f32,
    pub stiffness_n_m: f32,
    pub damping_ns_m: f32,
    pub bend_stiffness_n_m: f32,
    pub thickness_m: f32,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RigidContactConfig {
    /// Surface, not center, must lie on or above the ground.
    pub floor_z_m: f32,
    pub friction: f32,
    pub restitution: f32,
    /// When true, require a mesh proxy from the caller in addition to the floor.
    pub use_mesh_proxy: bool,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PhysicsSimConfig {
    pub timestep_s: f32,
    pub substeps: u16,
    pub iterations: u16,
    pub gravity_m_s2: Vec3,
    pub spring: SpringMassConfig,
    pub contact: RigidContactConfig,
}
impl Default for SpringMassConfig {
    fn default() -> Self {
        Self {
            mass_kg: 0.025,
            stiffness_n_m: 180.,
            damping_ns_m: 0.6,
            bend_stiffness_n_m: 8.,
            thickness_m: 0.002,
        }
    }
}

impl Default for RigidContactConfig {
    fn default() -> Self {
        Self {
            floor_z_m: 0.,
            friction: 0.45,
            restitution: 0.05,
            use_mesh_proxy: false,
        }
    }
}

impl Default for PhysicsSimConfig {
    fn default() -> Self {
        Self {
            timestep_s: 1.0 / 60.0,
            substeps: 4,
            iterations: 6,
            gravity_m_s2: Vec3::new(0., 0., -9.81),
            spring: SpringMassConfig::default(),
            contact: RigidContactConfig::default(),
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

/// The kinematic frame is authored Z-up in SI units. Cloth uses welded
/// surface springs. Soft bodies additionally preserve closed volume.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SceneBodyKind {
    #[default]
    Rigid,
    Cloth,
    SoftBody,
}

fn one_kg() -> f32 {
    1.
}

/// Declarative selection of a scene part. The mass is for the whole body;
/// pinned indices refer to the original render vertices, before seam welding.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SceneBody {
    pub part: String,
    #[serde(default)]
    pub kind: SceneBodyKind,
    #[serde(default = "one_kg")]
    pub mass_kg: f32,
    #[serde(default)]
    pub pinned_vertices: Vec<u32>,
    /// Initial velocity in authored Z-up metres per second.
    #[serde(default)]
    pub velocity_m_s: Vec3,
}

impl SceneBody {
    pub fn rigid(part: impl Into<String>) -> Self {
        Self {
            part: part.into(),
            kind: SceneBodyKind::Rigid,
            mass_kg: one_kg(),
            pinned_vertices: vec![],
            velocity_m_s: Vec3::ZERO,
        }
    }

    /// Topology-specific checks (including welded pins) happen in the solver.
    pub fn validate(&self, vertex_count: usize) -> Result<()> {
        check(
            !self.part.trim().is_empty()
                && self.part.len() <= 256
                && !self.part.chars().any(char::is_control)
                && (1e-6..=1e5).contains(&self.mass_kg)
                && self.velocity_m_s.is_finite()
                && self.velocity_m_s.abs().max_element() <= 1e4
                && vertex_count > 0,
            "invalid scene body name, mass, velocity or vertex count",
        )?;
        let mut seen = std::collections::BTreeSet::new();
        check(
            (self.kind != SceneBodyKind::Rigid || self.pinned_vertices.is_empty())
                && self.pinned_vertices.len() <= vertex_count.min(65_536)
                && self
                    .pinned_vertices
                    .iter()
                    .all(|&i| (i as usize) < vertex_count && seen.insert(i)),
            "expected distinct, in-range pins on a deformable body",
        )
    }
}
