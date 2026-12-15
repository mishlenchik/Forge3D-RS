//! Authoring and simulation space: right-handed Z up, metres, seconds.
//! Use FloorContactConstraint::{engine_to_authored,authored_to_engine} at boundaries.
use super::unit;
use crate::{ForgeError, KernelDiagnostic, Result, Vec3};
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
        self.validate_detailed().map_err(|e| ForgeError(e.message))
    }

    /// Report a JSON Pointer relative to this config, with ranges in the
    /// same units as the original request. No allocation on a valid config.
    pub fn validate_detailed(&self) -> std::result::Result<(), KernelDiagnostic> {
        const TIMING: &str = "invalid physics timing or gravity";
        const SPRING: &str = "invalid spring parameters";
        const FLOOR: &str = "invalid floor or contact parameters";
        let s = self.spring;
        let c = self.contact;
        for (ok, path, section, hint) in [
            (
                (1e-6..=0.1).contains(&self.timestep_s),
                "/timestep_s",
                TIMING,
                "use 0.000001..=0.1 seconds per step",
            ),
            (
                (1..=64).contains(&self.substeps),
                "/substeps",
                TIMING,
                "use 1..=64 substeps per step",
            ),
            (
                (1..=64).contains(&self.iterations),
                "/iterations",
                TIMING,
                "use 1..=64 iterations per substep",
            ),
            (
                self.gravity_m_s2.is_finite() && self.gravity_m_s2.abs().max_element() <= 1e4,
                "/gravity_m_s2",
                TIMING,
                "use finite Z-up gravity components within ±10000 m/s²",
            ),
            (
                (1e-6..=1e5).contains(&s.mass_kg),
                "/spring/mass_kg",
                SPRING,
                "use 0.000001..=100000 kg",
            ),
            (
                (1e-6..=1e7).contains(&s.stiffness_n_m),
                "/spring/stiffness_n_m",
                SPRING,
                "use 0.000001..=10000000 N/m",
            ),
            (
                (0.0..=1e7).contains(&s.bend_stiffness_n_m),
                "/spring/bend_stiffness_n_m",
                SPRING,
                "use 0..=10000000 N/m",
            ),
            (
                (0.0..=1e5).contains(&s.damping_ns_m),
                "/spring/damping_ns_m",
                SPRING,
                "use 0..=100000 N·s/m",
            ),
            (
                (0.0..=10.).contains(&s.thickness_m),
                "/spring/thickness_m",
                SPRING,
                "use 0..=10 metres",
            ),
            (
                (0.0..=1e6).contains(&c.floor_z_m),
                "/contact/floor_z_m",
                FLOOR,
                "set the authored Z floor within 0..=1000000 metres",
            ),
            (
                unit(c.friction),
                "/contact/friction",
                FLOOR,
                "use a friction coefficient within 0..=1",
            ),
            (
                unit(c.restitution),
                "/contact/restitution",
                FLOOR,
                "use a restitution coefficient within 0..=1",
            ),
        ] {
            if !ok {
                return Err(KernelDiagnostic::new(
                    "simulation.config",
                    path,
                    section,
                    hint,
                ));
            }
        }
        Ok(())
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
        self.validate_detailed(vertex_count)
            .map_err(|e| ForgeError(e.message))
    }

    /// Point to the first invalid body field or exact pin array index.
    pub fn validate_detailed(
        &self,
        vertex_count: usize,
    ) -> std::result::Result<(), KernelDiagnostic> {
        const BODY: &str = "invalid scene body name, mass, velocity or vertex count";
        const PINS: &str = "expected distinct, in-range pins on a deformable body";
        let issue = |field: &str, message, hint: &str| {
            KernelDiagnostic::new("simulation.body", field, message, hint)
        };
        if self.part.trim().is_empty()
            || self.part.len() > 256
            || self.part.chars().any(char::is_control)
            || vertex_count == 0
        {
            return Err(issue(
                "/part",
                BODY,
                "select a named part with nonempty geometry",
            ));
        }
        if !(1e-6..=1e5).contains(&self.mass_kg) {
            return Err(issue(
                "/mass_kg",
                BODY,
                "use a whole-body mass in 0.000001..=100000 kg",
            ));
        }
        if !self.velocity_m_s.is_finite() || self.velocity_m_s.abs().max_element() > 1e4 {
            return Err(issue(
                "/velocity_m_s",
                BODY,
                "use finite Z-up velocity components within ±10000 m/s",
            ));
        }
        if self.kind == SceneBodyKind::Rigid && !self.pinned_vertices.is_empty() {
            return Err(issue(
                "/pinned_vertices",
                PINS,
                "only cloth and soft bodies can pin vertices",
            ));
        }
        let limit = vertex_count.min(65_536);
        if self.pinned_vertices.len() > limit {
            return Err(issue(
                "/pinned_vertices",
                PINS,
                "reduce the number of selected pins",
            )
            .budget(self.pinned_vertices.len() as u64, limit as u64));
        }
        let mut seen = std::collections::BTreeSet::new();
        for (i, &pin) in self.pinned_vertices.iter().enumerate() {
            if pin as usize >= vertex_count {
                return Err(issue(
                    &format!("/pinned_vertices/{i}"),
                    PINS,
                    &format!(
                        "use a render vertex index from 0 through {}",
                        vertex_count - 1
                    ),
                ));
            }
            if !seen.insert(pin) {
                return Err(issue(
                    &format!("/pinned_vertices/{i}"),
                    PINS,
                    "remove this repeated pin",
                ));
            }
        }
        Ok(())
    }
}
