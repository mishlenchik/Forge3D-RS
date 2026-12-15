//! Coupled scene simulation in authored Z-up metres. Scene transforms,
//! mesh vertices and animation channels enter and leave in engine Y-up.
//! All edits are staged; an invalid frame or exhausted budget leaves the
//! entire source scene unmodified.
mod elastic;
mod estimate;
mod rigid;
mod step;
use crate::{check, topology, CurveSampler, HalfEdgeMesh, KernelDiagnostic, MeshCollider};
use elastic::{surface::SurfaceContacts, Elastic};
pub use estimate::{preflight_scene_motion, preflight_scene_motion_detailed, SimulationEstimate};
use forge_core::{
    AnimationCurveBinding, FloorContactConstraint as Frame, ForgeError, Mat4, Mesh, Part,
    PhysicsSimConfig, Quat, Result, Scene, SceneBody, SceneBodyKind, Vec3,
};
use glam::{DQuat, DVec3};
use rigid::Rigid;
use serde::Serialize;
use std::collections::BTreeSet;
use step::{Solve, Stage, Step};

/// Positions, linear and angular velocities are authored Z-up. The minimum
/// height is measured from the *published* surface vertices, not the COM.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct BodyReport {
    pub part: String,
    pub kind: SceneBodyKind,
    pub center_m: Vec3,
    pub velocity_m_s: Vec3,
    pub angular_velocity_rad_s: Vec3,
    pub minimum_z_m: f32,
    pub max_strain: f32,
    /// Measured deformed volume / rest volume for a soft body.
    pub volume_ratio: Option<f64>,
}

/// Contact counts are constraint visits, not unique pairs or event counts.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct SimulationReport {
    pub steps: u32,
    pub substeps: u32,
    pub body_contacts: usize,
    pub floor_contacts: usize,
    pub proxy_contacts: usize,
    pub minimum_z_m: f32,
    pub max_strain: f32,
    pub bodies: Vec<BodyReport>,
}

fn add_report(spec: &SceneBody, center: DVec3, velocity: DVec3) -> Result<BodyReport> {
    check(
        center.as_vec3().is_finite() && velocity.as_vec3().is_finite(),
        "body pose or velocity overflow",
    )?;
    Ok(BodyReport {
        part: spec.part.clone(),
        kind: spec.kind,
        center_m: center.as_vec3(),
        velocity_m_s: velocity.as_vec3(),
        angular_velocity_rad_s: Vec3::ZERO,
        minimum_z_m: 0.,
        max_strain: 0.,
        volume_ratio: None,
    })
}

fn to_engine(p: DVec3) -> Vec3 {
    Frame::authored_to_engine(p.as_vec3())
}

fn rotation_to_engine(q: DQuat) -> Quat {
    Quat::from_xyzw(q.x as f32, q.z as f32, -q.y as f32, q.w as f32).normalize()
}

struct Budget {
    remaining: usize,
    overrun: usize,
}

impl crate::bvh::WorkMeter for Budget {
    type Error = ForgeError;
    fn charge(&mut self, operations: usize) -> Result<()> {
        self.charge(operations)
    }
}

impl Budget {
    fn new(remaining: usize) -> Self {
        Self {
            remaining,
            overrun: 0,
        }
    }
    fn charge(&mut self, operations: usize) -> Result<()> {
        if operations > self.remaining {
            self.overrun = operations - self.remaining;
            return Err(ForgeError(
                "simulation work budget exceeded; reduce steps or simplify geometry".into(),
            ));
        }
        self.remaining -= operations;
        Ok(())
    }
}

#[derive(Clone, Copy, Default)]
struct Drive([Option<usize>; 6]);

impl Drive {
    fn active(&self) -> bool {
        self.0.iter().any(Option::is_some)
    }

    fn sample(&self, time: f32, curves: &[CurveSampler<'_>]) -> Solve<Option<(DVec3, DQuat)>> {
        if !self.active() {
            return Ok(None);
        }
        let mut values = [0f64; 6];
        for (i, id) in self.0.iter().enumerate() {
            if let Some(j) = id {
                values[i] = f64::from(Stage::Curve(*j).check(curves[*j].sample(time))?);
            }
        }
        let [x, y, z, rx, ry, rz] = values;
        let q = DQuat::from_euler(glam::EulerRot::XYZ, rx, ry, rz);
        Ok(Some((
            DVec3::new(x, -z, y),
            DQuat::from_xyzw(q.x, -q.z, q.y, q.w),
        )))
    }
}

/// Bake only the solver's private proxy. Reverse mirrored faces about their
/// original fan root, so the collision side stays consistent with the source.
fn world_mesh(scene: &Scene, part: &Part) -> Result<Mesh> {
    topology::check_mesh(&part.mesh)?;
    let world = scene.world_matrix(&part.id)?;
    check(
        world.is_finite() && world.inverse().is_finite(),
        "singular simulation transform",
    )?;
    let mut mesh = Mesh {
        positions: part
            .mesh
            .positions
            .iter()
            .map(|&p| world.transform_point3(p))
            .collect(),
        faces: part.mesh.faces.clone(),
        ..Default::default()
    };
    if world.determinant() < 0. {
        for f in &mut mesh.faces {
            f[1..].reverse();
        }
    }
    Ok(mesh)
}

fn check_hierarchy(scene: &Scene, part: &Part, selected: &BTreeSet<&str>) -> Result<()> {
    let world = scene.world_matrix(&part.id)?;
    check(
        world.is_finite() && world.inverse().is_finite(),
        "singular simulation transform",
    )?;
    let mut parent = part.parent.as_deref();
    while let Some(id) = parent {
        check(
            !selected.contains(id),
            "cannot simulate a parent and its descendant or use a moving collider",
        )?;
        parent = scene.part(id).and_then(|p| p.parent.as_deref());
    }
    Ok(())
}

fn measure_floor(part: &mut Part, parent: Mat4, floor: f32, report: &mut BodyReport) -> Result<()> {
    // Conversion back to f32 parent-local TRS can lose a few ULPs. Move
    // the whole part by the rounding residual only, never individual points.
    for _ in 0..3 {
        let world = parent * part.transform.matrix();
        let mut min = f32::INFINITY;
        for &x in &part.mesh.positions {
            let p = world.transform_point3(x);
            check(p.is_finite(), "non-finite simulated vertex")?;
            min = min.min(p.y);
        }
        if min >= floor {
            report.minimum_z_m = min;
            return Ok(());
        }
        let scale = world.w_axis.truncate().abs().max_element().max(1.);
        let tolerance = scale * f32::EPSILON * 8.;
        check(floor - min <= tolerance, "simulated surface crossed floor")?;
        let offset = (floor - min) + scale * f32::EPSILON;
        part.transform.translation += parent.inverse().transform_vector3(Vec3::Y * offset);
        report.center_m.z += offset;
    }
    Err(ForgeError(
        "simulation floor lost precision in parent space".into(),
    ))
}

/// Simulate one-kilogram convex rigid parts. Use [simulate_scene_bodies] for
/// different masses, initial velocities, pinned cloth and volume constraints.
pub fn simulate_scene(
    scene: &mut Scene,
    parts: &[String],
    steps: u32,
    config: &PhysicsSimConfig,
    collider: Option<&str>,
) -> Result<SimulationReport> {
    check(
        (1..=64).contains(&parts.len()),
        "expected 1..=64 simulation parts",
    )?;
    let bodies: Vec<_> = parts.iter().map(SceneBody::rigid).collect();
    simulate_scene_bodies(scene, &bodies, steps, config, collider)
}

/// Simulate a coupled selection. A named static triangle mesh enables swept
/// BVH support contact, independently of the mandatory nonnegative Z floor.
pub fn simulate_scene_bodies(
    scene: &mut Scene,
    bodies: &[SceneBody],
    steps: u32,
    config: &PhysicsSimConfig,
    collider: Option<&str>,
) -> Result<SimulationReport> {
    simulate_scene_motion(scene, bodies, steps, config, collider, &[])
}

/// Sample engine-world translation (m) and rotation (rad) F-curves at each
/// substep. A driven convex solid becomes kinematic; deformables move their
/// pinned vertices only. Rotation is around the body's original center.
/// Fast translating convex pairs use swept SAT; rotating pairs use discrete
/// SAT. Use smaller steps for angular motion. Static proxies sweep support rays.
pub fn simulate_scene_motion(
    scene: &mut Scene,
    bodies: &[SceneBody],
    steps: u32,
    config: &PhysicsSimConfig,
    collider: Option<&str>,
    bindings: &[AnimationCurveBinding],
) -> Result<SimulationReport> {
    simulate_scene_motion_detailed(scene, bodies, steps, config, collider, bindings)
        .map_err(Into::into)
}

/// A single preparation and solve with structured diagnostics. Indices in
/// error pointers always refer to the caller's body and binding order, not
/// the canonical solver order. No changes are published on any failure.
pub fn simulate_scene_motion_detailed(
    scene: &mut Scene,
    bodies: &[SceneBody],
    steps: u32,
    config: &PhysicsSimConfig,
    collider: Option<&str>,
    bindings: &[AnimationCurveBinding],
) -> std::result::Result<SimulationReport, KernelDiagnostic> {
    let mut plan = estimate::prepare(scene, bodies, steps, config, collider, bindings)?;
    let substeps = plan.estimate.substeps;
    let proxy = plan
        .collider
        .map(|i| {
            world_mesh(scene, &scene.parts[i])
                .and_then(|mesh| MeshCollider::from_engine_mesh(&mesh))
        })
        .transpose()
        .map_err(|e| {
            KernelDiagnostic::new(
                "simulation.collider_mesh",
                "/collider",
                e.0,
                "use a finite, nondegenerate world-space collider",
            )
        })?;
    let mut surfaces = SurfaceContacts::new(&plan.elastic).map_err(|e| {
        KernelDiagnostic::new(
            "simulation.surface_index",
            "/bodies",
            e.0,
            "simplify the deformable surfaces",
        )
    })?;
    let mut report = SimulationReport {
        steps,
        substeps,
        minimum_z_m: f32::INFINITY,
        ..Default::default()
    };
    let dt = f64::from(config.timestep_s) / f64::from(config.substeps);
    for k in 1..=substeps {
        let step = Step {
            dt,
            time: (f64::from(k) * dt) as f32,
            config,
            proxy: proxy.as_ref(),
        };
        step.advance(&mut plan, &mut surfaces, &mut report)
            .map_err(|e| e.diagnostic(&plan, bodies, k, u32::from(config.substeps)))?;
    }
    let estimate::Plan {
        ordered,
        rigid,
        elastic,
        ..
    } = plan;
    let mut updates = Vec::with_capacity(bodies.len());
    for (i, selected) in ordered.iter().enumerate() {
        let spec = &bodies[selected.spec];
        let index = selected.part;
        let stage = || -> Result<(Part, BodyReport)> {
            let mut part = scene.parts[index].clone();
            let parent = part
                .parent
                .as_deref()
                .map(|id| scene.world_matrix(id))
                .transpose()?
                .unwrap_or(Mat4::IDENTITY);
            let mut result = if let Some(body) = rigid.iter().find(|body| body.slot == i) {
                body.publish(&mut part, parent, spec)?
            } else {
                let body = elastic
                    .iter()
                    .find(|body| body.slot == i)
                    .ok_or_else(|| ForgeError("missing simulation body".into()))?;
                body.publish(&mut part, parent, spec)?
            };
            measure_floor(&mut part, parent, config.contact.floor_z_m, &mut result)?;
            Ok((part, result))
        };
        let (part, result) = stage().map_err(|e| {
            KernelDiagnostic::new(
                "simulation.publish",
                format!("/bodies/{}/part", selected.spec),
                e.0,
                "check deformation, parent scale and motion per substep",
            )
        })?;
        report.minimum_z_m = report.minimum_z_m.min(result.minimum_z_m);
        report.max_strain = report.max_strain.max(result.max_strain);
        report.bodies.push(result);
        updates.push((index, part));
    }
    for (i, part) in updates {
        scene.parts[i] = part;
    }
    Ok(report)
}
