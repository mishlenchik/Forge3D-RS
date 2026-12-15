//! Coupled scene simulation in authored Z-up metres. Scene transforms,
//! mesh vertices and animation channels enter and leave in engine Y-up.
//! All edits are staged; an invalid frame or exhausted budget leaves the
//! entire source scene unmodified.
mod bvh;
mod elastic;
mod rigid;
use crate::{check, evaluate_fcurve, topology, HalfEdgeMesh, MeshCollider};
use elastic::{surface::SurfaceContacts, Elastic};
use forge_core::{
    AnimationCurveBinding, AnimationCurveChannel, FloorContactConstraint as Frame, ForgeError,
    Mat4, Mesh, Part, PhysicsSimConfig, Quat, Result, Scene, SceneBody, SceneBodyKind, Vec3,
};
use glam::{DQuat, DVec3};
use rigid::Rigid;
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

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

struct Budget(usize);

impl Budget {
    fn charge(&mut self, operations: usize) -> Result<()> {
        self.0 = self.0.checked_sub(operations).ok_or_else(|| {
            ForgeError("simulation work budget exceeded; reduce steps or simplify geometry".into())
        })?;
        Ok(())
    }
}

#[derive(Clone, Copy, Default)]
struct Drive([Option<usize>; 6]);

impl Drive {
    fn active(&self) -> bool {
        self.0.iter().any(Option::is_some)
    }

    fn bind(&mut self, index: usize, binding: &AnimationCurveBinding) -> Result<()> {
        let channel = match binding.channel {
            AnimationCurveChannel::Translation { axis } => axis.vector().max_position(),
            AnimationCurveChannel::Rotation { axis } => axis.vector().max_position() + 3,
            AnimationCurveChannel::Scale { .. } => {
                return Err(ForgeError(
                    "simulation drives cannot change rest scale".into(),
                ))
            }
        };
        check(
            self.0[channel].replace(index).is_none(),
            "duplicate simulation drive channel",
        )?;
        check(
            (1..=4096).contains(&binding.curve.keys.len()) && binding.curve.modifiers.len() <= 64,
            "simulation curve budget exceeded",
        )?;
        binding.curve.validate()
    }

    fn sample(
        &self,
        time: f32,
        bindings: &[AnimationCurveBinding],
    ) -> Result<Option<(DVec3, DQuat)>> {
        if !self.active() {
            return Ok(None);
        }
        let mut values = [0f64; 6];
        for (i, id) in self.0.iter().enumerate() {
            if let Some(j) = id {
                values[i] = f64::from(evaluate_fcurve(&bindings[*j].curve, time)?);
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
    let mut mesh = part.mesh.clone();
    for p in &mut mesh.positions {
        *p = world.transform_point3(*p);
    }
    if world.determinant() < 0. {
        for f in &mut mesh.faces {
            f[1..].reverse();
        }
    }
    mesh.normals.clear();
    mesh.uvs.clear();
    Ok(mesh)
}

fn check_hierarchy(scene: &Scene, part: &Part, selected: &BTreeSet<&str>) -> Result<()> {
    scene.world_matrix(&part.id)?;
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
    config.validate()?;
    check(
        (1..=64).contains(&bodies.len()) && (1..=4096).contains(&steps) && bindings.len() <= 384,
        "expected 1..=64 bodies, 1..=4096 steps and at most 384 drives",
    )?;
    check(
        !config.contact.use_mesh_proxy || collider.is_some(),
        "missing required mesh collider",
    )?;
    let scene_index: BTreeMap<_, _> = scene
        .parts
        .iter()
        .enumerate()
        .map(|(i, p)| (p.id.as_str(), i))
        .collect();
    check(
        scene_index.len() == scene.parts.len(),
        "duplicate scene part identifier",
    )?;
    let selected: BTreeSet<_> = bodies.iter().map(|b| b.part.as_str()).collect();
    check(selected.len() == bodies.len(), "duplicate simulation part")?;
    let part_index = |name: &str| {
        scene_index
            .get(name)
            .copied()
            .ok_or_else(|| ForgeError(format!("unknown simulation part {name}")))
    };
    let substeps = steps * u32::from(config.substeps);
    let passes = (substeps as usize).saturating_mul(usize::from(config.iterations));
    let mut budget = Budget(250_000_000);
    budget.charge(passes.saturating_mul(bodies.len() * bodies.len()))?;
    let mut drives = BTreeMap::<&str, Drive>::new();
    for (i, b) in bindings.iter().enumerate() {
        check(
            selected.contains(b.target.as_str()),
            "drive must reference a selected body",
        )?;
        drives.entry(&b.target).or_default().bind(i, b)?;
        budget.charge(
            (substeps as usize).saturating_mul(b.curve.keys.len() + b.curve.modifiers.len()),
        )?;
    }
    let proxy = if let Some(id) = collider {
        check(
            !selected.contains(id),
            "collider cannot also be a simulated part",
        )?;
        let part = &scene.parts[part_index(id)?];
        check_hierarchy(scene, part, &selected)?;
        Some(MeshCollider::from_engine_mesh(&world_mesh(scene, part)?)?)
    } else {
        None
    };
    let mut ordered: Vec<_> = bodies.iter().collect();
    ordered.sort_unstable_by_key(|b| &b.part);
    let mut rigid = vec![];
    let mut elastic = vec![];
    let mut count = 0;
    for (slot, &spec) in ordered.iter().enumerate() {
        let part = &scene.parts[part_index(&spec.part)?];
        let n = part.mesh.positions.len();
        spec.validate(n)?;
        check(
            n <= 65_536
                && part.mesh.faces.len() <= 131_072
                && part.mesh.triangle_count() <= 131_072,
            "body mesh exceeds particle budget",
        )?;
        count += n;
        check(count <= 131_072, "simulation vertex budget exceeded")?;
        budget.charge(passes.saturating_mul(n + part.mesh.faces.len()))?;
        check_hierarchy(scene, part, &selected)?;
        let mut mesh = world_mesh(scene, part)?;
        for p in &mut mesh.positions {
            *p = Frame::engine_to_authored(*p);
        }
        let top = HalfEdgeMesh::new(&mesh)?;
        let driver = drives.get(spec.part.as_str()).copied().unwrap_or_default();
        if spec.kind == SceneBodyKind::Rigid {
            rigid.push(Rigid::new(slot, spec, &top, driver)?);
        } else {
            elastic.push(Elastic::new(slot, spec, top, driver, config)?);
        }
    }
    let mut surfaces = SurfaceContacts::new(&elastic)?;
    let mut report = SimulationReport {
        steps,
        substeps,
        minimum_z_m: f32::INFINITY,
        ..Default::default()
    };
    let dt = f64::from(config.timestep_s) / f64::from(config.substeps);
    for k in 1..=substeps {
        let time = (f64::from(k) * dt) as f32;
        for body in &mut rigid {
            body.predict(
                dt,
                config.gravity_m_s2.as_dvec3(),
                body.driver.sample(time, bindings)?,
            );
        }
        for body in &mut elastic {
            body.predict(dt, config, body.driver.sample(time, bindings)?);
        }
        surfaces.detect(&elastic, &mut budget)?;
        Rigid::sweep_pairs(
            &mut rigid,
            dt,
            config,
            proxy.as_ref(),
            &mut budget,
            &mut report,
        )?;
        Rigid::settle_columns(&mut rigid, config, proxy.as_ref(), &mut budget, &mut report)?;
        for _ in 0..config.iterations {
            for body in &mut elastic {
                body.project(dt, config)?;
            }
            surfaces.project(&mut elastic, &mut budget, &mut report)?;
            for i in 0..rigid.len() {
                let (previous, b) = rigid.split_at_mut(i);
                for a in previous {
                    if a.collide(&mut b[0], config, &mut budget)? {
                        report.body_contacts += 1;
                    }
                }
            }
            for i in 0..elastic.len() {
                let (previous, b) = elastic.split_at_mut(i);
                for a in previous {
                    a.couple(&mut b[0], &mut budget, &mut report)?;
                }
                for other in &mut rigid {
                    b[0].rigid(other, dt, &mut budget, &mut report)?;
                }
                b[0].environment(config, proxy.as_ref(), &mut report)?;
            }
            for body in &mut rigid {
                body.environment(config, proxy.as_ref(), &mut report)?;
            }
        }
        for body in &mut rigid {
            body.finish(f64::from(config.contact.floor_z_m))?;
        }
        for body in &mut elastic {
            body.finish(dt, config)?;
        }
    }
    let mut updates = Vec::with_capacity(bodies.len());
    for (i, &spec) in ordered.iter().enumerate() {
        let index = part_index(&spec.part)?;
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
