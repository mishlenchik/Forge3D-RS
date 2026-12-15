//! Stage a complete request before constructing the static collision BVH or
//! stepping time. Preflight and execution deliberately share validation, body
//! preparation and accounting so their acceptance criteria cannot drift.
use super::{
    check_hierarchy, to_authored, world_mesh, Budget, Drive, Elastic, Frame, HalfEdgeMesh,
    Placement, Rigid, SolverFrame,
};
use crate::{preflight::Forecast, sculpt::TriangleSoup, CurveSampler, KernelDiagnostic};
use forge_core::{
    AnimationCurveBinding, AnimationCurveChannel, KernelSuggestion, PhysicsSimConfig, Result,
    Scene, SceneBody, SceneBodyKind, Vec3,
};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

const WORK: u64 = 250_000_000;
const MAX_STEPS: u32 = 4096;
const MAX_BODIES: usize = 64;
const BODY_VERTICES: usize = 65_536;
const BODY_FACES: usize = 131_072;
const TOTAL_VERTICES: usize = 131_072;
pub(super) const SURFACE_TRIANGLES: usize = 262_144;
pub(super) const RIGID_FACES: usize = 4096;
pub(super) const RIGID_VERTICES: usize = 2048;

/// Fixed lower bound on solver budget, not a CPU time or memory estimate.
/// `max_steps_before_contacts` is an optimistic ceiling: impacts, dynamic
/// BVH traversal and constraint contacts can consume further budget.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct SimulationEstimate {
    pub body_count: usize,
    pub rigid_count: usize,
    pub cloth_count: usize,
    pub soft_body_count: usize,
    pub driven_count: usize,
    pub steps: u32,
    pub substeps: u32,
    pub solver_passes: u64,
    pub render_vertices: usize,
    pub welded_vertices: usize,
    pub pinned_particles: usize,
    pub triangles: usize,
    pub minimum_work_units: u64,
    pub work_limit: u64,
    pub max_steps_before_contacts: u32,
}

/// Validate and estimate a coupled simulation. No time integration, curve
/// sampling, contact solving, proxy BVH construction or scene edits.
pub fn preflight_scene_motion(
    scene: &Scene,
    bodies: &[SceneBody],
    steps: u32,
    config: &PhysicsSimConfig,
    collider: Option<&str>,
    bindings: &[AnimationCurveBinding],
) -> Result<SimulationEstimate> {
    preflight_scene_motion_detailed(scene, bodies, steps, config, collider, bindings)
        .map_err(Into::into)
}

/// As [preflight_scene_motion] with stable machine-readable diagnostics.
/// Pointers use caller order in `bodies`, even though the solver processes
/// bodies in canonical identifier order.
pub fn preflight_scene_motion_detailed(
    scene: &Scene,
    bodies: &[SceneBody],
    steps: u32,
    config: &PhysicsSimConfig,
    collider: Option<&str>,
    bindings: &[AnimationCurveBinding],
) -> std::result::Result<SimulationEstimate, KernelDiagnostic> {
    prepare(scene, bodies, steps, config, collider, bindings).map(|p| p.estimate)
}

#[derive(Clone, Copy)]
pub(super) struct Selection {
    pub spec: usize,
    pub part: usize,
}

pub(super) struct Plan<'a> {
    pub curves: Vec<CurveSampler<'a>>,
    pub estimate: SimulationEstimate,
    pub ordered: Vec<Selection>,
    pub placements: Vec<Placement>,
    pub frame: SolverFrame,
    pub collider: Option<TriangleSoup>,
    pub rigid: Vec<Rigid>,
    pub elastic: Vec<Elastic>,
    pub budget: Budget,
}

fn limit(n: usize, max: usize, code: &'static str, path: &str, hint: &str) -> Forecast<()> {
    if n > max {
        return Err(
            KernelDiagnostic::new(code, path, "simulation input exceeds limit", hint)
                .budget(n as u64, max as u64),
        );
    }
    Ok(())
}

fn bind<'a>(
    driver: &mut Drive,
    i: usize,
    b: &'a AnimationCurveBinding,
) -> Forecast<CurveSampler<'a>> {
    let channel = match b.channel {
        AnimationCurveChannel::Translation { axis } => axis.vector().max_position(),
        AnimationCurveChannel::Rotation { axis } => axis.vector().max_position() + 3,
        AnimationCurveChannel::Scale { .. } => {
            return Err(KernelDiagnostic::new(
                "simulation.scale_drive",
                format!("/bindings/{i}/channel"),
                "simulation drives cannot change rest scale",
                "drive world translation in metres or rotation in radians",
            ))
        }
    };
    if driver.0[channel].replace(i).is_some() {
        return Err(KernelDiagnostic::new(
            "simulation.duplicate_drive",
            format!("/bindings/{i}/channel"),
            "duplicate simulation drive channel",
            "provide one curve per target, channel and axis",
        ));
    }
    let curve = format!("/bindings/{i}/curve");
    limit(
        b.curve.keys.len(),
        4096,
        "simulation.curve_keys",
        &format!("{curve}/keys"),
        "reduce the key count",
    )?;
    limit(
        b.curve.modifiers.len(),
        64,
        "simulation.curve_modifiers",
        &format!("{curve}/modifiers"),
        "reduce the number of curve modifiers",
    )?;
    CurveSampler::checked(&b.curve).map_err(|mut e| {
        e.code = "simulation.invalid_curve";
        e.under(&curve)
    })
}

fn body_parameters(i: usize, b: &SceneBody, n: usize, driven: bool) -> Forecast<()> {
    b.validate_detailed(n)
        .map_err(|e| e.under(&format!("/bodies/{i}")))?;
    if driven && b.kind == SceneBodyKind::Rigid && b.velocity_m_s != Vec3::ZERO {
        return Err(KernelDiagnostic::new(
            "simulation.drive_velocity",
            format!("/bodies/{i}/velocity_m_s"),
            "driven rigid bodies cannot specify initial velocity",
            "remove the initial velocity or the animation drive",
        ));
    }
    if driven && b.kind != SceneBodyKind::Rigid && b.pinned_vertices.is_empty() {
        return Err(KernelDiagnostic::new(
            "simulation.missing_pins",
            format!("/bodies/{i}/pinned_vertices"),
            "driven cloth or soft bodies require pins",
            "select at least one original render vertex to animate",
        ));
    }
    Ok(())
}

fn check_work(per_step: u64, steps: u32) -> Forecast<u32> {
    let maximum = (WORK / per_step).min(u64::from(MAX_STEPS)) as u32;
    if steps > maximum {
        // The upper step count assumes no dynamic contact costs. A first
        // trial uses at most half the fixed budget (or one indivisible step).
        let trial = (maximum / 2).max(1);
        let hint = if maximum > 0 {
            format!("at most {maximum} steps before contacts; try {trial} and recheck dynamic work")
        } else {
            "even one step exceeds the budget; reduce bodies, mesh density, iterations or substeps"
                .into()
        };
        let issue = KernelDiagnostic::new(
            "simulation.work_limit",
            "/steps",
            "simulation work budget exceeded",
            hint,
        )
        .budget(per_step * u64::from(steps), WORK);
        return Err(if maximum == 0 {
            issue
        } else {
            issue.suggest("/steps", KernelSuggestion::Integer(u64::from(trial)))
        });
    }
    Ok(maximum)
}

pub(super) fn prepare<'a>(
    scene: &Scene,
    bodies: &[SceneBody],
    steps: u32,
    config: &PhysicsSimConfig,
    collider: Option<&str>,
    bindings: &'a [AnimationCurveBinding],
) -> Forecast<Plan<'a>> {
    config.validate_detailed().map_err(|e| e.under("/config"))?;
    if bodies.is_empty() || steps == 0 {
        return Err(KernelDiagnostic::new(
            "simulation.empty",
            if bodies.is_empty() {
                "/bodies"
            } else {
                "/steps"
            },
            "expected at least one body and one step",
            "select 1..=64 bodies and request 1..=4096 steps",
        ));
    }
    limit(
        bodies.len(),
        MAX_BODIES,
        "simulation.body_count",
        "/bodies",
        "select at most 64 bodies",
    )?;
    limit(
        steps as usize,
        MAX_STEPS as usize,
        "simulation.steps",
        "/steps",
        "request at most 4096 steps; recheck the fixed and dynamic work budgets",
    )
    .map_err(|e| e.suggest("/steps", KernelSuggestion::Integer(u64::from(MAX_STEPS))))?;
    limit(
        bindings.len(),
        MAX_BODIES * 6,
        "simulation.binding_count",
        "/bindings",
        "use at most six channels per body",
    )?;
    if config.contact.use_mesh_proxy && collider.is_none() {
        return Err(KernelDiagnostic::new(
            "simulation.missing_collider",
            "/collider",
            "missing required mesh collider",
            "name a static mesh part or disable use_mesh_proxy",
        ));
    }
    let mut index = BTreeMap::new();
    for (i, p) in scene.parts.iter().enumerate() {
        if index.insert(p.id.as_str(), i).is_some() {
            return Err(KernelDiagnostic::new(
                "simulation.duplicate_scene_id",
                "",
                "duplicate scene part identifier",
                "assign unique IDs to all scene parts",
            ));
        }
    }
    let find = |id: &str, path: &str| {
        index.get(id).copied().ok_or_else(|| {
            KernelDiagnostic::new(
                "simulation.unknown_part",
                path,
                format!(
                    "unknown simulation part {}",
                    id.chars().take(80).collect::<String>()
                ),
                "use an existing part ID from the current scene",
            )
        })
    };
    let mut selected = BTreeSet::new();
    let mut ordered = Vec::with_capacity(bodies.len());
    for (i, b) in bodies.iter().enumerate() {
        let path = format!("/bodies/{i}/part");
        if !selected.insert(b.part.as_str()) {
            return Err(KernelDiagnostic::new(
                "simulation.duplicate_part",
                path,
                "duplicate simulation part",
                "include each selected part exactly once",
            ));
        }
        ordered.push(Selection {
            spec: i,
            part: find(&b.part, &path)?,
        });
    }
    ordered.sort_unstable_by_key(|s| &bodies[s.spec].part);
    let mut worlds = crate::spatial::Worlds::new(scene);
    let mut hierarchy =
        |i: usize, path: &str| {
            check_hierarchy(scene, &scene.parts[i], &selected, &mut worlds).map_err(|e| {
                KernelDiagnostic::new("simulation.hierarchy",path,e.0,
            "use a valid parent chain; do not simulate a parent and its descendant together")
            })
        };
    let collider = if let Some(id) = collider {
        if selected.contains(id) {
            return Err(KernelDiagnostic::new(
                "simulation.moving_collider",
                "/collider",
                "collider cannot also be a simulated part",
                "choose a stationary part outside the simulated selection",
            ));
        }
        let i = find(id, "/collider")?;
        Some((i, hierarchy(i, "/collider")?))
    } else {
        None
    };
    let mut drives = BTreeMap::<&str, Drive>::new();
    let mut curves = Vec::with_capacity(bindings.len());
    let mut curve_work = 0u64;
    for (i, b) in bindings.iter().enumerate() {
        if !selected.contains(b.target.as_str()) {
            return Err(KernelDiagnostic::new(
                "simulation.drive_target",
                format!("/bindings/{i}/target"),
                "drive must reference a selected body",
                "use a part ID from the current simulation selection",
            ));
        }
        let prepared = bind(drives.entry(b.target.as_str()).or_default(), i, b)?;
        curve_work += prepared.lookup_work();
        curves.push(prepared);
    }

    // Check every request and the base work quota before constructing any
    // half-edge structure, rigid shape, spring network or triangle index.
    let substeps = steps * u32::from(config.substeps);
    let mut estimate = SimulationEstimate {
        body_count: bodies.len(),
        rigid_count: 0,
        cloth_count: 0,
        soft_body_count: 0,
        driven_count: drives.len(),
        steps,
        substeps,
        solver_passes: u64::from(substeps) * u64::from(config.iterations),
        render_vertices: 0,
        welded_vertices: 0,
        pinned_particles: 0,
        triangles: 0,
        minimum_work_units: 0,
        work_limit: WORK,
        max_steps_before_contacts: 0,
    };
    let mut per_pass = (bodies.len() * bodies.len()) as u64;
    let mut surfaces = 0;
    let mut placements = Vec::with_capacity(ordered.len());
    let contact = config.spring.thickness_m > 0.;
    for &Selection { spec: i, part: j } in &ordered {
        let spec = &bodies[i];
        let m = &scene.parts[j].mesh;
        let n = m.positions.len();
        let path = format!("/bodies/{i}/part");
        body_parameters(i, spec, n, drives.contains_key(spec.part.as_str()))?;
        limit(
            n,
            BODY_VERTICES,
            "simulation.body_vertices",
            &path,
            "simplify this body or use a lower-resolution proxy",
        )?;
        limit(
            m.faces.len(),
            BODY_FACES,
            "simulation.body_faces",
            &path,
            "reduce polygon count",
        )?;
        let triangles = m.triangle_count();
        limit(
            triangles,
            BODY_FACES,
            "simulation.body_triangles",
            &path,
            "reduce triangulated face count",
        )?;
        estimate.triangles += triangles;
        estimate.render_vertices += n;
        limit(
            estimate.render_vertices,
            TOTAL_VERTICES,
            "simulation.total_vertices",
            "/bodies",
            "simplify or select fewer bodies",
        )?;
        placements.push(hierarchy(j, &path)?);
        match spec.kind {
            SceneBodyKind::Rigid => {
                limit(
                    m.faces.len(),
                    RIGID_FACES,
                    "simulation.rigid_faces",
                    &path,
                    "supply a simpler closed convex proxy",
                )?;
                estimate.rigid_count += 1;
            }
            SceneBodyKind::Cloth => estimate.cloth_count += 1,
            SceneBodyKind::SoftBody => estimate.soft_body_count += 1,
        }
        if contact && spec.kind != SceneBodyKind::Rigid {
            surfaces += triangles;
            limit(
                surfaces,
                SURFACE_TRIANGLES,
                "simulation.surface_limit",
                "/bodies",
                "simplify the deformable meshes before simulating contact",
            )?;
        }
        per_pass += (n + m.faces.len()) as u64;
    }
    let per_step = |per_pass: u64, extra: u64| {
        u64::from(config.substeps) * (curve_work + extra + per_pass * u64::from(config.iterations))
    };
    let base = per_step(per_pass, 0);
    check_work(base, steps)?;

    let frame = SolverFrame::new(placements[0]);
    let mut rigid = vec![];
    let mut elastic = vec![];
    let mut particle_count = 0u64;
    for (slot, &Selection { spec: i, part: j }) in ordered.iter().enumerate() {
        let spec = &bodies[i];
        let path = format!("/bodies/{i}/part");
        // Do not bake a world translation into f32 proxy vertices.
        // A rotated 1 mm box at kilometre offsets would no longer be
        // planar, and distinct UV-seam positions could collapse together.
        let mut basis = frame.relative(placements[slot].world);
        let position = to_authored(basis.w_axis.truncate());
        basis.w_axis = glam::DVec4::W;
        let mut mesh = world_mesh(&scene.parts[j], basis).map_err(|e| {
            KernelDiagnostic::new(
                "simulation.mesh",
                &path,
                e.0,
                "use finite geometry and an invertible world transform",
            )
        })?;
        for p in &mut mesh.positions {
            *p = Frame::engine_to_authored(*p);
        }
        let top = HalfEdgeMesh::new(&mesh).map_err(|e| {
            KernelDiagnostic::new(
                "simulation.topology",
                &path,
                e.0,
                "repair repeated vertices, winding and non-manifold edges before simulating",
            )
        })?;
        let n = top.mesh.positions.len();
        estimate.welded_vertices += n;
        if collider.is_some() {
            // Every solver pass probes the static BVH once or more per
            // support vertex or particle. The traversal charges this root
            // dynamically; do not also reserve it in the fixed base.
            per_pass += n as u64;
        }
        let driver = drives.get(spec.part.as_str()).copied().unwrap_or_default();
        if spec.kind == SceneBodyKind::Rigid {
            limit(
                n,
                RIGID_VERTICES,
                "simulation.rigid_vertices",
                &path,
                "supply a simpler convex proxy",
            )?;
            let body = Rigid::new(slot, spec, &top, driver, position).map_err(|e| {
                KernelDiagnostic::new(
                    "simulation.rigid_shape",
                    &path,
                    e.0,
                    "supply a closed convex shell with outward winding",
                )
            })?;
            rigid.push(body);
        } else {
            let pins = spec
                .pinned_vertices
                .iter()
                .map(|&v| top.source_vertices[v as usize])
                .collect::<BTreeSet<_>>()
                .len();
            if pins == n {
                return Err(KernelDiagnostic::new(
                    "simulation.all_pinned",
                    format!("/bodies/{i}/pinned_vertices"),
                    "deformable body must have a free particle",
                    "leave one welded position free; UV and normal seams share particles",
                ));
            }
            estimate.pinned_particles += pins;
            let body = Elastic::new(slot, spec, top, driver, config, position).map_err(|e| {
                KernelDiagnostic::new(
                    "simulation.deformable_shape",
                    &path,
                    e.0,
                    "use a manifold cloth panel or an outward closed soft-body shell",
                )
            })?;
            // Mirror the solver's fixed visits. The cell walk inserts the
            // later body into the grid and probes 27 cells per earlier point.
            per_pass += estimate.rigid_count as u64 * n as u64;
            if contact {
                per_pass += 27 * particle_count + elastic.len() as u64 * n as u64;
            }
            particle_count += n as u64;
            elastic.push(body);
        }
    }
    let fixed_sweep = if rigid.len() > 1 {
        (rigid.len() * rigid.len()) as u64
    } else {
        0
    };
    let root_queries = if contact { particle_count } else { 0 };
    let pair_visits = crate::bvh::Tree::minimum_pair_work(surfaces);
    let minimum = per_step(per_pass, fixed_sweep + root_queries + pair_visits);
    estimate.minimum_work_units = minimum * u64::from(steps);
    estimate.max_steps_before_contacts = check_work(minimum, steps)?;
    // The shared horizontal solver origin is not the static part's
    // origin. A distant, tiny face can collapse when stored as f32.
    let collider = collider
        .map(|(j, placement)| {
            let world = frame.relative(placement.world);
            TriangleSoup::mapped(&scene.parts[j].mesh, world.determinant() < 0., |p| {
                Frame::engine_to_authored(world.transform_point3(p.as_dvec3()).as_vec3())
            })
        })
        .transpose()
        .map_err(|e| {
            KernelDiagnostic::new(
                "simulation.collider_mesh",
                "/collider",
                e.0,
                "use a finite nondegenerate surface near the simulated bodies",
            )
        })?;
    // Fixed visits beyond the base are charged at their actual call sites.
    // Reserving the entire estimate here would double-charge those checks.
    let budget = Budget::new((WORK - base * u64::from(steps)) as usize);
    Ok(Plan {
        curves,
        estimate,
        ordered,
        placements,
        frame,
        collider,
        rigid,
        elastic,
        budget,
    })
}
