//! Transaction-local sculpt state, masks and rig setup.
use crate::{err, valid_id, Authoring};
use forge_core::{
    Aabb, KinematicJoint, Mat4, Result, Scene, SculptBrushConfig, SculptState, StrokePath3D,
    SurfaceRay, Vec3, VertexRegion,
};
use forge_geom::{LayerOp, MaskOp};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Space {
    #[default]
    World,
    Local,
}
#[derive(Debug, Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum MaskRegionOp {
    Clear,
    Invert,
    Blur,
    DefineIndices {
        indices: Vec<u32>,
    },
    DefineBounds {
        min: Vec3,
        max: Vec3,
    },
    FromMask {
        #[serde(default = "mask_threshold")]
        threshold: f32,
    },
    Activate {
        #[serde(default = "yes")]
        replace: bool,
    },
    Delete,
}
fn mask_threshold() -> f32 {
    0.5
}
fn yes() -> bool {
    true
}

#[derive(Default)]
pub(crate) struct EditEffect {
    pub scoped_part: Option<String>,
    pub stroke_bounds: Option<Aabb>,
    pub displaced: Option<usize>,
    pub hints: Vec<String>,
    pub simulation: Option<forge_geom::SimulationReport>,
}
fn edit_state<'a>(
    authoring: &'a mut Authoring,
    scene: &Scene,
    part: &str,
) -> Result<&'a mut SculptState> {
    let mesh = &scene
        .part(part)
        .ok_or_else(|| err(format!("unknown part {part:?}")))?
        .mesh;
    if mesh.faces.is_empty() {
        return Err(err("part has no sculptable surface"));
    }
    // The evaluated hard-surface mesh is the new sculpt reference. Leaving an
    // earlier live modifier stack attached would replay it twice.
    authoring.stacks.remove(part);
    let state = authoring.sculpt.entry(part.into()).or_insert_with(|| {
        Arc::new(SculptState {
            reference: mesh.clone(),
            mask: vec![0.; mesh.positions.len()],
            ..SculptState::default()
        })
    });
    Ok(Arc::make_mut(state))
}
fn assign(scene: &mut Scene, part: &str, state: &SculptState) -> Result<()> {
    let deformed = forge_geom::evaluate_sculpt(state)?;
    scene
        .part_mut(part)
        .ok_or_else(|| err(format!("unknown part {part:?}")))?
        .mesh = deformed;
    Ok(())
}
fn valid_path(path: &StrokePath3D) -> bool {
    const LIMIT: usize = 1024;
    match path {
        StrokePath3D::Polyline { points } | StrokePath3D::Spline { points } => {
            !points.is_empty() && points.len() <= LIMIT && points.iter().all(|p| p.is_finite())
        }
        StrokePath3D::Rays { rays } => {
            !rays.is_empty()
                && rays.len() <= LIMIT
                && rays.iter().all(|r| {
                    r.origin.is_finite()
                        && r.direction.is_finite()
                        && r.direction.length_squared() > 1e-14
                })
        }
        StrokePath3D::Uv { points } => {
            !points.is_empty() && points.len() <= LIMIT && points.iter().all(|p| p.is_finite())
        }
    }
}
fn world_to_local(path: &mut StrokePath3D, inv: Mat4) {
    match path {
        StrokePath3D::Polyline { points } | StrokePath3D::Spline { points } => {
            for p in points {
                *p = inv.transform_point3(*p);
            }
        }
        StrokePath3D::Rays { rays } => {
            for r in rays {
                r.origin = inv.transform_point3(r.origin);
                r.direction = inv.transform_vector3(r.direction).normalize_or_zero();
            }
        }
        StrokePath3D::Uv { .. } => (),
    }
}
#[allow(clippy::too_many_arguments)]
pub(crate) fn stroke(
    scene: &mut Scene,
    authoring: &mut Authoring,
    part: String,
    mut path: StrokePath3D,
    mut brush: SculptBrushConfig,
    layer: Option<String>,
    space: Space,
    effect: &mut EditEffect,
) -> Result<()> {
    if !valid_path(&path) {
        return Err(err("stroke requires 1–1024 valid finite samples"));
    }
    if !brush.radius.is_finite()
        || !brush.strength.is_finite()
        || !brush.symmetry.origin.is_finite()
        || brush.dyntopo_edge_length.is_some_and(|v| !v.is_finite())
    {
        return Err(err("nonfinite brush parameters"));
    }
    if let Some(l) = layer.as_deref() {
        valid_id(l)?;
    }
    if let Some(r) = brush.region.as_deref() {
        valid_id(r)?;
    }
    let matrix = scene.world_matrix(&part)?;
    let state = edit_state(authoring, scene, &part)?;
    let dim = state
        .reference
        .bounds()
        .ok_or_else(|| err("empty sculpt bounds"))?
        .size()
        .max_element();
    let mut hints = Vec::new();
    if matches!(space, Space::World) {
        let inv = matrix.inverse();
        world_to_local(&mut path, inv);
        let scale = matrix
            .x_axis
            .truncate()
            .length()
            .min(matrix.y_axis.truncate().length())
            .min(matrix.z_axis.truncate().length())
            .max(1e-6);
        brush.radius /= scale;
        brush.symmetry.origin = inv.transform_point3(brush.symmetry.origin);
        if let Some(v) = &mut brush.dyntopo_edge_length {
            *v /= scale;
        }
        let large = matrix
            .x_axis
            .truncate()
            .length()
            .max(matrix.y_axis.truncate().length())
            .max(matrix.z_axis.truncate().length());
        if large > scale * 1.001 {
            hints.push("World points mapped exactly; radius uses the smallest world scale, so falloff is elliptical on non-uniformly scaled parts.".into());
        }
    }
    if !valid_path(&path) || !brush.symmetry.origin.is_finite() {
        return Err(err("stroke coordinates overflow in local space"));
    }
    let old = (
        brush.radius,
        brush.strength,
        brush.dyntopo_edge_length,
        brush.symmetry.radial_count,
    );
    brush.radius = brush.radius.clamp((dim * 0.001).max(1e-6), dim.max(1e-5));
    brush.strength = brush.strength.clamp(-1., 1.);
    brush.symmetry.radial_count = brush.symmetry.radial_count.min(24);
    if let Some(v) = &mut brush.dyntopo_edge_length {
        *v = v.clamp((dim * 0.004).max(1e-6), (dim * 0.35).max(1e-6));
    }
    if old
        != (
            brush.radius,
            brush.strength,
            brush.dyntopo_edge_length,
            brush.symmetry.radial_count,
        )
    {
        hints.push(
            "Constrained brush settings to this object's finite size/strength/work budget.".into(),
        );
    }
    let report = forge_geom::sculpt_stroke(state, &path, &brush, layer.as_deref())?;
    assign(scene, &part, state)?;
    effect.scoped_part = Some(part);
    effect.stroke_bounds = report.stroke_bounds.map(|b| b.transformed(matrix));
    effect.displaced = Some(report.displaced_vertices);
    effect.hints = hints;
    effect.hints.extend(report.warnings);
    if report.displaced_vertices == 0 {
        effect.hints.push("No positions moved. Use sample_surface to verify hits; check layer mute, region, mask and radius.".into());
    }
    Ok(())
}
pub(crate) fn stamp_path(
    point: Option<Vec3>,
    ray: Option<SurfaceRay>,
    uv: Option<forge_core::Vec2>,
) -> Result<StrokePath3D> {
    match (point, ray, uv) {
        (Some(p), None, None) => Ok(StrokePath3D::Polyline { points: vec![p] }),
        (None, Some(r), None) => Ok(StrokePath3D::Rays { rays: vec![r] }),
        (None, None, Some(u)) => Ok(StrokePath3D::Uv { points: vec![u] }),
        _ => Err(err("stamp requires exactly one of point, ray or uv")),
    }
}
pub(crate) fn remesh(
    scene: &mut Scene,
    authoring: &mut Authoring,
    part: String,
    edge: f32,
    space: Space,
    effect: &mut EditEffect,
) -> Result<()> {
    if !edge.is_finite() {
        return Err(err("remesh edge length is not finite"));
    }
    let mat = scene.world_matrix(&part)?;
    let state = edit_state(authoring, scene, &part)?;
    let extent = state
        .reference
        .bounds()
        .ok_or_else(|| err("empty sculpt bounds"))?
        .size()
        .max_element();
    let factor = if matches!(space, Space::World) {
        mat.x_axis
            .truncate()
            .length()
            .max(mat.y_axis.truncate().length())
            .max(mat.z_axis.truncate().length())
            .max(1e-6)
    } else {
        1.
    };
    let local = (edge / factor).clamp((extent * 0.006).max(1e-6), (extent * 0.4).max(1e-6));
    if local != edge / factor {
        effect.hints.push(format!("Remesh edge target clamped to {:.6} m in local coordinates; inspect topology and use a smaller step if needed.",local));
    }
    forge_geom::remesh_sculpt(state, local)?;
    assign(scene, &part, state)?;
    effect.scoped_part = Some(part);
    effect.hints.push(
        "Remesh re-indexed topology. Re-sample surface positions before the next stroke.".into(),
    );
    Ok(())
}
pub(crate) fn layer(
    scene: &mut Scene,
    authoring: &mut Authoring,
    part: String,
    name: String,
    mut operation: LayerOp,
    effect: &mut EditEffect,
) -> Result<()> {
    valid_id(&name)?;
    let state = edit_state(authoring, scene, &part)?;
    if let LayerOp::SetWeight { weight } = &mut operation {
        if !weight.is_finite() {
            return Err(err("layer weight is not finite"));
        }
        *weight = weight.clamp(0., 1.);
    }
    forge_geom::layer_op(state, &name, operation)?;
    assign(scene, &part, state)?;
    effect.scoped_part = Some(part);
    Ok(())
}
pub(crate) fn mask(
    scene: &mut Scene,
    authoring: &mut Authoring,
    part: String,
    operation: MaskRegionOp,
    name: Option<String>,
    space: Space,
    effect: &mut EditEffect,
) -> Result<()> {
    let mat = scene.world_matrix(&part)?;
    let current = scene
        .part(&part)
        .ok_or_else(|| err("unknown part"))?
        .mesh
        .clone();
    let state = edit_state(authoring, scene, &part)?;
    let len = state.reference.positions.len();
    let require_name = || -> Result<String> {
        let n = name
            .clone()
            .ok_or_else(|| err("this region operation needs a name"))?;
        valid_id(&n)?;
        Ok(n)
    };
    state.mask.resize(len, 0.);
    let store = |state: &mut SculptState, mut ids: Vec<u32>| -> Result<()> {
        let name = require_name()?;
        if ids.iter().any(|&i| i as usize >= len) {
            return Err(err("region vertex index is outside current topology"));
        }
        if state.regions.len() >= 128 && !state.regions.contains_key(&name) {
            return Err(err("region limit reached (128)"));
        }
        ids.sort_unstable();
        ids.dedup();
        if ids.is_empty() {
            return Err(err(
                "region selected no vertices; inspect bounds or change threshold",
            ));
        }
        state.regions.insert(
            name.clone(),
            VertexRegion {
                name,
                vertex_indices: ids,
            },
        );
        Ok(())
    };
    match operation {
        MaskRegionOp::Clear => forge_geom::mask_op(state, MaskOp::Clear)?,
        MaskRegionOp::Invert => forge_geom::mask_op(state, MaskOp::Invert)?,
        MaskRegionOp::Blur => forge_geom::mask_op(state, MaskOp::Blur)?,
        MaskRegionOp::Delete => {
            if state.regions.remove(&require_name()?).is_none() {
                return Err(err("unknown vertex region"));
            }
        }
        MaskRegionOp::DefineIndices { indices } => store(state, indices)?,
        MaskRegionOp::DefineBounds { min, max } => {
            if !min.is_finite() || !max.is_finite() || min.cmpgt(max).any() {
                return Err(err("invalid region bounds"));
            }
            let warp = |p| {
                if matches!(space, Space::World) {
                    mat.transform_point3(p)
                } else {
                    p
                }
            };
            let ids = current
                .positions
                .iter()
                .take(len)
                .enumerate()
                .filter_map(|(i, &p)| {
                    let p = warp(p);
                    (p.cmpge(min).all() && p.cmple(max).all()).then_some(i as u32)
                })
                .collect();
            store(state, ids)?;
        }
        MaskRegionOp::FromMask { threshold } => {
            if !threshold.is_finite() {
                return Err(err("mask threshold is not finite"));
            }
            let ids = state
                .mask
                .iter()
                .enumerate()
                .filter_map(|(i, &weight)| {
                    (weight >= threshold.clamp(1e-6, 1.)).then_some(i as u32)
                })
                .collect();
            store(state, ids)?;
        }
        MaskRegionOp::Activate { replace } => {
            let ids = &state
                .regions
                .get(&require_name()?)
                .ok_or_else(|| err("unknown vertex region"))?
                .vertex_indices;
            if replace {
                state.mask.fill(0.);
            }
            for &i in ids {
                if let Some(m) = state.mask.get_mut(i as usize) {
                    *m = 1.;
                }
            }
        }
    }
    assign(scene, &part, state)?;
    effect.scoped_part = Some(part);
    Ok(())
}

pub(crate) fn pose(
    scene: &mut Scene,
    authoring: &mut Authoring,
    id: String,
    definition: Option<KinematicJoint>,
    angles: Vec3,
    effect: &mut EditEffect,
) -> Result<()> {
    valid_id(&id)?;
    if !angles.is_finite() {
        return Err(err("joint angle must be finite"));
    }
    if let Some(j) = definition {
        if j.id != id {
            return Err(err("joint id and definition.id must match"));
        }
        if authoring.joints.contains_key(&id) {
            return Err(err("joint already exists"));
        }
        if !j.axis.is_finite()
            || j.axis.length_squared() < 1e-12
            || !j.min_degrees.is_finite()
            || !j.max_degrees.is_finite()
            || j.min_degrees > j.max_degrees
            || j.min_degrees < -360.
            || j.max_degrees > 360.
        {
            return Err(err(
                "joint needs a finite nonzero axis and ordered limits in [-360, 360]",
            ));
        }
        if j.angles_degrees != Vec3::ZERO {
            return Err(err("new joint rest angles must be [0,0,0]"));
        }
        if scene.part(&j.child).is_none() || scene.part(&j.parent).is_none() || j.child == j.parent
        {
            return Err(err("joint needs two existing distinct parts"));
        }
        if scene.part(&j.child).and_then(|p| p.parent.as_deref()) != Some(j.parent.as_str()) {
            return Err(err("create the joint child with parent=joint.parent to preserve the standard glTF hierarchy"));
        }
        authoring.joints.insert(id.clone(), j);
    }
    let j = authoring
        .joints
        .get_mut(&id)
        .ok_or_else(|| err(format!("unknown joint {id:?}; supply definition")))?;
    let mut a = angles.clamp(Vec3::splat(j.min_degrees), Vec3::splat(j.max_degrees));
    if matches!(j.kind, forge_core::JointKind::Revolute) {
        a.y = 0.;
        a.z = 0.;
    }
    forge_geom::pose_joint_with_sockets(scene, j, a, &authoring.sockets)?;
    j.angles_degrees = a;
    effect.scoped_part = Some(j.child.clone());
    if a != angles {
        effect
            .hints
            .push(format!("Joint pose clamped: {a:?} degrees."));
    }
    Ok(())
}
