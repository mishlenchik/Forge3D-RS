//! Local-space sculpt tools. All stateful public operators validate a staged
//! result before publishing it. Reference and layer vertex order is stable
//! until an explicit remesh or a dynamic-topology stroke.
use super::*;
use forge_core::{
    Aabb, FalloffCurve, JointKind, KinematicJoint, Quat, Scene, SculptBrushConfig, SculptBrushKind,
    SculptLayer, SculptState, StrokePath3D, SymmetryConfig, VertexRegion,
};
use std::collections::{BTreeMap, BTreeSet};
mod bvh;
mod stroke;
pub use stroke::{brush_falloff, sculpt_stroke};
mod remesh;
pub use bvh::{SculptBvh, SurfaceHit};
pub(crate) use bvh::{TriangleBvh, TriangleSoup};
pub use remesh::{remesh_isotropic, remesh_sculpt};

#[derive(Debug, Copy, Clone, Deserialize, Serialize, PartialEq)]
#[serde(rename_all = "snake_case", tag = "type", deny_unknown_fields)]
pub enum LayerOp {
    Create,
    SetWeight { weight: f32 },
    Mute { muted: bool },
    Bake,
    Delete,
}
#[derive(Debug, Copy, Clone, Deserialize, Serialize, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum MaskOp {
    Invert,
    Clear,
    Blur,
}
#[derive(Debug, Clone, Default, Serialize, PartialEq)]
pub struct SculptStrokeResult {
    pub displaced_vertices: usize,
    pub samples: usize,
    pub before_bounds: Option<Aabb>,
    pub after_bounds: Option<Aabb>,
    pub stroke_bounds: Option<Aabb>,
    pub warnings: Vec<String>,
}

const MAX_CHANNELS: usize = 8_000_000;
fn name_ok(s: &str) -> bool {
    !s.trim().is_empty() && s.len() <= 128 && !s.chars().any(char::is_control)
}
fn validate(s: &SculptState) -> Result<()> {
    topology::check_mesh(&s.reference)?;
    let n = s.reference.positions.len();
    check(
        s.layers.len() <= 64
            && s.regions.len() <= 128
            && n.saturating_mul(s.layers.len() + s.regions.len()) <= MAX_CHANNELS,
        "sculpt channel budget exceeded",
    )?;
    check(
        s.mask.is_empty() || s.mask.len() == n && s.mask.iter().all(|v| (0.0..=1.).contains(v)),
        "invalid mask values or count",
    )?;
    let mut names = BTreeSet::new();
    for layer in &s.layers {
        check(
            name_ok(&layer.name) && names.insert(&layer.name),
            "invalid or duplicate layer name",
        )?;
        check(
            (0.0..=1.).contains(&layer.weight)
                && layer.deltas.len() == n
                && layer.deltas.iter().all(|v| v.is_finite()),
            "invalid layer weight or displacement data",
        )?;
    }
    for (name, r) in &s.regions {
        check(
            name_ok(name) && r.vertex_indices.iter().all(|&i| (i as usize) < n),
            "invalid region name or index",
        )?;
    }
    Ok(())
}
fn triangles(m: &Mesh) -> Vec<[usize; 3]> {
    m.triangles().map(|f| f.map(|i| i as usize)).collect()
}
fn face_normal(p: &[Vec3], [a, b, c]: [usize; 3]) -> Vec3 {
    (p[b] - p[a]).cross(p[c] - p[a])
}
fn normals(p: &[Vec3], faces: &[[usize; 3]]) -> Result<Vec<Vec3>> {
    let mut n = vec![Vec3::ZERO; p.len()];
    for &f in faces {
        let v = face_normal(p, f);
        check(
            v.is_finite() && v.length_squared() > 0.,
            "degenerate sculpt triangle",
        )?;
        for i in f {
            n[i] += v
        }
    }
    for v in &mut n {
        *v = v
            .try_normalize()
            .ok_or_else(|| ForgeError("undefined vertex normal".into()))?
    }
    Ok(n)
}
fn refresh(m: &mut Mesh) -> Result<()> {
    m.normals = normals(&m.positions, &triangles(m))?;
    Ok(())
}
fn safe_face(p: &[Vec3], q: &[Vec3], f: [usize; 3]) -> bool {
    let a = face_normal(p, f).as_dvec3();
    let b = face_normal(q, f).as_dvec3();
    b.is_finite() && b.length_squared() > a.length_squared() * 1e-8 && a.dot(b) > 0.
}
pub fn evaluate_sculpt(state: &SculptState) -> Result<Mesh> {
    validate(state)?;
    let mut mesh = state.reference.clone();
    let mut changed = false;
    for layer in &state.layers {
        if layer.muted || layer.weight == 0. {
            continue;
        }
        for (p, &d) in mesh.positions.iter_mut().zip(&layer.deltas) {
            *p += layer.weight * d;
            changed |= d != Vec3::ZERO;
        }
    }
    if changed {
        let f = triangles(&mesh);
        check(
            f.iter()
                .all(|&t| safe_face(&state.reference.positions, &mesh.positions, t)),
            "layer combination folds or collapses triangles; reduce the weight",
        )?;
        mesh.normals = normals(&mesh.positions, &f)?;
    } else if mesh.normals.is_empty() {
        refresh(&mut mesh)?
    }
    Ok(mesh)
}
fn create_layer(s: &mut SculptState, name: &str) -> Result<usize> {
    check(
        name_ok(name) && s.layers.len() < 64,
        "invalid layer name or limit exceeded",
    )?;
    let n = s.reference.positions.len();
    check(
        n.saturating_mul(1 + s.layers.len() + s.regions.len()) <= MAX_CHANNELS,
        "sculpt channel budget exceeded",
    )?;
    s.layers.push(SculptLayer {
        name: name.into(),
        deltas: vec![Vec3::ZERO; n],
        ..Default::default()
    });
    Ok(s.layers.len() - 1)
}
pub fn layer_op(state: &mut SculptState, name: &str, op: LayerOp) -> Result<()> {
    validate(state)?;
    let mut s = state.clone();
    let index = s.layers.iter().position(|l| l.name == name);
    if op == LayerOp::Create {
        check(index.is_none(), "layer name already exists")?;
        create_layer(&mut s, name)?;
    } else {
        let i = index.ok_or_else(|| ForgeError(format!("unknown layer {name}")))?;
        match op {
            LayerOp::SetWeight { weight } => {
                check(weight.is_finite(), "non-finite layer weight")?;
                s.layers[i].weight = weight.clamp(0., 1.);
            }
            LayerOp::Mute { muted } => s.layers[i].muted = muted,
            LayerOp::Bake => {
                let layer = s.layers.remove(i);
                if !layer.muted {
                    for (v, d) in s.reference.positions.iter_mut().zip(layer.deltas) {
                        *v += layer.weight * d
                    }
                    check(
                        triangles(&state.reference).iter().all(|&f| {
                            safe_face(&state.reference.positions, &s.reference.positions, f)
                        }),
                        "baking this layer in isolation would invert faces",
                    )?;
                    refresh(&mut s.reference)?;
                }
            }
            LayerOp::Delete => {
                s.layers.remove(i);
            }
            LayerOp::Create => unreachable!(),
        }
    }
    evaluate_sculpt(&s)?;
    *state = s;
    Ok(())
}

fn neighbors(n: usize, faces: &[[usize; 3]]) -> Vec<Vec<usize>> {
    let mut rows = vec![vec![]; n];
    for &[a, b, c] in faces {
        rows[a].extend([b, c]);
        rows[b].extend([a, c]);
        rows[c].extend([a, b]);
    }
    for r in &mut rows {
        r.sort_unstable();
        r.dedup()
    }
    rows
}
pub fn mask_op(s: &mut SculptState, op: MaskOp) -> Result<()> {
    validate(s)?;
    let n = s.reference.positions.len();
    s.mask.resize(n, 0.);
    match op {
        MaskOp::Clear => s.mask.fill(0.),
        MaskOp::Invert => s.mask.iter_mut().for_each(|v| *v = 1. - *v),
        MaskOp::Blur => {
            let adj = neighbors(n, &triangles(&s.reference));
            let old = s.mask.clone();
            for (i, ns) in adj.iter().enumerate() {
                if !ns.is_empty() {
                    s.mask[i] = (0.5 * old[i]
                        + 0.5 * ns.iter().map(|&j| old[j]).sum::<f32>() / ns.len() as f32)
                        .clamp(0., 1.);
                }
            }
        }
    }
    Ok(())
}

pub fn pose_joint(scene: &mut Scene, joint: &KinematicJoint, degrees: Vec3) -> Result<()> {
    pose_joint_with_sockets(scene, joint, degrees, &BTreeMap::new())
}
/// Revolute uses degrees.x; Ball uses bounded XYZ Euler angles. The previous
/// joint pose is undone first, making repeated absolute poses idempotent.
/// Axis and the parent anchor are in parent-local coordinates.
pub fn pose_joint_with_sockets(
    scene: &mut Scene,
    j: &KinematicJoint,
    degrees: Vec3,
    custom: &BTreeMap<String, Sockets>,
) -> Result<()> {
    check(
        j.parent != j.child
            && j.axis.is_finite()
            && j.angles_degrees.is_finite()
            && degrees.is_finite()
            && j.min_degrees.is_finite()
            && j.max_degrees.is_finite()
            && j.min_degrees <= j.max_degrees,
        "invalid joint inputs",
    )?;
    let axis = j
        .axis
        .try_normalize()
        .ok_or_else(|| ForgeError("joint axis must be nonzero".into()))?;
    let lo = j.min_degrees.clamp(-360., 360.);
    let hi = j.max_degrees.clamp(-360., 360.);
    let wanted = degrees.clamp(Vec3::splat(lo), Vec3::splat(hi));
    let rotation = |a: Vec3| {
        let r = a.clamp(Vec3::splat(-360.), Vec3::splat(360.)) * std::f32::consts::PI / 180.;
        match j.kind {
            JointKind::Revolute => Quat::from_axis_angle(axis, r.x),
            JointKind::Ball => Quat::from_euler(glam::EulerRot::XYZ, r.x, r.y, r.z),
        }
    };
    let anchor = |id: &str, name: &str| -> Result<Vec3> {
        let p = scene
            .part(id)
            .ok_or_else(|| ForgeError(format!("unknown part {id}")))?;
        let value = custom
            .get(id)
            .and_then(|map| map.get(name))
            .copied()
            .or(sockets(&p.mesh)?.get(name).copied())
            .ok_or_else(|| ForgeError(format!("unknown socket {id}.{name}")))?;
        check(value.position.is_finite(), "non-finite socket")?;
        Ok(value.position)
    };
    scene.world_matrix(&j.child)?;
    let (base, offset) = (
        anchor(&j.parent, &j.parent_socket)?,
        anchor(&j.child, &j.child_socket)?,
    );
    let child = scene.part(&j.child).unwrap();
    check(
        child.parent.as_deref() == Some(&j.parent),
        "joint child must be parented to joint parent",
    )?;
    let mut trs = child.transform.resolved();
    let q = rotation(wanted) * rotation(j.angles_degrees).conjugate();
    trs.rotation = (q * trs.rotation).normalize();
    trs.translation = base - trs.rotation * (offset * trs.scale);
    check(
        trs.rotation.is_finite() && trs.translation.is_finite(),
        "invalid joint transform",
    )?;
    scene.part_mut(&j.child).unwrap().transform = trs;
    Ok(())
}
