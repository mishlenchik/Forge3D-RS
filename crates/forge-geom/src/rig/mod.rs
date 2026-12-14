//! Skinning in world bind coordinates. Posed meshes retain their original
//! part transforms, vertex order, skin correspondence and UV charts.
use super::*;
use forge_core::{
    Bone, BonePose, GlobalThicknessReport, JointLimits, Mat4, Material, Part, Quat, RigClip,
    RigDocument, RigFrame, Scene, Skeleton, SkinningMode, Transform, VertexSkinWeights,
};
use glam::EulerRot;
use std::collections::BTreeMap;
mod helio;
mod thickness;
pub use helio::helio_v2;
pub use thickness::{full_surface_thickness, global_thickness};

fn normalize(q: Quat) -> Result<Quat> {
    check(
        q.is_finite() && q.length_squared().is_finite() && q.length_squared() > 1e-10,
        "invalid bone rotation",
    )?;
    let q = q.normalize();
    Ok(if q.w < 0. { -q } else { q })
}
pub(crate) fn bounded(q: Quat, limits: Option<JointLimits>) -> Result<Quat> {
    let q = normalize(q)?;
    match limits {
        None => Ok(q),
        Some(JointLimits::Euler {
            min_degrees: a,
            max_degrees: b,
        }) => {
            check(
                a.is_finite() && b.is_finite() && a.cmple(b).all(),
                "bad Euler joint limits",
            )?;
            let (x, y, z) = q.to_euler(EulerRot::XYZ);
            let v = Vec3::new(x, y, z).clamp(
                a * std::f32::consts::PI / 180.,
                b * std::f32::consts::PI / 180.,
            );
            normalize(Quat::from_euler(EulerRot::XYZ, v.x, v.y, v.z))
        }
        Some(JointLimits::SwingTwist {
            axis,
            max_swing_degrees: s,
            min_twist_degrees: a,
            max_twist_degrees: b,
        }) => {
            check(
                (0.0..=180.).contains(&s) && a.is_finite() && b.is_finite() && a <= b,
                "bad swing/twist limits",
            )?;
            let axis = axis
                .try_normalize()
                .ok_or_else(|| ForgeError("invalid twist axis".into()))?;
            let projection = Vec3::new(q.x, q.y, q.z).dot(axis);
            let angle = 2. * projection.atan2(q.w);
            let twist = Quat::from_axis_angle(axis, angle);
            let swing = normalize(q * twist.conjugate())?;
            let (dir, full) = swing.to_axis_angle();
            normalize(
                Quat::from_axis_angle(dir, full.min(s.to_radians()))
                    * Quat::from_axis_angle(axis, angle.clamp(a.to_radians(), b.to_radians())),
            )
        }
    }
}
pub fn pose_world_matrices(s: &Skeleton, pose: &BonePose) -> Result<Vec<Mat4>> {
    s.world_bind_matrices()?;
    for name in pose.keys() {
        check(s.bone_index(name).is_some(), "unknown pose bone")?
    }
    let mut out = Vec::with_capacity(s.bones.len());
    for b in &s.bones {
        let mut t = b.bind.resolved();
        let q = bounded(
            pose.get(&b.name).copied().unwrap_or(Quat::IDENTITY),
            b.limits,
        )?;
        t.rotation = normalize(t.rotation * q)?;
        let p = b.parent.map_or(Mat4::IDENTITY, |i| out[i]);
        let matrix = p * t.matrix();
        check(matrix.is_finite(), "pose overflow")?;
        out.push(matrix);
    }
    Ok(out)
}
/// Demonstration pose. Left is the owl's anatomical left (+X). Positive wing
/// spread rotates both wing chains away from the central breast.
pub fn helio_pose(head_degrees: f32, jaw_degrees: f32, wing_degrees: f32) -> BonePose {
    let h = head_degrees.clamp(-25., 25.).to_radians();
    let j = jaw_degrees.clamp(0., 24.).to_radians();
    let w = wing_degrees.clamp(0., 45.).to_radians();
    BonePose::from([
        ("head".into(), Quat::from_rotation_y(h)),
        ("jaw".into(), Quat::from_rotation_x(j)),
        ("wing_L_upper".into(), Quat::from_rotation_z(w)),
        ("wing_R_upper".into(), Quat::from_rotation_z(-w)),
    ])
}

#[derive(Clone, Copy)]
struct Dual {
    real: Quat,
    dual: Quat,
}
impl Dual {
    fn from(m: Mat4) -> Result<Self> {
        let (_, r, t) = m.to_scale_rotation_translation();
        let r = normalize(r)?;
        check(
            Mat4::from_rotation_translation(r, t).abs_diff_eq(m, 1e-4),
            "dual quaternion mode needs rigid joint matrices; use linear blend for scale/shear",
        )?;
        let translation = Quat::from_xyzw(t.x, t.y, t.z, 0.);
        Ok(Self {
            real: r,
            dual: translation * r * 0.5,
        })
    }
    fn blend(weights: &VertexSkinWeights, dqs: &[Self]) -> Result<Self> {
        let mut a = Quat::from_xyzw(0., 0., 0., 0.);
        let mut b = a;
        for (j, w) in weights.joints.into_iter().zip(weights.weights) {
            if w == 0. {
                continue;
            }
            let q = dqs[j as usize];
            // Resolve the antipodal ambiguity before blending both halves.
            let signed = if a.dot(q.real) < 0. { -w } else { w };
            a += q.real * signed;
            b += q.dual * signed;
        }
        let norm = a.length();
        check(norm > 1e-7, "degenerate dual quaternion blend")?;
        let real = a * (1. / norm);
        let dual = (b - real * real.dot(b)) * (1. / norm);
        Ok(Self { real, dual })
    }
    fn point(self, p: Vec3) -> Vec3 {
        let t = self.dual * self.real.conjugate();
        self.real * p + 2. * Vec3::new(t.x, t.y, t.z)
    }
}
pub fn skin_pose(doc: &RigDocument, pose: &BonePose, mode: SkinningMode) -> Result<Scene> {
    let world = pose_world_matrices(&doc.skeleton, pose)?;
    skin_world(doc, &world, mode)
}
pub(crate) fn skin_world(doc: &RigDocument, world: &[Mat4], mode: SkinningMode) -> Result<Scene> {
    let rest = doc.skeleton.world_bind_matrices()?;
    check(world.len() == rest.len(), "world matrix count mismatch")?;
    let transforms: Vec<_> = world
        .iter()
        .zip(&rest)
        .map(|(&m, &b)| m * b.inverse())
        .collect();
    check(
        transforms.iter().all(|m| m.is_finite()),
        "invalid inverse bind",
    )?;
    let dqs = if mode == SkinningMode::DualQuaternion {
        transforms
            .iter()
            .map(|&x| Dual::from(x))
            .collect::<Result<Vec<_>>>()?
    } else {
        vec![]
    };
    let mut out = doc.scene.clone();
    for part in &mut out.parts {
        if part.mesh.positions.is_empty() {
            continue;
        }
        let Some(skin) = doc.skins.get(&part.id) else {
            continue;
        };
        let world = doc.scene.world_matrix(&part.id)?;
        let inv = world.inverse();
        check(
            inv.is_finite() && skin.len() == part.mesh.positions.len(),
            "skin length mismatch or singular bind transform",
        )?;
        for (i, (point, weights)) in part.mesh.positions.iter_mut().zip(skin).enumerate() {
            check(
                weights.weights.iter().all(|w| w.is_finite() && *w >= 0.)
                    && (weights.weights.iter().sum::<f32>() - 1.).abs() < 1e-4
                    && weights
                        .joints
                        .iter()
                        .all(|&j| (j as usize) < transforms.len()),
                "invalid joint influences",
            )?;
            let p = world.transform_point3(*point);
            let normal = part
                .mesh
                .normals
                .get(i)
                .map(|&n| inv.transpose().transform_vector3(n));
            let (new, n) = if mode == SkinningMode::LinearBlend {
                let mut m = Mat4::ZERO;
                for (j, w) in weights.joints.into_iter().zip(weights.weights) {
                    if w != 0. {
                        m += transforms[j as usize] * w
                    }
                }
                let normal = normal.map(|v| m.inverse().transpose().transform_vector3(v));
                (m.transform_point3(p), normal)
            } else {
                let q = Dual::blend(weights, &dqs)?;
                (q.point(p), normal.map(|v| q.real * v))
            };
            *point = inv.transform_point3(new);
            check(point.is_finite(), "non-finite posed vertex")?;
            if let Some(n) = n {
                part.mesh.normals[i] = world
                    .transpose()
                    .transform_vector3(n)
                    .try_normalize()
                    .ok_or_else(|| ForgeError("singular posed normal".into()))?;
            }
        }
    }
    Ok(out)
}

fn dist2(p: Vec3, a: Vec3, b: Vec3) -> f32 {
    let d = b - a;
    let t = ((p - a).dot(d) / d.length_squared().max(1e-20)).clamp(0., 1.);
    p.distance_squared(a + t * d)
}
/// Jacobi heat diffusion with nonnegative inverse-distance edge weights.
/// Canonical welds allow heat to cross split render-normal and UV seams.
fn diffuse(
    mesh: &Mesh,
    world: Mat4,
    bones: &[(u16, Vec3, Vec3)],
    iterations: usize,
) -> Result<Vec<VertexSkinWeights>> {
    let t = HalfEdgeMesh::new(mesh)?;
    let n = t.mesh.positions.len();
    let k = bones.len();
    check(
        k != 0 && n.saturating_mul(k) <= 6_000_000,
        "skin diffusion budget exceeded",
    )?;
    let p: Vec<_> = t
        .mesh
        .positions
        .iter()
        .map(|&v| world.transform_point3(v))
        .collect();
    let mut adj = vec![vec![]; n];
    for h in &t.half_edges {
        let (a, b) = (h.origin as usize, t.half_edges[h.next].origin as usize);
        let weight = 1. / p[a].distance(p[b]).max(1e-8);
        adj[a].push((b, weight));
        if h.twin.is_none() {
            adj[b].push((a, weight))
        }
    }
    let mut u = vec![0.; n * k];
    for (i, &v) in p.iter().enumerate() {
        let mut total = 0.;
        for (j, &(_, a, b)) in bones.iter().enumerate() {
            let energy = dist2(v, a, b).max(1e-10).recip().powi(2);
            u[i * k + j] = energy;
            total += energy;
        }
        for j in 0..k {
            u[i * k + j] /= total;
        }
    }
    let mut next = u.clone();
    for _ in 0..iterations {
        for i in 0..n {
            let den = adj[i].iter().map(|(_, w)| *w).sum::<f32>();
            for j in 0..k {
                let heat = adj[i].iter().map(|&(v, w)| w * u[v * k + j]).sum::<f32>();
                next[i * k + j] = u[i * k + j] * 0.55 + heat * (0.45 / den);
            }
        }
        std::mem::swap(&mut u, &mut next)
    }
    let values: Vec<_> = u
        .chunks(k)
        .map(|row| VertexSkinWeights::normalized(row.iter().zip(bones).map(|(&w, b)| (b.0, w))))
        .collect::<Result<_>>()?;
    Ok(t.source_vertices
        .iter()
        .map(|&i| values[i as usize])
        .collect())
}
/// Honor explicit one-bone part assignments, infer rigid metallic parts by
/// nearest segment and heat-bind other unassigned surfaces to the hierarchy.
pub fn auto_bind(doc: &mut RigDocument) -> Result<()> {
    let matrices = doc.skeleton.world_bind_matrices()?;
    check(
        !matrices.is_empty() && matrices.len() <= u16::MAX as usize,
        "need 1..65535 bones",
    )?;
    let bones: Vec<_> = doc
        .skeleton
        .bones
        .iter()
        .enumerate()
        .map(|(i, b)| {
            let v = matrices[i].w_axis.truncate();
            (
                i as u16,
                b.parent.map_or(v, |j| matrices[j].w_axis.truncate()),
                v,
            )
        })
        .collect();
    let mut result = BTreeMap::new();
    for part in &doc.scene.parts {
        let n = part.mesh.positions.len();
        if n == 0 {
            continue;
        }
        let mat = doc.scene.world_matrix(&part.id)?;
        let center = mat.transform_point3(
            part.mesh
                .bounds()
                .ok_or_else(|| ForgeError("empty bind bounds".into()))?
                .center(),
        );
        let explicit = doc
            .skins
            .get(&part.id)
            .and_then(|s| {
                s.first().filter(|w| {
                    s.len() == n && w.weights == [1., 0., 0., 0.] && s.iter().all(|v| v == *w)
                })
            })
            .map(|w| w.joints[0]);
        let named = doc.skeleton.bone_index(&part.id).map(|i| i as u16);
        let rigid = if let Some(i) = explicit.or(named) {
            Some(i)
        } else if part.material.metallic >= 0.5 {
            bones
                .iter()
                .min_by(|x, y| dist2(center, x.1, x.2).total_cmp(&dist2(center, y.1, y.2)))
                .map(|v| v.0)
        } else {
            None
        };
        let skin = if let Some(i) = rigid {
            check((i as usize) < bones.len(), "unknown hard-surface bone")?;
            vec![VertexSkinWeights::rigid(i); n]
        } else {
            // An existing blended skin restricts the heat solve to its
            // authored bone domain; detached controls cannot leak across gaps.
            let mut enabled = vec![false; bones.len()];
            if let Some(old) = doc.skins.get(&part.id) {
                for w in old {
                    for (i, x) in w.joints.iter().zip(w.weights) {
                        if x > 0. {
                            let flag = enabled
                                .get_mut(*i as usize)
                                .ok_or_else(|| ForgeError("invalid weight domain".into()))?;
                            *flag = true;
                        }
                    }
                }
            }
            let subset: Vec<_> = bones
                .iter()
                .filter(|b| enabled[b.0 as usize])
                .copied()
                .collect();
            diffuse(
                &part.mesh,
                mat,
                if subset.is_empty() { &bones } else { &subset },
                8,
            )?
        };
        result.insert(part.id.clone(), skin);
    }
    doc.skins = result;
    Ok(())
}
