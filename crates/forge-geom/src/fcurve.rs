//! Animation sampling. Handles are absolute time/value pairs, *not* slopes.
//! Evaluation is stateless; out-of-order scrubbing yields identical values.
use crate::{check, pose_world_matrices};
use forge_core::*;
use std::collections::BTreeMap;

fn noise(ix: i64, seed: u64) -> f32 {
    let mut x = (ix as u64)
        .wrapping_add(seed)
        .wrapping_add(0x9e3779b97f4a7c15);
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
    ((x ^ (x >> 31)) >> 40) as f32 * (2.0 / 16_777_215.) - 1.
}

fn cubic(a: f64, b: f64, c: f64, d: f64, t: f64) -> f64 {
    let u = 1. - t;
    u * u * (u * a + 3. * t * b) + t * t * (3. * u * c + t * d)
}

/// Time is local to the active span. Evaluating the cubic in absolute f32
/// seconds can move a midpoint by almost a quarter of the value range.
fn sample(keys: &[CurveKey], time: f64) -> f32 {
    let i = keys.partition_point(|k| f64::from(k.time_s) <= time);
    if i == 0 {
        return keys[0].value;
    }
    let a = &keys[i - 1];
    let start = f64::from(a.time_s);
    if i == keys.len() || a.interpolation == CurveInterpolation::Stepped || time == start {
        return a.value;
    }
    let d = &keys[i];
    let elapsed = time - start;
    let span = f64::from(d.time_s) - start;
    let (b, c) = a.segment_handles(d);
    let t = if a.out_handle.is_none() && d.in_handle.is_none() {
        // Canonical controls at 1/3 and 2/3 make x(t) exactly linear.
        elapsed / span
    } else {
        let (mut lo, mut hi) = (0., 1.);
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            if cubic(0., b.x - start, c.x - start, span, mid) < elapsed {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (lo + hi) * 0.5
    };
    cubic(f64::from(a.value), b.y, c.y, f64::from(d.value), t) as f32
}

/// Vetted, immutable F-curve for repeated scrubbing or simulation. No key
/// data is copied or cached by frame. A sample needs a binary search, not
/// another validation walk over every key.
#[derive(Debug, Clone, Copy)]
pub struct CurveSampler<'a>(&'a AnimationCurve);

impl<'a> CurveSampler<'a> {
    pub fn new(curve: &'a AnimationCurve) -> Result<Self> {
        Self::checked(curve).map_err(|e| ForgeError(e.message))
    }

    pub(crate) fn checked(
        curve: &'a AnimationCurve,
    ) -> std::result::Result<Self, KernelDiagnostic> {
        curve.validate_detailed()?;
        Ok(Self(curve))
    }

    pub(crate) fn lookup_work(self) -> u64 {
        // One binary-search decision per level, plus the final comparison
        // and the modifier walk. Validation belongs to preparation.
        let levels = self.0.keys.len().next_power_of_two().ilog2();
        u64::from(levels) + 1 + self.0.modifiers.len() as u64
    }

    /// Stepped keys hold until the next key. Cycles run on the time axis;
    /// independent noise does not repeat at a cycle boundary.
    pub fn sample(self, time_s: f32) -> Result<f32> {
        check(time_s.is_finite(), "invalid curve, time or key order")?;
        let k = &self.0.keys;
        let (a, b) = (f64::from(k[0].time_s), f64::from(k[k.len() - 1].time_s));
        let mut time = f64::from(time_s);
        let mut offset = 0.;
        for m in &self.0.modifiers {
            match *m {
                CurveModifier::Cycles { before, after } => {
                    if b > a && ((before && time < a) || (after && time > b)) {
                        time = a + (time - a).rem_euclid(b - a);
                    }
                }
                CurveModifier::Noise {
                    amplitude,
                    frequency_hz,
                    seed,
                } => {
                    let x = time_s * frequency_hz;
                    check(x.is_finite(), "invalid curve noise")?;
                    let ix = x.floor() as i64;
                    let t = x - x.floor();
                    let f = t * t * (3. - 2. * t);
                    offset += amplitude
                        * ((1. - f) * noise(ix, seed) + f * noise(ix.wrapping_add(1), seed));
                }
            }
        }

        let result = sample(k, time) + offset;
        check(result.is_finite() && time.is_finite(), "curve overflow")?;
        Ok(result)
    }
}

/// Evaluate one sample. Use [CurveSampler] when sampling the same curve often.
pub fn evaluate_fcurve(curve: &AnimationCurve, time_s: f32) -> Result<f32> {
    CurveSampler::new(curve)?.sample(time_s)
}

/// Convert blocked poses to eased splines. Preserve all authored keys (including
/// anticipation and follow-through poses) and any explicit artist handles.
/// Time offset allows delayed secondary channels on children of the same rig.
pub fn spline_blocking(curve: &AnimationCurve, delay_s: f32) -> Result<AnimationCurve> {
    evaluate_fcurve(curve, delay_s)?;
    let mut out = curve.clone();
    for k in &mut out.keys {
        k.time_s += delay_s;
        k.interpolation = CurveInterpolation::Bezier;
        for h in [&mut k.in_handle, &mut k.out_handle].into_iter().flatten() {
            h.x += delay_s;
        }
    }
    evaluate_fcurve(&out, 0.)?;
    Ok(out)
}

/// Generate a pose-block envelope with counter-motion and a damped settle.
/// Times are seconds. Value overshoot is proportional to the signed excursion.
pub fn action_envelope(
    start: f32,
    end: f32,
    duration_s: f32,
    delay_s: f32,
    anticipation: f32,
    overshoot: f32,
) -> Result<AnimationCurve> {
    check(
        duration_s > 0. && anticipation >= 0. && overshoot >= 0.,
        "invalid action envelope",
    )?;
    let d = end - start;
    let keys = [
        (0., start),
        (0.18, start - anticipation * d),
        (0.66, end + overshoot * d),
        (0.85, end - 0.25 * overshoot * d),
        (1., end),
    ]
    .into_iter()
    .map(|(t, value)| CurveKey {
        time_s: delay_s + duration_s * t,
        value,
        interpolation: CurveInterpolation::Stepped,
        in_handle: None,
        out_handle: None,
    })
    .collect();
    let out = AnimationCurve {
        keys,
        modifiers: vec![],
    };
    evaluate_fcurve(&out, 0.)?;
    Ok(out)
}

/// Driver inputs are scalar controls; curve output is an angle in radians.
/// Compose independent drivers in input order, with the usual FK joint limits.
pub fn apply_action_constraints(
    s: &Skeleton,
    pose: &BonePose,
    actions: &[ActionConstraint],
    inputs: &BTreeMap<String, f32>,
) -> Result<BonePose> {
    let mut out = pose.clone();
    for a in actions {
        let x = inputs
            .get(&a.driver)
            .ok_or_else(|| ForgeError(format!("missing driver {}", a.driver)))?;
        let q = Quat::from_axis_angle(a.axis.vector(), evaluate_fcurve(&a.angle, *x)?);
        let e = out.entry(a.target_bone.clone()).or_insert(Quat::IDENTITY);
        *e = (*e * q).normalize();
    }
    for (name, q) in &mut out {
        let i = s
            .bone_index(name)
            .ok_or_else(|| ForgeError("unknown driver target".into()))?;
        *q = crate::rig::bounded(*q, s.bones[i].limits)?;
    }
    pose_world_matrices(s, &out)?;
    Ok(out)
}

/// Local TRS channels relative to bind. Returned transforms are world matrices
/// in parent-first skeleton order; a child's delay belongs to its own channels.
pub fn authored_pose(s: &Skeleton, clip: &AuthoredCurveClip, time_s: f32) -> Result<Vec<Mat4>> {
    let (sk, pose) = local_channels(s, clip, time_s)?;
    pose_world_matrices(&sk, &pose)
}

fn local_channels(
    s: &Skeleton,
    clip: &AuthoredCurveClip,
    time_s: f32,
) -> Result<(Skeleton, BonePose)> {
    check(
        time_s.is_finite() && clip.duration_s.is_finite() && clip.duration_s >= 0.,
        "invalid clip time",
    )?;
    let mut sk = s.clone();
    let mut r = vec![Vec3::ZERO; s.bones.len()];
    let mut mask = vec![0u16; s.bones.len()];
    for binding in &clip.bindings {
        let i = sk
            .bone_index(&binding.target)
            .ok_or_else(|| ForgeError("unknown animation target".into()))?;
        let x = evaluate_fcurve(&binding.curve, time_s)?;
        let t = &mut sk.bones[i].bind;
        let (group, axis) = match binding.channel {
            AnimationCurveChannel::Translation { axis } => {
                t.translation += axis.vector() * x;
                (0, axis)
            }
            AnimationCurveChannel::Rotation { axis } => {
                r[i] += axis.vector() * x;
                (1, axis)
            }
            AnimationCurveChannel::Scale { axis } => {
                t.scale *= Vec3::ONE + axis.vector() * (x - 1.);
                (2, axis)
            }
        };
        let bit = 1 << (3 * group + axis.vector().max_position());
        check(mask[i] & bit == 0, "duplicate animation channel")?;
        mask[i] |= bit;
    }
    let pose = sk
        .bones
        .iter()
        .zip(r)
        .map(|(b, v)| {
            (
                b.name.clone(),
                Quat::from_euler(glam::EulerRot::XYZ, v.x, v.y, v.z),
            )
        })
        .collect();
    Ok((sk, pose))
}

/// Z-up constraint frame. During contact pin XY if an anchor was supplied;
/// outside the contact interval the floor remains a unilateral collision plane.
pub fn lock_floor_contact(p: Vec3, c: &FloorContactConstraint, time_s: f32) -> Result<Vec3> {
    check(
        p.is_finite()
            && time_s.is_finite()
            && c.floor_z.is_finite()
            && c.start_s.is_finite()
            && c.end_s.is_finite()
            && c.start_s <= c.end_s
            && c.anchor.is_none_or(|q| q.is_finite()),
        "invalid floor contact",
    )?;
    let mut out = p;
    let floor = c.floor_z.max(0.);
    if (c.start_s..=c.end_s).contains(&time_s) {
        out = c.anchor.unwrap_or(p);
        out.z = floor;
    } else {
        out.z = out.z.max(floor);
    }
    Ok(out)
}

/// Lock contact bones in a world frame without rotating the scene. Each
/// contact moves its own subtree; a final root offset protects the entire
/// deformed sole against floor penetration, even between plant windows.
fn deform_contacts(
    doc: &RigDocument,
    mut world: Vec<Mat4>,
    contacts: &[FloorContactConstraint],
    time_s: f32,
    mode: SkinningMode,
) -> Result<Scene> {
    let mut order = Vec::new();
    let mut floor = 0f32;
    for c in contacts {
        c.validate()?;
        let i = doc
            .skeleton
            .bone_index(&c.bone)
            .ok_or_else(|| ForgeError("unknown contact bone".into()))?;
        floor = floor.max(c.floor_engine_y());
        order.push((i, c));
    }
    order.sort_by_key(|p| p.0);
    for (i, c) in order {
        let p = world[i].w_axis.truncate();
        let target = lock_floor_contact(FloorContactConstraint::engine_to_authored(p), c, time_s)?;
        let translation =
            Mat4::from_translation(FloorContactConstraint::authored_to_engine(target) - p);
        let mut selected = vec![false; world.len()];
        for j in i..world.len() {
            selected[j] = i == j || doc.skeleton.bones[j].parent.is_some_and(|p| selected[p]);
            if selected[j] {
                world[j] = translation * world[j];
            }
        }
    }
    let mut scene = crate::rig::skin_world(doc, &world, mode)?;
    if !contacts.is_empty() {
        let mut min_y = f32::INFINITY;
        for part in &scene.parts {
            let mat = scene.world_matrix(&part.id)?;
            for &v in &part.mesh.positions {
                min_y = min_y.min(mat.transform_point3(v).y);
            }
        }
        if min_y < floor {
            for p in &mut scene.parts {
                if p.parent.is_none() {
                    p.transform.translation.y += floor - min_y;
                }
            }
        }
    }
    Ok(scene)
}
pub fn apply_floor_contacts(
    doc: &RigDocument,
    pose: &BonePose,
    contacts: &[FloorContactConstraint],
    time_s: f32,
) -> Result<Scene> {
    apply_floor_contacts_with_mode(doc, pose, contacts, time_s, SkinningMode::LinearBlend)
}

/// Contact projection followed by either linear or dual-quaternion skinning.
pub fn apply_floor_contacts_with_mode(
    doc: &RigDocument,
    pose: &BonePose,
    contacts: &[FloorContactConstraint],
    time_s: f32,
    mode: SkinningMode,
) -> Result<Scene> {
    deform_contacts(
        doc,
        pose_world_matrices(&doc.skeleton, pose)?,
        contacts,
        time_s,
        mode,
    )
}
pub fn sample_authored_clip_scene(
    doc: &RigDocument,
    clip: &AuthoredCurveClip,
    contacts: &[FloorContactConstraint],
    time_s: f32,
) -> Result<Scene> {
    sample_authored_clip_scene_with_mode(doc, clip, contacts, time_s, SkinningMode::LinearBlend)
}

/// Preserve cross sections under twist with dual quaternions for rigid
/// joint matrices. Use linear blending when the clip animates scale.
pub fn sample_authored_clip_scene_with_mode(
    doc: &RigDocument,
    clip: &AuthoredCurveClip,
    contacts: &[FloorContactConstraint],
    time_s: f32,
    mode: SkinningMode,
) -> Result<Scene> {
    deform_contacts(
        doc,
        authored_pose(&doc.skeleton, clip, time_s)?,
        contacts,
        time_s,
        mode,
    )
}

/// Evaluate authored local channels first, refine all effectors jointly,
/// then enforce contacts and deform once. Residuals describe the IK solve
/// before any additional floor offset or subtree contact lock.
pub fn sample_ik_clip_scene(
    doc: &RigDocument,
    clip: &AuthoredCurveClip,
    chains: &[IkChain],
    contacts: &[FloorContactConstraint],
    time_s: f32,
    mode: SkinningMode,
) -> Result<(Scene, crate::MultiIkSolution)> {
    let (sk, pose) = local_channels(&doc.skeleton, clip, time_s)?;
    let solution = crate::solve_ik_chains(&sk, chains, &pose)?;
    let world = pose_world_matrices(&sk, &solution.pose)?;
    let scene = deform_contacts(doc, world, contacts, time_s, mode)?;
    Ok((scene, solution))
}
