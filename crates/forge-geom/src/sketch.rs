//! Freehand ribbon and tube authoring. All inputs/outputs share mesh-local metres.
use crate::{check, finite, sketch_to_mesh, SculptBvh, SurfaceHit, LIMIT};
use forge_core::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SketchProjection {
    Nearest,
    /// One-sided search along this vector. A miss never silently falls back to a
    /// different shell. Supply a guide in front of the intended surface.
    Ray(Vec3),
}

pub fn snap_sketch3d(
    stroke: &Sketch3DStroke,
    surface: &SculptBvh,
    projection: SketchProjection,
    max_distance_m: f32,
    normal_offset_m: f32,
) -> Result<(Sketch3DStroke, Vec<SurfaceHit>)> {
    stroke.validate()?;
    check(
        finite(max_distance_m)
            && normal_offset_m.is_finite()
            && normal_offset_m.abs() <= max_distance_m
            && stroke.points.len() <= LIMIT / stroke.radial_segments,
        "invalid sketch projection bounds",
    )?;
    let mut out = stroke.clone();
    let mut hits = Vec::with_capacity(stroke.points.len());
    for p in &mut out.points {
        let hit = match projection {
            SketchProjection::Nearest => surface.closest(*p),
            SketchProjection::Ray(d) => surface.raycast(*p, d),
        }
        .filter(|h| h.distance <= max_distance_m)
        .ok_or_else(|| {
            ForgeError("sketch projection missed surface or exceeded distance".into())
        })?;
        *p = hit.position + hit.normal * normal_offset_m;
        hits.push(hit);
    }
    out.validate()?;
    Ok((out, hits))
}

/// Centripetal Catmull-Rom interpolation with extrapolated end tangents.
/// Keeps every original control point. Snap AFTER interpolating, never after
/// sweeping (which would flatten a solid sweep against a sheet).
pub fn resample_sketch3d(stroke: &Sketch3DStroke, subdivisions: usize) -> Result<Sketch3DStroke> {
    stroke.validate()?;
    let n = stroke.points.len();
    check(
        (1..=128).contains(&subdivisions)
            && (n - 1).saturating_mul(subdivisions) < LIMIT / (2 * stroke.radial_segments),
        "invalid sketch subdivision budget",
    )?;
    let p = &stroke.points;
    let mut out = Vec::with_capacity((n - 1) * subdivisions + 1);
    for i in 0..n - 1 {
        let b = p[i].as_dvec3();
        let c = p[i + 1].as_dvec3();
        let a = if i == 0 {
            2. * b - c
        } else {
            p[i - 1].as_dvec3()
        };
        let d = p.get(i + 2).map_or(2. * c - b, |q| q.as_dvec3());
        let (u, v, w) = (
            a.distance(b).sqrt(),
            b.distance(c).sqrt(),
            c.distance(d).sqrt(),
        );
        out.push(p[i]);
        for j in 1..subdivisions {
            let t = v * j as f64 / subdivisions as f64;
            let ab = a.lerp(b, (t + u) / u);
            let bc = b.lerp(c, t / v);
            let cd = c.lerp(d, (t - v) / w);
            let left = ab.lerp(bc, (t + u) / (u + v));
            let right = bc.lerp(cd, t / (v + w));
            out.push(left.lerp(right, t / v).as_vec3());
        }
    }
    out.push(*p.last().unwrap());
    let s = Sketch3DStroke {
        points: out,
        ..stroke.clone()
    };
    s.validate()?;
    Ok(s)
}

/// The stroke radius is the half-width. Build an octagonal bevel on the
/// cross-section for a closed double-sided strip rather than a zero-area sheet.
pub fn sketch_ribbon(stroke: &Sketch3DStroke, thickness_m: f32, width_axis: Vec3) -> Result<Mesh> {
    let w = stroke.radius_m;
    let h = 0.5 * thickness_m;
    check(
        finite(h) && h < w && width_axis.is_finite(),
        "invalid ribbon width, thickness or axis",
    )?;
    let bevel = h * 0.42;
    let profile = vec![
        Vec2::new(w - bevel, h),
        Vec2::new(-w + bevel, h),
        Vec2::new(-w, h - bevel),
        Vec2::new(-w, -h + bevel),
        Vec2::new(-w + bevel, -h),
        Vec2::new(w - bevel, -h),
        Vec2::new(w, -h + bevel),
        Vec2::new(w, h - bevel),
    ];
    crate::shapes::sketch_profile(stroke, profile, Some(width_axis))
}

pub fn sketch_spline_tube(stroke: &Sketch3DStroke, subdivisions: usize) -> Result<Mesh> {
    sketch_to_mesh(&resample_sketch3d(stroke, subdivisions)?)
}
