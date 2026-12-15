use super::*;
use crate::topology::{convexify, shade};
use forge_core::Quat;
use std::{
    collections::HashMap,
    f32::consts::{PI, TAU},
};

fn budget(rows: usize, columns: usize) -> Result<()> {
    check(
        rows.saturating_mul(columns) <= LIMIT / 2,
        "primitive exceeds mesh budget",
    )
}
fn circle_count(n: u32) -> Result<()> {
    check((3..=4096).contains(&n), "radial segments must be 3..4096")
}

/// Mesh an open, object-local 3D polyline in metres, not a texture stroke.
/// Use the kernel's parallel-transport sweep with a regular polygon profile,
/// closed end caps and angle-weighted normals. Never bridge a reversal or
/// locally fold through a short inner bend. As for Sweep, nonlocal crossings
/// are not Boolean-unioned; use a simple stroke for a printable solid.
pub fn sketch_to_mesh(stroke: &forge_core::Sketch3DStroke) -> Result<Mesh> {
    stroke.validate()?;
    let n = stroke.radial_segments;
    budget(stroke.points.len(), n)?;
    let profile = (0..n)
        .map(|j| Vec2::from_angle(TAU * j as f32 / n as f32) * stroke.radius_m)
        .collect();
    sketch_profile(stroke, profile, None)
}
pub(super) fn sketch_profile(
    stroke: &forge_core::Sketch3DStroke,
    profile: Vec<Vec2>,
    width: Option<Vec3>,
) -> Result<Mesh> {
    stroke.validate()?;
    let path = &stroke.points;
    let bound = profile.iter().map(|v| v.length()).fold(0f32, f32::max);
    budget(path.len(), profile.len())?;
    check(path[0] != path[path.len() - 1], "expected open sketch")?;
    // A radius-r tube turning by theta consumes up to r*tan(theta/2)
    // of its inner segment at the bend. Check both ends of each segment.
    let mut previous = 0.;
    for (i, pair) in path.windows(2).enumerate() {
        let step = pair[1].as_dvec3() - pair[0].as_dvec3();
        let next = if let Some(p) = path.get(i + 2) {
            let a = step.normalize();
            let b = (p.as_dvec3() - pair[1].as_dvec3()).normalize();
            let denom = 1. + a.dot(b);
            check(denom > 1e-6, "sketch reverses direction")?;
            f64::from(bound) * a.cross(b).length() / denom
        } else {
            0.
        };
        check(
            step.length() > previous + next,
            "sketch radius exceeds bend clearance",
        )?;
        previous = next;
    }
    let mut m = sweep(&profile, path, width)?;
    convexify(&mut m)?;
    let volume = signed_volume(&m);
    check(
        volume.is_finite() && volume > 0. && crate::is_watertight(&m),
        "invalid closed sketch volume",
    )?;
    shade(&m, NormalMode::AngleWeighted, Some(0.55))
}

/// Build centered analytic primitives or custom profiles in the given coordinates.
pub fn primitive(spec: &Primitive) -> Result<Mesh> {
    use Primitive::*;
    // Check memory bounds before allocating a spatial index. The graph
    // planner already performs the same tests on authored sections.
    match spec {
        Lathe { profile, segments } | LatheOpen { profile, segments } => {
            circle_count(*segments)?;
            budget(profile.len(), *segments as usize)?;
            crate::profile::lathe(profile, matches!(spec, Lathe { .. }))
                .map_err(|e| e.under("/profile"))?;
        }
        Sweep { profile, path } if path.len() >= 2 && profile.len() >= 3 => {
            budget(path.len(), profile.len())?;
            crate::profile::sweep(profile).map_err(|e| e.under("/profile"))?;
        }
        Loft { profiles } if profiles.len() >= 2 => {
            let columns = profiles[0].len();
            budget(profiles.len(), columns)?;
            check(
                profiles.iter().all(|r| r.len() == columns),
                "need equally sized loft profiles",
            )?;
            crate::profile::loft(profiles).map_err(|e| e.under("/profiles"))?;
        }
        _ => {}
    }
    after_profile_check(spec)
}

/// Only for already validated authored profiles. Generated circular and
/// transported rings do not need to repeat an authored-section check.
pub(super) fn after_profile_check(spec: &Primitive) -> Result<Mesh> {
    use Primitive::*;
    let mut m = match *spec {
        Box { size } => {
            check(
                size.is_finite() && size.min_element() > 0.,
                "invalid box size",
            )?;
            let d = size * 0.5;
            // Rings viewed from above; faces 0..5 are bottom, top, +Z, +X, -Z, -X.
            let rings = [-d.y, d.y].map(|y| {
                vec![
                    Vec3::new(-d.x, y, d.z),
                    Vec3::new(d.x, y, d.z),
                    Vec3::new(d.x, y, -d.z),
                    Vec3::new(-d.x, y, -d.z),
                ]
            });
            loft(&rings)?
        }
        UvSphere {
            radius,
            segments,
            rings,
        } => {
            check(
                finite(radius) && (2..=4096).contains(&rings),
                "invalid sphere radius/rings",
            )?;
            let profile: Vec<_> = (0..=rings)
                .map(|i| {
                    let a = PI * i as f32 / rings as f32;
                    Vec2::new(
                        if i == 0 || i == rings {
                            0.
                        } else {
                            radius * a.sin()
                        },
                        -radius * a.cos(),
                    )
                })
                .collect();
            lathe(&profile, segments, false)?
        }
        Icosphere {
            radius,
            subdivisions,
        } => ico(radius, subdivisions)?,
        Cylinder {
            radius,
            height,
            segments,
        }
        | Cone {
            radius,
            height,
            segments,
            ..
        } => {
            let top = if let Cone { top_radius, .. } = *spec {
                top_radius
            } else {
                radius
            };
            check(
                finite(radius) && finite(height) && top.is_finite() && top >= 0.,
                "invalid cylinder/cone dimensions",
            )?;
            lathe(
                &[Vec2::new(radius, -height / 2.), Vec2::new(top, height / 2.)],
                segments,
                false,
            )?
        }
        Torus {
            major_radius,
            minor_radius,
            segments,
            sides,
        } => {
            check(
                finite(major_radius) && finite(minor_radius) && major_radius > minor_radius,
                "expected major radius > minor radius > 0",
            )?;
            circle_count(sides)?;
            let profile: Vec<_> = (0..sides)
                .map(|i| {
                    let a = TAU * i as f32 / sides as f32;
                    Vec2::new(
                        major_radius + minor_radius * a.cos(),
                        minor_radius * a.sin(),
                    )
                })
                .collect();
            lathe(&profile, segments, true)?
        }
        LatheOpen {
            ref profile,
            segments,
        } => {
            check(
                profile.iter().all(|v| v.x > 0.)
                    && profile
                        .first()
                        .zip(profile.last())
                        .is_some_and(|(a, b)| a.y < b.y),
                "open lathe requires positive radii, bottom to top",
            )?;
            let mut open = lathe(profile, segments, false)?;
            open.faces.drain(0..2);
            convexify(&mut open)?;
            return shade(&open, NormalMode::AngleWeighted, Some(0.55));
        }
        Lathe {
            ref profile,
            segments,
        } => lathe(profile, segments, false)?,
        Sweep {
            ref profile,
            ref path,
        } => sweep(profile, path, None)?,
        Loft { ref profiles } => loft(profiles)?,
    };
    convexify(&mut m)?;
    let volume = signed_volume(&m);
    check(volume.is_finite() && volume != 0., "zero-volume primitive")?;
    if volume < 0. {
        for f in &mut m.faces {
            f.reverse()
        }
    }
    check(HalfEdgeMesh::new(&m)?.closed(), "primitive did not close")?;
    match spec {
        Box { .. } => recalculate_normals(&m, NormalMode::Flat),
        UvSphere { .. } | Icosphere { .. } => {
            m.normals = m
                .positions
                .iter()
                .map(|v| v.as_dvec3().normalize().as_vec3())
                .collect();
            Ok(m)
        }
        Torus { major_radius, .. } => {
            m.normals = m
                .positions
                .iter()
                .map(|&v| {
                    let c = Vec3::new(v.x, 0., v.z).normalize() * *major_radius;
                    (v - c).normalize()
                })
                .collect();
            Ok(m)
        }
        _ => shade(&m, NormalMode::AngleWeighted, Some(0.55)),
    }
}

fn bridge(m: &mut Mesh, a: &[u32], b: &[u32]) {
    for i in 0..a.len().max(b.len()) {
        let mut f = vec![a[i % a.len()]];
        if a.len() > 1 {
            f.push(a[(i + 1) % a.len()])
        }
        if b.len() > 1 {
            f.push(b[(i + 1) % b.len()])
        }
        f.push(b[i % b.len()]);
        m.faces.push(f);
    }
}
fn connect(m: &mut Mesh, rings: &[Vec<u32>], closed: bool) {
    let a = &rings[0];
    let b = &rings[rings.len() - 1];
    if closed {
        bridge(m, b, a)
    } else {
        if a.len() > 1 {
            m.faces.push(a.iter().copied().rev().collect())
        }
        if b.len() > 1 {
            m.faces.push(b.clone())
        }
    }
    for w in rings.windows(2) {
        bridge(m, &w[0], &w[1])
    }
}
fn lathe(profile: &[Vec2], segments: u32, closed: bool) -> Result<Mesh> {
    circle_count(segments)?;
    check(
        profile.len() >= 2 && profile.iter().all(|p| p.is_finite() && p.x >= 0.),
        "invalid lathe profile",
    )?;
    check(
        profile[1..profile.len() - 1].iter().all(|v| v.x > 0.),
        "radius zero only allowed at endpoints",
    )?;
    budget(profile.len(), segments as usize)?;
    let mut m = Mesh::default();
    let rings: Vec<Vec<u32>> = profile
        .iter()
        .map(|p| {
            if p.x == 0. {
                return vec![vertex(&mut m, Vec3::Y * p.y)];
            }
            (0..segments)
                .map(|i| {
                    let a = TAU * i as f32 / segments as f32;
                    vertex(&mut m, Vec3::new(p.x * a.cos(), p.y, -p.x * a.sin()))
                })
                .collect()
        })
        .collect();
    connect(&mut m, &rings, closed);
    Ok(m)
}
fn loft(profiles: &[Vec<Vec3>]) -> Result<Mesh> {
    check(
        profiles.len() >= 2
            && profiles[0].len() >= 3
            && profiles.iter().all(|p| p.len() == profiles[0].len()),
        "need >=2 equally sized profiles of >=3 points",
    )?;
    budget(profiles.len(), profiles[0].len())?;
    let mut m = Mesh::default();
    let rings: Vec<Vec<u32>> = profiles
        .iter()
        .map(|ps| ps.iter().map(|&p| vertex(&mut m, p)).collect())
        .collect();
    connect(&mut m, &rings, false);
    Ok(m)
}
fn sweep(profile: &[Vec2], path: &[Vec3], width: Option<Vec3>) -> Result<Mesh> {
    check(
        profile.len() >= 3
            && path.len() >= 2
            && path.iter().all(|v| v.is_finite())
            && profile.iter().all(|v| v.is_finite()),
        "invalid sweep profile or path",
    )?;
    budget(profile.len(), path.len())?;
    let directions: Vec<_> = path
        .windows(2)
        .map(|p| (p[1] - p[0]).normalize_or_zero())
        .collect();
    check(
        !directions.contains(&Vec3::ZERO),
        "repeated sweep path point",
    )?;
    let mut last = directions[0];
    let mut u = if last.x.abs() < 0.95 {
        Vec3::X
    } else {
        Vec3::Y
    };
    if let Some(axis) = width {
        u = (axis - last * axis.dot(last))
            .try_normalize()
            .ok_or_else(|| ForgeError("ribbon width axis parallel to tangent".into()))?;
    }
    let mut rings = Vec::new();
    // Parallel transport avoids arbitrary profile flips near vertical tangents.
    for (i, &p) in path.iter().enumerate() {
        let d = (directions[i.saturating_sub(1)] + directions[i.min(directions.len() - 1)])
            .try_normalize()
            .ok_or_else(|| ForgeError("sweep reverses direction".into()))?;
        u = Quat::from_rotation_arc(last, d) * u;
        u = (u - u.dot(d) * d).normalize();
        let v = d.cross(u);
        rings.push(profile.iter().map(|q| p + q.x * u + q.y * v).collect());
        last = d;
    }
    loft(&rings)
}
fn ico(radius: f32, subdivisions: u32) -> Result<Mesh> {
    check(
        finite(radius) && subdivisions <= 7,
        "expected radius >0 and subdivisions <=7",
    )?;
    let t = (1. + 5f32.sqrt()) / 2.;
    let mut m = Mesh::default();
    for (x, y, z) in [
        (-1., t, 0.),
        (1., t, 0.),
        (-1., -t, 0.),
        (1., -t, 0.),
        (0., -1., t),
        (0., 1., t),
        (0., -1., -t),
        (0., 1., -t),
        (t, 0., -1.),
        (t, 0., 1.),
        (-t, 0., -1.),
        (-t, 0., 1.),
    ] {
        vertex(&mut m, Vec3::new(x, y, z).normalize());
    }
    let mut faces = vec![
        [0, 11, 5],
        [0, 5, 1],
        [0, 1, 7],
        [0, 7, 10],
        [0, 10, 11],
        [1, 5, 9],
        [5, 11, 4],
        [11, 10, 2],
        [10, 7, 6],
        [7, 1, 8],
        [3, 9, 4],
        [3, 4, 2],
        [3, 2, 6],
        [3, 6, 8],
        [3, 8, 9],
        [4, 9, 5],
        [2, 4, 11],
        [6, 2, 10],
        [8, 6, 7],
        [9, 8, 1],
    ];
    for _ in 0..subdivisions {
        let mut ids = HashMap::new();
        let mut mid = |a, b| {
            *ids.entry(pair(a, b)).or_insert_with(|| {
                let p = (point(&m, a) + point(&m, b)).normalize();
                vertex(&mut m, p)
            })
        };
        let mut next = Vec::with_capacity(faces.len() * 4);
        for [a, b, c] in faces {
            let (d, e, f) = (mid(a, b), mid(b, c), mid(c, a));
            next.extend([[a, d, f], [b, e, d], [c, f, e], [d, e, f]]);
        }
        faces = next;
    }
    m.positions.iter_mut().for_each(|v| *v *= radius);
    m.faces = faces.into_iter().map(Vec::from).collect();
    Ok(m)
}
