//! Surface placement works directly on world-space triangles. Pairwise height
//! differences are linear over their projected overlap, so their extrema are
//! attained at projected vertices or edge intersections, not a sampled grid.
use super::*;
use forge_core::{Aabb, Mat4, Scene};
use glam::{DVec2, DVec3};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Socket {
    pub position: Vec3,
    #[serde(default)]
    pub normal: Vec3,
}
pub type Sockets = BTreeMap<String, Socket>;
/// Built-ins are semantic support-plane anchors; face-center anchors need
/// not lie on a concave surface. The flush solver uses the full mesh.
pub fn sockets(m: &Mesh) -> Result<Sockets> {
    let b = m
        .bounds()
        .ok_or_else(|| ForgeError("mesh has no bounds for sockets".into()))?;
    let mut out = Sockets::new();
    for (name, normal) in [
        ("center", Vec3::ZERO),
        ("top", Vec3::Y),
        ("bottom", -Vec3::Y),
        ("left", -Vec3::X),
        ("right", Vec3::X),
        ("front", Vec3::Z),
        ("back", -Vec3::Z),
    ] {
        out.insert(
            name.into(),
            Socket {
                position: b.center() + normal * b.size() * 0.5,
                normal,
            },
        );
    }
    Ok(out)
}
fn geometry<'a>(s: &'a Scene, id: &str) -> Result<&'a Mesh> {
    s.part(id)
        .map(|p| &p.mesh)
        .ok_or_else(|| ForgeError(format!("unknown part {id}")))
}
fn inverse(m: Mat4) -> Result<Mat4> {
    check(
        m.determinant().is_finite() && m.determinant() != 0.,
        "singular transform",
    )?;
    let inv = m.inverse();
    check(inv.is_finite(), "non-finite inverse")?;
    Ok(inv)
}
/// Custom sockets are defined in local coordinates and may override a built-in.
pub fn world_sockets(scene: &Scene, id: &str, custom: &Sockets) -> Result<Sockets> {
    let mat = scene.world_matrix(id)?;
    let normal_matrix = inverse(mat)?.transpose();
    let mut out = sockets(geometry(scene, id)?)?;
    out.extend(custom.clone());
    for (name, socket) in &mut out {
        check(
            !name.trim().is_empty() && socket.position.is_finite() && socket.normal.is_finite(),
            "invalid socket",
        )?;
        socket.position = mat.transform_point3(socket.position);
        socket.normal = normal_matrix
            .transform_vector3(socket.normal)
            .normalize_or_zero();
        check(socket.position.is_finite(), "non-finite socket")?;
    }
    Ok(out)
}
fn translate(scene: &mut Scene, child: &str, target: &str, delta: Vec3) -> Result<()> {
    scene.world_matrix(target)?;
    let mut name = Some(target);
    while let Some(current) = name {
        check(
            current != child,
            "cannot attach part to itself or a descendant",
        )?;
        name = scene.part(current).and_then(|p| p.parent.as_deref());
    }
    let p = scene
        .part(child)
        .ok_or_else(|| ForgeError(format!("missing part {child}")))?;
    let change = if let Some(parent) = &p.parent {
        inverse(scene.world_matrix(parent)?)?.transform_vector3(delta)
    } else {
        delta
    };
    let next = p.transform.translation + change;
    check(next.is_finite(), "invalid placement translation")?;
    scene.part_mut(child).unwrap().transform.translation = next;
    Ok(())
}
/// Align named points. Authored custom points and centers are exact anchors.
/// Directional built-ins additionally enforce first surface contact along
/// the target normal, including off-center contact and inclined surfaces.
pub fn attach_to(
    scene: &mut Scene,
    child: &str,
    child_socket: &str,
    parent: &str,
    parent_socket: &str,
    custom: &BTreeMap<String, Sockets>,
) -> Result<()> {
    let empty = Sockets::new();
    let ca = custom.get(child).unwrap_or(&empty);
    let cb = custom.get(parent).unwrap_or(&empty);
    let resolve = |id: &str, name: &str, extra: &Sockets| {
        world_sockets(scene, id, extra)?
            .get(name)
            .copied()
            .ok_or_else(|| ForgeError(format!("unknown socket {id}.{name}")))
    };
    let a = resolve(child, child_socket, ca)?;
    let b = resolve(parent, parent_socket, cb)?;
    let delta = b.position - a.position;
    if a.normal == Vec3::ZERO
        || b.normal == Vec3::ZERO
        || ca.contains_key(child_socket)
        || cb.contains_key(parent_socket)
    {
        translate(scene, child, parent, delta)
    } else {
        flush(scene, child, parent, b.normal, delta, 0.)
    }
}
fn bounds(scene: &Scene, id: &str) -> Result<Aabb> {
    scene
        .part_world_bounds(id)?
        .ok_or_else(|| ForgeError(format!("empty geometry: {id}")))
}
pub fn align_axis(scene: &mut Scene, child: &str, parent: &str, axis: Axis) -> Result<()> {
    let d = bounds(scene, parent)?.center() - bounds(scene, child)?.center();
    translate(scene, child, parent, axis.vector() * d)
}
pub fn place_on_top_of(scene: &mut Scene, child: &str, parent: &str) -> Result<()> {
    place_flush(scene, child, parent, Axis::Y, true, true, 0.)
}
pub fn place_flush(
    scene: &mut Scene,
    child: &str,
    parent: &str,
    axis: Axis,
    positive: bool,
    center: bool,
    gap: f32,
) -> Result<()> {
    check(gap.is_finite(), "non-finite surface gap")?;
    let delta = if center {
        bounds(scene, parent)?.center() - bounds(scene, child)?.center()
    } else {
        Vec3::ZERO
    };
    flush(
        scene,
        child,
        parent,
        if positive {
            axis.vector()
        } else {
            -axis.vector()
        },
        delta,
        gap,
    )
}

struct Projection {
    triangle: [DVec3; 3],
    lo: DVec3,
    hi: DVec3,
}
fn project(scene: &Scene, id: &str, offset: Vec3, n: Vec3) -> Result<Vec<Projection>> {
    let m = geometry(scene, id)?;
    topology::check_mesh(m)?;
    let world = scene.world_matrix(id)?;
    let x = n.any_orthonormal_vector().as_dvec3();
    let z = n.as_dvec3().normalize();
    let y = z.cross(x);
    let points: Vec<_> = m
        .positions
        .iter()
        .map(|&v| {
            let p = world.transform_point3(v).as_dvec3() + offset.as_dvec3();
            DVec3::new(p.dot(x), p.dot(y), p.dot(z))
        })
        .collect();
    let mut out = vec![];
    for f in m.triangles() {
        let triangle = f.map(|i| points[i as usize]);
        let [a, b, c] = triangle;
        out.push(Projection {
            triangle,
            lo: a.min(b).min(c),
            hi: a.max(b).max(c),
        });
    }
    Ok(out)
}

/// Height at a projected point using triangle barycentric coordinates.
fn height(p: DVec2, [a, b, c]: [DVec3; 3]) -> Option<f64> {
    let (u, v, d) = (b - a, c - a, p - a.truncate());
    let det = u.truncate().perp_dot(v.truncate());
    if det == 0. {
        return None;
    }
    let s = d.perp_dot(v.truncate()) / det;
    let t = u.truncate().perp_dot(d) / det;
    if s >= -1e-10 && t >= -1e-10 && s + t <= 1. + 1e-10 {
        Some(a.z + u.z * s + v.z * t)
    } else {
        None
    }
}
fn clearance(a: [DVec3; 3], b: [DVec3; 3]) -> f64 {
    let mut gap = f64::NEG_INFINITY;
    for p in a {
        if let Some(h) = height(p.truncate(), b) {
            gap = gap.max(p.z - h)
        }
    }
    for p in b {
        if let Some(h) = height(p.truncate(), a) {
            gap = gap.max(h - p.z)
        }
    }
    for i in 0..3 {
        let p = a[i];
        let u = a[(i + 1) % 3] - p;
        for j in 0..3 {
            let q = b[j];
            let v = b[(j + 1) % 3] - q;
            let det = u.truncate().perp_dot(v.truncate());
            if det == 0. {
                continue;
            }
            let d = (q - p).truncate();
            let (s, t) = (
                d.perp_dot(v.truncate()) / det,
                d.perp_dot(u.truncate()) / det,
            );
            if (-1e-10..=1. + 1e-10).contains(&s) && (-1e-10..=1. + 1e-10).contains(&t) {
                gap = gap.max(p.z + s * u.z - q.z - t * v.z);
            }
        }
    }
    gap
}
fn flush(
    scene: &mut Scene,
    child: &str,
    target: &str,
    axis: Vec3,
    delta: Vec3,
    gap: f32,
) -> Result<()> {
    let shift = delta - axis * delta.dot(axis);
    let mut a = project(scene, target, Vec3::ZERO, axis)?;
    let mut b = project(scene, child, shift, axis)?;
    a.sort_by(|p, q| q.hi.z.total_cmp(&p.hi.z));
    b.sort_by(|p, q| p.lo.z.total_cmp(&q.lo.z));
    let mut largest = f64::NEG_INFINITY;
    for p in &a {
        if p.hi.z - b[0].lo.z <= largest {
            break;
        }
        for q in &b {
            if p.hi.z - q.lo.z <= largest {
                break;
            }
            if p.lo.x > q.hi.x || p.lo.y > q.hi.y || p.hi.x < q.lo.x || p.hi.y < q.lo.y {
                continue;
            }
            largest = largest.max(clearance(p.triangle, q.triangle));
        }
    }
    check(
        largest.is_finite(),
        "parts have no overlapping footprint along the chosen axis",
    )?;
    translate(scene, child, target, shift + axis * (largest as f32 + gap))
}
