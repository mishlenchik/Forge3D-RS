//! Stateless modifier evaluation. Inputs remain the source of truth: changing
//! order, removing a modifier or editing a parameter never edits base vertices.
use super::*;
use crate::topology::{normal, shade, shade_weighted};
use forge_core::Quat;
use std::collections::HashMap;

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ModifierStack {
    pub modifiers: Vec<Modifier>,
}
impl ModifierStack {
    pub fn evaluate(&self, base: &Mesh) -> Result<Mesh> {
        topology::check_mesh(base)?;
        check(self.modifiers.len() <= 256, "stack exceeds 256 modifiers")?;
        self.modifiers
            .iter()
            .enumerate()
            .try_fold(base.clone(), |m, (i, op)| {
                apply_modifier(&m, op).map_err(|e| ForgeError(format!("modifier {i}: {e}")))
            })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum Axis {
    X,
    #[default]
    Y,
    Z,
}
impl Axis {
    pub fn index(self) -> usize {
        self as usize
    }
    pub fn vector(self) -> Vec3 {
        [Vec3::X, Vec3::Y, Vec3::Z][self.index()]
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct EdgeWeight {
    pub edge: [u32; 2],
    pub weight: f32,
}

fn cosine(degrees: f32) -> Result<f32> {
    check(
        (0.0..=180.).contains(&degrees),
        "angle must be 0..180 degrees",
    )?;
    Ok(degrees.to_radians().cos())
}
pub fn auto_smooth(m: &Mesh, angle_degrees: f32) -> Result<Mesh> {
    shade(m, NormalMode::AngleWeighted, Some(cosine(angle_degrees)?))
}
pub fn weighted_normals(m: &Mesh, angle_degrees: f32) -> Result<Mesh> {
    shade_weighted(m, cosine(angle_degrees)?)
}

pub(super) fn shell_offsets(
    t: &HalfEdgeMesh,
    thickness: f32,
    positions: &mut Vec<Vec3>,
    mut visit: impl FnMut(usize, usize, Vec3, Vec3) -> Result<()>,
) -> Result<()> {
    let m = &t.mesh;
    check(
        finite(thickness.abs()),
        "solidify requires nonzero thickness",
    )?;
    check(m.positions.len() <= LIMIT / 2, "solidify exceeds budget")?;
    let base = positions.len();
    let mut normals = vec![Vec3::ZERO; m.positions.len()];
    let mut count = vec![0usize; m.positions.len()];
    for f in &m.faces {
        let n = normal(m, f);
        for &i in f {
            normals[i as usize] += n;
            count[i as usize] += 1;
        }
    }
    // Even-thickness miter. Project the bisector back onto the local mean
    // plane to keep a corner's normal thickness equal to a flat region's.
    for (i, &v) in m.positions.iter().enumerate() {
        let n = normals[i] / count[i] as f32;
        check(n.length_squared() > 1e-8, "undefined shell direction")?;
        positions.push(v - thickness * n / n.length_squared());
    }
    for (fi, f) in m.faces.iter().enumerate() {
        for (i, (a, b)) in edges(f).enumerate() {
            let after = positions[base + b as usize] - positions[base + a as usize];
            visit(fi, i, point(m, b) - point(m, a), after)?;
        }
    }
    Ok(())
}

pub(crate) fn solidify(t: &HalfEdgeMesh, thickness: f32, fill: bool) -> Result<Mesh> {
    let m = &t.mesh;
    let mut out = m.clone();
    shell_offsets(t, thickness, &mut out.positions, |_, _, before, after| {
        check(
            before.dot(after) > 0.,
            "solidify inverts an edge; reduce thickness",
        )
    })?;
    let k = m.positions.len() as u32;
    for f in &m.faces {
        out.faces.push(f.iter().rev().map(|i| i + k).collect());
    }
    if fill {
        for h in &t.half_edges {
            if h.twin.is_none() {
                let a = h.origin;
                let b = t.half_edges[h.next].origin;
                out.faces.push(vec![b, a, a + k, b + k]);
            }
        }
    }
    if thickness < 0. {
        for f in &mut out.faces {
            f.reverse()
        }
    }
    Ok(out)
}

/// Bisect a straddling source, otherwise retain its original side. Snap seam
/// endpoints first; crossing edges are keyed once for both adjacent faces.
pub(crate) fn mirror(m: &Mesh, axis: Axis, plane: f32, weld: f32) -> Result<Mesh> {
    check(
        plane.is_finite() && weld.is_finite() && weld >= 0.,
        "invalid mirror plane/weld",
    )?;
    let k = axis.index();
    let side = if m.positions.iter().any(|p| p[k] > plane + weld) {
        1.
    } else {
        -1.
    };
    let mut out = m.clone();
    out.faces.clear();
    for v in &mut out.positions {
        if (v[k] - plane).abs() <= weld {
            v[k] = plane
        }
    }
    if out.positions.iter().all(|v| v[k] == plane) {
        return Ok(m.clone());
    }
    let mut crossing = HashMap::new();
    for f in &m.faces {
        if f.iter().all(|&v| point(&out, v)[k] == plane) {
            continue;
        }
        let mut clipped = vec![];
        for (a, b) in edges(f) {
            let (p, q) = (point(&out, a), point(&out, b));
            let (x, y) = ((p[k] - plane) * side, (q[k] - plane) * side);
            if x >= 0. {
                clipped.push(a)
            }
            if x * y < 0. {
                let mut v = p.lerp(q, x / (x - y));
                v[k] = plane;
                clipped.push(
                    *crossing
                        .entry(pair(a, b))
                        .or_insert_with(|| vertex(&mut out, v)),
                );
            }
        }
        if clipped.len() >= 3 {
            out.faces.push(clipped)
        }
    }
    super::operators::compact(&mut out);
    let mut copy = vec![];
    for i in 0..out.positions.len() {
        let mut v = out.positions[i];
        if v[k] == plane {
            copy.push(i as u32)
        } else {
            v[k] = 2. * plane - v[k];
            copy.push(vertex(&mut out, v))
        }
    }
    for i in 0..out.faces.len() {
        let f = out.faces[i]
            .iter()
            .rev()
            .map(|&v| copy[v as usize])
            .collect();
        out.faces.push(f);
    }
    Ok(out)
}
pub(crate) fn array(
    m: &Mesh,
    count: u32,
    offset: Vec3,
    axis: Option<Axis>,
    angle: f32,
    center: Vec3,
) -> Result<Mesh> {
    check(
        count > 0
            && count <= 10000
            && m.positions.len().saturating_mul(count as usize) <= LIMIT
            && m.faces.len().saturating_mul(count as usize) <= LIMIT,
        "invalid array count or exceeded mesh budget",
    )?;
    check(
        angle.is_finite() && offset.is_finite() && center.is_finite(),
        "invalid array parameters",
    )?;
    check(
        count == 1 || offset != Vec3::ZERO || (axis.is_some() && angle != 0.),
        "all array copies coincide",
    )?;
    let mut out = Mesh::default();
    let step = angle.to_radians() / count as f32;
    for i in 0..count {
        let start = out.positions.len() as u32;
        let q = axis
            .map(|a| Quat::from_axis_angle(a.vector(), step * i as f32))
            .unwrap_or(Quat::IDENTITY);
        for &p in &m.positions {
            let v = if axis.is_some() && i != 0 {
                q * (p - center) + center
            } else {
                p
            };
            out.positions.push(v + i as f32 * offset)
        }
        out.normals.extend(m.normals.iter().map(|&n| q * n));
        out.uvs.extend_from_slice(&m.uvs);
        out.faces.extend(
            m.faces
                .iter()
                .map(|f| f.iter().map(|v| v + start).collect()),
        );
    }
    // A linear array often uses exactly one width as offset. Remove coincident
    // internal caps only when their complete boundary and winding agree.
    let mut pairs: HashMap<Vec<[u32; 3]>, usize> = HashMap::new();
    let mut keep = vec![true; out.faces.len()];
    for (i, f) in out.faces.iter().enumerate() {
        let mut key: Vec<_> = f
            .iter()
            .map(|&v| {
                point(&out, v)
                    .to_array()
                    .map(|x| if x == 0. { 0 } else { x.to_bits() })
            })
            .collect();
        key.sort_unstable();
        if let Some(j) = pairs.remove(&key) {
            check(
                normal(&out, f).dot(normal(&out, &out.faces[j])) < -0.99999,
                "array surfaces overlap",
            )?;
            keep[i] = false;
            keep[j] = false;
        } else {
            pairs.insert(key, i);
        }
    }
    // Disjoint copies retain authored seams, weighted normals and UVs.
    if keep.iter().all(|&v| v) {
        return Ok(out);
    }
    out.normals.clear();
    out.uvs.clear();
    let mut it = keep.into_iter();
    out.faces.retain(|_| it.next().unwrap());
    super::operators::compact(&mut out);
    Ok(out)
}

/// Per-half-edge setbacks. A zero width leaves the edge unsplit; the two
/// incident faces share its trimmed endpoints. This permits one-edge
/// chamfers, feature-only rims and weighted transitions without T-junctions.
pub(super) struct LimitedLayout {
    out: Mesh,
    widths: Vec<f32>,
    corners: Vec<[u32; 2]>,
}

impl LimitedLayout {
    pub fn directions(&self, t: &HalfEdgeMesh, i: usize) -> (Vec3, Vec3) {
        let h = &t.half_edges[i];
        let next = &t.half_edges[h.next];
        let before = point(&t.mesh, next.origin) - point(&t.mesh, h.origin);
        let after =
            point(&self.out, self.corners[h.next][0]) - point(&self.out, self.corners[i][1]);
        (before, after)
    }
}

/// Resolve edge weights, miters and tips once. The same layout drives
/// geometric clearance checks and actual polygon emission.
pub(super) fn limited_layout(
    t: &HalfEdgeMesh,
    width: f32,
    angle: f32,
    weights: &[EdgeWeight],
) -> Result<Option<LimitedLayout>> {
    check(
        finite(width) && t.closed(),
        "limited bevel needs positive width and a closed mesh",
    )?;
    let threshold = cosine(angle)?;
    let es = &t.half_edges;
    let m = &t.mesh;
    let mut selection = HashMap::new();
    for &EdgeWeight {
        edge: [a, b],
        weight,
    } in weights
    {
        check(
            (a.max(b) as usize) < t.source_vertices.len() && (0.0..=1.).contains(&weight),
            "invalid bevel weight or endpoint",
        )?;
        let key = pair(t.source_vertices[a as usize], t.source_vertices[b as usize]);
        check(
            selection.insert(key, weight).is_none(),
            "duplicate edge weight",
        )?;
    }
    let normals: Vec<_> = m.faces.iter().map(|f| normal(m, f)).collect();
    let mut widths = vec![0.; es.len()];
    for (i, h) in es.iter().enumerate() {
        let j = h.twin.unwrap();
        if i > j {
            continue;
        }
        let key = pair(h.origin, es[j].origin);
        let w = selection
            .remove(&key)
            .unwrap_or(if weights.is_empty() { 1. } else { 0. });
        if normals[h.face].dot(normals[es[j].face]) < threshold {
            widths[i] = width * w;
            widths[j] = widths[i];
        }
    }
    check(
        selection.is_empty(),
        "bevel weight references a missing edge",
    )?;
    if widths.iter().all(|&v| v == 0.) {
        return Ok(None);
    }
    let mut out = Mesh {
        positions: m.positions.clone(),
        ..Default::default()
    };
    let mut distances = vec![0f32; es.len()];
    let mut inner = vec![None; es.len()];
    for (i, h) in es.iter().enumerate() {
        let (a, b) = (widths[h.prev], widths[i]);
        if a == 0. && b == 0. {
            continue;
        }
        let p = point(m, h.origin);
        let incoming = (p - point(m, es[h.prev].origin)).normalize();
        let outgoing = (point(m, es[h.next].origin) - p).normalize();
        let n = normals[h.face];
        let sine = incoming.cross(outgoing).dot(n);
        check(sine > 1e-6, "invalid bevel corner: requires convex faces")?;
        if a > 0. && b > 0. {
            let shift = (outgoing * a - incoming * b) / sine;
            inner[i] = Some(vertex(&mut out, p + shift));
        } else {
            let j = if a > 0. { i } else { es[h.prev].twin.unwrap() };
            distances[j] = distances[j].max(a.max(b) / sine);
        }
    }
    let mut tips = Vec::with_capacity(es.len());
    for (i, h) in es.iter().enumerate() {
        let p = point(m, h.origin);
        let dir = point(m, es[h.next].origin) - p;
        tips.push(if distances[i] == 0. {
            h.origin
        } else {
            vertex(&mut out, p + dir.normalize() * distances[i])
        });
    }
    let mut corners = Vec::with_capacity(es.len());
    for (i, h) in es.iter().enumerate() {
        let (a, b) = (tips[es[h.prev].twin.unwrap()], tips[i]);
        corners.push(if let Some(v) = inner[i] {
            [v, v]
        } else if widths[h.prev] > 0. {
            [b, b]
        } else if widths[i] > 0. {
            [a, a]
        } else {
            [a, b]
        });
    }
    Ok(Some(LimitedLayout {
        out,
        widths,
        corners,
    }))
}

pub(crate) fn limited(
    t: &HalfEdgeMesh,
    width: f32,
    angle: f32,
    weights: &[EdgeWeight],
) -> Result<Mesh> {
    let Some(mut layout) = limited_layout(t, width, angle, weights)? else {
        return Ok(t.mesh.clone());
    };
    let es = &t.half_edges;
    let m = &t.mesh;
    for (fi, f) in m.faces.iter().enumerate() {
        let mut poly = vec![];
        for j in 0..f.len() {
            let i = t.face_heads[fi] + j;
            let [a, b] = layout.corners[i];
            poly.push(a);
            if b != a {
                poly.push(b);
            }
            let (before, after) = layout.directions(t, i);
            check(before.dot(after) > 0., "bevel exceeds edge clearance")?;
        }
        layout.out.faces.push(poly);
    }
    let LimitedLayout {
        mut out,
        widths,
        corners,
    } = layout;
    for (i, h) in es.iter().enumerate() {
        let j = h.twin.unwrap();
        if widths[i] > 0. && i < j {
            out.faces.push(vec![
                corners[h.next][0],
                corners[i][1],
                corners[es[j].next][0],
                corners[j][1],
            ])
        }
    }
    for &first in &t.vertex_heads {
        let mut cap = vec![];
        let mut i = first;
        loop {
            cap.extend([corners[i][1], corners[i][0]]);
            i = es[es[i].prev].twin.unwrap();
            if i == first {
                break;
            }
        }
        cap.dedup();
        if cap.first() == cap.last() {
            cap.pop();
        }
        if cap.len() >= 3 {
            out.faces.push(cap)
        }
    }
    super::operators::compact(&mut out);
    Ok(out)
}
