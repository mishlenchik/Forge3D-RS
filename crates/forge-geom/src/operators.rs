use super::*;
use crate::topology::{convexify, normal, shade};
use std::collections::BTreeSet;

/// All changes are transactional: an invalid selection or failed topology
/// check returns an error without mutating the input. Topology edits clear UVs.
pub fn apply_modifier(m: &Mesh, op: &Modifier) -> Result<Mesh> {
    use Modifier::*;
    if let Normals { mode } = op {
        return recalculate_normals(m, *mode);
    }
    if let Unwrap { mode } = op {
        return unwrap_uv(m, *mode);
    }
    if let WeightedNormals { angle_degrees } = op {
        return weighted_normals(m, *angle_degrees);
    }
    if let AutoSmooth { angle_degrees } = op {
        return auto_smooth(m, *angle_degrees);
    }
    let t = HalfEdgeMesh::new(m)?;
    apply_topological(m, &t, op, stack::ArrayLayout::prepare(m, op)?)
}

/// Apply a topology-changing modifier to the exact input used in planning.
/// Normals and UV-only operators have their own preparation paths above.
pub(super) fn apply_topological(
    m: &Mesh,
    t: &HalfEdgeMesh,
    op: &Modifier,
    array: Option<stack::ArrayLayout>,
) -> Result<Mesh> {
    use Modifier::*;
    let old = &t.mesh;
    let mut new = match op {
        Bevel { width } => bevel(t, *width)?,
        BevelLimited {
            width,
            angle_degrees,
            weights,
        } => stack::limited(t, *width, *angle_degrees, weights)?,
        Solidify {
            thickness,
            fill_rim,
        } => stack::solidify(t, *thickness, *fill_rim)?,
        Mirror { axis, plane, weld } => stack::mirror(old, *axis, *plane, *weld)?,
        Array { .. } => array
            .ok_or_else(|| ForgeError("missing array layout".into()))?
            .build(m),
        WeightedNormals { .. } | AutoSmooth { .. } => unreachable!(),
        ExtrudeFaces { faces, distance } => extrude_faces(t, faces, *distance)?,
        ExtrudeEdges { edges, offset } => extrude_edges(t, edges, *offset)?,
        Inset { faces, amount } => inset(old, faces, *amount)?,
        CatmullClark { levels } | Subdivision { levels } => {
            check(*levels <= 6, "subdivision level exceeds 6")?;
            if *levels == 0 {
                return Ok(m.clone());
            }
            let mut next = subdivide(t)?;
            for _ in 1..*levels {
                next = subdivide(&HalfEdgeMesh::new(&next)?)?
            }
            next
        }
        Noise {
            amplitude,
            frequency,
            seed,
        } => displace(old, *amplitude, *frequency, *seed)?,
        Normals { .. } | Unwrap { .. } => unreachable!(),
    };
    convexify(&mut new)?;
    if t.closed() {
        check(
            is_watertight(&new),
            "operator opened a closed shell or produced invalid topology",
        )?
    }
    if matches!(op, Array { .. }) && !new.normals.is_empty() {
        if !t.closed() {
            HalfEdgeMesh::new(&new)?;
        }
        return Ok(new);
    }
    let crease = match op {
        Bevel { .. } | BevelLimited { .. } => return weighted_normals(&new, 55.),
        Inset { .. } => Some(0.9999),
        CatmullClark { .. } | Subdivision { .. } | Noise { .. } => None,
        _ => Some(0.55),
    };
    shade(&new, NormalMode::AngleWeighted, crease)
}

fn selection(m: &Mesh, faces: &[usize]) -> Result<Vec<bool>> {
    check(!faces.is_empty(), "empty face selection")?;
    let mut mask = vec![false; m.faces.len()];
    for &i in faces {
        check(i < mask.len(), "invalid face index")?;
        mask[i] = true;
    }
    Ok(mask)
}
pub(crate) fn compact(m: &mut Mesh) {
    let mut ids = vec![u32::MAX; m.positions.len()];
    let mut positions = vec![];
    for i in m.faces.iter_mut().flatten() {
        let j = *i as usize;
        if ids[j] == u32::MAX {
            ids[j] = positions.len() as u32;
            positions.push(m.positions[j])
        }
        *i = ids[j];
    }
    m.positions = positions;
}

/// One normal field drives both emission and read-only clearance trials.
/// Visit polygons in construction order, retaining only lifted positions
/// and one cap at a time when the caller does not materialize the result.
pub(super) struct FaceLift<'a> {
    top: &'a HalfEdgeMesh,
    mask: Vec<bool>,
    directions: Vec<Vec3>,
}

impl<'a> FaceLift<'a> {
    pub(super) fn new(top: &'a HalfEdgeMesh, faces: &[usize]) -> Result<Self> {
        let m = &top.mesh;
        let mask = selection(m, faces)?;
        let mut directions = vec![Vec3::ZERO; m.positions.len()];
        let mut active = vec![false; m.positions.len()];
        for (i, f) in m.faces.iter().enumerate() {
            if mask[i] {
                let n = normal(m, f);
                for &p in f {
                    directions[p as usize] += n;
                    active[p as usize] = true;
                }
            }
        }
        for (dir, used) in directions.iter_mut().zip(active) {
            if used {
                *dir = dir
                    .try_normalize()
                    .ok_or_else(|| ForgeError("opposing extrusion normals".into()))?;
            }
        }
        Ok(Self {
            top,
            mask,
            directions,
        })
    }

    pub(super) fn visit(
        &self,
        distance: f32,
        mut polygon: impl FnMut(&Mesh, usize, bool, &[u32]) -> Result<()>,
    ) -> Result<Mesh> {
        let m = &self.top.mesh;
        let mut cloud = Mesh {
            positions: m.positions.clone(),
            ..Mesh::default()
        };
        let mut lifted = vec![u32::MAX; m.positions.len()];
        let mut cap = vec![];
        for (i, f) in m.faces.iter().enumerate() {
            if !self.mask[i] {
                polygon(&cloud, i, false, f)?;
                continue;
            }
            cap.clear();
            for &p in f {
                let entry = &mut lifted[p as usize];
                if *entry == u32::MAX {
                    let dir = self.directions[p as usize];
                    *entry = vertex(&mut cloud, point(m, p) + dir * distance);
                }
                cap.push(*entry);
            }
            polygon(&cloud, i, false, &cap)?;
        }
        let edges = &self.top.half_edges;
        for h in edges {
            if self.mask[h.face] && !h.twin.is_some_and(|j| self.mask[edges[j].face]) {
                let (a, b) = (h.origin, edges[h.next].origin);
                let band = [a, b, lifted[b as usize], lifted[a as usize]];
                polygon(&cloud, h.face, true, &band)?;
            }
        }
        Ok(cloud)
    }
}

fn extrude_faces(t: &HalfEdgeMesh, faces: &[usize], distance: f32) -> Result<Mesh> {
    check(
        distance.is_finite() && distance != 0.,
        "extrusion distance must be finite and nonzero",
    )?;
    let mut polygons = Vec::with_capacity(t.mesh.faces.len());
    let mut out = FaceLift::new(t, faces)?.visit(distance, |_, _, _, f| {
        polygons.push(f.to_vec());
        Ok(())
    })?;
    out.faces = polygons;
    compact(&mut out);
    Ok(out)
}
fn extrude_edges(t: &HalfEdgeMesh, edges: &[[u32; 2]], offset: Vec3) -> Result<Mesh> {
    check(
        !edges.is_empty() && offset.is_finite() && offset != Vec3::ZERO,
        "expected a boundary selection and nonzero offset",
    )?;
    let mut target = BTreeSet::new();
    for &[a, b] in edges {
        check(
            (a.max(b) as usize) < t.source_vertices.len(),
            "invalid edge index",
        )?;
        target.insert(pair(
            t.source_vertices[a as usize],
            t.source_vertices[b as usize],
        ));
    }
    let mut out = t.mesh.clone();
    let mut lifted = vec![None; out.positions.len()];
    for h in &t.half_edges {
        let (a, b) = (h.origin, t.half_edges[h.next].origin);
        if h.twin.is_some() || !target.remove(&pair(a, b)) {
            continue;
        }
        let mut new = |i: u32| {
            *lifted[i as usize].get_or_insert_with(|| vertex(&mut out, point(&t.mesh, i) + offset))
        };
        let (c, d) = (new(a), new(b));
        out.faces.push(vec![b, a, c, d]);
    }
    check(
        target.is_empty(),
        "edge extrusion requires existing boundary edges",
    )?;
    Ok(out)
}

fn offset_ring(m: &Mesh, f: &[u32], amount: f32, out: &mut Mesh) -> Result<Vec<u32>> {
    let first = out.positions.len();
    offset_face(m, f, amount, &mut out.positions, |_, before, after| {
        check(before.dot(after) > 0., "inset/bevel exceeds face clearance")
    })?;
    Ok((first as u32..out.positions.len() as u32).collect())
}

/// Intersect the two offset lines per corner, then inspect each oriented
/// edge. Preflight uses the same f32 positions without allocating faces.
pub(super) fn offset_face(
    m: &Mesh,
    f: &[u32],
    amount: f32,
    positions: &mut Vec<Vec3>,
    mut visit: impl FnMut(usize, Vec3, Vec3) -> Result<()>,
) -> Result<()> {
    check(finite(amount), "expected positive inset/bevel width")?;
    let n = normal(m, f);
    let base = positions.len();
    for i in 0..f.len() {
        let p = point(m, f[i]);
        let a = (p - point(m, f[(i + f.len() - 1) % f.len()])).normalize();
        let b = (point(m, f[(i + 1) % f.len()]) - p).normalize();
        check(
            a.cross(b).dot(n) > 0.,
            "inset/bevel requires convex polygons",
        )?;
        let u = n.cross(a).normalize();
        let v = n.cross(b).normalize();
        let q = p + (u + v) * (amount / (1. + u.dot(v)));
        positions.push(q);
    }
    for (i, (a, b)) in edges(f).enumerate() {
        let after = positions[base + (i + 1) % f.len()] - positions[base + i];
        visit(i, point(m, b) - point(m, a), after)?;
    }
    Ok(())
}

fn inset(m: &Mesh, faces: &[usize], amount: f32) -> Result<Mesh> {
    let mask = selection(m, faces)?;
    let mut out = m.clone();
    for (i, f) in m.faces.iter().enumerate() {
        if !mask[i] {
            continue;
        }
        let inner = offset_ring(m, f, amount, &mut out)?;
        for ((a, b), (c, d)) in edges(f).zip(edges(&inner)) {
            out.faces.push(vec![a, b, d, c]);
        }
        out.faces[i] = inner;
    }
    Ok(out)
}
fn bevel(t: &HalfEdgeMesh, width: f32) -> Result<Mesh> {
    check(t.closed(), "bevel requires closed mesh")?;
    check(t.half_edges.len() <= LIMIT / 2, "bevel budget exceeded")?;
    let mut out = Mesh::default();
    for f in &t.mesh.faces {
        let ring = offset_ring(&t.mesh, f, width, &mut out)?;
        out.faces.push(ring);
    }
    // One offset vertex per half-edge, allocated in face/corner order.
    let es = &t.half_edges;
    for (i, e) in es.iter().enumerate() {
        let j = e.twin.unwrap();
        if i < j {
            out.faces
                .push(vec![e.next as u32, i as u32, es[j].next as u32, j as u32]);
        }
    }
    for &first in &t.vertex_heads {
        let mut f = vec![];
        let mut i = first;
        loop {
            f.push(i as u32);
            i = es[es[i].prev].twin.unwrap();
            if i == first {
                break;
            }
        }
        check(
            f.len() >= 3,
            "bevel requires at least three edges per corner",
        )?;
        out.faces.push(f);
    }
    Ok(out)
}

fn subdivide(t: &HalfEdgeMesh) -> Result<Mesh> {
    let m = &t.mesh;
    let es = &t.half_edges;
    check(es.len() <= LIMIT / 2, "subdivision exceeds mesh budget")?;
    let n = m.positions.len();
    let mut out = Mesh {
        positions: vec![Vec3::ZERO; n],
        ..Default::default()
    };
    let mut fsum = vec![Vec3::ZERO; n];
    let mut rsum = vec![Vec3::ZERO; n];
    let mut degree = vec![0; n];
    let mut open = vec![Vec3::ZERO; n];
    let mut edge_vertex = vec![0; es.len()];
    let centers: Vec<_> = m
        .faces
        .iter()
        .map(|f| {
            let c = f.iter().map(|&i| point(m, i)).sum::<Vec3>() / (f.len() as f32);
            vertex(&mut out, c)
        })
        .collect();
    for (i, h) in es.iter().enumerate() {
        let a = h.origin as usize;
        let b = es[h.next].origin as usize;
        let center = point(&out, centers[h.face]);
        let (p, q) = (m.positions[a], m.positions[b]);
        fsum[a] += center;
        rsum[a] += (p + q) * 0.5;
        degree[a] += 1;
        if let Some(j) = h.twin {
            if i < j {
                let other = point(&out, centers[es[j].face]);
                let v = vertex(&mut out, (p + q + center + other) * 0.25);
                edge_vertex[i] = v;
                edge_vertex[j] = v;
            }
        } else {
            open[a] += (p * 3. + q) * 0.125;
            open[b] += (q * 3. + p) * 0.125;
            edge_vertex[i] = vertex(&mut out, (p + q) * 0.5);
        }
    }
    for i in 0..n {
        let k = degree[i] as f32;
        out.positions[i] = ((fsum[i] + 2. * rsum[i]) / k + (k - 3.) * m.positions[i]) / k;
    }
    for (i, h) in es.iter().enumerate() {
        if h.twin.is_none() {
            for j in [h.origin as usize, es[h.next].origin as usize] {
                out.positions[j] = open[j]
            }
        }
        out.faces.push(vec![
            h.origin,
            edge_vertex[i],
            centers[h.face],
            edge_vertex[h.prev],
        ]);
    }
    Ok(out)
}

pub(super) fn noise(v: Vec3, seed: u32) -> f32 {
    let a = v.floor();
    let u = v - a;
    // Quintic fade gives C2 continuity across lattice cell boundaries.
    let fade = u * u * u * (u * (u * 6. - Vec3::splat(15.)) + Vec3::splat(10.));
    let mut value = 0.;
    for corner in 0..8 {
        let mut h = seed ^ 0x9e3779b9;
        let mut weight = 1.;
        for j in 0..3 {
            let side = (corner >> j) & 1;
            let x = (a[j] as i32).wrapping_add(side) as u32;
            h = (h ^ x.wrapping_mul(0x85ebca6b))
                .rotate_left(13)
                .wrapping_mul(0xc2b2ae35);
            weight *= if side != 0 { fade[j] } else { 1. - fade[j] };
        }
        h = (h ^ (h >> 16)).wrapping_mul(0x7feb352d);
        h = (h ^ (h >> 15)).wrapping_mul(0x846ca68b);
        h ^= h >> 16;
        value += weight * (2. * (h as f32 / u32::MAX as f32) - 1.);
    }
    value
}
fn displace(m: &Mesh, amplitude: f32, frequency: f32, seed: u32) -> Result<Mesh> {
    check(
        finite(frequency) && amplitude.is_finite(),
        "invalid noise parameters",
    )?;
    let mut out = recalculate_normals(m, NormalMode::AngleWeighted)?;
    for (v, &n) in out.positions.iter_mut().zip(&out.normals) {
        let coord = *v * frequency;
        check(
            coord.abs().max_element() < i32::MAX as f32,
            "noise coordinates out of range",
        )?;
        *v += n * noise(coord, seed) * amplitude;
    }
    out.normals.clear();
    Ok(out)
}
