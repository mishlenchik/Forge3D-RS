use super::*;
use glam::DVec3;
pub(crate) mod audit;
mod ears;
use std::collections::{HashMap, HashSet, VecDeque};

pub(super) const MAX_CLIP_CORNERS: usize = 4096;

// A translated, double precision Newell sum avoids cancellation far from origin.
pub(super) fn newell(size: usize, sample: impl Fn(usize) -> DVec3) -> DVec3 {
    let center = sample(0);
    (1..size - 1)
        .map(|i| (sample(i) - center).cross(sample(i + 1) - center))
        .sum()
}
pub(crate) fn area_vector(m: &Mesh, f: &[u32]) -> DVec3 {
    newell(f.len(), |i| point(m, f[i]).as_dvec3())
}

fn strictly_convex(size: usize, sample: impl Fn(usize) -> DVec3, n: DVec3) -> bool {
    (0..size).all(|i| {
        let p = sample(i);
        (sample((i + 1) % size) - p)
            .cross(sample((i + 2) % size) - p)
            .dot(n)
            > 0.
    })
}

/// Cap budgets apply to faces requiring clipping, not the whole profile.
/// Match connect()'s reversed start cap, including the Newell sum's origin.
pub(super) fn exceeds_cap_budget(
    size: usize,
    reversed: bool,
    point: impl Fn(usize) -> Vec3,
) -> bool {
    if size <= MAX_CLIP_CORNERS {
        return false;
    }
    let p = |i| point(if reversed { size - 1 - i } else { i }).as_dvec3();
    let n = newell(size, p).normalize();
    n.is_finite() && !strictly_convex(size, p, n)
}

pub(crate) fn normal(m: &Mesh, f: &[u32]) -> Vec3 {
    area_vector(m, f).normalize_or_zero().as_vec3()
}

/// Oriented volume, with oppositely wound inner shells subtracted. Empty
/// meshes yield zero. Invalid triangle references yield NaN, never a panic.
pub fn signed_volume(mesh: &Mesh) -> f64 {
    let Some(p) = mesh.positions.first() else {
        return 0.;
    };
    let at = |i: u32| {
        mesh.positions
            .get(i as usize)
            .map_or(DVec3::NAN, |q| q.as_dvec3() - p.as_dvec3())
    };
    mesh.triangles()
        .map(|[i, j, k]| at(i).dot(at(j).cross(at(k))))
        .sum::<f64>()
        / 6.
}

pub(crate) fn check_mesh(m: &Mesh) -> Result<()> {
    let n = m.positions.len();
    check(
        n > 0 && n <= LIMIT && !m.faces.is_empty() && m.faces.len() <= LIMIT,
        "empty mesh or mesh budget exceeded",
    )?;
    check(
        m.positions.iter().all(|v| v.is_finite()),
        "non-finite vertex",
    )?;
    check(
        m.uvs.is_empty() || (m.uvs.len() == n && m.uvs.iter().all(|v| v.is_finite())),
        "invalid UV data",
    )?;
    check(
        m.normals.is_empty() || (m.normals.len() == n && m.normals.iter().all(|v| v.is_finite())),
        "invalid normal data",
    )?;
    check(
        m.faces.iter().map(Vec::len).sum::<usize>() <= LIMIT * 6,
        "corner budget exceeded",
    )?;
    for f in &m.faces {
        check(
            f.len() >= 3 && f.iter().all(|&v| (v as usize) < n),
            "invalid polygon indices",
        )?;
        check(area_vector(m, f).length_squared() > 0., "zero area polygon")?;
    }
    Ok(())
}

#[derive(Clone, Debug)]
pub struct HalfEdge {
    pub origin: u32,
    pub face: usize,
    pub next: usize,
    pub prev: usize,
    pub twin: Option<usize>,
}
#[derive(Clone, Debug)]
pub struct HalfEdgeMesh {
    /// Canonical topology; per-corner render attributes remain on the source mesh.
    pub mesh: Mesh,
    pub half_edges: Vec<HalfEdge>,
    pub face_heads: Vec<usize>,
    pub vertex_heads: Vec<usize>,
    pub source_vertices: Vec<u32>,
}
struct Groups(Vec<usize>);
impl Groups {
    fn new(n: usize) -> Self {
        Self((0..n).collect())
    }
    fn find(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }
    fn join(&mut self, i: usize, j: usize) {
        let i = self.find(i);
        let j = self.find(j);
        self.0[i] = j;
    }
}

impl HalfEdgeMesh {
    /// Rejects isolated vertices, duplicate/doubled directed edges, bad winding
    /// and multiple disjoint fans incident to a single vertex (bow-ties).
    pub fn new(input: &Mesh) -> Result<Self> {
        check_mesh(input)?;
        let mut ids = HashMap::new();
        let mut m = Mesh::default();
        let source_vertices: Vec<_> = input
            .positions
            .iter()
            .map(|&p| {
                let key = p.to_array().map(|x| if x == 0. { 0 } else { x.to_bits() });
                *ids.entry(key).or_insert_with(|| vertex(&mut m, p))
            })
            .collect();
        let mut vertex_heads = vec![usize::MAX; m.positions.len()];
        let mut face_heads = Vec::with_capacity(input.faces.len());
        let mut half_edges: Vec<HalfEdge> = Vec::new();
        let mut directed = HashMap::new();
        let mut seen = HashSet::new();
        for (face, idxs) in input.faces.iter().enumerate() {
            let f: Vec<u32> = idxs.iter().map(|&i| source_vertices[i as usize]).collect();
            let first = half_edges.len();
            face_heads.push(first);
            seen.clear();
            for (j, (a, b)) in edges(&f).enumerate() {
                let i = first + j;
                // After welding, adjacent render vertices can name the
                // same position. Their reverse edge would be the not-yet-
                // inserted half-edge itself, never a valid twin.
                check(a != b && seen.insert(a), "polygon repeats a vertex")?;
                check(
                    directed.insert((a, b), i).is_none(),
                    "non-manifold edge or inconsistent winding",
                )?;
                let twin = directed.get(&(b, a)).copied();
                if let Some(t) = twin {
                    half_edges[t].twin = Some(i)
                }
                half_edges.push(HalfEdge {
                    origin: a,
                    face,
                    next: first + (j + 1) % f.len(),
                    prev: first + (j + f.len() - 1) % f.len(),
                    twin,
                });
                vertex_heads[a as usize] = i;
            }
            m.faces.push(f);
        }
        check(!vertex_heads.contains(&usize::MAX), "unused vertex")?;
        let mut fans = Groups::new(half_edges.len());
        for (i, h) in half_edges.iter().enumerate() {
            if let Some(t) = h.twin {
                fans.join(i, half_edges[t].next);
            }
        }
        for (i, h) in half_edges.iter().enumerate() {
            check(
                fans.find(i) == fans.find(vertex_heads[h.origin as usize]),
                "non-manifold vertex fan",
            )?;
        }
        Ok(Self {
            mesh: m,
            half_edges,
            face_heads,
            vertex_heads,
            source_vertices,
        })
    }
    pub fn closed(&self) -> bool {
        self.half_edges.iter().all(|h| h.twin.is_some())
    }
}
pub fn is_manifold(m: &Mesh) -> bool {
    HalfEdgeMesh::new(m).is_ok()
}
pub fn is_watertight(m: &Mesh) -> bool {
    audit::watertight(m)
}

fn corner(t: &HalfEdgeMesh, i: usize, n: DVec3) -> f64 {
    let h = &t.half_edges[i];
    let ray = |j: usize| {
        point(&t.mesh, t.half_edges[j].origin).as_dvec3() - point(&t.mesh, h.origin).as_dvec3()
    };
    let (a, b) = (ray(h.prev), ray(h.next));
    let c = a.cross(b);
    let theta = c.length().atan2(a.dot(b));
    if c.dot(n) > 0. {
        std::f64::consts::TAU - theta
    } else {
        theta
    }
}
/// Uniform smooth averages unit face normals; angle-weighted uses each
/// incident corner's actual angle. Flat splits corners, preserving UV seams.
pub fn recalculate_normals(m: &Mesh, mode: NormalMode) -> Result<Mesh> {
    shade(m, mode, None)
}
pub(crate) fn shade(m: &Mesh, mode: NormalMode, crease: Option<f32>) -> Result<Mesh> {
    shade_inner(m, mode, crease, false)
}
pub(crate) fn shade_weighted(m: &Mesh, cosine: f32) -> Result<Mesh> {
    shade_inner(m, NormalMode::AngleWeighted, Some(cosine), true)
}
fn shade_inner(m: &Mesh, mode: NormalMode, crease: Option<f32>, weighted: bool) -> Result<Mesh> {
    let t = HalfEdgeMesh::new(m)?;
    // Area squared suppresses thin bevel strips at the corners of broad
    // planar surfaces. Angular weighting is independent of the fan density.
    let mut ns: Vec<_> = m.faces.iter().map(|f| area_vector(m, f)).collect();
    let areas: Vec<_> = ns
        .iter()
        .map(|v| if weighted { v.length_squared() } else { 1. })
        .collect();
    for n in &mut ns {
        *n = n.normalize();
    }
    let mut groups = Groups::new(t.half_edges.len());
    if mode != NormalMode::Flat {
        for (i, h) in t.half_edges.iter().enumerate() {
            if let Some(j) = h.twin {
                let g = &t.half_edges[j];
                if crease.is_none_or(|c| ns[h.face].dot(ns[g.face]) >= c as f64) {
                    groups.join(i, g.next);
                }
            }
        }
    }
    let mut sums = vec![DVec3::ZERO; t.half_edges.len()];
    for (i, h) in t.half_edges.iter().enumerate() {
        let w = if mode == NormalMode::AngleWeighted {
            corner(&t, i, ns[h.face]) * areas[h.face]
        } else {
            1.
        };
        sums[groups.find(i)] += ns[h.face] * w;
    }
    let mut out = Mesh::default();
    let mut split = HashMap::new();
    for (fi, face) in m.faces.iter().enumerate() {
        let mut f = Vec::with_capacity(face.len());
        for (j, &a) in face.iter().enumerate() {
            let group = groups.find(t.face_heads[fi] + j);
            let v = if m.uvs.is_empty() {
                t.source_vertices[a as usize]
            } else {
                a
            };
            f.push(*split.entry((v, group)).or_insert_with(|| {
                let n = sums[group].try_normalize().unwrap_or(ns[fi]).as_vec3();
                out.normals.push(n);
                if let Some(&uv) = m.uvs.get(a as usize) {
                    out.uvs.push(uv)
                }
                vertex(&mut out, point(m, a))
            }));
        }
        out.faces.push(f);
    }
    check(out.positions.len() <= LIMIT, "normal split budget exceeded")?;
    Ok(out)
}

/// Chart projections packed into a padded square grid. Box mode groups by
/// signed dominant axis; angle charts grow from each seed face up to 45°.
pub fn unwrap_uv(m: &Mesh, mode: UvMode) -> Result<Mesh> {
    let t = HalfEdgeMesh::new(m)?;
    let ns: Vec<_> = m
        .faces
        .iter()
        .map(|f| {
            let n = normal(m, f);
            if mode == UvMode::Angle {
                return n;
            }
            let a = n.abs();
            if a.x >= a.y.max(a.z) {
                Vec3::X * n.x.signum()
            } else if a.y >= a.z {
                Vec3::Y * n.y.signum()
            } else {
                Vec3::Z * n.z.signum()
            }
        })
        .collect();
    let mut charts = Vec::new();
    let mut seen = vec![false; m.faces.len()];
    for seed in 0..m.faces.len() {
        if seen[seed] {
            continue;
        }
        let mut chart = vec![];
        let mut queue = VecDeque::from([seed]);
        seen[seed] = true;
        while let Some(f) = queue.pop_front() {
            chart.push(f);
            for j in 0..m.faces[f].len() {
                if let Some(e) = t.half_edges[t.face_heads[f] + j].twin {
                    let g = t.half_edges[e].face;
                    if !seen[g] && ns[seed].dot(ns[g]) >= std::f32::consts::FRAC_1_SQRT_2 {
                        seen[g] = true;
                        queue.push_back(g);
                    }
                }
            }
        }
        charts.push(chart);
    }
    let grid = (charts.len() as f32).sqrt().ceil() as usize;
    let mut out = Mesh {
        faces: vec![vec![]; m.faces.len()],
        ..Default::default()
    };
    for (idx, chart) in charts.into_iter().enumerate() {
        let n = ns[chart[0]];
        let u = n.any_orthonormal_vector();
        let v = n.cross(u);
        let offset = Vec2::new((idx % grid) as f32, (idx / grid) as f32);
        let (mut lo, mut hi) = (Vec2::splat(f32::INFINITY), Vec2::splat(f32::NEG_INFINITY));
        let mut ids = HashMap::new();
        let start = out.uvs.len();
        for fi in chart {
            for &p in &m.faces[fi] {
                let id = *ids.entry(p).or_insert_with(|| {
                    let w = point(m, p);
                    let uv = Vec2::new(w.dot(u), w.dot(v));
                    lo = lo.min(uv);
                    hi = hi.max(uv);
                    out.uvs.push(uv);
                    if let Some(&normal) = m.normals.get(p as usize) {
                        out.normals.push(normal)
                    }
                    vertex(&mut out, w)
                });
                out.faces[fi].push(id);
            }
        }
        let size = (hi - lo).max_element();
        check(finite(size), "degenerate UV chart")?;
        for uv in &mut out.uvs[start..] {
            *uv = (offset + Vec2::splat(0.5) + (*uv - lo - (hi - lo) * 0.5) / size * 0.96)
                / (grid as f32);
        }
    }
    check_mesh(&out)?;
    Ok(out)
}

/// Convex polygons stay editable. Emit each removed ear in the same
/// order for both dry runs and materialization, leaving the final face in f.
pub(super) fn clip_face(mesh: &Mesh, f: &mut Vec<u32>, emit: impl FnMut([u32; 3])) -> Result<()> {
    if f.len() > 3 {
        let n = area_vector(mesh, f).normalize();
        let p = |i| point(mesh, i).as_dvec3();
        let turn = |a, b, c| (p(b) - p(a)).cross(p(c) - p(a)).dot(n);
        if !strictly_convex(f.len(), |i| p(f[i]), n) {
            check(
                f.len() <= MAX_CLIP_CORNERS,
                "concave polygon exceeds clipping budget",
            )?;
            if f.len() >= 256 {
                return ears::clip(mesh, f, n, emit);
            }
            clip_small(f, turn, emit)?;
        }
    }
    Ok(())
}

/// Straight scan for small polygons; building an index costs more here.
fn clip_small(
    f: &mut Vec<u32>,
    turn: impl Fn(u32, u32, u32) -> f64,
    mut emit: impl FnMut([u32; 3]),
) -> Result<()> {
    while f.len() > 3 {
        let k = f.len();
        let mut ear = None;
        for j in 0..k {
            let (a, b, c) = (f[(j + k - 1) % k], f[j], f[(j + 1) % k]);
            if turn(a, b, c) <= 0. {
                continue;
            }
            if !f.iter().any(|&d| {
                d != a
                    && d != b
                    && d != c
                    && turn(a, b, d) >= 0.
                    && turn(b, c, d) >= 0.
                    && turn(c, a, d) >= 0.
            }) {
                emit([a, b, c]);
                ear = Some(j);
                break;
            }
        }
        f.remove(ear.ok_or_else(|| ForgeError("non-simple polygon".into()))?);
    }
    check(turn(f[0], f[1], f[2]) > 0., "degenerate final ear")?;
    Ok(())
}

/// Keep convex polygons editable. Ear-clip concave faces and faces with
/// collinear edge subdivisions so that a downstream fan never crosses a void.
pub(crate) fn convexify(mesh: &mut Mesh) -> Result<()> {
    check_mesh(mesh)?;
    let mut faces = Vec::new();
    for mut f in std::mem::take(&mut mesh.faces) {
        clip_face(mesh, &mut f, |triangle| faces.push(triangle.to_vec()))?;
        faces.push(f);
    }
    mesh.faces = faces;
    Ok(())
}
