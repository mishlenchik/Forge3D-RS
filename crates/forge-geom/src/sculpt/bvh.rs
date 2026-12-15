//! Contiguous median BVHs. Brush dabs refit only touched vertex leaves and
//! their ancestors. Ray and nearest-point queries run against immutable faces.
use super::*;
use forge_core::Aabb;

#[derive(Clone, Copy, Debug, Serialize, PartialEq)]
pub struct SurfaceHit {
    pub position: Vec3,
    pub normal: Vec3,
    pub triangle: usize,
    pub distance: f32,
}

#[derive(Debug, Clone)]
struct Node {
    bounds: Aabb,
    parent: usize,
    start: usize,
    end: usize,
    children: Option<[usize; 2]>,
}
#[derive(Debug, Clone)]
pub(super) struct Index {
    nodes: Vec<Node>,
    ids: Vec<usize>,
    leaves: Vec<usize>,
}
fn singleton(v: Vec3) -> Aabb {
    Aabb { min: v, max: v }
}
fn distance2(a: Aabb, p: Vec3) -> f32 {
    p.distance_squared(p.clamp(a.min, a.max))
}
fn entry(a: Aabb, p: Vec3, d: Vec3) -> f32 {
    let (mut near, mut far) = (0f32, f32::INFINITY);
    for i in 0..3 {
        if d[i].abs() < 1e-15 {
            if p[i] < a.min[i] || p[i] > a.max[i] {
                return f32::INFINITY;
            }
        } else {
            let (x, y) = ((a.min[i] - p[i]) / d[i], (a.max[i] - p[i]) / d[i]);
            near = near.max(x.min(y));
            far = far.min(x.max(y));
        }
    }
    if far >= near {
        near
    } else {
        f32::INFINITY
    }
}

impl Index {
    pub(super) fn vertices(p: &[Vec3]) -> Self {
        Self::build(p.len(), |i| singleton(p[i]))
    }
    fn build(n: usize, box_at: impl Fn(usize) -> Aabb) -> Self {
        let mut tree = Self {
            nodes: vec![],
            ids: (0..n).collect(),
            leaves: vec![0; n],
        };
        if n != 0 {
            tree.split(0, n, 0, &box_at);
        }
        tree
    }
    fn split(
        &mut self,
        start: usize,
        end: usize,
        parent: usize,
        at: &impl Fn(usize) -> Aabb,
    ) -> usize {
        let a = self.ids[start..end]
            .iter()
            .map(|&i| at(i))
            .reduce(Aabb::union)
            .unwrap();
        let id = self.nodes.len();
        self.nodes.push(Node {
            bounds: a,
            parent,
            start,
            end,
            children: None,
        });
        if end - start <= 12 {
            for &i in &self.ids[start..end] {
                self.leaves[i] = id
            }
        } else {
            let axis = a.size().max_position();
            let mid = (start + end) / 2;
            self.ids[start..end].select_nth_unstable_by(mid - start, |&i, &j| {
                at(i).center()[axis]
                    .total_cmp(&at(j).center()[axis])
                    .then(i.cmp(&j))
            });
            let (left, right) = (self.split(start, mid, id, at), self.split(mid, end, id, at));
            self.nodes[id].children = Some([left, right]);
        }
        id
    }
    pub(super) fn refit(&mut self, points: &[Vec3], changed: &[usize]) {
        let mut level: Vec<_> = changed.iter().map(|&i| self.leaves[i]).collect();
        level.sort_unstable();
        level.dedup();
        while !level.is_empty() {
            let mut next = vec![];
            for i in level {
                let node = &self.nodes[i];
                let new = match node.children {
                    Some([a, b]) => self.nodes[a].bounds.union(self.nodes[b].bounds),
                    None => {
                        Aabb::from_points(self.ids[node.start..node.end].iter().map(|&j| points[j]))
                            .unwrap()
                    }
                };
                if i > 0 && next.last() != Some(&node.parent) {
                    next.push(node.parent)
                }
                self.nodes[i].bounds = new;
            }
            level = next;
        }
    }
    pub(super) fn any(
        &self,
        center: Vec3,
        r: f32,
        mut predicate: impl FnMut(usize) -> bool,
    ) -> bool {
        if self.nodes.is_empty() || !center.is_finite() || !r.is_finite() || r < 0. {
            return false;
        }
        let mut stack = vec![0usize];
        while let Some(i) = stack.pop() {
            let node = &self.nodes[i];
            if distance2(node.bounds, center) > r * r {
                continue;
            }
            if let Some(pair) = node.children {
                stack.extend(pair)
            } else {
                for &id in &self.ids[node.start..node.end] {
                    if predicate(id) {
                        return true;
                    }
                }
            }
        }
        false
    }
    fn query(&self, center: Vec3, r: f32, mut add: impl FnMut(usize)) {
        self.any(center, r, |i| {
            add(i);
            false
        });
    }
    pub(super) fn local(&self, points: &[Vec3], center: Vec3, r: f32) -> Vec<usize> {
        let mut out = vec![];
        self.query(center, r, |i| {
            if points[i].distance_squared(center) <= r * r {
                out.push(i)
            }
        });
        out
    }
}

/// Compact validated surface in the query frame. Stage this once so that
/// preflight can detect precision loss without constructing a search index.
pub(crate) struct TriangleSoup {
    points: Vec<Vec3>,
    faces: Vec<[u32; 3]>,
}

impl TriangleSoup {
    pub(crate) fn mapped(m: &Mesh, mirrored: bool, map: impl Fn(Vec3) -> Vec3) -> Result<Self> {
        topology::check_mesh(m)?;
        let points: Vec<_> = m.positions.iter().copied().map(map).collect();
        check(
            points.iter().all(|p| p.is_finite()),
            "non-finite projected vertex",
        )?;
        let mut faces = Vec::with_capacity(m.triangle_count());
        for f in &m.faces {
            // Keep the fan root even on mirrored transforms. The traversal
            // order is observable on ties between coplanar triangles.
            let index = |i| f[if mirrored && i != 0 { f.len() - i } else { i }];
            let area = topology::newell(f.len(), |i| points[index(i) as usize].as_dvec3());
            check(
                area.length_squared() > 0.,
                "polygon lost area in the solver frame",
            )?;
            for i in 1..f.len() - 1 {
                faces.push([f[0], index(i), index(i + 1)]);
            }
        }
        Ok(Self { points, faces })
    }
}

#[derive(Clone, Debug)]
pub struct SculptBvh {
    surface: TriangleBvh,
    vertices: Index,
}
impl SculptBvh {
    pub fn new(m: &Mesh) -> Result<Self> {
        topology::check_mesh(m)?;
        let surface = TriangleBvh::new(TriangleSoup {
            points: m.positions.clone(),
            faces: m.triangles().collect(),
        });
        let vertices = Index::vertices(&surface.points);
        Ok(Self { surface, vertices })
    }
    pub fn radius_vertices(&self, center: Vec3, radius: f32) -> Vec<u32> {
        self.vertices
            .local(&self.surface.points, center, radius)
            .into_iter()
            .map(|i| i as u32)
            .collect()
    }
    pub fn radius_triangles(&self, center: Vec3, radius: f32) -> Vec<usize> {
        let mut hits = vec![];
        self.surface.triangles.query(center, radius, |i| {
            if closest_point(center, self.surface.triangle(i)).distance_squared(center)
                <= radius * radius
            {
                hits.push(i)
            }
        });
        hits
    }
    pub fn raycast(&self, origin: Vec3, direction: Vec3) -> Option<SurfaceHit> {
        self.nearest(origin, Some(direction.try_normalize()?))
    }
    pub fn closest(&self, p: Vec3) -> Option<SurfaceHit> {
        self.nearest(p, None)
    }
    fn nearest(&self, p: Vec3, ray: Option<Vec3>) -> Option<SurfaceHit> {
        let Ok(hit) =
            self.surface
                .nearest_limited(p, ray, f32::INFINITY, &mut crate::bvh::Unmetered);
        hit
    }
}

/// Static collision proxies only need this triangle index. Sculpt queries
/// additionally use a vertex tree for radius selection.
#[derive(Clone, Debug)]
pub(crate) struct TriangleBvh {
    points: Vec<Vec3>,
    faces: Vec<[u32; 3]>,
    triangles: Index,
}
impl TriangleBvh {
    pub(crate) fn new(TriangleSoup { points, faces }: TriangleSoup) -> Self {
        let boxes: Vec<_> = faces
            .iter()
            .map(|f| {
                let [a, b, c] = f.map(|i| points[i as usize]);
                Aabb {
                    min: a.min(b).min(c),
                    max: a.max(b).max(c),
                }
            })
            .collect();
        let triangles = Index::build(faces.len(), |i| boxes[i]);
        Self {
            points,
            faces,
            triangles,
        }
    }
    fn triangle(&self, i: usize) -> [Vec3; 3] {
        self.faces[i].map(|v| self.points[v as usize])
    }

    /// The optional ray must be normalized. Both the sweep and contact
    /// radius include their end point. Cull conservatively at the boundary
    /// but test the actual hit against the *unexpanded* query distance.
    pub(crate) fn nearest_limited<M: crate::bvh::WorkMeter>(
        &self,
        p: Vec3,
        ray: Option<Vec3>,
        limit: f32,
        meter: &mut M,
    ) -> std::result::Result<Option<SurfaceHit>, M::Error> {
        if !p.is_finite() {
            return Ok(None);
        }
        let bound = limit + 8. * f32::EPSILON * (p.abs().max_element() + limit).max(1.);
        let lower = |i: usize| {
            let b = self.triangles.nodes[i].bounds;
            match ray {
                Some(d) => entry(b, p, d),
                None => distance2(b, p).sqrt(),
            }
        };
        let mut best = f32::INFINITY;
        let mut hit = None;
        // Common case: a support above a distant platform. Avoid even
        // allocating the query stack when the entire tree is out of reach.
        let root = lower(0);
        if !root.is_finite() || root > bound {
            meter.charge(1)?;
            return Ok(None);
        }
        let mut stack = vec![(0, root)];
        while let Some((node, d)) = stack.pop() {
            meter.charge(1)?;
            if !d.is_finite() || d > best || d > bound {
                continue;
            }
            let n = &self.triangles.nodes[node];
            if let Some([a, b]) = n.children {
                let (l, r) = ((a, lower(a)), (b, lower(b)));
                if l.1 < r.1 {
                    stack.extend([r, l])
                } else {
                    stack.extend([l, r])
                }
            } else {
                meter.charge(n.end - n.start)?;
                for &i in &self.triangles.ids[n.start..n.end] {
                    let tri = self.triangle(i);
                    let [a, b, c] = tri;
                    let Some(normal) = (b - a).cross(c - a).try_normalize() else {
                        continue;
                    };
                    let position = if let Some(dir) = ray {
                        let Some(t) = intersect(p, dir, tri) else {
                            continue;
                        };
                        p + dir * t
                    } else {
                        closest_point(p, tri)
                    };
                    let distance = position.distance(p);
                    if distance < best
                        || distance == best && hit.is_some_and(|old: SurfaceHit| i < old.triangle)
                    {
                        hit = Some(SurfaceHit {
                            position,
                            normal,
                            triangle: i,
                            distance,
                        });
                        best = distance;
                    }
                }
            }
        }
        Ok(hit.filter(|h| h.distance <= limit))
    }
}
fn intersect(p: Vec3, d: Vec3, [a, b, c]: [Vec3; 3]) -> Option<f32> {
    let (a, b, c, d, p) = (
        a.as_dvec3(),
        b.as_dvec3(),
        c.as_dvec3(),
        d.as_dvec3(),
        p.as_dvec3(),
    );
    let (e, f, s) = (b - a, c - a, p - a);
    let h = d.cross(f);
    let det = e.dot(h);
    if det.abs() < 1e-14 * e.length() * f.length() {
        return None;
    }
    let u = s.dot(h) / det;
    let q = s.cross(e);
    let v = d.dot(q) / det;
    let t = f.dot(q) / det;
    (u >= -1e-9 && v >= -1e-9 && u + v <= 1. + 1e-9 && t >= 0.).then_some(t as f32)
}

/// Voronoi regions of a triangle: three corners, three edges, then interior.
pub(super) fn closest_point(p: Vec3, [a, b, c]: [Vec3; 3]) -> Vec3 {
    let (ab, ac) = (b - a, c - a);
    let (d1, d2) = (ab.dot(p - a), ac.dot(p - a));
    if d1 <= 0. && d2 <= 0. {
        return a;
    }
    let (d3, d4) = (ab.dot(p - b), ac.dot(p - b));
    if d3 >= 0. && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0. && d1 >= 0. && d3 <= 0. {
        return a + ab * (d1 / (d1 - d3));
    }
    let (d5, d6) = (ab.dot(p - c), ac.dot(p - c));
    if d6 >= 0. && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0. && d2 >= 0. && d6 <= 0. {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0. && d4 >= d3 && d5 >= d6 {
        return b + (c - b) * ((d4 - d3) / (d4 - d3 + d5 - d6));
    }
    a + (ab * vb + ac * vc) / (va + vb + vc)
}

// Exact feature-pair query (up to mesh precision), rather than a box gap
// or nearest-vertex estimate. Crossing interiors can have no near vertices.
fn triangle_distance2(a: [Vec3; 3], b: [Vec3; 3]) -> f32 {
    let mut best = f32::INFINITY;
    for (u, v) in [(a, b), (b, a)] {
        for i in 0..3 {
            let p = u[i];
            let d = u[(i + 1) % 3] - p;
            if intersect(p, d, v).is_some_and(|t| t <= 1.) {
                return 0.;
            }
            best = best.min(closest_point(p, v).distance_squared(p));
        }
    }
    // Parallel/boundary cases are already covered by vertex/triangle.
    for i in 0..3 {
        let p = a[i].as_dvec3();
        let u = a[(i + 1) % 3].as_dvec3() - p;
        for j in 0..3 {
            let q = b[j].as_dvec3();
            let v = b[(j + 1) % 3].as_dvec3() - q;
            let w = u.cross(v);
            let n = w.length_squared();
            if n == 0. {
                continue;
            }
            let x = (q - p).cross(v).dot(w) / n;
            let y = (q - p).cross(u).dot(w) / n;
            if (0.0..=1.).contains(&x) && (0.0..=1.).contains(&y) {
                best = best.min((p + x * u).distance_squared(q + y * v) as f32)
            }
        }
    }
    best
}
impl SculptBvh {
    /// Unsigned closest surface distance. Zero means contact or intersection;
    /// a nested but separated shell has nonzero clearance, not a signed depth.
    pub fn surface_clearance(&self, rhs: &Self) -> f32 {
        self.surface.clearance(&rhs.surface)
    }
}

impl TriangleBvh {
    fn clearance(&self, rhs: &Self) -> f32 {
        let a = &self.triangles;
        let b = &rhs.triangles;
        let gap = |i: usize, j: usize| {
            let u = a.nodes[i].bounds;
            let v = b.nodes[j].bounds;
            (u.min.max(v.min) - u.max.min(v.max))
                .max(Vec3::ZERO)
                .length_squared()
        };
        let mut todo = vec![(0, 0, gap(0, 0))];
        let mut best = f32::INFINITY;
        while let Some((i, j, lower)) = todo.pop() {
            if lower >= best {
                continue;
            }
            let (u, v) = (&a.nodes[i], &b.nodes[j]);
            let (left, right) = match (u.children, v.children) {
                (Some([x, y]), None) => ((x, j), (y, j)),
                (Some([x, y]), Some(_))
                    if u.bounds.size().length_squared() > v.bounds.size().length_squared() =>
                {
                    ((x, j), (y, j))
                }
                (_, Some([x, y])) => ((i, x), (i, y)),
                (None, None) => {
                    for &p in &a.ids[u.start..u.end] {
                        for &q in &b.ids[v.start..v.end] {
                            best = best.min(triangle_distance2(self.triangle(p), rhs.triangle(q)));
                            if best == 0. {
                                return 0.;
                            }
                        }
                    }
                    continue;
                }
            };
            let mut pair = [left, right].map(|(x, y)| (x, y, gap(x, y)));
            if pair[0].2 < pair[1].2 {
                pair.swap(0, 1)
            }
            todo.extend(pair);
        }
        best.sqrt()
    }
}

#[cfg(test)]
mod finite_queries {
    use super::*;
    use crate::bvh::Unmetered;

    #[test]
    fn mapped_proxy_preserves_the_fan_root_and_mirrored_triangle_order() {
        let mesh = Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::ONE, Vec3::Y, Vec3::Z],
            faces: vec![vec![0, 1, 2, 3, 4]],
            ..Default::default()
        };
        let mirrored = TriangleSoup::mapped(&mesh, true, |p| p * Vec3::new(-1., 1., 1.)).unwrap();
        assert_eq!(mirrored.faces, [[0, 4, 3], [0, 3, 2], [0, 2, 1]]);
        let plain = TriangleSoup::mapped(&mesh, false, |p| p).unwrap();
        assert_eq!(plain.faces, mesh.triangles().collect::<Vec<_>>());
    }

    #[test]
    fn bounded_hits_match_unbounded_distance_filter_and_ties() {
        let bvh = SculptBvh::new(&Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
            faces: vec![vec![0, 1, 2]; 32],
            ..Default::default()
        })
        .unwrap();
        for z in [0.001, 0.09, 1., 64., 8192.] {
            let p = Vec3::new(0.24, 0.42, z);
            for ray in [None, Some(-Vec3::Z)] {
                let hit = bvh.nearest(p, ray).unwrap();
                assert_eq!(hit.triangle, 0);
                let d = hit.distance;
                for limit in [f32::from_bits(d.to_bits() - 1), d, d * 1.01] {
                    let got = bvh
                        .surface
                        .nearest_limited(p, ray, limit, &mut Unmetered)
                        .unwrap();
                    assert_eq!(got, (d <= limit).then_some(hit));
                }
            }
        }
    }
}
