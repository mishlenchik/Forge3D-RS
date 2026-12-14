//! Narrow phase for the broad-phase OBB candidates. Triangle BVHs resolve
//! contacts/intersections; solid-angle winding finds nested components.
use super::*;
use forge_core::{Mat4, Scene};
use glam::DVec3;
use std::collections::{BTreeMap, HashMap};

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct Diagnostics {
    pub floating_parts: usize,
    /// Number of distinct intersecting part pairs, not triangle pairs.
    pub intersections: usize,
    /// Boundary edges, same-direction pairs and edges with >2 incidents.
    pub non_manifold_edges: usize,
    /// Triangle budget after triangulation, including quads and ngons.
    pub triangles: usize,
    pub quads: usize,
    pub report: SpatialReport,
}

#[derive(Debug, Clone, Copy)]
struct Bounds {
    lo: DVec3,
    hi: DVec3,
}
impl Bounds {
    fn union(self, b: Self) -> Self {
        Self {
            lo: self.lo.min(b.lo),
            hi: self.hi.max(b.hi),
        }
    }
    fn near(self, b: Self, t: f64) -> bool {
        let e = DVec3::splat(t);
        (self.lo - e).cmple(b.hi).all() && (b.lo - e).cmple(self.hi).all()
    }
}

#[derive(Clone, Copy)]
struct Triangle {
    p: [DVec3; 3],
    n: DVec3,
    bounds: Bounds,
}
impl Triangle {
    fn new(mut p: [DVec3; 3], reverse: bool) -> Self {
        if reverse {
            p.swap(1, 2)
        }
        let [a, b, c] = p;
        Self {
            p,
            n: (b - a).cross(c - a).normalize_or_zero(),
            bounds: Bounds {
                lo: a.min(b).min(c),
                hi: a.max(b).max(c),
            },
        }
    }
    fn range(&self, axis: DVec3) -> (f64, f64) {
        let [a, b, c] = self.p.map(|v| axis.dot(v));
        (a.min(b).min(c), a.max(b).max(c))
    }
    fn depth(&self, b: &Self, axis: DVec3) -> f64 {
        let (lo, hi) = self.range(axis);
        let (min, max) = b.range(axis);
        (hi - min).min(max - lo)
    }
    fn edges(&self) -> [DVec3; 3] {
        let [a, b, c] = self.p;
        [b - a, c - b, a - c]
    }
    fn relation(&self, b: &Self, t: f64, solids: bool) -> Contact {
        if !self.bounds.near(b.bounds, t) {
            return Contact::Separate;
        }
        let mut d = self.depth(b, self.n).min(self.depth(b, b.n));
        if d < -t {
            return Contact::Separate;
        }
        if self.n.cross(b.n).length_squared() < 1e-16 {
            // Parallel triangles require additional in-plane edge axes.
            let mut area = true;
            for edge in self.edges().into_iter().chain(b.edges()) {
                let axis = self.n.cross(edge).normalize_or_zero();
                let dist = self.depth(b, axis);
                if dist < -t {
                    return Contact::Separate;
                }
                area &= dist > t;
            }
            if area && solids && self.n.dot(b.n) > 0. {
                return Contact::Penetration;
            }
            return Contact::Touch;
        }
        for u in self.edges() {
            for v in b.edges() {
                let w = u.cross(v);
                if w.length_squared() > 1e-22 * u.length_squared() * v.length_squared() {
                    d = d.min(self.depth(b, w.normalize()));
                    if d < -t {
                        return Contact::Separate;
                    }
                }
            }
        }
        if d > t {
            Contact::Penetration
        } else {
            Contact::Touch
        }
    }
    fn on_surface(&self, p: DVec3, t: f64) -> bool {
        if self.n.dot(p - self.p[0]).abs() > t {
            return false;
        }
        self.edges()
            .into_iter()
            .zip(self.p)
            .all(|(e, v)| self.n.dot(e.cross(p - v)) >= -t * e.length())
    }
    fn solid_angle(&self, p: DVec3) -> f64 {
        let [a, b, c] = self.p.map(|v| v - p);
        let (x, y, z) = (a.length(), b.length(), c.length());
        2. * a
            .dot(b.cross(c))
            .atan2(x * y * z + a.dot(b) * z + b.dot(c) * x + c.dot(a) * y)
    }
}
#[derive(PartialEq, PartialOrd, Eq, Ord, Clone, Copy)]
enum Contact {
    Separate,
    Touch,
    Penetration,
}

struct Tree {
    bounds: Bounds,
    start: usize,
    end: usize,
    branch: Option<Box<[Tree; 2]>>,
}
impl Tree {
    fn new(faces: &mut [Triangle], start: usize) -> Self {
        let bounds = faces
            .iter()
            .map(|f| f.bounds)
            .reduce(Bounds::union)
            .unwrap();
        let branch = if faces.len() <= 8 {
            None
        } else {
            let k = (bounds.hi - bounds.lo).max_position();
            let mid = faces.len() / 2;
            let key = |f: &Triangle| f.bounds.lo[k] + f.bounds.hi[k];
            faces.select_nth_unstable_by(mid, |a, b| key(a).total_cmp(&key(b)));
            let (left, right) = faces.split_at_mut(mid);
            Some(Box::new([
                Self::new(left, start),
                Self::new(right, start + mid),
            ]))
        };
        Self {
            bounds,
            start,
            end: start + faces.len(),
            branch,
        }
    }
    fn compare(&self, rhs: &Self, a: &[Triangle], b: &[Triangle], t: f64, solid: bool) -> Contact {
        if !self.bounds.near(rhs.bounds, t) {
            return Contact::Separate;
        }
        let mut relation = Contact::Separate;
        match (&self.branch, &rhs.branch) {
            (Some(children), _)
                if rhs.branch.is_none() || self.end - self.start >= rhs.end - rhs.start =>
            {
                for n in children.iter() {
                    relation = relation.max(n.compare(rhs, a, b, t, solid));
                    if relation == Contact::Penetration {
                        break;
                    }
                }
            }
            (_, Some(children)) => {
                for n in children.iter() {
                    relation = relation.max(self.compare(n, a, b, t, solid));
                    if relation == Contact::Penetration {
                        break;
                    }
                }
            }
            _ => {
                for f in &a[self.start..self.end] {
                    for g in &b[rhs.start..rhs.end] {
                        relation = relation.max(f.relation(g, t, solid));
                        if relation == Contact::Penetration {
                            return relation;
                        }
                    }
                }
            }
        }
        relation
    }
}
struct Body {
    faces: Vec<Triangle>,
    tree: Tree,
    samples: Vec<DVec3>,
    bad: usize,
}
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i]
    }
    i
}
impl Body {
    fn new(m: &Mesh, world: Mat4) -> Result<Self> {
        topology::check_mesh(m)?;
        let mut canonical = HashMap::new();
        let ids: Vec<_> = m
            .positions
            .iter()
            .map(|&v| {
                let key = v.to_array().map(|x| if x == 0. { 0 } else { x.to_bits() });
                let next = canonical.len();
                *canonical.entry(key).or_insert(next)
            })
            .collect();
        let mut parent: Vec<_> = (0..canonical.len()).collect();
        let mut incidents = HashMap::<(usize, usize), (usize, i32)>::new();
        for f in &m.faces {
            for (a, b) in edges(f) {
                let (i, j) = (ids[a as usize], ids[b as usize]);
                let entry = incidents.entry((i.min(j), i.max(j))).or_default();
                entry.0 += 1;
                entry.1 += if i < j { 1 } else { -1 };
                let u = root(&mut parent, i);
                parent[u] = root(&mut parent, j);
            }
        }
        let bad = incidents
            .values()
            .filter(|&&(n, w)| n != 2 || w != 0)
            .count();
        let points: Vec<_> = m
            .positions
            .iter()
            .map(|&p| world.transform_point3(p).as_dvec3())
            .collect();
        check(
            points.iter().all(|p| p.is_finite()),
            "non-finite world transform",
        )?;
        let mut samples = vec![];
        let mut visited = vec![false; canonical.len()];
        let reverse = world.determinant() < 0.;
        let mut faces = vec![];
        for f in m.triangles() {
            let tri = Triangle::new(f.map(|i| points[i as usize]), reverse);
            if tri.n == DVec3::ZERO {
                continue;
            }
            let group = root(&mut parent, ids[f[0] as usize]);
            if !visited[group] {
                visited[group] = true;
                samples.push(tri.p.iter().sum::<DVec3>() / 3.);
                samples.push(tri.p[0]);
            }
            faces.push(tri);
        }
        check(!faces.is_empty(), "empty or collapsed world mesh")?;
        let tree = Tree::new(&mut faces, 0);
        Ok(Self {
            faces,
            tree,
            samples,
            bad,
        })
    }
    fn contains(&self, p: DVec3, t: f64) -> bool {
        if self.bad > 0 || !self.tree.bounds.near(Bounds { lo: p, hi: p }, 0.) {
            return false;
        }
        let mut omega = 0.;
        for f in &self.faces {
            if f.on_surface(p, t) {
                return false;
            }
            omega += f.solid_angle(p);
        }
        omega.abs() > std::f64::consts::TAU
    }
    fn relation(&self, b: &Self, t: f64) -> Contact {
        let r = self.tree.compare(
            &b.tree,
            &self.faces,
            &b.faces,
            t,
            self.bad == 0 && b.bad == 0,
        );
        if r == Contact::Penetration
            || b.samples.iter().any(|&p| self.contains(p, t))
            || self.samples.iter().any(|&p| b.contains(p, t))
        {
            Contact::Penetration
        } else {
            r
        }
    }
}
/// Counts each pair once. Contact and intersection both connect an assembly;
/// only penetration generates a clipping warning. Tolerance is in world units.
pub fn diagnostics(scene: &Scene, tolerance: f32) -> Result<Diagnostics> {
    diagnostics_excluding(scene, tolerance, &[])
}
/// Explicitly intentional interlocks remain connected but are not warnings.
pub fn diagnostics_excluding(
    scene: &Scene,
    tolerance: f32,
    intentional: &[[String; 2]],
) -> Result<Diagnostics> {
    let mut bodies = BTreeMap::new();
    let mut result = Diagnostics {
        triangles: scene.triangle_count(),
        ..Default::default()
    };
    for p in &scene.parts {
        if p.mesh.positions.is_empty() {
            continue;
        }
        let body = Body::new(&p.mesh, scene.world_matrix(&p.id)?)?;
        result.non_manifold_edges += body.bad;
        result.quads += p.mesh.faces.iter().filter(|f| f.len() == 4).count();
        check(
            bodies.insert(p.id.as_str(), body).is_none(),
            "duplicate part id",
        )?;
    }
    result.report = spatial::report_with(scene, tolerance, |a, b, _| {
        let left = &bodies[a];
        let right = &bodies[b];
        match left.relation(right, tolerance as f64) {
            Contact::Separate => None,
            Contact::Touch => Some(false),
            Contact::Penetration => Some(
                !intentional
                    .iter()
                    .any(|[x, y]| (x == a && y == b) || (x == b && y == a)),
            ),
        }
    })?;
    result.floating_parts = result.report.floating.len();
    result.intersections = result.report.clipping.len();
    Ok(result)
}
