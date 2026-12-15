//! Narrow phase for the broad-phase OBB candidates. Triangle BVHs resolve
//! contacts/intersections; solid-angle winding finds nested components.
use super::*;
use forge_core::{Mat4, Scene};
use glam::DVec3;
use std::{cell::LazyCell, collections::BTreeMap};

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

trait HasBounds {
    fn extent(&self) -> Bounds;
}
impl HasBounds for Triangle {
    fn extent(&self) -> Bounds {
        self.bounds
    }
}
impl HasBounds for Bounds {
    fn extent(&self) -> Bounds {
        *self
    }
}
struct Tree {
    bounds: Bounds,
    start: usize,
    end: usize,
    branch: Option<Box<[Tree; 2]>>,
}
impl Tree {
    fn new<T: HasBounds>(faces: &mut [T], start: usize) -> Self {
        let bounds = faces
            .iter()
            .map(HasBounds::extent)
            .reduce(Bounds::union)
            .unwrap();
        let branch = if faces.len() <= 8 {
            None
        } else {
            let k = (bounds.hi - bounds.lo).max_position();
            let mid = faces.len() / 2;
            let key = |f: &T| {
                let b = f.extent();
                b.lo[k] + b.hi[k]
            };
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
    /// Maximum scalar projection of the actual vertices, using the BVH
    /// to skip subtrees that cannot improve the current support point.
    fn support(&self, faces: &[Triangle], axis: DVec3, best: f64) -> f64 {
        let upper = axis.dot(DVec3::select(
            axis.cmpge(DVec3::ZERO),
            self.bounds.hi,
            self.bounds.lo,
        ));
        if upper <= best {
            return best;
        }
        match &self.branch {
            Some(children) => {
                let [a, b] = children.as_ref();
                let center_delta = (b.bounds.lo + b.bounds.hi) - (a.bounds.lo + a.bounds.hi);
                let (first, second) = if center_delta.dot(axis) > 0. {
                    (b, a)
                } else {
                    (a, b)
                };
                second.support(faces, axis, first.support(faces, axis, best))
            }
            None => faces[self.start..self.end]
                .iter()
                .fold(best, |m, f| m.max(f.range(axis).1)),
        }
    }

    /// Query a small incident region, not a Cartesian product of all edges.
    /// A visitor can stop immediately on a separating axis or budget limit.
    fn visit_near<T: HasBounds>(
        &self,
        query: Bounds,
        faces: &[T],
        tolerance: f64,
        visit: &mut impl FnMut(&T) -> Option<bool>,
    ) -> Option<bool> {
        if !self.bounds.near(query, tolerance) {
            return None;
        }
        if let Some(children) = &self.branch {
            for node in children.iter() {
                if let Some(done) = node.visit_near(query, faces, tolerance, visit) {
                    return Some(done);
                }
            }
        } else {
            for face in &faces[self.start..self.end] {
                if face.extent().near(query, tolerance) {
                    if let Some(done) = visit(face) {
                        return Some(done);
                    }
                }
            }
        }
        None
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
    components: Option<(Vec<Bounds>, Tree)>,
    bad: usize,
}
fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i]
    }
    i
}
/// Validate each part independently. The broad phase reuses these world
/// positions; only an actual OBB candidate needs triangles and an index.
struct Prepared<'a> {
    mesh: &'a Mesh,
    points: Vec<Vec3>,
    weld: topology::audit::Weld,
    reverse: bool,
    bad: usize,
}

impl<'a> Prepared<'a> {
    fn new(mesh: &'a Mesh, world: Mat4) -> Result<Self> {
        topology::check_mesh(mesh)?;
        let points: Vec<_> = mesh
            .positions
            .iter()
            .map(|&p| world.transform_point3(p))
            .collect();
        check(
            points.iter().all(|p| p.is_finite()),
            "non-finite world transform",
        )?;
        let weld = topology::audit::Weld::new(mesh);
        let bad = weld.bad_edges(mesh);
        let prepared = Self {
            mesh,
            points,
            weld,
            reverse: world.determinant() < 0.,
            bad,
        };
        // An isolated part must still reject a wholly collapsed transform.
        check(
            mesh.triangles()
                .any(|f| prepared.triangle(f).n != DVec3::ZERO),
            "empty or collapsed world mesh",
        )?;
        Ok(prepared)
    }

    fn triangle(&self, face: [u32; 3]) -> Triangle {
        Triangle::new(
            face.map(|i| self.points[i as usize].as_dvec3()),
            self.reverse,
        )
    }

    fn index(self) -> Body {
        let mut parent: Vec<_> = (0..self.weld.count).collect();
        let id = |i: u32| self.weld.ids[i as usize] as usize;
        for face in &self.mesh.faces {
            for (a, b) in edges(face) {
                let u = root(&mut parent, id(a));
                parent[u] = root(&mut parent, id(b));
            }
        }
        let mut samples = vec![];
        let mut visited = vec![usize::MAX; self.weld.count];
        let mut bounds = Vec::new();
        let mut faces = Vec::with_capacity(self.mesh.triangle_count());
        for f in self.mesh.triangles() {
            let tri = self.triangle(f);
            if tri.n == DVec3::ZERO {
                continue;
            }
            let group = root(&mut parent, id(f[0]));
            let slot = &mut visited[group];
            if *slot == usize::MAX {
                *slot = bounds.len();
                bounds.push(tri.bounds);
                samples.push(tri.p.iter().sum::<DVec3>() / 3.);
                samples.push(tri.p[0]);
            } else {
                bounds[*slot] = bounds[*slot].union(tri.bounds);
            }
            faces.push(tri);
        }
        let tree = Tree::new(&mut faces, 0);
        let components = (self.bad == 0 && bounds.len() > 1).then(|| {
            let index = Tree::new(&mut bounds, 0);
            (bounds, index)
        });
        Body {
            faces,
            tree,
            samples,
            components,
            bad: self.bad,
        }
    }
}

impl Body {
    fn contains(&self, p: DVec3, t: f64) -> bool {
        if self.bad > 0 || !self.tree.bounds.near(Bounds { lo: p, hi: p }, 0.) {
            return false;
        }
        // Winding is zero outside every closed component. A city block
        // can cover empty streets with its overall AABB; avoid summing all
        // buildings for such probes. Any candidate still uses the original
        // signed sum over every shell (including reversed cavity walls).
        if let Some((bounds, tree)) = &self.components {
            if tree
                .visit_near(Bounds { lo: p, hi: p }, bounds, t, &mut |_| Some(true))
                .is_none()
            {
                return false;
            }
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
    /// A separating translation shorter than 5 mm certifies shallow contact.
    /// Test the fitted OBB first. For sloping walls, chamfers and rounded
    /// surfaces, use actual mesh support intervals as well. This is conservative
    /// for non-convex interlocks: uncertain contacts stay warnings.
    fn shallow(&self, b: &Self, obb_penetration: f32) -> bool {
        // Reserve a fraction of a micron for f32 metre-to-vertex roundoff.
        const LIMIT: f64 = 0.005 - 1e-7;
        if (obb_penetration as f64) < LIMIT {
            return true;
        }
        let support = |body: &Self, n: DVec3| body.tree.support(&body.faces, n, f64::NEG_INFINITY);
        let separates = |n: DVec3| support(self, n) + support(b, -n) < LIMIT;
        let aabb = self.tree.bounds;
        let bb = b.tree.bounds;
        let dir = (bb.hi + bb.lo) - (aabb.hi + aabb.lo);
        if dir.try_normalize().is_some_and(separates) {
            return true;
        }
        self.faces
            .iter()
            .filter(|f| f.bounds.near(bb, 0.))
            .any(|f| separates(f.n))
            || b.faces
                .iter()
                .filter(|f| f.bounds.near(aabb, 0.))
                .any(|f| separates(-f.n))
            || self.shallow_edges(b, LIMIT, separates)
    }

    /// Face normals miss the shortest separating translation between skew
    /// support edges. A nearby pair only proposes an axis; both *whole*
    /// meshes must then separate on it. Stop conservatively on dense pairs.
    fn shallow_edges(&self, b: &Self, limit: f64, separates: impl Fn(DVec3) -> bool) -> bool {
        let mut pair_budget = 4096;
        let mut axis_budget = 256;
        for f in &self.faces {
            if !f.bounds.near(b.tree.bounds, limit) {
                continue;
            }
            let result = b.tree.visit_near(f.bounds, &b.faces, limit, &mut |g| {
                if pair_budget == 0 {
                    return Some(false);
                }
                pair_budget -= 1;
                for (u, p) in f.edges().into_iter().zip(f.p) {
                    for (v, q) in g.edges().into_iter().zip(g.p) {
                        let cross = u.cross(v);
                        if cross.length_squared() <= 1e-22 * u.length_squared() * v.length_squared()
                        {
                            continue;
                        }
                        let n = cross.normalize();
                        let d = (p - q).dot(n);
                        if d.abs() >= limit {
                            continue;
                        }
                        if axis_budget == 0 {
                            return Some(false);
                        }
                        axis_budget -= 1;
                        if separates(if d < 0. { -n } else { n }) {
                            return Some(true);
                        }
                    }
                }
                None
            });
            if let Some(done) = result {
                return done;
            }
        }
        false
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
    diagnose(scene, tolerance, intentional, false)
}

/// Human-facing recipe validation. Unlike strict [diagnostics], intentional
/// geometry is still tested for connectivity but is not an overlap warning.
/// Use strict diagnostics for physical constraints, rig audits and rollback.
pub fn validation_diagnostics(scene: &Scene, tolerance: f32) -> Result<Diagnostics> {
    diagnose(scene, tolerance, &[], true)
}

fn diagnose(
    scene: &Scene,
    tolerance: f32,
    intentional: &[[String; 2]],
    validation: bool,
) -> Result<Diagnostics> {
    spatial::valid_tolerance(tolerance)?;
    let mut bodies = BTreeMap::new();
    let mut entries = Vec::with_capacity(scene.parts.len());
    let mut result = Diagnostics {
        triangles: scene.triangle_count(),
        ..Default::default()
    };
    for p in &scene.parts {
        if p.mesh.positions.is_empty() {
            continue;
        }
        let world = scene.world_matrix(&p.id)?;
        let prepared = Prepared::new(&p.mesh, world)?;
        result.non_manifold_edges += prepared.bad;
        result.quads += p.mesh.faces.iter().filter(|f| f.len() == 4).count();
        let points = prepared.points.iter().copied();
        let obb = Obb::from_world_points(world, points.clone())?;
        let bounds = forge_core::Aabb::from_points(points)
            .ok_or_else(|| ForgeError("nonfinite bounds".into()))?;
        entries.push((p.id.as_str(), bounds, obb));
        // LazyCell consumes the prepared arrays at first use. Multiple
        // neighboring parts share a single immutable narrow-phase tree.
        let body = LazyCell::new(move || prepared.index());
        check(
            bodies.insert(p.id.as_str(), (p, body)).is_none(),
            "duplicate part id",
        )?;
    }
    let mut contacts = Vec::new();
    result.report = spatial::report_with(entries, tolerance, |a, b, depth| {
        let (pa, left) = &bodies[a];
        let (pb, right) = &bodies[b];
        let contact = left.relation(right, tolerance as f64);
        if contact == Contact::Separate {
            return None;
        }
        if validation {
            if pa.parent.as_deref() == Some(b)
                || pb.parent.as_deref() == Some(a)
                || pa.is_surface_attached()
                || pb.is_surface_attached()
            {
                return Some(false);
            }
            if contact == Contact::Touch || left.shallow(right, depth) {
                contacts.push([a.min(b).to_owned(), a.max(b).to_owned()]);
                return Some(false);
            }
        }
        Some(
            contact == Contact::Penetration
                && !intentional
                    .iter()
                    .any(|[x, y]| (x == a && y == b) || (x == b && y == a)),
        )
    })?;
    contacts.sort();
    result.report.surface_contacts = contacts;
    result.floating_parts = result.report.floating.len();
    result.intersections = result.report.clipping.len();
    Ok(result)
}
