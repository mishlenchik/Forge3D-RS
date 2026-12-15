//! Triangle-pair closest points with conservative AABB pruning.
use crate::err;
use forge_core::{Aabb, Mesh, Result, Vec3};

#[derive(Clone, Copy)]
struct Tri([Vec3; 3], [usize; 3]);
impl Tri {
    fn bounds(self) -> Aabb {
        let [a, b, c] = self.0;
        Aabb {
            min: a.min(b).min(c),
            max: a.max(b).max(c),
        }
    }
    fn edges(self) -> [(Vec3, Vec3); 3] {
        let [a, b, c] = self.0;
        [(a, b), (b, c), (c, a)]
    }
}
/// Triangle bounds are shared by every split and leaf comparison. Retain only
/// the final leaf payload, never the capacity of a partially split parent.
#[derive(Clone, Copy)]
struct Bounded {
    tri: Tri,
    bounds: Aabb,
}
pub(crate) struct Tree {
    b: Aabb,
    node: Node,
}
enum Node {
    Leaf(Box<[Bounded]>),
    Branch(Box<Tree>, Box<Tree>),
}
#[derive(Clone, Copy)]
enum Query {
    Nearest,
    Count,
}
impl Tree {
    pub(crate) fn from_mesh(mesh: &Mesh) -> Result<Self> {
        Self::with_positions(mesh, &mesh.positions, Query::Nearest)
    }

    /// Scene QA only needs positions and indices. A reflected polygon reverses
    /// the fan anchor, so preserve exactly the ordinary transformed winding there.
    pub(crate) fn world_contacts(
        mesh: &Mesh,
        world: forge_core::Mat4,
        tolerance_m: f32,
    ) -> Result<usize> {
        let tree = if world.determinant() < 0.0 {
            let reflected = crate::transform_mesh(mesh, world);
            Self::with_positions(&reflected, &reflected.positions, Query::Count)?
        } else {
            let positions: Vec<_> = mesh
                .positions
                .iter()
                .map(|&p| world.transform_point3(p))
                .collect();
            Self::with_positions(mesh, &positions, Query::Count)?
        };
        Ok(tree.self_contacts(tolerance_m))
    }

    fn with_positions(mesh: &Mesh, positions: &[Vec3], query: Query) -> Result<Self> {
        let mut welded = std::collections::HashMap::with_capacity(positions.len());
        let canonical: Vec<_> = positions
            .iter()
            .map(|&v| {
                let k = v.to_array().map(|x| if x == 0. { 0 } else { x.to_bits() });
                let next = welded.len();
                *welded.entry(k).or_insert(next)
            })
            .collect();
        let mut tris = Vec::with_capacity(mesh.triangle_count());
        for ids in mesh.triangles() {
            let tri = Tri(
                ids.map(|i| positions[i as usize]),
                ids.map(|i| canonical[i as usize]),
            );
            tris.push(Bounded {
                tri,
                bounds: tri.bounds(),
            });
        }
        if tris.is_empty() {
            return Err(err("mesh has no triangles"));
        }
        Ok(Self::build(&mut tris, query))
    }
    pub(crate) fn between(&self, other: &Self) -> Separation {
        let mut best = Candidate {
            d: f32::INFINITY,
            a: Vec3::ZERO,
            b: Vec3::ZERO,
        };
        compare(self, other, &mut best);
        Separation {
            distance_m: best.d.sqrt(),
            a: best.a,
            b: best.b,
        }
    }
    pub(crate) fn self_contacts(&self, tolerance_m: f32) -> usize {
        self.contact_pairs(self, true, tolerance_m * tolerance_m)
    }
    fn contact_pairs(&self, rhs: &Self, same: bool, tolerance2: f32) -> usize {
        if lower(self.b, rhs.b) > tolerance2 {
            return 0;
        }
        match (&self.node, &rhs.node) {
            (Node::Branch(a, b), _) if same => {
                a.contact_pairs(a, true, tolerance2)
                    + a.contact_pairs(b, false, tolerance2)
                    + b.contact_pairs(b, true, tolerance2)
            }
            (Node::Leaf(aa), Node::Leaf(bb)) => {
                let mut count = 0;
                for (i, x) in aa.iter().enumerate() {
                    for y in &bb[if same { i + 1 } else { 0 }..] {
                        if lower(x.bounds, y.bounds) > tolerance2
                            || x.tri.1.iter().any(|v| y.tri.1.contains(v))
                        {
                            continue;
                        }
                        let mut nearest = Candidate {
                            d: f32::INFINITY,
                            a: Vec3::ZERO,
                            b: Vec3::ZERO,
                        };
                        compare_tri(x.tri, y.tri, &mut nearest);
                        count += usize::from(nearest.d <= tolerance2);
                    }
                }
                count
            }
            (Node::Branch(a, b), _) => {
                a.contact_pairs(rhs, false, tolerance2) + b.contact_pairs(rhs, false, tolerance2)
            }
            (_, Node::Branch(a, b)) => {
                self.contact_pairs(a, false, tolerance2) + self.contact_pairs(b, false, tolerance2)
            }
        }
    }
    fn build(tris: &mut [Bounded], query: Query) -> Self {
        let b = tris
            .iter()
            .skip(1)
            .fold(tris[0].bounds, |a, t| a.union(t.bounds));
        let node = if tris.len() <= 6 {
            Node::Leaf(Box::from(&*tris))
        } else {
            let d = b.size();
            let dim = (0..3).max_by(|&a, &b| d[a].total_cmp(&d[b])).unwrap_or(0);
            let middle = tris.len() / 2;
            let compare = |a: &Bounded, z: &Bounded| {
                a.bounds.center()[dim].total_cmp(&z.bounds.center()[dim])
            };
            // Nearest-point ties are observable, so retain the original ordering
            // there. Counting self-contacts only requires a median partition.
            match query {
                Query::Nearest => tris.sort_unstable_by(compare),
                Query::Count => {
                    tris.select_nth_unstable_by(middle, compare);
                }
            }
            let (left, right) = tris.split_at_mut(middle);
            Node::Branch(
                Box::new(Self::build(left, query)),
                Box::new(Self::build(right, query)),
            )
        };
        Self { b, node }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Separation {
    pub distance_m: f32,
    pub a: Vec3,
    pub b: Vec3,
}
#[derive(Clone, Copy)]
struct Candidate {
    d: f32,
    a: Vec3,
    b: Vec3,
}
impl Candidate {
    fn new(a: Vec3, b: Vec3) -> Self {
        Self {
            d: a.distance_squared(b),
            a,
            b,
        }
    }
    fn improve(&mut self, a: Vec3, b: Vec3) {
        let next = Self::new(a, b);
        if next.d < self.d {
            *self = next;
        }
    }
}
pub fn separation(a: &Mesh, b: &Mesh) -> Result<Separation> {
    let left = Tree::from_mesh(a)?;
    let right = Tree::from_mesh(b)?;
    Ok(left.between(&right))
}
fn lower(a: Aabb, b: Aabb) -> f32 {
    (a.min - b.max)
        .max(b.min - a.max)
        .max(Vec3::ZERO)
        .length_squared()
}
fn compare(a: &Tree, b: &Tree, best: &mut Candidate) {
    if lower(a.b, b.b) >= best.d {
        return;
    }
    match (&a.node, &b.node) {
        (Node::Leaf(aa), Node::Leaf(bb)) => {
            for x in aa {
                for y in bb {
                    if lower(x.bounds, y.bounds) < best.d {
                        compare_tri(x.tri, y.tri, best);
                    }
                }
            }
        }
        (Node::Branch(a0, a1), _)
            if matches!(b.node, Node::Leaf(_))
                || a.b.size().length_squared() > b.b.size().length_squared() =>
        {
            let (p, q) = if lower(a0.b, b.b) < lower(a1.b, b.b) {
                (a0, a1)
            } else {
                (a1, a0)
            };
            compare(p, b, best);
            compare(q, b, best);
        }
        (_, Node::Branch(b0, b1)) => {
            let (p, q) = if lower(a.b, b0.b) < lower(a.b, b1.b) {
                (b0, b1)
            } else {
                (b1, b0)
            };
            compare(a, p, best);
            compare(a, q, best);
        }
        _ => (),
    }
}
fn compare_tri(a: Tri, b: Tri, best: &mut Candidate) {
    for (p, q) in a.edges() {
        if let Some(v) = intersection(p, q, b) {
            *best = Candidate::new(v, v);
            return;
        }
    }
    for (p, q) in b.edges() {
        if let Some(v) = intersection(p, q, a) {
            *best = Candidate::new(v, v);
            return;
        }
    }
    for v in a.0 {
        best.improve(v, closest_on_tri(v, b));
    }
    for v in b.0 {
        best.improve(closest_on_tri(v, a), v);
    }
    for (p, q) in a.edges() {
        for (r, s) in b.edges() {
            let (x, y) = pair_segments(p, q, r, s);
            best.improve(x, y);
        }
    }
}
fn intersection(p: Vec3, q: Vec3, t: Tri) -> Option<Vec3> {
    // Near-coplanar cap/side edges are common after world transforms. In
    // f32 a small determinant can round both barycentric numerators to zero
    // and classify a point outside the entire face AABB as an intersection.
    // Promote *before* subtraction, then keep all predicates in f64.
    let [p, q] = [p, q].map(|v| v.as_dvec3());
    let [a, b, c] = t.0.map(|v| v.as_dvec3());
    let d = q - p;
    let e = b - a;
    let f = c - a;
    let h = d.cross(f);
    let det = e.dot(h);
    let bound =
        (64. * f64::EPSILON).powi(2) * d.length_squared() * e.length_squared() * f.length_squared();
    if det * det <= bound {
        return None;
    }
    let s = p - a;
    let u = s.dot(h) / det;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let j = s.cross(e);
    let v = d.dot(j) / det;
    let depth = f.dot(j) / det;
    (v >= 0. && u + v <= 1. && (0.0..=1.0).contains(&depth)).then(|| (p + d * depth).as_vec3())
}
fn closest_on_tri(p: Vec3, tri: Tri) -> Vec3 {
    let [a, b, c] = tri.0.map(|v| v.as_dvec3());
    let normal = (b - a).cross(c - a);
    let length2 = normal.length_squared();
    if length2 > 0. {
        let point = p.as_dvec3();
        let flat = point - normal * ((point - a).dot(normal) / length2);
        if [(a, b), (b, c), (c, a)]
            .into_iter()
            .all(|(x, y)| (y - x).cross(flat - x).dot(normal) >= 0.)
        {
            return flat.as_vec3();
        }
    }
    tri.edges()
        .into_iter()
        .map(|(a, b)| on_segment(p, a, b))
        .min_by(|a, b| a.distance_squared(p).total_cmp(&b.distance_squared(p)))
        .unwrap_or(tri.0[0])
}
fn on_segment(p: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let [point, start, end] = [p, a, b].map(|v| v.as_dvec3());
    let d = end - start;
    let len = d.length_squared();
    if len == 0. {
        a
    } else {
        (start + d * ((point - start).dot(d) / len).clamp(0., 1.)).as_vec3()
    }
}
fn pair_segments(p: Vec3, q: Vec3, r: Vec3, s: Vec3) -> (Vec3, Vec3) {
    let mut best = Candidate::new(p, on_segment(p, r, s));
    best.improve(q, on_segment(q, r, s));
    best.improve(on_segment(r, p, q), r);
    best.improve(on_segment(s, p, q), s);
    // |a×b|² avoids the cancellation in |a|²|b|²-(a·b)². Shallow
    // skew edges may attain their minimum strictly inside both segments.
    let [p, q, r, s] = [p, q, r, s].map(|v| v.as_dvec3());
    let a = q - p;
    let b = s - r;
    let n = a.cross(b);
    let denom = n.length_squared();
    if denom > 0. {
        let t = (r - p).cross(b).dot(n) / denom;
        let u = (r - p).cross(a).dot(n) / denom;
        if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
            best.improve((p + a * t).as_vec3(), (r + b * u).as_vec3());
        }
    }
    (best.a, best.b)
}
#[cfg(test)]
mod tests {
    use super::*;
    fn brute_contacts(mesh: &Mesh, tolerance: f32) -> usize {
        let triangles = mesh
            .triangles()
            .map(|ids| Tri(ids.map(|id| mesh.positions[id as usize]), [0; 3]))
            .collect::<Vec<_>>();
        let mut count = 0;
        for (i, &a) in triangles.iter().enumerate() {
            for &b in &triangles[i + 1..] {
                if a.0.iter().any(|p| b.0.contains(p)) {
                    continue;
                }
                let mut best = Candidate::new(a.0[0], b.0[0]);
                compare_tri(a, b, &mut best);
                count += usize::from(best.d <= tolerance * tolerance);
            }
        }
        count
    }

    #[test]
    fn compact_bvh_preserves_exact_pair_counts_under_reflection_seams_and_near_gaps() {
        use forge_core::Mat4;
        let mut mesh = Mesh::default();
        // Rows of quads with independent vertex indices at common seams, a
        // nearly coplanar second layer, and inclined quads crossing both.
        for i in 0..6 {
            for j in 0..3 {
                let a = Vec3::new(i as f32, j as f32, 0.);
                for offset in [0., 0.000_001_5] {
                    let p = a + Vec3::Z * offset;
                    let start = mesh.positions.len() as u32;
                    mesh.positions
                        .extend([p, p + Vec3::X, p + Vec3::X + Vec3::Y, p + Vec3::Y]);
                    mesh.faces.push((start..start + 4).collect());
                }
            }
            let start = mesh.positions.len() as u32;
            let p = Vec3::new(i as f32 + 0.3, 0.2, -0.5);
            mesh.positions
                .extend([p, p + 2. * Vec3::Y, p + Vec3::Z + 2. * Vec3::Y, p + Vec3::Z]);
            mesh.faces.push((start..start + 4).collect());
        }
        for matrix in [
            Mat4::IDENTITY,
            Mat4::from_scale(Vec3::new(-0.8, 1.2, 0.5)),
            Mat4::from_translation(Vec3::new(4., 1., 2.)) * Mat4::from_rotation_y(0.37),
        ] {
            let world = crate::transform_mesh(&mesh, matrix);
            for tol in [0.000_000_5, 0.000_004] {
                let expected = brute_contacts(&world, tol);
                assert!(expected > 0);
                assert_eq!(Tree::world_contacts(&mesh, matrix, tol).unwrap(), expected);
                assert_eq!(
                    Tree::from_mesh(&world).unwrap().self_contacts(tol),
                    expected
                );
            }
        }
    }

    #[test]
    fn transformed_cylinder_has_no_nonincident_cap_contacts() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/mcp/example.yaml");
        let scene = crate::read_scene(&path).unwrap();
        let mesh = crate::spatial::part_mesh(&scene, "sconce").unwrap();
        let tol = 1e-6;
        let tris = mesh
            .triangles()
            .map(|ids| {
                Tri(
                    ids.map(|i| mesh.positions[i as usize]),
                    ids.map(|i| i as usize),
                )
            })
            .collect::<Vec<_>>();
        for (i, &a) in tris.iter().enumerate() {
            for &b in &tris[i + 1..] {
                if a.0.iter().any(|x| b.0.contains(x)) || lower(a.bounds(), b.bounds()) > tol * tol
                {
                    continue;
                }
                let mut best = Candidate::new(a.0[0], b.0[0]);
                compare_tri(a, b, &mut best);
                assert!(
                    best.d > tol * tol,
                    "false contact at {:?} between {:?} and {:?}",
                    best.a,
                    a.0,
                    b.0
                );
            }
        }
        assert_eq!(Tree::from_mesh(&mesh).unwrap().self_contacts(tol), 0);
    }
    #[test]
    fn self_contact_keeps_real_thin_gaps_and_edge_crossings() {
        let mut mesh = Mesh {
            positions: vec![
                Vec3::ZERO,
                Vec3::X,
                Vec3::Y,
                Vec3::Z * 0.5e-6,
                Vec3::X + Vec3::Z * 0.5e-6,
                Vec3::Y + Vec3::Z * 0.5e-6,
            ],
            faces: vec![vec![0, 1, 2], vec![3, 4, 5]],
            ..Default::default()
        };
        let tree = Tree::from_mesh(&mesh).unwrap();
        assert_eq!(tree.self_contacts(1e-6), 1);
        assert_eq!(tree.self_contacts(0.1e-6), 0);
        mesh.positions[3] = Vec3::new(0.25, 0.25, -1.);
        mesh.positions[4] = Vec3::new(0.25, 0.25, 1.);
        assert_eq!(Tree::from_mesh(&mesh).unwrap().self_contacts(1e-6), 1);
    }
    #[test]
    fn shallow_skew_edges_keep_their_interior_clearance() {
        let (a, b) = pair_segments(
            Vec3::ZERO,
            Vec3::X,
            Vec3::new(0., -0.000_05, 0.25e-6),
            Vec3::new(1., 0.000_05, 0.25e-6),
        );
        assert!((a.x - 0.5).abs() < 1e-6 && (b.x - 0.5).abs() < 1e-6);
        assert!((a.distance(b) - 0.25e-6).abs() < 1e-12);
    }
    #[test]
    fn exact_edge_nearest_and_triangle_intersection() {
        let a = Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
            faces: vec![vec![0, 1, 2]],
            ..Default::default()
        };
        let mut b = a.clone();
        for v in &mut b.positions {
            *v += Vec3::Z * 0.25;
        }
        assert!((separation(&a, &b).unwrap().distance_m - 0.25).abs() < 1e-6);
        b.positions = vec![
            Vec3::new(0.2, 0.2, -1.),
            Vec3::new(0.2, 0.2, 1.),
            Vec3::new(2., 0.2, 0.),
        ];
        assert_eq!(separation(&a, &b).unwrap().distance_m, 0.);
    }
}
