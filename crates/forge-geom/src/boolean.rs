//! Plane BSP CSG. All splits are evaluated in f64. Both classification and
//! construction are iterative so a convex hull cannot overflow the call stack.
use super::*;
use crate::topology::{convexify, shade};
use glam::DVec3;
use std::collections::HashMap;
type Poly = Vec<DVec3>;
pub(crate) const MAX_POLYS: usize = 100_000;
const MAX_WORK: usize = 48_000_000;

#[derive(Clone, Copy)]
struct Plane {
    n: DVec3,
    p: DVec3,
}
impl Plane {
    fn of(poly: &Poly) -> Self {
        let p = poly[0];
        let n = poly[1..]
            .windows(2)
            .map(|a| (a[0] - p).cross(a[1] - p))
            .sum::<DVec3>()
            .normalize_or_zero();
        Self { n, p }
    }
    fn distance(&self, v: DVec3) -> f64 {
        (v - self.p).dot(self.n)
    }
}
struct Node {
    plane: Plane,
    child: [Option<usize>; 2],
}
struct Kernel {
    eps: f64,
    spent: usize,
}
/// Which side of a coincident surface to sample, in the source face frame.
#[derive(Clone, Copy)]
enum Coplanar {
    Same,
    Opposite,
    AlwaysFront,
    AlwaysBack,
}

impl Kernel {
    fn charge(&mut self, n: usize) -> Result<()> {
        self.spent += n;
        check(
            self.spent <= MAX_WORK,
            "CSG work budget exceeded; simplify the operands",
        )
    }
    fn polygons(&self, m: &Mesh) -> Result<Vec<Poly>> {
        let t = HalfEdgeMesh::new(m)?;
        check(
            t.closed() && signed_volume(&t.mesh) > 0.,
            "CSG requires outward, closed solids",
        )?;
        let mut m = t.mesh;
        convexify(&mut m)?;
        let mut polys = Vec::new();
        for f in &m.faces {
            let poly: Poly = f.iter().map(|&v| point(&m, v).as_dvec3()).collect();
            let plane = Plane::of(&poly);
            if poly.len() > 3 && poly.iter().any(|&v| plane.distance(v).abs() > self.eps) {
                for w in poly[1..].windows(2) {
                    polys.push(vec![poly[0], w[0], w[1]])
                }
            } else {
                polys.push(poly)
            }
        }
        check(polys.len() <= MAX_POLYS, "CSG face budget exceeded")?;
        Ok(polys)
    }
    fn side(&self, d: f64) -> i32 {
        if d > self.eps {
            1
        } else if d < -self.eps {
            -1
        } else {
            0
        }
    }
    /// Side 0 is in front of a plane; side 1 is behind it.
    fn partition(
        &mut self,
        polys: Vec<Poly>,
        plane: Plane,
        mode: Option<Coplanar>,
    ) -> Result<[Vec<Poly>; 2]> {
        let mut out = [vec![], vec![]];
        for poly in polys {
            self.charge(poly.len())?;
            let mut front = false;
            let mut back = false;
            for &p in &poly {
                let s = self.side(plane.distance(p));
                front |= s > 0;
                back |= s < 0;
            }
            match (front, back) {
                (true, false) => out[0].push(poly),
                (false, true) => out[1].push(poly),
                (false, false) => {
                    if let Some(mode) = mode {
                        let same = plane.n.dot(Plane::of(&poly).n) >= 0.;
                        let positive = match mode {
                            Coplanar::Same => same,
                            Coplanar::Opposite => !same,
                            Coplanar::AlwaysFront => true,
                            Coplanar::AlwaysBack => false,
                        };
                        out[(!positive) as usize].push(poly);
                    }
                }
                (true, true) => {
                    let mut sides: [Poly; 2] = [vec![], vec![]];
                    for i in 0..poly.len() {
                        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                        let (da, db) = (plane.distance(a), plane.distance(b));
                        let (sa, sb) = (self.side(da), self.side(db));
                        if sa >= 0 {
                            sides[0].push(a)
                        }
                        if sa <= 0 {
                            sides[1].push(a)
                        }
                        if sa * sb < 0 {
                            let p = a + (b - a) * (da / (da - db));
                            sides[0].push(p);
                            sides[1].push(p);
                        }
                    }
                    for (k, p) in sides.into_iter().enumerate() {
                        if p.len() >= 3 && Plane::of(&p).n != DVec3::ZERO {
                            out[k].push(p)
                        }
                    }
                }
            }
        }
        check(
            out[0].len() + out[1].len() <= MAX_POLYS,
            "CSG fragmentation budget exceeded",
        )?;
        Ok(out)
    }
    fn build(&mut self, polys: Vec<Poly>) -> Result<Vec<Node>> {
        let mut nodes: Vec<Node> = vec![];
        let mut stack = vec![(None::<(usize, usize)>, polys)];
        while let Some((link, mut faces)) = stack.pop() {
            let plane = Plane::of(&faces.pop().expect("nonempty BSP branch"));
            let i = nodes.len();
            if let Some((parent, side)) = link {
                nodes[parent].child[side] = Some(i)
            }
            nodes.push(Node {
                plane,
                child: [None, None],
            });
            for (side, part) in self.partition(faces, plane, None)?.into_iter().enumerate() {
                if !part.is_empty() {
                    stack.push((Some((i, side)), part))
                }
            }
        }
        Ok(nodes)
    }
    fn clip(
        &mut self,
        source: Vec<Poly>,
        tree: &[Node],
        inside: bool,
        mode: Coplanar,
    ) -> Result<Vec<Poly>> {
        let mut out = vec![];
        let mut stack = vec![(0, source)];
        while let Some((i, faces)) = stack.pop() {
            let node = &tree[i];
            for (side, part) in self
                .partition(faces, node.plane, Some(mode))?
                .into_iter()
                .enumerate()
            {
                if part.is_empty() {
                    continue;
                }
                if let Some(j) = node.child[side] {
                    stack.push((j, part))
                } else if side == inside as usize {
                    out.extend(part)
                }
            }
            check(out.len() <= MAX_POLYS, "CSG result exceeds face budget")?;
        }
        Ok(out)
    }

    fn stitch(&mut self, polys: Vec<Poly>) -> Result<Mesh> {
        let mut ids = HashMap::<[i64; 3], Vec<u32>>::new();
        let mut m = Mesh::default();
        // Acute intersections amplify f32 input error. Use a wider radius
        // for welding matching endpoints than for inserting T-junctions:
        // nearby, nearly parallel segments must not split one another.
        let tol = self.eps * 16.;
        for poly in polys {
            let mut f = vec![];
            for v in poly {
                let p = v.as_vec3();
                let v = p.as_dvec3();
                let cell = (v / tol).floor().as_i64vec3();
                let mut found = None;
                'search: for x in -1..=1 {
                    for y in -1..=1 {
                        for z in -1..=1 {
                            if let Some(bucket) = ids.get(&[cell.x + x, cell.y + y, cell.z + z]) {
                                for &i in bucket {
                                    if v.distance_squared(point(&m, i).as_dvec3()) <= tol * tol {
                                        found = Some(i);
                                        break 'search;
                                    }
                                }
                            }
                        }
                    }
                }
                let i = found.unwrap_or_else(|| {
                    let i = vertex(&mut m, p);
                    ids.entry(cell.to_array()).or_default().push(i);
                    i
                });
                if f.last() != Some(&i) {
                    f.push(i)
                }
            }
            if f.first() == f.last() {
                f.pop();
            }
            if f.len() >= 3 {
                m.faces.push(f)
            }
        }
        if m.faces.is_empty() {
            return Ok(Mesh::default());
        }
        // Split mismatched long edges at all welded T-junctions. Sorted
        // coordinate indices trim the candidate scan on each edge.
        let axes: [Vec<u32>; 3] = std::array::from_fn(|k| {
            let mut ix: Vec<_> = (0..m.positions.len() as u32).collect();
            ix.sort_unstable_by(|&i, &j| point(&m, i)[k].total_cmp(&point(&m, j)[k]));
            ix
        });
        for f in std::mem::take(&mut m.faces) {
            let mut boundary = vec![];
            for (a, b) in edges(&f) {
                boundary.push(a);
                let start = point(&m, a).as_dvec3();
                let end = point(&m, b).as_dvec3();
                let delta = end - start;
                let mut candidates = &axes[0][..];
                for (k, ids) in axes.iter().enumerate() {
                    let lo = start[k].min(end[k]) - tol;
                    let hi = start[k].max(end[k]) + tol;
                    let i = ids.partition_point(|&v| (point(&m, v)[k] as f64) < lo);
                    let j = ids.partition_point(|&v| (point(&m, v)[k] as f64) <= hi);
                    if j - i < candidates.len() {
                        candidates = &ids[i..j]
                    }
                }
                self.charge(candidates.len())?;
                let mut cuts = vec![];
                for &v in candidates {
                    if v == a || v == b {
                        continue;
                    }
                    let d = point(&m, v).as_dvec3() - start;
                    let u = d.dot(delta) / delta.length_squared();
                    if u > 0.
                        && u < 1.
                        && (d - delta * u).length_squared() <= self.eps * self.eps * 4.
                    {
                        cuts.push((u, v))
                    }
                }
                cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
                boundary.extend(cuts.into_iter().map(|(_, v)| v));
            }
            if boundary.len() == 3 {
                m.faces.push(boundary)
            } else {
                let center = boundary
                    .iter()
                    .map(|&i| point(&m, i).as_dvec3())
                    .sum::<DVec3>()
                    / boundary.len() as f64;
                let c = vertex(&mut m, center.as_vec3());
                for (a, b) in edges(&boundary) {
                    m.faces.push(vec![a, b, c]);
                }
            }
        }
        check(
            is_watertight(&m),
            "CSG result is non-manifold (tangency or sub-tolerance features)",
        )?;
        shade(&m, NormalMode::AngleWeighted, Some(0.55))
    }
}
/// Set operation on two closed solids in the same coordinate frame. Empty
/// results are represented by Mesh::default(). Point/edge-only unions fail
/// validation rather than returning non-manifold output.
pub fn boolean(a: &Mesh, b: &Mesh, op: BooleanOp) -> Result<Mesh> {
    boolean_detailed(a, b, op).map_err(|error| match error {
        Failure::Left(cause) | Failure::Right(cause) | Failure::Operation(cause) => cause,
    })
}

// Keep the operand identity without re-running HalfEdgeMesh::new or parsing
// validation prose. The ordinary boolean API retains its original errors.
pub(crate) enum Failure {
    Left(ForgeError),
    Right(ForgeError),
    Operation(ForgeError),
}
impl From<ForgeError> for Failure {
    fn from(error: ForgeError) -> Self {
        Self::Operation(error)
    }
}

pub(crate) fn boolean_detailed(
    a: &Mesh,
    b: &Mesh,
    op: BooleanOp,
) -> std::result::Result<Mesh, Failure> {
    let empty = || ForgeError("empty boolean operand".into());
    let ba = a.bounds().ok_or_else(|| Failure::Left(empty()))?;
    let bb = b.bounds().ok_or_else(|| Failure::Right(empty()))?;
    let scale = ba.size().max(bb.size()).max_element() as f64;
    check(scale.is_finite() && scale > 0., "invalid boolean bounds")?;
    let mut kernel = Kernel {
        eps: scale * 2e-7,
        spent: 0,
    };
    let pa = kernel.polygons(a).map_err(Failure::Left)?;
    let pb = kernel.polygons(b).map_err(Failure::Right)?;
    if !ba.overlaps(bb, -(kernel.eps as f32)) {
        return match op {
            BooleanOp::Intersect => Ok(Mesh::default()),
            BooleanOp::Difference => Ok(a.clone()),
            BooleanOp::Union => {
                let mut m = HalfEdgeMesh::new(a)?.mesh;
                let other = HalfEdgeMesh::new(b)?.mesh;
                let offset = m.positions.len() as u32;
                m.positions.extend(other.positions);
                m.faces.extend(
                    other
                        .faces
                        .into_iter()
                        .map(|f| f.into_iter().map(|v| v + offset).collect()),
                );
                shade(&m, NormalMode::AngleWeighted, Some(0.55)).map_err(Failure::Operation)
            }
        };
    }
    let ta = kernel.build(pa.clone())?;
    let tb = kernel.build(pb.clone())?;
    let (inside_a, mode_a, inside_b, mode_b) = match op {
        BooleanOp::Union => (false, Coplanar::Same, false, Coplanar::AlwaysBack),
        BooleanOp::Difference => (false, Coplanar::Opposite, true, Coplanar::AlwaysFront),
        BooleanOp::Intersect => (true, Coplanar::Opposite, true, Coplanar::AlwaysFront),
    };
    let mut result = kernel.clip(pa, &tb, inside_a, mode_a)?;
    let mut rhs = kernel.clip(pb, &ta, inside_b, mode_b)?;
    if op == BooleanOp::Difference {
        for poly in &mut rhs {
            poly.reverse()
        }
    }
    result.extend(rhs);
    kernel.stitch(result).map_err(Failure::Operation)
}
