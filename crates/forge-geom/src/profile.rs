//! Simple authored cross-sections. A self-crossing cap can have nonzero
//! Newell area, consistent winding at every corner and even a closed
//! half-edge mesh. Test finite segments before building the side surfaces.
use crate::{
    bvh::{Bounded, Bounds, Tree, WorkMeter},
    preflight::Forecast,
    KernelDiagnostic, LIMIT,
};
use forge_core::{Vec2, Vec3};
use glam::DVec3;

// This is a separate CPU guard, not a generated-mesh size estimate.
// Share it across all rings in one loft.
const VISITS: usize = 16 * LIMIT;
#[derive(Default)]
struct Meter(usize);
impl WorkMeter for Meter {
    type Error = KernelDiagnostic;
    fn charge(&mut self, operations: usize) -> Forecast<()> {
        self.0 += operations;
        if self.0 > VISITS {
            return Err(KernelDiagnostic::new(
                "graph.profile_budget",
                "",
                "profile intersection budget exceeded",
                "simplify the cross-section or separate interleaved edges",
            )
            .budget(self.0 as u64, VISITS as u64));
        }
        Ok(())
    }
}

struct Edge {
    id: usize,
    bounds: Bounds,
}
impl Bounded for Edge {
    type Key = usize;
    fn bounds(&self) -> Bounds {
        self.bounds
    }
    fn tie(&self) -> usize {
        self.id
    }
}

/// Caller has already checked overlap of the finite segment bounds.
/// Reject skew lines before projecting onto the most stable coordinate
/// plane. A nonplanar ring may cross in projection without touching in 3D.
fn touches([a, b]: [DVec3; 2], [c, d]: [DVec3; 2]) -> bool {
    let normal = (b - a).cross(d - c);
    if normal == DVec3::ZERO {
        return (c - a).cross(b - a) == DVec3::ZERO;
    }
    let delta = c - a;
    let rounding = 32. * f64::EPSILON * normal.abs().dot(delta.abs());
    if normal.dot(delta).abs() > rounding {
        return false;
    }
    let axis = normal.abs().max_position();
    let straddles = |p: DVec3, q: DVec3, x: DVec3, y: DVec3| {
        let side = |r: DVec3| (q - p).cross(r - p)[axis];
        let (s, t) = (side(x), side(y));
        s == 0. || t == 0. || s.is_sign_negative() != t.is_sign_negative()
    };
    straddles(a, b, c, d) && straddles(c, d, a, b)
}

struct Profile {
    points: Vec<DVec3>,
    // A capped lathe may have an implicit radial edge at either end.
    first: usize,
    authored: usize,
    closed: bool,
}
impl Profile {
    fn source(&self, k: usize) -> usize {
        k.saturating_sub(self.first).min(self.authored - 1)
    }
    fn next(&self, k: usize) -> usize {
        (k + 1) % self.points.len()
    }
    fn segment(&self, k: usize) -> [DVec3; 2] {
        [self.points[k], self.points[self.next(k)]]
    }
    fn edge(&self, k: usize) -> Edge {
        let [a, b] = self.segment(k);
        Edge {
            id: k,
            bounds: Bounds {
                low: a.min(b),
                high: a.max(b),
            },
        }
    }
    fn describe(&self, k: usize) -> String {
        let (i, j) = (self.source(k), self.source(self.next(k)));
        if i == j {
            format!("the radial end cap at sample {i}")
        } else {
            format!("edge {i} to {j}")
        }
    }
    fn duplicate(&self, a: usize, b: usize) -> KernelDiagnostic {
        let (i, j) = (
            self.source(a).min(self.source(b)),
            self.source(a).max(self.source(b)),
        );
        let hint = if self.closed && i == 0 && j + 1 == self.authored {
            "remove the last sample; this ring closes automatically".to_string()
        } else {
            format!("separate samples {i} and {j} or remove the duplicate")
        };
        KernelDiagnostic::new(
            "graph.profile_duplicate",
            format!("/{j}"),
            format!("profile samples {i} and {j} coincide"),
            hint,
        )
    }
    fn conflict(&self, i: usize, j: usize) -> KernelDiagnostic {
        let (i, j) = (i.min(j), i.max(j));
        let k = self.source(j).max(self.source(self.next(j)));
        KernelDiagnostic::new(
            "graph.profile_intersection",
            format!("/{k}"),
            format!("{} intersects {}", self.describe(i), self.describe(j)),
            "trace the perimeter in order without crossings, touches or backtracking",
        )
    }
    fn pair(&self, i: usize, j: usize) -> Forecast<()> {
        if self.next(i) == j || self.next(j) == i {
            return Ok(());
        }
        let (a, b) = (self.segment(i), self.segment(j));
        if !touches(a, b) {
            return Ok(());
        }
        let authored = self.first..self.first + self.authored;
        for x in [i, self.next(i)] {
            for y in [j, self.next(j)] {
                if authored.contains(&x)
                    && authored.contains(&y)
                    && self.points[x] == self.points[y]
                {
                    return Err(self.duplicate(x, y));
                }
            }
        }
        Err(self.conflict(i, j))
    }
    fn check(&self, meter: &mut Meter) -> Forecast<()> {
        let n = self.points.len();
        let count = if self.closed { n } else { n - 1 };
        for i in 0..n {
            if !self.points[i].is_finite() {
                return Err(KernelDiagnostic::new(
                    "graph.profile_vertex",
                    format!("/{}", self.source(i)),
                    "non-finite profile point",
                    "supply finite coordinates in metres",
                ));
            }
        }
        for i in 0..count {
            if self.points[i] == self.points[self.next(i)] {
                return Err(self.duplicate(i, self.next(i)));
            }
        }
        for i in 0..count {
            let j = self.next(i);
            if j == count {
                break;
            }
            let (p, q, r) = (self.points[i], self.points[j], self.points[self.next(j)]);
            let (a, b) = (q - p, r - q);
            if a.cross(b) == DVec3::ZERO && a.dot(b) < 0. {
                return Err(self.conflict(i, j));
            }
        }
        if count <= 8 {
            meter.charge(count * (count - 1) / 2)?;
            for i in 0..count {
                let bounds = self.edge(i).bounds;
                for j in i + 1..count {
                    if bounds.overlaps(self.edge(j).bounds) {
                        self.pair(i, j)?;
                    }
                }
            }
            return Ok(());
        }
        let mut edges: Vec<_> = (0..count).map(|k| self.edge(k)).collect();
        let tree = Tree::build(&mut edges, 0);
        tree.pairs(&edges, meter, |a, b, _| self.pair(a.id, b.id))
    }
}

pub(super) fn sweep(points: &[Vec2]) -> Forecast<()> {
    planar(points, true, false)
}

/// Include the two radial segments that generate actual end caps. An open
/// meridian must not be checked against imaginary radial segments.
pub(super) fn lathe(points: &[Vec2], capped: bool) -> Forecast<()> {
    planar(points, false, capped)
}

fn planar(points: &[Vec2], closed: bool, capped: bool) -> Forecast<()> {
    let n = points.len();
    if n < 2 {
        return Ok(());
    } // Cardinality is checked by the primitive.
    let first = usize::from(capped && points[0].x > 0.);
    let mut section = Vec::with_capacity(n + 2);
    if first > 0 {
        section.push(DVec3::Y * f64::from(points[0].y));
    }
    section.extend(points.iter().map(|v| v.as_dvec2().extend(0.)));
    let last = points[n - 1];
    if capped && last.x > 0. {
        section.push(DVec3::Y * f64::from(last.y));
    }
    let profile = Profile {
        points: section,
        first,
        authored: n,
        closed,
    };
    profile.check(&mut Meter::default())
}

pub(super) fn loft(profiles: &[Vec<Vec3>]) -> Forecast<()> {
    let mut meter = Meter::default();
    let mut ring = Profile {
        points: Vec::new(),
        first: 0,
        authored: 0,
        closed: true,
    };
    for (i, points) in profiles.iter().enumerate() {
        if points.len() < 3 {
            continue;
        } // Checked by the primitive.
        if i > 0 {
            if let Some(j) = points
                .iter()
                .zip(&profiles[i - 1])
                .position(|(a, b)| a == b)
            {
                return Err(KernelDiagnostic::new(
                    "graph.profile_duplicate",
                    format!("/{i}/{j}"),
                    format!("sample {j} is stationary between rings {} and {i}", i - 1),
                    "separate corresponding vertices to give each bridge a nonzero length",
                ));
            }
        }
        ring.authored = points.len();
        ring.points.clear();
        ring.points.extend(points.iter().map(|v| v.as_dvec3()));
        ring.check(&mut meter)
            .map_err(|e| e.under(&format!("/{i}")))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn skew_edges_can_cross_in_projection_without_meeting() {
        let ring = |height: f32| {
            vec![
                Vec3::ZERO,
                Vec3::new(2., 2., 0.),
                Vec3::new(2., 0., height),
                Vec3::new(0., 2., height),
            ]
        };
        let first: Vec<_> = ring(1.).into_iter().map(|p| p + Vec3::Z * 4.).collect();
        assert!(loft(&[first.clone(), ring(0.0001)]).is_ok());
        let e = loft(&[first, ring(0.)]).unwrap_err();
        assert_eq!(
            (e.code, e.path.as_str()),
            ("graph.profile_intersection", "/1/3")
        );
    }

    #[test]
    fn dense_rings_use_a_bounded_tree_instead_of_a_quadratic_scan() {
        let mut ring: Vec<_> = (0..65536)
            .map(|i| Vec2::from_angle(std::f32::consts::TAU * i as f32 / 65536.))
            .collect();
        sweep(&ring).unwrap();
        ring.swap(12000, 12001);
        let issue = sweep(&ring).unwrap_err();
        assert_eq!(issue.code, "graph.profile_intersection");
        let mut meter = Meter(VISITS - 2);
        meter.charge(2).unwrap();
        let err = meter.charge(3).unwrap_err();
        assert_eq!(
            (err.code, err.limit, err.requested),
            (
                "graph.profile_budget",
                Some(VISITS as u64),
                Some(VISITS as u64 + 3)
            )
        );
    }

    #[test]
    fn test_nonadjacent_segments_against_an_independent_integer_reference() {
        let point = |n: i32| (n % 3 - 1, n / 3 - 1);
        let p = |n| {
            let (x, y) = point(n);
            DVec3::new(f64::from(x), f64::from(y), 0.)
        };
        let between = |a: i32, b: i32, x: i32| a.min(b) <= x && x <= a.max(b);
        let orient = |i, j, k| {
            let (a, b) = point(i);
            let (x, y) = point(j);
            let (u, v) = point(k);
            (x - a) * (v - b) - (y - b) * (u - a)
        };
        let on = |i, j, k| {
            let (a, b) = point(i);
            let (x, y) = point(j);
            let (u, v) = point(k);
            orient(i, j, k) == 0 && between(a, x, u) && between(b, y, v)
        };
        let segments: Vec<_> = (0..9)
            .flat_map(|i| (0..9).filter(move |&j| j != i).map(move |j| (i, j)))
            .collect();
        let bounds = |i, j| Bounds {
            low: p(i).min(p(j)),
            high: p(i).max(p(j)),
        };
        for &(a, b) in &segments {
            for &(c, d) in &segments {
                let expected = on(a, b, c)
                    || on(a, b, d)
                    || on(c, d, a)
                    || on(c, d, b)
                    || (orient(a, b, c) * orient(a, b, d) < 0
                        && orient(c, d, a) * orient(c, d, b) < 0);
                let met =
                    bounds(a, b).overlaps(bounds(c, d)) && touches([p(a), p(b)], [p(c), p(d)]);
                assert_eq!(met, expected, "{a} {b} {c} {d}");
            }
        }
    }

    #[test]
    fn radial_caps_are_tested_only_when_they_exist() {
        let ring = [Vec2::new(1., 0.), Vec2::new(0.5, 0.), Vec2::new(1., 1.)];
        lathe(&ring, false).unwrap();
        let err = lathe(&ring, true).unwrap_err();
        assert_eq!(err.code, "graph.profile_intersection");
        assert!(err.message.contains("radial end cap"));
        assert_eq!(err.path, "/1");
    }
}
