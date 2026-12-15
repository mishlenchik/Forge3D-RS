//! Interior edge/edge witnesses cover narrow crossing strips even when all
//! vertices stay outside the opposing face. The impact normal fixes the side
//! of separation, while the current intersection can slide along the edges.
use super::{crossing, Bounds, Budget, Elastic, Facet, SimulationReport, Solve, Stage, Tri};
use crate::check;
use forge_core::Result;
use glam::DVec3;
use std::collections::HashSet;

type Pair = [usize; 2];

fn ends(ids: Tri, k: usize) -> Pair {
    let (i, j) = (ids[k], ids[(k + 1) % 3]);
    [i.min(j), i.max(j)]
}

/// The first triangle touching an undirected edge owns that edge. Input
/// order is deterministic and no result depends on hash iteration order.
pub(super) fn claim(ids: Tri, seen: &mut HashSet<Pair>) -> u8 {
    let mut mask = 0;
    for k in 0..3 {
        if seen.insert(ends(ids, k)) {
            mask |= 1 << k;
        }
    }
    mask
}

impl Facet {
    fn edges(&self) -> impl Iterator<Item = Pair> + '_ {
        (0..3)
            .filter(|&k| self.owners & (1 << k) != 0)
            .map(|k| ends(self.ids, k))
    }
}

fn frame([a, b, c, d]: [DVec3; 4]) -> [DVec3; 3] {
    // Signed separation vector between points on the lines: r + u*e - v*f.
    [a - c, b - a, d - c]
}

#[derive(Clone, Copy)]
struct Witness {
    u: f64,
    v: f64,
    normal: DVec3,
}

fn interior([r, e, f]: [DVec3; 3]) -> Option<Witness> {
    let cross = e.cross(f);
    let squared = cross.length_squared();
    // Vertex/triangle and particle contacts handle endpoints. Parallel
    // lines do not define a unique common normal through an interior hit.
    if squared <= 1e-20 * e.length_squared() * f.length_squared() {
        return None;
    }
    let u = f.cross(r).dot(cross) / squared;
    let v = e.cross(r).dot(cross) / squared;
    let inside = |x: f64| x > 1e-9 && x < 1. - 1e-9;
    if !inside(u) || !inside(v) {
        return None;
    }
    Some(Witness {
        u,
        v,
        normal: cross / squared.sqrt(),
    })
}

fn witness(before: [DVec3; 4], after: [DVec3; 4], thickness: f64) -> Option<Witness> {
    let start = frame(before);
    let end = frame(after);
    let [dr, de, df] = std::array::from_fn(|k| end[k] - start[k]);
    let hit = crossing::first(start, end, |t| {
        let pose = std::array::from_fn(|k| start[k].lerp(end[k], t));
        let mut w = interior(pose)?;
        let speed = dr + de * w.u - df * w.v;
        let approach = speed.dot(w.normal);
        if approach.abs() <= 1e-12 * speed.length() {
            return None;
        }
        w.normal *= -approach.signum();
        Some(w)
    });
    if hit.is_some() {
        return hit;
    }
    let mut w = interior(end)?;
    let gap = w.normal.dot(end[0]);
    if gap.abs() >= thickness {
        return None;
    }
    if gap < 0. {
        w.normal = -w.normal;
    }
    Some(w)
}

pub(super) struct Contact {
    bodies: [usize; 2],
    left: Pair,
    right: Pair,
    at: Witness,
    lambda: f64,
}

fn bounds(body: &Elastic, [a, b]: Pair) -> Bounds {
    Bounds::swept(body, a).union(Bounds::swept(body, b))
}

fn local(body: &Elastic, a: Pair, b: Pair) -> bool {
    a.iter().any(|&i| {
        b.iter()
            .any(|&j| body.neighbors[i].binary_search(&j).is_ok())
    })
}

pub(super) fn collect(
    a: &Facet,
    b: &Facet,
    bodies: &[Elastic],
    contacts: &mut Vec<Contact>,
    available: usize,
    budget: &mut Budget,
) -> Result<()> {
    if a.owners == 0 || b.owners == 0 {
        return Ok(());
    }
    let same = a.body == b.body;
    if same && a.ids.iter().any(|id| b.ids.contains(id)) {
        return Ok(());
    }
    let x = &bodies[a.body];
    let y = &bodies[b.body];
    for left in a.edges() {
        let bx = bounds(x, left);
        if !bx.overlaps(b.bounds) {
            continue;
        }
        for right in b.edges() {
            if !bx.overlaps(bounds(y, right)) || (same && local(x, left, right)) {
                continue;
            }
            budget.charge(1)?;
            let points =
                |a: &[DVec3], b: &[DVec3]| [a[left[0]], a[left[1]], b[right[0]], b[right[1]]];
            if let Some(at) = witness(
                points(&x.previous, &y.previous),
                points(&x.points, &y.points),
                x.radius + y.radius,
            ) {
                check(
                    contacts.len() < available,
                    "deformable contact budget exceeded",
                )?;
                contacts.push(Contact {
                    bodies: [a.body, b.body],
                    left,
                    right,
                    at,
                    lambda: 0.,
                });
            }
        }
    }
    Ok(())
}

impl Contact {
    pub(super) fn project(
        &mut self,
        bodies: &mut [Elastic],
        report: &mut SimulationReport,
        relax: bool,
    ) -> Solve<()> {
        let [a, b] = self.bodies;
        let Witness {
            mut u,
            mut v,
            normal,
        } = self.at;
        let [i, j] = self.left;
        let [k, l] = self.right;
        let x = &bodies[a];
        let y = &bodies[b];
        // Long strips can change projected overlap as the links recover.
        // Refresh the intersection in the impact plane; retain the swept
        // witness if the finite edges have already slid past each other.
        let [r, e, f] = frame([x.points[i], x.points[j], y.points[k], y.points[l]]);
        let denom = e.cross(f).dot(normal);
        if denom.abs() > 1e-10 * e.length() * f.length() {
            let a = f.cross(r).dot(normal) / denom;
            let b = e.cross(r).dot(normal) / denom;
            if (0.0..=1.).contains(&a) && (0.0..=1.).contains(&b) {
                u = a;
                v = b;
            }
        }
        let p = x.points[i].lerp(x.points[j], u);
        let q = y.points[k].lerp(y.points[l], v);
        let depth = x.radius + y.radius - normal.dot(p - q);
        if depth <= 1e-10 && (!relax || self.lambda == 0.) {
            return Ok(());
        }
        let factors = [
            x.weights[i] * (1. - u),
            x.weights[j] * u,
            y.weights[k] * (1. - v),
            y.weights[l] * v,
        ];
        let sum = factors[0] * (1. - u) + factors[1] * u + factors[2] * (1. - v) + factors[3] * v;
        if sum == 0. && depth <= 1e-10 {
            self.lambda = 0.;
            return Ok(());
        }
        Stage::SurfaceContact(x.slot, y.slot)
            .check(check(sum > 0., "conflicting pinned deformable edges"))?;
        // Unilateral projected Gauss-Seidel: a later constraint can undo
        // excess separation but cannot make an edge exert a tensile force.
        let increment = (depth / sum).max(-self.lambda);
        self.lambda += increment;
        let delta = normal * increment;
        bodies[a].points[i] += delta * factors[0];
        bodies[a].points[j] += delta * factors[1];
        bodies[b].points[k] -= delta * factors[2];
        bodies[b].points[l] -= delta * factors[3];
        report.body_contacts += 1;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn interior_hit_uses_impact_coordinates_and_rejects_separated_or_parallel_lines() {
        let a = [-DVec3::X, DVec3::X];
        let lines = |x: f64, z: f64| [a[0], a[1], DVec3::new(x, -1., z), DVec3::new(x, 3., z)];
        for sign in [-1., 1.] {
            let contact = witness(lines(0., sign), lines(1.5, -sign), 0.002).unwrap();
            assert!((contact.u - 0.875).abs() < 1e-12);
            assert!((contact.v - 0.25).abs() < 1e-12);
            assert_eq!(contact.normal, -DVec3::Z * sign);
        }
        assert!(witness(lines(4., 1.), lines(4., -1.), 0.002).is_none());
        assert!(witness(lines(0., 1.), lines(0., 0.1), 0.002).is_none());
        assert!(witness(lines(0., 1.), lines(0., 0.001), 0.002).is_some());
        let parallel = |z: f64| [a[0], a[1], a[0] + DVec3::Z * z, a[1] + DVec3::Z * z];
        assert!(witness(parallel(1.), parallel(-1.), 0.002).is_none());
    }

    #[test]
    fn same_sign_endpoints_and_an_initial_miss_do_not_hide_the_second_crossing() {
        // Signed volume = t - 3/16 - t². Both endpoints are negative.
        // At t=1/4, u is outside; at t=3/4, both coordinates are interior.
        let pose = |t: f64| {
            let r = DVec3::new(0.5 - t, t, t - 0.1875);
            [r, r + DVec3::X, DVec3::ZERO, DVec3::new(0., 1., t)]
        };
        let w = witness(pose(0.), pose(1.), 0.001).unwrap();
        assert!((w.u - 0.25).abs() < 1e-10 && (w.v - 0.75).abs() < 1e-10);
        assert!(w.normal.z > 0.);
    }
}
