//! Two-sided cloth and shell contacts. A refitted BVH spans each triangle's
//! previous and predicted pose. Keep a crossing witness in barycentric
//! coordinates, projecting it in every solver pass so both sides carry load.
//! Nonparallel crossing edges share the same BVH, contact cap and budget.
mod crossing;
mod edge;
use super::{Elastic, Tri};
use crate::simulation::bvh::{Bounded, Bounds, Tree};
use crate::{
    check,
    simulation::{Budget, SimulationReport, Solve, Stage},
};
use forge_core::Result;
use glam::DVec3;
use std::collections::HashSet;

const CONTACT_LIMIT: usize = 262_144;

impl Bounds {
    fn swept(body: &Elastic, i: usize) -> Self {
        let a = body.previous[i];
        let b = body.points[i];
        let r = DVec3::splat(body.radius);
        Self {
            low: a.min(b) - r,
            high: a.max(b) + r,
        }
    }
}

struct Facet {
    body: usize,
    ids: Tri,
    owners: u8,
    bounds: Bounds,
}

impl Facet {
    fn envelope(body: &Elastic, [i, j, k]: Tri) -> Bounds {
        Bounds::swept(body, i)
            .union(Bounds::swept(body, j))
            .union(Bounds::swept(body, k))
    }
}

impl Bounded for Facet {
    type Key = (usize, Tri);
    fn bounds(&self) -> Bounds {
        self.bounds
    }
    fn tie(&self) -> Self::Key {
        (self.body, self.ids)
    }
}

fn area([a, b, c]: [DVec3; 3]) -> DVec3 {
    (b - a).cross(c - a)
}

fn barycentric(p: DVec3, [a, b, c]: [DVec3; 3]) -> Option<DVec3> {
    let area = area([a, b, c]);
    let denom = area.length_squared();
    if denom == 0. {
        return None;
    }
    let u = (b - p).cross(c - p).dot(area) / denom;
    let v = (c - p).cross(a - p).dot(area) / denom;
    let weights = DVec3::new(u, v, 1. - u - v);
    if !weights.is_finite() || weights.min_element() < -1e-9 {
        return None;
    }
    let clamped = weights.max(DVec3::ZERO);
    Some(clamped / clamped.element_sum())
}

/// Preserve the side the point came from, independently of face winding.
/// Use the instantaneous moving triangle at the crossing, not its endpoint
/// projection (which may already have slid well beyond the face boundary).
fn witness(
    old: DVec3,
    p: DVec3,
    rest: [DVec3; 3],
    now: [DVec3; 3],
    thickness: f64,
) -> Option<(f64, DVec3)> {
    let start = area(rest).try_normalize()?.dot(old - rest[0]);
    let end = area(now).try_normalize()?.dot(p - now[0]);
    let side = if start.abs() < 1e-12 {
        end.signum()
    } else {
        start.signum()
    };
    if side * end >= thickness {
        return None;
    }
    if side * end >= 0. || start.abs() < 1e-12 {
        return Some((side, barycentric(p, now)?));
    }
    // The signed tetrahedron volume varies cubically in time. A bracket
    // isolates a sign-changing root without relying on a plane linearization.
    let at = |t: f64| {
        let tri = std::array::from_fn(|i| rest[i].lerp(now[i], t));
        (old.lerp(p, t), tri)
    };
    let (mut lo, mut hi) = (0., 1.);
    for _ in 0..32 {
        let mid = (lo + hi) * 0.5;
        let (point, tri) = at(mid);
        if side * area(tri).dot(point - tri[0]) > 0. {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let (point, tri) = at((lo + hi) * 0.5);
    Some((side, barycentric(point, tri)?))
}

struct Contact {
    body: usize,
    vertex: usize,
    face: usize,
    side: f64,
    weights: DVec3,
    lambda: f64,
}

pub(in crate::simulation) struct SurfaceContacts {
    faces: Vec<Facet>,
    tree: Option<Tree>,
    contacts: Vec<Contact>,
    edge_contacts: Vec<edge::Contact>,
}

impl SurfaceContacts {
    pub(in crate::simulation) fn new(bodies: &[Elastic]) -> Result<Self> {
        let mut faces = vec![];
        for (body, b) in bodies.iter().enumerate() {
            if b.radius == 0. {
                continue;
            }
            check(
                faces.len() + b.triangles.len() <= crate::simulation::estimate::SURFACE_TRIANGLES,
                "deformable face budget exceeded",
            )?;
            let mut seen = HashSet::with_capacity(b.triangles.len() * 2);
            faces.extend(b.triangles.iter().map(|&ids| Facet {
                body,
                ids,
                owners: edge::claim(ids, &mut seen),
                bounds: Facet::envelope(b, ids),
            }));
        }
        let tree = (!faces.is_empty()).then(|| Tree::build(&mut faces, 0));
        Ok(Self {
            faces,
            tree,
            contacts: vec![],
            edge_contacts: vec![],
        })
    }

    pub(in crate::simulation) fn detect(
        &mut self,
        bodies: &[Elastic],
        budget: &mut Budget,
    ) -> Result<()> {
        let Some(tree) = &mut self.tree else {
            return Ok(());
        };
        self.contacts.clear();
        for f in &mut self.faces {
            f.bounds = Facet::envelope(&bodies[f.body], f.ids);
        }
        tree.refit(&self.faces);
        let mut hits = vec![];
        for (body, a) in bodies.iter().enumerate() {
            for (vertex, &p) in a.points.iter().enumerate() {
                hits.clear();
                tree.query(Bounds::swept(a, vertex), &self.faces, &mut hits, budget)?;
                for &face in &hits {
                    let f = &self.faces[face];
                    if body == f.body
                        && f.ids.iter().any(|&id| {
                            id == vertex || a.neighbors[vertex].binary_search(&id).is_ok()
                        })
                    {
                        // Do not inflate local one-ring or bend links.
                        continue;
                    }
                    let b = &bodies[f.body];
                    let previous = f.ids.map(|id| b.previous[id]);
                    let next = f.ids.map(|id| b.points[id]);
                    if let Some((side, weights)) =
                        witness(a.previous[vertex], p, previous, next, a.radius + b.radius)
                    {
                        check(
                            self.contacts.len() < CONTACT_LIMIT,
                            "deformable contact budget exceeded",
                        )?;
                        self.contacts.push(Contact {
                            body,
                            vertex,
                            face,
                            side,
                            weights,
                            lambda: 0.,
                        });
                    }
                }
            }
        }
        self.edge_contacts.clear();
        let available = CONTACT_LIMIT - self.contacts.len();
        tree.pairs(&self.faces, budget, |a, b, budget| {
            edge::collect(a, b, bodies, &mut self.edge_contacts, available, budget)
        })
    }

    pub(in crate::simulation) fn project(
        &mut self,
        bodies: &mut [Elastic],
        budget: &mut Budget,
        report: &mut SimulationReport,
        relax: bool,
    ) -> Solve<()> {
        Stage::SurfaceScan.check(budget.charge(self.contacts.len() + self.edge_contacts.len()))?;
        for contact in &mut self.contacts {
            let f = &self.faces[contact.face];
            let a = &bodies[contact.body];
            let b = &bodies[f.body];
            let tri = f.ids.map(|i| b.points[i]);
            let Some(normal) = area(tri).try_normalize() else {
                continue;
            };
            let n = normal * contact.side;
            let p = a.points[contact.vertex];
            let w = barycentric(p, tri).unwrap_or(contact.weights);
            let q = w.x * tri[0] + w.y * tri[1] + w.z * tri[2];
            let depth = a.radius + b.radius - (p - q).dot(n);
            if depth <= 1e-10 && (!relax || contact.lambda == 0.) {
                continue;
            }
            let free = a.weights[contact.vertex];
            let support = DVec3::from_array(f.ids.map(|i| b.weights[i]));
            let denom = free + (w * w).dot(support);
            if denom == 0. && depth <= 1e-10 {
                contact.lambda = 0.;
                continue;
            }
            Stage::SurfaceContact(a.slot, b.slot)
                .check(check(denom > 0., "conflicting pinned deformable surfaces"))?;
            let increment = (depth / denom).max(-contact.lambda);
            contact.lambda += increment;
            let correction = n * increment;
            bodies[contact.body].points[contact.vertex] += free * correction;
            for (id, factor) in f.ids.into_iter().zip((support * w).to_array()) {
                bodies[f.body].points[id] -= factor * correction;
            }
            report.body_contacts += 1;
        }
        for edge in &mut self.edge_contacts {
            edge.project(bodies, report, relax)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn witness_uses_time_of_impact_for_a_sliding_triangle_on_either_side() {
        let base = [DVec3::ZERO, DVec3::X, DVec3::Y];
        let other = base.map(|v| v + DVec3::X * 2.);
        let path = DVec3::new(1.3, 0.2, 0.);
        for direction in [-1., 1.] {
            let offset = DVec3::Z * direction;
            let (side, weights) = witness(path + offset, path - offset, base, other, 0.01).unwrap();
            assert_eq!(side, direction);
            assert!(weights.abs_diff_eq(DVec3::new(0.5, 0.3, 0.2), 1e-8));
        }
        assert!(witness(path + DVec3::Z, path - DVec3::Z, base, base, 0.01).is_none());
    }
}
