//! Accelerated SAT for dense convex solids. The normal cone of each edge
//! traces a short great-circle arc between its adjacent surface normals.
//! A facet of A - B spanned by two edges requires a common normal on the
//! arc of A and the antipodal arc of B. This prunes *directions* only:
//! projected extrema are still computed on the actual hull vertices.
use super::{Budget, Rigid};
use crate::simulation::bvh::{Bounded, Bounds, Tree};
use forge_core::Result;
use glam::DVec3;

pub(super) struct EdgeArc {
    id: usize,
    axis: DVec3,
    start: DVec3,
    end: DVec3,
    center: DVec3,
    radius: f64,
    slop: f64,
}

impl EdgeArc {
    pub fn new(id: usize, axis: DVec3, mut start: DVec3, mut end: DVec3) -> Self {
        if start.cross(end).dot(axis) < 0. {
            std::mem::swap(&mut start, &mut end);
        }
        // Accommodate small departures from planarity in imported polygons.
        let slop = 1e-9 + start.dot(axis).abs().max(end.dot(axis).abs());
        let center = (start + end).normalize_or_zero();
        let radius = center.distance(start).max(center.distance(end)) + 2. * slop;
        Self {
            id,
            axis,
            start,
            end,
            center,
            radius,
            slop,
        }
    }

    fn bounds_at(&self, c: DVec3) -> Bounds {
        let r = DVec3::splat(self.radius);
        Bounds {
            low: c - r,
            high: c + r,
        }
    }
}

impl Bounded for EdgeArc {
    type Key = usize;
    fn bounds(&self) -> Bounds {
        self.bounds_at(self.center)
    }
    fn tie(&self) -> Self::Key {
        self.id
    }
}

pub(super) struct GaussMap {
    arcs: Vec<EdgeArc>,
    tree: Option<Tree>,
}

impl GaussMap {
    pub fn new(mut arcs: Vec<EdgeArc>) -> Self {
        let tree = (!arcs.is_empty()).then(|| Tree::build(&mut arcs, 0));
        Self { arcs, tree }
    }
}

impl Rigid {
    /// Return false on a separating direction so the caller can stop before
    /// generating the remaining edge pairs. The direct loop is cheaper for
    /// small polyhedra and preserves their established tie-breaking order.
    pub(super) fn visit_axes(
        &self,
        b: &Self,
        budget: &mut Budget,
        mut visit: impl FnMut(DVec3, &mut Budget) -> Result<bool>,
    ) -> Result<bool> {
        let qa = self.pose.rotation;
        let qb = b.pose.rotation;
        budget.charge(self.planes.len() + b.planes.len())?;
        for axis in self
            .planes
            .iter()
            .map(|p| qa * p.normal)
            .chain(b.planes.iter().map(|p| qb * p.normal))
        {
            if !visit(axis, budget)? {
                return Ok(false);
            }
        }
        if self.edges.len() * b.edges.len() <= 1024 {
            budget.charge(self.edges.len() * b.edges.len())?;
            for &e in &self.edges {
                for &f in &b.edges {
                    let n = (qa * e).cross(qb * f);
                    if n.length_squared() > 1e-16 && !visit(n.normalize(), budget)? {
                        return Ok(false);
                    }
                }
            }
            return Ok(true);
        }
        let Some(tree) = &b.gauss.tree else {
            return Ok(true);
        };
        let to_b = qb.conjugate() * qa;
        let mut hits = vec![];
        for a in &self.gauss.arcs {
            let center = -(to_b * a.center);
            hits.clear();
            tree.query(a.bounds_at(center), &b.gauss.arcs, &mut hits, budget)?;
            let axis = to_b * a.axis;
            let start = to_b * a.start;
            let end = to_b * a.end;
            for &id in &hits {
                let f = &b.gauss.arcs[id];
                if center.distance_squared(f.center) > (a.radius + f.radius).powi(2) {
                    continue;
                }
                // The two endpoints of each arc must straddle the other
                // edge's perpendicular plane, with compatible orientation.
                // Include endpoints: coincident boundaries are not holes.
                let lo = start.dot(f.axis);
                let hi = end.dot(f.axis);
                let p = f.start.dot(axis);
                let q = f.end.dot(axis);
                let eps = a.slop + f.slop;
                if (lo >= -eps && hi <= eps && p >= -eps && q <= eps)
                    || (lo <= eps && hi >= -eps && p <= eps && q >= -eps)
                {
                    let n = axis.cross(f.axis);
                    if n.length_squared() > 1e-16 && !visit(qb * n.normalize(), budget)? {
                        return Ok(false);
                    }
                }
            }
        }
        Ok(true)
    }
}
