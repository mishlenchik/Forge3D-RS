//! Continuous SAT for translating convex pairs. Each axis contributes one
//! time interval of projected overlap. Intersect all intervals, process the
//! earliest impact, then recompute over the unspent portion of the substep.
//! Rotating hulls stay on the discrete angular solver.
use super::{resolve, Budget, MeshCollider, PhysicsSimConfig, Rigid, SimulationReport, SKIN};
use crate::check;
use crate::simulation::step::{Solve, Stage};
use forge_core::Result;
use glam::{DQuat, DVec3};

struct Event {
    a: usize,
    b: usize,
    fraction: f64,
    normal: DVec3,
}

impl Rigid {
    /// Pose centers currently contain *predicted endpoints*. Express the
    /// projected separating intervals relative to that common end time.
    fn time_of_impact(
        &self,
        b: &Rigid,
        dt: f64,
        budget: &mut Budget,
    ) -> Result<Option<(f64, DVec3)>> {
        let travel = (b.velocity - self.velocity) * dt;
        let speed2 = travel.length_squared();
        if speed2 <= (0.25 * self.inner_radius.min(b.inner_radius)).powi(2)
            || self.omega.length_squared() > 1e-18
            || b.omega.length_squared() > 1e-18
        {
            return Ok(None);
        }
        let start = b.pose.center - self.pose.center - travel;
        let nearest = (-start.dot(travel) / speed2).clamp(0., 1.);
        if (start + nearest * travel).length_squared() > (self.radius + b.radius + SKIN).powi(2) {
            return Ok(None);
        }
        let mut first = f64::NEG_INFINITY;
        let mut last = 1f64;
        let mut normal = DVec3::ZERO;
        let overlapping = self.visit_axes(b, budget, |axis, budget| {
            budget.charge(self.shape.len() + b.shape.len())?;
            let (lo, hi) = self.support(axis);
            let (min, max) = b.support(axis);
            let speed = travel.dot(axis);
            if speed.abs() < 1e-14 {
                if lo > max + SKIN || min > hi + SKIN {
                    return Ok(false);
                }
                return Ok(true);
            }
            let enter = 1. + (lo - max) / speed;
            let exit = 1. + (hi - min) / speed;
            if enter.min(exit) > first {
                first = enter.min(exit);
                normal = if speed > 0. { -axis } else { axis };
            }
            last = last.min(enter.max(exit));
            Ok(last >= first.max(0.))
        })?;
        if !overlapping {
            return Ok(None);
        }
        // Existing penetrations belong to the position solver. A mere
        // instantaneous grazing touch cannot transfer a normal impulse.
        if first < -1e-10 || first >= last || normal == DVec3::ZERO {
            return Ok(None);
        }
        Ok(Some((first.max(0.), normal)))
    }

    fn blocked_before(
        &self,
        remaining: f64,
        floor: f64,
        proxy: Option<&MeshCollider>,
        budget: &mut Budget,
    ) -> Result<bool> {
        let before = self.velocity * remaining;
        let impact_low = self.support(DVec3::Z).0 - before.z;
        let initial_low = impact_low + self.old.center.z - (self.pose.center.z - before.z);
        if initial_low > floor + SKIN && impact_low < floor - SKIN {
            return Ok(true);
        }
        if let Some(proxy) = proxy {
            budget.charge(self.shape.len())?;
            for &v in &self.shape {
                let start = self.old.point(v).as_vec3();
                let end = (self.pose.point(v) - before).as_vec3();
                if proxy.resolve_metered(start, end, 0., budget)?.is_some() {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    pub(in crate::simulation) fn sweep_pairs(
        bodies: &mut [Self],
        dt: f64,
        cfg: &PhysicsSimConfig,
        proxy: Option<&MeshCollider>,
        budget: &mut Budget,
        report: &mut SimulationReport,
    ) -> Solve<()> {
        let mut time = dt;
        let floor = f64::from(cfg.contact.floor_z_m);
        let mut events = 0;
        while time > 1e-12 && bodies.len() > 1 {
            let mut earliest: Option<Event> = None;
            Stage::Sweep.check(budget.charge(bodies.len() * bodies.len()))?;
            // Bodies are already in canonical part-ID order, including ties.
            for (j, b) in bodies.iter().enumerate() {
                for (i, a) in bodies[..j].iter().enumerate() {
                    let pair = Stage::Pair(a.slot, b.slot);
                    let Some((fraction, normal)) = pair.check(a.time_of_impact(b, time, budget))?
                    else {
                        continue;
                    };
                    if earliest.as_ref().is_some_and(|e| e.fraction <= fraction) {
                        continue;
                    }
                    let remaining = time * (1. - fraction);
                    if pair.check(a.blocked_before(remaining, floor, proxy, budget))?
                        || pair.check(b.blocked_before(remaining, floor, proxy, budget))?
                    {
                        continue;
                    }
                    earliest = Some(Event {
                        a: i,
                        b: j,
                        fraction,
                        normal,
                    });
                }
            }
            let Some(event) = earliest else { break };
            events += 1;
            Stage::Sweep.check(check(
                events <= 128,
                "too many continuous impacts; increase substeps",
            ))?;
            time *= 1. - event.fraction;
            let (prefix, suffix) = bodies.split_at_mut(event.b);
            let (a, b) = (&mut prefix[event.a], &mut suffix[0]);
            let pair = Stage::Pair(a.slot, b.slot);
            pair.check(check(
                a.inverse_mass + b.inverse_mass > 0.,
                "two prescribed rigid sweeps conflict",
            ))?;
            let (end_a, end_b) = (a.pose, b.pose);
            for body in [&mut *a, &mut *b] {
                body.pose.center -= body.velocity * time;
                // The support rays for the remaining segment start at the
                // latest impact, not at the start of a now-broken trajectory.
                body.old = body.pose;
            }
            let contact = pair.check(a.manifold(b, event.normal, 0.))?;
            resolve(Some(a), b, contact, cfg.contact);
            for (body, end) in [(a, end_a), (b, end_b)] {
                if body.inverse_mass == 0. {
                    body.pose = end;
                } else {
                    body.pose.center += body.velocity * time;
                    body.pose.rotation = (DQuat::from_scaled_axis(body.omega * time)
                        * body.pose.rotation)
                        .normalize();
                }
            }
            report.body_contacts += 1;
        }
        Ok(())
    }
}

#[cfg(test)]
mod dense_tests {
    use super::*;
    use crate::{primitive, HalfEdgeMesh, Primitive};
    use forge_core::{SceneBody, Vec3};

    fn hull(scale: Vec3) -> (Rigid, Vec<DVec3>) {
        let mut mesh = primitive(&Primitive::Icosphere {
            radius: 0.5,
            subdivisions: 1,
        })
        .unwrap();
        for p in &mut mesh.positions {
            *p *= scale;
        }
        let top = HalfEdgeMesh::new(&mesh).unwrap();
        // Do not use the short list of nearly parallel directions: the
        // authored f32 coordinates have small but real differences.
        let edges = top
            .half_edges
            .iter()
            .enumerate()
            .filter_map(|(id, h)| {
                let twin = h.twin?;
                if twin <= id {
                    return None;
                }
                let at = |i: u32| top.mesh.positions[i as usize].as_dvec3();
                Some((at(h.origin) - at(top.half_edges[twin].origin)).normalize())
            })
            .collect();
        (
            Rigid::new(
                0,
                &SceneBody::rigid("test"),
                &top,
                Default::default(),
                DVec3::ZERO,
            )
            .unwrap(),
            edges,
        )
    }

    #[test]
    fn accelerated_axes_match_exhaustive_half_spaces_and_impact_times() {
        let (mut a, edges_a) = hull(Vec3::new(1.2, 0.75, 0.5));
        let (mut b, edges_b) = hull(Vec3::new(0.7, 1.1, 0.93));
        assert!(
            a.edges.len() * b.edges.len() > 1024,
            "must exercise the normal-map path: {} x {}",
            a.edges.len(),
            b.edges.len()
        );
        let mut edge_first = 0;
        for k in 0..48 {
            let t = k as f64;
            a.pose.rotation = DQuat::from_rotation_y(0.23 * t) * DQuat::from_rotation_z(0.87 * t);
            b.pose.rotation = DQuat::from_rotation_x(1.31 * t) * DQuat::from_rotation_y(-0.43 * t);
            let direction =
                DVec3::new((0.17 * t).cos(), (0.82 * t).sin(), (0.13 * t).cos()).normalize();
            a.pose.center = DVec3::ZERO;
            b.pose.center = DVec3::ZERO;
            b.velocity = -3. * direction;
            // With the two centres coincident at t=1, the ray of positive
            // separation d*direction exits A-B at min_i(plane_i / cosine_i).
            // Enumerate *every* edge cross here, without sphere or arc culling.
            let qa = a.pose.rotation;
            let qb = b.pose.rotation;
            let mut planes = vec![];
            let mut radius = f64::INFINITY;
            let mut limiting_edge = false;
            let mut add = |axis: DVec3, edge: bool| {
                let (lo, hi) = a.support(axis);
                let (min, max) = b.support(axis);
                for (distance, normal) in [(hi - min, axis), (max - lo, -axis)] {
                    let cosine = direction.dot(normal);
                    planes.push((distance, cosine));
                    if cosine > 0. && distance / cosine < radius {
                        radius = distance / cosine;
                        limiting_edge = edge;
                    }
                }
            };
            for face in &a.planes {
                add(qa * face.normal, false);
            }
            for face in &b.planes {
                add(qb * face.normal, false);
            }
            for &e in &edges_a {
                for &f in &edges_b {
                    let n = (qa * e).cross(qb * f);
                    if n.length_squared() > 1e-16 {
                        add(n.normalize(), true);
                    }
                }
            }
            edge_first += usize::from(limiting_edge);
            let mut budget = Budget::new(10_000_000);
            let (toi, _) = a.time_of_impact(&b, 1., &mut budget).unwrap().unwrap();
            assert!(
                (toi - (1. - radius / 3.)).abs() < 1e-10,
                "impact in sample {k}: got {toi}, expected {}",
                1. - radius / 3.
            );
            for gap in [radius * 0.5, radius - 1e-6, radius + 1e-6] {
                b.pose.center = gap * direction;
                let expected = planes
                    .iter()
                    .map(|&(d, c)| d - c * gap)
                    .fold(f64::INFINITY, f64::min);
                let contact = a.contact(&b, &mut budget).unwrap();
                assert_eq!(
                    contact.is_some(),
                    expected >= -SKIN,
                    "gap {gap} in sample {k}"
                );
                if let Some(hit) = contact {
                    assert!(
                        (hit.depth - expected.max(0.)).abs() < 1e-10,
                        "depth in sample {k}: got {}, expected {}",
                        hit.depth,
                        expected
                    );
                }
            }
        }
        assert!(edge_first > 0, "test must include edge-only contacts");
    }
}
