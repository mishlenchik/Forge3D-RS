//! A substep only mutates private staging data. Keep typed stage and source
//! indices on failure, formatting human-readable diagnostics off the hot path.
use super::{estimate::Plan, Rigid, SimulationReport, SurfaceContacts};
use crate::{KernelDiagnostic, MeshCollider};
use forge_core::{ForgeError, KernelSuggestion, PhysicsSimConfig, Result, SceneBody};

#[derive(Clone, Copy)]
pub(super) enum Stage {
    Curve(usize),
    SurfaceScan,
    Sweep,
    Support,
    Deform(usize),
    SurfaceContact(usize, usize),
    Pair(usize, usize),
    Boundary(usize),
    Velocity(usize),
}

pub(super) struct Failure(Stage, ForgeError);
pub(super) type Solve<T> = std::result::Result<T, Failure>;

impl Stage {
    pub(super) fn check<T>(self, result: Result<T>) -> Solve<T> {
        result.map_err(|cause| Failure(self, cause))
    }
}

fn exhausted(work_limit: u64, overrun: usize, finished: u32, message: String) -> KernelDiagnostic {
    // All base work for the complete request was reserved up front. A
    // rejected charge proves that at least this much work was required.
    let hint = if finished == 0 {
        "the first step reached this budget; simplify geometry or shorten the trial".into()
    } else {
        format!("retry through step {finished} or simplify the colliding geometry")
    };
    let issue = KernelDiagnostic::new("simulation.dynamic_work_limit", "/steps", message, hint)
        .budget(work_limit.saturating_add(overrun as u64), work_limit);
    if finished == 0 {
        issue
    } else {
        issue.suggest("/steps", KernelSuggestion::Integer(u64::from(finished)))
    }
}

impl Failure {
    pub(super) fn diagnostic(
        self,
        plan: &Plan<'_>,
        bodies: &[SceneBody],
        k: u32,
        substeps: u32,
    ) -> KernelDiagnostic {
        let finished = (k - 1) / substeps;
        let message = format!(
            "step {}, substep {}/{}: {}",
            finished + 1,
            (k - 1) % substeps + 1,
            substeps,
            self.1
        );
        if plan.budget.overrun > 0 {
            return exhausted(
                plan.estimate.work_limit,
                plan.budget.overrun,
                finished,
                message,
            );
        }
        let spec = |slot: usize| plan.ordered[slot].spec;
        let body = |slot| format!("/bodies/{}/part", spec(slot));
        let (code, path, hint) = match self.0 {
            Stage::Curve(i) => (
                "simulation.curve_sample",
                format!("/bindings/{i}/curve"),
                "check Bezier handle times and reduce extreme curve or noise values",
            ),
            Stage::SurfaceScan => (
                "simulation.surface_scan",
                "/bodies".to_owned(),
                "reduce cloth density or thickness and separate overlapping panels",
            ),
            Stage::Sweep => (
                "simulation.rigid_sweep",
                "/bodies".to_owned(),
                "reduce the speed of approaching solids or increase substeps",
            ),
            Stage::Support => (
                "simulation.support",
                "/bodies".to_owned(),
                "reduce the number or complexity of stacked bodies",
            ),
            Stage::Deform(slot) => (
                "simulation.deformation",
                body(slot),
                "increase substeps and check pinned vertices and shell volume",
            ),
            Stage::SurfaceContact(left, right) => {
                let a = spec(left);
                let b = spec(right);
                let message = if a == b {
                    format!("{message} (body {a})")
                } else {
                    format!("{message} (bodies {a} and {b})")
                };
                return KernelDiagnostic::new(
                    "simulation.surface_contact",
                    format!("/bodies/{b}/pinned_vertices"),
                    message,
                    "separate pinned surfaces or adjust their animation and thickness",
                );
            }
            Stage::Pair(first, second) => {
                let a = spec(first);
                let b = spec(second);
                return KernelDiagnostic::new(
                    "simulation.contact_pair",
                    body(second),
                    format!("{message} (bodies {a} and {b})"),
                    "avoid conflicting prescribed paths or coincident pins; leave a movable body",
                );
            }
            Stage::Boundary(slot) => {
                let i = spec(slot);
                let path = if bodies[i].pinned_vertices.is_empty() {
                    body(slot)
                } else {
                    format!("/bodies/{i}/pinned_vertices")
                };
                (
                    "simulation.boundary",
                    path,
                    "keep prescribed motion and anchors clear of the floor and static collider",
                )
            }
            Stage::Velocity(slot) => (
                "simulation.trajectory",
                body(slot),
                "reduce extreme speeds or stiffness and increase substeps",
            ),
        };
        KernelDiagnostic::new(code, path, message, hint)
    }
}

pub(super) struct Step<'a> {
    pub dt: f64,
    pub time: f32,
    pub config: &'a PhysicsSimConfig,
    pub proxy: Option<&'a MeshCollider>,
}

impl Step<'_> {
    pub(super) fn advance(
        &self,
        plan: &mut Plan<'_>,
        surfaces: &mut SurfaceContacts,
        report: &mut SimulationReport,
    ) -> Solve<()> {
        let Plan {
            rigid,
            elastic,
            budget,
            curves,
            ..
        } = plan;
        let Self {
            dt,
            time,
            config,
            proxy,
        } = *self;
        let gravity = config.gravity_m_s2.as_dvec3();
        for body in &mut *rigid {
            body.predict(dt, gravity, body.driver.sample(time, curves)?);
        }
        for body in &mut *elastic {
            body.predict(dt, config, body.driver.sample(time, curves)?);
        }
        Stage::SurfaceScan.check(surfaces.detect(elastic, budget))?;
        Rigid::sweep_pairs(rigid, dt, config, proxy, budget, report)?;
        Stage::Support.check(Rigid::settle_columns(rigid, config, proxy, budget, report))?;
        for pass in 0..config.iterations {
            for body in &mut *elastic {
                Stage::Deform(body.slot).check(body.project(dt, config))?;
            }
            surfaces.project(elastic, budget, report, true)?;
            if pass + 1 == config.iterations {
                // Finish with a one-sided feasibility sweep. Relaxing a
                // redundant contact must not retract another contact on
                // the very last pass. No springs or BVH queries are rerun.
                surfaces.project(elastic, budget, report, false)?;
            }
            for i in 0..rigid.len() {
                let (previous, b) = rigid.split_at_mut(i);
                for a in previous {
                    if Stage::Pair(a.slot, b[0].slot).check(a.collide(&mut b[0], config, budget))? {
                        report.body_contacts += 1;
                    }
                }
            }
            for i in 0..elastic.len() {
                let (previous, b) = elastic.split_at_mut(i);
                for a in previous {
                    Stage::Pair(a.slot, b[0].slot).check(a.couple(&mut b[0], budget, report))?;
                }
                for other in &mut *rigid {
                    Stage::Pair(other.slot, b[0].slot)
                        .check(b[0].rigid(other, dt, budget, report))?;
                }
                Stage::Boundary(b[0].slot)
                    .check(b[0].environment(config, proxy, budget, report))?;
            }
            for body in &mut *rigid {
                Stage::Boundary(body.slot)
                    .check(body.environment(config, proxy, budget, report))?;
            }
        }
        for body in rigid {
            Stage::Velocity(body.slot).check(body.finish(f64::from(config.contact.floor_z_m)))?;
        }
        for body in elastic {
            Stage::Velocity(body.slot).check(body.finish(dt, config))?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::simulation::Budget;
    use forge_core::{Mesh, Vec3};

    #[test]
    fn swept_proxy_clips_distant_queries_and_charges_candidates_even_on_a_miss() {
        // An open triangle soup can contain many coplanar surfaces.
        let proxy = MeshCollider::from_engine_mesh(&Mesh {
            positions: vec![Vec3::new(-1., 0., -1.), Vec3::Z, Vec3::new(1., 0., -1.)],
            faces: vec![vec![0, 1, 2]; 256],
            ..Default::default()
        })
        .unwrap();
        let mut budget = Budget::new(3);
        let up = Vec3::Z;
        // Stationary: just the root. Short downward sweep: two roots.
        assert!(proxy
            .resolve_metered(up, up, 0., &mut budget)
            .unwrap()
            .is_none());
        assert!(proxy
            .resolve_metered(up, up * 0.9, 0., &mut budget)
            .unwrap()
            .is_none());
        assert_eq!(budget.remaining, 0);

        // Within the root box but outside all triangles. Reject the query
        // promptly if its leaves alone cannot fit the remaining allowance.
        let corner = Vec3::new(0.9, -0.9, 0.);
        let mut budget = Budget::new(255);
        assert!(proxy
            .resolve_metered(corner, corner, 0., &mut budget)
            .is_err());
        assert!(budget.overrun > 0);
        assert!(proxy.resolve(corner, corner, 0.).is_none());

        let mut budget = Budget::new(1024);
        assert_eq!(
            proxy.resolve_metered(up, -up, 0., &mut budget).unwrap(),
            Some((up, up))
        );
        assert!(budget.remaining < 1024 - 256);
    }

    #[test]
    fn dynamic_budget_reports_the_rejected_charge_and_only_complete_prefixes() {
        let mut budget = Budget::new(9);
        budget.charge(6).unwrap();
        assert!(budget.charge(7).is_err());
        assert_eq!(budget.overrun, 4);
        for completed in [0, 2] {
            let d = exhausted(9, budget.overrun, completed, "test charge".into());
            assert_eq!((d.requested, d.limit), (Some(13), Some(9)));
            assert_eq!(d.suggested_values.is_some(), completed > 0);
        }
    }
}
