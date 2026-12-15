//! Shared-joint inverse kinematics. Analytic/FABRIK seeds keep pole hints,
//! then a damped least-squares update solves every effector at once.
use crate::{check, rig::bounded, solve_fk, solve_ik};
use forge_core::{BonePose, ForgeError, IkChain, Mat4, Quat, Result, Skeleton, Vec4};
use glam::{DMat4, DVec3};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MultiIkSolution {
    pub pose: BonePose,
    /// World-space distance in metres, keyed by unique effector name.
    pub residuals_m: BTreeMap<String, f32>,
    pub converged: bool,
    /// Accepted simultaneous refinement steps, not seed iterations.
    pub iterations: u16,
}

struct Goal<'a> {
    target: &'a IkChain,
    end: usize,
    /// Dense solve slot and skeleton index of *every* active ancestor,
    /// including ancestors activated only by another chain.
    ancestors: Vec<(usize, usize)>,
}

fn position(world: &[Mat4], i: usize) -> DVec3 {
    world[i].w_axis.truncate().as_dvec3()
}

fn residual(goals: &[Goal<'_>], world: &[Mat4]) -> Vec<DVec3> {
    goals
        .iter()
        .map(|g| g.target.target.as_dvec3() - position(world, g.end))
        .collect()
}

fn converged(goals: &[Goal<'_>], error: &[DVec3]) -> bool {
    goals
        .iter()
        .zip(error)
        .all(|(g, d)| d.length() <= f64::from(g.target.tolerance_m))
}

fn dot(a: &[DVec3], b: &[DVec3]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x.dot(*y)).sum()
}

struct Jacobian {
    joints: usize,
    // Rows are sparse blocks: omega x radius is the linear response of
    // an effector to a small world-space rotation about its ancestor.
    rows: Vec<Vec<(usize, DVec3)>>,
    damping2: f64,
}

impl Jacobian {
    fn new(goals: &[Goal<'_>], world: &[Mat4], joints: usize) -> Self {
        let mut max_radius2 = 0f64;
        let rows = goals
            .iter()
            .map(|g| {
                let tip = position(world, g.end);
                g.ancestors
                    .iter()
                    .map(|&(slot, bone)| {
                        let radius = tip - position(world, bone);
                        max_radius2 = max_radius2.max(radius.length_squared());
                        (slot, radius)
                    })
                    .collect()
            })
            .collect();
        Self {
            joints,
            rows,
            damping2: max_radius2.max(1e-12) * 1e-6,
        }
    }

    fn transpose(&self, shifts: &[DVec3]) -> Vec<DVec3> {
        let mut torques = vec![DVec3::ZERO; self.joints];
        for (row, &shift) in self.rows.iter().zip(shifts) {
            for &(joint, r) in row {
                torques[joint] += r.cross(shift);
            }
        }
        torques
    }

    fn normal_product(&self, v: &[DVec3]) -> Vec<DVec3> {
        let torques = self.transpose(v);
        self.rows
            .iter()
            .zip(v)
            .map(|(row, &x)| {
                row.iter().fold(self.damping2 * x, |result, &(j, r)| {
                    result + torques[j].cross(r)
                })
            })
            .collect()
    }

    // Solve (J J^T + lambda² I) y = error via conjugate gradients.
    // J^T y is a minimum-motion joint update. No dense bone matrix.
    fn solve(&self, error: &[DVec3]) -> Vec<DVec3> {
        let mut x = vec![DVec3::ZERO; error.len()];
        let mut r = error.to_vec();
        let mut p = r.clone();
        let initial = dot(error, error);
        let mut norm2 = initial;
        for _ in 0..(3 * error.len()).min(48) {
            let ap = self.normal_product(&p);
            let denominator = dot(&p, &ap);
            if denominator <= 0. || norm2 <= initial * 1e-18 {
                break;
            }
            let alpha = norm2 / denominator;
            for i in 0..r.len() {
                x[i] += alpha * p[i];
                r[i] -= alpha * ap[i];
            }
            let next = dot(&r, &r);
            for (d, &e) in p.iter_mut().zip(&r) {
                *d = e + (next / norm2) * *d;
            }
            norm2 = next;
        }
        self.transpose(&x)
    }
}

/// A first-order angular Jacobian has zero torque at a 180-degree error.
/// Fit the actual rigid rotation of a shared branch before local refinement.
/// For q=(v,w), q^T K q = sum(target dot (q * source)). A cyclic Jacobi
/// eigensolve finds the maximizing unit quaternion even for half turns.
fn fit_rotation(rays: &[(DVec3, DVec3)]) -> Quat {
    let mut k = DMat4::ZERO;
    for &(source, target) in rays {
        let d = source.dot(target);
        let c = source.cross(target);
        let column =
            |e: DVec3| (source * target.dot(e) + target * source.dot(e) - e * d).extend(c.dot(e));
        k += DMat4::from_cols(
            column(DVec3::X),
            column(DVec3::Y),
            column(DVec3::Z),
            c.extend(d),
        );
    }
    let scale = k
        .to_cols_array()
        .into_iter()
        .map(f64::abs)
        .fold(0., f64::max);
    if scale == 0. {
        return Quat::IDENTITY;
    }
    k *= scale.recip();
    // Bias a degenerate solution toward minimum twist, not an arbitrary
    // axis selected by numerical noise in a collinear set of goals.
    k.w_axis.w += 1e-12;
    let mut basis = DMat4::IDENTITY;
    for _ in 0..12 {
        let mut changed = false;
        for p in 0..3 {
            for q in p + 1..4 {
                let cross = k.col(q)[p];
                if cross.abs() <= 1e-14 {
                    continue;
                }
                let angle = 0.5 * (2. * cross).atan2(k.col(q)[q] - k.col(p)[p]);
                let (sin, cos) = angle.sin_cos();
                let mut plane = DMat4::IDENTITY;
                plane.col_mut(p)[p] = cos;
                plane.col_mut(q)[q] = cos;
                plane.col_mut(p)[q] = -sin;
                plane.col_mut(q)[p] = sin;
                k = plane.transpose() * k * plane;
                basis *= plane;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    let best = (0..4).fold(3, |id, i| if k.col(i)[i] > k.col(id)[id] { i } else { id });
    let v = basis.col(best).normalize();
    let arc = Quat::from_array(v.as_vec4().to_array()).normalize();
    if arc.w < 0. {
        -arc
    } else {
        arc
    }
}

struct State {
    pose: BonePose,
    world: Vec<Mat4>,
    error: Vec<DVec3>,
}

impl State {
    fn new(s: &Skeleton, goals: &[Goal<'_>], pose: BonePose) -> Result<Self> {
        let world = solve_fk(s, &pose)?;
        let error = residual(goals, &world);
        Ok(Self { pose, world, error })
    }

    fn rotate(&self, s: &Skeleton, id: usize, arc: Quat, out: &mut BonePose) -> Result<()> {
        let bone = &s.bones[id];
        let prior = bounded(
            self.pose.get(&bone.name).copied().unwrap_or(Quat::IDENTITY),
            bone.limits,
        )?;
        let rotation = self.world[id].to_scale_rotation_translation().1.normalize();
        let local = prior * rotation.conjugate() * arc * rotation;
        out.insert(bone.name.clone(), bounded(local, bone.limits)?);
        Ok(())
    }

    fn align_branches(
        &mut self,
        s: &Skeleton,
        goals: &[Goal<'_>],
        active: &[usize],
    ) -> Result<bool> {
        let mut changed = false;
        let mut branches = vec![Vec::new(); active.len()];
        for g in goals {
            for &(slot, _) in &g.ancestors {
                branches[slot].push(g);
            }
        }
        let mut rays = Vec::with_capacity(goals.len());
        for (slot, &joint) in active.iter().enumerate().rev() {
            if branches[slot].len() < 2 {
                continue;
            }
            let center = position(&self.world, joint);
            rays.clear();
            for g in &branches[slot] {
                rays.push((
                    position(&self.world, g.end) - center,
                    g.target.target.as_dvec3() - center,
                ));
            }
            let mut pose = self.pose.clone();
            self.rotate(s, joint, fit_rotation(&rays), &mut pose)?;
            let next = Self::new(s, goals, pose)?;
            if dot(&next.error, &next.error) < dot(&self.error, &self.error) {
                *self = next;
                changed = true;
            }
        }
        Ok(changed)
    }

    fn step(
        &self,
        s: &Skeleton,
        goals: &[Goal<'_>],
        active: &[usize],
        direction: &[DVec3],
    ) -> Result<Option<Self>> {
        let largest = direction.iter().map(|x| x.length()).fold(0., f64::max);
        if largest <= 1e-10 {
            return Ok(None);
        }
        check(largest.is_finite(), "multi-chain update overflow")?;
        let mut scale = (0.6 / largest).min(1.);
        let energy = dot(&self.error, &self.error);
        for _ in 0..9 {
            let mut next = self.pose.clone();
            for (&id, &omega) in active.iter().zip(direction) {
                let arc = Quat::from_scaled_axis((omega * scale).as_vec3());
                self.rotate(s, id, arc, &mut next)?;
            }
            let candidate = Self::new(s, goals, next)?;
            if dot(&candidate.error, &candidate.error) < energy {
                return Ok(Some(candidate));
            }
            scale *= 0.5;
        }
        Ok(None)
    }
}

/// Up to 32 contiguous chains can overlap or have separate roots. Duplicate
/// effectors are rejected. Targets are equally weighted in world metres;
/// tolerances determine convergence, not priority. Pole vectors guide the
/// initial seed. Shared refinement is capped at the largest requested
/// iteration count or 128, whichever is smaller. Infeasible constraints
/// return the best pose found with explicit residuals, never a false success.
pub fn solve_ik_chains(
    s: &Skeleton,
    chains: &[IkChain],
    pose: &BonePose,
) -> Result<MultiIkSolution> {
    check(
        (1..=32).contains(&chains.len())
            && (1..=1024).contains(&s.bones.len())
            && chains.iter().map(|c| c.bones.len()).sum::<usize>() <= 512
            && pose.len() <= s.bones.len(),
        "invalid multi-chain IK count or skeleton budget",
    )?;
    let mut ordered = BTreeMap::new();
    let mut limit = 0;
    for chain in chains {
        let end = chain
            .bones
            .last()
            .and_then(|name| s.bone_index(name))
            .ok_or_else(|| ForgeError("missing IK effector".into()))?;
        check(
            ordered.insert(end, chain).is_none(),
            "duplicate IK effector",
        )?;
        limit = limit.max(chain.iterations.min(128));
    }
    solve_fk(s, pose)?;
    let mut input = pose.clone();
    for (name, q) in &mut input {
        let i = s
            .bone_index(name)
            .ok_or_else(|| ForgeError("unknown IK input pose".into()))?;
        *q = bounded(*q, s.bones[i].limits)?;
    }
    let pose = &input;
    let mut seeds = BTreeMap::new();
    for chain in ordered.values() {
        let seed = solve_ik(s, chain, pose)?;
        for name in &chain.bones[..chain.bones.len() - 1] {
            let id = s
                .bone_index(name)
                .ok_or_else(|| ForgeError("unknown IK joint".into()))?;
            let sum = seeds.entry(id).or_insert(Vec4::ZERO);
            let q = Vec4::from_array(seed[name].to_array());
            *sum += if sum.dot(q) < 0. { -q } else { q };
        }
    }
    let mut initial = pose.clone();
    let mut active = vec![];
    let mut slots = vec![None; s.bones.len()];
    for (i, sum) in seeds {
        let bone = &s.bones[i];
        let q = Quat::from_array(sum.normalize().to_array());
        initial.insert(bone.name.clone(), bounded(q, bone.limits)?);
        slots[i] = Some(active.len());
        active.push(i);
    }
    let mut goals = vec![];
    for (end, target) in ordered {
        let mut ancestors = vec![];
        let mut parent = s.bones[end].parent;
        while let Some(id) = parent {
            if let Some(slot) = slots[id] {
                ancestors.push((slot, id));
            }
            parent = s.bones[id].parent;
        }
        goals.push(Goal {
            target,
            end,
            ancestors,
        });
    }
    let mut state = State::new(s, &goals, initial)?;
    let before = State::new(s, &goals, pose.clone())?;
    let mut iterations = 0;
    if limit > 0 && !converged(&goals, &state.error) && state.align_branches(s, &goals, &active)? {
        iterations += 1;
    }
    while iterations < limit && !converged(&goals, &state.error) {
        let j = Jacobian::new(&goals, &state.world, active.len());
        let mut next = state.step(s, &goals, &active, &j.solve(&state.error))?;
        if next.is_none() {
            // Projection onto joint limits can erase a least-squares step.
            // Try a descent direction with a scale set by the Jacobian.
            let mut steepest = j.transpose(&state.error);
            for v in &mut steepest {
                *v /= j.damping2 * 1e6;
            }
            next = state.step(s, &goals, &active, &steepest)?;
        }
        let Some(update) = next else { break };
        state = update;
        iterations += 1;
    }
    if !converged(&goals, &state.error)
        && dot(&before.error, &before.error) < dot(&state.error, &state.error)
    {
        state = before;
        iterations = 0;
    }
    let mut residuals_m = BTreeMap::new();
    for (g, err) in goals.iter().zip(&state.error) {
        let distance = err.length() as f32;
        check(distance.is_finite(), "multi-chain residual overflow")?;
        residuals_m.insert(s.bones[g.end].name.clone(), distance);
    }
    Ok(MultiIkSolution {
        converged: converged(&goals, &state.error),
        pose: state.pose,
        residuals_m,
        iterations,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn collinear_fit_has_a_deterministic_minimal_twist() {
        assert_eq!(fit_rotation(&[(DVec3::ZERO, DVec3::Y)]), Quat::IDENTITY);
        let rays = [(DVec3::X, DVec3::Y * 2.), (DVec3::NEG_X, DVec3::NEG_Y)];
        let q = fit_rotation(&rays);
        assert!((q * DVec3::X.as_vec3()).distance(DVec3::Y.as_vec3()) < 1e-6);
        assert!((q * DVec3::Z.as_vec3()).distance(DVec3::Z.as_vec3()) < 1e-6);
        assert_eq!(fit_rotation(&rays), q);
    }
    #[test]
    fn normal_operator_is_symmetric_positive_definite_for_shared_joints() {
        let j = Jacobian {
            joints: 2,
            rows: vec![vec![(0, DVec3::Y), (1, DVec3::X)], vec![(0, DVec3::Z)]],
            damping2: 0.01,
        };
        let a = [DVec3::X, DVec3::new(1., 2., 3.)];
        let b = [DVec3::Z, DVec3::new(0., -1., 2.)];
        assert!(dot(&a, &j.normal_product(&a)) > 0.);
        assert!((dot(&a, &j.normal_product(&b)) - dot(&b, &j.normal_product(&a))).abs() < 1e-12);
    }
}
