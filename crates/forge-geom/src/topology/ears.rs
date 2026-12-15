//! Ordered ear clipping for large concave caps. Keep the old first-ear
//! policy: a different triangulation changes render indices, normals and
//! downstream face selections. A blocked ear need only be revisited if its
//! neighbors change or its blocking vertex disappears.
use super::{check, point, DVec3, ForgeError, Mesh, Result};
use crate::bvh::{Bounded, Bounds, Tree};
use std::collections::BTreeSet;

#[derive(Clone, Copy)]
struct Sample {
    index: usize,
    pos: DVec3,
}

impl Bounded for Sample {
    type Key = usize;
    fn bounds(&self) -> Bounds {
        Bounds {
            low: self.pos,
            high: self.pos,
        }
    }
    fn tie(&self) -> usize {
        self.index
    }
}

#[derive(Clone, Copy)]
struct Edge {
    origin: DVec3,
    axis: DVec3,
}

impl Edge {
    fn new(a: DVec3, b: DVec3) -> Self {
        Self {
            origin: a,
            axis: b - a,
        }
    }
    fn turn(self, p: DVec3, n: DVec3) -> f64 {
        self.axis.cross(p - self.origin).dot(n)
    }

    // A cap need not be planar. Projecting to XY or using a triangle's
    // 3D bounding box would discard legitimate blockers. Bound each term
    // of the original f64 cross product in the exact same operation order:
    // for component i, maximize n[i]*(u[j]*v[k] - u[k]*v[j]).
    fn may_contain(self, b: Bounds, n: DVec3) -> bool {
        let low = b.low - self.origin;
        let high = b.high - self.origin;
        let u = self.axis;
        let extreme = |i: usize, j: usize, k: usize| {
            let sign = n[i].is_sign_negative();
            let vk = if u[j].is_sign_negative() == sign {
                high[k]
            } else {
                low[k]
            };
            let vj = if u[k].is_sign_negative() == sign {
                low[j]
            } else {
                high[j]
            };
            u[j] * vk - u[k] * vj
        };
        DVec3::new(extreme(0, 1, 2), extreme(1, 2, 0), extreme(2, 0, 1)).dot(n) >= 0.
    }
}

pub(super) fn clip(
    mesh: &Mesh,
    face: &mut Vec<u32>,
    normal: DVec3,
    mut emit: impl FnMut([u32; 3]),
) -> Result<()> {
    let size = face.len();
    let pos = |i: usize| point(mesh, face[i]).as_dvec3();
    let mut samples: Vec<_> = (0..size)
        .map(|index| Sample {
            index,
            pos: pos(index),
        })
        .collect();
    let tree = Tree::build(&mut samples, 0);
    let mut neighbors: Vec<_> = (0..size)
        .map(|i| [(i + size - 1) % size, (i + 1) % size])
        .collect();
    let mut waiting = vec![Vec::new(); size];
    let mut pending: BTreeSet<_> = (0..size).collect();
    let mut left = size;
    while left > 3 {
        let b = pending
            .pop_first()
            .ok_or_else(|| ForgeError("non-simple polygon".into()))?;
        let [a, c] = neighbors[b];
        let ab = Edge::new(pos(a), pos(b));
        if ab.turn(pos(c), normal) <= 0. {
            continue;
        }
        let edges = [ab, Edge::new(pos(b), pos(c)), Edge::new(pos(c), pos(a))];
        let obstacle = tree.find(
            &|bounds| edges.iter().all(|e| e.may_contain(bounds, normal)),
            &|idx| {
                let Sample { index: d, pos } = samples[idx];
                neighbors[d][0] != d
                    && ![face[a], face[b], face[c]].contains(&face[d])
                    && edges.iter().all(|e| e.turn(pos, normal) >= 0.)
            },
        );
        if let Some(k) = obstacle {
            waiting[samples[k].index].push(b);
            continue;
        }
        emit([face[a], face[b], face[c]]);
        neighbors[a][1] = c;
        neighbors[c][0] = a;
        neighbors[b] = [b, b];
        left -= 1;
        // A stale notification (its ear was already revisited) is
        // harmless. Moving waiters back to the set and adding at most two
        // new ones per removal bounds live registrations by 3 * size.
        for d in std::mem::take(&mut waiting[b]).into_iter().chain([a, c]) {
            if neighbors[d][0] != d {
                pending.insert(d);
            }
        }
    }
    let first = (0..size)
        .find(|&i| neighbors[i][0] != i)
        .ok_or_else(|| ForgeError("non-simple polygon".into()))?;
    let [last, second] = neighbors[first];
    check(
        Edge::new(pos(first), pos(second)).turn(pos(last), normal) > 0.,
        "degenerate final ear",
    )?;
    let final_face = [face[first], face[second], face[last]];
    face.clear();
    face.extend_from_slice(&final_face);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_core::Vec3;

    fn compare(positions: Vec<Vec3>, mut ids: Vec<u32>) {
        let mesh = Mesh {
            positions,
            ..Default::default()
        };
        let n = super::super::area_vector(&mesh, &ids).normalize();
        assert!(n.is_finite());
        let p = |id| point(&mesh, id).as_dvec3();
        let turn = |a, b, c| (p(b) - p(a)).cross(p(c) - p(a)).dot(n);
        let mut slow = ids.clone();
        let (mut first, mut second) = (Vec::new(), Vec::new());
        let reference = super::super::clip_small(&mut slow, turn, |f| first.push(f));
        let optimized = clip(&mesh, &mut ids, n, |f| second.push(f));
        assert_eq!(
            reference.as_ref().err().map(|e| &e.0),
            optimized.as_ref().err().map(|e| &e.0)
        );
        assert_eq!(first, second);
        if reference.is_ok() {
            assert_eq!(slow, ids);
        }
    }

    #[test]
    fn matches_first_ear_order_across_winding_scale_and_nonplanar_inputs() {
        for size in [17usize, 95, 96, 127, 255, 256, 257] {
            for seed in 0..if size < 255 { 32usize } else { 8 } {
                let mut pts = Vec::with_capacity(size);
                let scale = [1e-19, 0.25, 1., 1e18][seed % 4];
                for i in 0..size {
                    let angle = std::f64::consts::TAU * i as f64 / size as f64;
                    let r = 0.5 + ((i * 293 + 17 * seed) % 97) as f64 * 0.01;
                    let z = if seed % 3 == 0 {
                        0.
                    } else {
                        (i * 163 % 83) as f64 * 0.002
                    };
                    let q = DVec3::new(angle.cos() * r, angle.sin() * r, z);
                    let point = if seed % 2 == 0 {
                        q
                    } else {
                        q + DVec3::new(q.z, 0., q.y)
                    };
                    pts.push(((point + DVec3::splat((seed * 100) as f64)) * scale).as_vec3());
                }
                let mut ids: Vec<_> = (0..size as u32).collect();
                ids.rotate_left((seed * 17) % size);
                if seed % 5 == 0 {
                    ids.reverse();
                }
                // A crossing or a repeated index is allowed to fail;
                // preserve all preceding emissions and the exact error.
                match seed % 7 {
                    0 => ids.swap(0, 4),
                    1 => ids[2] = ids[0],
                    2 => pts[2] = pts[0],
                    _ => {}
                }
                compare(pts, ids);
            }
        }
    }

    #[test]
    fn box_bound_never_excludes_its_own_nonnegative_turns() {
        let mut s = 0x9123_a215u32;
        let mut sample = || {
            s = s.wrapping_mul(1664525).wrapping_add(1013904223);
            let x = f64::from(s as i32) / f64::from(i32::MAX);
            x * 2f64.powi((s as i32 % 114) - 1)
        };
        let mut vector = || DVec3::new(sample(), sample(), sample());
        let mut checked = 0;
        for _ in 0..5_000 {
            let edge = Edge::new(vector(), vector());
            let n = vector().normalize();
            let (a, b) = (vector(), vector());
            let bounds = Bounds {
                low: a.min(b),
                high: a.max(b),
            };
            for p in [a, b, bounds.low, bounds.high] {
                if edge.turn(p, n) >= 0. {
                    assert!(edge.may_contain(bounds, n));
                    checked += 1;
                }
                let one = Bounds { low: p, high: p };
                assert_eq!(edge.may_contain(one, n), edge.turn(p, n) >= 0.);
            }
        }
        assert!(checked > 5_000);
    }
}
