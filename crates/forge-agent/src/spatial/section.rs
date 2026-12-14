//! Mesh plane contours, oriented area (including holes), and symmetry deviation.
use crate::err;
use forge_core::{Axis3, Mesh, Result, Vec2, Vec3};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};
type Key = usize;
type Edge = (Key, Key);
fn pair(a: Key, b: Key) -> Edge {
    if a <= b {
        (a, b)
    } else {
        (b, a)
    }
}

#[derive(Default)]
struct Weld {
    points: Vec<Vec2>,
    cells: BTreeMap<[i64; 2], Vec<Key>>,
}

impl Weld {
    fn insert(&mut self, point: Vec2, base: Vec2, tolerance: f32) -> Key {
        let q = (point - base) / tolerance;
        let [x, y] = [q.x.floor() as i64, q.y.floor() as i64];
        let mut closest: Option<(f32, Key)> = None;
        for i in x.saturating_sub(1)..=x.saturating_add(1) {
            for j in y.saturating_sub(1)..=y.saturating_add(1) {
                if let Some(cell) = self.cells.get(&[i, j]) {
                    for &id in cell {
                        let d = self.points[id].distance_squared(point);
                        if d <= tolerance * tolerance && closest.is_none_or(|old| (d, id) < old) {
                            closest = Some((d, id));
                        }
                    }
                }
            }
        }
        if let Some((_, id)) = closest {
            return id;
        }
        let id = self.points.len();
        self.points.push(point);
        self.cells.entry([x, y]).or_default().push(id);
        id
    }
}

pub fn slice(mesh: &Mesh, part: &str, axis: Axis3, offset: f32) -> Result<Value> {
    let k = match axis {
        Axis3::X => 0,
        Axis3::Y => 1,
        Axis3::Z => 2,
    };
    let u = (k + 1) % 3;
    let v = (k + 2) % 3;
    let b = mesh.bounds().ok_or_else(|| err("empty mesh"))?;
    let e = (b.size().max_element() * 1e-6).max(1e-7);
    let base = Vec2::new(b.min[u], b.min[v]);
    let xy = |p: Vec3| Vec2::new(p[u], p[v]);
    let mut graph = Weld::default();
    let mut cross = BTreeSet::new();
    let mut faces: BTreeMap<Edge, usize> = BTreeMap::new();
    for ids in mesh.triangles() {
        let p = ids.map(|i| mesh.positions[i as usize]);
        let d = p.map(|p| p[k] - offset);
        if d.iter().all(|x| x.abs() <= e) {
            // A coplanar patch contributes its perimeter, not triangulation
            // diagonals or interior edges shared by adjacent patch triangles.
            for i in 0..3 {
                let a = xy(p[i]);
                let b = xy(p[(i + 1) % 3]);
                let (x, y) = (graph.insert(a, base, e), graph.insert(b, base, e));
                if x != y {
                    *faces.entry(pair(x, y)).or_default() += 1;
                }
            }
            continue;
        }
        let mut hits = Vec::<Vec2>::new();
        for i in 0..3 {
            let j = (i + 1) % 3;
            if d[i].abs() <= e {
                hits.push(xy(p[i]));
            }
            if (d[i] > e && d[j] < -e) || (d[i] < -e && d[j] > e) {
                hits.push(xy(p[i].lerp(p[j], d[i] / (d[i] - d[j]))));
            }
        }
        if hits.len() >= 2 {
            let a = hits[0];
            let z = hits
                .iter()
                .max_by(|&&p, &&q| p.distance_squared(a).total_cmp(&q.distance_squared(a)))
                .copied()
                .unwrap_or(a);
            let (i, j) = (graph.insert(a, base, e), graph.insert(z, base, e));
            if i != j {
                cross.insert(pair(i, j));
            }
        }
    }
    cross.extend(
        faces
            .into_iter()
            .filter_map(|(edge, count)| (count % 2 == 1).then_some(edge)),
    );
    if cross.len() > 50_000 {
        return Err(err(
            "section exceeds 50,000 segments; reduce source topology",
        ));
    }
    let mut adj: BTreeMap<Key, BTreeSet<Key>> = BTreeMap::new();
    for &(a, b) in &cross {
        adj.entry(a).or_default().insert(b);
        adj.entry(b).or_default().insert(a);
    }
    let branch_count = adj.values().filter(|n| n.len() > 2).count();
    let mut terminals = adj
        .iter()
        .filter_map(|(&key, edges)| (edges.len() == 1).then_some(key))
        .collect::<Vec<_>>()
        .into_iter();
    let mut paths = Vec::<Vec<Vec2>>::new();
    let mut loop_flag = Vec::new();
    while let Some(&(a, _)) = cross.first() {
        let start = terminals
            .find(|&key| {
                adj[&key]
                    .iter()
                    .any(|&other| cross.contains(&pair(key, other)))
            })
            .unwrap_or(a);
        let mut p = start;
        let mut chain = vec![graph.points[p]];
        loop {
            let next = adj[&p]
                .iter()
                .copied()
                .find(|&q| cross.contains(&pair(p, q)));
            let Some(q) = next else {
                break;
            };
            cross.remove(&pair(p, q));
            chain.push(graph.points[q]);
            p = q;
            if q == start {
                break;
            }
        }
        loop_flag.push(p == start && chain.len() >= 4);
        paths.push(chain);
    }
    let area = paths
        .iter()
        .zip(&loop_flag)
        .enumerate()
        .filter(|(_, (_, closed))| **closed)
        .map(|(i, (p, _))| {
            let depth = paths
                .iter()
                .zip(&loop_flag)
                .enumerate()
                .filter(|(j, (r, closed))| *j != i && **closed && inside(p[0], r))
                .count();
            let sign = if depth % 2 == 0 { 1. } else { -1. };
            sign * area_loop(p)
        })
        .sum::<f64>()
        .max(0.);
    let world = paths
        .iter()
        .map(|p| {
            p.iter()
                .map(|p| {
                    let mut w = Vec3::ZERO;
                    w[k] = offset;
                    w[u] = p.x;
                    w[v] = p.y;
                    w
                })
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    let open_paths = loop_flag.iter().filter(|&&v| !v).count();
    let all: Vec<Vec2> = paths.iter().flatten().copied().collect();
    let symmetry = if all.is_empty() {
        Value::Null
    } else {
        let min = all
            .iter()
            .fold(Vec2::splat(f32::INFINITY), |a, p| a.min(*p));
        let max = all
            .iter()
            .fold(Vec2::splat(f32::NEG_INFINITY), |a, p| a.max(*p));
        let center = (min + max) * 0.5;
        let segs = paths
            .iter()
            .flat_map(|p| p.windows(2).map(|w| (w[0], w[1])))
            .collect::<Vec<_>>();
        let metric = |coord: usize| {
            let step = all.len().div_ceil(512).max(1);
            let mut max = 0.0_f32;
            let mut sum = 0.0_f64;
            let mut n = 0_u32;
            for &p in all.iter().step_by(step) {
                let mut p = p;
                p[coord] = 2. * center[coord] - p[coord];
                let d = segs
                    .iter()
                    .map(|&(a, b)| seg_dist(p, a, b))
                    .fold(f32::INFINITY, f32::min);
                if d.is_finite() {
                    max = max.max(d);
                    sum += f64::from(d) * f64::from(d);
                    n += 1;
                }
            }
            json!({"plane_offset_m":center[coord],"max_sample_deviation_m":max,"rms_sample_deviation_m":(sum/f64::from(n.max(1))).sqrt(),"sample_count":n})
        };
        json!({"method":"reflected_boundary_vertices_to_segments","around_u":metric(0),"around_v":metric(1)})
    };
    let axes = ["x", "y", "z"];
    Ok(
        json!({"part":part,"axis":axis,"offset_m":offset,"plane_coordinates":[axes[u],axes[v]],
        "contours_2d_m":paths,"world_polylines":world,"closed":loop_flag,"area_m2":area,
        "area_reliable":open_paths==0 && branch_count==0,"open_paths":open_paths,"branched_vertices":branch_count,"symmetry":symmetry}),
    )
}
fn area_loop(p: &[Vec2]) -> f64 {
    p.windows(2)
        .map(|s| f64::from(s[0].x) * f64::from(s[1].y) - f64::from(s[1].x) * f64::from(s[0].y))
        .sum::<f64>()
        .abs()
        * 0.5
}
fn inside(p: Vec2, loop_: &[Vec2]) -> bool {
    let mut b = false;
    for s in loop_.windows(2) {
        let [a, z] = [s[0], s[1]];
        if (a.y > p.y) != (z.y > p.y) && p.x < (z.x - a.x) * (p.y - a.y) / (z.y - a.y) + a.x {
            b = !b;
        }
    }
    b
}
fn seg_dist(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let d = b - a;
    let t = (p - a).dot(d) / d.length_squared().max(1e-20);
    p.distance(a + d * t.clamp(0., 1.))
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn box_slice_closes_and_has_metric_area() {
        let mesh = forge_geom::primitive(&forge_geom::Primitive::Box {
            size: Vec3::new(3., 2., 4.),
        })
        .unwrap();
        let result = slice(&mesh, "box", Axis3::Y, 0.).unwrap();
        assert_eq!(result["area_reliable"], true);
        assert!((result["area_m2"].as_f64().unwrap() - 12.).abs() < 1e-5);
        assert_eq!(result["open_paths"], 0);
        assert_eq!(result["closed"].as_array().unwrap().len(), 1);
        let cap = slice(&mesh, "box_cap", Axis3::Y, 1.).unwrap();
        assert_eq!(cap["area_reliable"], true);
        assert!((cap["area_m2"].as_f64().unwrap() - 12.).abs() < 1e-5);
    }

    #[test]
    fn remeshed_closed_surface_keeps_single_equatorial_loop() {
        let mesh = forge_geom::primitive(&forge_geom::Primitive::UvSphere {
            radius: 0.137,
            segments: 64,
            rings: 32,
        })
        .unwrap();
        let mut state = forge_core::SculptState {
            reference: mesh,
            ..Default::default()
        };
        forge_geom::remesh_sculpt(&mut state, 0.012).unwrap();
        let mesh = forge_geom::evaluate_sculpt(&state).unwrap();
        let section = slice(&mesh, "remeshed_sphere", Axis3::X, 0.).unwrap();
        assert_eq!(section["area_reliable"], true);
        assert_eq!(section["open_paths"], 0);
        assert_eq!(section["closed"], json!([true]));
        assert!(
            (section["area_m2"].as_f64().unwrap() - std::f64::consts::PI * 0.137_f64.powi(2)).abs()
                < 0.002
        );
    }
}
