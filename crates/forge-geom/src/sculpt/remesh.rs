//! Deterministic isotropic triangle remeshing. Splits are conforming on both
//! sides of an edge. Collapse batches have disjoint one-rings and satisfy the
//! manifold link condition. Authored channels follow the same interpolation.
use super::*;
use std::collections::{HashMap, HashSet};
type Face = [usize; 3];
type Edge = (usize, usize);
const MAX_FACES: usize = 360_000;
fn edge(a: usize, b: usize) -> Edge {
    (a.min(b), a.max(b))
}
fn sides([a, b, c]: Face) -> [Edge; 3] {
    [edge(a, b), edge(b, c), edge(c, a)]
}

/// Use endpoint normal turn as a scale-free curvature estimate. Keep the
/// standard 4/3 split ratio through 12 degrees, then smoothly reduce it by
/// at most 15% at 36 degrees. No acos needed in the edge loop.
fn split_limit(goal: f32, alignment: f32) -> f32 {
    let flat = 0.978_147_6; // cos(12°)
    let bent = 0.809_017; // cos(36°)
    let t = ((flat - alignment) / (flat - bent)).clamp(0., 1.);
    goal * 4. / 3. * (1. - 0.15 * t * t * (3. - 2. * t))
}

struct Patch<'a> {
    centers: &'a [Vec3],
    tree: bvh::Index,
    radius: f32,
}
impl Patch<'_> {
    fn contains(&self, v: Vec3) -> bool {
        self.tree.any(v, self.radius, |i| {
            self.centers[i].distance_squared(v) <= self.radius * self.radius
        })
    }
    fn crosses(&self, a: Vec3, b: Vec3) -> bool {
        let d = b - a;
        let mid = (a + b) * 0.5;
        self.tree.any(mid, self.radius + d.length() * 0.5, |i| {
            let v = self.centers[i];
            let t = ((v - a).dot(d) / d.length_squared()).clamp(0., 1.);
            v.distance_squared(a + t * d) <= self.radius * self.radius
        })
    }
}
struct Surface {
    state: SculptState,
    p: Vec<Vec3>,
    f: Vec<Face>,
    tags: Vec<Vec<bool>>,
}
impl Surface {
    fn from(s: &SculptState, current: &Mesh) -> Result<Self> {
        check(
            current.triangle_count() <= MAX_FACES,
            "input exceeds remesher triangle budget",
        )?;
        let top = HalfEdgeMesh::new(current)?;
        let mut state = s.clone();
        let mut tags = vec![vec![false; top.mesh.positions.len()]; s.regions.len()];
        for (i, r) in s.regions.values().enumerate() {
            for &v in &r.vertex_indices {
                tags[i][top.source_vertices[v as usize] as usize] = true
            }
        }
        // Welding UV/hard seams deliberately drops incompatible per-corner UVs.
        // Unwrap again after topology changes.
        let n = top.mesh.positions.len();
        state.reference.normals.clear();
        state.reference.uvs.clear();
        state.reference.faces.clear();
        if current.positions.len() != n {
            let mut representative = vec![0; n];
            for (i, &v) in top.source_vertices.iter().enumerate() {
                representative[v as usize] = i
            }
            state.reference.positions = representative
                .iter()
                .map(|&i| s.reference.positions[i])
                .collect();
            state.mask = vec![0.; n];
            for (i, &w) in s.mask.iter().enumerate() {
                let j = top.source_vertices[i] as usize;
                state.mask[j] = state.mask[j].max(w)
            }
            for l in &mut state.layers {
                l.deltas = representative.iter().map(|&i| l.deltas[i]).collect()
            }
        }
        state.mask.resize(n, 0.);
        let f = triangles(&top.mesh);
        Ok(Self {
            state,
            p: top.mesh.positions,
            f,
            tags,
        })
    }
    fn insert(&mut self, a: usize, b: usize) -> usize {
        let id = self.p.len();
        self.p.push((self.p[a] + self.p[b]) * 0.5);
        let r = &mut self.state.reference.positions;
        r.push((r[a] + r[b]) * 0.5);
        let m = &mut self.state.mask;
        m.push((m[a] + m[b]) * 0.5);
        for l in &mut self.state.layers {
            l.deltas.push((l.deltas[a] + l.deltas[b]) * 0.5)
        }
        for tag in &mut self.tags {
            tag.push(tag[a] || tag[b]);
        }
        id
    }
    fn limit(&self, extra: usize) -> Result<()> {
        let len = self.p.len().saturating_add(extra);
        check(
            len <= MAX_FACES
                && len.saturating_mul(self.tags.len() + self.state.layers.len()) <= MAX_CHANNELS,
            "remesher vertex/channel budget exceeded; use a coarser edge target",
        )
    }
    fn split(&mut self, goal: f32, patch: Option<&Patch>, refine: bool) -> Result<bool> {
        let curvature = if refine && patch.is_some() {
            Some(normals(&self.p, &self.f)?)
        } else {
            None
        };
        let mut selected = HashSet::new();
        let mut todo = vec![];
        for &f in &self.f {
            for (a, b) in sides(f) {
                let (p, q) = (self.p[a], self.p[b]);
                let limit = curvature
                    .as_ref()
                    .map_or(goal * 4. / 3., |ns| split_limit(goal, ns[a].dot(ns[b])));
                if p.distance_squared(q) > limit.powi(2)
                    && selected.insert((a, b))
                    && patch.is_none_or(|region| region.crosses(p, q))
                {
                    todo.push((a, b))
                }
            }
        }
        if todo.is_empty() {
            return Ok(false);
        }
        check(
            self.f.len() + 2 * todo.len() <= MAX_FACES,
            "remesh triangle budget exceeded; use a coarser edge target",
        )?;
        self.limit(todo.len())?;
        let mut mid = HashMap::new();
        for (a, b) in todo {
            mid.insert((a, b), self.insert(a, b));
        }
        let old = std::mem::take(&mut self.f);
        self.f.reserve(old.len() + mid.len() * 2);
        for f in old {
            let m = sides(f).map(|e| mid.get(&e).copied());
            let n = m.iter().flatten().count();
            if n == 0 {
                self.f.push(f);
                continue;
            }
            if let [Some(u), Some(v), Some(w)] = m {
                let [a, b, c] = f;
                self.f.extend([[a, u, w], [u, b, v], [w, v, c], [u, v, w]]);
                continue;
            }
            let i = (0..3)
                .find(|&j| m[j].is_some() && m[(j + 2) % 3].is_none())
                .unwrap();
            let (a, b, c) = (f[i], f[(i + 1) % 3], f[(i + 2) % 3]);
            let u = m[i].unwrap();
            if let Some(v) = m[(i + 1) % 3] {
                self.f.push([u, b, v]);
                if self.p[u].distance_squared(self.p[c]) < self.p[a].distance_squared(self.p[v]) {
                    self.f.extend([[a, u, c], [u, v, c]]);
                } else {
                    self.f.extend([[a, u, v], [a, v, c]])
                }
            } else {
                self.f.extend([[a, u, c], [u, b, c]])
            }
        }
        Ok(true)
    }
    fn collapse(&mut self, goal: f32, patch: Option<&Patch>) -> Result<bool> {
        let n = self.p.len();
        let adj = neighbors(n, &self.f);
        let mut incident = vec![vec![]; n];
        for (i, f) in self.f.iter().enumerate() {
            for &v in f {
                incident[v].push(i)
            }
        }
        let mut candidates = vec![];
        for (a, ns) in adj.iter().enumerate() {
            if incident[a].len() != ns.len() {
                continue;
            }
            for &b in ns {
                if b <= a || incident[b].len() != adj[b].len() || ns.len().max(adj[b].len()) <= 3 {
                    continue;
                }
                let len = self.p[a].distance_squared(self.p[b]);
                if len < (goal * 0.68).powi(2)
                    && patch.is_none_or(|r| r.contains(self.p[a]) && r.contains(self.p[b]))
                {
                    candidates.push((len, a, b))
                }
            }
        }
        candidates.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)).then(x.2.cmp(&y.2)));
        let mut free = vec![true; n];
        let mut target: Vec<_> = (0..n).collect();
        let mut count = 0;
        for (_, a, b) in candidates {
            if !free[a] || !free[b] {
                continue;
            }
            if adj[a]
                .iter()
                .filter(|v| adj[b].binary_search(v).is_ok())
                .count()
                != 2
            {
                continue;
            }
            let mid = (self.p[a] + self.p[b]) * 0.5;
            if adj[a]
                .iter()
                .chain(&adj[b])
                .any(|&i| mid.distance(self.p[i]) > goal * 1.45)
            {
                continue;
            }
            let safe = |p: &[Vec3]| {
                let v = (p[a] + p[b]) * 0.5;
                incident[a].iter().chain(&incident[b]).all(|&i| {
                    let f = self.f[i];
                    if f.contains(&a) && f.contains(&b) {
                        return true;
                    }
                    let [x, y, z] = f.map(|j| if j == a || j == b { v } else { p[j] });
                    let old = face_normal(p, f);
                    (y - x).cross(z - x).dot(old) > 0.05 * old.length_squared()
                })
            };
            if !safe(&self.p) || !safe(&self.state.reference.positions) {
                continue;
            }
            self.limit(1)?;
            let k = self.insert(a, b);
            target[a] = k;
            target[b] = k;
            for &j in adj[a].iter().chain(&adj[b]) {
                free[j] = false
            }
            count += 1;
        }
        if count == 0 {
            return Ok(false);
        }
        self.f.retain_mut(|f| {
            *f = f.map(|i| target[i]);
            let [a, b, c] = *f;
            a != b && b != c && c != a
        });
        self.compact();
        Ok(true)
    }
    fn compact(&mut self) {
        let mut used = vec![false; self.p.len()];
        for &v in self.f.iter().flatten() {
            used[v] = true
        }
        let mut index = vec![0; used.len()];
        let ids: Vec<_> = used
            .iter()
            .enumerate()
            .filter_map(|(i, &b)| b.then_some(i))
            .collect();
        for (j, &i) in ids.iter().enumerate() {
            index[i] = j
        }
        for v in self.f.iter_mut().flatten() {
            *v = index[*v]
        }
        self.p = ids.iter().map(|&i| self.p[i]).collect();
        self.state.reference.positions = ids
            .iter()
            .map(|&i| self.state.reference.positions[i])
            .collect();
        self.state.mask = ids.iter().map(|&i| self.state.mask[i]).collect();
        for l in &mut self.state.layers {
            l.deltas = ids.iter().map(|&i| l.deltas[i]).collect()
        }
        for tag in &mut self.tags {
            *tag = ids.iter().map(|&i| tag[i]).collect()
        }
    }
    fn flip(&mut self, goal: f32, patch: Option<&Patch>) {
        let mut edge_index = HashMap::new();
        for (i, f) in self.f.iter().enumerate() {
            for j in 0..3 {
                edge_index.insert((f[j], f[(j + 1) % 3]), (i, f[(j + 2) % 3]));
            }
        }
        let mut taken = vec![false; self.p.len()];
        let score = |f: Face| {
            let sum: f32 = sides(f)
                .iter()
                .map(|&(a, b)| self.p[a].distance_squared(self.p[b]))
                .sum();
            face_normal(&self.p, f).length() / sum
        };
        for i in 0..self.f.len() {
            let f = self.f[i];
            if f.iter().any(|&j| taken[j]) {
                continue;
            }
            for j in 0..3 {
                let (a, b, c) = (f[j], f[(j + 1) % 3], f[(j + 2) % 3]);
                let Some(&(k, d)) = edge_index.get(&(b, a)) else {
                    continue;
                };
                if k <= i
                    || taken[d]
                    || edge_index.contains_key(&(c, d))
                    || patch.is_some_and(|r| !r.contains(self.p[a]))
                {
                    continue;
                }
                let dist = self.p[c].distance(self.p[d]);
                if !(goal * 0.6..=goal * 1.34).contains(&dist) {
                    continue;
                }
                let (first, second) = ([c, d, b], [d, c, a]);
                let old = face_normal(&self.p, f).normalize_or_zero();
                if old.dot(face_normal(&self.p, self.f[k]).normalize_or_zero()) < 0.65
                    || old.dot(face_normal(&self.p, first)) <= 0.
                    || old.dot(face_normal(&self.p, second)) <= 0.
                {
                    continue;
                }
                if score(first).min(score(second)) > 1.02 * score(f).min(score(self.f[k])) {
                    self.f[i] = first;
                    self.f[k] = second;
                    for v in [a, b, c, d] {
                        taken[v] = true
                    }
                    break;
                }
            }
        }
    }
    fn relax(&mut self, patch: Option<&Patch>) -> Result<()> {
        let adj = neighbors(self.p.len(), &self.f);
        let ns = normals(&self.p, &self.f)?;
        let mut valence = vec![0; self.p.len()];
        let mut fixed = vec![false; self.p.len()];
        for &f in &self.f {
            let normal = face_normal(&self.p, f).normalize_or_zero();
            for i in f {
                valence[i] += 1;
                fixed[i] |= ns[i].dot(normal) < 0.8
            }
        }
        let mut next = self.p.clone();
        for (i, ns_i) in adj.iter().enumerate() {
            let v = self.p[i];
            if fixed[i] || valence[i] != ns_i.len() || patch.is_some_and(|p| !p.contains(v)) {
                continue;
            }
            let centroid = ns_i.iter().map(|&j| self.p[j]).sum::<Vec3>() / (ns_i.len() as f32);
            let offset = centroid - v;
            next[i] += 0.25 * (offset - ns[i] * offset.dot(ns[i]));
        }
        if self.f.iter().all(|&f| safe_face(&self.p, &next, f)) {
            for (i, &p) in next.iter().enumerate() {
                self.state.reference.positions[i] += p - self.p[i]
            }
            self.p = next;
        }
        Ok(())
    }
    fn finish(mut self, closed: bool) -> Result<SculptState> {
        self.state.reference.faces = self
            .f
            .iter()
            .map(|f| f.map(|i| i as u32).to_vec())
            .collect();
        for (r, tag) in self.state.regions.values_mut().zip(self.tags) {
            r.vertex_indices = tag
                .into_iter()
                .enumerate()
                .filter_map(|(i, b)| b.then_some(i as u32))
                .collect();
        }
        refresh(&mut self.state.reference)?;
        let out = evaluate_sculpt(&self.state)?;
        let topology = HalfEdgeMesh::new(&out)?;
        check(
            !closed || topology.closed(),
            "retopology would open a closed surface",
        )?;
        Ok(self.state)
    }
}
pub(super) fn retopologize(
    s: &SculptState,
    edge_length: f32,
    local: Option<(&[Vec3], f32)>,
) -> Result<SculptState> {
    check(edge_length.is_finite(), "non-finite remesh target")?;
    let mesh = evaluate_sculpt(s)?;
    let dim = mesh.bounds().unwrap().size().max_element();
    check(finite(dim) && dim < 1e10, "unsafe mesh scale")?;
    let goal = edge_length.clamp((dim * 0.004).max(1e-6), (dim * 0.4).max(1e-6));
    let patch = local.map(|(centers, radius)| Patch {
        centers,
        radius,
        tree: bvh::Index::vertices(centers),
    });
    let p = patch.as_ref();
    let closed = is_watertight(&mesh);
    let mut work = Surface::from(s, &mesh)?;
    for _ in 0..10 {
        if !work.split(goal, p, false)? {
            break;
        }
    }
    for _ in 0..if p.is_some() { 3 } else { 6 } {
        let collapsed = work.collapse(goal, p)?;
        work.flip(goal, p);
        work.relax(p)?;
        let split = work.split(goal, p, false)?;
        if !collapsed && !split {
            break;
        }
    }
    // Refine only after relaxation to avoid split/collapse oscillation.
    // The pre-stroke pass adds control points before the brush deforms them;
    // the post-stroke pass catches newly stretched, sharply curved slopes.
    if p.is_some() {
        work.split(goal, p, true)?;
    }
    work.finish(closed)
}
/// Retessellate and interpolate all additive layers, masks and named regions.
/// Existing UV charts are invalid after reindexing; perform a new unwrap.
pub fn remesh_sculpt(s: &mut SculptState, edge_length: f32) -> Result<()> {
    *s = retopologize(s, edge_length, None)?;
    Ok(())
}
pub fn remesh_isotropic(mesh: &Mesh, edge_length: f32) -> Result<Mesh> {
    let mut s = SculptState {
        reference: mesh.clone(),
        ..Default::default()
    };
    remesh_sculpt(&mut s, edge_length)?;
    Ok(s.reference)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curved_patch_splits_before_flat_edges_without_touching_back() {
        let m = primitive(&Primitive::Icosphere {
            radius: 1.,
            subdivisions: 1,
        })
        .unwrap();
        let state = SculptState {
            reference: m.clone(),
            ..Default::default()
        };
        let goal = 0.53;
        let centers = [Vec3::Z];
        let patch = Patch {
            centers: &centers,
            tree: bvh::Index::vertices(&centers),
            radius: 0.8,
        };
        let mut old = Surface::from(&state, &m).unwrap();
        let mut local = Surface::from(&state, &m).unwrap();
        assert!(!old.split(goal, Some(&patch), false).unwrap());
        assert!(local.split(goal, Some(&patch), true).unwrap());
        let remote = |s: &Surface| {
            s.f.iter()
                .copied()
                .filter(|face| face.iter().all(|&v| s.p[v].z < 0.))
                .collect::<Vec<_>>()
        };
        assert_eq!(remote(&old), remote(&local));
        assert_eq!(old.p, &local.p[..old.p.len()]);
        let min_max = |s: &Surface| {
            s.f.iter()
                .flat_map(|&f| sides(f))
                .map(|(a, b)| s.p[a].distance(s.p[b]) / goal)
                .fold((f32::INFINITY, 0f32), |(lo, hi), r| (lo.min(r), hi.max(r)))
        };
        let (lo, hi) = min_max(&local);
        eprintln!(
            "curved patch: {} -> {} triangles, edge/target {lo:.3}..{hi:.3}",
            old.f.len(),
            local.f.len()
        );
        assert!(lo > 0.45 && hi < 1.34);
        let out = local.finish(true).unwrap().reference;
        assert!(is_watertight(&out));
        assert!(out
            .positions
            .iter()
            .chain(&out.normals)
            .all(|v| v.is_finite()));
        assert!((signed_volume(&out) - signed_volume(&m)).abs() < 1e-6);
    }

    #[test]
    fn flat_boundary_retains_original_threshold() {
        let planar = Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y],
            faces: vec![vec![0, 1, 2], vec![2, 1, 3]],
            ..Default::default()
        };
        let state = SculptState {
            reference: planar.clone(),
            ..Default::default()
        };
        let mut local = Surface::from(&state, &planar).unwrap();
        let centers = [Vec3::ZERO];
        let patch = Patch {
            centers: &centers,
            tree: bvh::Index::vertices(&centers),
            radius: 2.,
        };
        // The 1.414 diagonal is between the two limits, but both faces are flat.
        assert!(!local.split(1.2, Some(&patch), true).unwrap());
        assert_eq!(split_limit(1., 1.), 4. / 3.);
        assert!(split_limit(1., -1.) >= 1.13);
        assert!(split_limit(1., 0.9) < split_limit(1., 0.99));
        assert!(local.split(1., Some(&patch), true).unwrap());
    }
}
