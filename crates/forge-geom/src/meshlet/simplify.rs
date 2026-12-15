//! Deterministic endpoint collapses. All edges that cross a patch boundary
//! are locked. Consequently either side can choose its LOD independently:
//! they retain the exact same ordered source edges at their interface.
use super::{area_vector, Mesh, Triangle, NONE};
use glam::{DVec2, DVec3};

/// Sorted endpoints plus a face ID with one orientation bit. Keep this
/// compact: the sole global pass uses three of these per source triangle.
#[derive(Clone, Copy, Eq, Ord, PartialEq, PartialOrd)]
struct Edge(u32, u32, u32);

fn edges(faces: &[Triangle], out: &mut Vec<Edge>) {
    out.clear();
    out.reserve(faces.len() * 3);
    for (id, &[a, b, c]) in faces.iter().enumerate() {
        for (x, y) in [(a, b), (b, c), (c, a)] {
            out.push(Edge(x.min(y), x.max(y), 2 * id as u32 + u32::from(x > y)));
        }
    }
    out.sort_unstable();
}

fn equal(a: &Edge, b: &Edge) -> bool {
    a.0 == b.0 && a.1 == b.1
}

fn locked(pair: &[Edge], cosine: f64, normal: impl Fn(usize) -> DVec3) -> bool {
    if let [a, b] = pair {
        if (a.2 ^ b.2) & 1 != 0 {
            return normal((a.2 / 2) as usize).dot(normal((b.2 / 2) as usize)) + 1e-12 < cosine;
        }
    }
    // Also protect nonmanifold and inconsistently wound edges.
    true
}

/// A split UV or normal seam is an open edge in the original index space.
/// Never weld it, even if its positions match bit for bit.
pub(super) fn features(mesh: &Mesh, faces: &[Triangle], cosine: f64) -> Vec<bool> {
    let mut protected = vec![false; mesh.positions.len()];
    let mut all = vec![];
    edges(faces, &mut all);
    for group in all.chunk_by(equal) {
        if locked(group, cosine, |i| area_vector(mesh, faces[i]).normalize()) {
            protected[group[0].0 as usize] = true;
            protected[group[0].1 as usize] = true;
        }
    }
    protected
}

#[derive(Default)]
struct Ring {
    faces: Vec<usize>,
    neighbors: Vec<u32>,
    locked: bool,
}

impl Ring {
    fn pinned(&self) -> bool {
        self.locked
            || self.faces.len() != self.neighbors.len()
            || !(3..=32).contains(&self.faces.len())
    }
}

struct Geometry {
    ids: Vec<u32>,
    positions: Vec<DVec3>,
    uvs: Vec<DVec2>,
    rings: Vec<Ring>,
    normals: Vec<DVec3>,
}

impl Geometry {
    fn area(&self, triangle: Triangle) -> DVec3 {
        let [a, b, c] = triangle.map(|v| self.positions[v as usize]);
        (b - a).cross(c - a)
    }

    fn uv_area(&self, triangle: Triangle) -> f64 {
        let [a, b, c] = triangle.map(|v| self.uvs[v as usize]);
        (b - a).perp_dot(c - a)
    }

    fn rings(&mut self, faces: &[Triangle], sorted: &[Edge], protected: &[bool], cosine: f64) {
        self.normals.clear();
        for (ring, &source) in self.rings.iter_mut().zip(&self.ids) {
            ring.faces.clear();
            ring.neighbors.clear();
            ring.locked = protected[source as usize];
        }
        for (i, &tri) in faces.iter().enumerate() {
            self.normals.push(self.area(tri).normalize());
            for v in tri {
                self.rings[v as usize].faces.push(i);
            }
        }
        for group in sorted.chunk_by(equal) {
            let Edge(a, b, _) = group[0];
            let pin = locked(group, cosine, |i| self.normals[i]);
            for (v, w) in [(a, b), (b, a)] {
                let ring = &mut self.rings[v as usize];
                ring.neighbors.push(w);
                ring.locked |= pin;
            }
        }
    }

    fn valid(&self, faces: &[Triangle], drop: u32, keep: u32) -> bool {
        let from = &self.rings[drop as usize];
        let to = &self.rings[keep as usize];
        // Link condition for an internal oriented edge: exactly the two
        // opposite vertices, and no common face in the two vertex links.
        if from
            .neighbors
            .iter()
            .filter(|v| to.neighbors.contains(v))
            .count()
            != 2
        {
            return false;
        }
        for &i in &from.faces {
            let previous = faces[i];
            if previous.contains(&keep) {
                continue;
            }
            let updated = previous.map(|v| if v == drop { keep } else { v });
            if to
                .faces
                .iter()
                .any(|&j| updated.iter().all(|v| faces[j].contains(v)))
            {
                return false;
            }
            let old = self.area(previous);
            let new = self.area(updated);
            // No inverted faces, slivers below 1% area, or normal changes
            // beyond 60 degrees. UV orientation must be preserved too.
            let aligned = old.dot(new);
            if aligned <= 0.
                || aligned * aligned < 0.25 * old.length_squared() * new.length_squared()
                || new.length_squared() < 1e-4 * old.length_squared()
            {
                return false;
            }
            if !self.uvs.is_empty() {
                let uv = self.uv_area(previous);
                if uv != 0. && uv * self.uv_area(updated) <= 0. {
                    return false;
                }
            }
        }
        true
    }

    fn score(&self, drop: u32, keep: u32) -> f64 {
        let shift = self.positions[keep as usize] - self.positions[drop as usize];
        // Plane quadrics evaluated at an actual source endpoint. A small
        // length term disambiguates coplanar candidates without new UVs.
        let error: f64 = self.rings[drop as usize]
            .faces
            .iter()
            .map(|&i| shift.dot(self.normals[i]).powi(2))
            .sum();
        error + 0.01 * shift.length_squared()
    }
}

/// Work in a bounded, dense local index space. Collapse disjoint edges in
/// batches, rebuilding topology after each batch. Return a conservative sum
/// of displacements along the longest chain, not an averaged fit error.
pub(super) fn reduce(
    mesh: &Mesh,
    faces: &mut Vec<Triangle>,
    inverse: &mut [u32],
    protected: &[bool],
    cosine: f64,
) -> f64 {
    let mut ids = vec![];
    for v in faces.iter_mut().flatten() {
        let slot = &mut inverse[*v as usize];
        if *slot == NONE {
            *slot = ids.len() as u32;
            ids.push(*v);
        }
        *v = *slot;
    }
    for &v in &ids {
        inverse[v as usize] = NONE;
    }
    let n = ids.len();
    let mut geo = Geometry {
        positions: ids
            .iter()
            .map(|&v| mesh.positions[v as usize].as_dvec3())
            .collect(),
        uvs: if mesh.uvs.is_empty() {
            vec![]
        } else {
            ids.iter()
                .map(|&v| mesh.uvs[v as usize].as_dvec2())
                .collect()
        },
        rings: (0..n).map(|_| Ring::default()).collect(),
        normals: Vec::with_capacity(faces.len()),
        ids,
    };
    let mut travel = vec![0f64; n];
    let mut sorted = vec![];
    let mut candidates = vec![];
    let mut free = vec![true; n];
    let mut redirect: Vec<_> = (0..n as u32).collect();
    let target = faces.len().div_ceil(3).max(4);
    for _ in 0..12 {
        if faces.len() <= target {
            break;
        }
        edges(faces, &mut sorted);
        geo.rings(faces, &sorted, protected, cosine);
        candidates.clear();
        for group in sorted.chunk_by(equal) {
            let Edge(a, b, _) = group[0];
            if geo.rings[a as usize].pinned() || geo.rings[b as usize].pinned() {
                continue;
            }
            for (drop, keep) in [(a, b), (b, a)] {
                candidates.push((geo.score(drop, keep), drop, keep));
            }
        }
        candidates.sort_unstable_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then_with(|| a.1.cmp(&b.1))
                .then_with(|| a.2.cmp(&b.2))
        });
        free.fill(true);
        let mut removed = 0;
        for &(_, drop, keep) in &candidates {
            let (a, b) = (drop as usize, keep as usize);
            if !free[a] || !free[b] || !geo.valid(faces, drop, keep) {
                continue;
            }
            redirect[a] = keep;
            travel[b] = travel[b].max(travel[a] + geo.positions[a].distance(geo.positions[b]));
            for &v in geo.rings[a].neighbors.iter().chain(&geo.rings[b].neighbors) {
                free[v as usize] = false;
            }
            removed += 2;
            if faces.len() - removed <= target {
                break;
            }
        }
        if removed == 0 {
            break;
        }
        faces.retain_mut(|f| {
            *f = f.map(|v| redirect[v as usize]);
            let [a, b, c] = *f;
            a != b && b != c && c != a
        });
    }
    for v in faces.iter_mut().flatten() {
        *v = geo.ids[*v as usize];
    }
    travel.into_iter().fold(0., f64::max)
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_core::Vec3;

    #[test]
    fn locks_nonmanifold_and_opposite_winding_without_welding() {
        let mesh = Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z],
            ..Default::default()
        };
        let triangles = [[0, 1, 2], [1, 0, 3], [0, 1, 4]];
        let locks = features(&mesh, &triangles, -1.);
        assert!(locks.into_iter().all(|x| x));
        assert!(locked(&[Edge(1, 2, 0), Edge(1, 2, 2)], -1., |_| DVec3::Y));
        assert!(!locked(&[Edge(1, 2, 0), Edge(1, 2, 3)], 1., |_| DVec3::Y));
    }
}
