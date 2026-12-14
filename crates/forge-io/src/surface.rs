//! Deterministic mesh-space vertex occlusion and signed normal bending.
use forge_core::{Aabb, Mesh, Vec3};
use std::{
    collections::HashMap,
    f32::consts::{FRAC_PI_2, TAU},
};
#[derive(Clone, Copy)]
struct Triangle {
    v: [usize; 3],
    bounds: Aabb,
    center: Vec3,
}
#[derive(Clone, Copy)]
struct Edge {
    a: usize,
    b: usize,
    normal: Vec3,
    linked: bool,
}
struct Surface {
    vertices: Vec<Vec3>,
    canonical: Vec<usize>,
    normals: Vec<Vec3>,
    curvature: Vec<f32>,
    triangles: Vec<Triangle>,
}
impl Surface {
    fn new(mesh: &Mesh) -> Self {
        let mut ids = HashMap::new();
        let mut vertices = Vec::new();
        let canonical: Vec<_> = mesh
            .positions
            .iter()
            .map(|&p| {
                let key = p.to_array().map(|v| if v == 0.0 { 0 } else { v.to_bits() });
                *ids.entry(key).or_insert_with(|| {
                    let i = vertices.len();
                    vertices.push(p);
                    i
                })
            })
            .collect();
        let mut normals = vec![Vec3::ZERO; vertices.len()];
        let mut weighted = vec![0.0; vertices.len()];
        let mut weights = vec![0.0; vertices.len()];
        let mut edges: HashMap<(usize, usize), Edge> = HashMap::new();
        let mut triangles = Vec::with_capacity(mesh.triangle_count());
        for face in mesh.triangles() {
            if face.iter().any(|&i| i as usize >= canonical.len()) {
                continue;
            }
            let v = face.map(|i| canonical[i as usize]);
            let p = v.map(|i| vertices[i]);
            let normal = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
            if normal == Vec3::ZERO || !normal.is_finite() {
                continue;
            }
            let Some(bounds) = Aabb::from_points(p) else {
                continue;
            };
            triangles.push(Triangle {
                v,
                bounds,
                center: (p[0] + p[1] + p[2]) / 3.0,
            });
            for i in 0..3 {
                let j = (i + 1) % 3;
                let k = (i + 2) % 3;
                let a = (p[j] - p[i]).normalize_or_zero();
                let b = (p[k] - p[i]).normalize_or_zero();
                normals[v[i]] += normal * a.cross(b).length().atan2(a.dot(b));
                let (a, b) = (v[i], v[j]);
                if let Some(prior) = edges.get_mut(&(a.min(b), a.max(b))) {
                    if prior.linked || prior.a != b || prior.b != a {
                        continue;
                    }
                    let tangent = (vertices[prior.b] - vertices[prior.a]).normalize_or_zero();
                    let bend = prior
                        .normal
                        .cross(normal)
                        .dot(tangent)
                        .atan2(prior.normal.dot(normal).clamp(-1.0, 1.0))
                        / FRAC_PI_2;
                    let length = (vertices[b] - vertices[a]).length();
                    for endpoint in [a, b] {
                        weighted[endpoint] += bend.clamp(-1.0, 1.0) * length;
                        weights[endpoint] += length;
                    }
                    prior.linked = true;
                } else {
                    edges.insert(
                        (a.min(b), a.max(b)),
                        Edge {
                            a,
                            b,
                            normal,
                            linked: false,
                        },
                    );
                }
            }
        }
        normals.iter_mut().for_each(|n| *n = n.normalize_or_zero());
        let curvature = weighted
            .into_iter()
            .zip(weights)
            .map(|(v, w)| if w > 0.0 { v / w } else { 0.0 })
            .collect();
        Self {
            vertices,
            canonical,
            normals,
            curvature,
            triangles,
        }
    }
}
/// Signed edge bending at mesh vertices: negative is concave, positive convex.
/// Coincident positions at UV/normal seams share their result.
pub fn surface_curvature(mesh: &Mesh) -> Vec<f32> {
    let s = Surface::new(mesh);
    s.canonical.iter().map(|&i| s.curvature[i]).collect()
}

struct Node {
    bounds: Aabb,
    children: Option<(usize, usize)>,
    start: usize,
    len: usize,
}
struct Tree {
    nodes: Vec<Node>,
    order: Vec<usize>,
}
impl Tree {
    fn new(tris: &[Triangle]) -> Self {
        let mut t = Self {
            nodes: Vec::new(),
            order: (0..tris.len()).collect(),
        };
        if !tris.is_empty() {
            t.split(tris, 0, tris.len());
        }
        t
    }
    fn split(&mut self, tris: &[Triangle], start: usize, len: usize) -> usize {
        let ids = &mut self.order[start..start + len];
        let bounds = ids
            .iter()
            .skip(1)
            .fold(tris[ids[0]].bounds, |b, &i| b.union(tris[i].bounds));
        let index = self.nodes.len();
        self.nodes.push(Node {
            bounds,
            children: None,
            start,
            len,
        });
        if len > 8 {
            let span = Aabb::from_points(ids.iter().map(|&i| tris[i].center))
                .unwrap_or(bounds)
                .size();
            let axis = if span.x >= span.y && span.x >= span.z {
                0
            } else if span.y >= span.z {
                1
            } else {
                2
            };
            let mid = len / 2;
            ids.select_nth_unstable_by(mid, |a, b| {
                tris[*a].center[axis]
                    .total_cmp(&tris[*b].center[axis])
                    .then(a.cmp(b))
            });
            let left = self.split(tris, start, mid);
            let right = self.split(tris, start + mid, len - mid);
            self.nodes[index].children = Some((left, right));
        }
        index
    }
    fn nearest(&self, s: &Surface, ray: Ray, source: usize, limit: f32) -> f32 {
        if self.nodes.is_empty() {
            return limit;
        }
        self.nearest_node(s, 0, ray, source, limit)
    }
    fn nearest_node(
        &self,
        s: &Surface,
        index: usize,
        ray: Ray,
        source: usize,
        mut limit: f32,
    ) -> f32 {
        let n = &self.nodes[index];
        if !ray.overlaps(n.bounds, limit) {
            return limit;
        }
        if let Some((left, right)) = n.children {
            limit = self.nearest_node(s, left, ray, source, limit);
            self.nearest_node(s, right, ray, source, limit)
        } else {
            for i in &self.order[n.start..n.start + n.len] {
                let t = &s.triangles[*i];
                if !t.v.contains(&source) {
                    limit = ray.hit(t.v.map(|v| s.vertices[v]), limit);
                }
            }
            limit
        }
    }
}
#[derive(Clone, Copy)]
struct Ray {
    origin: Vec3,
    direction: Vec3,
    inverse: Vec3,
}
impl Ray {
    fn new(origin: Vec3, direction: Vec3) -> Self {
        Self {
            origin,
            direction,
            inverse: direction.recip(),
        }
    }
    fn overlaps(self, b: Aabb, limit: f32) -> bool {
        let mut min = 0.0f32;
        let mut max = limit;
        for axis in 0..3 {
            let x = self.origin[axis];
            if self.direction[axis].abs() < 1e-8 {
                if x < b.min[axis] || x > b.max[axis] {
                    return false;
                }
            } else {
                let a = (b.min[axis] - x) * self.inverse[axis];
                let c = (b.max[axis] - x) * self.inverse[axis];
                min = min.max(a.min(c));
                max = max.min(a.max(c));
                if max < min {
                    return false;
                }
            }
        }
        true
    }
    fn hit(self, points: [Vec3; 3], limit: f32) -> f32 {
        let e1 = points[1] - points[0];
        let e2 = points[2] - points[0];
        let p = self.direction.cross(e2);
        let det = e1.dot(p);
        if det.abs() < 1e-12 * (e1.length() * e2.length()).max(1e-12) {
            return limit;
        }
        let v = self.origin - points[0];
        let u = v.dot(p) / det;
        if !(0.0..=1.0).contains(&u) {
            return limit;
        }
        let q = v.cross(e1);
        let w = self.direction.dot(q) / det;
        if w < 0.0 || u + w > 1.0 {
            return limit;
        }
        let dist = e2.dot(q) / det;
        if dist > 0.0 && dist < limit {
            dist
        } else {
            limit
        }
    }
}
pub(crate) fn cavity_colors(mesh: &Mesh) -> Vec<[u8; 4]> {
    let s = Surface::new(mesh);
    let tree = Tree::new(&s.triangles);
    let diagonal = mesh.bounds().map_or(1.0, |b| b.size().length()).max(1e-5);
    let limit = diagonal * 0.23;
    let bias = diagonal * 0.00006;
    let samples = 8;
    let ambient: Vec<_> = s
        .vertices
        .iter()
        .enumerate()
        .map(|(i, &p)| {
            let n = s.normals[i];
            if n == Vec3::ZERO {
                return [255; 4];
            }
            let reference = if n.y.abs() < 0.8 { Vec3::Y } else { Vec3::X };
            let t = reference.cross(n).normalize_or_zero();
            let b = n.cross(t);
            let mut blocked = 0.0;
            let origin = p + n * bias;
            for j in 0..samples {
                let u = (j as f32 + 0.5) / samples as f32;
                let angle = j as f32 * TAU * 0.618_034;
                let direction =
                    n * (1.0 - u).sqrt() + (t * angle.cos() + b * angle.sin()) * u.sqrt();
                let dist = tree.nearest(&s, Ray::new(origin, direction), i, limit);
                blocked += 1.0 - dist / limit;
            }
            let bend = (-s.curvature[i]).max(0.0);
            let value = (1.0 - 0.58 * blocked / samples as f32 - 0.32 * bend).clamp(0.23, 1.0);
            let u = (value * 255.0).round() as u8;
            [u, u, u, 255]
        })
        .collect();
    s.canonical.iter().map(|&i| ambient[i]).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn colors_from_fold_and_air_are_distinct() {
        let flat = Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Z, Vec3::Z],
            faces: vec![vec![0, 3, 2, 1]],
            ..Mesh::default()
        };
        let mut folded = flat.clone();
        folded.positions.extend([Vec3::Y, Vec3::Y + Vec3::Z]);
        folded.faces.push(vec![3, 0, 4, 5]);
        assert!(cavity_colors(&flat).iter().all(|c| *c == [255; 4]));
        assert!(surface_curvature(&folded)[0] < -0.1);
        assert!(cavity_colors(&folded)[0][0] < cavity_colors(&folded)[1][0]);
    }
}
