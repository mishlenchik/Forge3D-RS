use forge_core::{Aabb, ForgeError, Material, Result, Scene, Vec3};
use std::collections::{HashMap, HashSet};

pub struct Model<'a> {
    pub scene: &'a Scene,
    pub size: Vec3,
    pub origin: Vec3,
    pub scale: f32,
    /// World AABB in the same normalized Y-up frame as the shaded vertices.
    pub bounds: Aabb,
    /// Elevation in the studio's Z-up frame (orthonormal X,-Z,Y).
    pub min_z: f32,
    pub parts: Vec<Surface<'a>>,
}
pub struct Surface<'a> {
    pub id: &'a str,
    pub label: &'a str,
    pub material: &'a Material,
    pub pos: Vec<Vec3>,
    pub normal: Vec<Vec3>,
    pub curvature: Vec<f32>,
    pub weighted: Vec<Vec3>,
    pub faces: Vec<[usize; 3]>,
    pub mirrored: bool,
}

impl<'a> Model<'a> {
    pub fn new(scene: &'a Scene) -> Result<Self> {
        Self::in_space(scene, None)
    }
    pub fn normalize(&self, p: Vec3) -> Vec3 {
        (p - self.origin) / self.scale
    }

    pub fn in_space(scene: &'a Scene, reference: Option<Aabb>) -> Result<Self> {
        let mut ids = HashSet::new();
        for part in &scene.parts {
            if !ids.insert(&part.id) {
                return Err(ForgeError(format!("duplicate part: {}", part.id)));
            }
            if part.mesh.faces.iter().any(|face| {
                face.len() < 3
                    || face
                        .iter()
                        .any(|&i| i as usize >= part.mesh.positions.len())
            }) {
                return Err(ForgeError(format!("invalid face in {}", part.id)));
            }
        }
        let empty = || ForgeError("scene must contain visible non-degenerate geometry".into());
        let bounds = scene.bounds()?.ok_or_else(empty)?;
        let size = bounds.size();
        let reference = reference.unwrap_or(bounds);
        let origin = reference.center();
        let scale = reference.size().max_element();
        if scale <= 0.0 || !scale.is_finite() {
            return Err(empty());
        }
        let mut parts = Vec::new();
        for p in &scene.parts {
            if p.mesh.faces.is_empty() {
                continue;
            }
            let m = scene.world_matrix(&p.id)?;
            let det = m.determinant();
            if !m.is_finite() || det == 0.0 || !det.is_finite() {
                return Err(ForgeError(format!("singular world transform: {}", p.id)));
            }
            let pos: Vec<_> = p
                .mesh
                .positions
                .iter()
                .map(|&v| (m.transform_point3(v) - origin) / scale)
                .collect();
            if !pos.iter().all(|v| v.is_finite()) {
                return Err(ForgeError(format!("invalid vertex in {}", p.id)));
            }
            let normal_matrix = m.inverse().transpose();
            let normal = if p.mesh.normals.len() == pos.len() {
                p.mesh
                    .normals
                    .iter()
                    .map(|&n| normal_matrix.transform_vector3(n).normalize_or_zero())
                    .collect()
            } else {
                vec![Vec3::ZERO; pos.len()]
            };
            let faces: Vec<_> = p.mesh.triangles().map(|f| f.map(|i| i as usize)).collect();
            let mirrored = det < 0.0;
            let (curvature, weighted) = curvature(&pos, &faces, mirrored);
            parts.push(Surface {
                id: &p.id,
                label: if p.label.trim().is_empty() {
                    &p.id
                } else {
                    &p.label
                },
                material: &p.material,
                pos,
                normal,
                curvature,
                weighted,
                faces,
                mirrored,
            });
        }
        if !parts.iter().any(|p| {
            p.faces.iter().any(|&[a, b, c]| {
                (p.pos[b] - p.pos[a])
                    .cross(p.pos[c] - p.pos[a])
                    .length_squared()
                    > 0.0
            })
        }) {
            return Err(empty());
        }
        let bounds = Aabb {
            min: (bounds.min - origin) / scale,
            max: (bounds.max - origin) / scale,
        };
        Ok(Self {
            scene,
            size,
            origin,
            scale,
            bounds,
            min_z: studio_basis(bounds.min).z,
            parts,
        })
    }
}

/// Orthonormal +90° rotation around X, glTF world -> studio frame.
/// Public model/IO coordinates and winding are untouched.
pub fn studio_basis(world: Vec3) -> Vec3 {
    Vec3::new(world.x, -world.z, world.y)
}
pub fn world_basis(studio: Vec3) -> Vec3 {
    Vec3::new(studio.x, studio.z, -studio.y)
}

/// Estimate signed mean curvature using an angle-weighted normal and the
/// one-ring Laplacian. Weld duplicated vertices on UV seams only for this
/// calculation; never replace the artist's split shading normals.
fn curvature(pos: &[Vec3], faces: &[[usize; 3]], mirrored: bool) -> (Vec<f32>, Vec<Vec3>) {
    let mut weld = HashMap::new();
    let vertices: Vec<usize> = pos
        .iter()
        .map(|v| {
            let key = (*v * 1e6).round().as_ivec3();
            let next = weld.len();
            *weld.entry(key).or_insert(next)
        })
        .collect();
    let mut rings = vec![(Vec3::ZERO, Vec3::ZERO, 0.0); weld.len()];
    for f in faces {
        for i in 0..3 {
            let a = f[i];
            let l = (pos[f[(i + 1) % 3]] - pos[a]).normalize_or_zero();
            let r = (pos[f[(i + 2) % 3]] - pos[a]).normalize_or_zero();
            let cross = l.cross(r);
            let theta = cross.length().atan2(l.dot(r));
            let ring = &mut rings[vertices[a]];
            ring.0 += cross.normalize_or_zero() * theta;
            ring.1 += (l + r) * theta;
            ring.2 += 2.0 * theta;
        }
    }
    vertices
        .into_iter()
        .map(|i| {
            let (n, d, t) = rings[i];
            let normal = n.normalize_or_zero() * if mirrored { -1. } else { 1. };
            let c = -normal.dot(d) / t.max(1e-7);
            (c.clamp(-1.0, 1.0), normal)
        })
        .unzip()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn signed_curvature_distinguishes_ridges_recesses_and_mirrors() {
        let ring = [[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 1]];
        let profile = |z: f32| [Vec3::Z * z, Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y];
        assert!(curvature(&profile(1.), &ring, false).0[0] > 0.5);
        assert!(curvature(&profile(-1.), &ring, false).0[0] < -0.5);
        assert!(curvature(&profile(0.), &ring, false).0[0].abs() < 1e-5);
        assert!(curvature(&profile(-1.), &ring, true).0[0] > 0.5);
    }
}
