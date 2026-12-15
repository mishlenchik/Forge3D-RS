//! Shared scene, mesh and material data for Forge3D-RS.
mod preflight;
pub use glam::{Mat4, Quat, Vec2, Vec3, Vec4};
pub use preflight::{KernelDiagnostic, KernelSuggestion, SuggestedMetres};
use serde::{Deserialize, Serialize};
use std::{collections::HashSet, fmt};

pub type Result<T> = std::result::Result<T, ForgeError>;
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ForgeError(pub String);
impl fmt::Display for ForgeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for ForgeError {}
impl From<std::io::Error> for ForgeError {
    fn from(e: std::io::Error) -> Self {
        Self(e.to_string())
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Mesh {
    pub positions: Vec<Vec3>,
    /// Counterclockwise polygon vertex indices viewed from outside.
    pub faces: Vec<Vec<u32>>,
    /// Optional per-vertex smooth normals and UVs; empty means missing.
    pub normals: Vec<Vec3>,
    pub uvs: Vec<Vec2>,
}
impl Mesh {
    pub fn bounds(&self) -> Option<Aabb> {
        Aabb::from_points(self.positions.iter().copied())
    }
    pub fn triangle_count(&self) -> usize {
        self.faces.iter().map(|f| f.len().saturating_sub(2)).sum()
    }
    /// Fan faces for render/export. Geometry operators should output convex faces or triangulate concave faces.
    pub fn triangles(&self) -> impl Iterator<Item = [u32; 3]> + '_ {
        self.faces.iter().flat_map(|f| {
            f.get(1..)
                .unwrap_or_default()
                .windows(2)
                .map(|p| [f[0], p[0], p[1]])
        })
    }
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(
    try_from = "declarative::TransformInput",
    into = "declarative::TransformInput"
)]
pub struct Transform {
    pub translation: Vec3,
    pub rotation: Quat,
    /// Optional fixed-axis X then Y then Z angles. Consumed on deserialization.
    pub rotation_deg: Option<[f32; 3]>,
    pub scale: Vec3,
}
impl Default for Transform {
    fn default() -> Self {
        Self {
            translation: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            rotation_deg: None,
            scale: Vec3::ONE,
        }
    }
}
impl Transform {
    pub fn matrix(self) -> Mat4 {
        Mat4::from_scale_rotation_translation(
            self.scale,
            self.resolved_rotation(),
            self.translation,
        )
    }
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}
impl Aabb {
    pub fn from_points(points: impl IntoIterator<Item = Vec3>) -> Option<Self> {
        let mut iter = points.into_iter().filter(|p| p.is_finite());
        let first = iter.next()?;
        Some(iter.fold(
            Self {
                min: first,
                max: first,
            },
            |a, p| Self {
                min: a.min.min(p),
                max: a.max.max(p),
            },
        ))
    }
    pub fn size(self) -> Vec3 {
        self.max - self.min
    }
    pub fn center(self) -> Vec3 {
        (self.min + self.max) * 0.5
    }
    pub fn union(self, other: Self) -> Self {
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }
    pub fn corners(self) -> [Vec3; 8] {
        let a = self.min;
        let b = self.max;
        [
            a,
            Vec3::new(b.x, a.y, a.z),
            Vec3::new(a.x, b.y, a.z),
            Vec3::new(a.x, a.y, b.z),
            Vec3::new(b.x, b.y, a.z),
            Vec3::new(b.x, a.y, b.z),
            Vec3::new(a.x, b.y, b.z),
            b,
        ]
    }
    pub fn transformed(self, matrix: Mat4) -> Self {
        Self::from_points(
            self.corners()
                .into_iter()
                .map(|p| matrix.transform_point3(p)),
        )
        .unwrap_or(self)
    }
    pub fn overlaps(self, other: Self, epsilon: f32) -> bool {
        (self.max.min(other.max) - self.min.max(other.min))
            .cmpgt(Vec3::splat(epsilon))
            .all()
    }
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Material {
    pub name: String,
    pub base_color: [f32; 4],
    pub metallic: f32,
    pub roughness: f32,
    pub emissive: [f32; 3],
    pub transmission: f32,
}
impl Default for Material {
    fn default() -> Self {
        Self {
            name: "matte_clay".into(),
            base_color: [0.48, 0.27, 0.17, 1.0],
            metallic: 0.0,
            roughness: 0.58,
            emissive: [0.0; 3],
            transmission: 0.0,
        }
    }
}
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Part {
    /// Unique stable ID within a scene.
    pub id: String,
    pub label: String,
    pub parent: Option<String>,
    #[serde(skip_serializing_if = "ContactRole::is_structural")]
    pub contact_role: ContactRole,
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub surface_attached: bool,
    pub transform: Transform,
    pub mesh: Mesh,
    pub material: Material,
}
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Scene {
    pub name: String,
    pub parts: Vec<Part>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub environment: Option<SceneEnvironment>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub lights: Vec<SceneLight>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub cameras: Vec<SceneCamera>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub decals: Vec<SurfaceDecal>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub shader_bindings: Vec<ShaderGraphBinding>,
}
impl Scene {
    pub fn part(&self, id: &str) -> Option<&Part> {
        self.parts.iter().find(|p| p.id == id)
    }
    pub fn part_mut(&mut self, id: &str) -> Option<&mut Part> {
        self.parts.iter_mut().find(|p| p.id == id)
    }
    pub fn world_matrix(&self, id: &str) -> Result<Mat4> {
        self.resolve_world(id, None)
    }

    /// Evaluate one proposed local transform without changing the scene.
    /// The named part must already exist. Use the exact same multiplication
    /// order as [Self::world_matrix] so near-contact decisions agree after
    /// committing the proposed transform, including in deep hierarchies.
    pub fn world_matrix_with_transform(&self, id: &str, transform: Transform) -> Result<Mat4> {
        self.resolve_world(id, Some(transform))
    }

    fn resolve_world(&self, id: &str, mut proposed: Option<Transform>) -> Result<Mat4> {
        let mut id = Some(id);
        let mut matrix = Mat4::IDENTITY;
        let mut visited = HashSet::new();
        while let Some(key) = id {
            if !visited.insert(key) {
                return Err(ForgeError(format!("scene graph cycle at {key}")));
            }
            let p = self
                .part(key)
                .ok_or_else(|| ForgeError(format!("unknown part {key}")))?;
            matrix = proposed.take().unwrap_or(p.transform).matrix() * matrix;
            id = p.parent.as_deref();
        }
        Ok(matrix)
    }
    pub fn part_world_bounds(&self, id: &str) -> Result<Option<Aabb>> {
        let m = self.world_matrix(id)?;
        let p = self
            .part(id)
            .ok_or_else(|| ForgeError(format!("unknown part {id}")))?;
        Ok(Aabb::from_points(
            p.mesh.positions.iter().map(|&v| m.transform_point3(v)),
        ))
    }
    pub fn bounds(&self) -> Result<Option<Aabb>> {
        let mut b: Option<Aabb> = None;
        for p in &self.parts {
            if let Some(a) = self.part_world_bounds(&p.id)? {
                b = Some(b.map_or(a, |b| b.union(a)));
            }
        }
        Ok(b)
    }
    pub fn triangle_count(&self) -> usize {
        self.parts.iter().map(|p| p.mesh.triangle_count()).sum()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn previewed_pose_matches_publication_without_mutating_ancestors() {
        let mut s = Scene::default();
        for i in 0..5 {
            s.parts.push(Part {
                id: i.to_string(),
                parent: (i > 0).then(|| (i - 1).to_string()),
                transform: Transform {
                    translation: Vec3::new(0.1, 0.3, -0.2),
                    rotation_deg: Some([27., -9., 13.]),
                    ..Default::default()
                },
                ..Default::default()
            });
        }
        let before = s.clone();
        let proposed = Transform {
            translation: Vec3::new(0.53, 0.181, 0.992),
            rotation_deg: Some([33., -14., 0.]),
            ..Default::default()
        };
        let m = s.world_matrix_with_transform("4", proposed).unwrap();
        assert_eq!(s, before);
        s.parts[4].transform = proposed;
        assert_eq!(s.world_matrix("4").unwrap(), m);
        assert!(s.world_matrix_with_transform("missing", proposed).is_err());
        s.parts[0].parent = Some("4".into());
        assert!(s.world_matrix_with_transform("4", proposed).is_err());
    }

    #[test]
    fn hierarchy_bounds_and_cycles() {
        let mut s = Scene {
            name: "fixture".into(),
            parts: vec![
                Part {
                    id: "root".into(),
                    transform: Transform {
                        translation: Vec3::X,
                        ..Default::default()
                    },
                    ..Default::default()
                },
                Part {
                    id: "child".into(),
                    parent: Some("root".into()),
                    transform: Transform {
                        translation: Vec3::Y,
                        ..Default::default()
                    },
                    mesh: Mesh {
                        positions: vec![Vec3::ZERO, Vec3::Z],
                        ..Default::default()
                    },
                    ..Default::default()
                },
            ],
            ..Default::default()
        };
        assert_eq!(s.bounds().unwrap().unwrap().max, Vec3::ONE);
        s.parts[0].parent = Some("child".into());
        assert!(s.world_matrix("child").is_err());
    }
}

mod sculpt;
pub use sculpt::*;

mod rig;
pub use rig::*;

mod surface;
pub use surface::*;

mod studio;
pub use studio::*;

mod stage7;
pub use stage7::*;

mod declarative;
pub use declarative::*;
