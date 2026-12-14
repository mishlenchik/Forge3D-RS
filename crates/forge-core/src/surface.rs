//! Shared UV atlas, material baking and voxel settings.
use crate::Mesh;
use serde::{Deserialize, Serialize};

/// One atlas chart. Indices refer to the triangulation of the atlas mesh.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct UvIsland {
    pub triangles: Vec<u32>,
}

/// Linear texels per world unit (or per mesh-space unit on an untransformed mesh).
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct TexelDensity {
    pub requested: f32,
    pub achieved: f32,
}

/// A triangulated UV mesh. Seam duplicates map back to the input through
/// source_vertices; per-vertex normals/UVs are indexed by mesh.faces.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct UvAtlas {
    pub mesh: Mesh,
    pub islands: Vec<UvIsland>,
    pub source_vertices: Vec<u32>,
    pub width: u32,
    pub height: u32,
    pub padding: u32,
    pub density: TexelDensity,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct UvUnwrapParams {
    pub width: u32,
    pub height: u32,
    pub padding: u32,
    pub texels_per_unit: Option<f32>,
}
impl Default for UvUnwrapParams {
    fn default() -> Self {
        Self {
            width: 2048,
            height: 2048,
            padding: 4,
            texels_per_unit: None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BakeMap {
    Albedo,
    Normal,
    Roughness,
    Metallic,
    #[serde(alias = "AO")]
    Ao,
    Curvature,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BakeConfig {
    pub resolution: u32,
    pub maps: Vec<BakeMap>,
    /// Hemisphere rays per sample site. Set explicitly lower for draft bakes.
    pub ao_samples: u32,
    pub ao_distance: f32,
    pub normal_strength: f32,
}
impl Default for BakeConfig {
    fn default() -> Self {
        use BakeMap::*;
        Self {
            resolution: 2048,
            maps: vec![Albedo, Normal, Roughness, Metallic, Ao, Curvature],
            ao_samples: 64,
            ao_distance: 0.15,
            normal_strength: 0.3,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct GpuAdapterInfo {
    pub name: String,
    pub backend: String,
    pub device_type: String,
    pub vendor: u32,
    pub device: u32,
    pub driver: String,
    pub driver_info: String,
}

/// All image buffers are tightly packed RGBA8 rows, top row first.
/// Base color is sRGB; all other channels are linear. Empty means not baked.
/// glTF packed roughness is G, metallic is B, and occlusion is the R channel
/// of the separate AO buffer unless the exporter packs AO into ORM.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BakedPbr {
    pub width: u32,
    pub height: u32,
    pub base_color: Vec<u8>,
    pub metallic_roughness: Vec<u8>,
    pub normal: Vec<u8>,
    pub ao: Vec<u8>,
    pub curvature: Vec<u8>,
    pub adapter: GpuAdapterInfo,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BooleanOp {
    Union,
    Difference,
    // Keep the Stage 4 JSON spelling canonical and accept the newer spelling.
    #[serde(rename = "intersect", alias = "intersection")]
    Intersection,
}
impl BooleanOp {
    /// Source compatibility with the original geometry enum.
    #[allow(non_upper_case_globals)]
    pub const Intersect: Self = Self::Intersection;
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct VoxelRemeshParams {
    pub voxel_size: f32,
    pub max_cells: u32,
}
impl Default for VoxelRemeshParams {
    fn default() -> Self {
        Self {
            voxel_size: 0.01,
            max_cells: 8_000_000,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stage5_defaults_include_standard_pbr_and_curvature() {
        let bake = BakeConfig::default();
        let uv = UvUnwrapParams::default();
        assert_eq!(uv.width, bake.resolution);
        assert_eq!(uv.height, bake.resolution);
        assert!(uv.padding > 0);
        assert_eq!(bake.maps.len(), 6);
        assert_eq!(bake.ao_samples, 64);
        assert!(bake.maps.contains(&BakeMap::Curvature));
        assert!(bake.maps.contains(&BakeMap::Ao));
        assert_eq!(BooleanOp::Intersect, BooleanOp::Intersection);
        assert!(VoxelRemeshParams::default().max_cells > 0);
    }
    #[test]
    fn boolean_accepts_legacy_and_new_intersection_spellings() {
        use serde::de::value::{Error, StrDeserializer};
        for name in ["intersect", "intersection"] {
            let op = BooleanOp::deserialize(StrDeserializer::<Error>::new(name)).unwrap();
            assert_eq!(op, BooleanOp::Intersection);
        }
    }
}
