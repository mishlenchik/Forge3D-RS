//! Serializable sculpting and spatial contracts, with meters and a right-handed Y-up scene.
use crate::{Aabb, Mesh, Scene, Vec2, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum SculptBrushKind {
    #[default]
    ClayStrips,
    DrawSharp,
    Crease,
    Inflate,
    Deflate,
    Grab,
    SnakeHook,
    SmoothLaplacian,
    FlattenScrape,
    Pinch,
    Mask,
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum FalloffCurve {
    #[default]
    Smooth,
    Spherical,
    SharpTip,
    Constant,
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum Axis3 {
    X,
    #[default]
    Y,
    Z,
}
impl Axis3 {
    pub fn vector(self) -> Vec3 {
        match self {
            Self::X => Vec3::X,
            Self::Y => Vec3::Y,
            Self::Z => Vec3::Z,
        }
    }
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct SurfaceRay {
    pub origin: Vec3,
    pub direction: Vec3,
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum StrokePath3D {
    Polyline { points: Vec<Vec3> },
    Spline { points: Vec<Vec3> },
    Rays { rays: Vec<SurfaceRay> },
    Uv { points: Vec<Vec2> },
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(default)]
pub struct SymmetryConfig {
    pub mirror_x: bool,
    pub mirror_y: bool,
    pub mirror_z: bool,
    /// 0/1 disables radial duplication. Sampling must cap the count.
    pub radial_count: u32,
    pub radial_axis: Axis3,
    /// Local-space plane/axis origin.
    pub origin: Vec3,
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct SculptBrushConfig {
    pub kind: SculptBrushKind,
    pub radius: f32,
    pub strength: f32,
    pub falloff: FalloffCurve,
    pub symmetry: SymmetryConfig,
    /// Edge length in meters for local dynamic topology, when enabled.
    pub dyntopo_edge_length: Option<f32>,
    /// Named restriction is resolved against the current SculptState.
    pub region: Option<String>,
}
impl Default for SculptBrushConfig {
    fn default() -> Self {
        Self {
            kind: SculptBrushKind::default(),
            radius: 0.08,
            strength: 0.35,
            falloff: FalloffCurve::default(),
            symmetry: SymmetryConfig::default(),
            dyntopo_edge_length: None,
            region: None,
        }
    }
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(default)]
pub struct VertexRegion {
    pub name: String,
    pub vertex_indices: Vec<u32>,
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct SculptLayer {
    pub name: String,
    pub weight: f32,
    pub muted: bool,
    /// Dense displacement in reference-topology local space.
    pub deltas: Vec<Vec3>,
}
impl Default for SculptLayer {
    fn default() -> Self {
        Self {
            name: String::new(),
            weight: 1.0,
            muted: false,
            deltas: Vec::new(),
        }
    }
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(default)]
pub struct SculptState {
    /// Reference mesh before additive layers.
    pub reference: Mesh,
    pub layers: Vec<SculptLayer>,
    pub mask: Vec<f32>,
    pub regions: BTreeMap<String, VertexRegion>,
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum JointKind {
    #[default]
    Revolute,
    Ball,
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct KinematicJoint {
    pub id: String,
    pub kind: JointKind,
    pub parent: String,
    pub child: String,
    pub parent_socket: String,
    pub child_socket: String,
    /// Axis in parent socket frame; ball joints use a bounded Euler vector.
    pub axis: Vec3,
    pub min_degrees: f32,
    pub max_degrees: f32,
    #[serde(default)]
    pub angles_degrees: Vec3,
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum SpatialQuery {
    SampleSurface {
        part: String,
        region: Option<String>,
        #[serde(default)]
        rays: Vec<SurfaceRay>,
        #[serde(default)]
        count: usize,
    },
    MeasureClearance {
        part: String,
        other: Option<String>,
    },
    SliceCrossSection {
        part: String,
        axis: Axis3,
        offset: f32,
    },
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(default)]
pub struct StateDeltaReport {
    pub revision: u64,
    pub volume_delta_pct: Option<f64>,
    pub displaced_vertices: usize,
    pub before_bounds: Option<Aabb>,
    pub updated_aabb: Option<Aabb>,
    pub min_wall_thickness_m: Option<f32>,
    pub non_manifold_edges: usize,
    pub clipping_alerts: Vec<String>,
    pub hints: Vec<String>,
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(default)]
pub struct SculptDocument {
    pub scene: Scene,
    /// Part ID to authoring data. Scene meshes remain the evaluated interchange geometry.
    pub sculpt: BTreeMap<String, SculptState>,
    pub joints: BTreeMap<String, KinematicJoint>,
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum SculptRenderStyle {
    #[default]
    AgxPbr,
    MatcapTerracottaClay,
    CurvatureThicknessHeatmap,
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(default)]
pub struct SculptOverlays {
    pub symmetry_axis: Option<Axis3>,
    pub symmetry_offset: f32,
    /// World-space polylines of inspected section contours.
    pub cross_sections: Vec<Vec<Vec3>>,
}
