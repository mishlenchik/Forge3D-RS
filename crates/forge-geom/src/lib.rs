//! Deterministic indexed polygon modeling, Y up with CCW exterior winding.
//! Mesh attributes are per vertex. Coincident vertices that differ only by a
//! shading or UV seam are rejoined for every topology-sensitive operation.
use forge_core::{ForgeError, Mesh, Result, Vec2, Vec3};
use serde::{Deserialize, Serialize};
mod atlas;
mod bvh;
mod preflight;
mod profile;
pub use preflight::KernelDiagnostic;
mod graph;
pub use graph::{
    CountBounds, GeoGraphEstimate, GeoGraphLimits, GeoNode, GeoNodeGraph, MeshEstimate,
};
mod meshlet;
pub use meshlet::{
    BoundingSphere, BudgetedLod, LodNode, LodView, Meshlet, MeshletConfig, MeshletHierarchy,
    MeshletMaterializer, MeshletSelector, NormalCone,
};
mod motion;
pub use motion::{auto_skin_mesh, auto_skin_parts, solve_fk, solve_ik};
mod multi_ik;
pub use multi_ik::{solve_ik_chains, MultiIkSolution};
mod retopo;
pub use retopo::{auto_retopology, detect_joint_centers, shrinkwrap};
mod import_analysis;
pub use import_analysis::{analyze_imported_mesh, normalize_imported_scene};
mod fcurve;
pub use fcurve::*;
mod boolean;
mod bore;
pub use bore::finish_bore;
mod decal;
pub use decal::{decal_sample, decal_uv};
mod diagnostics;
mod operators;
mod rig;
mod sculpt;
pub use rig::*;
mod repair;
mod secondary;
mod simulation;
pub use simulation::{
    preflight_scene_motion, preflight_scene_motion_detailed, simulate_scene, simulate_scene_bodies,
    simulate_scene_motion, simulate_scene_motion_detailed, BodyReport, SimulationEstimate,
    SimulationReport,
};
mod shapes;
mod sketch;
pub use repair::{auto_axial_skeleton, prepare_imported_body, repair_imported_mesh, WindingReport};
pub use sculpt::*;
pub use secondary::*;
pub use sketch::*;
mod sockets;
mod spatial;
mod stack;
mod topology;
mod voxel;
pub use atlas::{uv_atlas_metrics, uv_unwrap, UvAtlasMetrics};
pub use boolean::boolean;
pub use diagnostics::{diagnostics, diagnostics_excluding, validation_diagnostics, Diagnostics};
pub use forge_core::BooleanOp;
pub use operators::apply_modifier;
pub use shapes::{primitive, sketch_to_mesh};
pub use sockets::{
    align_axis, attach_to, place_flush, place_on_top_of, sockets, world_sockets, Socket, Sockets,
};
pub use spatial::{spatial_report, Obb, SpatialReport};
pub use stack::{auto_smooth, weighted_normals, Axis, EdgeWeight, ModifierStack};
pub use topology::{
    is_manifold, is_watertight, recalculate_normals, signed_volume, unwrap_uv, HalfEdge,
    HalfEdgeMesh,
};
pub use voxel::{voxel_boolean, voxel_remesh};

fn bevel_angle() -> f32 {
    30.
}
fn smooth_angle() -> f32 {
    45.
}
fn filled() -> bool {
    true
}
fn weld_tolerance() -> f32 {
    1e-5
}
fn turn() -> f32 {
    360.
}
fn segments() -> u32 {
    32
}
fn rings() -> u32 {
    16
}
fn two() -> u32 {
    2
}
fn one() -> u32 {
    1
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case", tag = "type", deny_unknown_fields)]
pub enum Primitive {
    Box {
        size: Vec3,
    },
    UvSphere {
        radius: f32,
        #[serde(default = "segments")]
        segments: u32,
        #[serde(default = "rings")]
        rings: u32,
    },
    Icosphere {
        radius: f32,
        #[serde(default = "two")]
        subdivisions: u32,
    },
    Cylinder {
        radius: f32,
        height: f32,
        #[serde(default = "segments")]
        segments: u32,
    },
    Cone {
        radius: f32,
        #[serde(default)]
        top_radius: f32,
        height: f32,
        #[serde(default = "segments")]
        segments: u32,
    },
    Torus {
        major_radius: f32,
        minor_radius: f32,
        #[serde(default = "segments")]
        segments: u32,
        #[serde(default = "rings")]
        sides: u32,
    },
    /// `[radius, Y]` samples from bottom to top. Positive end radii get caps.
    #[serde(alias = "revolve")]
    Lathe {
        profile: Vec<Vec2>,
        #[serde(default = "segments")]
        segments: u32,
    },
    /// `[radius, Y]` samples from bottom to top. No end caps; use Solidify.
    #[serde(alias = "open_lathe")]
    LatheOpen {
        profile: Vec<Vec2>,
        #[serde(default = "segments")]
        segments: u32,
    },
    /// Simple, closed cross section (without repeating the first point).
    Sweep {
        profile: Vec<Vec2>,
        path: Vec<Vec3>,
    },
    /// Corresponding world-space vertices, equally sized rings, no closing duplicate.
    Loft {
        profiles: Vec<Vec<Vec3>>,
    },
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case", tag = "type", deny_unknown_fields)]
pub enum Modifier {
    /// Chamfer all edges of a closed convex-faced polyhedron, in metric units.
    Bevel {
        width: f32,
    },
    /// Feature edges whose dihedral exceeds the limit. A nonempty weights
    /// list additionally restricts the operation to listed source edges.
    BevelLimited {
        width: f32,
        #[serde(default = "bevel_angle")]
        angle_degrees: f32,
        #[serde(default)]
        weights: Vec<EdgeWeight>,
    },
    Solidify {
        thickness: f32,
        #[serde(default = "filled")]
        fill_rim: bool,
    },
    Mirror {
        axis: Axis,
        #[serde(default)]
        plane: f32,
        #[serde(default = "weld_tolerance")]
        weld: f32,
    },
    /// Count includes original. With axis, angle is the entire sweep, excluding
    /// the end point; the optional linear offset adds pitch to the array.
    Array {
        count: u32,
        #[serde(default)]
        offset: Vec3,
        #[serde(default)]
        axis: Option<Axis>,
        #[serde(default = "turn")]
        angle_degrees: f32,
        #[serde(default)]
        center: Vec3,
    },
    CatmullClark {
        #[serde(default = "one")]
        levels: u32,
    },
    AutoSmooth {
        #[serde(default = "smooth_angle")]
        angle_degrees: f32,
    },
    WeightedNormals {
        #[serde(default = "smooth_angle")]
        angle_degrees: f32,
    },
    /// Push selected connected face regions along averaged vertex normals.
    ExtrudeFaces {
        faces: Vec<usize>,
        distance: f32,
    },
    /// Extend boundary edges by a vector. Interior edges would be non-manifold.
    ExtrudeEdges {
        edges: Vec<[u32; 2]>,
        offset: Vec3,
    },
    /// Per-face metric inset.
    Inset {
        faces: Vec<usize>,
        amount: f32,
    },
    Subdivision {
        #[serde(default = "one")]
        levels: u32,
    },
    Noise {
        amplitude: f32,
        frequency: f32,
        #[serde(default)]
        seed: u32,
    },
    Normals {
        mode: NormalMode,
    },
    Unwrap {
        mode: UvMode,
    },
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum NormalMode {
    Smooth,
    Flat,
    AngleWeighted,
}
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum UvMode {
    Box,
    Angle,
}
const LIMIT: usize = 1_000_000;
fn check(ok: bool, err: &str) -> Result<()> {
    if ok {
        Ok(())
    } else {
        Err(ForgeError(err.into()))
    }
}
fn finite(x: f32) -> bool {
    x.is_finite() && x > 0.
}
fn point(m: &Mesh, id: u32) -> Vec3 {
    m.positions[id as usize]
}
fn vertex(m: &mut Mesh, p: Vec3) -> u32 {
    let id = m.positions.len() as u32;
    m.positions.push(p);
    id
}
fn pair(a: u32, b: u32) -> (u32, u32) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}
fn edges(f: &[u32]) -> impl Iterator<Item = (u32, u32)> + '_ {
    f.iter().copied().zip(f.iter().copied().cycle().skip(1))
}
