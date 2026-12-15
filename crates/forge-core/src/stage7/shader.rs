//! Typed DAG in producer-first order. Indices are local to this graph.
mod validate;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ShaderNodeId(pub u16);

// Explicit single-key mappings keep YAML and JSON identical rather than
// requiring YAML-specific !node tags for non-internally-tagged fields.
#[derive(Serialize, Deserialize)]
#[serde(untagged, deny_unknown_fields)]
enum SocketWire<T> {
    Constant { constant: T },
    Node { node: ShaderNodeId },
}
macro_rules! socket_wire {
    ($socket:ident, $ty:ty) => {
        impl From<SocketWire<$ty>> for $socket {
            fn from(value: SocketWire<$ty>) -> Self {
                match value {
                    SocketWire::Constant { constant } => Self::Constant(constant),
                    SocketWire::Node { node } => Self::Node(node),
                }
            }
        }
        impl From<$socket> for SocketWire<$ty> {
            fn from(value: $socket) -> Self {
                match value {
                    $socket::Constant(constant) => Self::Constant { constant },
                    $socket::Node(node) => Self::Node { node },
                }
            }
        }
    };
}
socket_wire!(ScalarSocket, f32);
socket_wire!(ColorSocket, [f32; 3]);

/// Linear, normalized scalar. Procedural scalar producers must return 0..=1.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(from = "SocketWire<f32>", into = "SocketWire<f32>")]
pub enum ScalarSocket {
    Constant(f32),
    Node(ShaderNodeId),
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(from = "SocketWire<[f32;3]>", into = "SocketWire<[f32;3]>")]
pub enum ColorSocket {
    Constant([f32; 3]),
    Node(ShaderNodeId),
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RampStop {
    pub at: f32,
    pub linear_rgb: [f32; 3],
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SubsurfaceScattering {
    pub weight: ScalarSocket,
    pub radius_m: [f32; 3],
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Transmission {
    pub weight: ScalarSocket,
    pub ior: f32,
}
/// Asset key, not a URI. The backdrop is independent of HDR radiance used
/// for illumination and glossy/transmission rays.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorldLightPath {
    pub hdri_key: String,
    pub lighting_strength: f32,
    pub camera_backdrop: ColorSocket,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum ShaderNode {
    Noise {
        scale: f32,
        octaves: u8,
        seed: u32,
    },
    Voronoi {
        scale: f32,
        jitter: f32,
        seed: u32,
    },
    /// Scalar running bond in world metres. Project on XY for dominant Z,
    /// ZY for dominant X, XZ for dominant Y. Mortar is zero; brick values
    /// vary per cell in 0.72..=1 and feed a ramp or numeric socket.
    Brick {
        size_m: [f32; 2],
        mortar_m: f32,
        #[serde(default)]
        seed: u32,
    },
    CurvaturePointiness {
        gain: f32,
    },
    ColorRamp {
        factor: ScalarSocket,
        stops: Vec<RampStop>,
    },
    #[serde(rename = "principled_bsdf")]
    PrincipledBSDF {
        base_color: ColorSocket,
        roughness: ScalarSocket,
        metallic: ScalarSocket,
        subsurface: SubsurfaceScattering,
        transmission: Transmission,
    },
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ShaderNodeGraph {
    pub nodes: Vec<ShaderNode>,
    pub surface: ShaderNodeId,
    pub world: WorldLightPath,
}
