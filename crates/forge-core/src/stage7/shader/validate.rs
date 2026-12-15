//! Keep graph wiring errors distinct from invalid literal values. A socket
//! repair is only a candidate: a matching type does not imply artistic intent.
use super::{ColorSocket, ScalarSocket, ShaderNode, ShaderNodeGraph, ShaderNodeId};
use crate::{stage7::unit, KernelDiagnostic, KernelSuggestion};
type Checked = Result<(), KernelDiagnostic>;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Output {
    Scalar,
    Color,
    Surface,
}
impl Output {
    fn of(node: &ShaderNode) -> Self {
        use ShaderNode::*;
        match node {
            Noise { .. } | Voronoi { .. } | Brick { .. } | CurvaturePointiness { .. } => {
                Self::Scalar
            }
            ColorRamp { .. } => Self::Color,
            PrincipledBSDF { .. } => Self::Surface,
        }
    }
    fn name(self) -> &'static str {
        match self {
            Self::Scalar => "scalar",
            Self::Color => "color",
            Self::Surface => "surface",
        }
    }
    fn hint(self) -> &'static str {
        match self {
            Self::Scalar => concat!(
                "use a scalar constant or an earlier noise, voronoi, brick ",
                "or curvature_pointiness node"
            ),
            Self::Color => "use a linear RGB constant or a preceding color_ramp node",
            Self::Surface => "add a principled_bsdf node and set surface to its index",
        }
    }
}

fn parameter(ok: bool, path: &str, hint: &str) -> Checked {
    if ok {
        return Ok(());
    }
    Err(KernelDiagnostic::new(
        "shader.parameter",
        path,
        "invalid shader parameter",
        hint,
    ))
}

fn components(values: &[f32], valid: impl Fn(f32) -> bool, path: &str, hint: &str) -> Checked {
    if let Some(i) = values.iter().position(|&v| !valid(v)) {
        return parameter(false, &format!("{path}/{i}"), hint);
    }
    Ok(())
}

fn count(n: usize, min: usize, max: usize, code: &'static str, path: &str, hint: &str) -> Checked {
    if (min..=max).contains(&n) {
        return Ok(());
    }
    let issue = KernelDiagnostic::new(code, path, format!("invalid entry count {n}"), hint);
    Err(if n > max {
        issue.budget(n as u64, max as u64)
    } else {
        issue
    })
}

const UNIT: &str = "use a finite value in 0..=1";
const COLOR: &str = "use linear RGB components in 0..=1";
const SCALE: &str = "use a finite value in 0.000001..=1000000";

impl ShaderNodeGraph {
    fn link(&self, id: ShaderNodeId, limit: usize, want: Output, path: &str) -> Checked {
        let i = usize::from(id.0);
        let (code, message) = match self.nodes.get(i) {
            None => (
                "shader.missing_node",
                format!(
                    "node {i} is outside a graph with {} nodes",
                    self.nodes.len()
                ),
            ),
            Some(_) if i >= limit => (
                "shader.forward_reference",
                format!("node {i} is not an earlier producer for node {limit}"),
            ),
            Some(node) if Output::of(node) != want => (
                "shader.socket_type",
                format!(
                    "node {i} produces {}; expected {}",
                    Output::of(node).name(),
                    want.name()
                ),
            ),
            Some(_) => return Ok(()),
        };
        // Only earlier outputs can be wired into this consumer. An unrelated
        // later node of the right type is not a repair, even if disconnected.
        let choices: Vec<_> = self.nodes[..limit]
            .iter()
            .enumerate()
            .filter(|(_, n)| Output::of(n) == want)
            .map(|(id, _)| id)
            .take(5)
            .collect();
        let hint = match choices.as_slice() {
            [] => want.hint().to_owned(),
            [only] => format!(
                "node {only} is the only compatible {} producer; review appearance after rewiring",
                want.name()
            ),
            ids => format!(
                "choose a compatible {} producer from {:?}{}",
                want.name(),
                &ids[..ids.len().min(4)],
                if ids.len() > 4 {
                    " or another valid index"
                } else {
                    ""
                }
            ),
        };
        let mut issue = KernelDiagnostic::new(code, path, message, hint);
        if let [only] = choices.as_slice() {
            issue = issue.suggest(path, KernelSuggestion::Integer(*only as u64));
        }
        Err(issue)
    }
    fn scalar(&self, socket: ScalarSocket, limit: usize) -> Checked {
        match socket {
            ScalarSocket::Constant(x) => parameter(unit(x), "/constant", UNIT),
            ScalarSocket::Node(id) => self.link(id, limit, Output::Scalar, "/node"),
        }
    }
    fn color(&self, socket: ColorSocket, limit: usize) -> Checked {
        match socket {
            ColorSocket::Constant(rgb) => components(&rgb, unit, "/constant", COLOR),
            ColorSocket::Node(id) => self.link(id, limit, Output::Color, "/node"),
        }
    }
    fn check_node(&self, i: usize, node: &ShaderNode) -> Checked {
        use ShaderNode::*;
        let scale_ok = |x: &f32| (1e-6..=1e6).contains(x);
        match node {
            Noise { scale, octaves, .. } => {
                parameter(scale_ok(scale), "/scale", SCALE)?;
                if !(1..=16).contains(octaves) {
                    return Err(KernelDiagnostic::new(
                        "shader.parameter",
                        "/octaves",
                        "invalid octave count",
                        "use 1..=16 noise octaves",
                    )
                    .suggest(
                        "/octaves",
                        KernelSuggestion::Integer(u64::from((*octaves).clamp(1, 16))),
                    ));
                }
                Ok(())
            }
            Voronoi { scale, jitter, .. } => {
                parameter(scale_ok(scale), "/scale", SCALE)?;
                parameter(unit(*jitter), "/jitter", UNIT)
            }
            Brick {
                size_m, mortar_m, ..
            } => {
                components(
                    size_m,
                    |x| x.is_finite() && x > 0.,
                    "/size_m",
                    "use finite positive brick dimensions in metres",
                )?;
                let limit = 0.5 * f64::from(size_m[0].min(size_m[1]));
                if !mortar_m.is_finite() || *mortar_m < 0. || f64::from(*mortar_m) >= limit {
                    return parameter(
                        false,
                        "/mortar_m",
                        &format!("use 0 <= mortar_m < {limit} (half the short side in metres)"),
                    );
                }
                Ok(())
            }
            CurvaturePointiness { gain } => parameter(scale_ok(gain), "/gain", SCALE),
            ColorRamp { factor, stops } => {
                self.scalar(*factor, i).map_err(|e| e.under("/factor"))?;
                count(
                    stops.len(),
                    2,
                    64,
                    "shader.ramp_count",
                    "/stops",
                    "supply 2..=64 color ramp stops",
                )?;
                for (k, stop) in stops.iter().enumerate() {
                    if !unit(stop.at) {
                        return parameter(false, &format!("/stops/{k}/at"), UNIT);
                    }
                    if k > 0 && stops[k - 1].at >= stop.at {
                        return Err(KernelDiagnostic::new(
                            "shader.ramp_order",
                            format!("/stops/{k}/at"),
                            "color ramp stops are not strictly increasing",
                            "order the stops with their colors at distinct positions in 0..=1",
                        ));
                    }
                    components(&stop.linear_rgb, unit, "/linear_rgb", COLOR)
                        .map_err(|e| e.under(&format!("/stops/{k}")))?;
                }
                Ok(())
            }
            PrincipledBSDF {
                base_color,
                roughness,
                metallic,
                subsurface,
                transmission,
            } => {
                self.color(*base_color, i)
                    .map_err(|e| e.under("/base_color"))?;
                self.scalar(*roughness, i)
                    .map_err(|e| e.under("/roughness"))?;
                self.scalar(*metallic, i)
                    .map_err(|e| e.under("/metallic"))?;
                self.scalar(subsurface.weight, i)
                    .map_err(|e| e.under("/subsurface/weight"))?;
                components(
                    &subsurface.radius_m,
                    |r| (0.0..=100.0).contains(&r),
                    "/subsurface/radius_m",
                    "use radii in 0..=100 metres",
                )?;
                self.scalar(transmission.weight, i)
                    .map_err(|e| e.under("/transmission/weight"))?;
                parameter(
                    (1.0..=4.0).contains(&transmission.ior),
                    "/transmission/ior",
                    "use an index of refraction in 1..=4",
                )
            }
        }
    }

    /// Validate all nodes, including disconnected producers, before WGSL
    /// generation. No recursive graph traversal or mutation.
    pub fn validate(&self) -> crate::Result<()> {
        self.validate_detailed().map_err(Into::into)
    }

    /// Diagnostics use pointers relative to this graph. A suggested node
    /// index has the required output type and precedes its consumer. It is
    /// offered only for a unique candidate, never applied automatically.
    pub fn validate_detailed(&self) -> Result<(), KernelDiagnostic> {
        let n = self.nodes.len();
        count(
            n,
            1,
            256,
            "shader.node_count",
            "/nodes",
            "supply 1..=256 producer-first nodes",
        )?;
        for (i, node) in self.nodes.iter().enumerate() {
            self.check_node(i, node)
                .map_err(|e| e.under(&format!("/nodes/{i}")))?;
        }
        self.link(self.surface, n, Output::Surface, "/surface")?;
        let w = &self.world;
        parameter(
            !w.hdri_key.trim().is_empty()
                && w.hdri_key.len() <= 256
                && !w.hdri_key.chars().any(char::is_control),
            "/world/hdri_key",
            "use a nonempty asset key up to 256 UTF-8 bytes with no control characters",
        )?;
        parameter(
            (0.0..=1e6).contains(&w.lighting_strength),
            "/world/lighting_strength",
            "use finite lighting strength in 0..=1000000",
        )?;
        self.color(w.camera_backdrop, n)
            .map_err(|e| e.under("/world/camera_backdrop"))
    }
}
