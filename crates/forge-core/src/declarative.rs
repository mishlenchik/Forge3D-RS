//! Recipe and MCP contracts. Positions and distances are metres, colors linear RGB.
use crate::{ForgeError, Part, Quat, Result, Scene, ShaderNodeGraph, Transform, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

fn require(ok: bool, message: &str) -> Result<()> {
    if ok {
        Ok(())
    } else {
        Err(ForgeError(message.into()))
    }
}
fn valid_name(s: &str) -> bool {
    !s.trim().is_empty() && s.len() <= 256 && !s.chars().any(char::is_control)
}
fn rgb(values: [f32; 3]) -> bool {
    values.into_iter().all(|x| x.is_finite() && x >= 0.)
}
fn direction(v: Vec3) -> bool {
    v.try_normalize().is_some()
}
fn is_zero(x: &f32) -> bool {
    *x == 0.
}
fn positive(x: f32) -> bool {
    x.is_finite() && x > 0.
}

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct TransformInput {
    #[serde(default)]
    translation: Vec3,
    #[serde(default)]
    rotation: Option<Quat>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    rotation_deg: Option<[f32; 3]>,
    #[serde(default = "unit_scale")]
    scale: Vec3,
}
fn unit_scale() -> Vec3 {
    Vec3::ONE
}
impl Transform {
    /// Intrinsic ZYX is equivalent to fixed-axis X, then Y, then Z.
    pub fn resolved_rotation(self) -> Quat {
        self.rotation_deg.map_or(self.rotation, |xyz| {
            let [x, y, z] = xyz.map(f32::to_radians);
            Quat::from_euler(glam::EulerRot::XYZEx, x, y, z).normalize()
        })
    }
    /// Canonicalize authoring input before editing quaternion channels.
    pub fn resolved(mut self) -> Self {
        self.rotation = self.resolved_rotation();
        self.rotation_deg = None;
        self
    }
}
impl TryFrom<TransformInput> for Transform {
    type Error = ForgeError;
    fn try_from(v: TransformInput) -> Result<Self> {
        require(
            v.rotation.is_none() || v.rotation_deg.is_none(),
            "choose rotation or rotation_deg, not both",
        )?;
        let t = Self {
            translation: v.translation,
            rotation: v.rotation.unwrap_or(Quat::IDENTITY),
            rotation_deg: v.rotation_deg,
            scale: v.scale,
        };
        require(
            t.rotation_deg
                .is_none_or(|xyz| xyz.into_iter().all(f32::is_finite))
                && t.rotation.is_finite()
                && positive(t.rotation.length_squared())
                && t.translation.is_finite()
                && t.scale.is_finite(),
            "nonfinite transform or zero quaternion",
        )?;
        Ok(t.resolved())
    }
}
impl From<Transform> for TransformInput {
    fn from(t: Transform) -> Self {
        Self {
            translation: t.translation,
            rotation: Some(t.resolved_rotation()),
            rotation_deg: None,
            scale: t.scale,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ContactRole {
    #[default]
    Structural,
    ParentChild,
    SurfaceAttached,
    Decal,
}
impl ContactRole {
    pub(crate) fn is_structural(&self) -> bool {
        *self == Self::Structural
    }
}
impl Part {
    pub fn is_surface_attached(&self) -> bool {
        self.surface_attached
            || matches!(
                self.contact_role,
                ContactRole::SurfaceAttached | ContactRole::Decal
            )
    }
}

/// With no sky_top the sky is uniform. Exposure in stops; fog_density in 1/m.
/// world_light_path selects the bound shader world's camera backdrop, not its radiance.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SceneEnvironment {
    pub sky_color: [f32; 3],
    pub sky_top: Option<[f32; 3]>,
    pub hdri_preset: Option<String>,
    pub hdri_path: Option<String>,
    pub exposure: f32,
    pub fog_density: f32,
    /// Exponential decay in inverse metres above fog_base_height. Zero is uniform fog.
    #[serde(skip_serializing_if = "is_zero")]
    pub fog_height_falloff: f32,
    /// World-space Y at which the density equals fog_density (metres).
    #[serde(skip_serializing_if = "is_zero")]
    pub fog_base_height: f32,
    pub fog_color: Option<[f32; 3]>,
    pub world_light_path: bool,
}
impl Default for SceneEnvironment {
    fn default() -> Self {
        Self {
            sky_color: [0.1, 0.14, 0.2],
            sky_top: None,
            hdri_preset: None,
            hdri_path: None,
            exposure: 0.,
            fog_density: 0.,
            fog_height_falloff: 0.,
            fog_base_height: 0.,
            fog_color: None,
            world_light_path: false,
        }
    }
}
impl SceneEnvironment {
    /// Integrate the extinction of exponential height fog over a world-space
    /// ray segment. Transmittance is exp(-depth). The nearer endpoint need
    /// not be lower. The depth cap corresponds to negligible transmission.
    pub fn fog_optical_depth(&self, start: Vec3, end: Vec3) -> f32 {
        if self.fog_density == 0. || start == end {
            return 0.;
        }
        let d = start.as_dvec3().distance(end.as_dvec3());
        let h = f64::from(self.fog_height_falloff);
        let a = f64::from(start.y);
        let b = f64::from(end.y);
        let span = h * (b - a).abs();
        // Factor out the density at the lower endpoint. This keeps the
        // second exponential bounded even on near-vertical, downward rays.
        let ratio = if span == 0. {
            1.
        } else {
            -(-span).exp_m1() / span
        };
        let exponent = h * (f64::from(self.fog_base_height) - a.min(b));
        (f64::from(self.fog_density) * d * ratio * exponent.exp()).min(80.) as f32
    }

    pub fn validate(&self) -> Result<()> {
        require(
            rgb(self.sky_color)
                && self.sky_top.is_none_or(rgb)
                && self.fog_color.is_none_or(rgb)
                && (-32.0..=32.0).contains(&self.exposure)
                && self.fog_density.is_finite()
                && self.fog_density >= 0.
                && self.fog_height_falloff.is_finite()
                && self.fog_height_falloff >= 0.
                && self.fog_base_height.is_finite()
                && (self.hdri_path.is_none() || self.hdri_preset.is_none())
                && self.hdri_path.as_deref().is_none_or(valid_name)
                && self.hdri_preset.as_deref().is_none_or(valid_name),
            "invalid sky, exposure, fog or conflicting HDRI inputs",
        )
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LightKind {
    #[default]
    Point,
    Spot,
    Directional,
}
/// Direction of travel, half-cone angles in degrees. Range zero means unbounded.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SceneLight {
    pub name: String,
    pub kind: LightKind,
    pub position: Vec3,
    pub direction: Vec3,
    pub color: [f32; 3],
    pub intensity: f32,
    pub range: f32,
    pub radius: f32,
    pub soft_shadows: bool,
    pub inner_cone_deg: f32,
    pub outer_cone_deg: f32,
}
impl Default for SceneLight {
    fn default() -> Self {
        Self {
            name: "light".into(),
            kind: LightKind::Point,
            position: Vec3::ZERO,
            direction: Vec3::NEG_Y,
            color: [1.; 3],
            intensity: 1.,
            range: 0.,
            radius: 0.05,
            soft_shadows: true,
            inner_cone_deg: 20.,
            outer_cone_deg: 35.,
        }
    }
}
impl SceneLight {
    pub fn validate(&self) -> Result<()> {
        require(
            valid_name(&self.name)
                && self.position.is_finite()
                && self.direction.is_finite()
                && (self.kind == LightKind::Point || direction(self.direction))
                && rgb(self.color)
                && [self.intensity, self.range, self.radius]
                    .into_iter()
                    .all(|v| v.is_finite() && v >= 0.)
                && (0.0..self.outer_cone_deg).contains(&self.inner_cone_deg)
                && self.outer_cone_deg <= 90.,
            "invalid light, direction or cone",
        )
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SceneCamera {
    pub name: String,
    pub position: Vec3,
    pub target: Vec3,
    pub fov_deg: f32,
    pub focal_distance: Option<f32>,
    pub aperture: Option<f32>,
}
impl Default for SceneCamera {
    fn default() -> Self {
        Self {
            name: "main".into(),
            position: Vec3::new(0., 1., 5.),
            target: Vec3::ZERO,
            fov_deg: 45.,
            focal_distance: None,
            aperture: None,
        }
    }
}
impl SceneCamera {
    pub fn validate(&self) -> Result<()> {
        require(
            valid_name(&self.name)
                && direction(self.target - self.position)
                && self.fov_deg > 0.
                && self.fov_deg < 180.
                && self.focal_distance.is_none_or(positive)
                && self.aperture.is_none_or(|a| a.is_finite() && a >= 0.),
            "invalid camera view, lens or focus",
        )
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DecalFace {
    PosX,
    NegX,
    PosY,
    NegY,
    #[default]
    PosZ,
    NegZ,
    Uv,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DecalPattern {
    Rings,
    Stripes,
    Snowflakes,
    Stencil,
}

/// Normalized coordinates on the part's local face, bottom-left origin.
/// image is a PNG path. For the procedural stencil, '#' is ink and '.' is clear.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SurfaceDecal {
    pub target: String,
    pub face: DecalFace,
    pub center: [f32; 2],
    pub size: [f32; 2],
    pub rotation_deg: f32,
    pub color: [f32; 4],
    pub pattern: Option<DecalPattern>,
    pub image: Option<String>,
    pub stencil: Vec<String>,
}
impl Default for SurfaceDecal {
    fn default() -> Self {
        Self {
            target: String::new(),
            face: DecalFace::PosZ,
            center: [0.5; 2],
            size: [1.; 2],
            rotation_deg: 0.,
            color: [1.; 4],
            pattern: None,
            image: None,
            stencil: vec![],
        }
    }
}
impl SurfaceDecal {
    pub fn validate(&self) -> Result<()> {
        require(
            valid_name(&self.target)
                && self
                    .center
                    .iter()
                    .chain(&self.color)
                    .all(|x| (0.0..=1.0).contains(x))
                && self.size.into_iter().all(|x| positive(x) && x <= 1.)
                && self.rotation_deg.is_finite()
                && (self.pattern.is_some() ^ self.image.is_some())
                && self.image.as_deref().is_none_or(valid_name),
            "invalid decal placement, tint, or image/pattern choice",
        )?;
        if self.pattern == Some(DecalPattern::Stencil) {
            require(
                (1..=256).contains(&self.stencil.len())
                    && (1..=256).contains(&self.stencil[0].len())
                    && self.stencil.iter().all(|s| {
                        s.len() == self.stencil[0].len()
                            && s.bytes().all(|b| matches!(b, b'#' | b'.'))
                    }),
                "expected rectangular stencil of '#' and '.'",
            )?;
        } else {
            require(
                self.stencil.is_empty(),
                "stencil data requires pattern: stencil",
            )?;
        }
        Ok(())
    }
}

/// Pure in-memory PNG decoder shared by the viewport and GLB baker.
/// Readers are responsible for authorizing and resolving paths before calling.
#[derive(Clone, Debug, PartialEq)]
pub struct DecalImage {
    pub width: u32,
    pub height: u32,
    /// Top row first, straight alpha, sRGB color channels.
    pub rgba: Vec<u8>,
}
impl DecalImage {
    pub fn from_png(bytes: &[u8]) -> Result<Self> {
        use png::{ColorType, Decoder, Transformations};
        let mut decoder = Decoder::new(std::io::Cursor::new(bytes));
        decoder.set_transformations(Transformations::EXPAND | Transformations::STRIP_16);
        let error = |e| ForgeError(format!("decal PNG: {e}"));
        let mut reader = decoder.read_info().map_err(error)?;
        let info = reader.info();
        require(
            info.width <= 4096 && info.height <= 4096 && info.animation_control.is_none(),
            "expected still decal PNG up to 4096x4096",
        )?;
        let n = reader
            .output_buffer_size()
            .ok_or_else(|| ForgeError("decal size overflow".into()))?;
        let mut pixels = vec![0; n];
        let frame = reader.next_frame(&mut pixels).map_err(error)?;
        let rgba = if frame.color_type == ColorType::Rgba {
            pixels
        } else {
            let mut out = Vec::with_capacity(frame.width as usize * frame.height as usize * 4);
            for p in pixels[..frame.buffer_size()].chunks_exact(frame.color_type.samples()) {
                let c = match p {
                    [g] => [*g, *g, *g, 255],
                    [g, a] => [*g, *g, *g, *a],
                    [r, g, b] => [*r, *g, *b, 255],
                    _ => return Err(ForgeError("invalid PNG color data".into())),
                };
                out.extend_from_slice(&c);
            }
            out
        };
        Ok(Self {
            width: frame.width,
            height: frame.height,
            rgba,
        })
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ShaderGraphBinding {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    pub graph: ShaderNodeGraph,
}
impl ShaderGraphBinding {
    pub fn validate(&self) -> Result<()> {
        require(
            matches!((&self.part,&self.material),(Some(s),None)|(None,Some(s)) if valid_name(s)),
            "shader graph needs exactly one part or material target",
        )?;
        self.graph.validate()
    }
}
impl Scene {
    /// A part-specific graph wins over a material-wide graph.
    pub fn shader_for(&self, p: &Part) -> Option<&ShaderNodeGraph> {
        self.shader_bindings
            .iter()
            .find(|b| b.part.as_ref() == Some(&p.id))
            .or_else(|| {
                self.shader_bindings
                    .iter()
                    .find(|b| b.material.as_ref() == Some(&p.material.name))
            })
            .map(|b| &b.graph)
    }
    pub fn validate_declarative(&self) -> Result<()> {
        if let Some(env) = &self.environment {
            env.validate()?;
        }
        let mut names = HashSet::new();
        for light in &self.lights {
            light.validate()?;
            require(names.insert(&light.name), "duplicate light name")?;
        }
        names.clear();
        for camera in &self.cameras {
            camera.validate()?;
            require(names.insert(&camera.name), "duplicate camera name")?;
        }
        for decal in &self.decals {
            decal.validate()?;
            require(self.part(&decal.target).is_some(), "unknown decal target")?;
        }
        let mut bindings = HashSet::new();
        for binding in &self.shader_bindings {
            binding.validate()?;
            require(
                bindings.insert((&binding.part, &binding.material)),
                "duplicate graph target",
            )?;
            require(
                binding
                    .part
                    .as_ref()
                    .is_some_and(|name| self.part(name).is_some())
                    || binding
                        .material
                        .as_ref()
                        .is_some_and(|name| self.parts.iter().any(|p| &p.material.name == name)),
                "unknown shader binding target",
            )?;
        }
        Ok(())
    }
}
