//! Additive Stage 6 contracts: measured asset facts, surface painting, and motion authoring.
use crate::{Aabb, Axis3, ForgeError, GlobalThicknessReport, Result, Skeleton, Vec2, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// External interchange and all stored asset facts use the existing Forge/glTF frame.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AssetCoordinateSpace {
    #[default]
    RightHandedYUpMeters,
}

/// Object-local, right-handed Y-up polyline in metres. The generator sweeps a
/// circular cross-section along the open stroke, with one ring per sample.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sketch3DStroke {
    pub points: Vec<Vec3>,
    pub radius_m: f32,
    pub radial_segments: usize,
}
impl Sketch3DStroke {
    pub fn validate(&self) -> Result<()> {
        if !self.radius_m.is_finite()
            || self.radius_m <= 0.0
            || !(3..=256).contains(&self.radial_segments)
        {
            return Err(ForgeError(
                "invalid sketch radius or radial segment count".into(),
            ));
        }
        // Reserve up to two additional u32 indices for the end-cap centres.
        if self.points.len() < 2
            || self.points.len() > (u32::MAX as usize - 2) / self.radial_segments
        {
            return Err(ForgeError(
                "sketch stroke requires at least two points and a u32-indexable mesh".into(),
            ));
        }
        for pair in self.points.windows(2) {
            let d2 = pair[0].distance_squared(pair[1]);
            if !d2.is_finite() || d2 <= 1.0e-12 {
                return Err(ForgeError("sketch points must be finite and adjacent samples more than 1 micrometre apart".into()));
            }
        }
        Ok(())
    }
}

/// Verified parser/measurement results are separate from semantic guesses.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ImportedAssetReport {
    pub facts: ImportedAssetFacts,
    pub semantic_tags: Vec<SemanticTag>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ImportedAssetFacts {
    pub coordinate_space: AssetCoordinateSpace,
    /// Exact extrema over the transformed imported vertices, not transformed AABB corners.
    pub aabb_m: Option<Aabb>,
    pub parts: Vec<ImportedPartFacts>,
    pub vertex_count: usize,
    /// Count of decoded three-corner faces (quads and n-gons are counted separately).
    pub triangle_count: usize,
    pub quad_count: usize,
    pub other_polygon_count: usize,
    pub connected_shells: usize,
    /// Measured covered fraction of the UV domain. None means not measured.
    pub uv_coverage: Option<f32>,
    /// Actual sampled values and ray counts; not an exhaustive lower bound.
    pub wall_thickness: Option<GlobalThicknessReport>,
    pub clearances: Vec<ImportedClearance>,
    pub skeleton: Option<Skeleton>,
    pub clips: Vec<ImportedClipFacts>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ImportedPartFacts {
    pub id: String,
    pub parent: Option<String>,
    pub aabb_m: Option<Aabb>,
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub quad_count: usize,
    pub other_polygon_count: usize,
    pub connected_shells: usize,
    pub uv_coverage: Option<f32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ImportedClearance {
    pub part_a: String,
    pub part_b: String,
    pub distance_m: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ImportedClipFacts {
    pub name: String,
    pub duration_s: f32,
    pub key_count: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SemanticTag {
    pub part_id: String,
    pub label: String,
    /// Heuristic confidence in `[0, 1]`, never geometric truth.
    pub confidence: f32,
    pub reason: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RetopoConfig {
    /// Desired face budget, not a promise: manifold and joint constraints take priority.
    pub target_faces: usize,
    pub shrinkwrap: bool,
    pub preserve_joint_loops: bool,
    pub joint_loop_spacing_m: f32,
}
impl Default for RetopoConfig {
    fn default() -> Self {
        Self {
            target_faces: 1_024,
            shrinkwrap: true,
            preserve_joint_loops: true,
            joint_loop_spacing_m: 0.02,
        }
    }
}
impl RetopoConfig {
    pub fn validate(&self) -> Result<()> {
        if self.target_faces == 0
            || !self.joint_loop_spacing_m.is_finite()
            || self.joint_loop_spacing_m <= 0.0
        {
            return Err(ForgeError(
                "invalid retopology budget or joint loop spacing".into(),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SkinningMethod {
    #[default]
    Heat,
    Geodesic,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SkinningConfig {
    pub method: SkinningMethod,
    pub max_influences: u8,
    pub iterations: u16,
    pub falloff: f32,
}
impl Default for SkinningConfig {
    fn default() -> Self {
        Self {
            method: SkinningMethod::Heat,
            max_influences: 4,
            iterations: 24,
            falloff: 2.0,
        }
    }
}
impl SkinningConfig {
    pub fn validate(&self) -> Result<()> {
        if !(1..=4).contains(&self.max_influences)
            || self.iterations == 0
            || !self.falloff.is_finite()
            || self.falloff <= 0.0
        {
            return Err(ForgeError(
                "invalid skinning influences, iterations, or falloff".into(),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum PaintBrushMode {
    Bristle { density: f32 },
    Smudge { pickup: f32 },
    Soften { strength: f32 },
    CavityWear { cavity: f32, curvature: f32 },
    ColorRamp { end_color: [f32; 4] },
}
impl Default for PaintBrushMode {
    fn default() -> Self {
        Self::Bristle { density: 0.7 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PaintBrush3D {
    pub mode: PaintBrushMode,
    pub radius_m: f32,
    pub opacity: f32,
    pub hardness: f32,
    /// Linear straight RGBA. Conversion to sRGB occurs only for color image storage.
    pub color: [f32; 4],
    pub variation: f32,
    pub seed: u64,
}
impl Default for PaintBrush3D {
    fn default() -> Self {
        Self {
            mode: PaintBrushMode::default(),
            radius_m: 0.025,
            opacity: 0.85,
            hardness: 0.4,
            color: [0.17, 0.24, 0.36, 1.0],
            variation: 0.12,
            seed: 0,
        }
    }
}
impl PaintBrush3D {
    pub fn validate(&self) -> Result<()> {
        if !self.radius_m.is_finite()
            || self.radius_m <= 0.0
            || !unit(self.opacity)
            || !unit(self.hardness)
            || !unit(self.variation)
            || !self.color.into_iter().all(unit)
        {
            return Err(ForgeError(
                "invalid brush radius, opacity, hardness, or color".into(),
            ));
        }
        let mode_ok = match self.mode {
            PaintBrushMode::Bristle { density } => unit(density),
            PaintBrushMode::Smudge { pickup } => unit(pickup),
            PaintBrushMode::Soften { strength } => unit(strength),
            PaintBrushMode::CavityWear { cavity, curvature } => unit(cavity) && unit(curvature),
            PaintBrushMode::ColorRamp { end_color } => end_color.into_iter().all(unit),
        };
        if !mode_ok {
            return Err(ForgeError("invalid paint mode parameters".into()));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PaintSample3D {
    /// Mesh-local position in meters, in the same coordinate frame as the paint surface.
    pub position_m: Vec3,
    /// Optional facing hint. Must be finite and nonzero when specified.
    pub normal: Option<Vec3>,
    #[serde(default = "one")]
    pub pressure: f32,
}
fn one() -> f32 {
    1.0
}
fn unit(value: f32) -> bool {
    (0.0..=1.0).contains(&value)
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PaintStroke3D {
    pub brush: PaintBrush3D,
    pub samples: Vec<PaintSample3D>,
    pub layer: String,
}
impl PaintStroke3D {
    pub fn validate(&self) -> Result<()> {
        self.brush.validate()?;
        if self.layer.trim().is_empty() || self.samples.is_empty() {
            return Err(ForgeError(
                "paint stroke needs a layer and at least one sample".into(),
            ));
        }
        for sample in &self.samples {
            if !sample.position_m.is_finite()
                || !unit(sample.pressure)
                || sample
                    .normal
                    .is_some_and(|n| !n.is_finite() || n.length_squared() <= 1.0e-12)
            {
                return Err(ForgeError("invalid 3D paint sample".into()));
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PaintLayerBlend {
    #[default]
    Normal,
    Multiply,
    Screen,
    Overlay,
    Add,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PaintLayer3D {
    pub id: String,
    pub visible: bool,
    pub opacity: f32,
    pub blend: PaintLayerBlend,
}
impl Default for PaintLayer3D {
    fn default() -> Self {
        Self {
            id: "base".into(),
            visible: true,
            opacity: 1.0,
            blend: PaintLayerBlend::Normal,
        }
    }
}
impl PaintLayer3D {
    pub fn validate(&self) -> Result<()> {
        if self.id.trim().is_empty() || !unit(self.opacity) {
            return Err(ForgeError("invalid paint layer id or opacity".into()));
        }
        Ok(())
    }
}

/// Authoring order is bottom-to-top for layers and chronological for strokes.
/// A newly-created, unpainted layer is valid, but cannot be baked on its own.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PaintLayerStack {
    pub layers: Vec<PaintLayer3D>,
    #[serde(default)]
    pub strokes: Vec<PaintStroke3D>,
}
impl Default for PaintLayerStack {
    fn default() -> Self {
        Self {
            layers: vec![PaintLayer3D::default()],
            strokes: Vec::new(),
        }
    }
}
impl PaintLayerStack {
    pub fn validate(&self) -> Result<()> {
        Self::validate_parts(&self.layers, &self.strokes)
    }

    pub fn validate_for_bake(&self) -> Result<()> {
        Self::validate_batch(&self.layers, &self.strokes)
    }

    /// Borrowed bake preflight; no copying of stroke samples or image data.
    /// Actual atlas dimensions and memory limits remain renderer-specific.
    pub fn validate_batch(layers: &[PaintLayer3D], strokes: &[PaintStroke3D]) -> Result<()> {
        if strokes.is_empty() {
            return Err(ForgeError("a paint bake needs at least one stroke".into()));
        }
        Self::validate_parts(layers, strokes)
    }

    fn validate_parts(layers: &[PaintLayer3D], strokes: &[PaintStroke3D]) -> Result<()> {
        if !(1..=64).contains(&layers.len()) || strokes.len() > 4096 {
            return Err(ForgeError(
                "expected 1..=64 paint layers and at most 4096 strokes".into(),
            ));
        }
        let mut ids = std::collections::HashSet::with_capacity(layers.len());
        for l in layers {
            l.validate()?;
            if l.id.len() > 128 || !ids.insert(l.id.as_str()) {
                return Err(ForgeError(
                    "paint layer IDs must be unique and at most 128 bytes".into(),
                ));
            }
        }
        for s in strokes {
            if s.samples.len() > 4096 || !ids.contains(s.layer.as_str()) {
                return Err(ForgeError(
                    "unknown paint layer or too many stroke knots".into(),
                ));
            }
            s.validate()?;
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CurveInterpolation {
    #[default]
    Stepped,
    Bezier,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct CurveKey {
    pub time_s: f32,
    pub value: f32,
    /// Controls interpolation from this key to the next key.
    #[serde(default)]
    pub interpolation: CurveInterpolation,
    /// Absolute (seconds, value) control; None delegates to the segment's canonical handles.
    pub in_handle: Option<Vec2>,
    pub out_handle: Option<Vec2>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum CurveModifier {
    Cycles {
        before: bool,
        after: bool,
    },
    Noise {
        amplitude: f32,
        frequency_hz: f32,
        seed: u64,
    },
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct AnimationCurve {
    pub keys: Vec<CurveKey>,
    pub modifiers: Vec<CurveModifier>,
}
impl AnimationCurve {
    pub fn validate(&self) -> Result<()> {
        if self.keys.is_empty()
            || self.keys.iter().any(|k| {
                !k.time_s.is_finite()
                    || !k.value.is_finite()
                    || [k.in_handle, k.out_handle]
                        .into_iter()
                        .flatten()
                        .any(|h| !h.is_finite())
            })
            || self.keys.windows(2).any(|p| p[0].time_s >= p[1].time_s)
            || self.modifiers.iter().any(|m| match *m {
                CurveModifier::Cycles { .. } => false,
                CurveModifier::Noise {
                    amplitude,
                    frequency_hz,
                    ..
                } => {
                    !amplitude.is_finite()
                        || amplitude < 0.0
                        || !frequency_hz.is_finite()
                        || frequency_hz <= 0.0
                }
            })
        {
            return Err(ForgeError(
                "invalid animation curve keys, times, handles, or modifiers".into(),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum AnimationCurveChannel {
    /// Local offset in meters added to the bind translation.
    Translation { axis: Axis3 },
    /// Local bind-relative radians, composed via glam EulerRot::XYZ.
    Rotation { axis: Axis3 },
    /// Componentwise multiplier of bind scale; 1 is rest.
    Scale { axis: Axis3 },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AnimationCurveBinding {
    /// Stable node identifier or unique bone name (must resolve unambiguously).
    pub target: String,
    pub channel: AnimationCurveChannel,
    pub curve: AnimationCurve,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AuthoredCurveClip {
    pub name: String,
    pub duration_s: f32,
    pub bindings: Vec<AnimationCurveBinding>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IkChain {
    /// Ordered from root to effector. Every entry must resolve to a unique bone.
    pub bones: Vec<String>,
    pub target: Vec3,
    pub pole: Option<Vec3>,
    pub tolerance_m: f32,
    pub iterations: u16,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ActionConstraint {
    pub driver: String,
    pub target_bone: String,
    pub axis: Axis3,
    /// Input key coordinate is the driver parameter; curve output is angle in radians.
    pub angle: AnimationCurve,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FloorContactConstraint {
    pub bone: String,
    /// Contact plane height in authored Z-up meters.
    pub floor_z: f32,
    pub start_s: f32,
    pub end_s: f32,
    /// If set, a plant point in authored Z-up coordinates.
    pub anchor: Option<Vec3>,
}
impl FloorContactConstraint {
    /// Right-handed rotation +90 degrees around X preserves orientation, winding and scale.
    pub const fn engine_to_authored(point: Vec3) -> Vec3 {
        Vec3::new(point.x, -point.z, point.y)
    }
    pub const fn authored_to_engine(point: Vec3) -> Vec3 {
        Vec3::new(point.x, point.z, -point.y)
    }
    /// The legacy engine and glTF are Y-up; authored height becomes engine Y.
    pub const fn floor_engine_y(&self) -> f32 {
        self.floor_z
    }
    pub fn anchor_engine(&self) -> Option<Vec3> {
        self.anchor.map(Self::authored_to_engine)
    }
    pub fn validate(&self) -> Result<()> {
        if self.bone.trim().is_empty()
            || !self.floor_z.is_finite()
            || !self.start_s.is_finite()
            || !self.end_s.is_finite()
            || self.start_s > self.end_s
            || self
                .anchor
                .is_some_and(|p| !p.is_finite() || p.z < self.floor_z)
        {
            return Err(ForgeError(
                "invalid floor contact range, height, or anchor".into(),
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum McpToolsetProfile {
    #[default]
    Core,
    Sculpt,
    Paint,
    RigAnim,
    RenderQa,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum ToolValue {
    Null,
    Bool(bool),
    Integer(i64),
    Number(f64),
    String(String),
    Array(Vec<ToolValue>),
    Object(BTreeMap<String, ToolValue>),
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NextActionProposal {
    pub tool: String,
    pub arguments: BTreeMap<String, ToolValue>,
    pub rationale: String,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_stage6_contracts_have_owned_serde_schemas() {
        fn schema<
            T: Serialize + serde::de::DeserializeOwned + PartialEq + Clone + std::fmt::Debug,
        >() {
        }
        schema::<ImportedAssetReport>();
        schema::<Sketch3DStroke>();
        schema::<PaintLayerStack>();
        schema::<RetopoConfig>();
        schema::<AnimationCurve>();
        schema::<IkChain>();
        schema::<ActionConstraint>();
        schema::<FloorContactConstraint>();
        schema::<McpToolsetProfile>();
        schema::<NextActionProposal>();
    }

    #[test]
    fn sketch_3d_stroke_rejects_degenerate_and_nonfinite_sweeps() {
        let mut stroke = Sketch3DStroke {
            points: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
            radius_m: 0.001,
            radial_segments: 12,
        };
        assert!(stroke.validate().is_ok());
        for count in [0, 2, 257, usize::MAX] {
            assert!(Sketch3DStroke {
                radial_segments: count,
                ..stroke.clone()
            }
            .validate()
            .is_err());
        }
        for radius in [0.0, -1.0, f32::INFINITY, f32::NAN] {
            assert!(Sketch3DStroke {
                radius_m: radius,
                ..stroke.clone()
            }
            .validate()
            .is_err());
        }
        for point in [
            Vec3::NAN,
            Vec3::ZERO,
            Vec3::X * 1.0e-7,
            Vec3::splat(f32::MAX),
        ] {
            stroke.points[1] = point;
            assert!(stroke.validate().is_err());
        }
        stroke.points.truncate(1);
        assert!(stroke.validate().is_err());
    }

    #[test]
    fn paint_layer_stack_validates_replay_targets_and_bake_limits() {
        let mut stack = PaintLayerStack::default();
        assert!(stack.validate().is_ok());
        assert!(stack.validate_for_bake().is_err());
        stack.layers.push(PaintLayer3D {
            id: "paint".into(),
            ..Default::default()
        });
        stack.strokes.push(PaintStroke3D {
            brush: PaintBrush3D::default(),
            samples: vec![PaintSample3D {
                position_m: Vec3::ZERO,
                normal: Some(Vec3::Y),
                pressure: 0.8,
            }],
            layer: "paint".into(),
        });
        assert!(stack.validate_for_bake().is_ok());
        stack.layers[1].id = "base".into();
        assert!(stack.validate().is_err());
        stack.layers[1].id = "orphaned".into();
        assert!(stack.validate().is_err());
        stack.layers[1].id = "paint".into();
        let sample = stack.strokes[0].samples[0];
        stack.strokes[0].samples.resize(4096, sample);
        assert!(stack.validate_for_bake().is_ok());
        stack.strokes[0].samples.push(sample);
        assert!(stack.validate().is_err());
        stack.strokes[0].samples.truncate(1);
        stack.strokes[0].samples[0].pressure = f32::NAN;
        assert!(stack.validate().is_err());
    }

    #[test]
    fn unavailable_import_measurements_are_not_reported_as_zero() {
        let report = ImportedAssetReport::default();
        assert_eq!(
            report.facts.coordinate_space,
            AssetCoordinateSpace::RightHandedYUpMeters
        );
        assert!(report.facts.aabb_m.is_none());
        assert!(report.facts.uv_coverage.is_none());
        assert!(report.facts.wall_thickness.is_none());
        assert!(report.facts.skeleton.is_none());
        assert!(report.semantic_tags.is_empty());
    }

    #[test]
    fn invalid_configs_cannot_be_mistaken_for_safe_limits() {
        assert!(RetopoConfig::default().validate().is_ok());
        assert!(SkinningConfig::default().validate().is_ok());
        assert!(RetopoConfig {
            joint_loop_spacing_m: f32::NAN,
            ..RetopoConfig::default()
        }
        .validate()
        .is_err());
        assert!(SkinningConfig {
            max_influences: 5,
            ..SkinningConfig::default()
        }
        .validate()
        .is_err());
    }

    #[test]
    fn paint_accepts_a_surface_sample_but_rejects_nonfinite_or_out_of_range_values() {
        let mut stroke = PaintStroke3D {
            brush: PaintBrush3D::default(),
            samples: vec![PaintSample3D {
                position_m: Vec3::X,
                normal: Some(Vec3::Y),
                pressure: 0.6,
            }],
            layer: "Primer".into(),
        };
        assert!(stroke.validate().is_ok());
        stroke.samples[0].normal = Some(Vec3::ZERO);
        assert!(stroke.validate().is_err());
        stroke.samples[0].normal = None;
        stroke.brush.mode = PaintBrushMode::ColorRamp {
            end_color: [0.0, 0.1, 0.2, f32::NAN],
        };
        assert!(stroke.validate().is_err());
        let invalid_layer = PaintLayer3D {
            opacity: 1.01,
            ..PaintLayer3D::default()
        };
        assert!(invalid_layer.validate().is_err());
    }

    #[test]
    fn authored_floor_changes_basis_without_reflecting_or_moving_legacy_geometry() {
        let contact = FloorContactConstraint {
            bone: "forefoot".into(),
            floor_z: 0.25,
            start_s: 0.0,
            end_s: 1.0,
            anchor: Some(Vec3::new(2.0, -3.0, 0.25)),
        };
        assert!(contact.validate().is_ok());
        assert_eq!(contact.floor_engine_y(), 0.25);
        let engine = contact.anchor_engine().unwrap();
        assert_eq!(engine, Vec3::new(2.0, 0.25, 3.0));
        assert_eq!(
            FloorContactConstraint::engine_to_authored(engine),
            contact.anchor.unwrap()
        );
        let x = FloorContactConstraint::engine_to_authored(Vec3::X);
        let y = FloorContactConstraint::engine_to_authored(Vec3::Y);
        let z = FloorContactConstraint::engine_to_authored(Vec3::Z);
        assert_eq!(x.cross(y), z);
        assert!(FloorContactConstraint {
            anchor: Some(Vec3::ZERO),
            ..contact
        }
        .validate()
        .is_err());
    }

    #[test]
    fn curve_validates_time_order_and_modifier_parameters_without_banning_overshoot() {
        let first = CurveKey {
            time_s: 0.0,
            value: 0.0,
            interpolation: CurveInterpolation::Bezier,
            in_handle: None,
            out_handle: Some(Vec2::new(0.2, -3.0)),
        };
        let end = CurveKey {
            time_s: 1.0,
            value: 1.0,
            in_handle: Some(Vec2::new(0.8, 2.0)),
            ..first
        };
        let mut curve = AnimationCurve {
            keys: vec![first, end],
            modifiers: vec![CurveModifier::Cycles {
                before: false,
                after: true,
            }],
        };
        assert!(curve.validate().is_ok());
        curve.modifiers.push(CurveModifier::Noise {
            amplitude: -0.1,
            frequency_hz: 1.0,
            seed: 42,
        });
        assert!(curve.validate().is_err());
        curve.modifiers.pop();
        curve.keys[1].time_s = 0.0;
        assert!(curve.validate().is_err());
    }
}
