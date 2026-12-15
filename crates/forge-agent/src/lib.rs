//! Deterministic, transactional scene editing and MCP stdio control.
mod assets;
use assets::resolve_scene_assets;
pub use assets::validate_preview_destination;
mod author_sculpt;
pub mod autopilot;
mod critique;
mod diagnostic;
pub use diagnostic::{DiagnosticResult, EditDiagnostic};
mod live;
pub mod mcp;
mod placement;
mod preflight;
pub use preflight::{read_preflight, read_preflight_detailed};
mod sha;
mod spatial;
mod studio;
mod transaction;
pub use author_sculpt::{MaskRegionOp, Space};
pub use sha::sha256;
pub use studio::retopologize_part;
mod qa;
pub mod rig;
mod uv;
pub mod workflow;
mod world;
pub use qa::QaDiagnostics;
pub use world::Simulation;

use forge_core::{
    Aabb, ForgeError, KinematicJoint, Material, Mesh, Part, Result, Scene, SculptBrushConfig,
    SculptDocument, SculptState, SpatialQuery, StateDeltaReport, StrokePath3D, SurfaceRay,
    Transform, Vec2, Vec3,
};
use forge_geom::{BooleanOp, LayerOp, Modifier, ModifierStack, Primitive, Socket, Sockets};
pub use placement::{Axis, Placement, Side};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, HashSet, VecDeque},
    fs,
    io::Read,
    path::Path,
    sync::Arc,
};

fn err(s: impl Into<String>) -> ForgeError {
    ForgeError(s.into())
}
fn default_true() -> bool {
    true
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(untagged)]
pub enum MaterialInput {
    Preset(String),
    Custom(#[serde(deserialize_with = "RecipeMaterial::deserialize")] Material),
}
/// Recipes are closed inputs: a misspelled PBR field must not quietly use the
/// default. Stored scenes retain the core's permissive, versioned decoder.
#[derive(Deserialize)]
#[serde(
    remote = "Material",
    default = "Material::default",
    deny_unknown_fields
)]
struct RecipeMaterial {
    name: String,
    base_color: [f32; 4],
    metallic: f32,
    roughness: f32,
    emissive: [f32; 3],
    transmission: f32,
}
impl MaterialInput {
    fn resolve(self) -> preflight::Checked<Material> {
        let m = match self {
            Self::Preset(s) => forge_render::material_preset(&s).ok_or_else(|| {
                let hint = mcp::catalog::closest(&s, mcp::MATERIAL_PRESETS.iter().copied())
                    .map(|name| format!("Did you mean {name:?}?"))
                    .unwrap_or_else(|| {
                        "See forge3d schema --op set_material for presets and PBR fields.".into()
                    });
                let name = s.chars().take(64).collect::<String>();
                forge_core::KernelDiagnostic::new(
                    "part.material",
                    "/material",
                    format!("unknown studio material {name:?}"),
                    hint,
                )
            })?,
            Self::Custom(m) => m,
        };
        validate_material(&m)?;
        Ok(m)
    }
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case", deny_unknown_fields)]
pub enum Command {
    SetEnvironment {
        environment: forge_core::SceneEnvironment,
    },
    AddLight {
        light: forge_core::SceneLight,
    },
    SetCamera {
        camera: forge_core::SceneCamera,
    },
    ApplyDecal {
        decal: forge_core::SurfaceDecal,
    },
    AssignShaderGraph {
        binding: forge_core::ShaderGraphBinding,
    },
    /// Move a single split UV face; shared corners must be unwrapped first.
    OffsetFaceUv {
        id: String,
        face: usize,
        offset: Vec2,
    },
    CreatePart {
        id: String,
        #[serde(default)]
        label: Option<String>,
        #[serde(default)]
        parent: Option<String>,
        #[serde(default)]
        contact_role: forge_core::ContactRole,
        #[serde(default)]
        surface_attached: bool,
        primitive: Primitive,
        #[serde(default)]
        transform: Transform,
        #[serde(default)]
        material: Option<MaterialInput>,
        #[serde(default)]
        placement: Option<Placement>,
    },
    GeoNodeGraph {
        id: String,
        #[serde(default)]
        label: Option<String>,
        #[serde(default)]
        parent: Option<String>,
        #[serde(default)]
        contact_role: forge_core::ContactRole,
        #[serde(default)]
        surface_attached: bool,
        graph: forge_geom::GeoNodeGraph,
        #[serde(default)]
        transform: Transform,
        #[serde(default)]
        material: Option<MaterialInput>,
        #[serde(default)]
        placement: Option<Placement>,
    },
    PhysicsSim(Simulation),
    TransformPart {
        id: String,
        #[serde(default)]
        transform: Option<Transform>,
        #[serde(default)]
        placement: Option<Placement>,
    },
    ApplyModifier {
        id: String,
        modifier: Modifier,
    },
    AddModifier {
        id: String,
        modifier: Modifier,
    },
    RemoveModifier {
        id: String,
        index: usize,
    },
    MoveModifier {
        id: String,
        from: usize,
        to: usize,
    },
    SetSocket {
        id: String,
        name: String,
        socket: Socket,
    },
    #[serde(alias = "attach_to")]
    AttachPart {
        child: String,
        child_socket: String,
        parent: String,
        parent_socket: String,
    },
    BooleanOp {
        left: String,
        right: String,
        operation: BooleanOp,
        #[serde(default)]
        result_id: Option<String>,
        #[serde(default = "default_true")]
        remove_operand: bool,
    },
    SetMaterial {
        id: String,
        material: MaterialInput,
    },
    SculptStroke {
        part: String,
        path: StrokePath3D,
        brush: SculptBrushConfig,
        #[serde(default)]
        layer: Option<String>,
        #[serde(default)]
        space: Space,
    },
    SculptStamp {
        part: String,
        #[serde(default)]
        point: Option<Vec3>,
        #[serde(default)]
        ray: Option<SurfaceRay>,
        #[serde(default)]
        uv: Option<Vec2>,
        brush: SculptBrushConfig,
        #[serde(default)]
        layer: Option<String>,
        #[serde(default)]
        space: Space,
    },
    RemeshIsotropic {
        part: String,
        edge_length: f32,
        #[serde(default)]
        space: Space,
    },
    ManageSculptLayer {
        part: String,
        name: String,
        operation: LayerOp,
    },
    ManageMaskRegion {
        part: String,
        #[serde(default)]
        name: Option<String>,
        operation: MaskRegionOp,
        #[serde(default)]
        space: Space,
    },
    PoseJoint {
        id: String,
        #[serde(default)]
        definition: Option<KinematicJoint>,
        angles_degrees: Vec3,
    },
    Checkpoint {
        name: String,
    },
    Rollback {
        name: String,
    },
}

#[derive(Debug, Serialize)]
pub struct Telemetry {
    pub triangle_count: usize,
    pub bounding_box: Option<Aabb>,
    pub watertight: bool,
    pub surface_contacts: Vec<[String; 2]>,
    pub overlap_warnings: Vec<[String; 2]>,
    pub part_count: usize,
    pub floating_candidates: Vec<String>,
    pub disconnected_groups: Vec<Vec<String>>,
    pub non_manifold_edges: usize,
    pub quads: usize,
}

pub fn telemetry(scene: &Scene) -> Result<Telemetry> {
    let mut any = false;
    let mut watertight = true;
    for p in &scene.parts {
        if !p.mesh.faces.is_empty() {
            any = true;
            watertight &= forge_geom::is_watertight(&p.mesh);
        }
    }
    let mut spatial = forge_geom::validation_diagnostics(scene, 1.0e-4)?;
    spatial.report.clipping.truncate(128);
    Ok(Telemetry {
        triangle_count: spatial.triangles,
        bounding_box: scene.bounds()?,
        watertight: any && watertight,
        surface_contacts: spatial.report.surface_contacts,
        overlap_warnings: spatial.report.clipping,
        floating_candidates: spatial.report.floating,
        disconnected_groups: spatial.report.disconnected,
        non_manifold_edges: spatial.non_manifold_edges,
        quads: spatial.quads,
        part_count: scene.parts.len(),
    })
}

#[derive(Clone, Default)]
struct Authoring {
    stacks: BTreeMap<String, AuthoredStack>,
    sockets: BTreeMap<String, Sockets>,
    sculpt: BTreeMap<String, Arc<SculptState>>,
    joints: BTreeMap<String, KinematicJoint>,
}
#[derive(Clone)]
struct AuthoredStack {
    base: Arc<Mesh>,
    stack: ModifierStack,
}

pub struct Session {
    live: Option<live::Authority>,
    recovery: Option<autopilot::FixtureGuard>,
    scene: Arc<Scene>,
    toolset_profile: forge_core::McpToolsetProfile,
    pending_edit: Option<transaction::PendingEdit>,
    plan_sequence: u64,
    studio: studio::StudioState,
    active_rig: Option<rig::ActiveRig>,
    cached_uv: Option<uv::CachedAtlas>,
    authoring: Arc<Authoring>,
    checkpoints: BTreeMap<String, (Arc<Scene>, Arc<Authoring>)>,
    revision: u64,
    history: VecDeque<StateDeltaReport>,
    before: Option<Arc<Scene>>,
    last_stroke: Option<(Arc<Scene>, Aabb)>,
    last_section: Vec<Vec<Vec3>>,
}
impl Session {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            scene: Arc::new(Scene {
                name: name.into(),
                ..Scene::default()
            }),
            recovery: None,
            live: None,
            toolset_profile: forge_core::McpToolsetProfile::default(),
            pending_edit: None,
            plan_sequence: 0,
            studio: studio::StudioState::default(),
            active_rig: None,
            cached_uv: None,
            authoring: Arc::new(Authoring::default()),
            checkpoints: BTreeMap::new(),
            revision: 0,
            history: VecDeque::new(),
            before: None,
            last_stroke: None,
            last_section: Vec::new(),
        }
    }
    pub fn from_scene(scene: Scene) -> Result<Self> {
        validate_scene(&scene)?;
        Ok(Self {
            scene: Arc::new(scene),
            recovery: None,
            live: None,
            toolset_profile: forge_core::McpToolsetProfile::default(),
            pending_edit: None,
            plan_sequence: 0,
            studio: studio::StudioState::default(),
            active_rig: None,
            cached_uv: None,
            authoring: Arc::new(Authoring::default()),
            checkpoints: BTreeMap::new(),
            revision: 0,
            history: VecDeque::new(),
            before: None,
            last_stroke: None,
            last_section: Vec::new(),
        })
    }
    /// Set initial MCP discovery without changing access, scene revisions or history.
    /// Later load_toolset selections may change which schemas are advertised.
    pub fn with_toolset_profile(mut self, profile: forge_core::McpToolsetProfile) -> Self {
        self.toolset_profile = profile;
        self
    }
    pub fn scene(&self) -> &Scene {
        &self.scene
    }
    pub fn into_scene(self) -> Scene {
        Arc::unwrap_or_clone(self.scene)
    }
    pub fn telemetry(&self) -> Result<Telemetry> {
        telemetry(self.scene())
    }
    pub fn qa(&self, t: &Telemetry) -> QaDiagnostics {
        qa::summarize(self.scene(), t)
    }
    pub fn modifiers(&self, id: &str) -> &[Modifier] {
        self.authoring
            .stacks
            .get(id)
            .map_or(&[], |a| a.stack.modifiers.as_slice())
    }
    pub fn sockets(&self, id: &str) -> Result<Sockets> {
        let custom = self.authoring.sockets.get(id).cloned().unwrap_or_default();
        forge_geom::world_sockets(self.scene(), id, &custom)
    }

    pub fn sculpt_state(&self, id: &str) -> Option<&SculptState> {
        self.authoring.sculpt.get(id).map(Arc::as_ref)
    }
    pub fn joint(&self, id: &str) -> Option<&KinematicJoint> {
        self.authoring.joints.get(id)
    }
    pub fn revision(&self) -> u64 {
        self.revision
    }
    pub fn last_delta(&self) -> Option<&StateDeltaReport> {
        self.history.back()
    }
    pub fn oldest_retained_revision(&self) -> u64 {
        self.history.front().map_or(self.revision, |r| r.revision)
    }
    pub fn changes_since(&self, rev: u64) -> Vec<&StateDeltaReport> {
        self.history.iter().filter(|r| r.revision > rev).collect()
    }
    pub fn document(&self) -> SculptDocument {
        SculptDocument {
            scene: (*self.scene).clone(),
            sculpt: self
                .authoring
                .sculpt
                .iter()
                .map(|(k, v)| (k.clone(), (**v).clone()))
                .collect(),
            joints: self.authoring.joints.clone(),
        }
    }
    pub fn from_document(mut doc: SculptDocument) -> Result<Self> {
        for (id, state) in &doc.sculpt {
            let p = doc
                .scene
                .part_mut(id)
                .ok_or_else(|| err(format!("sculpt state points to missing part {id:?}")))?;
            p.mesh = forge_geom::evaluate_sculpt(state)?;
        }
        for (id, joint) in &doc.joints {
            if id != &joint.id
                || doc.scene.part(&joint.parent).is_none()
                || doc
                    .scene
                    .part(&joint.child)
                    .and_then(|p| p.parent.as_deref())
                    != Some(joint.parent.as_str())
            {
                return Err(err(format!("invalid joint hierarchy {id:?}")));
            }
        }
        let mut s = Self::from_scene(doc.scene)?;
        let a = Arc::make_mut(&mut s.authoring);
        a.sculpt = doc
            .sculpt
            .into_iter()
            .map(|(k, v)| (k, Arc::new(v)))
            .collect();
        a.joints = doc.joints;
        Ok(s)
    }
    pub fn inspect_spatial(&mut self, query: SpatialQuery) -> Result<serde_json::Value> {
        let mut result = spatial::execute(self, query)?;
        if self.live.is_some() {
            result["live"] = self.live_status();
        }
        if let Some(v) = result.get("world_polylines") {
            self.last_section =
                serde_json::from_value(v.clone()).map_err(|e| err(e.to_string()))?;
        }
        Ok(result)
    }
    pub fn section_polylines(&self) -> &[Vec<Vec3>] {
        &self.last_section
    }
    pub fn last_before(&self) -> Option<&Scene> {
        self.before.as_deref()
    }
    pub fn last_stroke_comparison(&self) -> Option<(&Scene, Aabb)> {
        self.last_stroke.as_ref().map(|(s, b)| (&**s, *b))
    }
    pub fn region_bounds(&self, scene: &Scene, part: &str, region: &str) -> Result<Aabb> {
        spatial::region_bounds(self, scene, part, region)
    }
    pub(crate) fn update_delta_diagnostics(&mut self, telemetry: &Telemetry) {
        if let Some(delta) = self.history.back_mut() {
            delta.non_manifold_edges = telemetry.non_manifold_edges;
            delta.clipping_alerts = telemetry
                .overlap_warnings
                .iter()
                .take(16)
                .map(|ids| ids.join(" ↔ "))
                .collect();
            if !delta.clipping_alerts.is_empty() {
                delta.hints.push("Use inspect_spatial measure_clearance on each reported pair; roll back or repoint sockets when unintended.".into());
            }
            if telemetry.non_manifold_edges > 0 {
                delta.hints.push("Inspect a cross-section and roll back before further deformation if unexpected boundary edges appeared.".into());
            }
        }
    }
    pub fn execute(&mut self, command: Command) -> Result<()> {
        self.execute_with_report(command).map(|_| ())
    }
    /// Return the report produced by this command only; failed edits cannot
    /// leave a stale simulation report behind on the session.
    pub fn execute_with_report(
        &mut self,
        command: Command,
    ) -> Result<Option<forge_geom::SimulationReport>> {
        self.execute_report_detailed(command).map_err(Into::into)
    }

    /// The caller owns a private draft and discards it on *any* error. Keep
    /// copy-on-write snapshots valid, but don't compute live deltas that can
    /// never be published. A transaction commit replays normal edits instead.
    fn execute_draft(&mut self, command: Command, output_limit: u64) -> DiagnosticResult<()> {
        if matches!(
            command,
            Command::Checkpoint { .. } | Command::Rollback { .. }
        ) {
            return self.execute_report_detailed(command).map(|_| ());
        }
        apply(
            Arc::make_mut(&mut self.scene),
            Arc::make_mut(&mut self.authoring),
            command,
            output_limit,
            &mut Default::default(),
        )?;
        self.revision = self.revision.saturating_add(1);
        Ok(())
    }

    /// Atomic edit with the diagnostic's path relative to the command.
    pub fn execute_report_detailed(
        &mut self,
        command: Command,
    ) -> DiagnosticResult<Option<forge_geom::SimulationReport>> {
        self.execute_bounded(command, u64::MAX)
    }

    fn execute_bounded(
        &mut self,
        command: Command,
        output_limit: u64,
    ) -> DiagnosticResult<Option<forge_geom::SimulationReport>> {
        if self.live.is_some() {
            return Err(diagnostic::failed("live sessions require scoped deltas"));
        }
        let old = Arc::clone(&self.scene);
        let mut effect = author_sculpt::EditEffect::default();
        let checkpoint = matches!(command, Command::Checkpoint { .. });
        match command {
            Command::Checkpoint { name } => {
                valid_id(&name)?;
                if self.checkpoints.len() >= 128 && !self.checkpoints.contains_key(&name) {
                    return Err(diagnostic::failed("checkpoint limit reached (128)"));
                }
                self.checkpoints
                    .insert(name, (Arc::clone(&self.scene), Arc::clone(&self.authoring)));
                effect.hints.push(
                    "Checkpoint saved. Roll back by name if the next geometric QA fails.".into(),
                );
            }
            Command::Rollback { name } => {
                let (scene, authoring) = self
                    .checkpoints
                    .get(&name)
                    .cloned()
                    .ok_or_else(|| err(format!("unknown checkpoint {name:?}")))?;
                self.scene = scene;
                self.authoring = authoring;
                self.last_stroke = None;
                effect.hints.push(
                    "Restored checkpoint geometry and authoring state; revision remains monotonic."
                        .into(),
                );
            }
            other => {
                // Commit atomically. Any validation, topology or placement failure preserves the old scene.
                let mut candidate = (*self.scene).clone();
                let mut authoring = (*self.authoring).clone();
                apply(
                    &mut candidate,
                    &mut authoring,
                    other,
                    output_limit,
                    &mut effect,
                )?;
                self.scene = Arc::new(candidate);
                self.authoring = Arc::new(authoring);
            }
        }
        self.revision = self.revision.saturating_add(1);
        if !checkpoint {
            self.before = Some(Arc::clone(&old));
        }
        if let Some(bounds) = effect.stroke_bounds {
            self.last_stroke = Some((Arc::clone(&old), bounds));
        }
        let simulation = effect.simulation.take();
        self.history
            .push_back(build_delta(self.revision, &old, &self.scene, effect));
        if self.history.len() > 96 {
            self.history.pop_front();
        }
        Ok(simulation)
    }
}

fn build_delta(
    revision: u64,
    before: &Scene,
    after: &Scene,
    mut effect: author_sculpt::EditEffect,
) -> StateDeltaReport {
    let select = effect.scoped_part.as_ref();
    let volume = |s: &Scene| -> Option<f64> {
        let mut sum = 0.;
        let mut has = false;
        for p in s
            .parts
            .iter()
            .filter(|p| select.is_none_or(|id| id == &p.id))
        {
            if p.mesh.faces.is_empty() {
                continue;
            }
            has = true;
            if !forge_geom::is_watertight(&p.mesh) {
                return None;
            }
            sum += forge_geom::signed_volume(&p.mesh).abs()
                * f64::from(s.world_matrix(&p.id).ok()?.determinant().abs());
        }
        has.then_some(sum)
    };
    let mut displaced = effect.displaced.unwrap_or(0);
    let mut topology = false;
    if effect.displaced.is_none() {
        for p in after
            .parts
            .iter()
            .filter(|p| select.is_none_or(|id| id == &p.id))
        {
            let Some(old) = before.part(&p.id) else {
                topology = true;
                continue;
            };
            if old.mesh.positions.len() != p.mesh.positions.len() || old.mesh.faces != p.mesh.faces
            {
                topology = true;
                continue;
            }
            let (Ok(a), Ok(b)) = (before.world_matrix(&p.id), after.world_matrix(&p.id)) else {
                continue;
            };
            displaced += old
                .mesh
                .positions
                .iter()
                .zip(&p.mesh.positions)
                .filter(|(x, y)| {
                    a.transform_point3(**x)
                        .distance_squared(b.transform_point3(**y))
                        > 1e-14
                })
                .count();
        }
    }
    if topology {
        effect.hints.push("Added or re-indexed topology has no per-vertex correspondence; displacement counts only matched vertices.".into());
    }
    let bounds = |s: &Scene| {
        if let Some(p) = select {
            s.part_world_bounds(p).ok().flatten()
        } else {
            s.bounds().ok().flatten()
        }
    };
    let wall = select
        .and_then(|id| spatial::part_mesh(after, id).ok())
        .and_then(|m| spatial::wall_min(&m, 12));
    if wall.is_some_and(|v| v < 0.001) {
        effect.hints.push("Sampled wall below 1 mm; verify with inspect_spatial measure_clearance or a cross-section before export.".into());
    }
    StateDeltaReport {
        revision,
        volume_delta_pct: volume(before)
            .zip(volume(after))
            .and_then(|(a, b)| (a > 1e-15).then_some((b / a - 1.) * 100.)),
        displaced_vertices: displaced,
        before_bounds: bounds(before),
        updated_aabb: bounds(after),
        min_wall_thickness_m: wall,
        non_manifold_edges: 0,
        clipping_alerts: Vec::new(),
        hints: effect.hints,
    }
}

fn apply(
    scene: &mut Scene,
    authoring: &mut Authoring,
    command: Command,
    output_limit: u64,
    effect: &mut author_sculpt::EditEffect,
) -> diagnostic::DiagnosticResult<()> {
    use diagnostic::Declaration;
    let mut declared = Declaration::Other;
    match command {
        Command::SetEnvironment { environment } => {
            assets::environment(&environment)?;
            declared = Declaration::Environment;
            scene.environment = Some(environment);
        }
        Command::AddLight { light } => {
            declared = Declaration::Light;
            scene.lights.push(light);
        }
        Command::SetCamera { camera } => {
            declared = Declaration::Camera;
            if let Some(existing) = scene.cameras.iter_mut().find(|c| c.name == camera.name) {
                *existing = camera;
            } else {
                scene.cameras.push(camera);
            }
        }
        Command::ApplyDecal { decal } => {
            if let Some(path) = decal.image.as_deref() {
                assets::Image::Mural.check(path, "/decal/image")?;
            }
            declared = Declaration::Decal;
            scene.decals.push(decal);
        }
        Command::AssignShaderGraph { binding } => {
            declared = Declaration::Binding;
            if let Some(existing) = scene
                .shader_bindings
                .iter_mut()
                .find(|b| b.part == binding.part && b.material == binding.material)
            {
                *existing = binding;
            } else {
                scene.shader_bindings.push(binding);
            }
        }
        Command::CreatePart {
            id,
            label,
            parent,
            contact_role,
            surface_attached,
            primitive,
            transform,
            material,
            placement,
        } => world::PartInput {
            id,
            label,
            parent,
            contact_role,
            surface_attached,
            transform,
            material,
            placement,
        }
        .create(scene, || {
            primitive
                .evaluate_bounded(output_limit)
                .map_err(|e| e.under("/primitive").into())
        })?,
        Command::GeoNodeGraph {
            id,
            label,
            parent,
            contact_role,
            surface_attached,
            graph,
            transform,
            material,
            placement,
        } => world::PartInput {
            id,
            label,
            parent,
            contact_role,
            surface_attached,
            transform,
            material,
            placement,
        }
        .create(scene, || {
            graph
                .evaluate_bounded(output_limit)
                .map_err(|e| e.under("/graph").into())
        })?,
        Command::PhysicsSim(request) => request.apply(scene, authoring, effect)?,
        Command::TransformPart {
            id,
            transform,
            placement,
        } => {
            if transform.is_none() && placement.is_none() {
                return Err(diagnostic::failed("provide transform or placement"));
            }
            let part = scene
                .part_mut(&id)
                .ok_or_else(|| err(format!("unknown part {id:?}")))?;
            if let Some(t) = transform {
                part.transform = checked_transform(t)?;
            }
            if let Some(p) = placement {
                placement::apply(scene, &id, p)?;
            }
        }
        Command::OffsetFaceUv { id, face, offset } => {
            if !offset.is_finite()
                || authoring.sculpt.contains_key(&id)
                || authoring.stacks.contains_key(&id)
            {
                return Err(diagnostic::failed("need finite UV offset and a baked mesh"));
            }
            let m = &mut scene
                .part_mut(&id)
                .ok_or_else(|| err("unknown UV part"))?
                .mesh;
            let corners = m.faces.get(face).ok_or_else(|| err("unknown UV face"))?;
            let unique: HashSet<_> = corners.iter().copied().collect();
            if m.uvs.len() != m.positions.len()
                || unique.len() != corners.len()
                || m.faces
                    .iter()
                    .enumerate()
                    .any(|(i, f)| i != face && f.iter().any(|v| unique.contains(v)))
            {
                return Err(diagnostic::failed(
                    "offset_face_uv requires a split face with complete UVs",
                ));
            }
            for index in unique {
                m.uvs[index as usize] += offset;
            }
        }
        Command::ApplyModifier { id, modifier } => {
            world::modify(scene, authoring, id, modifier, false, output_limit)?
        }
        Command::AddModifier { id, modifier } => {
            world::modify(scene, authoring, id, modifier, true, output_limit)?
        }
        Command::RemoveModifier { id, index } => {
            let part = scene
                .part_mut(&id)
                .ok_or_else(|| err(format!("unknown part {id:?}")))?;
            let a = authoring
                .stacks
                .get_mut(&id)
                .ok_or_else(|| err("part has no modifier stack"))?;
            if index >= a.stack.modifiers.len() {
                return Err(diagnostic::failed("modifier index out of range"));
            }
            a.stack.modifiers.remove(index);
            if a.stack.modifiers.is_empty() {
                part.mesh = (*a.base).clone();
                authoring.stacks.remove(&id);
            } else {
                part.mesh = a.stack.evaluate(&a.base)?;
            }
        }
        Command::MoveModifier { id, from, to } => {
            let part = scene
                .part_mut(&id)
                .ok_or_else(|| err(format!("unknown part {id:?}")))?;
            let a = authoring
                .stacks
                .get_mut(&id)
                .ok_or_else(|| err("part has no modifier stack"))?;
            let entries = &mut a.stack.modifiers;
            if from >= entries.len() || to >= entries.len() {
                return Err(diagnostic::failed("modifier index out of range"));
            }
            let item = entries.remove(from);
            entries.insert(to, item);
            part.mesh = a.stack.evaluate(&a.base)?;
        }
        Command::SetSocket {
            id,
            name,
            mut socket,
        } => {
            valid_id(&name)?;
            if scene.part(&id).is_none() {
                return Err(diagnostic::failed(format!("unknown part {id:?}")));
            }
            if !socket.position.is_finite() {
                return Err(diagnostic::failed("socket position must be finite"));
            }
            if !socket.normal.is_finite() {
                return Err(diagnostic::failed("socket normal must be finite"));
            }
            socket.normal = socket.normal.normalize_or_zero();
            let sockets = authoring.sockets.entry(id).or_default();
            if sockets.len() >= 64 && !sockets.contains_key(&name) {
                return Err(diagnostic::failed("custom socket limit reached (64)"));
            }
            sockets.insert(name, socket);
        }
        Command::AttachPart {
            child,
            child_socket,
            parent,
            parent_socket,
        } => {
            forge_geom::attach_to(
                scene,
                &child,
                &child_socket,
                &parent,
                &parent_socket,
                &authoring.sockets,
            )?;
        }
        Command::BooleanOp {
            left,
            right,
            operation,
            result_id,
            remove_operand,
        } => {
            if left == right {
                return Err(diagnostic::failed("boolean operands must be different"));
            }
            let left_matrix = scene.world_matrix(&left)?;
            let right_matrix = scene.world_matrix(&right)?;
            let a = scene
                .part(&left)
                .ok_or_else(|| err("unknown left operand"))?;
            let b = scene
                .part(&right)
                .ok_or_else(|| err("unknown right operand"))?;
            let l = transform_mesh(&a.mesh, left_matrix);
            let r = transform_mesh(&b.mesh, right_matrix);
            let out = forge_geom::boolean(&l, &r, operation)?;
            let mesh = transform_mesh(&out, left_matrix.inverse());
            let result_id = result_id.unwrap_or_else(|| left.clone());
            valid_id(&result_id)?;
            if result_id != left && scene.part(&result_id).is_some() {
                return Err(diagnostic::failed(format!(
                    "part {result_id:?} already exists"
                )));
            }
            if remove_operand
                && (a.parent.as_deref() == Some(&right)
                    || scene
                        .parts
                        .iter()
                        .any(|p| p.parent.as_deref() == Some(&right)))
            {
                return Err(diagnostic::failed("cannot remove a boolean operand referenced as a parent; set remove_operand=false"));
            }
            if result_id == left {
                if authoring.sculpt.contains_key(&left) {
                    return Err(diagnostic::failed("in-place Boolean would invalidate authored sculpt layers; use result_id for a separate part"));
                }
                scene
                    .part_mut(&left)
                    .ok_or_else(|| err("unknown left operand"))?
                    .mesh = mesh;
                authoring.stacks.remove(&left);
            } else {
                let mut out = a.clone();
                out.label = result_id.clone();
                out.id = result_id;
                out.mesh = mesh;
                scene.parts.push(out);
            }
            if remove_operand {
                if authoring.sculpt.contains_key(&right)
                    || authoring
                        .joints
                        .values()
                        .any(|j| j.parent == right || j.child == right)
                {
                    return Err(diagnostic::failed(
                        "cannot consume sculpt or joint part; set remove_operand=false",
                    ));
                }
                scene.parts.retain(|p| p.id != right);
                authoring.stacks.remove(&right);
                authoring.sockets.remove(&right);
            }
        }
        Command::SetMaterial { id, material } => {
            scene
                .part_mut(&id)
                .ok_or_else(|| err(format!("unknown part {id:?}")))?
                .material = material.resolve()?;
        }
        Command::SculptStroke {
            part,
            path,
            brush,
            layer,
            space,
        } => author_sculpt::stroke(scene, authoring, part, path, brush, layer, space, effect)?,
        Command::SculptStamp {
            part,
            point,
            ray,
            uv,
            brush,
            layer,
            space,
        } => author_sculpt::stroke(
            scene,
            authoring,
            part,
            author_sculpt::stamp_path(point, ray, uv)?,
            brush,
            layer,
            space,
            effect,
        )?,
        Command::RemeshIsotropic {
            part,
            edge_length,
            space,
        } => author_sculpt::remesh(scene, authoring, part, edge_length, space, effect)?,
        Command::ManageSculptLayer {
            part,
            name,
            operation,
        } => author_sculpt::layer(scene, authoring, part, name, operation, effect)?,
        Command::ManageMaskRegion {
            part,
            name,
            operation,
            space,
        } => author_sculpt::mask(scene, authoring, part, operation, name, space, effect)?,
        Command::PoseJoint {
            id,
            definition,
            angles_degrees,
        } => author_sculpt::pose(scene, authoring, id, definition, angles_degrees, effect)?,
        Command::Checkpoint { .. } | Command::Rollback { .. } => {
            return Err(diagnostic::failed("snapshot commands require a session"))
        }
    }
    validate_scene(scene).map_err(|cause| declared.explain(scene, cause))
}

fn transform_mesh(mesh: &Mesh, matrix: forge_core::Mat4) -> Mesh {
    let normal_matrix = matrix.inverse().transpose();
    let mut out = mesh.clone();
    out.positions
        .iter_mut()
        .for_each(|v| *v = matrix.transform_point3(*v));
    out.normals
        .iter_mut()
        .for_each(|v| *v = normal_matrix.transform_vector3(*v).normalize_or_zero());
    if matrix.determinant() < 0.0 {
        out.faces.iter_mut().for_each(|f| f.reverse());
    }
    out
}

pub(crate) fn checked_transform(t: Transform) -> preflight::Checked<Transform> {
    let mut t = t.resolved();
    let problem = |field: &str, hint: &str| {
        forge_core::KernelDiagnostic::new(
            "part.transform",
            format!("/transform/{field}"),
            "invalid transform: finite translation, quaternion and nonzero scale required",
            hint,
        )
    };
    if let Some(i) = t
        .translation
        .to_array()
        .into_iter()
        .position(|x| !x.is_finite())
    {
        return Err(problem(
            &format!("translation/{i}"),
            "Use a finite translation in metres.",
        ));
    }
    if !t.rotation.is_finite()
        || !t.rotation.length_squared().is_finite()
        || t.rotation.length_squared() < 1e-12
    {
        return Err(problem(
            "rotation",
            "Use a finite unit quaternion [x, y, z, w] or supply rotation_deg instead.",
        ));
    }
    if let Some(i) = t
        .scale
        .to_array()
        .into_iter()
        .position(|x| !x.is_finite() || x.abs() < 1e-6)
    {
        return Err(problem(
            &format!("scale/{i}"),
            "Use a finite scale with magnitude at least 0.000001. Omit scale for [1, 1, 1].",
        ));
    }
    t.rotation = t.rotation.normalize();
    Ok(t)
}
fn valid_id(id: &str) -> Result<()> {
    if id.trim().is_empty() || id.len() > 128 || id.chars().any(char::is_control) {
        return Err(err("invalid part/checkpoint id"));
    }
    Ok(())
}
fn validate_material(m: &Material) -> preflight::Checked<()> {
    let problem = |field: &str, hint: &str| {
        forge_core::KernelDiagnostic::new("part.material",format!("/material/{field}"),"material ranges invalid: color, roughness, metallic, transmission must be within 0..1; emissive nonnegative",hint)
    };
    const UNIT: &str = "Supply a normalized value from 0 through 1.";
    if let Some(i) = m
        .base_color
        .into_iter()
        .position(|x| !(0.0..=1.0).contains(&x))
    {
        return Err(problem(&format!("base_color/{i}"), UNIT));
    }
    for (field, x) in [
        ("roughness", m.roughness),
        ("metallic", m.metallic),
        ("transmission", m.transmission),
    ] {
        if !(0.0..=1.0).contains(&x) {
            return Err(problem(field, UNIT));
        }
    }
    if let Some(i) = m
        .emissive
        .into_iter()
        .position(|x| !x.is_finite() || x < 0.)
    {
        return Err(problem(
            &format!("emissive/{i}"),
            "Use a nonnegative finite linear RGB channel. Values above 1 can bloom.",
        ));
    }
    Ok(())
}
fn validate_scene(scene: &Scene) -> Result<()> {
    scene.validate_declarative()?;
    let mut ids = HashSet::new();
    for p in &scene.parts {
        valid_id(&p.id)?;
        if !ids.insert(&p.id) {
            return Err(err(format!("duplicate part ID {:?}", p.id)));
        }
        checked_transform(p.transform)?;
        if (p.transform.rotation.length_squared() - 1.0).abs() > 1.0e-4 {
            return Err(err(format!(
                "part {:?} rotation must be a unit quaternion",
                p.id
            )));
        }
        validate_material(&p.material)?;
        let n = p.mesh.positions.len();
        if p.mesh.positions.iter().any(|v| !v.is_finite())
            || (!p.mesh.normals.is_empty() && p.mesh.normals.len() != n)
            || (!p.mesh.uvs.is_empty() && p.mesh.uvs.len() != n)
            || p.mesh.normals.iter().any(|v| !v.is_finite())
            || p.mesh.uvs.iter().any(|v| !v.is_finite())
            || p.mesh
                .faces
                .iter()
                .any(|f| f.len() < 3 || f.iter().any(|&i| i as usize >= n))
        {
            return Err(err(format!(
                "invalid mesh indexing/attributes for {:?}",
                p.id
            )));
        }
        if !scene.world_matrix(&p.id)?.is_finite() {
            return Err(err(format!("nonfinite world transform for {:?}", p.id)));
        }
    }
    Ok(())
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Recipe {
    #[serde(default = "default_name")]
    name: String,
    commands: Vec<serde_json::Value>,
}
fn default_name() -> String {
    "Untitled".into()
}

pub fn read_document(path: &Path) -> Result<SculptDocument> {
    read_document_detailed(path).map_err(Into::into)
}

/// Read a document while preserving structured failure paths and suggestions.
pub fn read_document_detailed(path: &Path) -> DiagnosticResult<SculptDocument> {
    read_source(path).map(|(doc, _)| doc)
}

/// Keep live recipe context available to read-only estimates. The portable
/// document contains evaluated geometry, not the editable modifier stacks.
fn read_source(path: &Path) -> DiagnosticResult<(SculptDocument, Option<Arc<Authoring>>)> {
    let mut recipe_authoring = None;
    let ext = path
        .extension()
        .and_then(|x| x.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let mut doc: SculptDocument = if matches!(ext.as_str(), "json" | "yaml" | "yml") {
        let input = fs::File::open(path)?;
        const LIMIT: u64 = 64 * 1024 * 1024;
        let mut bytes = Vec::new();
        input.take(LIMIT + 1).read_to_end(&mut bytes)?;
        if bytes.len() as u64 > LIMIT {
            return Err(diagnostic::failed(
                "scene JSON/YAML exceeds the 64 MiB input limit",
            ));
        }
        let decode_input = || -> DiagnosticResult<serde_json::Value> {
            if ext == "json" {
                serde_json::from_slice(&bytes).map_err(|e| {
                    diagnostic::field(
                        "input.json",
                        "",
                        format!("JSON: {e}"),
                        "Check the reported line and column.",
                    )
                })
            } else {
                serde_yaml::from_slice(&bytes).map_err(|e| {
                    diagnostic::field(
                        "input.yaml",
                        "",
                        format!("YAML: {e}"),
                        "Check indentation and quoting near the reported location.",
                    )
                })
            }
        };
        let v = decode_input()?;
        if v.get("commands").is_some() {
            let recipe: Recipe = serde_json::from_value(v).map_err(|e| {
                diagnostic::field(
                    "recipe.invalid",
                    "",
                    format!("recipe: {e}"),
                    "Use a commands array and an optional name string.",
                )
            })?;
            let mut s = Session::new(recipe.name);
            // Decode the entire input before evaluating any expensive command.
            for (i, (op, cmd)) in diagnostic::decode_batch(recipe.commands)?
                .into_iter()
                .enumerate()
            {
                let result = s.execute_draft(cmd, u64::MAX);
                result.map_err(|issue| {
                    let issue = issue.at(i, &op);
                    // On success and for large inputs, don't keep a duplicate
                    // raw command tree alive during geometry evaluation.
                    if issue.detail.suggested_values.is_some() && bytes.len() <= 4 * 1024 * 1024 {
                        if let Ok(raw) = decode_input() {
                            return issue.with_patch(&raw);
                        }
                    }
                    issue
                })?;
            }
            let evaluated = s.document();
            recipe_authoring = Some(s.authoring);
            evaluated
        } else if v.get("scene").is_some() {
            serde_json::from_value(v).map_err(|e| err(format!("sculpt document: {e}")))?
        } else if v.get("parts").is_some() {
            SculptDocument {
                scene: serde_json::from_value(v).map_err(|e| err(format!("scene: {e}")))?,
                ..Default::default()
            }
        } else {
            return Err(diagnostic::failed(
                "expected a scene with parts or a recipe with commands",
            ));
        }
    } else {
        forge_io::import_document(path)?
    };
    if doc.scene.decals.iter().any(|d| d.image.is_some())
        || doc
            .scene
            .environment
            .as_ref()
            .is_some_and(|env| env.hdri_path.is_some() || env.hdri_preset.is_some())
    {
        let base = path.canonicalize()?;
        resolve_scene_assets(
            &mut doc.scene,
            base.parent()
                .ok_or_else(|| err("expected a recipe directory"))?,
        )?;
    }
    for p in &mut doc.scene.parts {
        p.transform = checked_transform(p.transform)?;
    }
    validate_scene(&doc.scene)?;
    Ok((doc, recipe_authoring))
}

pub fn read_scene(path: &Path) -> Result<Scene> {
    Ok(read_document(path)?.scene)
}

/// Do not persist private absolute lookup paths in editable JSON. Relative
/// assets must be reachable below the output directory on the next load.
pub fn portable_assets(scene: &mut Scene, path: &Path) -> Result<()> {
    let refs = scene
        .decals
        .iter_mut()
        .filter_map(|d| d.image.as_mut())
        .chain(
            scene
                .environment
                .as_mut()
                .and_then(|e| e.hdri_path.as_mut()),
        );
    for asset in refs {
        if Path::new(asset).is_absolute() {
            let base = path
                .parent()
                .filter(|b| !b.as_os_str().is_empty())
                .unwrap_or(Path::new("."))
                .canonicalize()?;
            let relative = Path::new(asset).strip_prefix(&base)
                .map_err(|_|err("save editable JSON alongside the referenced assets, or export a self-contained GLB"))?;
            *asset = relative.to_string_lossy().replace('\\', "/");
        }
    }
    Ok(())
}

pub fn write_scene_json(scene: &Scene, path: &Path) -> Result<()> {
    validate_scene(scene)?;
    let mut portable = scene.clone();
    portable_assets(&mut portable, path)?;
    let bytes = serde_json::to_vec_pretty(&portable).map_err(|e| err(e.to_string()))?;
    fs::write(path, bytes)?;
    Ok(())
}

/// Validate dimensions for legacy sheets and painted previews. For a Beauty
/// still use `forge_render::RenderOptions::preview_samples` with beauty=true.
pub fn validate_dimensions(w: u32, h: u32) -> Result<()> {
    forge_render::RenderOptions {
        width: w,
        height: h,
    }
    .preview_samples(false, None)
    .map(|_| ())
    .map_err(|e| err(e.to_string()))
}

#[cfg(test)]
mod tests {
    use super::*;
    fn command(json: &str) -> Command {
        serde_json::from_str(json).unwrap()
    }
    #[test]
    fn semantic_lamp_transaction() {
        let mut s = Session::new("Fixture");
        s.execute(command(
            r#"{"op":"create_part","id":"base","primitive":{"type":"box","size":[2,0.3,2]}}"#,
        ))
        .unwrap();
        s.execute(command(r#"{"op":"checkpoint","name":"base-only"}"#))
            .unwrap();
        let saved = Arc::clone(&s.scene);
        s.execute(command(r#"{"op":"create_part","id":"stem","parent":"base","primitive":{"type":"cylinder","radius":0.1,"height":2.0},"placement":{"type":"place_on_top_of","target":"base"}}"#)).unwrap();
        let stem = s.scene().part_world_bounds("stem").unwrap().unwrap();
        let base = s.scene().part_world_bounds("base").unwrap().unwrap();
        assert!((stem.min.y - base.max.y).abs() < 1e-5);
        assert!(s.telemetry().unwrap().overlap_warnings.is_empty());
        assert!(s.telemetry().unwrap().watertight);
        let failed=s.execute(command(r#"{"op":"transform_part","id":"base","placement":{"type":"flush_with","target":"stem"}}"#));
        assert!(failed.is_err());
        assert_eq!(s.scene().parts.len(), 2);
        s.execute(command(r#"{"op":"rollback","name":"base-only"}"#))
            .unwrap();
        assert!(Arc::ptr_eq(&s.scene, &saved));
        assert_eq!(s.scene().parts.len(), 1);
    }
    #[test]
    fn modifier_stack_and_socket_are_transactional() {
        let mut s = Session::new("Stack fixture");
        s.execute(command(
            r#"{"op":"create_part","id":"base","primitive":{"type":"box","size":[1,1,1]}}"#,
        ))
        .unwrap();
        s.execute(command(r#"{"op":"create_part","id":"part","parent":"base","primitive":{"type":"box","size":[0.2,0.2,0.2]}}"#)).unwrap();
        s.execute(command(r#"{"op":"set_socket","id":"base","name":"mount","socket":{"position":[0.25,0.5,0.0],"normal":[0,2,0]}}"#)).unwrap();
        s.execute(command(r#"{"op":"attach_part","child":"part","child_socket":"bottom","parent":"base","parent_socket":"mount"}"#)).unwrap();
        assert!(s.scene().parts[1]
            .transform
            .translation
            .abs_diff_eq(forge_core::Vec3::new(0.25, 0.6, 0.0), 1e-6));
        s.execute(command(r#"{"op":"add_modifier","id":"part","modifier":{"type":"array","count":3,"offset":[1,0,0]}}"#)).unwrap();
        assert_eq!(s.scene().parts[1].mesh.triangle_count(), 36);
        s.execute(command(r#"{"op":"checkpoint","name":"array"}"#))
            .unwrap();
        s.execute(command(
            r#"{"op":"add_modifier","id":"part","modifier":{"type":"weighted_normals"}}"#,
        ))
        .unwrap();
        assert_eq!(s.modifiers("part").len(), 2);
        s.execute(command(
            r#"{"op":"move_modifier","id":"part","from":1,"to":0}"#,
        ))
        .unwrap();
        s.execute(command(r#"{"op":"remove_modifier","id":"part","index":1}"#))
            .unwrap();
        assert_eq!(s.scene().parts[1].mesh.triangle_count(), 12);
        s.execute(command(r#"{"op":"rollback","name":"array"}"#))
            .unwrap();
        assert_eq!(s.scene().parts[1].mesh.triangle_count(), 36);
        assert_eq!(s.modifiers("part").len(), 1);
        assert!(s.sockets("base").unwrap().contains_key("mount"));
        assert!(s
            .execute(command(r#"{"op":"remove_modifier","id":"part","index":2}"#))
            .is_err());
        assert_eq!(s.scene().parts[1].mesh.triangle_count(), 36);
    }
}
