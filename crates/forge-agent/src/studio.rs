//! Lazy studio tool definitions, actual native GLB state, and deterministic
//! next calls. A separate editable archive preserves glTF channels and weights.
use crate::{
    diagnostic::{field, DiagnosticResult},
    err,
    mcp::{enum_of, integer_range, output_path, schema, string, tool, visible_tool},
    qa, transaction, uv, Session,
};
use forge_core::{
    AuthoredCurveClip, BakedPbr, CurveInterpolation, FloorContactConstraint, McpToolsetProfile,
    NextActionProposal, PaintLayer3D, PaintStroke3D, Result, RetopoConfig, Scene, Vec3,
};
use forge_io::{AnimatedGlb, EditablePaint, PaintLayerImage, TexturedPbrGlb, TexturedPbrPose};
use forge_render::RenderOptions;
use serde::{de::DeserializeOwned, Deserialize};
use serde_json::{json, Value};
use std::{path::Path, sync::Arc};

const MAX_EDITABLE_LAYERS: usize = 12;
const MAX_STROKES: usize = 64;
const MAX_DRAW_SAMPLES: usize = 256;
const MAX_AUTHORED_BINDINGS: usize = 256;

#[derive(Default)]
pub(crate) struct StudioState {
    imported: Option<AnimatedGlb>,
    paint: Option<PaintState>,
    authored: Option<Authored>,
    last_strip: Option<String>,
    // The archive remains non-destructive after the authoring Scene changes.
    source_revision: Option<u64>,
}

impl StudioState {
    pub(crate) fn protects_surfaces(&self) -> bool {
        self.imported.is_some() || self.paint.is_some() || self.authored.is_some()
    }
}
struct PaintState {
    rest: Arc<TexturedPbrGlb>,
    imported: EditablePaint,
    authored_layers: Vec<PaintLayer3D>,
    strokes: Vec<PaintStroke3D>,
    // Present after first successful painting or layer visibility edit.
    working: Option<BakedPbr>,
    stroke_images: Vec<PaintLayerImage>,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct Authored {
    clip: AuthoredCurveClip,
    #[serde(default)]
    contacts: Vec<FloorContactConstraint>,
}

fn box_schema() -> Value {
    json!({"type":"object","properties":{},"required":[],"additionalProperties":true})
}

fn strip_size() -> Value {
    let [min, max] = RenderOptions::STRIP_SIDE;
    integer_range(min, max)
}

pub(crate) fn append_schemas(profile: McpToolsetProfile, items: &mut Vec<Value>) {
    macro_rules! add {
        ($name:literal,$description:literal,$properties:expr,$required:expr) => {
            if visible_tool(profile, $name) {
                items.push(tool($name, $description, schema($properties, $required)));
            }
        };
    }
    add!("import_asset","Load an authorized session-local self-contained GLB. Preserve its native skins, clips, and images alongside a separate scene; return facts and heuristic tags.",json!({"path":string()}),&["path"]);
    add!("analyze_imported_mesh","Measure exact engine-space bounds, source topology, sampled thickness and native rig facts. Never confuses semantic guesses with geometric facts.",json!({"source":enum_of(&["scene","archive"])}),&[]);
    add!("auto_retopology","Produce editable mesh geometry for one part without replacing an imported rig. Give local joint positions or allow geometric detection.",json!({
        "part":string(),"path":string(),"config":box_schema(),
        "joints":{"type":"array","maxItems":64,"items":{"type":"array","minItems":3,"maxItems":3,"items":{"type":"number"}}}
    }),&["part","path"]);
    add!("paint_stroke_3d","Project one typed, world-metre rest-surface stroke onto imported texture charts. Provide an optional matching layer config; existing paint/rig is preserved.",json!({
        "stroke":box_schema(),"layer":box_schema(),"strict_rtx":{"type":"boolean"}
    }),&["stroke"]);
    add!("set_paint_layer","Set the blend, opacity, or visibility of an existing/pending paint layer; recompose from the preserved base coat.",json!({
        "layer":box_schema(),"strict_rtx":{"type":"boolean"}
    }),&["layer"]);
    add!(
        "render_painted_preview",
        "Render the composited PBR map at ≥640×480, maximum 4096 per side / 12 MP. Optional clip and time in seconds.",
        json!({
            "path":string(),"pose":schema(json!({"clip":string(),"time_seconds":{"type":"number","minimum":0}}),&["clip","time_seconds"]),
            "width":integer_range(RenderOptions::SHEET_MIN_SIZE[0],RenderOptions::PREVIEW_MAX_SIDE),
            "height":integer_range(RenderOptions::SHEET_MIN_SIZE[1],RenderOptions::PREVIEW_MAX_SIDE),"strict_rtx":{"type":"boolean"}
        }),
        &["path"]
    );
    add!("export_painted_glb","Publish a new self-contained GLB; preserve the imported rig/clips/skin and independently editable paint layers.",json!({"path":string()}),&["path"]);
    add!("set_animation_curves","Store a typed curve clip and optional Z-up floor contacts. Each target must exist in the active rig. Render a Stepped strip before Bezier edits.",json!({
        "clip":box_schema(),"contacts":{"type":"array","maxItems":16,"items":box_schema()}
    }),&["clip"]);
    let [min_samples, max_samples] = RenderOptions::STRIP_FRAMES;
    add!("render_animation_strip","2–12 strictly increasing clip times in seconds. Each frame is 96–1600 px per side; total at most 30 MP. Optional PNG sequence.",json!({
        "path":string(),"clip":string(),"source":enum_of(&["imported","authored"]),
        "times_s":{"type":"array","minItems":min_samples,"maxItems":max_samples,"uniqueItems":true,"items":{"type":"number","minimum":0}},
        "width":strip_size(),"height":strip_size(),"include_frames":{"type":"boolean"},"strict_rtx":{"type":"boolean"}
    }),&["path","times_s"]);
}

fn data<T: DeserializeOwned>(args: Value) -> Result<T> {
    serde_json::from_value(args).map_err(|e| err(format!("invalid studio arguments: {e}")))
}

fn write_json_new(root: &Path, name: &str, value: &impl serde::Serialize) -> Result<()> {
    let dest = uv::checked_new_output(root, name, "json")?;
    let temp = uv::OutputStage::new(root)?;
    let staged = temp.0.join("artifact.json");
    let out = std::io::BufWriter::new(std::fs::File::create(&staged)?);
    serde_json::to_writer_pretty(out, value).map_err(|e| err(e.to_string()))?;
    uv::publish_files(&[(staged, dest)])
}

fn origin(
    asset: &AnimatedGlb,
    scene: &Scene,
    rig: Option<&forge_core::RigDocument>,
) -> Result<forge_core::ImportedAssetReport> {
    let mut report = forge_geom::analyze_imported_mesh(scene, rig)?;
    // Native input accessors decide clip facts; editable reconstruction can
    // introduce resampling points not present in the imported asset.
    report.facts.clips = asset
        .clips()
        .iter()
        .map(|clip| forge_core::ImportedClipFacts {
            name: clip.name.clone(),
            duration_s: clip.end_seconds - clip.start_seconds,
            key_count: clip.key_count,
        })
        .collect();
    Ok(report)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Input {
    path: String,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Analyze {
    source: Option<String>,
}

fn load(args: Value, session: &mut Session, root: &Path) -> Result<Value> {
    let input: Input = data(args)?;
    let path = output_path(root, &input.path, &["glb"])?;
    let asset = forge_io::import_animated_glb(&path)?;
    let (scene, rig) = asset.scene_and_rig()?;
    let report = origin(&asset, &scene, rig.as_ref())?;
    let mut replacement = Session::from_scene(scene)?;
    replacement.toolset_profile = session.toolset_profile;
    replacement.plan_sequence = session.plan_sequence;
    replacement.revision = session.revision.saturating_add(1);
    replacement.studio.imported = Some(asset);
    replacement.studio.source_revision = Some(replacement.revision);
    *session = replacement;
    Ok(json!({"path":input.path,"report":report,"native_archive_preserved":true}))
}

pub fn retopologize_part(
    source: &Scene,
    id: &str,
    joints: &[Vec3],
    config: &RetopoConfig,
) -> Result<(Scene, Scene)> {
    let part = source
        .part(id)
        .ok_or_else(|| err(format!("unknown part {id:?}")))?;
    if joints.len() > 64 || joints.iter().any(|p| !p.is_finite()) || config.target_faces > 180_000 {
        return Err(err("invalid retopology joint locations or face budget"));
    }
    let result = forge_geom::auto_retopology(&part.mesh, joints, config)?;
    let before = super::transform_mesh(&part.mesh, source.world_matrix(id)?);
    let after = super::transform_mesh(&result, source.world_matrix(id)?);
    let sample = |mesh| Scene {
        name: format!("Retopology / {}", part.label),
        parts: vec![forge_core::Part {
            id: part.id.clone(),
            label: part.label.clone(),
            material: part.material.clone(),
            mesh,
            ..Default::default()
        }],
        ..Default::default()
    };
    Ok((sample(before), sample(after)))
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct RetopoArgs {
    part: String,
    path: String,
    #[serde(default)]
    config: RetopoConfig,
    #[serde(default)]
    joints: Vec<Vec3>,
}

fn active_archive(s: &StudioState) -> Result<&AnimatedGlb> {
    s.imported
        .as_ref()
        .ok_or_else(|| err("run import_asset with a session-local GLB first"))
}

fn prepare_paint(s: &mut StudioState) -> Result<&mut PaintState> {
    if s.paint.is_none() {
        let asset = active_archive(s)?;
        let rest = asset.render_frame(None)?;
        if rest.baked.width != rest.baked.height || rest.baked.width > 2048 {
            return Err(err(
                "interactive painting requires a square shared PBR atlas up to 2048 px",
            ));
        }
        let imported = asset.paint_layers()?.unwrap_or_else(|| EditablePaint {
            width: rest.baked.width,
            height: rest.baked.height,
            base_rgba: rest.baked.base_color.clone(),
            layers: vec![],
        });
        s.paint = Some(PaintState {
            rest: Arc::new(rest),
            imported,
            authored_layers: vec![],
            strokes: vec![],
            working: None,
            stroke_images: vec![],
        });
    }
    Ok(s.paint.as_mut().expect("paint surface prepared"))
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct StrokeArgs {
    stroke: PaintStroke3D,
    layer: Option<PaintLayer3D>,
    #[serde(default)]
    strict_rtx: bool,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PaintLayerArgs {
    layer: PaintLayer3D,
    #[serde(default)]
    strict_rtx: bool,
}

fn adjust_paint(
    state: &mut PaintState,
    layer: PaintLayer3D,
    stroke: Option<PaintStroke3D>,
    strict: bool,
) -> Result<Value> {
    layer.validate()?;
    if layer.id.len() > 80 || layer.id.chars().any(char::is_control) {
        return Err(err(
            "paint layer name must be printable and at most 80 bytes",
        ));
    }
    let persisted_slot = state
        .imported
        .layers
        .iter()
        .position(|l| l.layer.id == layer.id);
    if stroke.is_some() && persisted_slot.is_some() {
        return Err(err(
            "preserve loaded layer pixels: paint new strokes into a separate layer",
        ));
    }
    let mut authored_layers = state.authored_layers.clone();
    let mut strokes = state.strokes.clone();
    if let Some(stroke) = stroke {
        stroke.validate()?;
        if stroke.samples.len() > MAX_DRAW_SAMPLES || strokes.len() >= MAX_STROKES {
            return Err(err(
                "paint budget: up to 256 samples per stroke and 64 strokes",
            ));
        }
        strokes.push(stroke);
    }
    let previous = if let Some(i) = persisted_slot {
        Some(std::mem::replace(
            &mut state.imported.layers[i].layer,
            layer,
        ))
    } else {
        if let Some(item) = authored_layers.iter_mut().find(|l| l.id == layer.id) {
            *item = layer;
        } else {
            if state.imported.layers.len() + authored_layers.len() >= MAX_EDITABLE_LAYERS {
                return Err(err("paint layer budget is 12 total"));
            }
            authored_layers.push(layer);
        }
        None
    };
    let result = (|| {
        let mut maps = state.rest.baked.clone();
        maps.base_color = forge_io::composite_paint_layers(&state.imported, None)?;
        let tracked_pixels = if strokes.is_empty() {
            None
        } else {
            Some(forge_render::paint_stroke_3d(
                &state.rest.scene,
                &mut maps,
                &authored_layers,
                &strokes,
                strict,
            )?)
        };
        Ok((maps, tracked_pixels))
    })();
    let (maps, result) = match result {
        Ok(ok) => ok,
        Err(e) => {
            if let (Some(i), Some(prev)) = (persisted_slot, previous) {
                state.imported.layers[i].layer = prev;
            }
            return Err(e);
        }
    };
    let mut reply = json!({"layers":authored_layers,"saved_layers":state.imported.layers.iter()
        .map(|x|&x.layer).collect::<Vec<_>>(),"stroke_count":strokes.len(),"geometry_mutated":false,
        "stroke_reported":false});
    state.stroke_images = if let Some(report) = result {
        if report.layer_pixels.len() != authored_layers.len() {
            if let (Some(i), Some(prev)) = (persisted_slot, previous) {
                state.imported.layers[i].layer = prev;
            }
            return Err(err("renderer returned wrong paint layer count"));
        }
        reply["stroke_reported"] = json!(true);
        reply["adapter"] = json!(report.adapter);
        reply["stroke_ms"] = json!(report.stroke_ms);
        reply["touched_texels"] = json!(report.touched);
        reply["total_ms"] = json!(report.total_ms);
        authored_layers
            .iter()
            .cloned()
            .zip(report.layer_pixels)
            .map(|(layer, rgba)| PaintLayerImage { layer, rgba })
            .collect()
    } else {
        vec![]
    };
    state.authored_layers = authored_layers;
    state.strokes = strokes;
    state.working = Some(maps);
    Ok(reply)
}

fn paint(args: Value, s: &mut StudioState) -> Result<Value> {
    let StrokeArgs {
        stroke,
        layer,
        strict_rtx,
    } = data(args)?;
    let state = prepare_paint(s)?;
    let layer = layer
        .or_else(|| {
            state
                .authored_layers
                .iter()
                .find(|l| l.id == stroke.layer)
                .cloned()
        })
        .unwrap_or_else(|| PaintLayer3D {
            id: stroke.layer.clone(),
            ..Default::default()
        });
    if layer.id != stroke.layer {
        return Err(err("stroke and layer ids must match"));
    }
    adjust_paint(state, layer, Some(stroke), strict_rtx)
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PaintedPreview {
    path: String,
    pose: Option<TexturedPbrPose>,
    width: Option<u32>,
    height: Option<u32>,
    #[serde(default)]
    strict_rtx: bool,
}
pub(crate) fn render_paint(
    args: Value,
    s: &mut StudioState,
    root: &Path,
) -> DiagnosticResult<Value> {
    let p: PaintedPreview = data(args)?;
    let width = p.width.unwrap_or(1024);
    let height = p.height.unwrap_or(768);
    RenderOptions { width, height }.preview_samples(false, None)?;
    if p.pose
        .as_ref()
        .is_some_and(|pose| !pose.time_seconds.is_finite() || pose.time_seconds < 0.)
    {
        return Err(field(
            "render.pose_time",
            "/pose/time_seconds",
            "invalid clip time",
            "Use finite, nonnegative seconds inside the selected clip.",
        ));
    }
    let dest = uv::checked_new_output(root, &p.path, "png")?;
    let asset = active_archive(s)?;
    let (scene, tangents) = asset.viewport_frame(p.pose.as_ref())?;
    let state = prepare_paint(s)?;
    let maps = state.working.as_ref().unwrap_or(&state.rest.baked);
    let stage = uv::OutputStage::new(root)?;
    let staged = stage.0.join("image.png");
    let adapter = forge_render::render_textured_frame_on(
        &scene,
        &tangents,
        maps,
        &staged,
        &forge_render::RenderOptions { width, height },
        p.strict_rtx.then_some((0x10de, "RTX 4060")),
    )?;
    uv::publish_files(&[(staged, dest)])?;
    Ok(json!({"path":p.path,"pose":p.pose,"adapter":adapter,"frame":[width,height]}))
}

fn export(args: Value, s: &StudioState, root: &Path) -> Result<Value> {
    let Input { path } = data(args)?;
    let dest = uv::checked_new_output(root, &path, "glb")?;
    let stage = uv::OutputStage::new(root)?;
    let staged = stage.0.join("painted.glb");
    let mut asset = forge_io::decode_animated_glb(&active_archive(s)?.encode()?)?;
    if let Some(state) = s.paint.as_ref().filter(|p| p.working.is_some()) {
        let mut layers = state.imported.layers.clone();
        layers.extend(state.stroke_images.iter().cloned());
        asset.set_paint_layers(
            state.imported.base_rgba.clone(),
            layers,
            state.working.as_ref().expect("work maps selected"),
        )?;
    }
    if let Some(authored) = &s.authored {
        asset.add_authored_clip(authored.clip.clone())?;
    }
    forge_io::export_animated_glb(&asset, &staged)?;
    uv::publish_files(&[(staged, dest)])?;
    Ok(
        json!({"path":path,"joints":asset.joint_count(),"imported_clips":asset.clips().len(),
        "paint_layers":s.paint.as_ref().map_or(0,|p|p.imported.layers.len()+p.stroke_images.len())}),
    )
}

fn with_rig<T>(
    session: &Session,
    f: impl FnOnce(&forge_core::RigDocument) -> Result<T>,
) -> Result<T> {
    if let Some(a) = &session.active_rig {
        return f(&a.document);
    }
    let (_, rig) = active_archive(&session.studio)?.scene_and_rig()?;
    f(rig
        .as_ref()
        .ok_or_else(|| err("provide a bound skeleton to author curves"))?)
}
fn set_curves(args: Value, session: &mut Session) -> Result<Value> {
    let project: Authored = data(args)?;
    if project.clip.name.trim().is_empty()
        || project.clip.name.len() > 96
        || project.clip.duration_s <= 0.
        || !project.clip.duration_s.is_finite()
        || project.clip.bindings.is_empty()
        || project.clip.bindings.len() > MAX_AUTHORED_BINDINGS
        || project.contacts.len() > 16
        || project
            .clip
            .bindings
            .iter()
            .any(|b| b.curve.keys.len() > 1024)
    {
        return Err(err(
            "invalid clip duration, binding/key count or floor contacts",
        ));
    }
    for b in &project.clip.bindings {
        b.curve.validate()?;
        if b.curve
            .keys
            .iter()
            .any(|k| k.time_s < 0. || k.time_s > project.clip.duration_s)
        {
            return Err(err("curve keys must lie within clip duration"));
        }
    }
    for contact in &project.contacts {
        contact.validate()?;
    }
    with_rig(session, |doc| {
        forge_geom::sample_authored_clip_scene(doc, &project.clip, &project.contacts, 0.)?;
        Ok(())
    })?;
    let result = json!({"clip":project.clip.name,"duration_s":project.clip.duration_s,
        "curves":project.clip.bindings.len(),"contacts":project.contacts.len()});
    session.studio.authored = Some(project);
    session.studio.last_strip = None;
    Ok(result)
}

#[derive(Deserialize, Default)]
#[serde(rename_all = "snake_case")]
enum StripSource {
    Imported,
    #[default]
    Authored,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct StripArgs {
    path: String,
    clip: Option<String>,
    #[serde(default)]
    source: StripSource,
    times_s: Vec<f32>,
    width: Option<u32>,
    height: Option<u32>,
    #[serde(default)]
    include_frames: bool,
    #[serde(default)]
    strict_rtx: bool,
}
fn frame_interval(times: &[f32], start: f32, end: f32) -> DiagnosticResult<()> {
    if let Some((index, _)) = times
        .iter()
        .enumerate()
        .find(|(_, t)| !(start..=end).contains(*t))
    {
        return Err(field(
            "render.clip_time",
            format!("/times_s/{index}"),
            format!("sample lies outside the selected clip ({start}..={end} s)"),
            "Use ordered times within this interval. No poses were sampled.",
        ));
    }
    Ok(())
}

pub(crate) fn strip(args: Value, session: &mut Session, root: &Path) -> DiagnosticResult<Value> {
    let p: StripArgs = data(args)?;
    let size = (p.width.unwrap_or(512), p.height.unwrap_or(384));
    RenderOptions {
        width: size.0,
        height: size.1,
    }
    .preview_strip(p.times_s.len())?;
    for (index, &time) in p.times_s.iter().enumerate() {
        if !time.is_finite() || time < 0. || (index > 0 && p.times_s[index - 1] >= time) {
            return Err(field("render.strip_time",format!("/times_s/{index}"),
                "strip times must be finite, nonnegative and strictly increasing",
                "Use seconds, not frame numbers. Adjacent times must remain distinct at f32 precision."));
        }
    }
    let dest = uv::checked_new_output(root, &p.path, "png")?;
    let frame_dir = dest.with_extension("frames");
    if p.include_frames && frame_dir.symlink_metadata().is_ok() {
        return Err(field(
            "render.frame_directory",
            "/path",
            "frame sequence name is already used",
            "Choose an unused output base name, or omit include_frames.",
        ));
    }
    let (clip, frames) = match p.source {
        StripSource::Authored => {
            let auth = session
                .studio
                .authored
                .as_ref()
                .ok_or_else(|| err("call set_animation_curves first"))?;
            if p.clip.as_ref().is_some_and(|n| n != &auth.clip.name) {
                return Err(field(
                    "render.clip_name",
                    "/clip",
                    "unknown authored clip",
                    "Omit clip to sample the current authored clip.",
                ));
            }
            frame_interval(&p.times_s, 0., auth.clip.duration_s)?;
            (
                auth.clip.name.clone(),
                with_rig(session, |doc| {
                    p.times_s
                        .iter()
                        .map(|&t| {
                            forge_geom::sample_authored_clip_scene(
                                doc,
                                &auth.clip,
                                &auth.contacts,
                                t,
                            )
                        })
                        .collect::<Result<Vec<_>>>()
                })?,
            )
        }
        StripSource::Imported => {
            let asset = active_archive(&session.studio)?;
            let clip = p
                .clip
                .as_ref()
                .and_then(|n| asset.clips().iter().find(|c| &c.name == n))
                .or_else(|| {
                    if p.clip.is_none() {
                        asset.clips().first()
                    } else {
                        None
                    }
                })
                .ok_or_else(|| {
                    field(
                        "render.clip_name",
                        "/clip",
                        "unknown imported clip",
                        "Name an existing imported clip or omit clip to use the first.",
                    )
                })?;
            frame_interval(&p.times_s, clip.start_seconds, clip.end_seconds)?;
            let scenes = p
                .times_s
                .iter()
                .map(|&time_seconds| {
                    asset
                        .viewport_frame(Some(&TexturedPbrPose {
                            clip: clip.name.clone(),
                            time_seconds,
                        }))
                        .map(|p| p.0)
                })
                .collect::<Result<Vec<_>>>()?;
            (clip.name.clone(), scenes)
        }
    };
    let floor_minima_m = frames
        .iter()
        .map(|f| transaction::ground_minima(f).map(|m| m.values().copied().reduce(f32::min)))
        .collect::<Result<Vec<_>>>()?;
    let stage = uv::OutputStage::new(root)?;
    let staged = stage.0.join("strip.png");
    let report =
        forge_render::render_animation_strip(&frames, &staged, size.0, size.1, p.strict_rtx)?;
    let mut pending = vec![(staged.clone(), dest)];
    if p.include_frames {
        std::fs::create_dir(&frame_dir)?;
        for i in 0..frames.len() {
            let name = format!("frame_{:02}.png", i + 1);
            pending.push((
                staged.with_extension("frames").join(&name),
                frame_dir.join(name),
            ));
        }
    }
    if let Err(e) = uv::publish_files(&pending) {
        if p.include_frames {
            let _ = std::fs::remove_dir(&frame_dir);
        }
        return Err(e.into());
    }
    session.studio.last_strip = Some(clip.clone());
    Ok(
        json!({"path":p.path,"clip":clip,"times_s":p.times_s,"frame_count":frames.len(),"frame":[size.0,size.1],
        "adapter":report.adapter,"frame_ms":report.frame_ms,"total_ms":report.total_ms,
        "floor_minimum_engine_y_m":floor_minima_m,"sequence_written":p.include_frames}),
    )
}

pub(crate) fn run(name: &str, args: Value, session: &mut Session, root: &Path) -> Result<Value> {
    match name {
        "import_asset" => load(args, session, root),
        "analyze_imported_mesh" => {
            let got: Analyze = data(args)?;
            let report = match got.source.as_deref() {
                None | Some("scene") => {
                    let r = session.active_rig.as_ref().map(|r| &r.document);
                    if r.is_none() && session.studio.source_revision == Some(session.revision()) {
                        let asset = active_archive(&session.studio)?;
                        let (_, rig) = asset.scene_and_rig()?;
                        origin(asset, session.scene(), rig.as_ref())?
                    } else {
                        forge_geom::analyze_imported_mesh(session.scene(), r)?
                    }
                }
                Some("archive") => {
                    let asset = active_archive(&session.studio)?;
                    let (scene, rig) = asset.scene_and_rig()?;
                    origin(asset, &scene, rig.as_ref())?
                }
                _ => return Err(err("source must be scene or archive")),
            };
            serde_json::to_value(report).map_err(|e| err(e.to_string()))
        }
        "auto_retopology" => {
            let p: RetopoArgs = data(args)?;
            let (_, after) = retopologize_part(session.scene(), &p.part, &p.joints, &p.config)?;
            write_json_new(root, &p.path, &after)?;
            let mesh = &after.parts[0].mesh;
            Ok(
                json!({"part":p.part,"path":p.path,"triangles":mesh.triangle_count(),
                "quads":mesh.faces.iter().filter(|f|f.len()==4).count(),
                "watertight":forge_geom::is_watertight(mesh),"scene_mutated":false,
                "source_rig_not_rebound":true}),
            )
        }
        "paint_stroke_3d" => paint(args, &mut session.studio),
        "set_paint_layer" => {
            let p: PaintLayerArgs = data(args)?;
            adjust_paint(
                prepare_paint(&mut session.studio)?,
                p.layer,
                None,
                p.strict_rtx,
            )
        }
        "export_painted_glb" => export(args, &session.studio, root),
        "set_animation_curves" => set_curves(args, session),
        _ => Err(err("unknown studio command")),
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Propose {
    focus: Option<String>,
    part: Option<String>,
    camera: Option<String>,
    aspect_ratio: Option<f32>,
    min_wall_m: Option<f32>,
}
fn proposal(name: &str, args: Value, rationale: &str) -> Result<Value> {
    let typed = NextActionProposal {
        tool: name.into(),
        arguments: serde_json::from_value(args).map_err(|e| err(e.to_string()))?,
        rationale: rationale.into(),
    };
    serde_json::to_value(typed).map_err(|e| err(e.to_string()))
}
fn shape_sample(path: &str, clip: &str, source: &str, first: f32, last: f32) -> Value {
    // Samples are chronological and reproducible. Do not invent a duration
    // when the imported clip has no usable time interval.
    let times = (0..6)
        .map(|i| {
            if i == 5 {
                last
            } else {
                first + (last - first) * i as f32 / 5.
            }
        })
        .collect::<Vec<_>>();
    json!({"path":path,"clip":clip,"source":source,"times_s":times})
}
/// Request a real bounded CPU measurement only on the explicit exposure path.
/// Normal action discovery and geometric critique never read textures.
pub(crate) fn compare_exposure(
    mut args: Value,
    session: &Session,
    recorder: &mut crate::mcp::frame::Recorder<'_>,
) -> crate::DiagnosticResult<Value> {
    use crate::diagnostic::field;
    if args.get("min_wall_m").is_some() {
        return Err(field(
            "exposure.options",
            "/min_wall_m",
            "wall thickness is not an exposure option",
            "Omit min_wall_m or use focus: wall_thickness separately.",
        ));
    }
    let invalid = || {
        field(
            "exposure.request",
            "",
            "invalid exposure comparison",
            "Use focus: exposure, optionally camera, part and aspect_ratio. Omit unset fields.",
        )
    };
    let include_image = match args
        .as_object_mut()
        .and_then(|obj| obj.remove("include_image"))
    {
        None => false,
        Some(v) => v.as_bool().ok_or_else(|| {
            field(
                "exposure.image",
                "/include_image",
                "include_image must be a boolean",
                "Use true for the selected exposure PNG, or omit for measurements only.",
            )
        })?,
    };
    if args
        .as_object()
        .is_some_and(|obj| obj.values().any(Value::is_null))
    {
        return Err(invalid());
    }
    let request: Propose = serde_json::from_value(args).map_err(|_| invalid())?;
    let (mut study, mut env) = recorder
        .exposure(
            session.scene(),
            request.camera.as_deref(),
            request.aspect_ratio,
            request.part.as_deref(),
            include_image,
        )
        .map_err(|mut e| {
            if e.detail.path == "/focus_part" {
                e.detail.path = "/part".into();
            }
            e
        })?;
    let revision = session.revision();
    let mut call =
        json!({"if_revision":revision,"aspect_ratio":request.aspect_ratio.unwrap_or(4./3.)});
    if let Some(id) = request.part {
        call["focus_part"] = id.into();
    }
    if let Some(camera) = request.camera {
        call["camera"] = camera.into();
    }
    let (name, why) = if study["state"] == "review" {
        let bad = || {
            field(
                "exposure.report",
                "",
                "incomplete exposure measurement",
                "Inspect the frame before editing.",
            )
        };
        let before = env.exposure;
        let after = study["selected"]["exposure"].as_f64().ok_or_else(bad)? as f32;
        env.exposure = after;
        env.validate()?;
        let mut value = json!(env);
        value
            .as_object_mut()
            .ok_or_else(bad)?
            .retain(|_, v| !v.is_null());
        call["commands"] = json!([{"op":"set_environment","environment":value}]);
        call["review_only"] = true.into();
        call["frame"] = "image".into();
        ("plan_scene_edit",format!("Compare {before} EV with {after} EV: median luma {} → {}. Review the whole image for intentional shadows and bright materials. No edit was applied.",
            study["baseline"]["luma8"]["p50"],study["selected"]["luma8"]["p50"]))
    } else {
        call["view"] = "frame".into();
        call["include_image"] = true.into();
        let reason=match study["state"].as_str(){
            Some("not_visible")=>"No frontmost pixels to meter. Check the view or occluders before changing exposure.",
            Some("too_few_pixels")=>"Fewer than 32 visible pixels. Check a closer view before changing exposure.",
            Some("no_safe_gain")=>"No tested exposure improved the target within the full-frame clipping guard. Check lighting and materials.",
            _=>"No strong exposure warning in the measured region. Inspect the frame before changing the lighting."
        };
        ("inspect_scene", reason.to_string())
    };
    let mut result = proposal(name, call, &why)?;
    study["revision"] = revision.into();
    study["read_only"] = true.into();
    study["method"]="One CPU Beauty pass; reapply AgX and lens blur at up to ±1, 2 and 4 EV. Meter frontmost pixels only. No geometry or lighting edits.".into();
    result["exposure"] = study;
    Ok(result)
}

/// Compare geometry only. The returned action inspects a camera; it does
/// not move a part, replace a camera, create a pending edit or read an asset.
pub(crate) fn compare_visibility(args: Value, session: &Session) -> crate::DiagnosticResult<Value> {
    use crate::diagnostic::field;
    use forge_render::CameraVisibility;
    if args.get("min_wall_m").is_some() {
        return Err(field(
            "visibility.options",
            "/min_wall_m",
            "wall thickness is not a visibility option",
            "Omit min_wall_m, or use focus: wall_thickness for a separate inspection.",
        ));
    }
    if args
        .as_object()
        .is_some_and(|m| m.values().any(Value::is_null))
    {
        return Err(field(
            "visibility.request",
            "",
            "null is not a visibility option",
            "Omit unset fields.",
        ));
    }
    let request: Propose = serde_json::from_value(args).map_err(|_| {
        field(
        "visibility.request","","invalid camera comparison",
        "Set focus: visibility, part: an exact part ID, and optionally camera and aspect_ratio.")
    })?;
    let Some(id) = request.part.as_deref() else {
        return Err(field(
            "visibility.part",
            "/part",
            "visibility requires one part",
            "Use an exact mesh ID from inspect_scene with view: parts.",
        ));
    };
    let scene = session.scene();
    let baseline = request.camera.as_deref();
    crate::mcp::frame::validate_view(scene, baseline, request.aspect_ratio, Some(id)).map_err(
        |mut e| {
            if e.detail.path == "/focus_part" {
                e.detail.path = "/part".into();
            }
            e
        },
    )?;
    let aspect = request.aspect_ratio.unwrap_or(4. / 3.);
    let observations =
        forge_render::probe_part_cameras(scene, baseline, aspect, id).map_err(|_| {
            field(
                "visibility.probe",
                "",
                "could not measure the requested camera set",
                "Check camera geometry and simplify to at most 4096 parts and 350000 triangles.",
            )
        })?;

    // Reward visible pixels, then completeness. Framing against the edge
    // halves this score. Cross-products avoid platform-dependent float ties;
    // counts are <= 256² so all products fit in u64. Keep the baseline on
    // ties. If nothing is visible, inspect the largest hidden silhouette.
    let score = |v: &CameraVisibility| {
        let n = v.visible_pixels as u64;
        let d = v.projected_pixels.max(1) as u64;
        (n * (n + d) * if v.touches_edge { 1 } else { 2 }, d)
    };
    let prefer = |a: &CameraVisibility, b: &CameraVisibility| {
        if a.visible_pixels == 0 && b.visible_pixels == 0 {
            return a.projected_pixels > b.projected_pixels;
        }
        let (an, ad) = score(a);
        let (bn, bd) = score(b);
        an * bd > bn * ad
    };
    let first = observations.first().ok_or_else(|| {
        field(
            "visibility.empty",
            "",
            "no view could be measured",
            "Inspect camera settings and scene bounds.",
        )
    })?;
    let selected = observations.iter().skip(1).fold(first, |best, candidate| {
        if prefer(candidate, best) {
            candidate
        } else {
            best
        }
    });
    let mut call = json!({"view":"frame","focus_part":id,"include_image":true,
        "aspect_ratio":aspect,"if_revision":session.revision()});
    if let Some(name) = &selected.camera {
        call["camera"] = json!(name);
    }
    let reason = if selected.visible_pixels == 0 {
        "No tested view showed this part at pixel centres. Review the most informative silhouette before editing.".to_string()
    } else {
        format!("{} of {} in-frame part pixels are frontmost in this view, versus {} of {} at the baseline. Check its appearance before editing.",
            selected.visible_pixels,selected.projected_pixels,first.visible_pixels,first.projected_pixels)
    };
    let mut result = proposal("inspect_scene", call, &reason)?;
    let row = |v: &CameraVisibility| {
        json!({
            "camera":v.camera,"state":v.focus["state"],"visible_pixels":v.visible_pixels,
            "projected_pixels":v.projected_pixels,"touches_edge":v.touches_edge,
            "first_blocker":v.focus["blockers"][0],
        })
    };
    result["visibility"] = json!({
        "method":"Frontmost geometry only, 256 px long side. Score = visible pixels × (1 + in-frame visible fraction), halved at a frame edge. No lighting or opacity test.",
        "revision": session.revision(),"read_only":true,
        "tested_views":observations.len(),"omitted_views":scene.cameras.len().saturating_sub(observations.len()),
        "baseline":row(first),"selected":row(selected),
    });
    Ok(result)
}

pub(crate) fn propose(args: Value, session: &Session) -> Result<Value> {
    let p: Propose = data(args)?;
    if let Some(guard) = session.recovery.as_ref() {
        if let Some((batch, reason)) = guard.correction(session.scene())? {
            return proposal("plan_scene_edit", json!({"commands":batch}), reason);
        }
    }
    let name = p.part.as_deref();
    let scene = session.scene();
    if name.is_some_and(|id| scene.part(id).is_none()) {
        return Err(err("unknown part"));
    }
    let review = |focus| {
        crate::critique::inspect(
            session,
            crate::critique::Options {
                focus,
                part: name,
                camera: p.camera.as_deref(),
                aspect_ratio: p.aspect_ratio,
                min_wall_m: p.min_wall_m,
                protect_surfaces: session.active_rig.is_some()
                    || session.studio.protects_surfaces(),
            },
        )
    };
    match p.focus.as_deref() {
        Some(focus @ ("lighting"|"framing"|"composition"|"visual"|"wall_thickness"))=>{
            if let Some((tool,args,reason)) = review(Some(focus))?.next() {
                return proposal(tool,args,&reason)
            }
            return proposal("inspect_scene",json!({}),"No safe automatic correction for this focus. Inspect the authored scene and a render before further editing.");
        }
        Some("paint") => {
            let visible = scene
                .parts
                .iter()
                .filter(|m| !m.mesh.faces.is_empty())
                .filter(|m| name.is_none_or(|n| n == m.id))
                .min_by_key(|m| &m.id);
            if let Some(part) = visible {
                if part.mesh.uvs.len() != part.mesh.positions.len() {
                    return proposal("uv_unwrap",json!({"part":part.id,"width":2048,"height":2048,"padding":4}),
                        "The part lacks full UV coverage; generate a padded atlas before painting across seams.");
                }
                if let Some(work) = &session.studio.paint {
                    let layers = &work.authored_layers;
                    if layers.is_empty() {
                        return proposal("set_paint_layer",json!({"layer":PaintLayer3D::default()}),
                            "Use a nondestructive base-coat layer before cavity and worn highlights.");
                    }
                    return proposal("render_painted_preview",json!({"path":"paint-seam-check.png","width":1024,"height":768}),
                        "Check the composite silhouette and seams in the actual texture before adding more strokes.");
                }
                return proposal("inspect_spatial",json!({"query":{"type":"sample_surface","part":part.id,"count":24}}),
                    "Sample actual 3D surface points and normals; use them to keep brush strokes on the surface across seams.");
            }
            return proposal(
                "inspect_scene",
                json!({}),
                "No paintable mesh part is loaded.",
            );
        }
        Some("animation") => {
            if let Some(auth) = &session.studio.authored {
                let held = auth
                    .clip
                    .bindings
                    .iter()
                    .flat_map(|b| b.curve.keys.iter())
                    .all(|k| k.interpolation == CurveInterpolation::Stepped);
                if held && session.studio.last_strip.as_ref() == Some(&auth.clip.name) {
                    let mut spline = auth.clone();
                    for b in &mut spline.clip.bindings {
                        for key in &mut b.curve.keys {
                            key.interpolation = CurveInterpolation::Bezier;
                        }
                    }
                    return proposal("set_animation_curves",json!({"clip":spline.clip,"contacts":spline.contacts}),
                        "Stepped poses have been rendered. If visually accepted, start Bezier splining without changing their authored key times.");
                }
                return proposal("render_animation_strip",shape_sample("animation-timing-check.png",&auth.clip.name,
                    "authored",0.,auth.clip.duration_s),"Check anticipation, landing, overshoot and settle with timed samples before further timing edits.");
            }
            if let Some(c) = session
                .studio
                .imported
                .as_ref()
                .and_then(|a| a.clips().iter().find(|c| c.end_seconds > c.start_seconds))
            {
                return proposal(
                    "render_animation_strip",
                    shape_sample(
                        "imported-timing-check.png",
                        &c.name,
                        "imported",
                        c.start_seconds,
                        c.end_seconds,
                    ),
                    "Inspect the measured time span before changing the imported motion.",
                );
            }
            return proposal(
                "inspect_scene",
                json!({}),
                "No clip is authored or imported yet; confirm the skeleton first.",
            );
        }
        None | Some("geometry") => {}
        _ => return Err(err("focus must be geometry, paint, animation, visual, lighting, framing, composition or wall_thickness")),
    }
    let minima = transaction::ground_minima(scene)?;
    if let Some((id, m)) = minima
        .iter()
        .filter(|(id, m)| {
            name.is_none_or(|n| n == id.as_str()) && **m < -transaction::FLOOR_TOLERANCE_M
        })
        .min_by(|a, b| a.1.total_cmp(b.1).then_with(|| a.0.cmp(b.0)))
    {
        let part = scene.part(id).expect("ground minimum is from a part");
        let mut local = part.transform;
        let y = Vec3::Y * (-m + transaction::FLOOR_TOLERANCE_M);
        local.translation += if let Some(parent) = &part.parent {
            scene.world_matrix(parent)?.inverse().transform_vector3(y)
        } else {
            y
        };
        return proposal("plan_scene_edit",json!({"commands":[{"op":"transform_part","id":id,"transform":local}]}),
            "Raise the lowest penetrating part just above the measured floor; preview it transactionally before committing.");
    }
    let telemetry = session.telemetry()?;
    let diagnostics = qa::summarize(scene, &telemetry);
    if let Some(w) = diagnostics
        .clipping_warnings
        .iter()
        .filter(|w| name.is_none_or(|n| w.parts.iter().any(|i| i == n)))
        .min_by(|a, b| a.parts.cmp(&b.parts))
    {
        let mut call = w.suggested_fix_commands[0]["arguments"].clone();
        call["op"] = json!("transform_part");
        return proposal("plan_scene_edit",json!({"commands":[call]}),
            "A positive-volume collision was measured. Preview the minimal-axis separation, rather than applying it directly.");
    }
    if let Some(w) = diagnostics
        .topology_warnings
        .iter()
        .filter(|w| name.is_none_or(|n| w.parts.iter().any(|i| i == n)))
        .min_by(|a, b| a.parts.cmp(&b.parts))
    {
        return proposal("auto_retopology",json!({"part":w.parts[0],"path":"retopology-candidate.json",
            "config":{"target_faces":1024,"preserve_joint_loops":true}}),
            "The part has open or non-manifold edges; attempt a retopology candidate without replacing the source.");
    }
    proposal(
        "inspect_scene",
        json!({}),
        "No prioritized floor, overlap, or invalid-topology warning was found.",
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn proposal_is_deterministic_actionable_and_read_only() {
        let mut session = Session::new("proposal");
        session
            .execute(
                serde_json::from_value(json!({"op":"create_part","id":"a",
            "primitive":{"type":"box","size":[1,1,1]}}))
                .unwrap(),
            )
            .unwrap();
        let a = propose(json!({}), &session).unwrap();
        let b = propose(json!({}), &session).unwrap();
        assert_eq!(a, b);
        assert_eq!(a["tool"], "plan_scene_edit");
        assert!(transaction::execute(a["arguments"].clone(), &mut session).is_ok());
        assert_eq!(session.revision(), 1);
    }
}
