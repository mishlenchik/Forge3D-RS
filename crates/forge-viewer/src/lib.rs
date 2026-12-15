//! Forge3D-RS native preview, using winit and egui via eframe.
pub mod live;
mod live_ring;
mod raster;

use eframe::egui::{self, Color32, Pos2, RichText, Sense, Stroke, TextureHandle, Vec2};
use forge_core::{BakedPbr, ForgeError, Result, Scene, SculptDocument, Vec3};
use forge_io::{AnimatedGlb, EditablePaint, TexturedPbrPose};
use notify::{Event, EventKind, RecommendedWatcher, RecursiveMode, Watcher};
use raster::{Aov, Atlas, Camera, Mode, World};
use std::{
    fs,
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    time::{Duration, Instant, SystemTime},
};

pub type ReloadScene = fn(&Path) -> Result<Scene>;
pub type ReloadDocument = fn(&Path) -> Result<SculptDocument>;

#[derive(Clone, Copy)]
enum Loader {
    Scene(ReloadScene),
    Document(ReloadDocument),
}
impl Loader {
    fn read(self, path: &Path) -> Result<SculptDocument> {
        match self {
            Self::Scene(parser) => Ok(SculptDocument {
                scene: parser(path)?,
                ..SculptDocument::default()
            }),
            Self::Document(parser) => parser(path),
        }
    }
}
fn error(e: impl std::fmt::Display) -> ForgeError {
    ForgeError(e.to_string())
}

/// Open an exported model, sculpt GLB, or expanded Scene/SculptDocument JSON.
pub fn preview(path: &Path) -> Result<()> {
    let is_glb = path
        .extension()
        .and_then(|v| v.to_str())
        .is_some_and(|v| v.eq_ignore_ascii_case("glb"));
    if let Some(asset) = is_glb
        .then(|| forge_io::import_animated_glb(path).ok())
        .flatten()
    {
        if !asset.clips().is_empty()
            || asset.has_viewport_textures()
            || asset.paint_layers()?.is_some()
        {
            return run(Studio::new_take(path.to_owned(), Take::new(asset)?)?);
        }
    }
    preview_document(path, forge_io::import_document(path)?, None)
}
/// Save the same interactive Studio shading or AOV as a GLB viewport texture,
/// without requiring a native window. This is not the full scene-light renderer.
pub fn snapshot(path: &Path, output: &Path, mode: &str, camera: Option<&str>) -> Result<()> {
    snapshot_with_budget(path, output, mode, camera, None).map(|_| ())
}

/// Render a transient, camera-prioritized GLB meshlet view. Without a budget
/// this is the same original geometry and draw order as [snapshot].
pub fn snapshot_with_budget(
    path: &Path,
    output: &Path,
    mode: &str,
    camera: Option<&str>,
    budget: Option<usize>,
) -> Result<Option<forge_io::ViewportBudget>> {
    if budget == Some(0) {
        return Err(error("triangle budget must be positive"));
    }
    if !output
        .extension()
        .is_some_and(|s| s.eq_ignore_ascii_case("png"))
    {
        return Err(error("viewport snapshots require a .png output"));
    }
    let mode = match mode {
        "beauty"=>Mode::Studio,
        "clay"=>Mode::Clay,
        "wireframe"=>Mode::Wire,
        "curvature"=>Mode::Curvature,
        "albedo"=>Mode::Aov(Aov::Albedo),
        "normal"=>Mode::Aov(Aov::WorldNormal),
        "depth"=>Mode::Aov(Aov::Depth),
        "roughness"=>Mode::Aov(Aov::Roughness),
        "metallic"=>Mode::Aov(Aov::Metallic),
        "occlusion"=>Mode::Aov(Aov::Occlusion),
        "emission"=>Mode::Aov(Aov::Emission),
        _=>return Err(error("expected beauty, clay, wireframe, curvature, albedo, normal, depth, roughness, metallic, occlusion or emission")),
    };
    let take = Take::new(forge_io::import_animated_glb(path)?)?;
    let (scene, tangents) = take.geometry_source()?;
    let bounds = World::scene_bounds(&scene)?;
    let lens = match camera {
        Some(name) => scene
            .cameras
            .iter()
            .find(|c| c.name == name)
            .and_then(Camera::from_lens)
            .ok_or_else(|| error(format!("unknown camera {name:?}")))?,
        None => scene
            .cameras
            .first()
            .and_then(Camera::from_lens)
            .unwrap_or_else(|| Camera::fit(bounds)),
    };
    let mut hierarchy = budget
        .map(|_| forge_io::ViewportMeshlets::new(&scene))
        .transpose()?;
    let cut = match (hierarchy.as_mut(), budget) {
        (Some(source), Some(n)) => Some(lens.select_lod(source, 800, n)?),
        _ => None,
    };
    let mut world = World::from_cut(
        &scene,
        Some(&tangents),
        take.atlas.clone(),
        take.clip.is_some(),
        bounds,
        cut.as_ref(),
        None,
    )?;
    world.bind_materials(&scene, &take.materials);
    let image = raster::draw(&world, lens, mode, None, 1280, 800);
    let rgba = image
        .pixels
        .iter()
        .flat_map(|c| c.to_array())
        .collect::<Vec<_>>();
    forge_io::write_baked_png(output, 1280, 800, &rgba, true)?;
    Ok(cut.map(|selected| selected.report))
}
/// Preview an already loaded scene, using an optional legacy DSL parser for live reload.
pub fn preview_scene(path: &Path, scene: Scene, reload: Option<ReloadScene>) -> Result<()> {
    let loader = reload.map_or(Loader::Document(forge_io::import_document), Loader::Scene);
    run(Studio::new(
        path.to_owned(),
        SculptDocument {
            scene,
            ..SculptDocument::default()
        },
        loader,
    )?)
}
/// Preview an already loaded sculpt document, optionally using a custom parser for hot reload.
pub fn preview_document(
    path: &Path,
    document: SculptDocument,
    reload: Option<ReloadDocument>,
) -> Result<()> {
    run(Studio::new(
        path.to_owned(),
        document,
        Loader::Document(reload.unwrap_or(forge_io::import_document)),
    )?)
}
fn run(mut app: Studio) -> Result<()> {
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1180.0, 780.0])
            .with_min_inner_size([650.0, 420.0]),
        renderer: eframe::Renderer::Glow,
        ..eframe::NativeOptions::default()
    };
    eframe::run_native(
        "Forge3D | Studio Preview",
        options,
        Box::new(|cc| {
            let mut style = (*cc.egui_ctx.style()).clone();
            style.visuals = egui::Visuals::dark();
            style.visuals.panel_fill = Color32::from_rgb(27, 29, 33);
            style.visuals.window_fill = Color32::from_rgb(28, 30, 35);
            style.visuals.extreme_bg_color = Color32::from_rgb(19, 21, 25);
            style.visuals.widgets.active.bg_fill = Color32::from_rgb(84, 65, 49);
            style.visuals.selection.bg_fill = Color32::from_rgb(86, 66, 44);
            style.visuals.widgets.hovered.bg_fill = Color32::from_rgb(52, 55, 62);
            style.visuals.widgets.noninteractive.bg_stroke =
                Stroke::new(1.0_f32, Color32::from_rgb(50, 53, 59));
            style.spacing.item_spacing = Vec2::new(8.0, 6.0);
            cc.egui_ctx.set_style(style);
            if let Some(client) = app.live.as_mut() {
                // A process can launch successfully even when winit/GL cannot
                // open a window. Do not tell the MCP authority it is ready
                // before eframe has created the native window and context.
                client.announce_ready()?;
            } else {
                app.watcher = FileWatch::new(&app.path, cc.egui_ctx.clone()).ok();
            }
            Ok(Box::new(app))
        }),
    )
    .map_err(|e| error(format!("native viewport unavailable: {e}")))
}

fn stamp(path: &Path) -> Option<(SystemTime, u64)> {
    let m = fs::metadata(path).ok()?;
    Some((m.modified().ok()?, m.len()))
}

struct FileWatch {
    _watcher: RecommendedWatcher,
    changed: Arc<AtomicBool>,
}
impl FileWatch {
    fn new(path: &Path, ctx: egui::Context) -> notify::Result<Self> {
        let parent = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."))
            .canonicalize()?;
        let path = parent.join(path.file_name().unwrap_or_default());
        let sidecar = path.with_extension(if path.extension().is_some_and(|ex| ex == "obj") {
            "mtl"
        } else {
            "bin"
        });
        let changed = Arc::new(AtomicBool::new(false));
        let flag = changed.clone();
        let mut watcher = notify::recommended_watcher(move |event: notify::Result<Event>| {
            if let Ok(event) = event {
                if matches!(event.kind, EventKind::Access(_)) {
                    return;
                }
                if event.paths.iter().any(|p| *p == path || *p == sidecar) {
                    flag.store(true, Ordering::Release);
                    ctx.request_repaint();
                }
            }
        })?;
        watcher.watch(&parent, RecursiveMode::NonRecursive)?;
        Ok(Self {
            _watcher: watcher,
            changed,
        })
    }
    fn take_event(&self) -> bool {
        self.changed.swap(false, Ordering::AcqRel)
    }
}

struct Take {
    asset: AnimatedGlb,
    clip: Option<usize>,
    time: f32,
    clock: Option<Instant>,
    map: Option<Arc<BakedPbr>>,
    paint: Option<EditablePaint>,
    visibility: Vec<bool>,
    atlas: Option<Arc<Atlas>>,
    materials: forge_io::ViewportMaterials,
}
impl Take {
    fn new(asset: AnimatedGlb) -> Result<Self> {
        let clip = asset
            .preview_pose()
            .and_then(|p| asset.clips().iter().position(|c| c.name == p.clip))
            .or_else(|| (!asset.clips().is_empty()).then_some(0));
        let time = asset
            .preview_pose()
            .map(|p| p.time_seconds)
            .or_else(|| clip.map(|i| asset.clips()[i].start_seconds))
            .unwrap_or(0.);
        let map = asset.viewport_atlas()?.map(Arc::new);
        let materials = if map.is_none() {
            asset.viewport_materials()?
        } else {
            Default::default()
        };
        let paint = asset.paint_layers()?;
        let visibility = paint
            .as_ref()
            .map(|p| p.layers.iter().map(|l| l.layer.visible).collect())
            .unwrap_or_default();
        let mut take = Self {
            asset,
            clip,
            time,
            clock: None,
            map,
            paint,
            visibility,
            atlas: None,
            materials,
        };
        take.recompose()?;
        Ok(take)
    }
    fn recompose(&mut self) -> Result<()> {
        self.atlas = self
            .map
            .as_ref()
            .map(|m| -> Result<Arc<Atlas>> {
                let color_override = self
                    .paint
                    .as_ref()
                    .map(|p| {
                        forge_io::composite_paint_layers(p, Some(&self.visibility)).map(Arc::new)
                    })
                    .transpose()?;
                Ok(Arc::new(Atlas {
                    maps: Arc::clone(m),
                    color_override,
                }))
            })
            .transpose()?;
        Ok(())
    }
    fn geometry_source(&self) -> Result<(Scene, Vec<Vec<[f32; 4]>>)> {
        let pose = self.clip.map(|i| TexturedPbrPose {
            clip: self.asset.clips()[i].name.clone(),
            time_seconds: self.time,
        });
        self.asset.viewport_frame(pose.as_ref())
    }
    fn geometry(&self) -> Result<(World, Scene)> {
        let (scene, tangents) = self.geometry_source()?;
        let mut world = World::with_atlas(
            &scene,
            Some(&tangents),
            self.atlas.clone(),
            self.clip.is_some(),
        )?;
        world.bind_materials(&scene, &self.materials);
        Ok((world, scene))
    }
    fn advance(&mut self, now: Instant) -> bool {
        let Some(old) = self.clock else {
            return false;
        };
        let Some(i) = self.clip else {
            self.clock = None;
            return false;
        };
        let dt = now.saturating_duration_since(old);
        if dt < Duration::from_millis(33) {
            return false;
        }
        self.clock = Some(now);
        let clip = &self.asset.clips()[i];
        let range = clip.end_seconds - clip.start_seconds;
        if range <= 0. {
            return false;
        }
        self.time = clip.start_seconds
            + (self.time - clip.start_seconds + dt.as_secs_f32()).rem_euclid(range);
        true
    }
}
struct Studio {
    live: Option<live::Client>,
    scene: Scene,
    take: Option<Take>,
    document: SculptDocument,
    world: World,
    path: PathBuf,
    stamp: Option<(SystemTime, u64)>,
    reload: Loader,
    watcher: Option<FileWatch>,
    #[cfg(test)]
    layer_slider: Option<egui::Rect>,
    #[cfg(test)]
    detail_widgets: [Option<egui::Rect>; 2],
    camera: Camera,
    bookmarks: Vec<Camera>,
    mode: Mode,
    selected: Option<usize>,
    status: String,
    error: bool,
    texture: Option<TextureHandle>,
    dirty: bool,
    frame_size: [usize; 2],
    quick_frame_pending: bool,
    detail_budget: Option<usize>,
    detail_report: Option<forge_io::ViewportBudget>,
    hot_reload: bool,
}
impl Studio {
    fn new(path: PathBuf, document: SculptDocument, reload: Loader) -> Result<Self> {
        let scene = forge_io::evaluate_document_scene(&document)?;
        let world = World::from_scene(&scene)?;
        let camera = scene
            .cameras
            .first()
            .and_then(Camera::from_lens)
            .unwrap_or_else(|| Camera::fit(world.bounds));
        let selected = scene.parts.iter().position(|p| {
            document
                .sculpt
                .get(&p.id)
                .is_some_and(|s| !s.layers.is_empty())
        });
        Ok(Self {
            scene,
            take: None,
            document,
            world,
            stamp: stamp(&path),
            path,
            reload,
            watcher: None,
            live: None,
            camera,
            bookmarks: Vec::new(),
            mode: Mode::Studio,
            selected,
            status: "Ready".into(),
            error: false,
            texture: None,
            dirty: true,
            frame_size: [0, 0],
            quick_frame_pending: false,
            detail_budget: None,
            detail_report: None,
            hot_reload: true,
            #[cfg(test)]
            layer_slider: None,
            #[cfg(test)]
            detail_widgets: [None; 2],
        })
    }
    fn new_take(path: PathBuf, take: Take) -> Result<Self> {
        let (world, scene) = take.geometry()?;
        let camera = scene
            .cameras
            .first()
            .and_then(Camera::from_lens)
            .unwrap_or_else(|| Camera::fit(world.bounds));
        Ok(Self {
            scene,
            take: Some(take),
            document: SculptDocument::default(),
            world,
            stamp: stamp(&path),
            path,
            reload: Loader::Document(forge_io::import_document),
            watcher: None,
            live: None,
            camera,
            bookmarks: Vec::new(),
            mode: Mode::Studio,
            selected: None,
            status: "Animation / textured GLB".into(),
            error: false,
            texture: None,
            dirty: true,
            frame_size: [0, 0],
            quick_frame_pending: false,
            detail_budget: None,
            detail_report: None,
            hot_reload: true,
            #[cfg(test)]
            layer_slider: None,
            #[cfg(test)]
            detail_widgets: [None; 2],
        })
    }
    fn redraw_take(&mut self, repose: bool) {
        let Some(t) = &mut self.take else { return };
        let result = if repose {
            t.geometry().map(|(world, scene)| {
                self.world = world;
                self.scene = scene;
            })
        } else {
            t.recompose().map(|()| {
                self.world.atlas = t.atlas.clone();
            })
        };
        match result {
            Ok(()) => {
                self.dirty = true;
                self.error = false;
            }
            Err(e) => {
                self.status = format!("Preview paused: {e}");
                self.error = true;
                t.clock = None;
            }
        }
    }
    fn timeline(&mut self, ctx: &egui::Context) {
        let mut changed = false;
        let mut playing = false;
        if let Some(t) = &mut self.take {
            if t.clip.is_none() {
                return;
            }
            egui::TopBottomPanel::bottom("forge-timeline").show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("TIMELINE").monospace().strong());
                    if ui
                        .button(if t.clock.is_some() { "Pause" } else { "Play" })
                        .clicked()
                    {
                        t.clock = if t.clock.is_some() {
                            None
                        } else {
                            Some(Instant::now())
                        };
                        changed = true;
                    }
                    if ui.button("Rewind").clicked() {
                        t.time = t.asset.clips()[t.clip.unwrap()].start_seconds;
                        changed = true;
                    }
                    let mut i = t.clip.unwrap();
                    egui::ComboBox::from_id_salt("forge-animation")
                        .selected_text(&t.asset.clips()[i].name)
                        .show_ui(ui, |ui| {
                            for (idx, c) in t.asset.clips().iter().enumerate() {
                                ui.selectable_value(&mut i, idx, &c.name);
                            }
                        });
                    let c = &t.asset.clips()[i];
                    if t.clip != Some(i) {
                        t.clip = Some(i);
                        t.time = c.start_seconds;
                        changed = true;
                    }
                    let size = (ui.available_width() - 60.).clamp(85., 310.);
                    changed |= ui
                        .add_sized(
                            [size, 22.],
                            egui::Slider::new(&mut t.time, c.start_seconds..=c.end_seconds)
                                .suffix(" s")
                                .fixed_decimals(3),
                        )
                        .changed();
                });
            });
            playing = t.clock.is_some();
            if playing {
                changed |= t.advance(Instant::now());
            }
        }
        if changed {
            self.redraw_take(true);
        }
        if playing {
            ctx.request_repaint_after(Duration::from_millis(16));
        }
    }
    fn paint_visibility(&mut self, ui: &mut egui::Ui) {
        let mut toggled = false;
        if let Some((paint, visibility)) = self
            .take
            .as_mut()
            .and_then(|t| t.paint.as_ref().map(|p| (p, &mut t.visibility)))
        {
            ui.separator();
            ui.label(RichText::new("3D PAINT LAYERS").monospace().strong());
            for (i, row) in paint.layers.iter().enumerate() {
                toggled |= ui.checkbox(&mut visibility[i], &row.layer.id).changed();
            }
        }
        if toggled {
            self.redraw_take(false);
        }
    }
    fn check_reload(&mut self, manual: bool) {
        let next = stamp(&self.path);
        if !manual && (next == self.stamp || next.is_none()) {
            return;
        }
        let start = Instant::now();
        if self.take.is_some() {
            match forge_io::import_animated_glb(&self.path)
                .and_then(Take::new)
                .and_then(|take| {
                    let (world, scene) = take.geometry()?;
                    Ok((take, world, scene))
                }) {
                Ok((take, world, scene)) => {
                    self.take = Some(take);
                    self.world = world;
                    self.scene = scene;
                    self.stamp = next;
                    self.selected = None;
                    self.status = format!(
                        "Reloaded animated archive in {:.1} ms",
                        start.elapsed().as_secs_f64() * 1000.
                    );
                    self.error = false;
                    self.dirty = true;
                    self.quick_frame_pending = true;
                }
                Err(e) => {
                    self.status = format!("Reload paused: {e}");
                    self.error = true;
                }
            };
            return;
        }
        match self.reload.read(&self.path).and_then(|doc| {
            let scene = forge_io::evaluate_document_scene(&doc)?;
            Ok((World::from_scene(&scene)?, scene, doc))
        }) {
            Ok((world, scene, doc)) => {
                // Some watchers deliver both rename-to and a second matching
                // rename event on consecutive frames. Reload even when the file
                // stamp matches (coarse timestamps), but keep the refinement
                // frame when the decoded document is already on screen.
                if !self.error && self.document == doc && self.scene == scene {
                    self.stamp = next;
                    return;
                }
                let selected = self
                    .selected
                    .and_then(|i| self.scene.parts.get(i))
                    .map(|p| p.id.as_str());
                self.selected = selected
                    .and_then(|id| scene.parts.iter().position(|p| p.id == id))
                    .or_else(|| {
                        scene.parts.iter().position(|p| {
                            doc.sculpt.get(&p.id).is_some_and(|s| !s.layers.is_empty())
                        })
                    });
                self.scene = scene;
                self.document = doc;
                self.world = world;
                self.stamp = next;
                // First render changed geometry at a reduced pixel budget, then
                // automatically replace it with a full-quality preview.
                self.quick_frame_pending = true;
                self.status = format!(
                    "Reloaded in {:.1} ms",
                    start.elapsed().as_secs_f64() * 1000.0
                );
                self.error = false;
                self.dirty = true;
            }
            Err(e) => {
                self.status = format!("Reload paused: {e}");
                self.error = true;
            }
        }
    }
    fn layer_controls(&mut self, ui: &mut egui::Ui, part: &str) {
        let Some(state) = self.document.sculpt.get_mut(part) else {
            return;
        };
        if state.layers.is_empty() {
            return;
        }
        ui.separator();
        ui.label(RichText::new("SCULPT LAYERS").monospace().strong().small());
        let previous: Vec<_> = state.layers.iter().map(|l| (l.weight, l.muted)).collect();
        let mut changed = false;
        egui::ScrollArea::vertical()
            .id_salt("sculpt-layer-list")
            .max_height((ui.available_height() - 4.0).max(80.0))
            .show(ui, |ui| {
                for (i, layer) in state.layers.iter_mut().enumerate() {
                    ui.push_id(i, |ui| {
                        ui.horizontal(|ui| {
                            let name = if layer.name.is_empty() {
                                "Layer"
                            } else {
                                &layer.name
                            };
                            ui.label(RichText::new(name).monospace().small());
                            changed |= ui.checkbox(&mut layer.muted, "Mute").changed();
                        });
                        let response = ui.add_enabled(
                            !layer.muted,
                            egui::Slider::new(&mut layer.weight, 0.0..=1.0).show_value(false),
                        );
                        #[cfg(test)]
                        {
                            self.layer_slider = Some(response.rect);
                        }
                        changed |= response.changed();
                        ui.label(
                            RichText::new(format!("WEIGHT  {:.2}", layer.weight))
                                .monospace()
                                .small()
                                .weak(),
                        );
                    });
                }
            });
        if !changed {
            return;
        }
        match forge_io::evaluate_document_scene(&self.document)
            .and_then(|scene| Ok((World::from_scene(&scene)?, scene)))
        {
            Ok((world, scene)) => {
                self.world = world;
                self.scene = scene;
                self.status = "Layer weights updated (preview)".into();
                self.error = false;
                self.dirty = true;
            }
            Err(e) => {
                if let Some(state) = self.document.sculpt.get_mut(part) {
                    for (layer, (w, m)) in state.layers.iter_mut().zip(previous) {
                        layer.weight = w;
                        layer.muted = m;
                    }
                }
                self.status = format!("Layer edit rejected: {e}");
                self.error = true;
            }
        }
    }
    fn detail_menu(&mut self, ui: &mut egui::Ui) {
        let menu = ui.menu_button("Detail", |ui| {
            ui.set_max_width(260.);
            ui.label("Preview triangle budget");
            for (value, caption) in [
                (None, "Original geometry"),
                (Some(8_192), "8,192 triangles"),
                (Some(32_768), "32,768 triangles"),
                (Some(131_072), "131,072 triangles"),
                (Some(524_288), "524,288 triangles"),
            ] {
                let response = ui.selectable_value(&mut self.detail_budget, value, caption);
                #[cfg(test)]
                if value == Some(8192) {
                    self.detail_widgets[1] = Some(response.rect);
                }
                if response.changed() {
                    if value.is_none() {
                        self.world.release_detail();
                    }
                    self.dirty = true;
                    ui.close_menu();
                }
            }
            ui.separator();
            ui.label(
                "Beauty and Wireframe only. Edits, clips and diagnostic passes keep full detail.",
            );
            if let Some(report) = self.detail_report {
                ui.label(format!(
                    "{} selected of {}",
                    report.selected_triangles, report.source_triangles
                ));
                if !report.within_budget {
                    ui.label(format!(
                        "Complete minimum: {} triangles",
                        report.minimum_triangles
                    ));
                }
            }
        });
        #[cfg(test)]
        {
            self.detail_widgets[0] = Some(menu.response.rect);
        }
        menu.response
            .on_hover_text("Limit preview triangles without changing the model.");
    }

    fn active_budget(&self) -> Option<usize> {
        if !matches!(self.mode, Mode::Studio | Mode::Wire)
            || self.take.as_ref().is_some_and(|t| t.clip.is_some())
            || self.live.as_ref().is_some_and(|c| !c.can_use_meshlets())
        {
            return None;
        }
        self.detail_budget
    }

    fn selected_world(&mut self, height: u32) -> Option<World> {
        self.detail_report = None;
        let budget = self.active_budget()?;
        let selection = self
            .world
            .preview_detail(&self.scene, self.camera, height, budget, || {
                if let Some(client) = &self.live {
                    Ok(client.asset.tangents().to_vec())
                } else if let Some(take) = &self.take {
                    Ok(take.geometry_source()?.1)
                } else {
                    Ok(Vec::new())
                }
            });
        match selection {
            Ok((world, report)) => {
                self.detail_report = Some(report);
                world
            }
            Err(e) => {
                self.world.release_detail();
                self.detail_budget = None;
                self.status = format!("Using original geometry: {e}");
                self.error = true;
                None
            }
        }
    }

    fn view_menu(&mut self, ui: &mut egui::Ui) {
        let mut selection = None;
        ui.menu_button("Cameras", |ui| {
            for lens in &self.scene.cameras {
                if ui.button(&lens.name).clicked() {
                    selection = Camera::from_lens(lens);
                    ui.close_menu();
                }
            }
            if !self.scene.cameras.is_empty() {
                ui.separator();
            }
            for (i, camera) in self.bookmarks.iter().enumerate() {
                if ui.button(format!("Bookmark {}", i + 1)).clicked() {
                    selection = Some(*camera);
                    ui.close_menu();
                }
            }
            ui.separator();
            if ui
                .add_enabled(
                    self.bookmarks.len() < 16,
                    egui::Button::new("Save current view"),
                )
                .clicked()
            {
                self.bookmarks.push(self.camera);
                ui.close_menu();
            }
            if ui
                .add_enabled(
                    !self.bookmarks.is_empty(),
                    egui::Button::new("Remove last bookmark"),
                )
                .clicked()
            {
                self.bookmarks.pop();
            }
        });
        if let Some(camera) = selection {
            self.camera = camera;
            self.dirty = true;
        }
    }

    fn frame_model(&mut self) {
        self.camera = Camera::fit(self.world.bounds);
        self.dirty = true;
    }
    fn focus_part(&mut self) {
        if let Some(p) = self.selected.and_then(|i| self.scene.parts.get(i)) {
            if let Ok(Some(b)) = self.scene.part_world_bounds(&p.id) {
                self.camera = Camera::fit(b);
                self.dirty = true;
            }
        }
    }
    fn controls(&mut self, ui: &mut egui::Ui, r: &egui::Response) {
        let pressed = |b| r.dragged_by(b);
        let delta = ui.input(|i| i.pointer.delta());
        if pressed(egui::PointerButton::Primary) && self.live.as_ref().is_none_or(|c| c.tool == 0) {
            self.camera.yaw -= delta.x * 0.010;
            self.camera.pitch = (self.camera.pitch + delta.y * 0.010).clamp(-1.45, 1.45);
            self.dirty = true;
        }
        if pressed(egui::PointerButton::Middle) || pressed(egui::PointerButton::Secondary) {
            let (_, right, up, _) = self.camera.axes();
            let scale = self.camera.distance / (r.rect.height().max(50.0) * self.camera.focal);
            self.camera.target += (-right * delta.x + up * delta.y) * scale;
            self.dirty = true;
        }
        if r.hovered() {
            let zoom = ui.input(|i| i.smooth_scroll_delta.y);
            if zoom.abs() > 0.01 {
                let base = self.world.bounds.size().length().max(0.02);
                self.camera.distance =
                    (self.camera.distance * (-zoom * 0.004).exp()).clamp(base * 0.07, base * 35.0);
                self.dirty = true;
            }
            if ui.input(|i| i.key_pressed(egui::Key::F)) {
                if self.selected.is_some() {
                    self.focus_part();
                } else {
                    self.frame_model();
                }
            }
        }
    }
    fn viewport(&mut self, ui: &mut egui::Ui) {
        let area = ui.available_size().max(Vec2::splat(32.0));
        let (rect, response) = ui.allocate_exact_size(area, Sense::drag());
        self.controls(ui, &response);
        let pixels = ui.ctx().pixels_per_point();
        let quick_frame = std::mem::take(&mut self.quick_frame_pending);
        let scale = 1.0f32
            .min(960.0 / (area.x * pixels))
            .min(770.0 / (area.y * pixels));
        let size_at = |quality: f32| {
            [
                (area.x * pixels * scale * quality).ceil() as usize,
                (area.y * pixels * scale * quality).ceil() as usize,
            ]
            .map(|v| v.max(32))
        };
        let playing = self.take.as_ref().is_some_and(|t| t.clock.is_some());
        let size = size_at(if quick_frame || playing { 0.61f32 } else { 1.0 });
        if self.dirty
            || self.frame_size != size
            || self.active_budget() != self.detail_report.map(|r| r.budget)
        {
            let proxy = self.selected_world(size[1] as u32);
            let image = raster::draw(
                proxy.as_ref().unwrap_or(&self.world),
                self.camera,
                self.mode,
                self.selected,
                size[0],
                size[1],
            );
            if let Some(tex) = &mut self.texture {
                tex.set(image, egui::TextureOptions::LINEAR);
            } else {
                self.texture = Some(ui.ctx().load_texture(
                    "studio-viewport",
                    image,
                    egui::TextureOptions::LINEAR,
                ));
            }
            self.dirty = false;
            self.frame_size = size;
        }
        if quick_frame && size != size_at(1.0) {
            // The first fresh texture has been submitted, not just scheduled. Use
            // the next paint for full resolution rather than a fixed quiet timer.
            ui.ctx().request_repaint();
        }
        let painter = ui.painter_at(rect);
        if let Some(tex) = &self.texture {
            painter.image(
                tex.id(),
                rect,
                egui::Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)),
                Color32::WHITE,
            );
        }
        self.live_gizmo(ui, &response);
        let (_, right, up, _) = self.camera.axes();
        let o = rect.left_bottom() + Vec2::new(39.0, -39.0);
        painter.circle_filled(o, 26.0, Color32::from_black_alpha(113));
        for (axis, label, color) in [
            (Vec3::X, "X", Color32::from_rgb(238, 117, 105)),
            (Vec3::Y, "Y", Color32::from_rgb(147, 211, 154)),
            (Vec3::Z, "Z", Color32::from_rgb(113, 171, 236)),
        ] {
            let v = Vec2::new(axis.dot(right), -axis.dot(up));
            painter.line_segment([o, o + v * 17.0], Stroke::new(1.6_f32, color));
            painter.text(
                o + v * 22.0,
                egui::Align2::CENTER_CENTER,
                label,
                egui::FontId::monospace(10.0),
                color,
            );
        }
        painter.text(
            rect.right_bottom() - Vec2::new(16.0, 13.0),
            egui::Align2::RIGHT_BOTTOM,
            "DRAG: ORBIT   ·   RMB/MMB: PAN   ·   WHEEL: ZOOM   ·   F: FRAME",
            egui::FontId::monospace(10.0),
            Color32::from_rgb(169, 176, 188),
        );
    }
}
impl eframe::App for Studio {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.paint(ctx);
    }
}
impl Studio {
    fn paint(&mut self, ctx: &egui::Context) {
        self.live_poll(ctx);
        if self.hot_reload {
            let file_event = self.watcher.as_ref().is_some_and(FileWatch::take_event);
            self.check_reload(file_event);
            if self.watcher.is_none() {
                ctx.request_repaint_after(Duration::from_millis(12));
            } else if self.error {
                ctx.request_repaint_after(Duration::from_millis(30));
            }
        }
        egui::TopBottomPanel::top("forge-top").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new("FORGE / 3D")
                        .strong()
                        .monospace()
                        .size(17.0)
                        .color(Color32::from_rgb(237, 190, 134)),
                );
                ui.separator();
                ui.label(RichText::new("STUDIO PREVIEW").monospace().small());
                ui.separator();
                for (m, label) in [
                    (Mode::Studio, "Beauty AgX"),
                    (Mode::Clay, "Cavity Clay"),
                    (Mode::Curvature, "Curvature"),
                    (Mode::Wire, "Wireframe"),
                ] {
                    if ui.selectable_value(&mut self.mode, m, label).changed() {
                        self.dirty = true;
                    }
                }
                ui.menu_button(
                    match self.mode {
                        Mode::Aov(pass) => pass.label(),
                        _ => "AOV passes",
                    },
                    |ui| {
                        for pass in Aov::ALL {
                            if ui
                                .selectable_value(&mut self.mode, Mode::Aov(pass), pass.label())
                                .clicked()
                            {
                                self.dirty = true;
                                ui.close_menu();
                            }
                        }
                    },
                );
                ui.separator();
                self.view_menu(ui);
                self.detail_menu(ui);
                if ui.button("Frame all").clicked() {
                    self.frame_model();
                }
                if self.live.is_some() {
                    ui.label("LIVE IPC");
                    return;
                }
                ui.checkbox(&mut self.hot_reload, "Live reload");
                if ui.button("Reload").clicked() {
                    self.check_reload(true);
                }
            });
        });
        egui::TopBottomPanel::bottom("forge-status").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(&self.status)
                        .monospace()
                        .small()
                        .color(if self.error {
                            Color32::LIGHT_RED
                        } else {
                            Color32::from_rgb(177, 195, 175)
                        }),
                );
                ui.separator();
                ui.label(
                    RichText::new(if let Some(report) = self.detail_report {
                        format!(
                            "LOD {}/{} triangles{}  ·  {} parts",
                            report.selected_triangles,
                            report.source_triangles,
                            if report.within_budget {
                                ""
                            } else {
                                " (minimum)"
                            },
                            self.scene.parts.len()
                        )
                    } else {
                        format!(
                            "{} triangles  ·  {} parts",
                            self.scene.triangle_count(),
                            self.scene.parts.len()
                        )
                    })
                    .small()
                    .monospace(),
                );
                ui.separator();
                ui.label(
                    self.path
                        .file_name()
                        .and_then(|x| x.to_str())
                        .unwrap_or("scene"),
                );
            });
        });
        self.timeline(ctx);
        egui::SidePanel::right("forge-scene")
            .default_width(218.0)
            .min_width(158.0)
            .show(ctx, |ui| {
                ui.add_space(6.0);
                self.live_panel(ui);
                ui.label(RichText::new("SCENE GRAPH").monospace().strong());
                let label = if self.scene.name.is_empty() {
                    "Untitled"
                } else {
                    &self.scene.name
                };
                ui.label(RichText::new(label).weak());
                ui.separator();
                let mut pending: Vec<_> = self
                    .scene
                    .parts
                    .iter()
                    .enumerate()
                    .rev()
                    .filter(|(_, p)| p.parent.is_none())
                    .map(|(i, _)| (i, 0usize))
                    .collect();
                let mut visits = 0usize;
                egui::ScrollArea::vertical()
                    .max_height(
                        (ui.available_height()
                            * if self.document.sculpt.is_empty() {
                                0.68
                            } else {
                                0.41
                            })
                        .max(66.0),
                    )
                    .show(ui, |ui| {
                        while let Some((i, d)) = pending.pop() {
                            visits += 1;
                            if visits > self.scene.parts.len() {
                                break;
                            }
                            let p = &self.scene.parts[i];
                            let text = if p.label.is_empty() { &p.id } else { &p.label };
                            let clicked = ui
                                .horizontal(|ui| {
                                    ui.add_space(d.min(10) as f32 * 10.0);
                                    ui.selectable_label(self.selected == Some(i), text)
                                        .clicked()
                                })
                                .inner;
                            if clicked {
                                self.selected = if self.selected == Some(i) {
                                    None
                                } else {
                                    Some(i)
                                };
                                self.dirty = true;
                            }
                            pending.extend(
                                self.scene
                                    .parts
                                    .iter()
                                    .enumerate()
                                    .rev()
                                    .filter(|(_, child)| {
                                        child.parent.as_deref() == Some(p.id.as_str())
                                    })
                                    .map(|(j, _)| (j, d + 1)),
                            );
                        }
                    });
                ui.separator();
                self.paint_visibility(ui);
                if let Some(i) = self.selected {
                    let p = &self.scene.parts[i];
                    ui.label(
                        RichText::new(format!("MATERIAL  {}", p.material.name))
                            .monospace()
                            .small(),
                    );
                    ui.label(
                        RichText::new(format!(
                            "{} verts  /  {} tris",
                            p.mesh.positions.len(),
                            p.mesh.triangle_count()
                        ))
                        .monospace()
                        .small(),
                    );
                    let t = p.transform.translation;
                    ui.label(
                        RichText::new(format!("T  {:.3} {:.3} {:.3}", t.x, t.y, t.z))
                            .monospace()
                            .small(),
                    );
                    let part_id = p.id.clone();
                    if ui.button("Frame selected").clicked() {
                        self.focus_part();
                    }
                    self.layer_controls(ui, &part_id);
                }
            });
        egui::CentralPanel::default()
            .frame(egui::Frame::NONE)
            .show(ctx, |ui| self.viewport(ui));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_core::{Mesh, Part};
    #[test]
    fn pointer_selects_the_detail_menu_without_modifying_the_model() {
        let scene = Scene {
            parts: vec![Part {
                id: "plane".into(),
                mesh: Mesh {
                    positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
                    faces: vec![vec![0, 1, 2]],
                    ..Default::default()
                },
                ..Default::default()
            }],
            ..Default::default()
        };
        let mut app = Studio::new(
            PathBuf::from("camera-controls.json"),
            SculptDocument {
                scene: scene.clone(),
                ..Default::default()
            },
            Loader::Document(forge_io::import_document),
        )
        .unwrap();
        app.hot_reload = false;
        let ctx = egui::Context::default();
        let frame = |app: &mut Studio, events| {
            let _ = ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        Pos2::ZERO,
                        Vec2::new(1100., 674.),
                    )),
                    events,
                    ..Default::default()
                },
                |c| app.paint(c),
            );
        };
        frame(&mut app, vec![]);
        for index in 0..2 {
            let pos = app.detail_widgets[index]
                .expect("expected visible detail control")
                .center();
            for pressed in [true, false] {
                frame(
                    &mut app,
                    vec![
                        egui::Event::PointerMoved(pos),
                        egui::Event::PointerButton {
                            pos,
                            button: egui::PointerButton::Primary,
                            pressed,
                            modifiers: egui::Modifiers::NONE,
                        },
                    ],
                );
            }
            frame(&mut app, vec![]);
        }
        assert_eq!(app.detail_budget, Some(8192));
        let report = app.detail_report.unwrap();
        assert!(report.within_budget && report.target_met);
        assert_eq!(report.selected_triangles, 1);
        assert_eq!(app.scene, scene);
    }

    #[test]
    fn studio_meshlet_navigation_is_opt_in_and_diagnostics_return_to_exact_geometry() {
        let mut mesh = Mesh::default();
        const N: u32 = 24;
        for y in 0..=N {
            for x in 0..=N {
                let px = x as f32 / N as f32 - 0.5;
                let py = y as f32 / N as f32 - 0.5;
                mesh.positions.push(Vec3::new(
                    px,
                    py,
                    0.02 * (px * 17.).sin() * (py * 17.).cos(),
                ));
                if x < N && y < N {
                    let first = y * (N + 1) + x;
                    mesh.faces
                        .push(vec![first, first + 1, first + N + 2, first + N + 1]);
                }
            }
        }
        let scene = Scene {
            parts: vec![Part {
                id: "terrain".into(),
                mesh,
                ..Default::default()
            }],
            ..Default::default()
        };
        let mut app = Studio::new(
            PathBuf::from("lod-preview.json"),
            SculptDocument {
                scene: scene.clone(),
                ..Default::default()
            },
            Loader::Document(forge_io::import_document),
        )
        .unwrap();
        app.hot_reload = false;
        assert_eq!(app.active_budget(), None);
        app.detail_budget = Some(256);
        let ctx = egui::Context::default();
        let render = |app: &mut Studio| {
            let frame = ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(Pos2::ZERO, Vec2::new(780., 460.))),
                    ..Default::default()
                },
                |c| app.paint(c),
            );
            assert!(!frame.shapes.is_empty() && app.texture.is_some());
        };
        render(&mut app);
        let report = app.detail_report.unwrap();
        assert!(report.selected_triangles < report.source_triangles);
        assert_eq!(report.source_triangles, 1152);
        app.camera.yaw += 0.45;
        app.mode = Mode::Wire;
        app.dirty = true;
        render(&mut app);
        assert_eq!(app.detail_report.unwrap().budget, 256);
        for mode in [Mode::Clay, Mode::Curvature, Mode::Aov(Aov::Albedo)] {
            app.mode = mode;
            app.dirty = true;
            render(&mut app);
            assert!(app.detail_report.is_none());
        }
        app.mode = Mode::Studio;
        app.detail_budget = None;
        app.dirty = true;
        render(&mut app);
        assert!(app.detail_report.is_none());
        assert_eq!(app.scene, scene);
    }

    #[test]
    fn egui_paints_viewport_and_reload_updates_scene() {
        let scene = Scene {
            name: "Before save".into(),
            parts: vec![Part {
                id: "outline".into(),
                label: "Original name".into(),
                mesh: Mesh {
                    positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
                    faces: vec![vec![0, 1, 2]],
                    ..Mesh::default()
                },
                ..Part::default()
            }],
            ..Default::default()
        };
        let path =
            std::env::temp_dir().join(format!("forge-viewer-reload-{}.json", std::process::id()));
        fs::write(&path, serde_json::to_vec(&scene).unwrap()).unwrap();
        let mut app = Studio::new(
            path.clone(),
            SculptDocument {
                scene: scene.clone(),
                ..SculptDocument::default()
            },
            Loader::Document(forge_io::import_document),
        )
        .unwrap();
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                Pos2::ZERO,
                Vec2::new(800.0, 530.0),
            )),
            ..Default::default()
        };
        let first = ctx.run(input.clone(), |ctx| app.paint(ctx));
        assert!(app.texture.is_some());
        assert!(!first.shapes.is_empty() && !first.textures_delta.set.is_empty());
        let mut next = scene;
        next.name = "Changed on disk".into();
        next.parts[0].mesh.positions[2] = Vec3::Y * 2.0;
        fs::write(&path, serde_json::to_vec(&next).unwrap()).unwrap();
        assert_eq!(app.scene.parts[0].mesh.positions[2], Vec3::Y);
        let second = ctx.run(input, |ctx| app.paint(ctx));
        assert_eq!(app.scene.name, "Changed on disk");
        assert_eq!(app.world.bounds.max.y, 2.0);
        assert!(!second.textures_delta.set.is_empty());
        fs::write(&path, b"{bad JSON").unwrap();
        app.check_reload(true);
        assert!(app.error);
        assert_eq!(app.scene.name, "Changed on disk");
        fs::remove_file(path).unwrap();
    }
    fn sculpt_fixture() -> SculptDocument {
        let reference = Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            faces: vec![vec![0, 2, 1], vec![0, 1, 3], vec![0, 3, 2], vec![1, 2, 3]],
            ..Mesh::default()
        };
        let scene = Scene {
            name: "Sculpt fixture".into(),
            parts: vec![Part {
                id: "sample".into(),
                mesh: reference.clone(),
                ..Part::default()
            }],
            ..Default::default()
        };
        let state = forge_core::SculptState {
            reference,
            layers: vec![forge_core::SculptLayer {
                name: "Brow".into(),
                weight: 0.1,
                muted: false,
                deltas: vec![Vec3::ZERO, Vec3::X, Vec3::ZERO, Vec3::ZERO],
            }],
            ..forge_core::SculptState::default()
        };
        SculptDocument {
            scene,
            sculpt: [("sample".to_string(), state)].into_iter().collect(),
            ..SculptDocument::default()
        }
    }
    fn input() -> egui::RawInput {
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                Pos2::ZERO,
                Vec2::new(800.0, 530.0),
            )),
            ..Default::default()
        }
    }
    #[test]
    fn slider_pointer_event_evaluates_real_sculpt_geometry() {
        let mut app = Studio::new(
            PathBuf::from("unused-sculpt.json"),
            sculpt_fixture(),
            Loader::Document(forge_io::import_document),
        )
        .unwrap();
        app.hot_reload = false;
        let ctx = egui::Context::default();
        let _ = ctx.run(input(), |c| app.paint(c));
        let r = app
            .layer_slider
            .expect("selected shape displays a layer weight slider");
        let target = Pos2::new(r.left() + r.width() * 0.78, r.center().y);
        let mut hover = input();
        hover.events.push(egui::Event::PointerMoved(target));
        let _ = ctx.run(hover, |c| app.paint(c));
        let mut press = input();
        press.events.push(egui::Event::PointerButton {
            pos: target,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = ctx.run(press, |c| app.paint(c));
        let mut release = input();
        release.events.push(egui::Event::PointerButton {
            pos: target,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        let paint = ctx.run(release, |c| app.paint(c));
        let weight = app.document.sculpt["sample"].layers[0].weight;
        assert!(
            weight > 0.50,
            "the slider click must move the applied weight, got {weight}"
        );
        assert!((app.scene.parts[0].mesh.positions[1].x - (1.0 + weight)).abs() < 1e-5);
        assert_eq!(
            app.world.bounds.max.x,
            app.scene.parts[0].mesh.positions[1].x
        );
        assert!(!paint.shapes.is_empty());
    }

    #[test]
    fn repeated_atomic_save_reloads_preview_and_reports_latency() {
        let dir =
            std::env::temp_dir().join(format!("forge-viewer-sculpt-watch-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let path = dir.join("sculpt.json");
        let temp = dir.join("atomic.tmp");
        let mut doc = sculpt_fixture();
        fs::write(&path, serde_json::to_vec(&doc).unwrap()).unwrap();
        let mut app = Studio::new(
            path.clone(),
            doc.clone(),
            Loader::Document(forge_io::import_document),
        )
        .unwrap();
        let ctx = egui::Context::default();
        app.watcher = FileWatch::new(&path, ctx.clone()).ok();
        let _ = ctx.run(input(), |c| app.paint(c));
        let full_size = app.frame_size;
        let mut ms = Vec::new();
        let mut full_ms = Vec::new();
        for i in 0..20 {
            let value = if i % 2 == 0 { 0.71 } else { 0.25 };
            doc.sculpt.get_mut("sample").unwrap().layers[0].weight = value;
            fs::write(&temp, serde_json::to_vec(&doc).unwrap()).unwrap();
            let start = Instant::now();
            fs::rename(&temp, &path).unwrap();
            if let Some(w) = &app.watcher {
                while !w.changed.load(Ordering::Acquire)
                    && start.elapsed() < Duration::from_millis(150)
                {
                    std::thread::sleep(Duration::from_millis(1));
                }
                assert!(
                    w.changed.load(Ordering::Acquire),
                    "native watcher did not report atomic replacement"
                );
            } else {
                std::thread::sleep(Duration::from_millis(12));
            }
            let first = ctx.run(input(), |c| app.paint(c));
            ms.push(start.elapsed().as_secs_f64() * 1000.0);
            assert!((app.scene.parts[0].mesh.positions[1].x - (1.0 + value)).abs() < 1e-5);
            let quick_size = app.frame_size;
            let full = ctx.run(input(), |c| app.paint(c));
            full_ms.push(start.elapsed().as_secs_f64() * 1000.0);
            let id = app.texture.as_ref().unwrap().id();
            assert!(first
                .textures_delta
                .set
                .iter()
                .any(|(t, image)| *t == id && image.image.size() == quick_size));
            assert!(full
                .textures_delta
                .set
                .iter()
                .any(|(t, image)| *t == id && image.image.size() == full_size));
            assert!(
                app.frame_size[0] > quick_size[0],
                "full pixel budget must be restored"
            );
            assert_eq!(
                app.frame_size, full_size,
                "same pixel budget as before hot reload"
            );
            assert!(!app.quick_frame_pending);
        }
        for (label, data) in [
            ("first reduced-resolution", &mut ms),
            ("restored full-resolution", &mut full_ms),
        ] {
            data.sort_by(f64::total_cmp);
            eprintln!("atomic save -> {label} egui texture, 20 runs at 800x530 (full texture {}x{}), native watcher={}: median {:.3} ms, p95 {:.3} ms, max {:.3} ms",
                full_size[0],full_size[1],app.watcher.is_some(),(data[9]+data[10])*0.5,data[18],data[19]);
        }
        fs::remove_file(path).unwrap();
        fs::remove_dir(dir).unwrap();
    }
}
