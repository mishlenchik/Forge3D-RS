//! Private inherited pipes: no discoverable port, files, credentials, or named endpoint.
//! AI owns the journal. Only a matching echo commits a human edit on the replica.
use crate::error;
use forge_core::*;
use forge_io::LiveAsset;
use serde_json::{json, Value};
use std::{
    io::{self, Read, Write},
    path::Path,
    process::{Child, Command, Stdio},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

pub fn now_us() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_micros() as u64
}
#[derive(Debug)]
pub enum Event {
    Ready,
    Human(LiveSceneSyncDelta),
    Applied {
        revision: u64,
        started_us: u64,
        applied_us: u64,
    },
}
fn number(v: &Value, k: &str) -> Result<u64> {
    v[k].as_u64().ok_or_else(|| error("missing live ordinal"))
}
fn delta(v: &Value) -> Result<LiveSceneSyncDelta> {
    let d: LiveSceneSyncDelta = serde_json::from_value(v["delta"].clone()).map_err(error)?;
    d.validate()?;
    Ok(d)
}
fn read_packet(mut r: impl Read, b: &mut [u8; MAX_LIVE_PACKET_BYTES]) -> Result<usize> {
    let mut n = [0; 4];
    r.read_exact(&mut n)?;
    let n = u32::from_le_bytes(n) as usize;
    if n == 0 || n > MAX_LIVE_PACKET_BYTES {
        return Err(error("oversized live frame"));
    }
    r.read_exact(&mut b[..n])?;
    Ok(n)
}
fn write_packet(mut w: impl Write, b: &[u8]) -> Result<()> {
    if b.is_empty() || b.len() > MAX_LIVE_PACKET_BYTES {
        return Err(error("oversized live frame"));
    }
    w.write_all(&(b.len() as u32).to_le_bytes())?;
    w.write_all(b)?;
    w.flush()?;
    Ok(())
}
use super::live_ring::{ring, Receiver, Sender};
fn transport(mut r: impl Read + Send + 'static, mut w: impl Write + Send + 'static) -> Wire {
    let (mut incoming, rx) = ring();
    let (tx, mut outgoing) = ring();
    std::thread::spawn(move || {
        let mut b = [0; MAX_LIVE_PACKET_BYTES];
        while let Ok(n) = read_packet(&mut r, &mut b) {
            if !incoming.try_push(&b[..n]) {
                break;
            }
            incoming.wake();
        }
    });
    std::thread::spawn(move || {
        let mut b = [0; MAX_LIVE_PACKET_BYTES];
        while let Some(n) = outgoing.wait(&mut b) {
            if write_packet(&mut w, &b[..n]).is_err() {
                break;
            }
        }
    });
    Wire { rx, tx }
}
struct Wire {
    rx: Receiver,
    tx: Sender,
}
impl Wire {
    fn send(&mut self, v: Value) -> Result<()> {
        if !self.tx.try_push(&serde_json::to_vec(&v).map_err(error)?) {
            return Err(error("live pipe full/disconnected; replay required"));
        }
        self.tx.wake();
        Ok(())
    }
    fn poll(&mut self) -> Result<Option<Value>> {
        let mut b = [0; MAX_LIVE_PACKET_BYTES];
        if let Some(n) = self.rx.try_pop(&mut b) {
            Ok(Some(serde_json::from_slice(&b[..n]).map_err(error)?))
        } else if self.rx.closed() {
            Err(error("live peer disconnected"))
        } else {
            Ok(None)
        }
    }
}

pub struct Bridge {
    child: Child,
    wire: Wire,
}
impl Drop for Bridge {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}
impl Bridge {
    pub fn spawn(path: &Path, headless: bool) -> Result<Self> {
        let mut cmd = Command::new(std::env::current_exe()?);
        cmd.arg("preview")
            .arg(if headless {
                "--live-headless-client"
            } else {
                "--live-client"
            })
            .arg(path)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            cmd.creation_flags(0x08000000); // CREATE_NO_WINDOW, including headless tests
        }
        let mut child = cmd.spawn()?;
        let wire = transport(
            child
                .stdout
                .take()
                .ok_or_else(|| error("child stdout missing"))?,
            child
                .stdin
                .take()
                .ok_or_else(|| error("child stdin missing"))?,
        );
        Ok(Self { child, wire })
    }
    pub fn send(&mut self, d: &LiveSceneSyncDelta, started_us: u64) -> Result<()> {
        d.validate()?;
        self.wire
            .send(json!({"kind":"commit","delta":d,"start":started_us}))
    }
    /// Restore only trusted entries in the authoritative journal on a new child.
    pub fn replay(&mut self, d: &LiveSceneSyncDelta) -> Result<()> {
        d.validate()?;
        self.wire.send(json!({"kind":"replay","delta":d,"start":0}))
    }
    pub fn reject(&mut self, base: u64) -> Result<()> {
        self.wire.send(json!({"kind":"reject","base":base}))
    }
    pub fn try_recv(&mut self) -> Result<Option<Event>> {
        let Some(v) = self.wire.poll()? else {
            return Ok(None);
        };
        Ok(Some(match v["kind"].as_str() {
            Some("ready") => Event::Ready,
            Some("applied") => Event::Applied {
                revision: number(&v, "rev")?,
                started_us: number(&v, "start")?,
                applied_us: number(&v, "end")?,
            },
            Some("human") => {
                let d = delta(&v)?;
                if d.origin != SyncOrigin::StudioViewport {
                    return Err(error("client impersonated AI"));
                }
                Event::Human(d)
            }
            _ => return Err(error("unexpected viewport response")),
        }))
    }
}

pub(super) struct Client {
    pub asset: LiveAsset,
    wire: Wire,
    pending: Option<LiveSceneSyncDelta>,
    pub tool: usize,
    pub bone: u32,
    pub radius: u16,
    next: u64,
    boot: bool,
    conflict: bool,
    drag_origin: Option<egui::Pos2>,
    clock: Option<Instant>,
    materials: forge_io::ViewportMaterials,
}
impl Client {
    pub(super) fn can_use_meshlets(&self) -> bool {
        self.tool == 0 && self.clock.is_none() && self.pending.is_none() && !self.conflict
    }
    /// Playback is local-only. The authority sees no new revision and
    /// LiveAsset::scrub reevaluates the pose with every pinned override.
    fn advance(&mut self, now: Instant) -> Result<bool> {
        let Some(before) = self.clock else {
            return Ok(false);
        };
        let dt = now.saturating_duration_since(before);
        if dt < Duration::from_millis(33) {
            return Ok(false);
        }
        self.clock = Some(now);
        if self.pending.is_some() || self.drag_origin.is_some() {
            return Ok(false);
        }
        let Some(current) = self.asset.time() else {
            self.clock = None;
            return Ok(false);
        };
        let Some((i, clip)) = self
            .asset
            .clips()
            .iter()
            .enumerate()
            .find(|(_, c)| c.name == current.clip)
        else {
            self.clock = None;
            return Ok(false);
        };
        let width = clip.end_seconds - clip.start_seconds;
        if width <= 0. {
            self.clock = None;
            return Ok(false);
        }
        let t = clip.start_seconds
            + (current.time_seconds - clip.start_seconds + dt.as_secs_f32()).rem_euclid(width);
        self.asset.scrub(i, t)?;
        Ok(true)
    }
    pub(super) fn announce_ready(&mut self) -> Result<()> {
        self.wire.send(json!({"kind":"ready"}))
    }
    fn receive(&mut self, v: Value) -> Result<()> {
        if v["kind"] == "reject" {
            let base = number(&v, "base")?;
            if self.pending.is_some_and(|p| p.base.0 == base) {
                self.pending = None;
            }
            self.conflict = true;
            return Ok(());
        }
        let replay = self.boot && v["kind"] == "replay";
        if !replay && v["kind"] != "commit" {
            return Err(error("unexpected authority response"));
        }
        let d = delta(&v)?;
        let start = number(&v, "start")?;
        // A commit echo can carry human origin only when it is our exact request.
        let sender = if replay {
            // The anonymous parent pipe can restore its own verified history only at boot.
            if let SyncEdit::Protect { value } = d.edit {
                self.next = self.next.max(value.id().0)
            }
            d.origin
        } else if self.pending == Some(d) {
            SyncOrigin::StudioViewport
        } else {
            SyncOrigin::AiCore
        };
        self.asset.apply(sender, &d)?;
        if !replay {
            self.boot = false
        }
        if self.pending.is_some() && self.pending != Some(d) {
            self.conflict = true
        }
        let end = now_us();
        self.pending = None;
        self.wire
            .send(json!({"kind":"applied","rev":d.revision.0,"start":start,"end":end}))
    }
    pub fn poll(&mut self) -> Result<bool> {
        let mut changed = false;
        for _ in 0..32 {
            let Some(v) = self.wire.poll()? else { break };
            self.receive(v)?;
            changed = true
        }
        Ok(changed)
    }
    pub fn submit(&mut self, edit: SyncEdit) -> Result<()> {
        if self.pending.is_some() {
            return Err(error("awaiting live commit"));
        }
        let base = self.asset.state().revision();
        let d = LiveSceneSyncDelta {
            scene: LiveSceneId(1),
            origin: SyncOrigin::StudioViewport,
            base,
            revision: LiveRevision(base.0 + 1),
            edit,
        };
        let mut check = self.asset.state().clone();
        check.apply_from(SyncOrigin::StudioViewport, &d)?;
        self.wire.send(json!({"kind":"human","delta":d}))?;
        self.pending = Some(d);
        Ok(())
    }
    pub fn lock(&mut self) -> LiveLockId {
        self.next = self.next.wrapping_add(1);
        LiveLockId(self.next)
    }
}
pub fn preview_client(path: &Path, headless: bool) -> Result<()> {
    let asset = LiveAsset::open(path)?;
    let wire = transport(io::stdin(), io::stdout());
    let mut client = Client {
        materials: if headless {
            Default::default()
        } else {
            asset.viewport_materials()?
        },
        clock: None,
        asset,
        wire,
        pending: None,
        tool: 0,
        bone: 0,
        radius: 12,
        next: 0,
        boot: true,
        conflict: false,
        drag_origin: None,
    };
    if headless {
        client.announce_ready()?;
        let mut b = [0; MAX_LIVE_PACKET_BYTES];
        while let Some(n) = client.wire.rx.wait(&mut b) {
            client.receive(serde_json::from_slice(&b[..n]).map_err(error)?)?
        }
        Ok(())
    } else {
        let mut app = super::Studio::new(
            path.to_owned(),
            SculptDocument {
                scene: client.asset.scene().clone(),
                ..Default::default()
            },
            super::Loader::Document(forge_io::import_document),
        )?;
        app.hot_reload = false;
        app.live = Some(client);
        app.refresh_live()?;
        super::run(app)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_packet_and_malformed() {
        let mut b = [0; MAX_LIVE_PACKET_BYTES];
        assert!(read_packet(&(4097u32.to_le_bytes())[..], &mut b).is_err());
        assert!(read_packet(&[6u8, 0, 0, 0, 123][..], &mut b).is_err());
        let mut x = Vec::new();
        write_packet(&mut x, b"ready").unwrap();
        assert_eq!(read_packet(&x[..], &mut b).unwrap(), 5);
        assert_eq!(&b[..5], b"ready");
    }
}
use eframe::egui;
impl super::Studio {
    pub(super) fn refresh_live(&mut self) -> Result<()> {
        let Some(c) = &self.live else { return Ok(()) };
        let atlas = c.asset.atlas().map(|maps| {
            std::sync::Arc::new(super::Atlas {
                maps: maps.clone(),
                color_override: {
                    // A viewport-only tint, never written back to the paint atlas.
                    let mut color = None;
                    for lock in c.asset.state().locks() {
                        if let HumanOverride::ProtectedPaintMask(m) = lock {
                            let pixels = color.get_or_insert_with(|| maps.base_color.clone());
                            let w = maps.width as usize;
                            for y in m.rect.min[1]..m.rect.max[1] {
                                let row = y as usize * w;
                                for x in m.rect.min[0]..m.rect.max[0] {
                                    let i = 4 * (row + x as usize);
                                    pixels[i..i + 3].copy_from_slice(&[209, 93, 38]);
                                }
                            }
                        }
                    }
                    color.map(std::sync::Arc::new)
                },
            })
        });
        let tangents = c.asset.tangents();
        self.world = super::World::with_atlas(
            c.asset.scene(),
            (!tangents.is_empty()).then_some(tangents),
            atlas,
            true,
        )?;
        self.world.bind_materials(c.asset.scene(), &c.materials);
        self.scene = c.asset.scene().clone();
        self.dirty = true;
        self.quick_frame_pending = true;
        self.status = format!(
            "Live · revision {} · {} locks",
            c.asset.state().revision().0,
            c.asset.state().locks().len()
        );
        self.error = false;
        Ok(())
    }
    pub(super) fn live_poll(&mut self, ctx: &egui::Context) {
        let Some(c) = &mut self.live else { return };
        ctx.request_repaint_after(std::time::Duration::from_millis(5));
        if let Err(e) = c
            .poll()
            .and_then(|dirty| c.advance(Instant::now()).map(|advanced| dirty || advanced))
            .and_then(|dirty| if dirty { self.refresh_live() } else { Ok(()) })
        {
            if let Some(c) = &mut self.live {
                c.clock = None;
            }
            self.status = format!("Live sync paused: {e}");
            self.error = true;
        }
    }
    pub(super) fn live_panel(&mut self, ui: &mut egui::Ui) {
        let Some(c) = &mut self.live else { return };
        ui.heading("Live overrides");
        if c.conflict {
            ui.colored_label(egui::Color32::LIGHT_RED, "Concurrent edit: retry override");
            if ui.button("Dismiss").clicked() {
                c.conflict = false
            }
        }
        ui.selectable_value(&mut c.tool, 0, "Orbit");
        if c.asset.bone_count() > 0 {
            ui.selectable_value(&mut c.tool, 1, "Pin bone · drag ring");
            ui.add(
                egui::Slider::new(&mut c.bone, 0..=c.asset.bone_count() as u32 - 1).text("Bone"),
            );
        }
        if c.asset.atlas_size().is_some() {
            ui.selectable_value(&mut c.tool, 2, "Protect paint · drag");
            ui.add(egui::Slider::new(&mut c.radius, 1..=128).text("px radius"));
        }
        for lock in c.asset.state().locks().to_vec() {
            let name = match lock {
                HumanOverride::PinnedBonePose(p) => format!("Unpin bone {}", p.bone.0),
                HumanOverride::ProtectedPaintMask(p) => {
                    format!("Unlock UV {:?}–{:?}", p.rect.min, p.rect.max)
                }
            };
            if ui.button(name).clicked() {
                if let Err(e) = c.submit(SyncEdit::Unlock { lock: lock.id() }) {
                    self.status = e.to_string();
                    self.error = true
                }
            }
        }
        if let Some(t) = c.asset.time().cloned() {
            let clips = c.asset.clips();
            let i = clips
                .iter()
                .position(|x| x.name == t.clip)
                .unwrap_or_default();
            let mut selected = i;
            egui::ComboBox::from_label("Clip")
                .selected_text(&t.clip)
                .show_ui(ui, |ui| {
                    for (j, clip) in clips.iter().enumerate() {
                        ui.selectable_value(&mut selected, j, &clip.name);
                    }
                });
            let Some(clip) = clips.get(selected) else {
                return;
            };
            if ui
                .add_enabled(
                    clip.end_seconds > clip.start_seconds,
                    egui::Button::new(if c.clock.is_some() { "Pause" } else { "Play" }),
                )
                .clicked()
            {
                c.clock = if c.clock.is_some() {
                    None
                } else {
                    Some(Instant::now())
                };
            }
            let mut time = if selected == i {
                t.time_seconds
            } else {
                clip.start_seconds
            };
            if ui
                .add(egui::Slider::new(&mut time, clip.start_seconds..=clip.end_seconds).text("s"))
                .changed()
                || selected != i
            {
                c.clock = None;
                if let Err(e) = c
                    .asset
                    .scrub(selected, time)
                    .and_then(|_| self.refresh_live())
                {
                    self.status = e.to_string();
                    self.error = true
                }
            }
        }
        ui.separator();
    }
    pub(super) fn live_gizmo(&mut self, ui: &mut egui::Ui, r: &egui::Response) {
        let Some(c) = &mut self.live else { return };
        let rect = r.rect;
        let painter = ui.painter_at(rect);
        let ink = egui::Color32::from_rgb(235, 148, 62);
        let mut request = None;
        if c.tool == 1 {
            let bone = LiveBoneId(c.bone);
            if let (Ok(p), Ok(mut pose)) = (c.asset.bone_world(bone), c.asset.local_pose(bone)) {
                let (eye, right, up, forward) = self.camera.axes();
                let p = p - eye;
                let z = p.dot(forward);
                if z <= 0. {
                    return;
                }
                let center = rect.center()
                    + egui::vec2(p.dot(right), -p.dot(up))
                        * (rect.height() * self.camera.focal / z);
                painter.circle_stroke(center, 26., egui::Stroke::new(2_f32, ink));
                painter.circle_filled(center, 3., ink);
                if r.drag_started_by(egui::PointerButton::Primary) {
                    c.drag_origin = ui
                        .input(|i| i.pointer.press_origin())
                        .filter(|p| p.distance(center) <= 38.);
                }
                if let Some(start) = c.drag_origin {
                    let total = ui.input(|i| i.pointer.latest_pos()).unwrap_or(start) - start;
                    painter.line_segment(
                        [center, center + egui::Vec2::angled(total.x * 0.012) * 26.],
                        egui::Stroke::new(2_f32, ink),
                    );
                    if r.drag_stopped_by(egui::PointerButton::Primary) {
                        c.drag_origin = None;
                        pose.rotation = (pose.rotation
                            * Quat::from_rotation_z(total.x * 0.012)
                            * Quat::from_rotation_x(total.y * 0.012))
                        .normalize();
                        request = Some(HumanOverride::PinnedBonePose(PinnedBonePose {
                            lock: c.lock(),
                            bone,
                            pose,
                        }));
                    }
                }
            }
        } else if c.tool == 2 && r.hovered() {
            if let (Some(cursor), Some([w, h])) = (r.hover_pos(), c.asset.atlas_size()) {
                painter.circle_stroke(cursor, 10., egui::Stroke::new(1.5_f32, ink));
                if c.pending.is_none() && ui.input(|i| i.pointer.primary_down()) {
                    if let Some(uv) =
                        self.world
                            .pick_uv(self.camera, cursor - rect.center(), rect.height())
                    {
                        let x = ((uv.x * w as f32) as u16).min(w - 1);
                        let y = ((uv.y * h as f32) as u16).min(h - 1);
                        let rect = PaintRect {
                            min: [x.saturating_sub(c.radius), y.saturating_sub(c.radius)],
                            max: [(x + c.radius + 1).min(w), (y + c.radius + 1).min(h)],
                        };
                        if !c.asset.state().locks().iter().any(
                            |l| matches!(l,HumanOverride::ProtectedPaintMask(p) if p.rect==rect),
                        ) {
                            request = Some(HumanOverride::ProtectedPaintMask(ProtectedPaintMask {
                                lock: c.lock(),
                                layer: LiveLayerId(0),
                                rect,
                            }));
                        }
                    }
                }
            }
        }
        if let Some(value) = request {
            if let Err(e) = c.submit(SyncEdit::Protect { value }) {
                self.status = e.to_string();
                self.error = true
            }
        }
    }
}

#[cfg(test)]
mod interaction {
    use super::*;
    use crate::{Loader, Studio};
    fn live_fixture() -> (Studio, Sender, Receiver) {
        // Generated by forge-io tests/formats.rs, two triangles/bones and a tiny PBR atlas.
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/live_rig.glb");
        let asset = LiveAsset::open(&path).unwrap();
        let mut app = Studio::new(
            path,
            SculptDocument {
                scene: asset.scene().clone(),
                ..Default::default()
            },
            Loader::Document(forge_io::import_document),
        )
        .unwrap();
        let (parent_tx, rx) = ring();
        let (tx, parent_rx) = ring();
        app.live = Some(Client {
            materials: asset.viewport_materials().unwrap(),
            clock: None,
            asset,
            wire: Wire { rx, tx },
            pending: None,
            tool: 1,
            bone: 1,
            radius: 1,
            next: 0,
            boot: true,
            conflict: false,
            drag_origin: None,
        });
        app.hot_reload = false;
        app.refresh_live().unwrap();
        app.camera.target = Vec3::ZERO;
        app.camera.pitch = 0.;
        app.camera.yaw = 0.;
        app.camera.distance = 3.;
        (app, parent_tx, parent_rx)
    }
    #[test]
    fn live_studio_paints_full_panels_and_all_passes_offscreen() {
        use crate::{Aov, Mode};
        let (mut app, _parent_tx, mut parent_rx) = live_fixture();
        let ctx = egui::Context::default();
        let mut bytes = [0; MAX_LIVE_PACKET_BYTES];
        assert!(parent_rx.try_pop(&mut bytes).is_none());
        app.live.as_mut().unwrap().announce_ready().unwrap();
        let n = parent_rx.try_pop(&mut bytes).unwrap();
        assert_eq!(
            serde_json::from_slice::<Value>(&bytes[..n]).unwrap()["kind"],
            "ready"
        );
        for mode in [Mode::Studio, Mode::Clay, Mode::Wire, Mode::Curvature]
            .into_iter()
            .chain(Aov::ALL.map(Mode::Aov))
        {
            app.mode = mode;
            app.dirty = true;
            let output = ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(960., 680.),
                    )),
                    ..Default::default()
                },
                |ctx| app.paint(ctx),
            );
            assert!(!app.error, "{}", app.status);
            let texture = app.texture.as_ref().unwrap().id();
            assert!(app.frame_size[0] >= 250 && app.frame_size[1] >= 200);
            assert!(output
                .textures_delta
                .set
                .iter()
                .any(|(id, delta)| *id == texture && delta.image.size() == app.frame_size));
            let batches = ctx.tessellate(output.shapes, output.pixels_per_point);
            assert!(batches.iter().any(|p|matches!(&p.primitive,egui::epaint::Primitive::Mesh(m) if m.texture_id==texture && !m.indices.is_empty())));
        }
        assert!(parent_rx.try_pop(&mut bytes).is_none());
    }
    #[test]
    fn live_orbit_can_preview_but_lock_edits_and_playback_use_original_geometry() {
        let (mut app, _parent_tx, _parent_rx) = live_fixture();
        app.detail_budget = Some(128);
        app.mode = crate::Mode::Studio;
        for tool in [1, 2] {
            app.live.as_mut().unwrap().tool = tool;
            assert!(app.active_budget().is_none());
        }
        app.live.as_mut().unwrap().tool = 0;
        assert_eq!(app.active_budget(), Some(128));
        let original = app.scene.clone();
        let _preview = app.selected_world(512);
        assert!(app.detail_report.is_some(), "{}", app.status);
        assert_eq!(app.scene, original);
        app.live.as_mut().unwrap().clock = Some(Instant::now());
        assert!(app.active_budget().is_none());
        app.live.as_mut().unwrap().clock = None;
        assert_eq!(app.active_budget(), Some(128));
    }

    #[test]
    fn synthetic_egui_brush_and_gizmo_emit_authority_checked_locks() {
        let (mut app, mut parent_tx, mut parent_rx) = live_fixture();
        let ctx = egui::Context::default();
        let center = egui::pos2(160., 120.);
        let frame = |app: &mut Studio, events: Vec<egui::Event>| {
            let input = egui::RawInput {
                events,
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(320., 240.),
                )),
                ..Default::default()
            };
            let _ = ctx.run(input, |ctx| {
                egui::CentralPanel::default()
                    .frame(egui::Frame::NONE)
                    .show(ctx, |ui| app.viewport(ui));
            });
        };
        let button = |pos, pressed| egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        };
        let mut ack = |app: &mut Studio| {
            let mut bytes = [0; MAX_LIVE_PACKET_BYTES];
            let n = parent_rx.try_pop(&mut bytes).expect("no human delta");
            let v: Value = serde_json::from_slice(&bytes[..n]).unwrap();
            assert_eq!(v["kind"], "human");
            let d = delta(&v).unwrap();
            let commit =
                serde_json::to_vec(&json!({"kind":"commit","delta":d,"start":now_us()})).unwrap();
            assert!(parent_tx.try_push(&commit));
            assert!(app.live.as_mut().unwrap().poll().unwrap());
            app.refresh_live().unwrap();
            let n = parent_rx.try_pop(&mut bytes).unwrap();
            let a: Value = serde_json::from_slice(&bytes[..n]).unwrap();
            assert_eq!(a["kind"], "applied");
            d.edit
        };
        frame(&mut app, vec![]);
        frame(
            &mut app,
            vec![egui::Event::PointerMoved(center), button(center, true)],
        );
        let end = center + egui::vec2(32., 0.);
        frame(&mut app, vec![egui::Event::PointerMoved(end)]);
        frame(&mut app, vec![button(end, false)]);
        assert!(matches!(
            ack(&mut app),
            SyncEdit::Protect {
                value: HumanOverride::PinnedBonePose(_)
            }
        ));
        app.live.as_mut().unwrap().tool = 2;
        let point = center + egui::vec2(2., -20.);
        frame(
            &mut app,
            vec![egui::Event::PointerMoved(point), button(point, true)],
        );
        assert!(matches!(
            ack(&mut app),
            SyncEdit::Protect {
                value: HumanOverride::ProtectedPaintMask(_)
            }
        ));
        let c = app.live.as_mut().unwrap();
        let revision = c.asset.state().revision();
        let pin = c.asset.local_pose(LiveBoneId(1)).unwrap();
        let start = Instant::now();
        c.clock = Some(start);
        assert!(!c.advance(start + Duration::from_millis(10)).unwrap());
        assert!(c.advance(start + Duration::from_millis(175)).unwrap());
        assert_eq!(c.asset.state().revision(), revision);
        assert_eq!(c.asset.local_pose(LiveBoneId(1)).unwrap(), pin);
        assert_eq!(c.asset.state().locks().len(), 2);
        app.refresh_live().unwrap();
        assert!(app.world.atlas.as_ref().unwrap().color_override.is_some());
    }
}
