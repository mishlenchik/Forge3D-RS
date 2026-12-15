//! Optional evidence for MCP inspection and transactional review. The text
//! payload carries measurements only. The PNG is a separate content block,
//! not a data URI in diagnostics, state history, a plan hash or a file.
use super::*;
use crate::diagnostic::field;
use forge_core::Scene;
use serde::Deserialize;

mod asset;
pub(crate) use asset::AssetSeal;

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum Mode {
    Metrics,
    Image,
}

#[derive(Default)]
pub(crate) struct Recorder<'a> {
    root: Option<&'a Path>,
    png: Option<String>,
}

pub(super) fn focus_schema() -> Value {
    json!({"type":"string","minLength":1,"maxLength":128,
         "description":"Measure one exact part ID (up to 128 UTF-8 bytes): in-frame silhouette, visibility and leading blockers. Requires a frame."})
}

pub(crate) fn check_focus(id: &str) -> DiagnosticResult<()> {
    if id.trim().is_empty() || id.len() > 128 || id.chars().any(char::is_control) {
        return Err(field(
            "frame.focus_part",
            "/focus_part",
            "invalid focus part ID",
            "Supply an exact, nonempty part ID up to 128 UTF-8 bytes, without control characters.",
        ));
    }
    Ok(())
}

pub(crate) fn validate_view(
    scene: &Scene,
    camera: Option<&str>,
    aspect: Option<f32>,
    focus_part: Option<&str>,
) -> DiagnosticResult<()> {
    if aspect.is_some_and(|v| !(0.1..=10.).contains(&v)) {
        return Err(field(
            "frame.aspect",
            "/aspect_ratio",
            "invalid frame aspect ratio",
            "Pass width divided by height, between 0.1 and 10.",
        ));
    }
    if camera.is_some_and(|name| !scene.cameras.iter().any(|c| c.name == name)) {
        return Err(field("frame.camera","/camera","no camera with that exact name",
            "Use an existing camera name from inspect_scene with view: summary, or omit camera for automatic selection."));
    }
    if let Some(id) = focus_part {
        check_focus(id)?;
        let mut ids = scene
            .parts
            .iter()
            .filter(|p| p.mesh.triangles().next().is_some())
            .map(|p| p.id.as_str());
        if !ids.clone().any(|name| name == id) {
            let mut hint="Use an existing mesh part ID from inspect_scene with view: parts or one in this candidate.".to_string();
            if let Some(name) = super::catalog::closest(id, ids.by_ref().take(256)) {
                hint = format!("Did you mean {name:?}? {hint}");
            }
            return Err(field(
                "frame.focus_part",
                "/focus_part",
                "no renderable part with that exact ID",
                hint,
            ));
        }
    }
    Ok(())
}

impl<'a> Recorder<'a> {
    pub(super) fn new(root: Option<&'a Path>) -> Self {
        Self { root, png: None }
    }
    /// A scene might predate the current request. Recheck root confinement
    /// and regular files before a new read, not just when an edit is parsed.
    fn visit_assets<'s>(
        &self,
        scene: &'s Scene,
        mut visit: impl FnMut(&'s str) -> DiagnosticResult<()>,
    ) -> DiagnosticResult<()> {
        use crate::assets::Image;
        let mut check = |raw: &'s str, kind: Image| {
            let reject = || {
                field("frame.asset","","image asset is missing or outside this session",
                "Supply a regular image under this session directory and update the decal or environment.")
            };
            let root = self.root.ok_or_else(reject)?;
            let file = Path::new(raw);
            let relative = file
                .strip_prefix(root)
                .ok()
                .and_then(|p| p.to_str())
                .ok_or_else(reject)?;
            let current = kind.resolve(root, relative, "").map_err(|_| reject())?;
            if Path::new(&current) != file {
                return Err(reject());
            }
            visit(raw)
        };
        if let Some(path) = scene
            .environment
            .as_ref()
            .and_then(|env| env.hdri_path.as_deref())
        {
            check(path, Image::Sky)?;
        }
        for path in scene.decals.iter().filter_map(|d| d.image.as_deref()) {
            check(path, Image::Mural)?;
        }
        Ok(())
    }
    pub(super) fn recheck_inputs(&self, scene: &Scene) -> DiagnosticResult<()> {
        self.visit_assets(scene, |_| Ok(()))
    }
    fn measure(
        &self,
        scene: &Scene,
        camera: Option<&str>,
        aspect: Option<f32>,
        focus_part: Option<&str>,
        bracket: bool,
    ) -> DiagnosticResult<forge_render::BeautyProbe> {
        validate_view(scene, camera, aspect, focus_part)?;
        if scene.triangle_count() == 0 {
            return Err(field(
                "frame.empty",
                "",
                "no renderable geometry",
                "Create a part first or include one in a review-only candidate.",
            ));
        }
        if scene.parts.len() > 4096 || scene.triangle_count() > 350_000 {
            return Err(field(
                "frame.budget",
                "",
                "frame exceeds 4096 parts or 350000 triangles",
                "Inspect summary or parts first, then measure a simplified study.",
            ));
        }
        self.recheck_inputs(scene)?;
        let sample = if bracket {
            forge_render::probe_exposure_preview
        } else {
            forge_render::probe_beauty_focused
        };
        sample(scene,camera,aspect.unwrap_or(4./3.),focus_part).map_err(|_|field(
            "frame.render","","could not render this scene",
            "Validate geometry and source images. Try an existing camera and a supported HDR or PNG asset."))
    }

    pub(crate) fn exposure(
        &mut self,
        scene: &Scene,
        camera: Option<&str>,
        aspect: Option<f32>,
        part: Option<&str>,
        include_image: bool,
    ) -> DiagnosticResult<(Value, forge_core::SceneEnvironment)> {
        let mut probe = self.measure(scene, camera, aspect, part, true)?;
        let mut env = scene.environment.clone().unwrap_or_default();
        // `measure` has already checked canonical containment. A proposed
        // replacement must be directly replayable and never reveal the root.
        if let Some(path) = &mut env.hdri_path {
            let relative = self
                .root
                .and_then(|root| Path::new(path).strip_prefix(root).ok())
                .and_then(Path::to_str)
                .ok_or_else(|| {
                    field(
                        "frame.asset",
                        "",
                        "cannot express this image below the MCP root",
                        "Choose a relative HDR or PNG under the session directory.",
                    )
                })?;
            *path = relative.replace(std::path::MAIN_SEPARATOR, "/");
        }
        let mut study = probe.measurements["exposure_bracket"].take();
        if include_image {
            self.attach(&probe, &mut study)?;
            study["image_exposure"] = study["selected"]["exposure"]
                .as_f64()
                .map_or_else(|| json!(env.exposure), Value::from);
            study["qa_checked"] = false.into();
        }
        Ok((study, env))
    }

    fn attach(
        &mut self,
        probe: &forge_render::BeautyProbe,
        measurements: &mut Value,
    ) -> DiagnosticResult<()> {
        let encoded =
            forge_io::preview_png_base64(probe.width, probe.height, &probe.rgb).map_err(|_| {
                field(
                    "frame.encode",
                    "",
                    "could not encode the preview",
                    "Request metrics without an image.",
                )
            })?;
        self.png = Some(encoded);
        measurements["image_content_index"] = 1.into();
        Ok(())
    }

    pub(crate) fn capture(
        &mut self,
        scene: &Scene,
        camera: Option<&str>,
        aspect: Option<f32>,
        mode: Mode,
        focus_part: Option<&str>,
    ) -> DiagnosticResult<Value> {
        let mut probe = self.measure(scene, camera, aspect, focus_part, false)?;
        let mut measurements = probe.measurements.take();
        if matches!(mode, Mode::Image) {
            self.attach(&probe, &mut measurements)?;
        }
        Ok(measurements)
    }
    pub(super) fn packet(self, structured: Value, error: bool) -> Value {
        let mut content = vec![json!({"type":"text","text":structured.to_string()})];
        if let (false, Some(data)) = (error, self.png) {
            content.push(json!({"type":"image","mimeType":"image/png","data":data}));
        }
        json!({"content":content, "structuredContent":structured,"isError":error})
    }
}
