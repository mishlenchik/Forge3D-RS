//! The recipe parser, MCP tools and rendered evidence must agree on which
//! image sources can be read. No decoder is selected by a generic file name.
use crate::{diagnostic::field, err, mcp, DiagnosticResult};
use forge_core::{Scene, SceneEnvironment};
use std::path::Path;

pub(crate) const SKY_PRESETS: &[&str] = &["studio", "studio7"];

#[derive(Clone, Copy)]
pub(crate) enum Image {
    Sky,
    Mural,
}

impl Image {
    fn extensions(self) -> &'static [&'static str] {
        match self {
            Self::Sky => &["hdr", "png"],
            Self::Mural => &["png"],
        }
    }
    pub(crate) fn check(self, input: &str, at: &str) -> DiagnosticResult<()> {
        let suffix = Path::new(input).extension().and_then(|e| e.to_str());
        if suffix.is_some_and(|s| self.extensions().iter().any(|e| e.eq_ignore_ascii_case(s))) {
            return Ok(());
        }
        let hint = match self {
            Self::Sky => "Use a lat-long Radiance HDR (.hdr), a still PNG (.png), or omit the path and set hdri_preset to studio7.",
            Self::Mural => "Use a still PNG (.png) or replace image with a procedural pattern.",
        };
        Err(field(
            "asset.format",
            at,
            "unsupported scene image format",
            hint,
        ))
    }
    /// Resolve relative to the recipe directory or MCP root and apply the same
    /// regular-file and extension checks when reusing a previously loaded scene.
    pub(crate) fn resolve(self, base: &Path, input: &str, at: &str) -> DiagnosticResult<String> {
        self.check(input, at)?;
        let locate = || {
            let asset = mcp::output_path(base, input, self.extensions())?;
            if !asset.is_file() {
                return Err(err(format!("missing scene asset: {input}")));
            }
            asset
                .into_os_string()
                .into_string()
                .map_err(|_| err("scene asset path must be UTF-8"))
        };
        locate().map_err(|cause|field("asset.path",at,cause.to_string(),
            "Use an existing regular image under the input directory, not a link or a path outside it."))
    }
}

pub(crate) fn environment(env: &SceneEnvironment) -> DiagnosticResult<()> {
    if let Some(path) = env.hdri_path.as_deref() {
        Image::Sky.check(path, "/environment/hdri_path")?;
    }
    if env
        .hdri_preset
        .as_deref()
        .is_some_and(|s| !SKY_PRESETS.contains(&s))
    {
        return Err(field("environment.invalid","/environment/hdri_preset","unknown HDRI preset",
            "Use studio or studio7. To supply a local HDR or PNG, remove hdri_preset and set hdri_path instead."));
    }
    Ok(())
}

/// A render of an editable scene must not replace its own source image.
/// Compare resolved paths so relative names and absolute CLI paths agree.
pub fn validate_preview_destination(scene: &Scene, output: &Path) -> DiagnosticResult<()> {
    let mut sources = scene
        .decals
        .iter()
        .filter_map(|d| d.image.as_deref())
        .chain(
            scene
                .environment
                .as_ref()
                .and_then(|e| e.hdri_path.as_deref()),
        )
        .peekable();
    if sources.peek().is_none() || !output.try_exists()? {
        return Ok(());
    }
    let destination = output.canonicalize()?;
    for path in sources {
        let source = Path::new(path);
        if source == destination || source.canonicalize().is_ok_and(|p| p == destination) {
            return Err(field(
                "asset.output_conflict","/path",
                "preview would replace a source image used by this scene",
                "Choose a separate PNG output name. Keep the original sky and mural files unchanged.",
            ));
        }
    }
    Ok(())
}

pub(crate) fn resolve_scene_assets(scene: &mut Scene, base: &Path) -> DiagnosticResult<()> {
    for (i, decal) in scene.decals.iter_mut().enumerate() {
        if let Some(image) = decal.image.as_mut() {
            *image = Image::Mural.resolve(base, image, &format!("/decals/{i}/image"))?;
        }
    }
    if let Some(env) = scene.environment.as_mut() {
        environment(env)?;
        if let Some(path) = env.hdri_path.as_mut() {
            *path = Image::Sky.resolve(base, path, "/environment/hdri_path")?;
        }
    }
    Ok(())
}
