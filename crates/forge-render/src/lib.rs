//! Off-screen studio sheets. A shared z-buffer feeds a WGSL deferred-lighting
//! kernel or its Rust counterpart. No display server, browser, or window.
#[cfg(feature = "gpu")]
mod bake;
mod drawing;
#[cfg(feature = "gpu")]
mod gpu;
mod limits;
mod mesh;
mod paint;
pub use drawing::motion::{checkpoint_strip, render_animation_strip, StripReport};
pub use paint::{checkpoint_paint, paint_stroke_3d, stage6_demo_strokes, PaintReport};
mod raster;
mod scene_png;
pub use raster::scene::probe::{
    probe_beauty, probe_beauty_focused, probe_exposure, probe_exposure_preview, probe_part_cameras,
    BeautyProbe, CameraVisibility,
};
pub use scene_png::ScenePngCache;
pub mod stage7;
mod studio;
#[cfg(feature = "gpu")]
mod textured;

use forge_core::{
    Aabb, BonePose, ForgeError, Material, RenderOverlayMode, Result, RigDocument, Scene,
    SculptOverlays, SculptRenderStyle, SkinningMode, Vec3,
};
use std::{
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};

#[derive(Clone, Copy, Debug)]
pub struct RenderOptions {
    pub width: u32,
    pub height: u32,
}
impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            width: 2400,
            height: 1800,
        }
    }
}

/// All reflectances are linear, with HDR values for emission only.
pub fn material_preset(name: &str) -> Option<Material> {
    let (base_color, metallic, roughness) = match name {
        "anodized_aluminum" => ([0.095, 0.185, 0.295, 1.0], 0.81, 0.325),
        "matte_powdercoat" => ([0.052, 0.059, 0.074, 1.0], 0.075, 0.68),
        "warm_brass" => ([0.79, 0.415, 0.106, 1.0], 0.93, 0.285),
        "frosted_acrylic" => ([0.52, 0.68, 0.80, 0.80], 0.0, 0.5),
        "emissive_led" => ([0.95, 0.19, 0.022, 1.0], 0.0, 0.28),
        "anodized_metal" => ([0.065, 0.16, 0.275, 1.0], 0.87, 0.31),
        "matte_clay" => ([0.355, 0.064, 0.036, 1.0], 0.0, 0.74),
        "brushed_steel" => ([0.46, 0.51, 0.56, 1.0], 0.955, 0.36),
        "frosted_glass" => ([0.48, 0.63, 0.78, 0.64], 0.0, 0.42),
        "satin_ceramic" => ([0.67, 0.69, 0.72, 1.0], 0.0, 0.27),
        "emissive_accent" => ([0.82, 0.15, 0.018, 1.0], 0.02, 0.32),
        _ => return None,
    };
    Some(Material {
        name: name.to_owned(),
        base_color,
        metallic,
        roughness,
        transmission: match name {
            "frosted_glass" => 0.79,
            "frosted_acrylic" => 0.59,
            _ => 0.0,
        },
        emissive: if name == "emissive_led" {
            [6.4, 0.76, 0.11]
        } else if name == "emissive_accent" {
            [3.6, 0.46, 0.034]
        } else {
            [0.0; 3]
        },
    })
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Backend {
    Cpu,
    Wgpu(String),
}

/// Use FORGE_RENDER_BACKEND=cpu for repeatable golden images across devices.
/// Auto mode prefers a hardware adapter; "wgpu" also accepts software adapters.
pub fn render_diagnostic_sheet(scene: &Scene, path: &Path, options: &RenderOptions) -> Result<()> {
    render_with_backend(scene, path, options).map(|_| ())
}

/// Same as [render_diagnostic_sheet], but returns the device that finished shading.
pub fn render_with_backend(scene: &Scene, path: &Path, options: &RenderOptions) -> Result<Backend> {
    sheet_backend(
        scene,
        path,
        options,
        Some(&SculptOverlays::default()),
        LabelRequest::Page(1),
    )
    .map(|(backend, _)| backend)
}

/// Project symmetry and measured section curves provided in world metres.
/// Empty overlays preserve the original diagnostic sheet exactly.
pub fn render_diagnostic_sheet_with_overlays(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    overlays: &SculptOverlays,
) -> Result<()> {
    render_sheet_with_mode(
        scene,
        path,
        options,
        overlays,
        RenderOverlayMode::DiagnosticViewport,
    )
}

/// Diagnostic overlay path for clients that also report the actual backend
/// and label coverage. Page selection is reserved for unmodified sheets.
pub fn render_overlays_with_backend(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    overlays: &SculptOverlays,
) -> Result<(Backend, usize)> {
    sheet_backend(scene, path, options, Some(overlays), LabelRequest::Page(1))
        .map(|(backend, report)| (backend, report.pages))
}

/// Clean presentation removes all viewport geometry before drawing any of the
/// four panels. Dimensions, projection captions and the topology map remain.
/// Legacy API calls keep their original diagnostic overlays and framing.
pub fn render_sheet_with_mode(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    overlays: &SculptOverlays,
    mode: RenderOverlayMode,
) -> Result<()> {
    let guides = (mode == RenderOverlayMode::DiagnosticViewport).then_some(overlays);
    sheet_backend(scene, path, options, guides, LabelRequest::Page(1)).map(|_| ())
}

#[derive(Clone, Copy)]
enum LabelRequest<'a> {
    Page(usize),
    Part(&'a str),
}

/// Actual one-based Studio label page. For focus queries `focus` contains
/// the last page, number of visible instances sharing the label and both
/// target/representative anchors in whole-image pixels, top-left origin.
#[derive(Clone, Debug)]
pub struct StudioLabelPage {
    pub page: usize,
    pub pages: usize,
    pub focus: Option<serde_json::Value>,
}

fn sheet_backend(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    overlays: Option<&SculptOverlays>,
    label_page: LabelRequest<'_>,
) -> Result<(Backend, StudioLabelPage)> {
    validate_size(options)?;
    if overlays.is_some_and(|overlays| {
        !overlays.symmetry_offset.is_finite()
            || overlays.cross_sections.len() > 4096
            || overlays.cross_sections.iter().map(Vec::len).sum::<usize>() > 200_000
            || overlays
                .cross_sections
                .iter()
                .flatten()
                .any(|p| !p.is_finite())
    }) {
        return Err(ForgeError(
            "invalid or oversized contour coordinates".into(),
        ));
    }
    let model = mesh::Model::new(scene)?;
    let mut studio = studio::Studio::new();
    let (rgb, pages) = drawing::sheet(
        &model,
        options.width as usize,
        options.height as usize,
        &mut studio,
        overlays,
        label_page,
    )?;
    save_png(path, options, &rgb)?;
    Ok((studio.backend(), pages))
}

/// Full-bleed studio image. Fit the geometry in its current pose, without
/// dimensions, guides, axes, captions or selection callouts.
pub fn render_presentation(scene: &Scene, path: &Path, options: &RenderOptions) -> Result<()> {
    validate_single(options)?;
    let model = mesh::Model::new(scene)?;
    let frame = raster::presentation(
        &model,
        options.width as usize,
        options.height as usize,
        &mut studio::Studio::new(),
    );
    save_png(path, options, &frame.rgb)
}

/// Strict headless hardware smoke. The shared rasterizer creates surface
/// packets. Every occupied packet must be shaded on a physical wgpu adapter,
/// read back successfully, and saved to PNG; there is no CPU substitution.
pub fn render_native_frame(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
) -> Result<forge_core::GpuAdapterInfo> {
    native_frame(scene, path, options, None)
}

/// Require a named, discrete PCI device on DX12 or Vulkan before shading.
/// For example, (0x10de, "RTX 4060") also accepts the Laptop GPU variant.
pub fn render_native_frame_on(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    vendor: u32,
    device_name: &str,
) -> Result<forge_core::GpuAdapterInfo> {
    if vendor == 0 || device_name.trim().is_empty() {
        return Err(ForgeError(
            "an explicit PCI vendor and GPU model are required".into(),
        ));
    }
    native_frame(scene, path, options, Some((vendor, device_name)))
}

fn native_frame(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    selector: Option<(u32, &str)>,
) -> Result<forge_core::GpuAdapterInfo> {
    validate_single(options)?;
    #[cfg(feature = "gpu")]
    {
        let model = mesh::Model::new(scene)?;
        let mut studio = studio::Studio::hardware(selector)?;
        let frame = raster::presentation(
            &model,
            options.width as usize,
            options.height as usize,
            &mut studio,
        );
        let info = studio.verified_hardware()?;
        save_png(path, options, &frame.rgb)?;
        Ok(info)
    }
    #[cfg(not(feature = "gpu"))]
    {
        let _ = (scene, path, selector);
        Err(ForgeError(
            "native hardware smoke requires forge-render/gpu".into(),
        ))
    }
}

/// WGPU mesh-space bake. The UV origin is the top-left pixel, and normal
/// maps use +V for the green channel. The returned adapter identifies the
/// actual compute device, including software adapters on headless systems.
pub fn bake_pbr_maps(
    atlas: &forge_core::UvAtlas,
    material: &Material,
    config: &forge_core::BakeConfig,
) -> Result<forge_core::BakedPbr> {
    #[cfg(feature = "gpu")]
    {
        bake::run(atlas, material, config)
    }
    #[cfg(not(feature = "gpu"))]
    {
        let _ = (atlas, material, config);
        Err(ForgeError(
            "texture baking requires forge-render/gpu".into(),
        ))
    }
}

/// Bake a single UV atlas containing multiple authored material finishes.
/// Each triangle selects exactly one palette entry in atlas face order.
pub fn bake_pbr_materials(
    atlas: &forge_core::UvAtlas,
    palette: &[Material],
    indices: &[u32],
    config: &forge_core::BakeConfig,
) -> Result<forge_core::BakedPbr> {
    if indices.len() != atlas.mesh.faces.len() {
        return Err(ForgeError(
            "expected a material index for every atlas face".into(),
        ));
    }
    #[cfg(feature = "gpu")]
    {
        bake::run_palette(atlas, palette, Some(indices), config)
    }
    #[cfg(not(feature = "gpu"))]
    {
        let _ = (palette, config);
        Err(ForgeError(
            "texture baking requires forge-render/gpu".into(),
        ))
    }
}

/// Render an already-decoded glTF scene with per-vertex tangent frames and
/// embedded image data. An explicit selector forbids any other adapter.
/// None permits a software wgpu device for unattended reference comparisons.
pub fn render_textured_frame_on(
    scene: &Scene,
    tangents: &[Vec<[f32; 4]>],
    maps: &forge_core::BakedPbr,
    path: &Path,
    options: &RenderOptions,
    selector: Option<(u32, &str)>,
) -> Result<forge_core::GpuAdapterInfo> {
    validate_single(options)?;
    #[cfg(feature = "gpu")]
    {
        textured::run(None, scene, tangents, maps, path, options, selector)
    }
    #[cfg(not(feature = "gpu"))]
    {
        let _ = (scene, tangents, maps, path, selector);
        Err(ForgeError(
            "textured rendering requires forge-render/gpu".into(),
        ))
    }
}

/// Render a named skin influence on the posed mesh, with a projected overlay
/// of the same posed joint hierarchy. Uses the standard GLB linear blend path.
pub fn render_skin_weights(
    document: &RigDocument,
    pose: &BonePose,
    active_bone: &str,
    path: &Path,
    options: &RenderOptions,
) -> Result<()> {
    validate_single(options)?;
    let active = document
        .skeleton
        .bone_index(active_bone)
        .ok_or_else(|| ForgeError(format!("unknown active bone: {active_bone}")))?;
    if document.skeleton.bones.len() > 4096 {
        return Err(ForgeError("skin preview limited to 4096 joints".into()));
    }
    let scene = forge_geom::skin_pose(document, pose, SkinningMode::LinearBlend)?;
    let model = mesh::Model::new(&scene)?;
    let joints = forge_geom::pose_world_matrices(&document.skeleton, pose)?
        .iter()
        .map(|m| model.normalize(m.transform_point3(Vec3::ZERO)))
        .collect::<Vec<_>>();
    if joints
        .iter()
        .any(|q| !q.is_finite() || q.abs().max_element() > 1e5)
    {
        return Err(ForgeError("invalid joint extent for skin preview".into()));
    }
    let weights = raster::skin::Influence::new(&model, document, active)?;
    let rgb = drawing::skin_sheet(
        &model,
        &document.skeleton,
        &joints,
        &weights,
        options,
        &mut studio::Studio::new(),
    )?;
    save_png(path, options, &rgb)
}

fn validate_single(options: &RenderOptions) -> Result<()> {
    options.validate_sheet(true)
}

/// World-space target, resolved from a part, named region, joint, or stroke
/// by the authoring layer. In split mode pass the union of both target boxes
/// for moving parts. Identical orthographic framing and lighting on both sides.
/// Thickness is a *visible ray sample*, not a mesh-wide minimum. Red means
/// opposing surfaces of a single part at most 2 mm apart along the camera ray.
pub fn render_closeup(
    scene: &Scene,
    before: Option<&Scene>,
    target: Aabb,
    style: SculptRenderStyle,
    path: &Path,
    options: &RenderOptions,
) -> Result<()> {
    render_closeup_with_backend(scene, before, target, style, path, options).map(|_| ())
}

pub fn render_closeup_with_backend(
    scene: &Scene,
    before: Option<&Scene>,
    target: Aabb,
    style: SculptRenderStyle,
    path: &Path,
    options: &RenderOptions,
) -> Result<Backend> {
    validate_single(options)?;
    if !target.min.is_finite()
        || !target.max.is_finite()
        || !target.size().is_finite()
        || target.size().min_element() < 0.
    {
        return Err(ForgeError("invalid world-space close-up bounds".into()));
    }
    let empty = || ForgeError("missing comparison geometry".into());
    let mut reference = scene.bounds()?.ok_or_else(empty)?;
    if let Some(b) = before {
        reference = reference.union(b.bounds()?.ok_or_else(empty)?);
    }
    if target.max.cmplt(reference.min).any() || target.min.cmpgt(reference.max).any() {
        return Err(ForgeError("close-up target is outside scene bounds".into()));
    }
    let model = mesh::Model::in_space(scene, Some(reference))?;
    let old = before
        .map(|s| mesh::Model::in_space(s, Some(reference)))
        .transpose()?;
    let mut normalized = Aabb {
        min: model.normalize(target.min),
        max: model.normalize(target.max),
    };
    // A single-vertex tag cannot define a finite zoom. Supply a 1% support.
    if normalized.size().max_element() < 1e-6 {
        let p = normalized.center();
        normalized = Aabb {
            min: p - Vec3::splat(0.005),
            max: p + Vec3::splat(0.005),
        };
    }
    if !normalized.size().is_finite() || normalized.size().max_element() > 32. {
        return Err(ForgeError(
            "close-up bounds disproportionate to scene".into(),
        ));
    }
    let mut studio = studio::Studio::new();
    let rgb = drawing::macro_sheet(
        &model,
        old.as_ref(),
        normalized,
        style,
        options,
        &mut studio,
    )?;
    save_png(path, options, &rgb)?;
    Ok(studio.backend())
}

fn validate_size(options: &RenderOptions) -> Result<()> {
    options.validate_sheet(false)
}
fn save_png(path: &Path, options: &RenderOptions, rgb: &[u8]) -> Result<()> {
    let (w, h) = (options.width, options.height);
    let mut file = BufWriter::new(File::create(path)?);
    let mut png = png::Encoder::new(&mut file, w, h);
    png.set_color(png::ColorType::Rgb);
    png.set_depth(png::BitDepth::Eight);
    png.set_source_srgb(png::SrgbRenderingIntent::Perceptual);
    let errors = |e| ForgeError(format!("PNG encoding: {e}"));
    let mut writer = png.write_header().map_err(errors)?;
    writer.write_image_data(rgb).map_err(errors)?;
    writer.finish().map_err(errors)?;
    file.flush()?;
    Ok(())
}

#[cfg(test)]
mod tests;

/// Dispatch a tiny reference packet to the CPU shader, without loading a driver.
pub fn probe_cpu() -> Result<()> {
    studio::probe(true).map(|_| ())
}
/// Run a shader dispatch and readback on the actual selected device. Return
/// Cpu if acceleration was unavailable, not a fabricated hardware claim.
pub fn probe_backend() -> Result<Backend> {
    studio::probe(false)
}

/// Full-bleed camera still. Uses the first camera unless selected by name.
pub fn render_beauty(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    camera: Option<&str>,
) -> Result<Backend> {
    render_beauty_sampled(scene, path, options, camera, None).map(|(backend, _)| backend)
}

/// A single setting controls deterministic 2×2 grid supersampling for both
/// CPU and wgpu. Limit the full-resolution intermediate to twelve megapixels.
pub fn render_beauty_sampled(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    camera: Option<&str>,
    samples: Option<u32>,
) -> Result<(Backend, u32)> {
    let samples = options.validate_beauty(samples)?;
    let mut studio = studio::Studio::new();
    let rgb = beauty_pixels(scene, options, camera, &mut studio, samples)?;
    save_png(path, options, &rgb)?;
    Ok((studio.backend(), samples))
}
fn beauty_pixels(
    scene: &Scene,
    options: &RenderOptions,
    camera: Option<&str>,
    studio: &mut studio::Studio,
    samples: u32,
) -> Result<Vec<u8>> {
    let model = mesh::Model::new(scene)?;
    Ok(raster::scene::draw_sampled(
        &model,
        options.width as usize,
        options.height as usize,
        studio,
        camera,
        false,
        Some(samples),
    )?
    .rgb)
}
/// Requires at least one successful, device-verified surface dispatch.
pub fn render_native_beauty_on(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    camera: Option<&str>,
    vendor: u32,
    device_name: &str,
) -> Result<forge_core::GpuAdapterInfo> {
    #[cfg(feature = "gpu")]
    {
        if vendor == 0 || device_name.trim().is_empty() {
            return Err(ForgeError("expected GPU vendor and model".into()));
        }
        let samples = options.validate_beauty(None)?;
        let mut studio = studio::Studio::hardware(Some((vendor, device_name)))?;
        let rgb = beauty_pixels(scene, options, camera, &mut studio, samples)?;
        let info = studio.verified_hardware()?;
        save_png(path, options, &rgb)?;
        Ok(info)
    }
    #[cfg(not(feature = "gpu"))]
    {
        let _ = (scene, path, options, camera, vendor, device_name);
        Err(ForgeError("requires GPU support".into()))
    }
}
/// Select a lens for 01 Studio without changing the world-axis ortho panels.
pub fn render_diagnostic_camera(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    camera: Option<&str>,
) -> Result<Backend> {
    render_diagnostic_page(scene, path, options, camera, 1).map(|(backend, _)| backend)
}

/// One-based label page for 01 Studio. Returns the backend and number of
/// available pages. Invalid page numbers do not create or replace an image.
pub fn render_diagnostic_page(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    camera: Option<&str>,
    page: usize,
) -> Result<(Backend, usize)> {
    if page == 0 {
        return Err(ForgeError("label pages start at 1".into()));
    }
    selected_diagnostic(scene, path, options, camera, LabelRequest::Page(page))
        .map(|(backend, report)| (backend, report.pages))
}

/// Jump directly to a visible part's first callout page using its exact ID.
/// If the part is absent or lacks a visible anchor, no output file is opened.
pub fn render_diagnostic_for_part(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    camera: Option<&str>,
    part: &str,
) -> Result<(Backend, StudioLabelPage)> {
    if scene.part(part).is_none() {
        return Err(ForgeError(
            "unknown diagnostic part ID; inspect the scene parts first".into(),
        ));
    }
    selected_diagnostic(scene, path, options, camera, LabelRequest::Part(part))
}

fn selected_diagnostic(
    scene: &Scene,
    path: &Path,
    options: &RenderOptions,
    camera: Option<&str>,
    page: LabelRequest<'_>,
) -> Result<(Backend, StudioLabelPage)> {
    let mut selected = std::borrow::Cow::Borrowed(scene);
    if let Some(name) = camera {
        let idx = scene
            .cameras
            .iter()
            .position(|c| c.name == name)
            .ok_or_else(|| ForgeError(format!("unknown camera {name:?}")))?;
        if idx != 0 {
            selected.to_mut().cameras.swap(0, idx);
        }
    }
    sheet_backend(
        &selected,
        path,
        options,
        Some(&SculptOverlays::default()),
        page,
    )
}
