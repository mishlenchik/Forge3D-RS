//! Exact Stage 6 CLI entry points. RTX verification never creates a native
//! window; the result describes the invoked painter, frame, and motion strip.
use crate::sha::sha256;
use forge_core::{ForgeError, GpuAdapterInfo, ImportedAssetReport, Result, RetopoConfig};
use forge_io::{AnimatedGlb, PaintLayerImage};
use serde_json::json;
use std::{
    fs::{self, File, OpenOptions},
    io::{BufWriter, Read, Write},
    path::Path,
    time::Instant,
};

fn fail(s: impl Into<String>) -> ForgeError {
    ForgeError(s.into())
}
fn print(v: &impl serde::Serialize) -> Result<()> {
    println!(
        "{}",
        serde_json::to_string_pretty(v).map_err(|e| fail(e.to_string()))?
    );
    Ok(())
}
fn json_file(dest: &Path, value: &impl serde::Serialize) -> Result<()> {
    let file = OpenOptions::new().write(true).create_new(true).open(dest)?;
    let mut writer = BufWriter::new(file);
    serde_json::to_writer_pretty(&mut writer, value).map_err(|e| fail(e.to_string()))?;
    writer.write_all(b"\n")?;
    writer.flush()?;
    Ok(())
}

fn load_exact(path: &Path) -> Result<(AnimatedGlb, String, usize)> {
    if !path
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("glb"))
    {
        return Err(fail("input must be a self-contained .glb"));
    }
    const MAX: u64 = 256 * 1024 * 1024;
    let f = File::open(path)?;
    let mut b = Vec::new();
    f.take(MAX + 1).read_to_end(&mut b)?;
    if b.len() as u64 > MAX || b.get(..4) != Some(b"glTF") {
        return Err(fail("not a binary glTF ≤256 MiB"));
    }
    let length = b.len();
    let digest = sha256(b.as_slice())?;
    Ok((forge_io::decode_animated_glb(&b)?, digest, length))
}

fn report(asset: &AnimatedGlb) -> Result<ImportedAssetReport> {
    let (scene, rig) = asset.scene_and_rig()?;
    let mut report = forge_geom::analyze_imported_mesh(&scene, rig.as_ref())?;
    // Native input accessors decide clip facts; editable pose reconstruction
    // can introduce extra resampling points not present in the source.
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
pub fn analyze(input: &Path, output: &Path) -> Result<()> {
    let (asset, digest, size) = load_exact(input)?;
    let result = report(&asset)?;
    json_file(output, &result)?;
    print(
        &json!({"status":"passed","input_bytes":size,"input_sha256":digest,
        "parts":result.facts.parts.len(),"report":path_file(output)?}),
    )
}

pub fn retopo(input: &Path, out: &Path, selected: Option<&str>) -> Result<()> {
    let (asset, digest, bytes) = load_exact(input)?;
    let (scene, _) = asset.scene_and_rig()?;
    let report = report(&asset)?;
    let target = if let Some(id) = selected {
        scene
            .part(id)
            .ok_or_else(|| fail(format!("unknown part id {id:?}")))?
    } else {
        scene
            .parts
            .iter()
            .filter(|p| p.mesh.triangle_count() > 0)
            .max_by(|a, b| {
                a.mesh
                    .triangle_count()
                    .cmp(&b.mesh.triangle_count())
                    .then_with(|| b.id.cmp(&a.id))
            })
            .ok_or_else(|| fail("imported GLB has no surfaces"))?
    };
    let initial = target.mesh.faces.len();
    let config = RetopoConfig {
        target_faces: (initial * 3 / 4).clamp(48, 45_000),
        ..Default::default()
    };
    let (before, after) = forge_agent::retopologize_part(&scene, &target.id, &[], &config)?;
    fs::create_dir(out)?;
    json_file(&out.join("ImportedAssetReport.json"), &report)?;
    json_file(&out.join("before.json"), &before)?;
    json_file(&out.join("after.json"), &after)?;
    let mesh = &after.parts[0].mesh;
    let detail = json!({"status":"passed","input_sha256":digest,"input_bytes":bytes,"part":target.id,
        "input_faces":initial,"output_faces":mesh.faces.len(),"output_quads":mesh.faces.iter().filter(|f|f.len()==4).count(),
        "watertight":forge_geom::is_watertight(mesh),"report":"ImportedAssetReport.json",
        "before":"before.json","after":"after.json"});
    json_file(&out.join("retopo-evidence.json"), &detail)?;
    print(&detail)
}

fn same_hardware(a: &GpuAdapterInfo, b: &GpuAdapterInfo) -> bool {
    a.vendor == b.vendor
        && a.device == b.device
        && a.backend.eq_ignore_ascii_case(&b.backend)
        && a.name == b.name
}
fn strict_hardware(a: &GpuAdapterInfo) -> bool {
    let name = a.name.to_ascii_lowercase();
    a.vendor == 0x10de
        && name.starts_with("nvidia")
        && name.contains("rtx 4060")
        && (name.ends_with("rtx 4060") || name.ends_with("rtx 4060 laptop gpu"))
        && a.device_type.to_ascii_lowercase().contains("discrete")
        && matches!(a.backend.to_ascii_lowercase().as_str(), "vulkan" | "dx12")
}
fn path_file(p: &Path) -> Result<String> {
    p.file_name()
        .and_then(|v| v.to_str())
        .map(str::to_owned)
        .ok_or_else(|| fail("non-UTF-8 evidence file"))
}

pub fn checkpoint(input: &Path, out: &Path, strict_rtx: bool) -> Result<()> {
    if cfg!(windows) && !strict_rtx {
        return Err(fail(
            "Windows verification only permits stage6-rtx, headless NVIDIA RTX 4060",
        ));
    }
    let setup = Instant::now();
    let (mut asset, input_sha256, input_bytes) = load_exact(input)?;
    let mut frame = asset.render_frame(asset.preview_pose())?;
    if (frame.baked.width, frame.baked.height) != (2048, 2048) || frame.scene.triangle_count() == 0
    {
        return Err(fail(
            "checkpoint input needs visible geometry and an embedded 2K PBR atlas",
        ));
    }
    let unpainted = frame.baked.base_color.clone();
    let (layers, strokes) = forge_render::stage6_demo_strokes(&frame.scene)?;
    if layers.len() < 3 || strokes.len() < 3 {
        return Err(fail("checkpoint requires multiple distinct painted passes"));
    }
    fs::create_dir(out)?;
    let macro_path = out.join("stage6-painted-macro.png");
    let pose_path = out.join("stage6-painted-frame.png");
    let motion_path = out.join("stage6-motion-strip.png");
    let setup_ms = setup.elapsed().as_secs_f64() * 1000.;
    let pass = forge_render::checkpoint_paint(
        &frame.scene,
        &mut frame.baked,
        &frame.tangents,
        &macro_path,
        strict_rtx,
    )?;
    if frame.baked.base_color == unpainted
        || pass.touched.iter().all(|v| *v == 0)
        || pass.stroke_ms.is_empty()
        || pass.layer_pixels.len() != layers.len()
    {
        return Err(fail(
            "checkpoint painter did not produce real changed texels and measured layers",
        ));
    }
    let frame_started = Instant::now();
    let frame_adapter = forge_render::render_textured_frame_on(
        &frame.scene,
        &frame.tangents,
        &frame.baked,
        &pose_path,
        &forge_render::RenderOptions {
            width: 1280,
            height: 960,
        },
        strict_rtx.then_some((0x10de, "RTX 4060")),
    )?;
    let frame_render_ms = frame_started.elapsed().as_secs_f64() * 1000.;
    let strip = forge_render::checkpoint_strip(&motion_path, strict_rtx)?;
    if strip.frame_ms.len() != 6 {
        return Err(fail(
            "checkpoint motion strip must contain and time six rendered frames",
        ));
    }
    if strict_rtx
        && (!strict_hardware(&pass.adapter)
            || !strict_hardware(&frame_adapter)
            || !strict_hardware(&strip.adapter)
            || !same_hardware(&pass.adapter, &frame_adapter)
            || !same_hardware(&pass.adapter, &strip.adapter))
    {
        return Err(fail("native benchmark denied: all paint/frame/strip must use the same approved NVIDIA RTX 4060 adapter"));
    }
    let maps = frame.baked;
    let layer_images = layers
        .into_iter()
        .zip(pass.layer_pixels)
        .map(|(layer, rgba)| PaintLayerImage { layer, rgba })
        .collect();
    asset.set_paint_layers(unpainted, layer_images, &maps)?;
    let painted_glb = out.join("stage6-painted.glb");
    forge_io::export_animated_glb(&asset, &painted_glb)?;
    let native = pass.adapter.clone();
    let mut stroke_order = pass.stroke_ms.clone();
    stroke_order.sort_by(f64::total_cmp);
    let mid = stroke_order.len() / 2;
    let stroke_p50 = if stroke_order.len() % 2 == 0 {
        (stroke_order[mid - 1] + stroke_order[mid]) * 0.5
    } else {
        stroke_order[mid]
    };
    let mut adapter = serde_json::to_value(&native).map_err(|e| fail(e.to_string()))?;
    adapter["backend"] = json!(native.backend.to_ascii_lowercase());
    let exe_sha256 = sha256(File::open(std::env::current_exe()?)?)?;
    let result = json!({
        "status":"passed","headless":true,"strict_rtx":strict_rtx,
        "software_fallback": if strict_rtx {false} else {native.device_type.to_ascii_lowercase().contains("cpu") || native.backend.eq_ignore_ascii_case("cpu")},
        "adapter":adapter,"frame_adapter":frame_adapter,"strip_adapter":strip.adapter,
        "input_sha256":input_sha256,"input_bytes":input_bytes,"exe_sha256":exe_sha256,
        "input_pose":frame.pose,
        "measurements_scope":{"paint_stroke_ms":"mean renderer per-stroke wall including candidates, dispatch/readback and layer commit", "frame_render_ms":"single textured 1280×960 frame, setup + dispatch/readback + PNG",
        "strip_render_ms":"whole 6-frame batch + contact sheet writing","setup_ms":"read/hash/decode/prepare input and layers; not included in individual measures"},
        "setup_ms":setup_ms,"paint_stroke_ms": pass.stroke_ms.iter().sum::<f64>()/pass.stroke_ms.len() as f64,
        "paint_stroke_p50_ms":stroke_p50,"paint_strokes_ms":pass.stroke_ms,"paint_total_ms":pass.total_ms,"paint_touched_texels":pass.touched,
        "frame_render_ms":frame_render_ms,"strip_frame_ms":strip.frame_ms,"strip_render_ms":strip.total_ms,
        "painted_png":path_file(&macro_path)?,"painted_frame_png":path_file(&pose_path)?,"motion_strip_png":path_file(&motion_path)?,
        "painted_glb":path_file(&painted_glb)?,"painted_glb_sha256":sha256(File::open(&painted_glb)?)?,
        "painted_png_sha256":sha256(File::open(&macro_path)?)?,"motion_strip_sha256":sha256(File::open(&motion_path)?)?,
    });
    json_file(&out.join("stage6-checkpoint.json"), &result)?;
    print(&result)
}
