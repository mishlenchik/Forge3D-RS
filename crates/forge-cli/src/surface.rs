//! Stage 5 shell entry points and reproducible industrial surface coupon.
use forge_core::{
    BakeConfig, BooleanOp, ForgeError, GpuAdapterInfo, Material, Mesh, Part, RenderOverlayMode,
    Result, Scene, SculptOverlays, Transform, UvUnwrapParams, Vec3, VoxelRemeshParams,
};
use forge_geom::{apply_modifier, primitive, Modifier, Primitive};
use forge_render::RenderOptions;
use serde_json::json;
use std::{
    fs::{self, File, OpenOptions},
    io::{self, Read, Write},
    path::{Path, PathBuf},
    time::{SystemTime, UNIX_EPOCH},
};

const WIDTH: u32 = 640;
const HEIGHT: u32 = 480;
pub(crate) const NVIDIA: u32 = 0x10de;
pub(crate) const RTX_4060: &str = "RTX 4060";
const VOXEL_SIZE: f32 = 0.009;

pub enum StudyMode<'a> {
    Preview,
    RawMeshes,
    BakeOnly,
    ExportApproved(&'a Path),
}

fn coupon_material() -> Material {
    Material {
        name: "oxide blued steel".into(),
        base_color: [0.12, 0.17, 0.24, 1.],
        roughness: 0.39,
        metallic: 0.82,
        ..Material::default()
    }
}

fn housing() -> Result<Mesh> {
    let plate = primitive(&Primitive::Box {
        size: Vec3::new(0.8, 0.15, 0.58),
    })?;
    apply_modifier(&plate, &Modifier::Bevel { width: 0.037 })
}

fn fixture_scene(mesh: Mesh) -> Scene {
    Scene {
        name: "HELIO surface study / oxide-steel gimbal seat".into(),
        parts: vec![Part {
            id: "gimbal_seat".into(),
            label: "Gimbal seat".into(),
            parent: None,
            transform: Transform::default(),
            mesh,
            material: coupon_material(),
            ..Default::default()
        }],
        ..Default::default()
    }
}

/// The separate verifier defends against driver reporting surprises; the renderer
/// also selects the target adapter before dispatch. Only the exact base/laptop
/// model qualifies, not e.g. RTX 4060 Ti or an integrated adapter.
pub(crate) fn is_rtx_4060(info: &GpuAdapterInfo) -> bool {
    let model = info
        .name
        .split_whitespace()
        .collect::<Vec<_>>()
        .join(" ")
        .to_ascii_lowercase();
    let exact_name = [
        "nvidia geforce rtx 4060",
        "nvidia geforce rtx 4060 laptop gpu",
        "nvidia rtx 4060",
        "nvidia rtx 4060 laptop gpu",
        "geforce rtx 4060",
        "geforce rtx 4060 laptop gpu",
        "rtx 4060",
        "rtx 4060 laptop gpu",
    ]
    .contains(&model.as_str());
    exact_name
        && info.vendor == NVIDIA
        && info.device_type.eq_ignore_ascii_case("discretegpu")
        && ["dx12", "vulkan"]
            .iter()
            .any(|b| info.backend.eq_ignore_ascii_case(b))
}

pub(crate) fn path_is_png(path: &Path) -> bool {
    path.extension()
        .is_some_and(|ext| ext.eq_ignore_ascii_case("png"))
}

pub(crate) fn read_png_dimensions(path: &Path) -> Result<(u32, u32, u64)> {
    let mut file = File::open(path)?;
    let size = file.metadata()?.len();
    let mut header = [0u8; 24];
    file.read_exact(&mut header)?;
    if header[..8] != *b"\x89PNG\r\n\x1a\n"
        || header[8..16] != *b"\x00\x00\x00\x0dIHDR"
        || size <= 33
    {
        return Err(ForgeError(format!(
            "not a valid PNG frame header: {}",
            path.display()
        )));
    }
    let w = u32::from_be_bytes(header[16..20].try_into().expect("four header bytes"));
    let h = u32::from_be_bytes(header[20..24].try_into().expect("four header bytes"));
    if w == 0 || h == 0 {
        return Err(ForgeError("PNG frame dimensions cannot be zero".into()));
    }
    Ok((w, h, size))
}

/// A private same-directory stage prevents the publication of wrong-adapter or
/// failed frames. The destination itself is opened with create_new.
pub(crate) struct SmokeStage(pub(crate) PathBuf);
impl SmokeStage {
    pub(crate) fn create(neighbor: &Path) -> Result<Self> {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|e| ForgeError(format!("could not allocate smoke staging: {e}")))?
            .as_nanos();
        let parent = neighbor
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        let builder = &mut fs::DirBuilder::new();
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            builder.mode(0o700);
        }
        for i in 0..8 {
            let dir = parent.join(format!(
                ".forge-native-frame-{}-{now}-{i}",
                std::process::id()
            ));
            match builder.create(&dir) {
                Ok(()) => return Ok(Self(dir)),
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
                Err(e) => {
                    return Err(ForgeError(format!(
                        "cannot stage frame in {}: {e}",
                        parent.display()
                    )))
                }
            }
        }
        Err(ForgeError(
            "could not allocate a unique smoke staging directory".into(),
        ))
    }
}
impl Drop for SmokeStage {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

pub(crate) fn publish_frame(staged: &Path, path: &Path) -> Result<()> {
    let mut input = File::open(staged)?;
    let mut output = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(path)
        .map_err(|e| ForgeError(format!("cannot create fresh frame {}: {e}", path.display())))?;
    let result = io::copy(&mut input, &mut output).and_then(|_| output.flush());
    if result.is_err() {
        drop(output);
        let _ = fs::remove_file(path);
    }
    result.map_err(Into::into)
}

pub fn smoke(path: &Path) -> Result<()> {
    if !path_is_png(path) {
        return Err(ForgeError(
            "gpu-smoke output must have a .png extension".into(),
        ));
    }
    match path.symlink_metadata() {
        Ok(_) => {
            return Err(ForgeError(format!(
                "gpu-smoke will not overwrite {}",
                path.display()
            )))
        }
        Err(e) if e.kind() == io::ErrorKind::NotFound => (),
        Err(e) => return Err(e.into()),
    }
    let stage = SmokeStage::create(path)?;
    let staged = stage.0.join("frame.png");
    let scene = fixture_scene(housing()?);
    let info = forge_render::render_native_frame_on(
        &scene,
        &staged,
        &RenderOptions {
            width: WIDTH,
            height: HEIGHT,
        },
        NVIDIA,
        RTX_4060,
    )?;
    if !is_rtx_4060(&info) {
        return Err(ForgeError(format!(
            "adapter did not qualify as an NVIDIA RTX 4060 on DX12/Vulkan: {} / {} / {}",
            info.name, info.backend, info.device_type
        )));
    }
    let (w, h, bytes) = read_png_dimensions(&staged)?;
    if (w, h) != (WIDTH, HEIGHT) {
        return Err(ForgeError(format!(
            "rendered frame dimensions did not match request: {w}x{h}"
        )));
    }
    publish_frame(&staged, path)?;
    println!(
        "{}",
        json!({
            "status":"passed","backend":info.backend.to_ascii_lowercase(),
            "adapter":{"name":info.name,"device_type":info.device_type.to_ascii_lowercase(),
                "vendor":info.vendor,"device":info.device,"driver":info.driver,"driver_info":info.driver_info},
            "requested_adapter":"NVIDIA RTX 4060 (including Laptop GPU)",
            "software_fallback":false,"headless":true,
            "frame":{"path":path,"width":w,"height":h,"bytes":bytes}
        })
    );
    Ok(())
}

fn raw_coupon() -> Result<Mesh> {
    let housing = housing()?;
    let mut seat = primitive(&Primitive::UvSphere {
        radius: 1.,
        segments: 48,
        rings: 24,
    })?;
    for p in &mut seat.positions {
        *p = *p * Vec3::new(0.291, 0.23, 0.225) + Vec3::Y * 0.025;
    }
    let grid = VoxelRemeshParams {
        voxel_size: VOXEL_SIZE,
        max_cells: 8_000_000,
    };
    let merged = forge_geom::voxel_boolean(&housing, &seat, BooleanOp::Union, &grid)?;
    let mut bore = primitive(&Primitive::Cylinder {
        radius: 0.124,
        height: 0.61,
        segments: 64,
    })?;
    for p in &mut bore.positions {
        *p += Vec3::new(0.04, 0.07, 0.0);
    }
    forge_geom::voxel_boolean(&merged, &bore, BooleanOp::Difference, &grid)
}

pub fn study(out: &Path, resolution: u32, mode: StudyMode<'_>) -> Result<()> {
    if !matches!(resolution, 2048 | 4096) {
        return Err(ForgeError("surface-study resolution: 2048 or 4096".into()));
    }
    if let StudyMode::ExportApproved(path) = &mode {
        if !path_is_png(path) {
            return Err(ForgeError(
                "provide the delivered PBR bake 02 preview PNG with --export-approved".into(),
            ));
        }
        let (w, h, _) = read_png_dimensions(path)?;
        if w < 640 || h < 360 {
            return Err(ForgeError(
                "PBR bake 02 approval requires a reviewable preview image (at least 640x360)"
                    .into(),
            ));
        }
    }
    std::fs::create_dir_all(out)?;
    if fs::read_dir(out)?.next().is_some() {
        return Err(ForgeError(format!(
            "surface-study requires a new/empty output directory: {}",
            out.display()
        )));
    }
    let raw = raw_coupon()?;
    let mesh = forge_geom::finish_bore(
        &raw,
        VOXEL_SIZE,
        Vec3::new(0.04, 0.07, 0.),
        0.124,
        Vec3::Y * 0.025,
        Vec3::new(0.291, 0.23, 0.225),
        0.075,
    )?;
    if !forge_geom::is_watertight(&mesh) || !forge_geom::is_manifold(&mesh) {
        return Err(ForgeError(
            "surface study boolean result is not a closed manifold".into(),
        ));
    }
    if matches!(mode, StudyMode::RawMeshes) {
        forge_agent::write_scene_json(&fixture_scene(raw), &out.join("surface_study_before.json"))?;
        forge_agent::write_scene_json(&fixture_scene(mesh), &out.join("surface_study_after.json"))?;
        return Ok(());
    }
    let atlas = forge_geom::uv_unwrap(
        &mesh,
        &UvUnwrapParams {
            width: resolution,
            height: resolution,
            padding: resolution / 512,
            texels_per_unit: None,
        },
    )?;
    let uv_metrics = forge_geom::uv_atlas_metrics(&atlas)?;
    println!(
        "{}",
        json!({
            "stage": "unwrap", "triangles": atlas.mesh.triangle_count(), "islands": atlas.islands.len(),
            "texels_per_unit": atlas.density.achieved, "resolution": resolution,
            "volume": forge_geom::signed_volume(&mesh),
        "metrics": uv_metrics,
        })
    );
    let scene = fixture_scene(mesh);
    if matches!(mode, StudyMode::Preview) {
        forge_render::render_sheet_with_mode(
            &scene,
            &out.join("surface_study_preview.png"),
            &RenderOptions {
                width: 1560,
                height: 1140,
            },
            &SculptOverlays::default(),
            RenderOverlayMode::CleanPresentation,
        )?;
        return Ok(());
    }
    let start = std::time::Instant::now();
    let material = coupon_material();
    let baked = forge_render::bake_pbr_maps(
        &atlas,
        &material,
        &BakeConfig {
            resolution,
            ..BakeConfig::default()
        },
    )?;
    println!(
        "{}",
        json!({"stage":"bake","wall_ms":start.elapsed().as_secs_f64()*1000.,
        "resolution":resolution,"adapter": baked.adapter})
    );
    if matches!(mode, StudyMode::ExportApproved(_)) {
        forge_io::export_baked_pbr_glb(&atlas, &material, &baked, out.join("surface_study.glb"))?;
    }
    let out_images = [
        ("albedo", &baked.base_color, true),
        ("metallic_roughness", &baked.metallic_roughness, false),
        ("normal", &baked.normal, false),
        ("ao", &baked.ao, false),
        ("curvature", &baked.curvature, false),
    ];
    for (name, rgba, srgb) in out_images {
        if !rgba.is_empty() {
            forge_io::write_baked_png(
                out.join(format!("{name}.png")),
                baked.width,
                baked.height,
                rgba,
                srgb,
            )?;
        }
    }
    Ok(())
}
