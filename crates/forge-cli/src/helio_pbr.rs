//! Reproducible 607-chart HELIO PBR package and texture-aware off-screen proof.
use crate::{
    sha::sha256,
    surface::{
        is_rtx_4060, path_is_png, publish_frame, read_png_dimensions, SmokeStage, NVIDIA, RTX_4060,
    },
};
use forge_core::{BakeConfig, BakeMap, ForgeError, Mesh, Result, UvUnwrapParams};
use forge_render::RenderOptions;
use serde_json::json;
use std::{
    fs::{self, File},
    io::{self, Read},
    path::Path,
    time::Instant,
};

const RESOLUTION: u32 = 2048;
const AO_SAMPLES: u32 = 64;
const CHARTS: usize = 607;
const MAX_GLB_BYTES: u64 = 512 * 1024 * 1024;
const POSE_CLIP: &str = "idle_and_scan";
const POSE_SECONDS: f32 = 1.65;
const FRAME_WIDTH: u32 = 1600;
const FRAME_HEIGHT: u32 = 1200;

fn err(message: impl Into<String>) -> ForgeError {
    ForgeError(message.into())
}

fn file_sha(path: &Path) -> Result<String> {
    Ok(sha256(File::open(path)?)?)
}

fn executable_sha() -> Result<String> {
    file_sha(&std::env::current_exe()?)
}

pub fn bake(out: &Path) -> Result<()> {
    let began = Instant::now();
    fs::create_dir_all(out)?;
    if fs::read_dir(out)?.next().is_some() {
        return Err(err(format!(
            "helio-pbr requires a new or empty directory: {}",
            out.display()
        )));
    }
    let rig = forge_geom::helio_v2()?;
    let mut source_mesh = Mesh::default();
    let mut materials = Vec::with_capacity(rig.scene.parts.len());
    let mut face_materials = Vec::new();
    for part in &rig.scene.parts {
        if part.mesh.positions.is_empty() || part.mesh.faces.is_empty() {
            return Err(err(format!("{} has no atlas source geometry", part.id)));
        }
        let world = rig.scene.world_matrix(&part.id)?;
        if !world.is_finite()
            || world.determinant() <= 0.
            || part.mesh.positions.len() != part.mesh.normals.len()
        {
            return Err(err(format!(
                "{} has incomplete normals or invalid atlas transform",
                part.id
            )));
        }
        let offset = u32::try_from(source_mesh.positions.len())
            .map_err(|_| err("HELIO source vertex count exceeds u32"))?;
        let material_id =
            u32::try_from(materials.len()).map_err(|_| err("HELIO material count exceeds u32"))?;
        let n = world.inverse().transpose();
        source_mesh.positions.extend(
            part.mesh
                .positions
                .iter()
                .map(|&p| world.transform_point3(p)),
        );
        source_mesh.normals.extend(
            part.mesh
                .normals
                .iter()
                .map(|&p| n.transform_vector3(p).normalize()),
        );
        for face in &part.mesh.faces {
            source_mesh.faces.push(
                face.iter()
                    .map(|&v| {
                        offset
                            .checked_add(v)
                            .ok_or_else(|| err("HELIO combined face index overflow"))
                    })
                    .collect::<Result<Vec<_>>>()?,
            );
        }
        face_materials.extend(std::iter::repeat_n(material_id, part.mesh.triangle_count()));
        materials.push(part.material.clone());
    }
    let uv_time = Instant::now();
    let atlas = forge_geom::uv_unwrap(
        &source_mesh,
        &UvUnwrapParams {
            width: RESOLUTION,
            height: RESOLUTION,
            padding: 4,
            texels_per_unit: None,
        },
    )?;
    let qc = forge_geom::uv_atlas_metrics(&atlas)?;
    if atlas.islands.len() != CHARTS
        || atlas.mesh.triangle_count() != face_materials.len()
        || atlas.source_vertices.len() != atlas.mesh.positions.len()
        || !atlas
            .mesh
            .triangles()
            .zip(source_mesh.triangles())
            .all(|(atlas_face, raw_face)| {
                atlas_face.map(|v| atlas.source_vertices.get(v as usize).copied())
                    == raw_face.map(Some)
            })
    {
        return Err(err(format!("HELIO approved atlas or face/weight ordering changed; expected exactly {CHARTS} charts, found {}",atlas.islands.len())));
    }
    let uv_ms = uv_time.elapsed().as_secs_f64() * 1000.;
    let cfg = BakeConfig {
        resolution: RESOLUTION,
        ao_samples: AO_SAMPLES,
        maps: vec![
            BakeMap::Albedo,
            BakeMap::Normal,
            BakeMap::Roughness,
            BakeMap::Metallic,
            BakeMap::Ao,
            BakeMap::Curvature,
        ],
        ..BakeConfig::default()
    };
    let bake_time = Instant::now();
    let baked = forge_render::bake_pbr_materials(&atlas, &materials, &face_materials, &cfg)?;
    let bake_ms = bake_time.elapsed().as_secs_f64() * 1000.;
    let expected = RESOLUTION as usize * RESOLUTION as usize * 4;
    let maps = [
        ("albedo.png", baked.base_color.as_slice(), true),
        (
            "metallic_roughness.png",
            baked.metallic_roughness.as_slice(),
            false,
        ),
        ("normal.png", baked.normal.as_slice(), false),
        ("ao.png", baked.ao.as_slice(), false),
        ("curvature.png", baked.curvature.as_slice(), false),
    ];
    if (baked.width, baked.height) != (RESOLUTION, RESOLUTION)
        || baked.adapter.name.trim().is_empty()
        || maps.iter().any(|(_, pixels, _)| pixels.len() != expected)
    {
        return Err(err(
            "incomplete 2K WGPU texture bake; no assets were published",
        ));
    }
    let stage = SmokeStage::create(&out.join("helio_v2_textured.glb"))?;
    let glb_name = "helio_v2_textured.glb";
    let glb = stage.0.join(glb_name);
    forge_io::export_baked_rig_glb(&atlas, &rig, &materials, &face_materials, &baked, &glb)?;
    let mut artifacts = serde_json::Map::new();
    let mut publication = vec![glb_name];
    artifacts.insert(
        glb_name.into(),
        json!({"bytes":fs::metadata(&glb)?.len(),"sha256":file_sha(&glb)?}),
    );
    for (name, rgba, srgb) in maps {
        let dest = stage.0.join(name);
        forge_io::write_baked_png(&dest, baked.width, baked.height, rgba, srgb)?;
        artifacts.insert(
            name.into(),
            json!({"bytes":fs::metadata(&dest)?.len(),"sha256":file_sha(&dest)?,"srgb":srgb}),
        );
        publication.push(name);
    }
    let rig_bytes = serde_json::to_vec(&rig)
        .map_err(|e| err(format!("could not serialize deterministic source rig: {e}")))?;
    let report = json!({
        "status":"passed",
        "mode":"wgpu-pbr-bake",
        "adapter":baked.adapter,
        "software_adapter":software_adapter(&baked.adapter),
        "cpu_fallback":false,
        "rig_source_sha256":sha256(rig_bytes.as_slice())?,
        "executable_sha256":executable_sha()?,
        "source_vertices":source_mesh.positions.len(),
        "atlas_vertices":atlas.mesh.positions.len(),
        "triangles":atlas.mesh.triangle_count(),
        "source_materials":materials.len(),
        "uv":{"islands":atlas.islands.len(),"padding":atlas.padding,"overlaps":0,"metrics":qc,"wall_ms":uv_ms},
        "bake":{"width":baked.width,"height":baked.height,"ao_samples":cfg.ao_samples,"ao_distance_m":cfg.ao_distance,
            "maps":cfg.maps,"wall_ms":bake_ms},
        "preview_pose":{"clip":POSE_CLIP,"time_seconds":POSE_SECONDS},
        "elapsed_ms":began.elapsed().as_secs_f64()*1000.,
        "artifacts":artifacts,
    });
    let report_name = "helio_v2_pbr_bake.json";
    fs::write(
        stage.0.join(report_name),
        serde_json::to_vec_pretty(&report).map_err(|e| err(e.to_string()))?,
    )?;
    publication.push(report_name);
    let mut published = Vec::new();
    for name in publication {
        let dst = out.join(name);
        if let Err(e) = publish_frame(&stage.0.join(name), &dst) {
            for owned in published {
                let _ = fs::remove_file(owned);
            }
            return Err(e);
        }
        published.push(dst);
    }
    println!("{report}");
    Ok(())
}

fn software_adapter(info: &forge_core::GpuAdapterInfo) -> bool {
    let name = info.name.to_ascii_lowercase();
    info.device_type.eq_ignore_ascii_case("cpu")
        || [
            "llvmpipe",
            "lavapipe",
            "swiftshader",
            "softpipe",
            "warp",
            "software",
        ]
        .iter()
        .any(|t| name.contains(t))
}

fn verify_out(path: &Path) -> Result<()> {
    if !path_is_png(path) {
        return Err(err("textured frame output must have a .png extension"));
    }
    match path.symlink_metadata() {
        Ok(_) => Err(err(format!("will not overwrite {}", path.display()))),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
    }
}

fn read_exact_glb(path: &Path) -> Result<Vec<u8>> {
    if !path
        .extension()
        .is_some_and(|ext| ext.eq_ignore_ascii_case("glb"))
    {
        return Err(err(
            "--input must name the final texture-embedded .glb file",
        ));
    }
    let mut bytes = Vec::new();
    File::open(path)?
        .take(MAX_GLB_BYTES + 1)
        .read_to_end(&mut bytes)?;
    if bytes.len() as u64 > MAX_GLB_BYTES || bytes.get(..4) != Some(b"glTF") {
        return Err(err("--input is not a binary glTF or exceeds 512 MiB"));
    }
    Ok(bytes)
}

pub fn textured_frame(path: &Path, input: &Path, native_rtx: bool) -> Result<()> {
    if !native_rtx && cfg!(windows) {
        return Err(err(
            "use the strict gpu-smoke --input route on Windows; textured-preview is for cloud QA",
        ));
    }
    verify_out(path)?;
    let bytes = read_exact_glb(input)?;
    let input_digest = sha256(bytes.as_slice())?;
    let asset = forge_io::decode_textured_glb(&bytes)?;
    let pose = asset
        .pose
        .as_ref()
        .filter(|p| p.clip == POSE_CLIP && (p.time_seconds - POSE_SECONDS).abs() < 1e-5)
        .ok_or_else(|| err("input has no validated HELIO preview pose: idle_and_scan @ 1.65 s"))?;
    let texels = (RESOLUTION as usize) * (RESOLUTION as usize) * 4;
    if (asset.baked.width, asset.baked.height) != (RESOLUTION, RESOLUTION)
        || [
            &asset.baked.base_color,
            &asset.baked.metallic_roughness,
            &asset.baked.normal,
            &asset.baked.ao,
        ]
        .into_iter()
        .any(|map| map.len() != texels)
        || asset.scene.triangle_count() == 0
        || asset.scene.parts.len() != asset.tangents.len()
        || asset
            .scene
            .parts
            .iter()
            .zip(&asset.tangents)
            .any(|(part, t)| t.len() != part.mesh.positions.len())
    {
        return Err(err(
            "input does not contain the full HELIO 2K PBR inputs and posed geometry with tangents",
        ));
    }
    let stage = SmokeStage::create(path)?;
    let frame = stage.0.join("frame.png");
    let start = Instant::now();
    let info = forge_render::render_textured_frame_on(
        &asset.scene,
        &asset.tangents,
        &asset.baked,
        &frame,
        &RenderOptions {
            width: FRAME_WIDTH,
            height: FRAME_HEIGHT,
        },
        native_rtx.then_some((NVIDIA, RTX_4060)),
    )?;
    let elapsed = start.elapsed().as_secs_f64() * 1000.;
    let software = software_adapter(&info);
    if native_rtx && (!is_rtx_4060(&info) || software) {
        return Err(err(format!(
            "render did not use NVIDIA RTX 4060 on DX12/Vulkan: {} / {} / {}",
            info.name, info.backend, info.device_type
        )));
    }
    let (width, height, frame_bytes) = read_png_dimensions(&frame)?;
    if (width, height) != (FRAME_WIDTH, FRAME_HEIGHT) {
        return Err(err(
            "rendered PNG dimensions were not the requested evidence size",
        ));
    }
    let report = json!({
        "status":"passed","mode":"wgpu-textured-pbr","headless":true,
        "backend":info.backend.to_ascii_lowercase(),
        "adapter":{"name":info.name,"device_type":info.device_type.to_ascii_lowercase(),
            "vendor":info.vendor,"device":info.device,"driver":info.driver,"driver_info":info.driver_info},
        "requested_adapter":native_rtx.then_some("NVIDIA RTX 4060 (including Laptop GPU)"),
        "software_adapter":software,"software_fallback":false,"cpu_fallback":false,
        "input_sha256":input_digest,"executable_sha256":executable_sha()?,
        "asset":{"path":input,"sha256":input_digest,"bytes":bytes.len(),"mode":"embedded_glb",
            "pose":pose,"vertices":asset.scene.parts.iter().map(|p|p.mesh.positions.len()).sum::<usize>(),
            "triangles":asset.scene.triangle_count(),"texture_width":asset.baked.width,"texture_height":asset.baked.height,
            "maps":["albedo","metallic_roughness","normal","ao"]},
        "frame":{"path":path,"width":width,"height":height,"bytes":frame_bytes,"sha256":file_sha(&frame)?},
        "wall_ms":elapsed,
        "presentation":{"camera":"Forge3D studio three-quarter","overlays":false,"pose":pose}
    });
    publish_frame(&frame, path)?;
    println!("{report}");
    Ok(())
}

/// Stage 7 uses the exact gauntlet GLB rather than an ornamental scene or
/// a substituted adapter. Staging prevents accidentally publishing a CPU frame.
pub fn gauntlet(input: &Path, path: &Path) -> Result<()> {
    if !cfg!(windows) {
        return Err(err(
            "stage7-rtx requires native Windows NVIDIA RTX 4060 Vulkan",
        ));
    }
    verify_out(path)?;
    let bytes = read_exact_glb(input)?;
    let asset = forge_io::decode_textured_glb(&bytes)?;
    let stage = SmokeStage::create(path)?;
    let frame = stage.0.join("frame.png");
    let opts = RenderOptions {
        width: FRAME_WIDTH,
        height: FRAME_HEIGHT,
    };
    let start = Instant::now();
    let info = forge_render::stage7::render_gauntlet_textured_frame(
        &asset.scene,
        &asset.baked,
        &frame,
        &opts,
        true,
    )?;
    let elapsed = start.elapsed().as_secs_f64() * 1000.;
    if !is_rtx_4060(&info)
        || !info.backend.eq_ignore_ascii_case("vulkan")
        || software_adapter(&info)
    {
        return Err(err(format!(
            "native RTX4060 Vulkan required; got {} {}",
            info.name, info.backend
        )));
    }
    let (width, height, frame_bytes) = read_png_dimensions(&frame)?;
    if (width, height) != (opts.width, opts.height) {
        return Err(err("unexpected gauntlet frame size"));
    }
    let report = json!({"status":"passed","mode":"stage7-gauntlet","backend":"vulkan","headless":true,
        "adapter":{"name":info.name,"device_type":info.device_type,"vendor":info.vendor,"device":info.device,
         "driver":info.driver,"driver_info":info.driver_info},"software_fallback":false,
        "input_sha256":sha256(bytes.as_slice())?,"executable_sha256":executable_sha()?,
        "asset":{"texture_width":asset.baked.width,"texture_height":asset.baked.height,
        "triangles":asset.scene.triangle_count(),"pose":asset.pose},
        "frame":{"width":width,"height":height,"bytes":frame_bytes,"sha256":file_sha(&frame)?},"wall_ms":elapsed});
    publish_frame(&frame, path)?;
    println!("{report}");
    Ok(())
}
