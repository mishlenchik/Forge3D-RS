//! Session-scoped UV inspection and explicitly published GPU texture bakes.
use crate::{err, mcp::output_path, transform_mesh, Session};
use forge_core::{BakeConfig, BakeMap, BakedPbr, Material, Mesh, Result, UvAtlas, UvUnwrapParams};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{
    collections::HashSet,
    fs::{self, File, OpenOptions},
    io::{self, BufWriter, Write},
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
    time::{SystemTime, UNIX_EPOCH},
};

const MIN_TEXTURE: u32 = 64;
const MAX_TEXTURE: u32 = 4096;
const MAX_SOURCE_TRIANGLES: usize = 200_000;
const MAX_SOURCE_VERTICES: usize = 400_000;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
enum UvSource {
    #[default]
    Scene,
    RigBind,
}

pub(crate) struct CachedAtlas {
    atlas: UvAtlas,
    part: String,
    source: UvSource,
    revision: u64,
    material: Material,
}
impl CachedAtlas {
    pub(crate) fn uses_rig_bind(&self) -> bool {
        self.source == UvSource::RigBind
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct UnwrapInput {
    part: String,
    #[serde(default)]
    source: UvSource,
    width: Option<u32>,
    height: Option<u32>,
    padding: Option<u32>,
    texels_per_unit: Option<f32>,
    /// Optional serialized atlas with the complete seam-to-source vertex map.
    atlas_path: Option<String>,
}
impl UnwrapInput {
    fn params(&self) -> Result<UvUnwrapParams> {
        let d = UvUnwrapParams::default();
        let width = self.width.unwrap_or(d.width);
        let height = self.height.unwrap_or(width);
        validate_texture_size(width, "width")?;
        validate_texture_size(height, "height")?;
        let padding = self.padding.unwrap_or(d.padding);
        if !(1..=64).contains(&padding) || padding > width.min(height) / 8 {
            return Err(err("padding must be 1..64 texels and no more than one eighth of the shorter atlas edge"));
        }
        if self
            .texels_per_unit
            .is_some_and(|d| !(0.0 < d && d <= 1_000_000.0))
        {
            return Err(err("texels_per_unit must be finite and in (0, 1000000]; omit it to fit the atlas automatically"));
        }
        Ok(UvUnwrapParams {
            width,
            height,
            padding,
            texels_per_unit: self.texels_per_unit,
        })
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct BakeInput {
    part: String,
    path: String,
    resolution: Option<u32>,
    maps: Option<Vec<BakeMap>>,
    ao_samples: Option<u32>,
    ao_distance: Option<f32>,
    normal_strength: Option<f32>,
    #[serde(default)]
    diagnostics: DiagnosticPaths,
}
#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct DiagnosticPaths {
    normal: Option<String>,
    curvature: Option<String>,
    ao: Option<String>,
}

impl BakeInput {
    fn config(&self, atlas_size: (u32, u32)) -> Result<BakeConfig> {
        let defaults = BakeConfig::default();
        let resolution = self.resolution.unwrap_or(atlas_size.0);
        validate_texture_size(resolution, "resolution")?;
        if (resolution, resolution) != atlas_size {
            return Err(err(format!(
                "PBR bake resolution {resolution} does not match the cached {}x{} atlas; run uv_unwrap with equal width and height={resolution}",
                atlas_size.0, atlas_size.1
            )));
        }
        let maps = self.maps.clone().unwrap_or(defaults.maps);
        let unique: HashSet<_> = maps.iter().collect();
        if maps.is_empty() || maps.len() > 6 || unique.len() != maps.len() {
            return Err(err("maps must select 1..6 distinct entries: albedo, normal, roughness, metallic, ao, curvature"));
        }
        for (kind, path) in self.diagnostic_paths() {
            if path.is_some() && !maps.contains(&kind) {
                return Err(err(format!("selected diagnostics request {kind:?}; include it in maps or omit that PNG path")));
            }
        }
        let ao_samples = self.ao_samples.unwrap_or(defaults.ao_samples);
        if !(1..=64).contains(&ao_samples) {
            return Err(err(
                "ao_samples must be 1..64; omit it to use the release default (64)",
            ));
        }
        let ao_distance = self.ao_distance.unwrap_or(defaults.ao_distance);
        if !(0.0 < ao_distance && ao_distance <= 100.0) {
            return Err(err("ao_distance must be finite and in (0, 100] metres"));
        }
        let normal_strength = self.normal_strength.unwrap_or(defaults.normal_strength);
        if !(0.0..=8.0).contains(&normal_strength) {
            return Err(err("normal_strength must be finite and in 0..8"));
        }
        Ok(BakeConfig {
            resolution,
            maps,
            ao_samples,
            ao_distance,
            normal_strength,
        })
    }

    fn diagnostic_paths(&self) -> [(BakeMap, Option<&str>); 3] {
        [
            (BakeMap::Normal, self.diagnostics.normal.as_deref()),
            (BakeMap::Curvature, self.diagnostics.curvature.as_deref()),
            (BakeMap::Ao, self.diagnostics.ao.as_deref()),
        ]
    }
}

fn validate_texture_size(size: u32, name: &str) -> Result<()> {
    if !(MIN_TEXTURE..=MAX_TEXTURE).contains(&size) {
        return Err(err(format!("{name} must be {MIN_TEXTURE}..{MAX_TEXTURE} texels; use 2048 or 4096 for release outputs")));
    }
    Ok(())
}

fn mesh_budget(mesh: &Mesh) -> Result<()> {
    let count = mesh.triangle_count();
    if count == 0 {
        return Err(err(
            "selected part has no triangular surface; build a mesh before unwrapping",
        ));
    }
    if count > MAX_SOURCE_TRIANGLES || mesh.positions.len() > MAX_SOURCE_VERTICES {
        return Err(err(format!("UV budget exceeded: {count} triangles, {} vertices; split the part or simplify to at most {MAX_SOURCE_TRIANGLES} triangles and {MAX_SOURCE_VERTICES} vertices", mesh.positions.len())));
    }
    Ok(())
}

fn verify_lineage(atlas: &UvAtlas, source: &Mesh) -> Result<()> {
    if atlas.source_vertices.len() != atlas.mesh.positions.len()
        || atlas.mesh.positions.len() != atlas.mesh.uvs.len()
        || atlas.mesh.faces.len() != source.triangle_count()
        || atlas.mesh.faces.iter().any(|f| f.len() != 3)
        || atlas
            .source_vertices
            .iter()
            .any(|&v| v as usize >= source.positions.len())
        || !atlas
            .mesh
            .positions
            .iter()
            .zip(&atlas.source_vertices)
            .all(|(a, &v)| *a == source.positions[v as usize])
        || !atlas
            .mesh
            .triangles()
            .zip(source.triangles())
            .all(|(out, input)| {
                out.map(|v| atlas.source_vertices.get(v as usize).copied()) == input.map(Some)
            })
    {
        return Err(err("UV engine returned an atlas whose seams no longer match the source topology; no atlas was activated"));
    }
    Ok(())
}

pub(crate) fn unwrap(args: Value, session: &mut Session, root: &Path) -> Result<Value> {
    let request: UnwrapInput = serde_json::from_value(args)
        .map_err(|e| err(format!("invalid uv_unwrap arguments: {e}")))?;
    let parameters = request.params()?;
    let target = request
        .atlas_path
        .as_deref()
        .map(|name| checked_new_output(root, name, "json"))
        .transpose()?;
    let scene = match request.source {
        UvSource::Scene => session.scene(),
        UvSource::RigBind => {
            &session
                .active_rig
                .as_ref()
                .ok_or_else(|| {
                    err("source=rig_bind requires an active rig; call rig_auto_bind first")
                })?
                .document
                .scene
        }
    };
    let part = scene.part(&request.part).ok_or_else(|| {
        err(format!(
            "unknown part {:?} in {:?}; inspect the scene or check the rig's part IDs",
            request.part, request.source
        ))
    })?;
    mesh_budget(&part.mesh)?;
    let world_matrix = scene.world_matrix(&part.id)?;
    let mirrored = world_matrix.determinant() < 0.;
    let mut world_mesh = transform_mesh(&part.mesh, world_matrix);
    if mirrored {
        // Anchor each fan to the original vertex and retain triangle order while
        // fixing orientation. UV seam indices still reference the original mesh.
        world_mesh.faces = part
            .mesh
            .triangles()
            .map(|[a, b, c]| vec![a, c, b])
            .collect();
    }
    let atlas = forge_geom::uv_unwrap(&world_mesh,&parameters).map_err(|e| err(format!(
        "UV unwrap failed on {:?}: {e}. Check for degenerate faces; if the atlas cannot fit, increase atlas size or lower density/padding",part.id
    )))?;
    verify_lineage(&atlas, &world_mesh)?;
    let qc = forge_geom::uv_atlas_metrics(&atlas)
        .map_err(|e| err(format!("UV validation failed; atlas not activated: {e}")))?;
    let result = json!({
        "part":request.part, "source":request.source, "scene_revision":session.revision(),
        "atlas_path":request.atlas_path, "width":atlas.width, "height":atlas.height,
        "padding":atlas.padding, "islands":atlas.islands.len(),
        "triangles":atlas.mesh.triangle_count(), "atlas_vertices":atlas.mesh.positions.len(),
        "original_vertices":part.mesh.positions.len(), "density_texels_per_metre":atlas.density,
        "qc":qc, "overlap_check":"passed", "source_vertex_map_retained":true,
        "space":"world_m", "mirrored_winding_fixed":mirrored, "scene_mutated":false,
        "bake_ready":atlas.width == atlas.height,
    });
    if let Some(dest) = target {
        #[derive(Serialize)]
        struct AtlasSnapshot<'a> {
            part: &'a str,
            source: UvSource,
            space: &'a str,
            atlas: &'a UvAtlas,
        }
        let stage = OutputStage::new(root)?;
        let staged = stage.0.join("atlas.json");
        let mut writer = BufWriter::new(File::create(&staged)?);
        serde_json::to_writer(
            &mut writer,
            &AtlasSnapshot {
                part: &request.part,
                source: request.source,
                space: "world_m",
                atlas: &atlas,
            },
        )
        .map_err(|e| err(format!("write UV snapshot: {e}")))?;
        writer.flush()?;
        drop(writer);
        publish_files(&[(staged, dest)])?;
    }
    session.cached_uv = Some(CachedAtlas {
        atlas,
        part: request.part,
        source: request.source,
        revision: session.revision(),
        material: part.material.clone(),
    });
    Ok(result)
}

fn verify_baked(baked: &BakedPbr, cfg: &BakeConfig) -> Result<()> {
    if (baked.width, baked.height) != (cfg.resolution, cfg.resolution)
        || baked.adapter.name.trim().is_empty()
        || baked.adapter.backend.trim().is_empty()
    {
        return Err(err("baker did not report a real WGPU adapter and the requested dimensions; no texture files were published"));
    }
    let bytes = (cfg.resolution as usize) * (cfg.resolution as usize) * 4;
    let expected = [
        (cfg.maps.contains(&BakeMap::Albedo), &baked.base_color),
        (
            cfg.maps.contains(&BakeMap::Metallic) || cfg.maps.contains(&BakeMap::Roughness),
            &baked.metallic_roughness,
        ),
        (cfg.maps.contains(&BakeMap::Normal), &baked.normal),
        (cfg.maps.contains(&BakeMap::Ao), &baked.ao),
        (cfg.maps.contains(&BakeMap::Curvature), &baked.curvature),
    ];
    if expected.into_iter().any(|(requested, image)| {
        if requested {
            image.len() != bytes
        } else {
            !image.is_empty() && image.len() != bytes
        }
    }) {
        return Err(err(
            "WGPU returned a missing or incomplete texture; no outputs were published",
        ));
    }
    Ok(())
}

pub(crate) fn bake(args: Value, session: &Session, root: &Path) -> Result<Value> {
    let request: BakeInput = serde_json::from_value(args)
        .map_err(|e| err(format!("invalid bake_pbr_maps arguments: {e}")))?;
    let cache = session
        .cached_uv
        .as_ref()
        .ok_or_else(|| err("no reusable UV atlas; call uv_unwrap for this part first"))?;
    if cache.part != request.part
        || (cache.source == UvSource::Scene && cache.revision != session.revision())
    {
        return Err(err("cached atlas is stale or for a different part; rerun uv_unwrap for the exact current part"));
    }
    let cfg = request.config((cache.atlas.width, cache.atlas.height))?;
    let glb_path = checked_new_output(root, &request.path, "glb")?;
    let diagnostics = request
        .diagnostic_paths()
        .into_iter()
        .filter_map(|(kind, name)| {
            name.map(|path| checked_new_output(root, path, "png").map(|dest| (kind, path, dest)))
        })
        .collect::<Result<Vec<_>>>()?;
    let mut paths = HashSet::new();
    for path in std::iter::once(&glb_path).chain(diagnostics.iter().map(|(_, _, path)| path)) {
        if !paths.insert(path.to_string_lossy().to_lowercase()) {
            return Err(err(
                "GLB and diagnostic PNG outputs must use different paths",
            ));
        }
    }

    let stage = OutputStage::new(root)?;
    let baked = forge_render::bake_pbr_maps(&cache.atlas,&cache.material,&cfg).map_err(|e|err(format!(
        "WGPU PBR bake could not complete: {e}. Check GPU adapter availability; for large atlases, retry at lower resolution or with fewer AO samples; no CPU image fallback is used"
    )))?;
    verify_baked(&baked, &cfg)?;
    let glb_stage = stage.0.join("package.glb");
    forge_io::export_baked_pbr_glb(&cache.atlas, &cache.material, &baked, &glb_stage)
        .map_err(|e| err(format!("could not package the material GLB: {e}")))?;
    let mut ready = vec![(glb_stage, glb_path)];
    let mut names = serde_json::Map::new();
    for (map, original_path, dest) in diagnostics {
        let (name, rgba) = match map {
            BakeMap::Normal => ("normal", &baked.normal),
            BakeMap::Curvature => ("curvature", &baked.curvature),
            BakeMap::Ao => ("ao", &baked.ao),
            _ => unreachable!("diagnostic selection limited by input schema"),
        };
        let staged = stage.0.join(format!("{name}.png"));
        forge_io::write_baked_png(&staged, baked.width, baked.height, rgba, false)
            .map_err(|e| err(format!("could not write {name} PNG: {e}")))?;
        ready.push((staged, dest));
        names.insert(name.to_owned(), json!(original_path));
    }
    publish_files(&ready)?;
    let adapter_name = baked.adapter.name.to_lowercase();
    let software = baked.adapter.device_type.eq_ignore_ascii_case("cpu")
        || ["software", "llvmpipe", "lavapipe", "swiftshader", "warp"]
            .iter()
            .any(|label| adapter_name.contains(label));
    Ok(json!({
        "part":request.part,"source":cache.source,"path":request.path,
        "diagnostics":Value::Object(names),"width":baked.width,"height":baked.height,
        "maps":cfg.maps,"ao_samples":cfg.ao_samples,"ao_distance_m":cfg.ao_distance,
        "device":baked.adapter,"engine":"wgpu","software_adapter":software,"cpu_fallback":false,
        "export_kind":"static_textured_part","scene_mutated":false,
    }))
}

pub(crate) fn checked_new_output(root: &Path, name: &str, extension: &str) -> Result<PathBuf> {
    let path = output_path(root, name, &[extension])?;
    if path.symlink_metadata().is_ok() {
        return Err(err(format!(
            "output {name:?} already exists; choose a new name"
        )));
    }
    Ok(path)
}

/// Stage the complete output before publishing any of it. Publication is
/// exclusive, including if a file appeared between validation and bake.
pub(crate) struct OutputStage(pub(crate) PathBuf);
impl OutputStage {
    pub(crate) fn new(root: &Path) -> Result<Self> {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|e| err(format!("could not allocate bake workspace: {e}")))?
            .as_nanos();
        let private = &mut fs::DirBuilder::new();
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            private.mode(0o700);
        }
        for _ in 0..8 {
            let n = NEXT.fetch_add(1, Ordering::Relaxed);
            let path = root.join(format!(".forge-pbr-{}-{nonce}-{n}", std::process::id()));
            match private.create(&path) {
                Ok(()) => return Ok(Self(path)),
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
                Err(e) => {
                    return Err(err(format!(
                        "could not create private bake output workspace: {e}"
                    )))
                }
            }
        }
        Err(err("could not allocate a unique bake output workspace"))
    }
}
impl Drop for OutputStage {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
pub(crate) fn publish_files(files: &[(PathBuf, PathBuf)]) -> Result<()> {
    let mut published = Vec::new();
    let result: Result<()> = (|| {
        for (staged, dest) in files {
            let mut input = File::open(staged)?;
            let mut output = OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(dest)
                .map_err(|e| {
                    err(format!(
                        "could not create {:?}; choose an unused output name: {e}",
                        dest.file_name().unwrap_or_default()
                    ))
                })?;
            published.push(dest);
            io::copy(&mut input, &mut output)?;
            output.flush()?;
        }
        Ok(())
    })();
    if result.is_err() {
        for path in published {
            let _ = fs::remove_file(path);
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    fn call(dir: &Path, session: &mut Session, name: &str, arguments: Value) -> Value {
        let data = json!({
            "jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":name,"arguments":arguments}
        });
        let mut response = Vec::new();
        crate::mcp::serve(Cursor::new(data.to_string()), &mut response, session, dir).unwrap();
        let reply: Value = serde_json::from_slice(&response).unwrap();
        assert!(!reply["result"]["structuredContent"].is_null(), "{reply}");
        reply["result"]["structuredContent"].clone()
    }

    fn fixture(dir: &Path) -> Session {
        let mut session = Session::new("UV fixture");
        let response = call(
            dir,
            &mut session,
            "create_part",
            json!({
                "id":"plate","primitive":{"type":"box","size":[0.15,0.12,0.08]},"material":"brushed_steel"
            }),
        );
        assert_eq!(response["ok"], true, "{response}");
        session
    }

    #[test]
    fn uv_snapshot_retains_source_indices_without_mutation_and_stale_bake_is_rejected() {
        let dir = OutputStage::new(&std::env::temp_dir()).unwrap();
        let mut session = fixture(&dir.0);
        let original = session.scene().clone();
        let response = call(
            &dir.0,
            &mut session,
            "uv_unwrap",
            json!({
                "part":"plate","width":128,"atlas_path":"plate.json"
            }),
        );
        assert_eq!(response["ok"], true, "{response}");
        assert_eq!(response["result"]["overlap_check"], "passed");
        assert_eq!(response["result"]["triangles"], 12);
        assert!(response["result"]["qc"]["coverage"].as_f64().unwrap() > 0.);
        assert_eq!(*session.scene(), original);
        assert_eq!(session.revision(), 1);
        let file: Value =
            serde_json::from_slice(&fs::read(dir.0.join("plate.json")).unwrap()).unwrap();
        let atlas: UvAtlas = serde_json::from_value(file["atlas"].clone()).unwrap();
        verify_lineage(&atlas, &original.part("plate").unwrap().mesh).unwrap();
        let conflict = call(
            &dir.0,
            &mut session,
            "uv_unwrap",
            json!({"part":"plate","atlas_path":"plate.json"}),
        );
        assert_eq!(conflict["ok"], false);
        assert!(conflict["error"]
            .as_str()
            .unwrap()
            .contains("already exists"));
        let escape = call(
            &dir.0,
            &mut session,
            "bake_pbr_maps",
            json!({"part":"plate","path":"../escape.glb"}),
        );
        assert_eq!(escape["ok"], false);
        assert!(escape["error"].as_str().unwrap().contains("relative path"));
        let duplicate = call(
            &dir.0,
            &mut session,
            "bake_pbr_maps",
            json!({
                "part":"plate","path":"package.glb","diagnostics":{"normal":"map.png","ao":"MAP.PNG"}
            }),
        );
        assert_eq!(duplicate["ok"], false);
        assert!(duplicate["error"]
            .as_str()
            .unwrap()
            .contains("different paths"));
        let oversize = call(
            &dir.0,
            &mut session,
            "uv_unwrap",
            json!({"part":"plate","width":8192}),
        );
        assert_eq!(oversize["ok"], false);
        assert!(oversize["error"].as_str().unwrap().contains("64..4096"));
        let edit = call(
            &dir.0,
            &mut session,
            "transform_part",
            json!({"id":"plate","transform":{"scale":[2,1,1]}}),
        );
        assert_eq!(edit["ok"], true, "{edit}");
        let stale = call(
            &dir.0,
            &mut session,
            "bake_pbr_maps",
            json!({"part":"plate","path":"package.glb"}),
        );
        assert_eq!(stale["ok"], false);
        assert!(stale["error"].as_str().unwrap().contains("stale"));
        assert!(!dir.0.join("package.glb").exists());
    }

    #[test]
    fn rig_atlas_survives_preview_pose_only_and_replacing_the_source_invalidates_it() {
        let dir = OutputStage::new(&std::env::temp_dir()).unwrap();
        let mut session = fixture(&dir.0);
        let binding = json!({"skeleton":{"bones":[{"name":"plate","parent":null}]}});
        assert_eq!(
            call(&dir.0, &mut session, "rig_auto_bind", binding.clone())["ok"],
            true
        );
        let original_weights = session.active_rig.as_ref().unwrap().document.skins.clone();
        let unwrap = call(
            &dir.0,
            &mut session,
            "uv_unwrap",
            json!({"part":"plate","source":"rig_bind","width":128}),
        );
        assert_eq!(unwrap["ok"], true, "{unwrap}");
        let pose = call(
            &dir.0,
            &mut session,
            "pose_set",
            json!({"pose":{"plate":[0.,0.,0.38268343,0.92387953]}}),
        );
        assert_eq!(pose["ok"], true, "{pose}");
        assert_eq!(
            session.active_rig.as_ref().unwrap().document.skins,
            original_weights
        );
        let mismatch = call(
            &dir.0,
            &mut session,
            "bake_pbr_maps",
            json!({"part":"plate","path":"package.glb","resolution":256}),
        );
        assert!(mismatch["error"]
            .as_str()
            .unwrap()
            .contains("128x128 atlas"));
        let invalid_selection = call(
            &dir.0,
            &mut session,
            "bake_pbr_maps",
            json!({
                "part":"plate","path":"package.glb","maps":["albedo"],"diagnostics":{"ao":"ao.png"}
            }),
        );
        assert!(invalid_selection["error"]
            .as_str()
            .unwrap()
            .contains("include it in maps"));
        assert_eq!(
            call(&dir.0, &mut session, "rig_auto_bind", binding)["ok"],
            true
        );
        let no_cache = call(
            &dir.0,
            &mut session,
            "bake_pbr_maps",
            json!({"part":"plate","path":"package.glb"}),
        );
        assert!(no_cache["error"]
            .as_str()
            .unwrap()
            .contains("call uv_unwrap"));
        assert_eq!(session.revision(), 1);
    }

    #[test]
    fn output_publication_rolls_back_exclusive_files_and_does_not_overwrite() {
        let dir = OutputStage::new(&std::env::temp_dir()).unwrap();
        let first = dir.0.join("first");
        let second = dir.0.join("second");
        let keep = dir.0.join("keep");
        let partial = dir.0.join("partial");
        fs::write(&first, "new one").unwrap();
        fs::write(&second, "new two").unwrap();
        fs::write(&keep, "existing").unwrap();
        assert!(publish_files(&[(first, partial.clone()), (second, keep.clone())]).is_err());
        assert_eq!(fs::read_to_string(keep).unwrap(), "existing");
        assert!(!partial.exists());
    }

    #[test]
    #[ignore = "requires actual WGPU adapter; run explicitly for GPU QA"]
    fn mcp_gpu_bake_creates_native_glb_and_diagnostic_pngs() {
        let dir = OutputStage::new(&std::env::temp_dir()).unwrap();
        let mut session = fixture(&dir.0);
        let uv = call(
            &dir.0,
            &mut session,
            "uv_unwrap",
            json!({"part":"plate","width":64,"padding":2}),
        );
        assert_eq!(uv["ok"], true, "{uv}");
        let baked = call(
            &dir.0,
            &mut session,
            "bake_pbr_maps",
            json!({
                "part":"plate","path":"plate.glb","ao_samples":2,
                "diagnostics":{"normal":"normal.png","curvature":"curvature.png","ao":"ao.png"}
            }),
        );
        assert_eq!(baked["ok"], true, "{baked}");
        assert_eq!(baked["result"]["engine"], "wgpu");
        assert_eq!(baked["result"]["cpu_fallback"], false);
        eprintln!("MCP WGPU adapter: {}", baked["result"]["device"]);
        assert!(baked["result"]["device"]["name"]
            .as_str()
            .is_some_and(|s| !s.is_empty()));
        assert_eq!(&fs::read(dir.0.join("plate.glb")).unwrap()[0..4], b"glTF");
        for m in ["normal", "curvature", "ao"] {
            assert_eq!(
                &fs::read(dir.0.join(format!("{m}.png"))).unwrap()[0..8],
                b"\x89PNG\r\n\x1a\n"
            );
        }
    }
}
