//! Local, pure-Rust glTF 2.0, OBJ and binary STL interchange.
mod animated;
mod baked;
mod declarative;
mod document;
mod gltf_format;
mod live;
pub use live::LiveAsset;
mod obj;
mod rig;
mod rig_import;
mod stl;
mod surface;
mod textured;
mod viewport_lod;
pub use viewport_lod::{ViewportBudget, ViewportCut, ViewportMeshlets};

pub use animated::{
    composite_paint_layers, decode_animated_glb, export_animated_glb, import_animated_glb,
    AnimatedClipInfo, AnimatedGlb, EditablePaint, PaintLayerImage, ViewportMaterials,
};
pub use baked::{export_baked_pbr_glb, preview_png_base64, write_baked_png};
pub use document::{evaluate_document_scene, export_document, import_document};
pub use rig::export_rig;
pub use stl::preflight as preflight_stl;
pub use surface::surface_curvature;
pub use textured::{decode_textured_glb, export_baked_rig_glb, TexturedPbrGlb, TexturedPbrPose};

use forge_core::{ForgeError, Mesh, Result, Scene, Vec3};
use std::{
    collections::HashSet,
    fs,
    path::{Component, Path},
};

const MAX_BYTES: u64 = 256 * 1024 * 1024;
fn error(message: impl Into<String>) -> ForgeError {
    ForgeError(message.into())
}
fn read_limited(path: &Path) -> Result<Vec<u8>> {
    use std::io::Read as _;
    let file = fs::File::open(path)?;
    if file.metadata()?.len() > MAX_BYTES {
        return Err(error("asset exceeds 256 MiB input limit"));
    }
    let mut buf = Vec::new();
    file.take(MAX_BYTES + 1).read_to_end(&mut buf)?;
    if buf.len() as u64 > MAX_BYTES {
        return Err(error("asset exceeds 256 MiB input limit"));
    }
    Ok(buf)
}

fn asset_directory(path: &Path) -> &Path {
    path.parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."))
}

fn companion(path: &Path, name: &str) -> Result<Vec<u8>> {
    // External references may address a local subfolder but not arbitrary files or URLs.
    if name.contains(['\\', ':', '\0', '?', '#']) {
        return Err(error(format!("unsupported external asset URI: {name}")));
    }
    let relative = Path::new(name);
    if !relative
        .components()
        .all(|c| matches!(c, Component::Normal(_) | Component::CurDir))
        || relative.file_name().is_none()
    {
        return Err(error(format!(
            "external asset path escapes its directory: {name}"
        )));
    }
    let base = asset_directory(path).canonicalize()?;
    let requested = base.join(relative).canonicalize()?;
    if !requested.starts_with(&base) {
        return Err(error(format!(
            "external asset path escapes its directory: {name}"
        )));
    }
    read_limited(&requested)
}

fn mode(path: &Path) -> Result<String> {
    path.extension()
        .and_then(|s| s.to_str())
        .map(str::to_ascii_lowercase)
        .ok_or_else(|| error("expected .glb, .gltf, .obj, .stl or .json extension"))
}

/// Read a local model. glTF preserve representable TRS, mesh hierarchy and scalar PBR channels.
pub fn import_scene(path: &Path) -> Result<Scene> {
    let bytes = read_limited(path)?;
    let scene = match mode(path)?.as_str() {
        "glb" | "gltf" => gltf_format::load(path, &bytes)?,
        "obj" => obj::load(path, &bytes)?,
        "stl" => stl::load(path, &bytes)?,
        ext => return Err(error(format!("unsupported import extension: {ext}"))),
    };
    validate_scene(&scene)?;
    Ok(scene)
}

/// Export a model with glTF/GLB preserving hierarchy and OBJ/STL baking transforms.
pub fn export_scene(scene: &Scene, path: &Path) -> Result<()> {
    validate_scene(scene)?;
    match mode(path)?.as_str() {
        "glb" => gltf_format::save(scene, path, true),
        "gltf" => gltf_format::save(scene, path, false),
        "obj" => obj::save(scene, path),
        "stl" => stl::save(scene, path),
        ext => Err(error(format!("unsupported export extension: {ext}"))),
    }
}

/// Encode and decode the ordinary GLB or glTF/companion pair without disk I/O.
/// Returns the restored scene and exact main-file bytes (binary GLB or JSON).
pub fn roundtrip_gltf_in_memory(scene: &Scene, glb: bool) -> Result<(Scene, Vec<u8>)> {
    validate_scene(scene)?;
    let (restored, bytes) = gltf_format::roundtrip_in_memory(scene, glb)?;
    validate_scene(&restored)?;
    Ok((restored, bytes))
}

fn validate_mesh(mesh: &Mesh) -> Result<()> {
    let len = mesh.positions.len();
    if mesh.positions.iter().any(|p| !p.is_finite())
        || mesh
            .normals
            .iter()
            .any(|n| !n.is_finite() || n.length_squared() < 1.0e-18)
        || mesh.uvs.iter().any(|uv| !uv.is_finite())
        || (!mesh.normals.is_empty() && mesh.normals.len() != len)
        || (!mesh.uvs.is_empty() && mesh.uvs.len() != len)
    {
        return Err(error("invalid or mismatched mesh attributes"));
    }
    if mesh
        .faces
        .iter()
        .any(|f| f.len() < 3 || f.iter().any(|&i| i as usize >= len))
    {
        return Err(error(
            "mesh face has too few or out-of-range vertex indices",
        ));
    }
    Ok(())
}

fn validate_scene(scene: &Scene) -> Result<()> {
    let mut ids = HashSet::new();
    for p in &scene.parts {
        if p.id.is_empty() || !ids.insert(&p.id) {
            return Err(error("scene part IDs must be nonempty and unique"));
        }
        validate_mesh(&p.mesh)?;
        if !p.transform.translation.is_finite()
            || !p.transform.scale.is_finite()
            || !p.transform.rotation.is_finite()
            || (p.transform.rotation.length_squared() - 1.0).abs() > 0.001
        {
            return Err(error(format!("invalid transform for {}", p.id)));
        }
        if !p
            .material
            .base_color
            .iter()
            .chain(p.material.emissive.iter())
            .all(|x| x.is_finite())
            || ![
                p.material.metallic,
                p.material.roughness,
                p.material.transmission,
            ]
            .into_iter()
            .all(f32::is_finite)
        {
            return Err(error(format!("invalid material for {}", p.id)));
        }
    }
    for p in &scene.parts {
        scene.world_matrix(&p.id)?;
    }
    Ok(())
}

fn file_label(path: &Path) -> String {
    path.file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("model")
        .to_owned()
}

fn triangle_normal(a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    (b - a).cross(c - a).normalize_or_zero()
}
