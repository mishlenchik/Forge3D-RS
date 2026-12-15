//! glTF 2.0 interchange for baked metallic/roughness materials. Texture rows
//! and UVs use the same top-left origin; data maps are never gamma-corrected.
use crate::{
    error,
    gltf_format::{item_material, pack_glb, Binary},
    validate_mesh,
};
use forge_core::{BakedPbr, Material, Mesh, Result, UvAtlas, Vec4};
use serde_json::{json, Value};
use std::{borrow::Cow, collections::HashSet, fs, path::Path};

const MAX_DIMENSION: u32 = 4096;

pub(crate) fn rgba_len(width: u32, height: u32) -> Result<usize> {
    if !(1..=MAX_DIMENSION).contains(&width) || !(1..=MAX_DIMENSION).contains(&height) {
        return Err(error("baked map width and height must each be 1..=4096"));
    }
    Ok((width as usize) * (height as usize) * 4)
}

pub(crate) fn encode_png(width: u32, height: u32, rgba: &[u8], srgb: bool) -> Result<Vec<u8>> {
    if rgba.len() != rgba_len(width, height)? {
        return Err(error(
            "PNG requires one tightly packed RGBA8 pixel per texel",
        ));
    }
    let mut data = Vec::new();
    let mut encoder = png::Encoder::new(&mut data, width, height);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    encoder.set_compression(png::Compression::Fast);
    if srgb {
        encoder.set_source_srgb(png::SrgbRenderingIntent::Perceptual);
    }
    let mut writer = encoder
        .write_header()
        .map_err(|e| error(format!("PNG header: {e}")))?;
    writer
        .write_image_data(rgba)
        .map_err(|e| error(format!("PNG pixels: {e}")))?;
    writer
        .finish()
        .map_err(|e| error(format!("PNG footer: {e}")))?;
    Ok(data)
}

/// Encode a small, in-memory RGB8 colour preview as standard base64 PNG.
/// This returns just the payload, not a data URI. No file is created.
pub fn preview_png_base64(width: u32, height: u32, rgb: &[u8]) -> Result<String> {
    use base64::{engine::general_purpose::STANDARD, Engine};
    if !(1..=256).contains(&width)
        || !(1..=256).contains(&height)
        || rgb.len() != width as usize * height as usize * 3
    {
        return Err(error(
            "preview requires exact RGB8 pixels and dimensions within 1..=256",
        ));
    }
    let rgba = rgb
        .as_chunks::<3>()
        .0
        .iter()
        .flat_map(|p| [p[0], p[1], p[2], 255])
        .collect::<Vec<_>>();
    Ok(STANDARD.encode(encode_png(width, height, &rgba, true)?))
}

#[cfg(test)]
#[test]
fn preview_png_roundtrips_without_a_file() {
    use base64::{engine::general_purpose::STANDARD, Engine};
    let rgb = [240, 1, 2, 1, 235, 9, 2, 8, 215, 250, 251, 252];
    let encoded = preview_png_base64(2, 2, &rgb).unwrap();
    let data = STANDARD.decode(&encoded).unwrap();
    let mut reader = png::Decoder::new(std::io::Cursor::new(data))
        .read_info()
        .unwrap();
    let mut out = [0u8; 16];
    let info = reader.next_frame(&mut out).unwrap();
    assert_eq!((info.width, info.height), (2, 2));
    assert_eq!(
        out,
        [240, 1, 2, 255, 1, 235, 9, 255, 2, 8, 215, 255, 250, 251, 252, 255]
    );
    for (w, h) in [(0, 2), (257, 2), (2, u32::MAX), (2, 1)] {
        assert!(preview_png_base64(w, h, &rgb).is_err());
    }
}

/// Write one RGBA8 map, top row first. Set `srgb` only for color/albedo maps;
/// normal, ORM and geometric diagnostic maps are data maps.
pub fn write_baked_png(
    path: impl AsRef<Path>,
    width: u32,
    height: u32,
    rgba: &[u8],
    srgb: bool,
) -> Result<()> {
    let png = encode_png(width, height, rgba, srgb)?;
    fs::write(path, png)?;
    Ok(())
}

/// Export a UV atlas mesh and baked maps as a self-contained glTF 2.0 GLB.
/// Optional empty maps fall back to scalar material parameters or are omitted.
/// AO (R), roughness (G) and metallic (B) share one image when both are present.
/// Curvature is embedded as a named auxiliary PNG, not bound as a core material slot.
pub fn export_baked_pbr_glb(
    atlas: &UvAtlas,
    material: &Material,
    baked: &BakedPbr,
    path: impl AsRef<Path>,
) -> Result<()> {
    let path = path.as_ref();
    if path
        .extension()
        .and_then(|v| v.to_str())
        .is_none_or(|v| !v.eq_ignore_ascii_case("glb"))
    {
        return Err(error("baked PBR export requires a .glb path"));
    }
    validate_baked(baked)?;
    validate_baked_material(material)?;
    validate_atlas(atlas)?;

    let normal_mesh = if baked.normal.is_empty() {
        None
    } else {
        Some(normal_mapped_mesh(&atlas.mesh)?)
    };
    let (mesh, tangents) = if let Some((mesh, tangents)) = &normal_mesh {
        (mesh, Some(tangents.as_slice()))
    } else {
        (&atlas.mesh, None)
    };
    let name = if material.name.is_empty() {
        "Baked PBR"
    } else {
        &material.name
    };
    let mut binary = Binary::default();
    let gltf_mesh = binary.mesh_baked(mesh, name, tangents)?;
    let mut used = HashSet::new();
    let mut gltf_material = item_material(material, &mut used);
    let mut doc = json!({
        "asset":{"version":"2.0","generator":"Forge3D-RS"},
        "scene":0,
        "scenes":[{"name":name,"nodes":[0]}],
        "nodes":[{"name":name,"mesh":0}],
        "meshes":[gltf_mesh],
    });
    let maps = write_baked_maps(&mut binary, &mut doc, baked)?;
    maps.apply(&mut gltf_material);
    doc["materials"] = json!([gltf_material]);
    attach_extensions(&mut doc, used);
    binary.attach_buffer(&mut doc)?;
    fs::write(path, pack_glb(&doc, binary)?)?;
    Ok(())
}

pub(crate) fn validate_baked(baked: &BakedPbr) -> Result<()> {
    let expected = rgba_len(baked.width, baked.height)?;
    let textures = [
        ("base color", &baked.base_color),
        ("metallic roughness", &baked.metallic_roughness),
        ("normal", &baked.normal),
        ("ambient occlusion", &baked.ao),
        ("curvature", &baked.curvature),
    ];
    if textures.iter().all(|(_, rgba)| rgba.is_empty()) {
        return Err(error("baked PBR export needs at least one requested map"));
    }
    for (label, rgba) in textures {
        if !rgba.is_empty() && rgba.len() != expected {
            return Err(error(format!("invalid RGBA8 size for {label} map")));
        }
    }
    Ok(())
}

pub(crate) fn validate_baked_material(material: &Material) -> Result<()> {
    if !material
        .base_color
        .iter()
        .chain(&material.emissive)
        .copied()
        .chain([material.metallic, material.roughness, material.transmission])
        .all(f32::is_finite)
    {
        return Err(error("invalid baked material factors"));
    }
    Ok(())
}

pub(crate) fn validate_atlas(atlas: &UvAtlas) -> Result<()> {
    validate_mesh(&atlas.mesh)?;
    if atlas.mesh.faces.is_empty()
        || atlas.mesh.uvs.len() != atlas.mesh.positions.len()
        || !atlas
            .mesh
            .uvs
            .iter()
            .all(|uv| uv.min_element() >= 0.0 && uv.max_element() <= 1.0)
    {
        return Err(error(
            "textured GLB requires faces and one normalized UV per mesh vertex",
        ));
    }

    Ok(())
}

#[derive(Default)]
pub(crate) struct BakedBindings {
    color: Option<Value>,
    orm: Option<Value>,
    occlusion: Option<Value>,
    normal: Option<Value>,
}

impl BakedBindings {
    pub(crate) fn apply(&self, material: &mut Value) {
        if let Some(info) = &self.color {
            material["pbrMetallicRoughness"]["baseColorTexture"] = info.clone();
            material["pbrMetallicRoughness"]["baseColorFactor"] = json!([1.0, 1.0, 1.0, 1.0]);
        }
        if let Some(info) = &self.orm {
            material["pbrMetallicRoughness"]["metallicRoughnessTexture"] = info.clone();
            material["pbrMetallicRoughness"]["roughnessFactor"] = json!(1.0);
            material["pbrMetallicRoughness"]["metallicFactor"] = json!(1.0);
        }
        if let Some(info) = &self.occlusion {
            material["occlusionTexture"] = info.clone();
        }
        if let Some(info) = &self.normal {
            material["normalTexture"] = info.clone();
        }
    }
}

/// Encode each atlas image once, regardless of material count.
pub(crate) fn write_baked_maps(
    binary: &mut Binary,
    doc: &mut Value,
    baked: &BakedPbr,
) -> Result<BakedBindings> {
    let mut maps = Maps {
        width: baked.width,
        height: baked.height,
        ..Default::default()
    };
    let mut result = BakedBindings::default();
    if !baked.base_color.is_empty() {
        result.color = Some(maps.texture(binary, "Base Color", &baked.base_color, true)?);
    }
    if !baked.metallic_roughness.is_empty() {
        let orm = orm_channels(&baked.metallic_roughness, &baked.ao);
        let label = if baked.ao.is_empty() {
            "Metallic Roughness"
        } else {
            "Occlusion Roughness Metallic"
        };
        let info = maps.texture(binary, label, &orm, false)?;
        if !baked.ao.is_empty() {
            result.occlusion = Some(info.clone());
        }
        result.orm = Some(info);
    } else if !baked.ao.is_empty() {
        result.occlusion = Some(maps.texture(binary, "Ambient Occlusion", &baked.ao, false)?);
    }
    if !baked.normal.is_empty() {
        result.normal = Some(maps.texture(binary, "Tangent-space Normal", &baked.normal, false)?);
    }
    if !baked.curvature.is_empty() {
        let index = maps.image(binary, "Curvature", &baked.curvature, false)?;
        doc["extras"]["forge3d"]["curvatureImage"] = json!(index);
    }
    if !maps.textures.is_empty() {
        doc["samplers"] = json!([{"magFilter":9729,"minFilter":9987,"wrapS":33071,"wrapT":33071}]);
        doc["textures"] = json!(maps.textures);
    }
    if !maps.images.is_empty() {
        doc["images"] = json!(maps.images);
    }
    Ok(result)
}

/// Append a new atlas while retaining all pre-existing material-extension references.
pub(crate) fn append_baked_maps(
    binary: &mut Binary,
    doc: &mut Value,
    baked: &BakedPbr,
) -> Result<BakedBindings> {
    use crate::animated::ensure_array;
    let mut staged = json!({});
    let mut bindings = write_baked_maps(binary, &mut staged, baked)?;
    let images = ensure_array(&mut doc["images"])?;
    let image_offset = images.len();
    images.append(ensure_array(&mut staged["images"])?);
    let samplers = ensure_array(&mut doc["samplers"])?;
    let sampler_offset = samplers.len();
    samplers.append(ensure_array(&mut staged["samplers"])?);
    let textures = ensure_array(&mut doc["textures"])?;
    let texture_offset = textures.len();
    for tex in ensure_array(&mut staged["textures"])? {
        tex["source"] = json!(tex["source"].as_u64().unwrap_or(0) + image_offset as u64);
        tex["sampler"] = json!(tex["sampler"].as_u64().unwrap_or(0) + sampler_offset as u64);
        textures.push(tex.take());
    }
    for info in [
        &mut bindings.color,
        &mut bindings.orm,
        &mut bindings.occlusion,
        &mut bindings.normal,
    ]
    .into_iter()
    .flatten()
    {
        info["index"] = json!(info["index"].as_u64().unwrap_or(0) + texture_offset as u64);
    }
    if let Some(curve_image) = staged["extras"]["forge3d"]["curvatureImage"].as_u64() {
        doc["extras"]["forge3d"]["curvatureImage"] = json!(curve_image + image_offset as u64);
    }
    Ok(bindings)
}

pub(crate) fn attach_extensions(doc: &mut Value, used: HashSet<&'static str>) {
    if !used.is_empty() {
        let mut used: Vec<_> = used.into_iter().collect();
        used.sort_unstable();
        doc["extensionsUsed"] = json!(used);
    }
}

#[derive(Default)]
struct Maps {
    width: u32,
    height: u32,
    images: Vec<Value>,
    textures: Vec<Value>,
}
impl Maps {
    fn image(&mut self, binary: &mut Binary, name: &str, rgba: &[u8], srgb: bool) -> Result<usize> {
        let encoded = encode_png(self.width, self.height, rgba, srgb)?;
        let view = binary.embedded_image(encoded)?;
        let index = self.images.len();
        self.images
            .push(json!({"name":name,"mimeType":"image/png","bufferView":view}));
        Ok(index)
    }
    fn texture(
        &mut self,
        binary: &mut Binary,
        name: &str,
        rgba: &[u8],
        srgb: bool,
    ) -> Result<Value> {
        let source = self.image(binary, name, rgba, srgb)?;
        let index = self.textures.len();
        self.textures
            .push(json!({"name":name,"source":source,"sampler":0}));
        Ok(json!({"index":index,"texCoord":0}))
    }
}

fn orm_channels<'a>(metal_rough: &'a [u8], ao: &[u8]) -> Cow<'a, [u8]> {
    let ao = ao.as_chunks::<4>().0;
    if ao.is_empty()
        || metal_rough
            .as_chunks::<4>()
            .0
            .iter()
            .zip(ao)
            .all(|(m, a)| m[0] == a[0])
    {
        return Cow::Borrowed(metal_rough);
    }
    let mut packed = metal_rough.to_vec();
    for (m, a) in packed.as_chunks_mut::<4>().0.iter_mut().zip(ao) {
        m[0] = a[0];
    }
    Cow::Owned(packed)
}

fn normal_mapped_mesh(source: &Mesh) -> Result<(Mesh, Vec<Vec4>)> {
    normal_mapped_mesh_with_bounds(source, source.bounds())
}

pub(crate) fn normal_mapped_mesh_with_bounds(
    source: &Mesh,
    bounds: Option<forge_core::Aabb>,
) -> Result<(Mesh, Vec<Vec4>)> {
    // Match the baker's per-triangle UV derivatives and per-corner orthonormal
    // basis exactly. A shared vertex can belong to different or mirrored
    // triangles, so exporting one averaged tangent would skew the normal map.
    let corners = source
        .triangle_count()
        .checked_mul(3)
        .filter(|v| *v <= u32::MAX as usize && *v as u64 * 52 <= crate::MAX_BYTES)
        .ok_or_else(|| error("normal-mapped mesh exceeds the GLB export limit"))?;
    let bounds = bounds.ok_or_else(|| error("normal-mapped mesh needs positions"))?;
    let center = bounds.center();
    let scale = bounds.size().max_element();
    if !scale.is_finite() || scale <= 1e-12 || !center.is_finite() {
        return Err(error("degenerate normal-mapped mesh extent"));
    }
    let mut mesh = Mesh {
        positions: Vec::with_capacity(corners),
        normals: Vec::with_capacity(corners),
        faces: Vec::with_capacity(corners / 3),
        uvs: Vec::with_capacity(corners),
    };
    let mut tangents = Vec::with_capacity(corners);
    for (triangle, indices) in source.triangles().enumerate() {
        let ix = indices.map(|i| i as usize);
        let [p0, p1, p2] = ix.map(|i| (source.positions[i] - center) / scale);
        let [uv0, uv1, uv2] = ix.map(|i| source.uvs[i]);
        let p = p1 - p0;
        let q = p2 - p0;
        let s = uv1 - uv0;
        let t = uv2 - uv0;
        let determinant = s.x * t.y - s.y * t.x;
        let cross = p.cross(q);
        if !determinant.is_finite() || determinant.abs() < 1e-16 || cross.length_squared() <= 1e-24
        {
            return Err(error(format!(
                "invalid normal-map UV basis at triangle {triangle}"
            )));
        }
        let geometric_normal = cross.normalize();
        let du = (p * t.y - q * s.y) / determinant;
        let dv = (q * s.x - p * t.x) / determinant;
        let index = mesh.positions.len() as u32;
        for i in ix {
            let normal = source
                .normals
                .get(i)
                .map_or(geometric_normal, |n| n.normalize());
            let tangent = (du - normal * normal.dot(du))
                .try_normalize()
                .ok_or_else(|| {
                    error(format!(
                        "degenerate normal-map tangent at triangle {triangle}"
                    ))
                })?;
            let handedness = normal.cross(tangent).dot(dv);
            if !handedness.is_finite() {
                return Err(error(format!(
                    "degenerate normal-map tangent at triangle {triangle}"
                )));
            }
            mesh.positions.push(source.positions[i]);
            mesh.normals.push(normal);
            mesh.uvs.push(source.uvs[i]);
            tangents.push(tangent.extend(if handedness < 0.0 { -1.0 } else { 1.0 }));
        }
        mesh.faces.push(vec![index, index + 1, index + 2]);
    }
    Ok((mesh, tangents))
}
