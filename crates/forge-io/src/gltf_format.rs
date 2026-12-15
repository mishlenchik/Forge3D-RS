pub(crate) mod views;
use crate::{
    asset_directory, companion, document::Authoring, error, file_label, surface::cavity_colors,
    MAX_BYTES,
};
use base64::{engine::general_purpose::STANDARD, Engine};
use forge_core::{
    Mat4, Material, Mesh, Part, Quat, Result, RigDocument, Scene, Transform, Vec2, Vec3, Vec4,
    VertexSkinWeights,
};
use gltf::{buffer::Source, mesh::Mode};
use serde_json::{json, Value};
use std::{
    collections::{HashMap, HashSet},
    fs,
    path::Path,
};

fn percent_decode(uri: &str) -> Result<String> {
    let mut result = Vec::with_capacity(uri.len());
    let mut chars = uri.as_bytes().iter().copied();
    let hex = |c: u8| -> Option<u8> { (c as char).to_digit(16).map(|n| n as u8) };
    while let Some(c) = chars.next() {
        if c == b'%' {
            let hi = chars
                .next()
                .and_then(hex)
                .ok_or_else(|| error("invalid URI escape"))?;
            let lo = chars
                .next()
                .and_then(hex)
                .ok_or_else(|| error("invalid URI escape"))?;
            result.push((hi << 4) | lo);
        } else {
            result.push(c);
        }
    }
    String::from_utf8(result).map_err(|_| error("non-UTF-8 asset URI"))
}

fn data_uri(uri: &str) -> Result<Vec<u8>> {
    let (meta, payload) = uri
        .split_once(',')
        .ok_or_else(|| error("malformed embedded buffer"))?;
    if !meta.to_ascii_lowercase().ends_with(";base64") {
        return Err(error("embedded glTF buffers must be base64"));
    }
    if payload.len() as u64 > MAX_BYTES * 4 / 3 + 4 {
        return Err(error("embedded buffer exceeds size limit"));
    }
    STANDARD
        .decode(payload)
        .map_err(|e| error(format!("invalid embedded buffer: {e}")))
}

fn unpack_transform(t: gltf::scene::Transform) -> Result<Transform> {
    let original = Mat4::from_cols_array_2d(&t.clone().matrix());
    let (p, q, s) = t.decomposed();
    let mut rotation = Quat::from_array(q);
    if rotation.length_squared() < 1e-12 {
        return Err(error("unrepresentable glTF node rotation"));
    }
    rotation = rotation.normalize();
    let result = Transform {
        rotation_deg: None,
        translation: Vec3::from(p),
        rotation,
        scale: Vec3::from(s),
    };
    let rebuilt = result.matrix().to_cols_array();
    if original
        .to_cols_array()
        .into_iter()
        .zip(rebuilt)
        .any(|(a, b)| !a.is_finite() || !b.is_finite() || (a - b).abs() > 2e-4 * (1.0 + a.abs()))
    {
        return Err(error(
            "glTF node matrix is not representable as translation, rotation and scale",
        ));
    }
    Ok(result)
}

fn read_material(m: gltf::Material<'_>) -> Material {
    let p = m.pbr_metallic_roughness();
    let energy = m.emissive_strength().unwrap_or(1.0);
    Material {
        name: m.name().unwrap_or("glTF Material").into(),
        base_color: p.base_color_factor(),
        metallic: p.metallic_factor(),
        roughness: p.roughness_factor(),
        emissive: m.emissive_factor().map(|e| e * energy),
        transmission: m.transmission().map_or(0.0, |t| t.transmission_factor()),
    }
}

pub(crate) fn read_primitive(p: gltf::Primitive<'_>, data: &[Vec<u8>]) -> Result<(Mesh, Material)> {
    read_primitive_with(p, data.len(), |index| data.get(index).map(Vec::as_slice))
}

pub(crate) fn read_primitive_with<'a>(
    p: gltf::Primitive<'_>,
    buffers: usize,
    data: impl Fn(usize) -> Option<&'a [u8]> + Clone,
) -> Result<(Mesh, Material)> {
    let reader = p.reader(|buffer| {
        if buffer.index() < buffers {
            data(buffer.index())
        } else {
            None
        }
    });
    let positions: Vec<_> = reader
        .read_positions()
        .ok_or_else(|| error("glTF primitive has no readable POSITION"))?
        .map(Vec3::from)
        .collect();
    let normals = reader
        .read_normals()
        .map(|n| n.map(Vec3::from).collect())
        .unwrap_or_default();
    let uvs = reader
        .read_tex_coords(0)
        .map(|uv| uv.into_f32().map(Vec2::from).collect())
        .unwrap_or_default();
    let indices: Vec<u32> = reader
        .read_indices()
        .map(|i| i.into_u32().collect())
        .unwrap_or_else(|| (0..positions.len() as u32).collect());
    let mut faces = Vec::new();
    match p.mode() {
        Mode::Triangles => {
            if !indices.len().is_multiple_of(3) {
                return Err(error("malformed glTF triangle indices"));
            }
            faces.extend(indices.as_chunks::<3>().0.iter().map(|v| v.to_vec()));
        }
        Mode::TriangleStrip => {
            for (i, v) in indices.windows(3).enumerate() {
                if v[0] == v[1] || v[0] == v[2] || v[1] == v[2] {
                    continue;
                }
                faces.push(if i % 2 == 0 {
                    v.to_vec()
                } else {
                    vec![v[1], v[0], v[2]]
                });
            }
        }
        Mode::TriangleFan => {
            for v in indices.get(1..).unwrap_or_default().windows(2) {
                if indices[0] != v[0] && indices[0] != v[1] && v[0] != v[1] {
                    faces.push(vec![indices[0], v[0], v[1]]);
                }
            }
        }
        _ => {
            return Err(error(
                "glTF point and line primitives are not polygon meshes",
            ))
        }
    }
    Ok((
        Mesh {
            positions,
            faces,
            normals,
            uvs,
        },
        read_material(p.material()),
    ))
}

fn unique_id(requested: String, ids: &mut HashSet<String>) -> String {
    if ids.insert(requested.clone()) {
        return requested;
    }
    let mut n = 2;
    loop {
        let option = format!("{requested}-{n}");
        if ids.insert(option.clone()) {
            return option;
        }
        n += 1;
    }
}

pub fn load(path: &Path, bytes: &[u8]) -> Result<Scene> {
    let parsed = gltf::Gltf::from_slice(bytes).map_err(|e| error(format!("invalid glTF: {e}")))?;
    read_scene(path, parsed)
}

pub fn load_with_authoring(path: &Path, bytes: &[u8]) -> Result<(Scene, Option<Authoring>)> {
    let parsed = gltf::Gltf::from_slice(bytes).map_err(|e| error(format!("invalid glTF: {e}")))?;
    let author = parsed
        .document
        .as_json()
        .extras
        .as_ref()
        .and_then(|extra| serde_json::from_str::<Value>(extra.get()).ok())
        .and_then(|mut value| value.get_mut("forge3d").map(Value::take))
        .map(|value| {
            serde_json::from_value(value)
                .map_err(|e| error(format!("invalid Forge authoring data: {e}")))
        })
        .transpose()?;
    let scene = read_scene(path, parsed)?;
    Ok((scene, author))
}
fn read_scene(path: &Path, parsed: gltf::Gltf) -> Result<Scene> {
    read_scene_with(path, parsed, |uri| companion(path, uri))
}

pub(crate) fn read_scene_with(
    path: &Path,
    parsed: gltf::Gltf,
    read_companion: impl Fn(&str) -> Result<Vec<u8>>,
) -> Result<Scene> {
    let mut buffers = Vec::with_capacity(parsed.buffers().count());
    let mut total = 0u64;
    for b in parsed.buffers() {
        let data = match b.source() {
            Source::Bin => parsed
                .blob
                .as_ref()
                .ok_or_else(|| error("GLB lacks binary chunk"))?
                .clone(),
            Source::Uri(s) if s.starts_with("data:") => data_uri(s)?,
            Source::Uri(s) => read_companion(&percent_decode(s)?)?,
        };
        total = total.saturating_add(data.len() as u64);
        if total > MAX_BYTES || data.len() < b.length() {
            return Err(error("glTF binary buffers are oversized or truncated"));
        }
        buffers.push(data);
    }
    let selected = parsed.default_scene().or_else(|| parsed.scenes().next());
    let name = selected
        .as_ref()
        .and_then(gltf::Scene::name)
        .map(str::to_owned)
        .unwrap_or_else(|| file_label(path));
    let environment = selected
        .clone()
        .map(views::Views::environment)
        .transpose()?
        .flatten();
    let mut optics = views::Views::default();
    let roots: Vec<_> = if let Some(s) = selected {
        s.nodes().collect()
    } else {
        let children: HashSet<_> = parsed
            .nodes()
            .flat_map(|n| n.children().map(|c| c.index()))
            .collect();
        parsed
            .nodes()
            .filter(|n| !children.contains(&n.index()))
            .collect()
    };
    let mut pending: Vec<_> = roots
        .into_iter()
        .rev()
        .map(|n| (n, None, 0usize, Mat4::IDENTITY))
        .collect();
    let mut found = HashSet::new();
    let mut ids = HashSet::new();
    let mut parts = Vec::new();
    while let Some((node, parent, depth, base)) = pending.pop() {
        if depth > 256 || !found.insert(node.index()) {
            return Err(error("invalid or excessive glTF node hierarchy"));
        }
        let transform = unpack_transform(node.transform())?;
        let world = base * transform.matrix();
        if optics.read(&node, world)? && node.mesh().is_none() && node.children().next().is_none() {
            continue;
        }
        let extras = node
            .extras()
            .as_ref()
            .and_then(|r| serde_json::from_str::<Value>(r.get()).ok());
        let id = unique_id(
            extras
                .as_ref()
                .and_then(|v| v["forge_id"].as_str())
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
                .unwrap_or_else(|| format!("node-{}", node.index())),
            &mut ids,
        );
        let label = node.name().unwrap_or(&id).to_owned();
        let mut p = Part {
            id: id.clone(),
            label: label.clone(),
            parent,
            transform,
            contact_role: extras
                .as_ref()
                .and_then(|v| v.get("forge_contact_role"))
                .map(|v| serde_json::from_value(v.clone()))
                .transpose()
                .map_err(|e| error(format!("invalid glTF contact role: {e}")))?
                .unwrap_or_default(),
            surface_attached: extras
                .as_ref()
                .and_then(|v| v["forge_surface_attached"].as_bool())
                .unwrap_or(false),
            ..Part::default()
        };
        let mut primitive_parts = Vec::new();
        if let Some(mesh) = node.mesh() {
            let mixed = mesh.primitives().count() > 1;
            for (i, primitive) in mesh.primitives().enumerate() {
                let (m, material) = read_primitive(primitive, &buffers)?;
                if mixed {
                    primitive_parts.push(Part {
                        id: unique_id(format!("{id}-primitive-{}", i + 1), &mut ids),
                        label: format!("{label} / {}", i + 1),
                        parent: Some(id.clone()),
                        mesh: m,
                        material,
                        ..Part::default()
                    });
                } else {
                    p.mesh = m;
                    p.material = material;
                }
            }
        }
        parts.push(p);
        parts.extend(primitive_parts);
        let children: Vec<_> = node.children().collect();
        pending.extend(
            children
                .into_iter()
                .rev()
                .map(|c| (c, Some(id.clone()), depth + 1, world)),
        );
    }
    if found.is_empty() && parsed.nodes().count() > 0 && parsed.scenes().next().is_none() {
        return Err(error("glTF node graph has no roots"));
    }
    Ok(Scene {
        name,
        parts,
        cameras: optics.cameras,
        lights: optics.lights,
        environment,
        ..Default::default()
    })
}

#[derive(Default)]
pub(crate) struct Binary {
    blob: Vec<u8>,
    views: Vec<Value>,
    accessors: Vec<Value>,
}
impl Binary {
    pub(crate) fn from_blob(blob: Vec<u8>) -> Self {
        Self {
            blob,
            ..Default::default()
        }
    }
    pub(crate) fn from_archive(doc: &Value, blob: Vec<u8>) -> Result<Self> {
        let array = |key| match doc.get(key) {
            None => Ok(Vec::new()),
            Some(x) => x
                .as_array()
                .cloned()
                .ok_or_else(|| error("invalid archive array")),
        };
        Ok(Self {
            blob,
            views: array("bufferViews")?,
            accessors: array("accessors")?,
        })
    }
    fn pad(&mut self) {
        while !self.blob.len().is_multiple_of(4) {
            self.blob.push(0);
        }
    }
    fn buffer_view(&mut self, target: Option<u32>, bytes: impl IntoIterator<Item = u8>) -> usize {
        self.pad();
        let byte_offset = self.blob.len();
        self.blob.extend(bytes);
        let view = self.views.len();
        let mut buffer_view =
            json!({"buffer":0,"byteOffset":byte_offset,"byteLength":self.blob.len()-byte_offset});
        if let Some(target) = target {
            buffer_view["target"] = json!(target);
        }
        self.views.push(buffer_view);
        view
    }
    pub(crate) fn embedded_image(&mut self, bytes: Vec<u8>) -> Result<usize> {
        if self.blob.len() as u64 + bytes.len() as u64 + 3 > MAX_BYTES {
            return Err(error("embedded textures exceed the 256 MiB GLB limit"));
        }
        Ok(self.buffer_view(None, bytes))
    }
    pub(crate) fn attach_buffer(&mut self, doc: &mut Value) -> Result<()> {
        if self.blob.len() as u64 > MAX_BYTES {
            return Err(error("export exceeds 256 MiB data limit"));
        }
        doc["buffers"] = json!([{"byteLength":self.blob.len()}]);
        doc["bufferViews"] = json!(std::mem::take(&mut self.views));
        doc["accessors"] = json!(std::mem::take(&mut self.accessors));
        Ok(())
    }
    pub(crate) fn accessor(
        &mut self,
        target: Option<u32>,
        component: u32,
        kind: &str,
        count: usize,
        bytes: impl IntoIterator<Item = u8>,
        bounds: Option<(Value, Value)>,
    ) -> usize {
        let view = self.buffer_view(target, bytes);
        let i = self.accessors.len();
        let mut accessor =
            json!({"bufferView":view,"componentType":component,"count":count,"type":kind});
        if let Some((min, max)) = bounds {
            accessor["min"] = min;
            accessor["max"] = max;
        }
        self.accessors.push(accessor);
        i
    }
    fn mesh(
        &mut self,
        m: &Mesh,
        material: usize,
        name: &str,
        skin: Option<&[VertexSkinWeights]>,
    ) -> Result<Value> {
        self.mesh_attributes(m, material, name, skin, None, true)
    }
    pub(crate) fn mesh_baked(
        &mut self,
        m: &Mesh,
        name: &str,
        tangents: Option<&[Vec4]>,
    ) -> Result<Value> {
        self.mesh_attributes(m, 0, name, None, tangents, false)
    }
    pub(crate) fn mesh_attributes(
        &mut self,
        m: &Mesh,
        material: usize,
        name: &str,
        skin: Option<&[VertexSkinWeights]>,
        tangents: Option<&[Vec4]>,
        untextured_cavity: bool,
    ) -> Result<Value> {
        let bounds = m
            .bounds()
            .ok_or_else(|| error("nonempty mesh primitives require positions"))?;
        let pos = self.accessor(
            Some(34962),
            5126,
            "VEC3",
            m.positions.len(),
            m.positions
                .iter()
                .flat_map(|v| v.to_array())
                .flat_map(f32::to_le_bytes),
            Some((json!(bounds.min.to_array()), json!(bounds.max.to_array()))),
        );
        let mut attributes = json!({"POSITION":pos});
        if !m.normals.is_empty() {
            attributes["NORMAL"] = json!(self.accessor(
                Some(34962),
                5126,
                "VEC3",
                m.normals.len(),
                m.normals
                    .iter()
                    .flat_map(|n| n.normalize().to_array())
                    .flat_map(f32::to_le_bytes),
                None
            ));
        }
        if !m.uvs.is_empty() {
            attributes["TEXCOORD_0"] = json!(self.accessor(
                Some(34962),
                5126,
                "VEC2",
                m.uvs.len(),
                m.uvs
                    .iter()
                    .flat_map(|v| v.to_array())
                    .flat_map(f32::to_le_bytes),
                None
            ));
        }
        if let Some(tangents) = tangents {
            attributes["TANGENT"] = json!(self.accessor(
                Some(34962),
                5126,
                "VEC4",
                tangents.len(),
                tangents
                    .iter()
                    .flat_map(|v| v.to_array())
                    .flat_map(f32::to_le_bytes),
                None,
            ));
        }
        if untextured_cavity {
            let color = self.accessor(
                Some(34962),
                5121,
                "VEC4",
                m.positions.len(),
                cavity_colors(m).into_iter().flatten(),
                None,
            );
            self.accessors[color]["normalized"] = json!(true);
            attributes["COLOR_0"] = json!(color);
        }
        if let Some(skin) = skin {
            attributes["JOINTS_0"] = json!(self.accessor(
                Some(34962),
                5123,
                "VEC4",
                skin.len(),
                skin.iter()
                    .flat_map(|v| v.joints)
                    .flat_map(u16::to_le_bytes),
                None,
            ));
            attributes["WEIGHTS_0"] = json!(self.accessor(
                Some(34962),
                5126,
                "VEC4",
                skin.len(),
                skin.iter()
                    .flat_map(|v| v.weights)
                    .flat_map(f32::to_le_bytes),
                None,
            ));
        }
        let indices = self.accessor(
            Some(34963),
            5125,
            "SCALAR",
            m.triangle_count() * 3,
            m.triangles().flatten().flat_map(u32::to_le_bytes),
            None,
        );
        Ok(
            json!({"name":name,"primitives":[{"mode":4,"attributes":attributes,"indices":indices,"material":material}]}),
        )
    }
}

pub(crate) fn item_material(m: &Material, uses: &mut HashSet<&'static str>) -> Value {
    let color = m.base_color.map(|v| v.clamp(0.0, 1.0));
    let energy = m.emissive.into_iter().fold(1.0, f32::max);
    let mut material = json!({"name":m.name,"pbrMetallicRoughness":{"baseColorFactor":color,
        "metallicFactor":m.metallic.clamp(0.0,1.0),"roughnessFactor":m.roughness.clamp(0.0,1.0)},
        "emissiveFactor":m.emissive.map(|e|(e/energy).clamp(0.0,1.0))});
    if color[3] < 1.0 {
        material["alphaMode"] = json!("BLEND");
    }
    if m.transmission > 0.0 {
        uses.insert("KHR_materials_transmission");
        material["extensions"]["KHR_materials_transmission"] =
            json!({"transmissionFactor":m.transmission.clamp(0.0,1.0)});
    }
    if energy > 1.0 {
        uses.insert("KHR_materials_emissive_strength");
        material["extensions"]["KHR_materials_emissive_strength"] =
            json!({"emissiveStrength":energy});
    }
    material
}

fn encode_uri(name: &str) -> String {
    let mut out = String::new();
    for b in name.bytes() {
        if b.is_ascii_alphanumeric() || b"-_.".contains(&b) {
            out.push(b as char);
        } else {
            use std::fmt::Write;
            let _ = write!(out, "%{b:02X}");
        }
    }
    out
}

pub fn save(scene: &Scene, path: &Path, glb: bool) -> Result<()> {
    save_document(scene, path, glb, None)
}

pub fn save_document(
    scene: &Scene,
    path: &Path,
    glb: bool,
    authored: Option<Authoring>,
) -> Result<()> {
    save_scene_document(scene, path, glb, authored, None)
}

pub(crate) fn save_rig(rig: &RigDocument, path: &Path) -> Result<()> {
    save_scene_document(&rig.scene, path, true, None, Some(rig))
}

pub(crate) fn roundtrip_in_memory(scene: &Scene, glb: bool) -> Result<(Scene, Vec<u8>)> {
    let path = Path::new(if glb { "model.glb" } else { "model.gltf" });
    let AssetBytes { main, companion } = encode_scene_document(scene, path, glb, None, None)?;
    let parsed = gltf::Gltf::from_slice(&main).map_err(|e| error(format!("invalid glTF: {e}")))?;
    let restored = read_scene_with(path, parsed, |uri| {
        companion
            .as_ref()
            .filter(|(name, _)| name == uri)
            .map(|(_, bytes)| bytes.clone())
            .ok_or_else(|| error(format!("glTF companion not found: {uri}")))
    })?;
    Ok((restored, main))
}

fn save_scene_document(
    scene: &Scene,
    path: &Path,
    glb: bool,
    authored: Option<Authoring>,
    rig: Option<&RigDocument>,
) -> Result<()> {
    let AssetBytes { main, companion } = encode_scene_document(scene, path, glb, authored, rig)?;
    if let Some((name, bytes)) = companion {
        fs::write(asset_directory(path).join(name), bytes)?;
    }
    fs::write(path, main)?;
    Ok(())
}

struct AssetBytes {
    main: Vec<u8>,
    companion: Option<(String, Vec<u8>)>,
}

fn encode_scene_document(
    scene: &Scene,
    path: &Path,
    glb: bool,
    authored: Option<Authoring>,
    rig: Option<&RigDocument>,
) -> Result<AssetBytes> {
    scene.validate_declarative()?;
    let mut maps = crate::declarative::Maps::default();
    let mut b = Binary::default();
    let mut nodes = Vec::new();
    let mut meshes = Vec::new();
    let mut materials = Vec::new();
    let mut used = HashSet::new();
    let mut roots = Vec::new();
    let index: HashMap<_, _> = scene
        .parts
        .iter()
        .enumerate()
        .map(|(i, p)| (p.id.as_str(), i))
        .collect();
    let mut tree = vec![Vec::new(); scene.parts.len()];
    for (i, part) in scene.parts.iter().enumerate() {
        if let Some(parent) = &part.parent {
            tree[*index
                .get(parent.as_str())
                .ok_or_else(|| error("missing parent"))?]
            .push(i);
        } else {
            roots.push(i);
        }
    }
    let skin_weights = rig.map(crate::rig::validate_weights).transpose()?;
    let weights_for = |id: &str| {
        skin_weights
            .as_ref()
            .and_then(|m| m.get(id))
            .map(Vec::as_slice)
    };
    let mut detached_meshes = Vec::new();
    for (i, p) in scene.parts.iter().enumerate() {
        let t = p.transform.resolved();
        let name = if p.label.is_empty() { &p.id } else { &p.label };
        let mut node = json!({"name":name, "extras":{"forge_id":p.id}, "translation":t.translation.to_array(),
            "rotation":t.rotation.normalize().to_array(), "scale":t.scale.to_array()});
        if p.contact_role != forge_core::ContactRole::Structural {
            node["extras"]["forge_contact_role"] = json!(p.contact_role);
        }
        if p.surface_attached {
            node["extras"]["forge_surface_attached"] = json!(true);
        }
        if !tree[i].is_empty() {
            node["children"] = json!(tree[i]);
        }
        if !p.mesh.faces.is_empty() {
            let mat_index = materials.len();
            materials.push(item_material(&p.material, &mut used));
            let mesh_index = meshes.len();
            let mapped = maps.bake(&mut b, scene, p, &mut materials[mat_index])?;
            if let Some(weights) = weights_for(&p.id) {
                // glTF applies joint transforms to geometry in scene-bind space. Mesh
                // nodes are identity roots; original transforms remain as anchors only
                // where descendants still need them.
                let world = scene.world_matrix(&p.id)?;
                let baked =
                    crate::rig::bake_bind_mesh(mapped.as_ref().unwrap_or(&p.mesh), world, &p.id)?;
                if mapped.is_some() {
                    let expanded: Vec<_> = p
                        .mesh
                        .triangles()
                        .flatten()
                        .map(|i| weights[i as usize])
                        .collect();
                    meshes.push(b.mesh_attributes(
                        &baked,
                        mat_index,
                        name,
                        Some(&expanded),
                        None,
                        false,
                    )?);
                } else {
                    meshes.push(b.mesh(&baked, mat_index, name, Some(weights))?);
                }
                let mut skin_node = json!({
                    "name":name, "mesh":mesh_index,"skin":0,"extras":{"forge_id":p.id}
                });
                if let Some(parent) = &p.parent {
                    skin_node["extras"]["forge_parent"] = json!(parent);
                }
                if tree[i].is_empty() {
                    if let Some(parent) = &p.parent {
                        let parent = index[parent.as_str()];
                        tree[parent].retain(|child| *child != i);
                        roots.push(i);
                    }
                    node = skin_node;
                } else {
                    node["extras"] = json!({"forge_anchor_for":p.id});
                    detached_meshes.push(skin_node);
                }
            } else {
                if let Some(mesh) = mapped {
                    meshes.push(b.mesh_attributes(&mesh, mat_index, name, None, None, false)?);
                } else {
                    meshes.push(b.mesh(&p.mesh, mat_index, name, None)?);
                }
                node["mesh"] = json!(mesh_index);
            }
        }
        nodes.push(node);
    }
    // A child may have detached after its parent was emitted; commit final tree edges.
    for (i, children) in tree.iter().enumerate() {
        if children.is_empty() {
            nodes[i].as_object_mut().unwrap().remove("children");
        } else {
            nodes[i]["children"] = json!(children);
        }
    }
    for node in detached_meshes {
        roots.push(nodes.len());
        nodes.push(node);
    }
    let mut doc = json!({"asset":{"version":"2.0","generator":"Forge3D-RS"},"scene":0,"scenes":[{"name":scene.name}]});
    if let Some(authored) = authored {
        doc["extras"] = json!({"forge3d":authored});
    }
    if let Some(rig) = rig {
        crate::rig::write_skeleton(rig, &mut b, &mut nodes, &mut roots, &mut doc)?;
    }
    maps.finish(&mut doc);
    if !scene.lights.is_empty() {
        used.insert("KHR_lights_punctual");
        crate::declarative::lights(scene, &mut nodes, &mut roots, &mut doc);
    }
    views::encode(scene, &mut nodes, &mut roots, &mut doc)?;
    if !roots.is_empty() {
        doc["scenes"][0]["nodes"] = json!(roots);
    }
    if !nodes.is_empty() {
        doc["nodes"] = json!(nodes);
    }
    let bin_name = format!(
        "{}.bin",
        file_label(path).replace(['#', '?', ':', '\\'], "_")
    );
    if !b.blob.is_empty() {
        b.attach_buffer(&mut doc)?;
        if !glb {
            doc["buffers"][0]["uri"] = json!(encode_uri(&bin_name));
        }
        doc["meshes"] = json!(meshes);
        doc["materials"] = json!(materials);
    }
    if !used.is_empty() {
        let mut extension: Vec<_> = used.into_iter().collect();
        extension.sort_unstable();
        doc["extensionsUsed"] = json!(extension);
    }
    if glb {
        Ok(AssetBytes {
            main: pack_glb(&doc, b)?,
            companion: None,
        })
    } else {
        let json = serde_json::to_vec_pretty(&doc).map_err(|e| error(e.to_string()))?;
        if json.len() as u64 > MAX_BYTES {
            return Err(error("glTF JSON exceeds 256 MiB input limit"));
        }
        Ok(AssetBytes {
            main: json,
            companion: (!b.blob.is_empty()).then_some((bin_name, b.blob)),
        })
    }
}

pub(crate) fn pack_glb(doc: &Value, mut b: Binary) -> Result<Vec<u8>> {
    let mut json = serde_json::to_vec(doc).map_err(|e| error(e.to_string()))?;
    while !json.len().is_multiple_of(4) {
        json.push(b' ');
    }
    b.pad();
    let size = 20
        + json.len()
        + if b.blob.is_empty() {
            0
        } else {
            8 + b.blob.len()
        };
    if size as u64 > MAX_BYTES {
        return Err(error("GLB exceeds 256 MiB input limit"));
    }
    let len = u32::try_from(size).map_err(|_| error("GLB exceeds 32-bit capacity"))?;
    let mut file = Vec::with_capacity(size);
    file.extend_from_slice(b"glTF");
    file.extend_from_slice(&2u32.to_le_bytes());
    file.extend_from_slice(&len.to_le_bytes());
    file.extend_from_slice(&(json.len() as u32).to_le_bytes());
    file.extend_from_slice(b"JSON");
    file.extend_from_slice(&json);
    if !b.blob.is_empty() {
        file.extend_from_slice(&(b.blob.len() as u32).to_le_bytes());
        file.extend_from_slice(b"BIN\0");
        file.extend_from_slice(&b.blob);
    }
    Ok(file)
}
