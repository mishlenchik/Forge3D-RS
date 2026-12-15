//! Self-contained PBR atlas interchange, including standard glTF skin/animation
//! and an optional presentation key that selects (but does not replace) an animation.
use crate::{
    baked::{
        attach_extensions, normal_mapped_mesh_with_bounds, rgba_len, validate_atlas,
        validate_baked, validate_baked_material, write_baked_maps,
    },
    error,
    gltf_format::{item_material, pack_glb, read_primitive, Binary},
    rig::{validate_weights, write_skeleton},
    validate_mesh, validate_scene, MAX_BYTES,
};
use forge_core::{
    BakedPbr, Mat4, Material, Mesh, Part, Quat, Result, RigDocument, Scene, UvAtlas, Vec3, Vec4,
};
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::{
    collections::{BTreeMap, HashMap, HashSet},
    fs,
    io::Cursor,
    path::Path,
};

/// A timed key in a real, separately playable glTF animation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TexturedPbrPose {
    pub clip: String,
    pub time_seconds: f32,
}

/// Data reconstructed from the caller's exact GLB bytes, including the baked
/// maps, tangent basis and the evaluated presentation pose when declared.
pub struct TexturedPbrGlb {
    pub scene: Scene,
    pub tangents: Vec<Vec<[f32; 4]>>,
    pub baked: BakedPbr,
    pub pose: Option<TexturedPbrPose>,
}

/// Export the bind mesh, material groups with one shared baked atlas, real
/// vertex skin weights and animation clips as a self-contained GLB. Atlas
/// source ids refer to concatenated position arrays in `rig.scene.parts` order;
/// atlas geometry must already be in world/bind space.
pub fn export_baked_rig_glb(
    atlas: &UvAtlas,
    rig: &RigDocument,
    materials: &[Material],
    face_materials: &[u32],
    baked: &BakedPbr,
    path: impl AsRef<Path>,
) -> Result<()> {
    let path = path.as_ref();
    if path
        .extension()
        .and_then(|v| v.to_str())
        .is_none_or(|v| !v.eq_ignore_ascii_case("glb"))
    {
        return Err(error("baked skinned export requires a .glb path"));
    }
    validate_scene(&rig.scene)?;
    validate_atlas(atlas)?;
    validate_baked(baked)?;
    if baked.base_color.is_empty()
        || baked.normal.is_empty()
        || baked.metallic_roughness.is_empty()
        || baked.ao.is_empty()
    {
        return Err(error(
            "baked skinned export requires Albedo, Normal, Metallic/Roughness and AO",
        ));
    }
    if atlas.source_vertices.len() != atlas.mesh.positions.len()
        || face_materials.len() != atlas.mesh.triangle_count()
        || face_materials
            .iter()
            .any(|&i| i as usize >= materials.len())
    {
        return Err(error("missing atlas vertex lineage or triangle materials"));
    }
    for material in materials {
        validate_baked_material(material)?;
    }
    let weights = validate_weights(rig)?;
    let mut source = Vec::new();
    for part in &rig.scene.parts {
        let world = rig.scene.world_matrix(&part.id)?;
        let weights = weights.get(part.id.as_str());
        source.extend(
            part.mesh
                .positions
                .iter()
                .enumerate()
                .map(|(i, &p)| (world.transform_point3(p), weights.map(|list| list[i]))),
        );
    }
    let bounds = atlas
        .mesh
        .bounds()
        .ok_or_else(|| error("missing atlas bounds"))?;
    let tolerance = 1e-5 * bounds.size().max_element().max(0.01);
    let atlas_weights: Vec<_> = atlas
        .source_vertices
        .iter()
        .enumerate()
        .map(|(i, &id)| {
            let (point, weights) = source
                .get(id as usize)
                .ok_or_else(|| error("atlas source id is outside the original rig"))?;
            if !point.abs_diff_eq(atlas.mesh.positions[i], tolerance) {
                return Err(error(format!(
                    "atlas/source bind position mismatch at vertex {i}"
                )));
            }
            Ok(*weights)
        })
        .collect::<Result<_>>()?;

    let mut groups = BTreeMap::<(usize, bool), Vec<[u32; 3]>>::new();
    for (tri, &material) in atlas.mesh.triangles().zip(face_materials) {
        let skin = tri.map(|i| atlas_weights[i as usize].is_some());
        if skin.iter().any(|x| *x != skin[0]) {
            return Err(error(
                "atlas triangle mixes skinned and unskinned source geometry",
            ));
        }
        groups
            .entry((material as usize, skin[0]))
            .or_default()
            .push(tri);
    }

    let mut doc = json!({
        "asset":{"version":"2.0","generator":"Forge3D-RS"},
        "scene":0,
        "scenes":[{"name":rig.scene.name}],
    });
    let mut binary = Binary::default();
    let bindings = write_baked_maps(&mut binary, &mut doc, baked)?;
    let mut meshes = Vec::new();
    let mut nodes = Vec::new();
    let mut roots = Vec::new();
    let mut mat_indices = BTreeMap::new();
    let mut gltf_materials = Vec::new();
    let mut used = HashSet::new();
    for ((source_id, skinned), triangles) in groups {
        let material = &materials[source_id];
        let gltf_index = *mat_indices.entry(source_id).or_insert_with(|| {
            let mut mat = item_material(material, &mut used);
            bindings.apply(&mut mat);
            let i = gltf_materials.len();
            gltf_materials.push(mat);
            i
        });
        let name = if material.name.trim().is_empty() {
            "Baked PBR"
        } else {
            &material.name
        };
        let mut mesh = Mesh::default();
        let mut remap = HashMap::new();
        let mut group_weights = Vec::new();
        for tri in triangles {
            let f = tri.map(|i| {
                *remap.entry(i).or_insert_with(|| {
                    let id = mesh.positions.len() as u32;
                    mesh.positions.push(atlas.mesh.positions[i as usize]);
                    mesh.uvs.push(atlas.mesh.uvs[i as usize]);
                    if let Some(&normal) = atlas.mesh.normals.get(i as usize) {
                        mesh.normals.push(normal);
                    }
                    if let Some(weight) = atlas_weights[i as usize] {
                        group_weights.push(weight);
                    }
                    id
                })
            });
            mesh.faces.push(f.to_vec());
        }
        let (corners, tangents) = normal_mapped_mesh_with_bounds(&mesh, Some(bounds))?;
        // The tangent writer duplicates vertices in this exact corner order.
        let corner_weights = skinned.then(|| {
            mesh.triangles()
                .flatten()
                .map(|i| group_weights[i as usize])
                .collect::<Vec<_>>()
        });
        let index = meshes.len();
        meshes.push(binary.mesh_attributes(
            &corners,
            gltf_index,
            name,
            corner_weights.as_deref(),
            Some(&tangents),
            false,
        )?);
        let mut node = json!({"name": name,"mesh":index});
        if skinned {
            node["skin"] = json!(0);
        }
        roots.push(nodes.len());
        nodes.push(node);
    }
    if !nodes.iter().any(|n| n.get("skin").is_some()) {
        return Err(error("no visible atlas vertices carry skin weights"));
    }
    write_skeleton(rig, &mut binary, &mut nodes, &mut roots, &mut doc)?;
    if let Some(clip) = rig.clips.iter().find(|c| c.name == "idle_and_scan") {
        let sample = clip
            .frames
            .iter()
            .find(|k| (k.time_seconds - 1.65).abs() <= 1e-4)
            .or_else(|| clip.frames.get(clip.frames.len() / 2));
        if let Some(sample) = sample {
            doc["extras"]["forge3d"]["previewPose"] = json!(TexturedPbrPose {
                clip: clip.name.clone(),
                time_seconds: sample.time_seconds
            });
        }
    }
    doc["scenes"][0]["nodes"] = json!(roots);
    doc["nodes"] = json!(nodes);
    doc["meshes"] = json!(meshes);
    doc["materials"] = json!(gltf_materials);
    attach_extensions(&mut doc, used);
    binary.attach_buffer(&mut doc)?;
    fs::write(path, pack_glb(&doc, binary)?)?;
    Ok(())
}

/// Decode only self-contained, atlas-textured GLBs. The exact bytes provided
/// here determine rendered vertices, standard glTF material inputs and pose;
/// there is no shell, disk reference resolution, editable source, or demo fallback.
pub fn decode_textured_glb(bytes: &[u8]) -> Result<TexturedPbrGlb> {
    if bytes.len() as u64 > MAX_BYTES || bytes.get(..4) != Some(b"glTF") {
        return Err(error(
            "expected a self-contained GLB no larger than 256 MiB",
        ));
    }
    let mut file =
        gltf::Gltf::from_slice(bytes).map_err(|e| error(format!("invalid textured GLB: {e}")))?;
    let blob = file
        .blob
        .take()
        .ok_or_else(|| error("textured GLB lacks BIN chunk"))?;
    if file.buffers().count() != 1
        || file
            .buffers()
            .any(|b| !matches!(b.source(), gltf::buffer::Source::Bin) || b.length() > blob.len())
    {
        return Err(error(
            "textured GLB must have one embedded buffer and no external resources",
        ));
    }
    let buffers = [blob];
    let doc = &file.document;
    let engine: serde_json::Value = doc
        .as_json()
        .extras
        .as_ref()
        .map(|raw| serde_json::from_str(raw.get()))
        .transpose()
        .map_err(|e| error(format!("invalid GLB extras: {e}")))?
        .unwrap_or_default();
    let pose: Option<TexturedPbrPose> = engine["forge3d"]
        .get("previewPose")
        .map(|v| serde_json::from_value(v.clone()))
        .transpose()
        .map_err(|e| error(format!("invalid GLB presentation key: {e}")))?;
    let (mut frame, maps) = decode_frame(
        doc,
        &engine,
        &buffers,
        pose.as_ref(),
        None,
        FrameMaps::Required,
    )?;
    frame.baked = maps.ok_or_else(|| error("GLB lacks required maps"))?;
    Ok(frame)
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum FrameMaps {
    Required,
    Optional,
    Geometry,
}

/// Decode viewport-skinned geometry directly from retained document/BIN. The
/// legacy strict path still refuses software/native GLB packaging shortcuts.
pub(crate) fn decode_frame(
    doc: &gltf::Document,
    raw: &serde_json::Value,
    buffers: &[Vec<u8>],
    pose: Option<&TexturedPbrPose>,
    transforms: Option<&[Mat4]>,
    maps: FrameMaps,
) -> Result<(TexturedPbrGlb, Option<BakedPbr>)> {
    let strict = maps == FrameMaps::Required;
    let data = |b: gltf::Buffer<'_>| buffers.get(b.index()).map(Vec::as_slice);
    let scene = doc
        .default_scene()
        .or_else(|| doc.scenes().next())
        .ok_or_else(|| error("GLB lacks a scene"))?;
    let computed;
    let local_matrices = if let Some(x) = transforms {
        x
    } else {
        let track = pose
            .map(|p| {
                doc.animations()
                    .find(|a| a.name() == Some(p.clip.as_str()))
                    .map(|a| (a.index(), p.time_seconds))
                    .ok_or_else(|| error("presentation clip is missing"))
            })
            .transpose()?;
        computed = pose_locals(doc, track, &buffers[0])?;
        &computed
    };
    let mut parents = vec![None; local_matrices.len()];
    for node in doc.nodes() {
        for child in node.children() {
            if parents[child.index()].replace(node.index()).is_some() {
                return Err(error("multiple parents in textured GLB node graph"));
            }
        }
    }
    let mut matrices = vec![None; local_matrices.len()];
    for node in doc.nodes() {
        resolve_world(node.index(), 0, &parents, local_matrices, &mut matrices)?;
    }
    let mut joint_frames = Vec::new();
    for skin in doc.skins() {
        let inverses = skin
            .reader(data)
            .read_inverse_bind_matrices()
            .map(|x| x.map(|v| Mat4::from_cols_array_2d(&v)).collect::<Vec<_>>())
            .unwrap_or_else(|| vec![Mat4::IDENTITY; skin.joints().len()]);
        let mut frames = Vec::new();
        for (joint, inverse) in skin.joints().zip(inverses) {
            let matrix = matrices[joint.index()].unwrap() * inverse;
            let normal = matrix.inverse().transpose();
            if !matrix.is_finite() || !normal.is_finite() {
                return Err(error("textured skin contains an invalid joint transform"));
            }
            frames.push((matrix, normal));
        }
        if frames.len() != skin.joints().len() || frames.is_empty() {
            return Err(error("textured skin has incomplete inverse bind matrices"));
        }
        joint_frames.push(frames);
    }
    if strict && transforms.is_none() && pose.is_some() && joint_frames.is_empty() {
        return Err(error(
            "textured GLB declares a presentation pose but no skin",
        ));
    }

    let mut image_ids = None;
    let mut complete_atlas = maps != FrameMaps::Geometry;
    let mut parts = Vec::new();
    let mut tangents = Vec::new();
    let mut visited = HashSet::new();
    let mut optics = crate::gltf_format::views::Views::default();
    let mut pending: Vec<_> = scene.nodes().collect();
    pending.reverse();
    let mut has_visible_skin = false;
    while let Some(node) = pending.pop() {
        if !visited.insert(node.index()) {
            return Err(error("repeated node in textured GLB scene"));
        }
        optics.read(
            &node,
            matrices[node.index()].ok_or_else(|| error("missing camera or light matrix"))?,
        )?;
        let children: Vec<_> = node.children().collect();
        pending.extend(children.into_iter().rev());
        let Some(mesh) = node.mesh() else {
            continue;
        };
        for primitive in mesh.primitives() {
            if strict && primitive.mode() != gltf::mesh::Mode::Triangles {
                return Err(error(
                    "textured renderer requires indexed triangle primitives",
                ));
            }
            if complete_atlas {
                let m = primitive.material();
                let p = m.pbr_metallic_roughness();
                let pbr = (
                    p.base_color_texture(),
                    p.metallic_roughness_texture(),
                    m.normal_texture(),
                    m.occlusion_texture(),
                );
                let ids = match pbr {
                    (Some(c), Some(o), Some(n), Some(a))
                        if [c.tex_coord(), o.tex_coord(), n.tex_coord(), a.tex_coord()]
                            == [0; 4]
                            && (n.scale() - 1.).abs() < 1e-6
                            && (a.strength() - 1.).abs() < 1e-6 =>
                    {
                        Some(
                            [c.texture(), o.texture(), n.texture(), a.texture()]
                                .map(|t| t.source().index()),
                        )
                    }
                    _ => None,
                };
                match ids {
                    Some(ids) if image_ids.is_none_or(|existing| existing == ids) => image_ids=Some(ids),
                    _ if strict => return Err(error("GLB needs one common embedded PBR atlas (four TEXCOORD_0 maps with unit data-map factors)")),
                    _ => { complete_atlas=false; image_ids=None; }
                }
            }
            let (mut mesh, material) = read_primitive(primitive.clone(), buffers)?;
            validate_mesh(&mesh)?;
            let reader = primitive.reader(data);
            let count = mesh.positions.len();
            if mesh.faces.is_empty() || count > 1_000_000 || mesh.triangle_count() > 1_000_000 {
                return Err(error("GLB drawable is empty or too large"));
            }
            let read_tangents = reader.read_tangents();
            if strict
                && (mesh.normals.len() != count
                    || mesh.uvs.len() != count
                    || read_tangents.is_none())
            {
                return Err(error("textured primitive has incomplete vertex attributes"));
            }
            if mesh.normals.is_empty() {
                mesh.normals = vec![Vec3::ZERO; count];
                for [i, j, k] in mesh.triangles().collect::<Vec<_>>() {
                    let [a, b, c] = [i, j, k].map(|n| mesh.positions[n as usize]);
                    let n = (b - a).cross(c - a);
                    for nidx in [i, j, k] {
                        mesh.normals[nidx as usize] += n;
                    }
                }
                for n in &mut mesh.normals {
                    *n = n.try_normalize().unwrap_or(Vec3::Y);
                }
            }
            let raw_tangents: Vec<_> = read_tangents.map(|v| v.collect()).unwrap_or_else(|| {
                mesh.normals
                    .iter()
                    .map(|&n| {
                        let t = n
                            .cross(if n.y.abs() < 0.9 { Vec3::Y } else { Vec3::X })
                            .normalize();
                        [t.x, t.y, t.z, 1.]
                    })
                    .collect()
            });
            if raw_tangents.len() != count {
                return Err(error("textured primitive has incomplete tangent accessor"));
            }
            let world = matrices[node.index()].unwrap();
            let inv_transpose = world.inverse().transpose();
            let mut posed_tangents = Vec::with_capacity(count);
            if let Some(skin) = node.skin() {
                has_visible_skin = true;
                let joints = reader
                    .read_joints(0)
                    .ok_or_else(|| error("GLB skin lacks JOINTS_0"))?
                    .into_u16();
                let weights = reader
                    .read_weights(0)
                    .ok_or_else(|| error("GLB skin lacks WEIGHTS_0"))?
                    .into_f32();
                let frames = &joint_frames[skin.index()];
                let mut seen = 0;
                // glTF skins act in scene space; their mesh transforms are not
                // part of the deformation. The exporter uses identity roots.
                for (i, ((js, ws), mut tangent)) in
                    joints.zip(weights).zip(raw_tangents).enumerate()
                {
                    let weight_sum = ws.iter().sum::<f32>();
                    if ws.iter().any(|w| !w.is_finite() || *w < 0.)
                        || weight_sum <= 0.
                        || (strict && (weight_sum - 1.).abs() > 1e-4)
                    {
                        return Err(error("invalid GLB skin weights"));
                    }
                    let t0 = Vec3::from_array([tangent[0], tangent[1], tangent[2]]);
                    let mut p = Vec3::ZERO;
                    let mut n = Vec3::ZERO;
                    let mut t = Vec3::ZERO;
                    for (j, w) in js.into_iter().zip(ws.map(|w| w / weight_sum)) {
                        if w == 0. {
                            continue;
                        }
                        let (skin, normal) = frames
                            .get(j as usize)
                            .ok_or_else(|| error("GLB joint index outside skin"))?;
                        p += skin.transform_point3(mesh.positions[i]) * w;
                        n += normal.transform_vector3(mesh.normals[i]) * w;
                        t += skin.transform_vector3(t0) * w;
                    }
                    let (n, t) = orthogonal(n, t)?;
                    mesh.positions[i] = p;
                    mesh.normals[i] = n;
                    tangent[..3].copy_from_slice(&t.to_array());
                    posed_tangents.push(tangent);
                    seen += 1;
                }
                if seen != count {
                    return Err(error("GLB skin accessor length mismatch"));
                }
            } else {
                for (i, mut tangent) in raw_tangents.into_iter().enumerate() {
                    let t = Vec3::from_array([tangent[0], tangent[1], tangent[2]]);
                    let (n, t) = orthogonal(
                        inv_transpose.transform_vector3(mesh.normals[i]),
                        world.transform_vector3(t),
                    )?;
                    mesh.positions[i] = world.transform_point3(mesh.positions[i]);
                    mesh.normals[i] = n;
                    tangent[..3].copy_from_slice(&t.to_array());
                    if world.determinant() < 0. {
                        tangent[3] = -tangent[3];
                    }
                    posed_tangents.push(tangent);
                }
                if world.determinant() < 0. {
                    for face in &mut mesh.faces {
                        face[1..].reverse();
                    }
                }
            }
            if posed_tangents.iter().any(|t| t[3].abs() != 1.) {
                return Err(error("textured GLB has invalid tangent handedness"));
            }
            let id = format!("node-{}-{}", node.index(), primitive.index());
            parts.push(Part {
                id,
                label: node.name().unwrap_or("Baked material").into(),
                mesh,
                material,
                ..Default::default()
            });
            tangents.push(posed_tangents);
        }
    }
    if strict && transforms.is_none() && pose.is_some() && !has_visible_skin {
        return Err(error("presentation clip has no visible skinned geometry"));
    }
    let scene = Scene {
        name: scene.name().unwrap_or("Baked PBR").into(),
        parts,
        cameras: optics.cameras,
        lights: optics.lights,
        environment: crate::gltf_format::views::Views::environment(scene)?,
        ..Default::default()
    };
    validate_scene(&scene)?;
    let result = TexturedPbrGlb {
        scene,
        tangents,
        pose: pose.cloned(),
        baked: BakedPbr::default(),
    };
    let atlas = image_ids
        .map(|[albedo, orm, normal, ao]| {
            let decode = if strict { rgba_image } else { rgba_image_any };
            let (width, height, base_color) = decode(doc, &buffers[0], albedo)?;
            let map = |id| {
                let (w, h, rgba) = decode(doc, &buffers[0], id)?;
                if (w, h) != (width, height) {
                    return Err(error("baked GLB image dimensions disagree"));
                }
                Ok(rgba)
            };
            let metallic_roughness = map(orm)?;
            let normal = map(normal)?;
            let mut ao = if ao == orm {
                metallic_roughness.clone()
            } else {
                map(ao)?
            };
            for p in ao.as_chunks_mut::<4>().0 {
                *p = [p[0], p[0], p[0], 255];
            }
            let curvature_id = raw["extras"]["forge3d"]["curvatureImage"]
                .as_u64()
                .or(raw["forge3d"]["curvatureImage"].as_u64());
            let curvature = if let Some(i) = curvature_id {
                map(i as usize)?
            } else {
                Vec::new()
            };
            Ok(BakedPbr {
                width,
                height,
                base_color,
                metallic_roughness,
                normal,
                ao,
                curvature,
                ..Default::default()
            })
        })
        .transpose();
    match atlas {
        Ok(Some(atlas)) => Ok((result, Some(atlas))),
        Ok(None) if strict => Err(error("GLB scene has no baked geometry")),
        Ok(None) => Ok((result, None)),
        Err(e) if strict => Err(e),
        // General GLBs still animate with scalar materials if their independent
        // map sets cannot use the shared Forge PBR atlas preview.
        Err(_) => Ok((result, None)),
    }
}

fn orthogonal(n: Vec3, t: Vec3) -> Result<(Vec3, Vec3)> {
    let n = n
        .try_normalize()
        .ok_or_else(|| error("posed vertex has degenerate normal"))?;
    let t = (t - n * n.dot(t))
        .try_normalize()
        .ok_or_else(|| error("posed vertex has degenerate tangent"))?;
    Ok((n, t))
}

/// Stock animation evaluator, independent of the Forge procedural author
/// metadata. glTF quaternion cubic splines interpolate components and
/// renormalize; LINEAR quaternion channels use the shortest-arc SLERP.
pub(crate) fn pose_locals(
    doc: &gltf::Document,
    pose: Option<(usize, f32)>,
    blob: &[u8],
) -> Result<Vec<Mat4>> {
    use gltf::animation::util::ReadOutputs;
    #[derive(Clone, Copy, Default)]
    struct Channels {
        translation: Option<Vec3>,
        rotation: Option<Quat>,
        scale: Option<Vec3>,
    }
    let mut channels = vec![Channels::default(); doc.nodes().len()];
    if let Some((index, time)) = pose {
        if !time.is_finite() || time < 0. {
            return Err(error("invalid presentation time"));
        }
        let clip = doc
            .animations()
            .nth(index)
            .ok_or_else(|| error("presentation clip missing"))?;
        for ch in clip.channels() {
            let reader = ch.reader(|_| Some(blob));
            let ts = reader
                .read_inputs()
                .ok_or_else(|| error("animation has no inputs"))?
                .collect::<Vec<_>>();
            let method = ch.sampler().interpolation();
            let sample = sample_stock(&ts, method, time)?;
            let target = &mut channels[ch.target().node().index()];
            let got = match reader
                .read_outputs()
                .ok_or_else(|| error("animation has no keys"))?
            {
                ReadOutputs::Translations(seq) => {
                    let values: Vec<_> = seq.map(|v| Vec3::from(v).extend(0.)).collect();
                    target
                        .translation
                        .replace(sample.apply(&values, false)?.truncate())
                        .is_some()
                }
                ReadOutputs::Scales(seq) => {
                    let values: Vec<_> = seq.map(|v| Vec3::from(v).extend(0.)).collect();
                    target
                        .scale
                        .replace(sample.apply(&values, false)?.truncate())
                        .is_some()
                }
                ReadOutputs::Rotations(seq) => {
                    let values: Vec<_> = seq.into_f32().map(Vec4::from_array).collect();
                    target
                        .rotation
                        .replace(Quat::from_array(sample.apply(&values, true)?.to_array()))
                        .is_some()
                }
                // The archive still preserves these stock channels byte-for-byte.
                ReadOutputs::MorphTargetWeights(_) => {
                    return Err(error("morph-weight channels are preserved in GLB but not supported in Forge articulated preview"));
                }
            };
            if got {
                return Err(error("duplicate channel for one GLB animation property"));
            }
        }
    }
    doc.nodes()
        .map(|node| {
            let ch = channels[node.index()];
            let transform = node.transform();
            let m = if ch.translation.is_some() || ch.rotation.is_some() || ch.scale.is_some() {
                let (t, q, s) = transform.decomposed();
                Mat4::from_scale_rotation_translation(
                    ch.scale.unwrap_or(Vec3::from_array(s)),
                    ch.rotation.unwrap_or(Quat::from_array(q)),
                    ch.translation.unwrap_or(Vec3::from_array(t)),
                )
            } else {
                Mat4::from_cols_array_2d(&transform.matrix())
            };
            if !m.is_finite() {
                return Err(error("invalid GLB node transform"));
            }
            Ok(m)
        })
        .collect()
}

struct StockSample {
    len: usize,
    lo: usize,
    hi: usize,
    u: f32,
    dt: f32,
    mode: gltf::animation::Interpolation,
}
fn sample_stock(
    ts: &[f32],
    mode: gltf::animation::Interpolation,
    time: f32,
) -> Result<StockSample> {
    if ts.is_empty()
        || ts.iter().any(|&t| !t.is_finite() || t < 0.)
        || ts.windows(2).any(|p| p[0] >= p[1])
    {
        return Err(error("invalid animation times"));
    }
    let i = ts.partition_point(|&t| t <= time);
    let lo = i.saturating_sub(1);
    let hi = i.min(ts.len() - 1);
    let dt = ts[hi] - ts[lo];
    let u = if dt > 0. { (time - ts[lo]) / dt } else { 0. };
    Ok(StockSample {
        len: ts.len(),
        lo,
        hi,
        u,
        dt,
        mode,
    })
}
impl StockSample {
    fn apply(&self, v: &[Vec4], is_rotation: bool) -> Result<Vec4> {
        use gltf::animation::Interpolation::*;
        let cubic = self.mode == CubicSpline;
        let factor = if cubic { 3 } else { 1 };
        if v.len() != self.len * factor || v.iter().any(|p| !p.is_finite()) {
            return Err(error("invalid GLB animation sample count or values"));
        }
        let key = |k| v[k * factor + usize::from(cubic)];
        let p = key(self.lo);
        let q = key(self.hi);
        let u = self.u;
        let result = match self.mode {
            Step => p,
            Linear if is_rotation => {
                if (p.length_squared() - 1.).abs() > 0.005
                    || (q.length_squared() - 1.).abs() > 0.005
                {
                    return Err(error("non-unit quaternion key"));
                }
                Vec4::from_array(
                    Quat::from_array(p.to_array())
                        .normalize()
                        .slerp(Quat::from_array(q.to_array()).normalize(), u)
                        .to_array(),
                )
            }
            Linear => p.lerp(q, u),
            CubicSpline if self.lo == self.hi => p,
            CubicSpline => {
                let u2 = u * u;
                let u3 = u2 * u;
                let a = v[self.lo * 3 + 2] * self.dt;
                let b = v[self.hi * 3] * self.dt;
                p * (2. * u3 - 3. * u2 + 1.)
                    + a * (u3 - 2. * u2 + u)
                    + q * (-2. * u3 + 3. * u2)
                    + b * (u3 - u2)
            }
        };
        if is_rotation {
            result
                .try_normalize()
                .ok_or_else(|| error("degenerate sampled quaternion"))
        } else if result.is_finite() {
            Ok(result)
        } else {
            Err(error("nonfinite sampled animation value"))
        }
    }
}
pub(crate) fn resolve_world(
    index: usize,
    depth: usize,
    parents: &[Option<usize>],
    local: &[Mat4],
    world: &mut [Option<Mat4>],
) -> Result<Mat4> {
    if depth >= 256 {
        return Err(error("cyclic or excessively deep GLB parent chain"));
    }
    if let Some(m) = world[index] {
        return Ok(m);
    }
    let p = parents[index]
        .map(|p| resolve_world(p, depth + 1, parents, local, world))
        .transpose()?
        .unwrap_or(Mat4::IDENTITY);
    let m = p * local[index];
    world[index] = Some(m);
    Ok(m)
}

fn rgba_image(doc: &gltf::Document, blob: &[u8], image_id: usize) -> Result<(u32, u32, Vec<u8>)> {
    let image = doc
        .images()
        .nth(image_id)
        .ok_or_else(|| error("GLB points at a missing image"))?;
    let gltf::image::Source::View {
        view,
        mime_type: "image/png",
    } = image.source()
    else {
        return Err(error("GLB images must be embedded PNGs"));
    };
    let start = view.offset();
    let end = start
        .checked_add(view.length())
        .ok_or_else(|| error("overflow in embedded image range"))?;
    let bytes = blob
        .get(start..end)
        .ok_or_else(|| error("embedded PNG outside BIN chunk"))?;
    if bytes.len() < 26
        || &bytes[..16] != b"\x89PNG\r\n\x1a\n\0\0\0\x0dIHDR"
        || bytes[24..26] != [8, 6]
    {
        return Err(error("embedded map is not an RGBA8 PNG"));
    }
    let width = u32::from_be_bytes(bytes[16..20].try_into().unwrap());
    let height = u32::from_be_bytes(bytes[20..24].try_into().unwrap());
    let size = rgba_len(width, height)?;
    let mut input = png::Decoder::new(Cursor::new(bytes))
        .read_info()
        .map_err(|e| error(format!("decoding GLB PNG header: {e}")))?;
    let mut rgba = vec![0; size];
    let data = input
        .next_frame(&mut rgba)
        .map_err(|e| error(format!("decoding GLB PNG pixels: {e}")))?;
    if data.width != width || data.height != height || data.buffer_size() != size {
        return Err(error("GLB PNG decoded layout disagrees with its header"));
    }
    Ok((width, height, rgba))
}

// Bounded PNG RGB, RGBA, grayscale, and palette data for imported stock assets.
// JPEG buffers remain losslessly retained in the archive; the shared painter
// consumes PNG RGBA8 (there is no lossy transcode during ordinary import/export).
pub(crate) fn rgba_image_any(
    doc: &gltf::Document,
    blob: &[u8],
    image_id: usize,
) -> Result<(u32, u32, Vec<u8>)> {
    let image = doc
        .images()
        .nth(image_id)
        .ok_or_else(|| error("missing image"))?;
    let gltf::image::Source::View {
        view,
        mime_type: "image/png",
    } = image.source()
    else {
        return Err(error("shared atlas requires embedded PNG"));
    };
    let stop = view
        .offset()
        .checked_add(view.length())
        .ok_or_else(|| error("image range overflow"))?;
    let data = blob
        .get(view.offset()..stop)
        .ok_or_else(|| error("image outside BIN chunk"))?;
    use png::{ColorType, Transformations};
    let mut decoder = png::Decoder::new(Cursor::new(data));
    decoder.set_transformations(Transformations::EXPAND | Transformations::STRIP_16);
    let mut info = decoder
        .read_info()
        .map_err(|e| error(format!("PNG atlas header: {e}")))?;
    let (width, height) = (info.info().width, info.info().height);
    let cap = rgba_len(width, height)?;
    let mut buf = vec![
        0;
        info.output_buffer_size()
            .filter(|n| *n <= cap)
            .ok_or_else(|| error("PNG output exceeds atlas budget"))?
    ];
    let frame = info
        .next_frame(&mut buf)
        .map_err(|e| error(format!("PNG atlas decode: {e}")))?;
    buf.truncate(frame.buffer_size());
    let expand = |n: u8| [n, n, n, 255];
    let rgba = match frame.color_type {
        ColorType::Rgba => buf,
        ColorType::Rgb => buf
            .as_chunks::<3>()
            .0
            .iter()
            .flat_map(|[r, g, b]| [*r, *g, *b, 255])
            .collect(),
        ColorType::Grayscale => buf.into_iter().flat_map(expand).collect(),
        ColorType::GrayscaleAlpha => buf
            .as_chunks::<2>()
            .0
            .iter()
            .flat_map(|[v, a]| [*v, *v, *v, *a])
            .collect(),
        ColorType::Indexed => return Err(error("PNG palette expansion failed")),
    };
    if rgba.len() != cap {
        return Err(error("PNG atlas dimensions mismatch"));
    }
    Ok((width, height, rgba))
}
