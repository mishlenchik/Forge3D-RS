use crate::{
    animated::{ensure_array, AnimatedClipInfo},
    error,
    gltf_format::{read_scene_with, Binary},
    textured::{decode_frame, pose_locals, resolve_world, FrameMaps},
};
use forge_core::{
    AnimationCurveBinding, AnimationCurveChannel, AuthoredCurveClip, Bone, CurveInterpolation,
    Mat4, Quat, Result, RigClip, RigDocument, RigFrame, Scene, Skeleton, Transform, Vec3,
    VertexSkinWeights,
};
use serde_json::{json, Value};
use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

fn parent_table(doc: &gltf::Document) -> Result<Vec<Option<usize>>> {
    let mut p = vec![None; doc.nodes().len()];
    for n in doc.nodes() {
        for c in n.children() {
            if p[c.index()].replace(n.index()).is_some() {
                return Err(error("GLB node has multiple parents"));
            }
        }
    }
    Ok(p)
}
fn transform(matrix: Mat4) -> Result<Transform> {
    let (scale, rotation, translation) = matrix.to_scale_rotation_translation();
    if !scale.is_finite()
        || !rotation.is_finite()
        || !translation.is_finite()
        || scale.min_element() <= 0.
    {
        return Err(error(
            "Forge rig projection requires non-sheared positive bind scales",
        ));
    }
    let reconstructed = Mat4::from_scale_rotation_translation(scale, rotation, translation);
    if !reconstructed.abs_diff_eq(matrix, 1e-4) {
        return Err(error("GLB joint bind has shear"));
    }
    Ok(Transform {
        rotation_deg: None,
        scale,
        rotation,
        translation,
    })
}
pub(crate) fn scene_and_rig(
    doc: &gltf::Document,
    blob: &[u8],
    clips: &[AnimatedClipInfo],
) -> Result<(Scene, Option<RigDocument>)> {
    let Some(skin) = doc.skins().next() else {
        let parsed = gltf::Gltf {
            document: doc.clone(),
            blob: Some(blob.to_vec()),
        };
        let scene = read_scene_with(Path::new("Imported GLB"), parsed, |_| {
            Err(error("external GLB resource"))
        })?;
        return Ok((scene, None));
    };
    // The native archive retains arbitrary multiple-skin data. A Forge
    // RigDocument represents a single canonical bind skeleton.
    if doc.skins().count() != 1 {
        return Err(error(
            "Forge rig projection requires one glTF skin; archive retains all skins",
        ));
    }
    let parent = parent_table(doc)?;
    let point = |i: usize| -> Result<usize> {
        let mut d = 0;
        let mut at = parent[i];
        while let Some(i) = at {
            d += 1;
            if d > 256 {
                return Err(error("too many joint parents"));
            }
            at = parent[i];
        }
        Ok(d)
    };
    let stock = skin.joints().map(|n| n.index()).collect::<Vec<_>>();
    if stock.len() > u16::MAX as usize || stock.is_empty() {
        return Err(error("invalid skin joint count"));
    }
    let mut order = stock
        .iter()
        .map(|&i| Ok((point(i)?, i)))
        .collect::<Result<Vec<_>>>()?;
    order.sort_unstable();
    let remap = order
        .iter()
        .enumerate()
        .map(|(n, &(_, k))| (k, n))
        .collect::<BTreeMap<_, _>>();
    let mut worlds = vec![None; doc.nodes().len()];
    let local = pose_locals(doc, None, blob)?;
    for &(_, i) in &order {
        resolve_world(i, 0, &parent, &local, &mut worlds)?;
    }
    let mut bind_world = skin
        .reader(|_| Some(blob))
        .read_inverse_bind_matrices()
        .map(|it| {
            stock
                .iter()
                .zip(it)
                .map(|(&i, m)| (i, Mat4::from_cols_array_2d(&m).inverse()))
                .collect::<BTreeMap<_, _>>()
        })
        .unwrap_or_default();
    for &(_, i) in &order {
        bind_world.entry(i).or_insert(worlds[i].unwrap());
    }
    let mut names = BTreeSet::new();
    let mut bones = Vec::new();
    for &(_, i) in &order {
        let source = doc.nodes().nth(i).ok_or_else(|| error("missing joint"))?;
        let mut name = source
            .name()
            .filter(|v| !v.is_empty())
            .unwrap_or("Bone")
            .to_owned();
        if !names.insert(name.clone()) {
            name = format!("{name} #{i}");
            if !names.insert(name.clone()) {
                return Err(error("joint names collide"));
            }
        }
        let mut par = parent[i];
        while par.is_some_and(|p| !remap.contains_key(&p)) {
            par = par.and_then(|p| parent[p]);
        }
        let bind = if let Some(p) = par {
            bind_world[&p].inverse() * bind_world[&i]
        } else {
            bind_world[&i]
        };
        bones.push(Bone {
            name,
            parent: par.map(|p| remap[&p]),
            bind: transform(bind)?,
            limits: None,
        });
    }
    let buffers = [blob.to_vec()];
    let (frame, _) = decode_frame(doc, &Value::Null, &buffers, None, None, FrameMaps::Geometry)?;
    let mut scene = frame.scene;
    let mut skins = BTreeMap::new();
    for part in &mut scene.parts {
        let ids: Vec<_> = part.id.split('-').collect();
        let index = ids
            .get(1)
            .and_then(|v| v.parse::<usize>().ok())
            .ok_or_else(|| error("invalid posed GLB node identifier"))?;
        let prim = ids
            .get(2)
            .and_then(|v| v.parse::<usize>().ok())
            .ok_or_else(|| error("invalid posed GLB primitive identifier"))?;
        let node = doc.nodes().nth(index).unwrap();
        if node.skin().is_none() {
            continue;
        }
        let source = node
            .mesh()
            .and_then(|m| m.primitives().nth(prim))
            .ok_or_else(|| error("missing rig primitive"))?;
        // Forge binds operate on original unposed coordinates.
        let (mesh, _) = crate::gltf_format::read_primitive(source.clone(), &buffers)?;
        part.mesh = mesh;
        let reader = source.reader(|_| Some(blob));
        let joints = reader
            .read_joints(0)
            .ok_or_else(|| error("missing imported joints"))?
            .into_u16();
        let weights = reader
            .read_weights(0)
            .ok_or_else(|| error("missing imported weights"))?
            .into_f32();
        let mut skinning = Vec::new();
        for (j, w) in joints.zip(weights) {
            let mut infl = Vec::new();
            for (slot, w) in j.into_iter().zip(w) {
                if w == 0. {
                    continue;
                }
                let joint = stock
                    .get(slot as usize)
                    .ok_or_else(|| error("imported joint outside native skin"))?;
                infl.push((remap[joint] as u16, w));
            }
            skinning.push(VertexSkinWeights::normalized(infl)?);
        }
        if skinning.len() != part.mesh.positions.len() {
            return Err(error("incomplete imported skin"));
        }
        skins.insert(part.id.clone(), skinning);
    }
    let mut legacy = Vec::new();
    for a in doc.animations() {
        use gltf::animation::Property;
        let mut times = Vec::new();
        let mut active = BTreeSet::new();
        for c in a.channels() {
            if c.target().property() != Property::Rotation {
                continue;
            }
            if let Some(i) = remap.get(&c.target().node().index()) {
                active.insert(*i);
            }
            times.extend(
                c.reader(|_| Some(blob))
                    .read_inputs()
                    .ok_or_else(|| error("missing native animation keys"))?,
            );
        }
        if active.is_empty() || times.len() > 4_096 {
            continue;
        }
        times.sort_by(f32::total_cmp);
        times.dedup();
        let frames = times
            .into_iter()
            .map(|t| {
                let sample = pose_locals(doc, Some((a.index(), t)), blob)?;
                let pose = active
                    .iter()
                    .map(|&i| {
                        let rotation = transform(sample[order[i].1])?.rotation;
                        Ok((
                            bones[i].name.clone(),
                            (bones[i].bind.rotation.inverse() * rotation).normalize(),
                        ))
                    })
                    .collect::<Result<_>>()?;
                Ok(RigFrame {
                    time_seconds: t,
                    pose,
                })
            })
            .collect::<Result<Vec<_>>>()?;
        legacy.push(RigClip {
            name: clips[a.index()].name.clone(),
            frames,
        });
    }
    Ok((
        scene.clone(),
        Some(RigDocument {
            scene,
            skeleton: Skeleton { bones },
            skins,
            clips: legacy,
        }),
    ))
}

pub(crate) fn append_authored_clip(
    doc: &gltf::Document,
    raw: &mut Value,
    bin: &mut Binary,
    clip: &AuthoredCurveClip,
) -> Result<()> {
    if clip.name.trim().is_empty()
        || doc
            .animations()
            .any(|x| x.name() == Some(clip.name.as_str()))
        || !clip.duration_s.is_finite()
        || !(0.001..=120.).contains(&clip.duration_s)
        || clip.bindings.is_empty()
        || clip.bindings.len() > 256
    {
        return Err(error("invalid or duplicate authored animation clip"));
    }
    let mut groups: BTreeMap<(usize, u8), [Option<&AnimationCurveBinding>; 3]> = BTreeMap::new();
    for b in &clip.bindings {
        b.curve.validate()?;
        if b.curve.keys.iter().any(|k| k.time_s > clip.duration_s) {
            return Err(error("authored key outside duration"));
        }
        let matches = doc
            .nodes()
            .filter(|n| {
                n.name() == Some(b.target.as_str()) || format!("node-{}", n.index()) == b.target
            })
            .map(|n| n.index())
            .collect::<Vec<_>>();
        if matches.len() != 1 {
            return Err(error(format!(
                "ambiguous or missing curve node {}",
                b.target
            )));
        }
        let (p, axis) = match b.channel {
            AnimationCurveChannel::Translation { axis } => (0, axis),
            AnimationCurveChannel::Rotation { axis } => (1, axis),
            AnimationCurveChannel::Scale { axis } => (2, axis),
        };
        let i = match axis {
            forge_core::Axis3::X => 0,
            forge_core::Axis3::Y => 1,
            forge_core::Axis3::Z => 2,
        };
        if groups.entry((matches[0], p)).or_default()[i]
            .replace(b)
            .is_some()
        {
            return Err(error("duplicate authored animation binding"));
        }
    }
    let mut samplers = Vec::new();
    let mut channels = Vec::new();
    for ((node, prop), axis) in groups {
        let mut times = vec![0., clip.duration_s];
        let step = axis.iter().flatten().all(|b| {
            b.curve.modifiers.is_empty()
                && b.curve
                    .keys
                    .iter()
                    .all(|k| k.interpolation == CurveInterpolation::Stepped)
        });
        for b in axis.iter().flatten() {
            times.extend(b.curve.keys.iter().map(|k| k.time_s));
            if !step {
                for w in b.curve.keys.windows(2) {
                    if w[0].interpolation == CurveInterpolation::Stepped
                        && w[1].time_s.to_bits() > 0
                    {
                        times.push(f32::from_bits(w[1].time_s.to_bits() - 1));
                    }
                }
            }
        }
        if !step {
            for i in 1..(clip.duration_s * 120.).ceil() as usize {
                times.push(i as f32 / 120.);
            }
        }
        times.sort_by(f32::total_cmp);
        times.dedup();
        let in_id = bin.accessor(
            None,
            5126,
            "SCALAR",
            times.len(),
            times.iter().flat_map(|t| t.to_le_bytes()),
            Some((json!([0.]), json!([clip.duration_s]))),
        );
        let (t, q, s) = doc
            .nodes()
            .nth(node)
            .ok_or_else(|| error("missing animation node"))?
            .transform()
            .decomposed();
        let translation = Vec3::from_array(t);
        let bind = Quat::from_array(q).normalize();
        let scale = Vec3::from_array(s);
        let mut result = Vec::new();
        let mut prev = None;
        for time in &times {
            let mut delta = if prop == 2 { [1.; 3] } else { [0.; 3] };
            for (i, b) in axis.iter().enumerate() {
                if let Some(b) = b {
                    delta[i] = forge_geom::evaluate_fcurve(&b.curve, *time)?;
                }
            }
            let mut emit = |arr: &[f32]| {
                result.extend(arr.iter().flat_map(|f| f.to_le_bytes()));
            };
            match prop {
                0 => emit(&(translation + Vec3::from_array(delta)).to_array()),
                1 => {
                    let mut value = (bind
                        * Quat::from_rotation_x(delta[0])
                        * Quat::from_rotation_y(delta[1])
                        * Quat::from_rotation_z(delta[2]))
                    .normalize();
                    if prev.is_some_and(|old| value.dot(old) < 0.) {
                        value = -value;
                    }
                    prev = Some(value);
                    emit(&value.to_array());
                }
                _ => emit(&(scale * Vec3::from_array(delta)).to_array()),
            }
        }
        let out_id = bin.accessor(
            None,
            5126,
            if prop == 1 { "VEC4" } else { "VEC3" },
            times.len(),
            result,
            None,
        );
        let sampler = samplers.len();
        samplers.push(
            json!({"input":in_id,"output":out_id,"interpolation":if step{"STEP"}else{"LINEAR"}}),
        );
        let path = ["translation", "rotation", "scale"][prop as usize];
        channels.push(json!({"sampler":sampler,"target":{"node":node,"path":path}}));
    }
    ensure_array(&mut raw["animations"])?
        .push(json!({"name":clip.name,"samplers":samplers,"channels":channels}));
    Ok(())
}
