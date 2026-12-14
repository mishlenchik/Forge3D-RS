//! Standards-based glTF 2.0 skeletal interchange; no private extension is needed
//! for deformation or animation playback.
use crate::{
    error,
    gltf_format::{self, Binary},
    validate_mesh, validate_scene,
};
use forge_core::{Mat4, Mesh, Quat, Result, RigDocument, VertexSkinWeights};
use serde_json::{json, Value};
use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    path::Path,
};

/// Export the rest scene, skin, and authored animation clips as a binary GLB.
pub fn export_rig(rig: &RigDocument, path: &Path) -> Result<()> {
    if path
        .extension()
        .and_then(|v| v.to_str())
        .is_none_or(|v| !v.eq_ignore_ascii_case("glb"))
    {
        return Err(error("rig export requires a .glb path"));
    }
    validate_scene(&rig.scene)?;
    gltf_format::save_rig(rig, path)
}

pub(crate) fn validate_weights(
    rig: &RigDocument,
) -> Result<BTreeMap<&str, Vec<VertexSkinWeights>>> {
    let count = rig.skeleton.bones.len();
    if count == 0 || count > usize::from(u16::MAX) + 1 || rig.skins.is_empty() {
        return Err(error(
            "a rig must have 1..=65536 bones and at least one skinned mesh",
        ));
    }
    let parts: HashMap<_, _> = rig
        .scene
        .parts
        .iter()
        .map(|part| (part.id.as_str(), &part.mesh))
        .collect();
    rig.skins
        .iter()
        .map(|(id, weights)| {
            let mesh = parts
                .get(id.as_str())
                .ok_or_else(|| error(format!("skin refers to missing part {id}")))?;
            if mesh.faces.is_empty() || weights.len() != mesh.positions.len() {
                return Err(error(format!(
                    "skin on {id} requires one weight vector per visible mesh vertex"
                )));
            }
            let clean = weights
                .iter()
                .map(|v| {
                    let blend = v.joints.into_iter().zip(v.weights);
                    if blend
                        .clone()
                        .any(|(j, w)| w > 0.0 && usize::from(j) >= count)
                    {
                        return Err(error(format!("skin on {id} refers to a missing joint")));
                    }
                    // Canonicalizes duplicates and unused joints, and validates finite nonnegative
                    // weights. This avoids undefined reads for zero-weight sentinel joints.
                    VertexSkinWeights::normalized(blend)
                })
                .collect::<Result<Vec<_>>>()?;
            Ok((id.as_str(), clean))
        })
        .collect()
}

pub(crate) fn bake_bind_mesh(mesh: &Mesh, bind: Mat4, id: &str) -> Result<Mesh> {
    let determinant = bind.determinant();
    let normal = bind.inverse().transpose();
    if !normal.is_finite() || !determinant.is_finite() || determinant == 0.0 {
        return Err(error(format!("singular bind mesh transform for {id}")));
    }
    let mut world = mesh.clone();
    for p in &mut world.positions {
        *p = bind.transform_point3(*p);
    }
    for n in &mut world.normals {
        *n = normal.transform_vector3(*n).normalize();
    }
    if determinant < 0.0 {
        for face in &mut world.faces {
            // Keep the same fan pivot and diagonals on nonplanar polygons.
            face[1..].reverse();
        }
    }
    validate_mesh(&world)?;
    Ok(world)
}

pub(crate) fn write_skeleton(
    rig: &RigDocument,
    binary: &mut Binary,
    nodes: &mut Vec<Value>,
    roots: &mut Vec<usize>,
    doc: &mut Value,
) -> Result<()> {
    let bones = &rig.skeleton.bones;
    let offsets = rig
        .skeleton
        .world_bind_matrices()?
        .into_iter()
        .map(|m| m.inverse())
        .collect::<Vec<_>>();
    if offsets.iter().any(|m| !m.is_finite()) {
        return Err(error("non-finite inverse bind matrix"));
    }
    let first = nodes.len();
    let mut children = vec![Vec::new(); bones.len()];
    let mut bone_roots = Vec::new();
    for (index, bone) in bones.iter().enumerate() {
        if let Some(p) = bone.parent {
            children[p].push(first + index);
        } else {
            bone_roots.push(first + index);
        }
    }
    for (i, bone) in bones.iter().enumerate() {
        let mut node = json!({
            "name":bone.name,
            "translation":bone.bind.translation.to_array(),
            "rotation":bone.bind.rotation.normalize().to_array(),
            "scale":bone.bind.scale.to_array(),
        });
        if !children[i].is_empty() {
            node["children"] = json!(children[i]);
        }
        nodes.push(node);
    }
    let skeleton = if bone_roots.len() == 1 {
        bone_roots[0]
    } else {
        // Forests are legal in Forge; glTF needs a common skeleton root.
        let root = nodes.len();
        nodes.push(json!({"name":"Skeleton","children":bone_roots}));
        root
    };
    roots.push(skeleton);
    let access = binary.accessor(
        None,
        5126,
        "MAT4",
        offsets.len(),
        offsets
            .iter()
            .flat_map(Mat4::to_cols_array)
            .flat_map(f32::to_le_bytes),
        None,
    );
    let joints: Vec<_> = (first..first + bones.len()).collect();
    doc["skins"] = json!([{"name":"Forge skeleton", "skeleton":skeleton, "joints":joints, "inverseBindMatrices":access}]);

    let by_name: BTreeMap<_, _> = bones
        .iter()
        .enumerate()
        .map(|(i, bone)| (bone.name.as_str(), i))
        .collect();
    let mut animations = Vec::new();
    let mut seen = BTreeSet::new();
    for clip in &rig.clips {
        if clip.name.trim().is_empty() || !seen.insert(clip.name.as_str()) || clip.frames.is_empty()
        {
            return Err(error(
                "animations need nonempty unique names and at least one keyframe",
            ));
        }
        let mut animated = BTreeSet::new();
        let mut prev = None;
        for frame in &clip.frames {
            let t = frame.time_seconds;
            if !t.is_finite() || t < 0.0 || prev.is_some_and(|p| t <= p) {
                return Err(error(format!(
                    "animation {} has invalid keyframe times",
                    clip.name
                )));
            }
            prev = Some(t);
            for (name, delta) in &frame.pose {
                let i = by_name.get(name.as_str()).ok_or_else(|| {
                    error(format!(
                        "animation {} refers to missing bone {name}",
                        clip.name
                    ))
                })?;
                if !delta.is_finite() || (delta.length_squared() - 1.0).abs() > 0.001 {
                    return Err(error(format!(
                        "animation {} has invalid rotation for {name}",
                        clip.name
                    )));
                }
                animated.insert(*i);
            }
        }
        if animated.is_empty() {
            return Err(error(format!(
                "animation {} has no bone channels",
                clip.name
            )));
        }
        let times = binary.accessor(
            None,
            5126,
            "SCALAR",
            clip.frames.len(),
            clip.frames
                .iter()
                .flat_map(|f| f.time_seconds.to_le_bytes()),
            Some((json!([clip.frames[0].time_seconds]), json!([prev.unwrap()]))),
        );
        let mut samplers = Vec::new();
        let mut channels = Vec::new();
        for i in animated {
            let bone = &bones[i];
            let mut prev = bone.bind.rotation.normalize();
            let rotations = clip.frames.iter().flat_map(|frame| {
                let mut key = (bone.bind.rotation
                    * frame
                        .pose
                        .get(&bone.name)
                        .copied()
                        .unwrap_or(Quat::IDENTITY))
                .normalize();
                // Use one quaternion hemisphere across adjacent keys for any consumer.
                if key.dot(prev) < 0.0 {
                    key = -key;
                }
                prev = key;
                key.to_array().into_iter().flat_map(f32::to_le_bytes)
            });
            let access = binary.accessor(None, 5126, "VEC4", clip.frames.len(), rotations, None);
            channels.push(
                json!({"sampler":samplers.len(), "target":{"node":first+i,"path":"rotation"}}),
            );
            samplers.push(json!({"input":times, "interpolation":"LINEAR", "output":access}));
        }
        animations.push(json!({"name":clip.name, "samplers":samplers,"channels":channels}));
    }
    if !animations.is_empty() {
        doc["animations"] = json!(animations);
    }
    Ok(())
}
