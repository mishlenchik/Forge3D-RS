use crate::{
    error, export_scene, gltf_format, import_scene, mode, read_limited, validate_scene, MAX_BYTES,
};
use forge_core::{KinematicJoint, Result, Scene, SculptDocument, SculptState};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, HashSet},
    fs,
    path::Path,
};

#[derive(Serialize, Deserialize)]
pub(crate) struct Authoring {
    pub version: u32,
    #[serde(default)]
    pub sculpt: BTreeMap<String, SculptState>,
    #[serde(default)]
    pub joints: BTreeMap<String, KinematicJoint>,
}
impl Authoring {
    pub fn for_export(doc: &SculptDocument) -> Option<Self> {
        if doc.sculpt.is_empty() && doc.joints.is_empty() {
            None
        } else {
            Some(Self {
                version: 1,
                sculpt: doc.sculpt.clone(),
                joints: doc.joints.clone(),
            })
        }
    }
}
fn validate_bindings(doc: &SculptDocument) -> Result<()> {
    for key in doc.sculpt.keys() {
        if doc.scene.part(key).is_none() {
            return Err(error(format!(
                "sculpt state references unknown part '{key}'"
            )));
        }
    }
    let mut children = HashSet::new();
    for (key, joint) in &doc.joints {
        let Some(child) = doc.scene.part(&joint.child) else {
            return Err(error(format!("joint '{key}' references an unknown child")));
        };
        if child.parent.as_deref() != Some(joint.parent.as_str())
            || doc.scene.part(&joint.parent).is_none()
        {
            return Err(error(format!(
                "joint '{key}' parent must match the scene graph"
            )));
        }
        if key != &joint.id || key.is_empty() || !children.insert(&joint.child) {
            return Err(error(format!(
                "joint '{key}' has an invalid ID or duplicate child binding"
            )));
        }
        if !joint.axis.is_finite()
            || !joint.axis.length_squared().is_finite()
            || joint.axis.length_squared() < 1e-12
            || !joint.angles_degrees.is_finite()
            || !joint.min_degrees.is_finite()
            || !joint.max_degrees.is_finite()
            || joint.min_degrees > joint.max_degrees
        {
            return Err(error(format!(
                "joint '{key}' has invalid axis, pose or limits"
            )));
        }
    }
    Ok(())
}

/// Materialize all sculpt layers into a standalone render/export scene.
pub fn evaluate_document_scene(doc: &SculptDocument) -> Result<Scene> {
    validate_bindings(doc)?;
    let mut scene = doc.scene.clone();
    for part in &mut scene.parts {
        if let Some(state) = doc.sculpt.get(&part.id) {
            part.mesh = forge_geom::evaluate_sculpt(state)?;
        }
    }
    validate_scene(&scene)?;
    Ok(scene)
}

/// Read native sculpt JSON or model interchange. Only JSON and glTF retain authoring metadata.
pub fn import_document(path: &Path) -> Result<SculptDocument> {
    let doc = match mode(path)?.as_str() {
        "glb" | "gltf" => {
            let (scene, author) = gltf_format::load_with_authoring(path, &read_limited(path)?)?;
            if let Some(a) = author {
                if a.version != 1 {
                    return Err(error(format!(
                        "unsupported Forge sculpt metadata version {}",
                        a.version
                    )));
                }
                SculptDocument {
                    scene,
                    sculpt: a.sculpt,
                    joints: a.joints,
                }
            } else {
                SculptDocument {
                    scene,
                    ..SculptDocument::default()
                }
            }
        }
        "json" => {
            let raw = read_limited(path)?;
            let value: serde_json::Value = serde_json::from_slice(&raw)
                .map_err(|e| error(format!("invalid scene JSON: {e}")))?;
            if value.get("scene").is_some() {
                serde_json::from_value(value)
                    .map_err(|e| error(format!("invalid sculpt document: {e}")))?
            } else if value.get("parts").is_some() {
                SculptDocument {
                    scene: serde_json::from_value(value)
                        .map_err(|e| error(format!("invalid scene JSON: {e}")))?,
                    ..SculptDocument::default()
                }
            } else {
                return Err(error(
                    "expected a serialized sculpt document or scene JSON with parts",
                ));
            }
        }
        _ => SculptDocument {
            scene: import_scene(path)?,
            ..SculptDocument::default()
        },
    };
    validate_scene(&doc.scene)?;
    validate_bindings(&doc)?;
    Ok(doc)
}

/// Persist authored weights and joints in glTF extras or JSON; export evaluated geometry for OBJ/STL.
pub fn export_document(doc: &SculptDocument, path: &Path) -> Result<()> {
    let scene = evaluate_document_scene(doc)?;
    match mode(path)?.as_str() {
        "glb" => gltf_format::save_document(&scene, path, true, Authoring::for_export(doc)),
        "gltf" => gltf_format::save_document(&scene, path, false, Authoring::for_export(doc)),
        "json" => {
            let view = SculptDocument {
                scene,
                sculpt: doc.sculpt.clone(),
                joints: doc.joints.clone(),
            };
            let value = serde_json::to_vec_pretty(&view).map_err(|e| error(e.to_string()))?;
            if value.len() as u64 > MAX_BYTES {
                return Err(error("sculpt document exceeds 256 MiB input limit"));
            }
            fs::write(path, value)?;
            Ok(())
        }
        _ => export_scene(&scene, path),
    }
}
