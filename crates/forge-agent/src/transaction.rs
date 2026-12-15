//! In-memory two-phase edits: canonical hash, exact revision, scratch QA,
//! and one atomic publication. No files or non-scene tool side effects.
use crate::{diagnostic, err, spatial, validate_scene, Command, DiagnosticResult, Session};
use forge_core::{Result, Scene};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::sync::Arc;

const MAX_COMMANDS: usize = 24;
const GEOMETRY_BUDGET: usize = 350_000;
pub(crate) const FLOOR_TOLERANCE_M: f32 = 0.000_01;
const COLLISION_TOLERANCE_M: f32 = 0.000_001;

pub(crate) struct PendingEdit {
    hash: String,
    revision: u64,
    floor_y_m: f32,
    commands: Vec<Value>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PlanArgs {
    #[serde(default)]
    commands: Option<Vec<Value>>,
    #[serde(default, rename = "planHash")]
    plan_hash: Option<String>,
    #[serde(default)]
    floor_y_m: Option<f32>,
    auto_fix: Option<bool>,
    aspect_ratio: Option<f32>,
    min_wall_m: Option<f32>,
    camera: Option<String>,
}

#[derive(Serialize)]
struct Check {
    intersecting_parts: Vec<[String; 2]>,
    /// Contacts at the tolerance between non-incident triangles; conservative
    /// (coplanar contacts can count). The weld exactly matches duplicate vertices.
    self_contact_pairs_by_part: BTreeMap<String, usize>,
    non_manifold_or_boundary_edges: usize,
    floor_penetration_m_by_part: BTreeMap<String, f32>,
}

impl Check {
    fn passed(&self) -> bool {
        self.intersecting_parts.is_empty()
            && self.self_contact_pairs_by_part.is_empty()
            && self.non_manifold_or_boundary_edges == 0
            && self.floor_penetration_m_by_part.is_empty()
    }
}

pub(crate) fn ground_minima(scene: &Scene) -> Result<BTreeMap<String, f32>> {
    let mut minima = BTreeMap::new();
    for part in &scene.parts {
        if part.mesh.faces.is_empty() {
            continue;
        }
        let transform = scene.world_matrix(&part.id)?;
        let min = part
            .mesh
            .faces
            .iter()
            .flatten()
            .fold(f32::INFINITY, |acc, &i| {
                acc.min(
                    transform
                        .transform_point3(part.mesh.positions[i as usize])
                        .y,
                )
            });
        if !min.is_finite() {
            return Err(err("scene has non-finite floor geometry"));
        }
        minima.insert(part.id.clone(), min);
    }
    Ok(minima)
}

fn check(scene: &Scene, floor: f32) -> Result<Check> {
    if scene.triangle_count() > GEOMETRY_BUDGET {
        return Err(err("transaction exceeds the 350,000 triangle QA budget"));
    }
    let mut result = Check {
        intersecting_parts: vec![],
        self_contact_pairs_by_part: BTreeMap::new(),
        non_manifold_or_boundary_edges: 0,
        floor_penetration_m_by_part: ground_minima(scene)?
            .into_iter()
            .filter_map(|(id, m)| (m < floor - FLOOR_TOLERANCE_M).then_some((id, floor - m)))
            .collect(),
    };
    if scene.triangle_count() == 0 {
        return Ok(result);
    }
    let diagnostic = forge_geom::diagnostics(scene, COLLISION_TOLERANCE_M)?;
    result.intersecting_parts = diagnostic.report.clipping;
    result.intersecting_parts.sort();
    result.non_manifold_or_boundary_edges = diagnostic.non_manifold_edges;
    for part in scene.parts.iter().filter(|p| !p.mesh.faces.is_empty()) {
        let mesh = spatial::part_mesh(scene, &part.id)?;
        let contact_count =
            spatial::distance::Tree::from_mesh(&mesh)?.self_contacts(COLLISION_TOLERANCE_M);
        if contact_count != 0 {
            result
                .self_contact_pairs_by_part
                .insert(part.id.clone(), contact_count);
        }
    }
    Ok(result)
}

fn decode_commands(values: &[Value]) -> DiagnosticResult<Vec<Command>> {
    if values.is_empty() || values.len() > MAX_COMMANDS {
        return Err(diagnostic::failed(format!(
            "supply 1–{MAX_COMMANDS} in-memory edit commands"
        )));
    }
    values
        .iter()
        .enumerate()
        .map(|(i, value)| {
            let op = diagnostic::op(value);
            let command = diagnostic::decode(value).map_err(|e| e.at(i, op))?;
            if matches!(
                command,
                Command::Checkpoint { .. } | Command::Rollback { .. }
            ) {
                return Err(diagnostic::field(
                    "transaction.snapshot",
                    "/op",
                    "checkpoint/rollback cannot appear inside a transaction",
                    "Use a separate checkpoint call before the batch.",
                )
                .at(i, op));
            }
            Ok(command)
        })
        .collect()
}

fn candidate(session: &Session, commands: &[Value]) -> DiagnosticResult<Session> {
    let mut scratch = Session::new(session.scene.name.clone());
    scratch.scene = Arc::clone(&session.scene);
    scratch.authoring = Arc::clone(&session.authoring);
    scratch.revision = session.revision;
    scratch.last_stroke = session.last_stroke.clone();
    for (i, command) in decode_commands(commands)?.into_iter().enumerate() {
        scratch
            .execute_report_detailed(command)
            .map_err(|e| e.at(i, diagnostic::op(&commands[i])))?;
        if scratch.scene.triangle_count() > GEOMETRY_BUDGET {
            return Err(diagnostic::failed(
                "transaction exceeds the triangle QA budget during editing",
            ));
        }
    }
    validate_scene(&scratch.scene)?;
    Ok(scratch)
}

fn plan_hash(revision: u64, sequence: u64, floor: f32, commands: &[Value]) -> Result<String> {
    let bytes = serde_json::to_vec(&json!({
        "domain":"forge3d-plan-scene-edit-v1",
        "revision":revision,"sequence":sequence,"floor_y_m":floor,"commands":commands
    }))
    .map_err(|e| err(e.to_string()))?;
    Ok(crate::sha256(bytes.as_slice())?)
}

pub(crate) fn execute(args: Value, session: &mut Session) -> DiagnosticResult<Value> {
    if session.live.is_some() {
        return Err(diagnostic::failed(
            "live sessions reject unscoped batches; use apply_live_delta",
        ));
    }
    let request: PlanArgs =
        serde_json::from_value(args).map_err(|e| err(format!("invalid plan_scene_edit: {e}")))?;
    if request.plan_hash.is_some()
        && (request.auto_fix.is_some()
            || request.aspect_ratio.is_some()
            || request.min_wall_m.is_some()
            || request.camera.is_some())
    {
        return Err(diagnostic::failed(
            "a commit must contain only the original planHash",
        ));
    }
    match (request.commands, request.plan_hash, request.floor_y_m) {
        (Some(mut commands), None, floor) => {
            let floor = floor.unwrap_or(0.);
            if !floor.is_finite() || floor.abs() > 1e5 {
                return Err(diagnostic::failed(
                    "floor_y_m must be finite and within 100000 m",
                ));
            }
            // A successful preview is the only way to obtain a pending commit token.
            session.pending_edit = None;
            let mut proposed = candidate(session, &commands)?;
            let auto_fix = request.auto_fix.unwrap_or(false);
            let options = crate::critique::Options {
                focus: auto_fix.then_some("visual"),
                aspect_ratio: request.aspect_ratio,
                min_wall_m: request.min_wall_m,
                camera: request.camera.as_deref(),
                part: None,
                protect_surfaces: session.active_rig.is_some()
                    || session.studio.protects_surfaces(),
            };
            let original = crate::critique::inspect(&proposed, options)?;
            let adjustments = if auto_fix {
                original.adjustments()
            } else {
                Vec::new()
            };
            // Re-evaluate the complete plan. The exact appended commands are
            // presented before publication and included in the commit hash.
            if !adjustments.is_empty() {
                if commands.len() + adjustments.len() > MAX_COMMANDS {
                    return Err(diagnostic::failed("automatic corrections exceed the 24-command plan limit; submit a smaller batch"));
                }
                commands.extend(adjustments.iter().cloned());
                proposed = candidate(session, &commands)?;
            }
            if let Some(guard) = session.recovery.as_mut() {
                guard.validate_candidate(&proposed.scene, &commands)?;
            }
            let qa = check(&proposed.scene, floor)?;
            if !qa.passed() {
                return Err(diagnostic::failed(format!(
                    "preview refused; scene unchanged; QA={}",
                    serde_json::to_string(&qa).map_err(|e| err(e.to_string()))?
                )));
            }
            let critique = if adjustments.is_empty() {
                original
            } else {
                crate::critique::inspect(&proposed, options)?
            };
            session.plan_sequence = session
                .plan_sequence
                .checked_add(1)
                .ok_or_else(|| err("scene plan sequence exhausted"))?;
            let revision = session.revision;
            let hash = plan_hash(revision, session.plan_sequence, floor, &commands)?;
            let count = commands.len();
            session.pending_edit = Some(PendingEdit {
                hash: hash.clone(),
                revision,
                commands,
                floor_y_m: floor,
            });
            Ok(
                json!({"phase":"planned","planHash":hash,"base_revision":revision,
                "critique":critique,"planned_adjustments":adjustments,
                "command_count":count,"qa":qa,"published":false,
                "floor":{"axis":"world_y","height_m":floor,"tolerance_m":FLOOR_TOLERANCE_M}}),
            )
        }
        (None, Some(hash), None) => {
            let pending = session
                .pending_edit
                .as_ref()
                .ok_or_else(|| err("no pending scene edit; preview commands first"))?;
            if hash != pending.hash {
                return Err(diagnostic::failed("planHash mismatch; scene unchanged"));
            }
            if pending.revision != session.revision
                || plan_hash(
                    pending.revision,
                    session.plan_sequence,
                    pending.floor_y_m,
                    &pending.commands,
                )? != pending.hash
            {
                session.pending_edit = None;
                return Err(diagnostic::failed(
                    "stale planHash; scene changed since preview",
                ));
            }
            let pending = session.pending_edit.take().expect("pending plan checked");
            let proposed = candidate(session, &pending.commands)?;
            if let Some(guard) = session.recovery.as_mut() {
                guard.validate_candidate(&proposed.scene, &pending.commands)?;
            }
            let qa = check(&proposed.scene, pending.floor_y_m)?;
            if !qa.passed() {
                return Err(diagnostic::failed(format!(
                    "transaction rolled back; QA={}",
                    serde_json::to_string(&qa).map_err(|e| err(e.to_string()))?
                )));
            }
            // None of the scratch state becomes visible until re-application and
            // geometry QA have both succeeded. Checkpoint/rig/UV files and state
            // are not copied back; these commands can only edit scene authorship.
            session.scene = proposed.scene;
            session.authoring = proposed.authoring;
            session.revision = proposed.revision;
            session.before = proposed.before;
            session.last_stroke = proposed.last_stroke;
            session.history.extend(proposed.history);
            while session.history.len() > 96 {
                session.history.pop_front();
            }
            Ok(json!({"phase":"committed","planHash":hash,"published":true,
                "revision":session.revision,"command_count":pending.commands.len(),"qa":qa}))
        }
        _ => Err(diagnostic::failed(
            "preview with {commands,floor_y_m?} or commit with only {planHash}",
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_edit(id: &str, position: [f32; 3]) -> Value {
        json!({"op":"create_part","id":id,"primitive":{"type":"box","size":[1,1,1]},
            "transform":{"translation":position}})
    }

    #[test]
    fn exact_hash_one_shot_no_preview_mutation_and_stale_rejection() {
        let mut session = Session::new("transactions");
        let p = execute(
            json!({"commands":[box_edit("a",[0.,0.5,0.])]}),
            &mut session,
        )
        .unwrap();
        assert_eq!(session.revision(), 0);
        assert!(session.scene().parts.is_empty());
        assert!(execute(json!({"planHash":"wrong"}), &mut session).is_err());
        assert!(execute(json!({"planHash":p["planHash"]}), &mut session).is_ok());
        assert_eq!(session.revision(), 1);
        assert_eq!(session.scene().parts.len(), 1);
        assert!(execute(json!({"planHash":p["planHash"]}), &mut session).is_err());

        let p = execute(
            json!({"commands":[box_edit("b",[2.,0.5,0.])]}),
            &mut session,
        )
        .unwrap();
        session
            .execute(Command::Checkpoint { name: "rev".into() })
            .unwrap();
        assert!(execute(json!({"planHash":p["planHash"]}), &mut session)
            .unwrap_err()
            .to_string()
            .contains("stale planHash"));
        assert!(session.scene().part("b").is_none());
    }

    #[test]
    fn penetrating_floor_and_positive_volume_overlap_roll_back_entire_batch() {
        let mut session = Session::new("unsafe");
        let scene = serde_json::to_vec(session.scene()).unwrap();
        let floor = execute(
            json!({"commands":[box_edit("a",[0.,-1.,0.])]}),
            &mut session,
        )
        .unwrap_err()
        .to_string();
        assert!(
            floor.contains("floor_penetration_m_by_part") && floor.contains("\"a\":1.5"),
            "{floor}"
        );
        let collision = execute(
            json!({"commands":[box_edit("a",[0.,0.50,0.]),box_edit("b",[0.15,0.51,0.])]}),
            &mut session,
        )
        .unwrap_err()
        .to_string();
        assert!(
            collision.contains("\"intersecting_parts\":[[\"a\",\"b\"]]"),
            "{collision}"
        );
        assert_eq!(serde_json::to_vec(session.scene()).unwrap(), scene);
        assert_eq!(session.revision(), 0);
        assert!(session.pending_edit.is_none());
    }

    #[test]
    fn open_candidate_is_rejected_and_forbidden_plan_tools_do_not_execute() {
        let mut session = Session::new("nonmanifold");
        let e = execute(
            json!({"commands":[{"op":"create_part","id":"s","primitive":{
            "type":"lathe_open","segments":12,"profile":[[0.1,1],[0.2,1.4]]}}]}),
            &mut session,
        )
        .unwrap_err()
        .to_string();
        assert!(e.contains("non_manifold_or_boundary_edges"), "{e}");
        assert!(execute(
            json!({"commands":[{"op":"checkpoint","name":"not_allowed"}]}),
            &mut session
        )
        .is_err());
        assert!(session.checkpoints.is_empty());
    }
}
