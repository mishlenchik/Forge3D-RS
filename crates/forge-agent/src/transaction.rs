//! In-memory two-phase edits: canonical hash, exact revision, scratch QA,
//! and one atomic publication. No files or non-scene tool side effects.
use crate::mcp::frame::AssetSeal;
use crate::{diagnostic, err, spatial, validate_scene, Command, DiagnosticResult, Session};
use forge_core::{Result, Scene};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::sync::Arc;

const MAX_COMMANDS: usize = 24;
pub(crate) const GEOMETRY_BUDGET: usize = 350_000;
pub(crate) const FLOOR_TOLERANCE_M: f32 = 0.000_01;
const COLLISION_TOLERANCE_M: f32 = 0.000_001;

pub(crate) struct PendingEdit {
    hash: String,
    assets: Option<AssetSeal>,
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
    if_revision: Option<u64>,
    #[serde(default)]
    review_only: bool,
    frame: Option<crate::mcp::frame::Mode>,
    focus_part: Option<String>,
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
    /// A scene can have many failures. Keep deterministic evidence for
    /// recovery without echoing the entire contact graph in an MCP error.
    fn refusal(&self, preview: bool) -> crate::EditDiagnostic {
        const LIMIT: usize = 4;
        let (code, hint) = if !self.floor_penetration_m_by_part.is_empty() {
            ("transaction.floor","Raise the affected parts along world Y by the listed depths in metres or verify floor_y_m.")
        } else if !self.intersecting_parts.is_empty() {
            ("transaction.intersection","Separate the listed pairs or revise their dimensions. Inspect the gap before previewing again.")
        } else if !self.self_contact_pairs_by_part.is_empty() {
            ("transaction.self_contact","Inspect folds or duplicate surfaces on the listed parts. Revise the geometry before previewing again.")
        } else {
            ("transaction.open_mesh","Check boundary and non-manifold edges. An open cloth or shell is not a closed solid.")
        };
        let mut issue = if preview {
            diagnostic::field(code, "/commands", "preview refused; scene unchanged", hint)
        } else {
            diagnostic::field(code, "/planHash", "transaction rolled back", hint)
        };
        let pairs = self.intersecting_parts.len();
        let folds = self.self_contact_pairs_by_part.len();
        let floors = self.floor_penetration_m_by_part.len();
        issue.qa = Some(Box::new(json!({
            "intersecting_parts":&self.intersecting_parts[..pairs.min(LIMIT)],
            "self_contact_pairs_by_part":self.self_contact_pairs_by_part.iter().take(LIMIT).collect::<BTreeMap<_,_>>(),
            "floor_penetration_m_by_part":self.floor_penetration_m_by_part.iter().take(LIMIT).collect::<BTreeMap<_,_>>(),
            "non_manifold_or_boundary_edges":self.non_manifold_or_boundary_edges,
            "counts":{"intersecting_pairs":pairs,"self_contact_parts":folds,"floor_parts":floors},
            "truncated":pairs>LIMIT||folds>LIMIT||floors>LIMIT
        })));
        issue
    }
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
        let contact_count = spatial::distance::Tree::world_contacts(
            &part.mesh,
            scene.world_matrix(&part.id)?,
            COLLISION_TOLERANCE_M,
        )?;
        if contact_count != 0 {
            result
                .self_contact_pairs_by_part
                .insert(part.id.clone(), contact_count);
        }
    }
    Ok(result)
}

fn decode_commands(values: &[Value]) -> DiagnosticResult<Vec<Command>> {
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

/// A modifier replaces its input mesh; a creation retains every part.
/// Recompute after each edit, including any adjustments added by the planner.
/// Unrelated operations remain covered by the scene-wide check below.
fn output_allowance(scene: &Scene, command: &Command) -> u64 {
    let replaced = match command {
        Command::ApplyModifier { id, .. } | Command::AddModifier { id, .. } => Some(id),
        Command::CreatePart { .. } | Command::GeoNodeGraph { .. } => None,
        _ => return u64::MAX,
    };
    let retained = scene
        .parts
        .iter()
        .filter(|p| Some(&p.id) != replaced)
        .map(|p| p.mesh.triangle_count())
        .sum();
    GEOMETRY_BUDGET.saturating_sub(retained) as u64
}

enum Replay {
    Preview,
    Commit,
}

fn candidate(session: &Session, commands: &[Value], mode: Replay) -> DiagnosticResult<Session> {
    let mut scratch = Session::new(session.scene.name.clone());
    scratch.scene = Arc::clone(&session.scene);
    scratch.authoring = Arc::clone(&session.authoring);
    scratch.revision = session.revision;
    scratch.last_stroke = session.last_stroke.clone();
    for (i, command) in decode_commands(commands)?.into_iter().enumerate() {
        // A preview never publishes history or revision deltas. Keep just
        // one private scene and authoring copy across the batch. Commit must
        // replay every command through the normal delta path for live clients.
        let output_limit = output_allowance(&scratch.scene, &command);
        let step = match mode {
            Replay::Preview => scratch.execute_draft(command, output_limit),
            Replay::Commit => scratch.execute_bounded(command, output_limit).map(|_| ()),
        };
        let op = diagnostic::op(&commands[i]);
        step.map_err(|e| e.at(i, op))?;
        let actual = scratch.scene.triangle_count();
        if actual > GEOMETRY_BUDGET {
            let problem = forge_core::KernelDiagnostic::new(
                "transaction.triangle_limit", "",
                format!("scene has {actual} triangles after this command"),
                "Simplify the affected mesh or reduce the detail of earlier parts before submitting a new plan.",
            ).budget(actual as u64, GEOMETRY_BUDGET as u64);
            return Err(crate::EditDiagnostic::from(problem).at(i, op));
        }
    }
    validate_scene(&scratch.scene)?;
    Ok(scratch)
}

fn plan_hash(
    revision: u64,
    sequence: u64,
    floor: f32,
    commands: &[Value],
    assets: Option<&AssetSeal>,
) -> Result<String> {
    let bytes = serde_json::to_vec(&json!({
        "domain":"forge3d-plan-scene-edit-v2",
        "revision":revision,"sequence":sequence,"floor_y_m":floor,"commands":commands,
        "assets":assets
    }))
    .map_err(|e| err(e.to_string()))?;
    Ok(crate::sha256(bytes.as_slice())?)
}

#[cfg(test)]
pub(crate) fn execute(args: Value, session: &mut Session) -> DiagnosticResult<Value> {
    execute_resolving(
        args,
        session,
        &mut crate::mcp::frame::Recorder::default(),
        |_| Ok(()),
    )
}

/// Check the request and its expected revision before touching asset paths.
/// A read-only review runs the full candidate and QA on isolated state.
pub(crate) fn execute_resolving(
    args: Value,
    session: &mut Session,
    recorder: &mut crate::mcp::frame::Recorder<'_>,
    mut resolve: impl FnMut(&mut Value) -> DiagnosticResult<()>,
) -> DiagnosticResult<Value> {
    if session.live.is_some() {
        return Err(diagnostic::failed(
            "live sessions reject unscoped batches; use apply_live_delta",
        ));
    }
    if args.get("planHash").is_some() && !args.as_object().is_some_and(|m| m.len() == 1) {
        return Err(diagnostic::field(
            "transaction.exclusive",
            "/planHash",
            "a commit must contain only the original planHash",
            "Send only planHash to commit. Use a separate commands request to preview or review.",
        ));
    }
    if args.get("if_revision").is_some_and(|v| !v.is_u64()) {
        return Err(diagnostic::field(
            "transaction.revision",
            "/if_revision",
            "expected an unsigned scene revision",
            "Supply the integer revision returned by inspect_scene.",
        ));
    }
    if args
        .get("frame")
        .is_some_and(|v| !matches!(v.as_str(), Some("metrics" | "image")))
    {
        return Err(diagnostic::field("frame.mode","/frame","unknown frame mode",
            "Use metrics for a small report, image to attach a PNG, or omit frame to skip rendering."));
    }
    if let Some(value) = args.get("focus_part") {
        if args.get("frame").is_none() {
            return Err(diagnostic::field(
                "frame.focus_part",
                "/focus_part",
                "focus_part requires a frame",
                "Include frame: metrics or frame: image, or omit focus_part for geometry-only QA.",
            ));
        }
        crate::mcp::frame::check_focus(value.as_str().unwrap_or_default())?;
    }
    let request: PlanArgs = serde_json::from_value(args).map_err(|e| {
        diagnostic::field(
            "transaction.request",
            "",
            format!("invalid plan_scene_edit: {e}"),
            "Pass commands for a preview, or planHash alone to publish a reviewed plan.",
        )
    })?;
    if let Some(expected) = request.if_revision {
        if expected != session.revision() {
            return Err(diagnostic::field(
                "transaction.stale_revision",
                "/if_revision",
                format!(
                    "expected revision {expected}, current revision {}",
                    session.revision()
                ),
                "Inspect the current scene again and rebase the proposed commands before retrying.",
            ));
        }
    }
    match (request.commands, request.plan_hash, request.floor_y_m) {
        (Some(mut commands), None, floor) => {
            let floor = floor.unwrap_or(0.);
            if !floor.is_finite() || floor.abs() > 1e5 {
                return Err(diagnostic::failed(
                    "floor_y_m must be finite and within 100000 m",
                ));
            }
            if commands.is_empty() || commands.len() > MAX_COMMANDS {
                return Err(diagnostic::field(
                    "transaction.count",
                    "/commands",
                    format!("supply 1–{MAX_COMMANDS} in-memory edit commands"),
                    "Split the batch into smaller previews. Each commit changes the revision.",
                ));
            }
            for (index, command) in commands.iter_mut().enumerate() {
                resolve(command).map_err(|e| e.at(index, diagnostic::op(command)))?;
            }
            // Ordinary previews replace the pending commit. A comparison
            // cannot cancel an already reviewed plan, even if it fails QA.
            if !request.review_only {
                session.pending_edit = None;
            }
            let mut proposed = candidate(session, &commands, Replay::Preview)?;
            if request.frame.is_some() {
                crate::mcp::frame::validate_view(
                    &proposed.scene,
                    request.camera.as_deref(),
                    request.aspect_ratio,
                    request.focus_part.as_deref(),
                )?;
            }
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
                proposed = candidate(session, &commands, Replay::Preview)?;
            }
            if let Some(guard) = session.recovery.as_mut() {
                // The optional benchmark guard records failures. A comparison
                // must enforce the same policy without recording a rejection.
                if request.review_only {
                    crate::autopilot::FixtureGuard::default()
                        .validate_candidate(&proposed.scene, &commands)?;
                } else {
                    guard.validate_candidate(&proposed.scene, &commands)?;
                }
            }
            let qa = check(&proposed.scene, floor)?;
            if !qa.passed() {
                return Err(qa.refusal(true));
            }
            let critique = if adjustments.is_empty() {
                original
            } else {
                crate::critique::inspect(&proposed, options)?
            };
            let revision = session.revision;
            let mut report = json!({"base_revision":revision,"critique":critique,
                "planned_adjustments":adjustments,"command_count":commands.len(),"qa":qa,"published":false,
                "candidate":{"part_count":proposed.scene.parts.len(),"triangle_count":proposed.scene.triangle_count(),
                    "world_aabb_m":proposed.scene.bounds()?,"lights":proposed.scene.lights.len(),"cameras":proposed.scene.cameras.len()},
                "floor":{"axis":"world_y","height_m":floor,"tolerance_m":FLOOR_TOLERANCE_M}});
            // Only a preview that can issue a token needs to seal external
            // inputs. A metrics-free, read-only review never reads images.
            let assets = if request.review_only {
                None
            } else {
                recorder.asset_seal(&proposed.scene)?
            };
            if let Some(seal) = &assets {
                report["checked_assets"] = seal.summary();
            }
            if let Some(mode) = request.frame {
                report["frame"] = recorder.capture(
                    &proposed.scene,
                    request.camera.as_deref(),
                    request.aspect_ratio,
                    mode,
                    request.focus_part.as_deref(),
                )?;
                if assets.is_some() {
                    recorder.verify_assets(&proposed.scene, assets.as_ref(), false)?;
                }
            }
            if request.review_only {
                report["phase"] = "reviewed".into();
                report["read_only"] = true.into();
                return Ok(report);
            }
            session.plan_sequence = session
                .plan_sequence
                .checked_add(1)
                .ok_or_else(|| err("scene plan sequence exhausted"))?;
            let hash = plan_hash(
                revision,
                session.plan_sequence,
                floor,
                &commands,
                assets.as_ref(),
            )?;
            report["phase"] = "planned".into();
            report["planHash"] = hash.clone().into();
            session.pending_edit = Some(PendingEdit {
                hash,
                assets,
                revision,
                commands,
                floor_y_m: floor,
            });
            Ok(report)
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
                    pending.assets.as_ref(),
                )? != pending.hash
            {
                session.pending_edit = None;
                return Err(diagnostic::failed(
                    "stale planHash; scene changed since preview",
                ));
            }
            let pending = session.pending_edit.take().expect("pending plan checked");
            let proposed = candidate(session, &pending.commands, Replay::Commit)?;
            if let Some(guard) = session.recovery.as_mut() {
                guard.validate_candidate(&proposed.scene, &pending.commands)?;
            }
            let qa = check(&proposed.scene, pending.floor_y_m)?;
            if !qa.passed() {
                return Err(qa.refusal(false));
            }
            recorder.verify_assets(&proposed.scene, pending.assets.as_ref(), true)?;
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
    fn preview_matches_commit_without_generating_publication_history() {
        let mut s = Session::new("draft");
        s.execute(diagnostic::decode(&box_edit("seed", [0., 0.5, 0.])).unwrap())
            .unwrap();
        let batch = vec![
            json!({"op":"add_modifier","id":"seed","modifier":{"type":"bevel","width":0.1}}),
            json!({"op":"add_modifier","id":"seed","modifier":{"type":"weighted_normals"}}),
            json!({"op":"remove_modifier","id":"seed","index":1}),
            json!({"op":"set_environment","environment":{"fog_density":0.01}}),
            box_edit("second", [2., 0.5, 0.]),
        ];
        let preview = candidate(&s, &batch, Replay::Preview).unwrap();
        let commit = candidate(&s, &batch, Replay::Commit).unwrap();
        assert_eq!(preview.scene(), commit.scene());
        assert_eq!(preview.modifiers("seed"), commit.modifiers("seed"));
        assert_eq!(preview.revision(), commit.revision());
        assert!(preview.last_delta().is_none());
        assert!(preview.before.is_none());
        assert_eq!(commit.changes_since(1).len(), batch.len());
        assert_eq!(commit.before.as_ref().unwrap().parts.len(), 1);
        assert_eq!(s.scene().triangle_count(), 12);
        assert_eq!(s.revision(), 1);
        assert!(s.modifiers("seed").is_empty());
        let mut failed = batch.clone();
        failed.push(
            json!({"op":"add_modifier","id":"unknown","modifier":{"type":"weighted_normals"}}),
        );
        for mode in [Replay::Preview, Replay::Commit] {
            let Some(failure) = candidate(&s, &failed, mode).err() else {
                panic!("invalid draft accepted")
            };
            assert_eq!(failure.detail.path, "/commands/5/id");
            assert_eq!(s.scene().triangle_count(), 12);
            assert_eq!(s.revision(), 1);
        }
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
