//! A deterministic, deliberately limited weak-model simulator. Not an LLM or
//! a general mesh certificate. Box dimensions make wall and contact distances
//! analytic; the seam probe reads the actual UVs after chart splitting.
use crate::{err, mcp, sha256, Session};
use forge_core::{
    AssetObservation, AutopilotBenchmarkReport, AutopilotFault, AutopilotTrial, Mesh,
    RecoveryPolicy, Result, Scene, Vec3,
};
use forge_geom::{primitive, unwrap_uv, Primitive, UvMode};
use serde_json::{json, Value};
use std::{io::Write, time::Instant};

pub const DEFAULT_SEED: u64 = 707;
const POLICY: RecoveryPolicy = RecoveryPolicy {
    max_attempts: 2,
    min_wall_mm: 2.,
    max_gap_mm: 0.01,
    max_uv_error: 0.0001,
};

/// Extra, opt-in work-order constraints only for this fixture. The guard sees
/// neither the random seed nor the expected fault; it measures the proposed
/// candidate, keeps just the rejected edit and diagnostics, never the candidate.
#[derive(Default)]
pub(crate) struct FixtureGuard {
    rejected: Option<(Vec<Value>, AssetObservation)>,
}
impl FixtureGuard {
    pub(crate) fn validate_candidate(&mut self, scene: &Scene, commands: &[Value]) -> Result<()> {
        self.rejected = None;
        let observation = observe(scene)?;
        if observation.passes(&POLICY) {
            return Ok(());
        }
        self.rejected = Some((commands.to_vec(), observation));
        Err(err(format!(
            "preview refused; scene unchanged; plate work order QA={}",
            json!(observation)
        )))
    }
    pub(crate) fn correction(&self, scene: &Scene) -> Result<Option<(Vec<Value>, &'static str)>> {
        let Some((commands, obs)) = &self.rejected else {
            return Ok(None);
        };
        let mut commands = commands.clone();
        let plate = scene
            .part_world_bounds("plate")?
            .ok_or_else(|| err("missing plate bounds"))?;
        let part = commands
            .iter_mut()
            .find(|op| op["op"] == "create_part" && op["id"] == "cap")
            .ok_or_else(|| err("cannot identify rejected cap"))?;
        let mut size: Vec3 = serde_json::from_value(part["primitive"]["size"].clone())
            .map_err(|e| err(e.to_string()))?;
        if obs.min_wall_mm < POLICY.min_wall_mm {
            size = size.max(Vec3::splat((POLICY.min_wall_mm * 0.002) as f32));
            part["primitive"]["size"] = json!(size);
        }
        if obs.invalid_coordinates != 0
            || obs.max_gap_mm > POLICY.max_gap_mm
            || obs.min_wall_mm < POLICY.min_wall_mm
        {
            let c = plate.center();
            part["transform"]["translation"] = json!([c.x, plate.max.y + 0.5 * size.y, c.z]);
        }
        let why = if obs.max_uv_error > POLICY.max_uv_error {
            commands.retain(|op| op["op"] != "offset_face_uv");
            "Adjacent charts sample different colors at a shared edge. Keep box unwrap and remove the shifted UV chart."
        } else if obs.min_wall_mm < POLICY.min_wall_mm {
            "Thicken the undersized wall with a 2x safety margin and recompute floor contact from the upper plate surface."
        } else if obs.invalid_coordinates > 0 {
            "Out-of-envelope vertices. Recenter the part over the measured support footprint."
        } else {
            "Disconnected assembly. Seat the cap at the measured plate maximum Y plus half the cap thickness."
        };
        Ok(Some((commands, why)))
    }
}

// A piecewise affine procedural texture: on each reference chart RGB encodes
// normalized local XYZ. Invert each chart basis to evaluate it at the *edited*
// UVs. Duplicate corners must return the same RGB; affine interpolation makes
// the maximum error along each entire straight seam occur at an endpoint.
fn seam_error(m: &Mesh) -> Result<f64> {
    let bounds = m.bounds().ok_or_else(|| err("missing cap geometry"))?;
    let size = bounds.size();
    let reference = unwrap_uv(&primitive(&Primitive::Box { size })?, UvMode::Box)?;
    if reference.positions != m.positions
        || reference.faces != m.faces
        || m.uvs.len() != m.positions.len()
    {
        return Err(err("expected six chart-split faces"));
    }
    let mut colors = vec![Vec3::ZERO; m.positions.len()];
    for f in &reference.faces {
        let [a, b, c] = [f[0] as usize, f[1] as usize, f[2] as usize];
        let u = reference.uvs[b] - reference.uvs[a];
        let v = reference.uvs[c] - reference.uvs[a];
        let det = u.perp_dot(v);
        if det.abs() < 1e-10 {
            return Err(err("degenerate reference chart"));
        }
        for &i in f {
            let i = i as usize;
            let uv = m.uvs[i] - reference.uvs[a];
            let xyz = m.positions[a]
                + (m.positions[b] - m.positions[a]) * (uv.perp_dot(v) / det)
                + (m.positions[c] - m.positions[a]) * (u.perp_dot(uv) / det);
            colors[i] = (xyz - bounds.min) / size;
        }
    }
    let mut worst = 0f32;
    let mut pairs = 0;
    for i in 0..colors.len() {
        for j in 0..i {
            if m.positions[i] == m.positions[j] {
                pairs += 1;
                worst = worst.max((colors[i] - colors[j]).abs().max_element());
            }
        }
    }
    if pairs != 24 {
        return Err(err("expected 8 physical corners, each shared by 3 charts"));
    }
    Ok(worst as f64)
}

fn observe(scene: &Scene) -> Result<AssetObservation> {
    let plate = scene
        .part_world_bounds("plate")?
        .ok_or_else(|| err("missing plate"))?;
    let cap = scene
        .part_world_bounds("cap")?
        .ok_or_else(|| err("missing cap"))?;
    let part = scene.part("cap").ok_or_else(|| err("missing cap"))?;
    let world = scene.world_matrix("cap")?;
    let invalid_coordinates = part
        .mesh
        .positions
        .iter()
        .filter(|&&v| {
            let p = world.transform_point3(v);
            !p.is_finite()
                || p.x < plate.min.x
                || p.x > plate.max.x
                || p.z < plate.min.z
                || p.z > plate.max.z
        })
        .count() as u32;
    let d = forge_geom::diagnostics(scene, 1e-6)?;
    let mut separation = (cap.min - plate.max)
        .max(plate.min - cap.max)
        .max(Vec3::ZERO);
    separation.y = (cap.min.y - plate.max.y).abs();
    Ok(AssetObservation {
        invalid_coordinates,
        max_gap_mm: separation.length() as f64 * 1000.,
        min_wall_mm: plate.size().min(cap.size()).min_element() as f64 * 1000.,
        max_uv_error: seam_error(&part.mesh)?,
        errors: (d.non_manifold_edges
            + d.intersections
            + scene
                .parts
                .iter()
                .filter(|p| !forge_geom::is_watertight(&p.mesh))
                .count()) as u32,
        warnings: (d.floating_parts + d.report.disconnected.len().saturating_sub(1)) as u32,
    })
}

fn digest(s: &Session) -> Result<String> {
    let bytes = serde_json::to_vec(&json!({"document":s.document(),"revision":s.revision()}))
        .map_err(|e| err(e.to_string()))?;
    Ok(sha256(bytes.as_slice())?)
}

fn rpc(
    session: &mut Session,
    trace: &mut impl Write,
    case: u32,
    n: u32,
    name: &str,
    args: Value,
) -> Result<Value> {
    let req = json!({"jsonrpc":"2.0","method":"tools/call","id":case*10+n,"params":{"name":name,"arguments":args}});
    let mut out = Vec::new();
    mcp::serve(
        std::io::Cursor::new(format!("{req}\n")),
        &mut out,
        session,
        &std::env::current_dir()?,
    )?;
    let response: Value = serde_json::from_slice(&out).map_err(|e| err(e.to_string()))?;
    writeln!(
        trace,
        "{}",
        json!({"case":case,"request":req,"response":response})
    )?;
    if response["id"] != req["id"] || !response["result"]["structuredContent"].is_object() {
        return Err(err("MCP response malformed"));
    }
    Ok(response["result"]["structuredContent"].clone())
}

fn trial(
    case: u32,
    fault: AutopilotFault,
    r: u32,
    trace: &mut impl Write,
) -> Result<AutopilotTrial> {
    use AutopilotFault::*;
    let mut session = Session::new("Axis-aligned plate fixture");
    let center = ((r % 17) as f32 - 8.) / 1024.;
    let top = (7 + (r >> 8) % 4) as f32 / 1024.;
    session.execute(serde_json::from_value(json!({"op":"create_part","id":"plate","primitive":{"type":"box","size":[0.125,top,0.0625]},"transform":{"translation":[center,top/2.,0.]}})).map_err(|e|err(e.to_string()))?)?;
    session.recovery = Some(FixtureGuard::default());
    let before_digest = digest(&session)?;
    writeln!(
        trace,
        "{}",
        json!({"case":case,"initial":session.document(),"revision":session.revision(),"policy":POLICY,"before_digest":before_digest})
    )?;
    let started = Instant::now();
    let strength = 1. + ((r >> 16) % 8) as f32 / 8.;
    let thickness = if fault == ThinWalls {
        strength / 2048.
    } else {
        4. / 1024.
    };
    let x = if fault == BrokenCoordinates {
        1000. * strength
    } else {
        center
    };
    let y = top
        + thickness / 2.
        + if fault == FloatingParts {
            strength / 64.
        } else {
            0.
        };
    let mut commands = vec![
        json!({"op":"create_part","id":"cap","primitive":{"type":"box","size":[0.0625,thickness,0.03125]},"transform":{"translation":[x,y,0.]}}),
        json!({"op":"apply_modifier","id":"cap","modifier":{"type":"unwrap","mode":"box"}}),
    ];
    if fault == UvSeamArtifacts {
        commands.push(
            json!({"op":"offset_face_uv","id":"cap","face":(r>>24)%6,"offset":[strength/512.,0.]}),
        )
    }
    let refused = rpc(
        &mut session,
        trace,
        case,
        1,
        "plan_scene_edit",
        json!({"commands":commands}),
    )?;
    let after_rollback_digest = digest(&session)?;
    let mut t = AutopilotTrial {
        case_id: case,
        fault,
        rejection: refused["error"].as_str().map(str::to_owned),
        invalid_commits: u32::from(
            before_digest != after_rollback_digest || refused["result"]["published"] == true,
        ),
        before_digest,
        after_rollback_digest,
        proposed_tool: None,
        executed_tool: None,
        attempts: 1,
        accepted_edits: 0,
        final_digest: String::new(),
        observed: None,
        elapsed_us: 0,
    };
    if refused["ok"] == false {
        let action = rpc(
            &mut session,
            trace,
            case,
            2,
            "propose_next_action",
            json!({}),
        )?;
        let call = &action["result"];
        t.proposed_tool = call["tool"].as_str().map(str::to_owned);
        if let Some(name @ "plan_scene_edit") = call["tool"].as_str() {
            t.attempts += 1;
            let proposal = rpc(
                &mut session,
                trace,
                case,
                3,
                name,
                call["arguments"].clone(),
            )?;
            t.executed_tool = Some(name.into());
            if proposal["result"]["phase"] == "planned"
                && digest(&session)? == t.after_rollback_digest
            {
                let commit = rpc(
                    &mut session,
                    trace,
                    case,
                    4,
                    "plan_scene_edit",
                    json!({"planHash":proposal["result"]["planHash"]}),
                )?;
                if commit["result"]["published"] == true && digest(&session)? != t.before_digest {
                    t.accepted_edits += 1;
                }
            }
        }
    }
    t.final_digest = digest(&session)?;
    if session.scene().part("cap").is_some() {
        let observed = observe(session.scene())?;
        if t.accepted_edits > 0 && !observed.passes(&POLICY) {
            t.invalid_commits += 1
        }
        t.observed = Some(observed);
    }
    t.elapsed_us = started.elapsed().as_micros() as u64;
    writeln!(
        trace,
        "{}",
        json!({"case":case,"trial":t,"final":session.document()})
    )?;
    Ok(t)
}

pub fn evaluate(seed: u64, mut trace: impl Write) -> Result<AutopilotBenchmarkReport> {
    use AutopilotFault::*;
    let mut state = seed;
    let mut trials = Vec::new();
    for case in 1..=12 {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let fault =
            [BrokenCoordinates, FloatingParts, ThinWalls, UvSeamArtifacts][(case - 1) as usize % 4];
        trials.push(trial(case, fault, (state >> 32) as u32, &mut trace)?);
    }
    let report=AutopilotBenchmarkReport{input_id:"synthetic:axis-aligned-plate-cap/v1; analytic wall/contact; chart-affine seam RGB; no external LLM".into(),seed,policy:POLICY,trials};
    report.validate()?;
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn real_rpc_recovery_replays_all_faults() {
        let mut trace = Vec::new();
        let mut a = evaluate(DEFAULT_SEED, &mut trace).unwrap();
        assert!(
            a.passed(),
            "{:?}",
            a.trials.iter().find(|t| !t.recovered(&POLICY))
        );
        assert_eq!(trace.iter().filter(|&&b| b == b'\n').count(), 72);
        let mut b = evaluate(DEFAULT_SEED, std::io::sink()).unwrap();
        for t in a.trials.iter_mut().chain(&mut b.trials) {
            t.elapsed_us = 0;
        }
        assert_eq!(a, b);
        for t in a.trials {
            assert_ne!(t.before_digest, t.final_digest);
            let raw = t.rejection.unwrap();
            let obs: AssetObservation =
                serde_json::from_str(raw.split_once("QA=").unwrap().1).unwrap();
            use AutopilotFault::*;
            assert!(match t.fault {
                BrokenCoordinates => obs.invalid_coordinates > 0,
                FloatingParts => obs.max_gap_mm > POLICY.max_gap_mm,
                ThinWalls => obs.min_wall_mm < POLICY.min_wall_mm,
                UvSeamArtifacts => obs.max_uv_error > POLICY.max_uv_error,
            });
        }
    }
}
