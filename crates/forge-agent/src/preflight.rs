//! Read-only cost estimation against the current session. Does not issue a
//! pending transaction, allocate output meshes, or run a solver step.
use super::*;
use forge_core::KernelDiagnostic;
use serde_json::{json, Value};

pub(crate) type Checked<T> = std::result::Result<T, KernelDiagnostic>;

fn problem(
    code: &'static str,
    path: &str,
    message: impl Into<String>,
    hint: impl Into<String>,
) -> KernelDiagnostic {
    KernelDiagnostic::new(code, path, message, hint)
}

pub(super) fn body_path(mut e: KernelDiagnostic, parts: bool) -> KernelDiagnostic {
    if parts {
        if e.path == "/bodies" {
            e.path = "/parts".into();
        } else if let Some(index) = e
            .path
            .strip_prefix("/bodies/")
            .and_then(|tail| tail.split('/').next())
            .filter(|s| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit()))
        {
            e.path = format!("/parts/{index}");
        }
    }
    e
}

pub(crate) const OPS: &[&str] = &[
    "create_part",
    "geo_node_graph",
    "apply_modifier",
    "add_modifier",
    "physics_sim",
];

impl Session {
    /// Check one procedural edit. Returned counts are bounds in named units,
    /// never promises of elapsed time, memory use, or valid geometric output.
    pub fn preflight(&self, raw: &Value) -> Checked<Value> {
        let op = raw.get("op").and_then(Value::as_str).unwrap_or("");
        if !OPS.contains(&op) {
            return Err(problem(
                "preflight.unsupported_operation",
                "/op",
                format!("preflight requires one command: {}", OPS.join(", ")),
                "Use forge3d schema --op geo_node_graph --format yaml-example to see a request.",
            ));
        }
        let command = diagnostic::decode(raw).map_err(|e| *e.detail)?;
        let mut replaced = 0;
        let (estimate, scope, added) = match command {
            Command::CreatePart {
                id,
                parent,
                primitive,
                transform,
                material,
                ..
            } => {
                world::resolve_part(&self.scene, &id, parent.as_deref(), transform, material)?;
                let output = primitive
                    .preflight_detailed()
                    .map_err(|e| e.under("/primitive"))?;
                (json!({"output":output}),"Bounds include split render vertices and polygon corners. Placement and final topology still require evaluation.",output.triangles)
            }
            Command::GeoNodeGraph {
                id,
                parent,
                graph,
                transform,
                material,
                ..
            } => {
                world::resolve_part(&self.scene, &id, parent.as_deref(), transform, material)?;
                let estimate = graph.preflight_detailed().map_err(|e| e.under("/graph"))?;
                (json!(estimate),"One work unit is a produced vertex or polygon corner. Deferred nodes, placement and final topology require evaluation.", estimate.output.triangles)
            }
            Command::ApplyModifier { id, modifier } | Command::AddModifier { id, modifier } => {
                let append = op == "add_modifier";
                let target =
                    world::ModifierTarget::select(&self.scene, &self.authoring, &id, append)?;
                let input = &self.scene.parts[target.index].mesh;
                let output = modifier
                    .preflight_detailed(input)
                    .map_err(|e| e.under("/modifier"))?;
                replaced = input.triangle_count() as u64;
                let after = if append { target.depth + 1 } else { 0 };
                let stack = json!({"before":target.depth,"after":after});
                let mut estimate =
                    json!({"output":output,"input_triangles":replaced,"stack":stack});
                if let Modifier::Array {
                    count,
                    axis,
                    angle_degrees,
                    ..
                } = &modifier
                {
                    // The prepared layout removes coincident opposing caps.
                    // Count all placements before subtracting the surviving faces.
                    let raw = replaced * u64::from(*count);
                    let step = if axis.is_some() {
                        *angle_degrees / *count as f32
                    } else {
                        0.0
                    };
                    let mut array = json!({"copies":count,"raw_triangles":raw,"step_degrees":step});
                    if output.triangles.min == output.triangles.max {
                        array["removed_cap_triangles"] =
                            raw.saturating_sub(output.triangles.min).into();
                    }
                    estimate["array"] = array;
                }
                let scope = if append {
                    "Append to the current evaluated mesh. Reorder and removal replay the stored base."
                } else {
                    "Bake into the current evaluated mesh and clear its live stack only on execution."
                };
                (estimate, scope, output.triangles)
            }
            Command::PhysicsSim(sim) => {
                let shorthand = sim.parts.is_some();
                let selection = sim.selection(&self.authoring)?;
                let estimate = forge_geom::preflight_scene_motion_detailed(
                    &self.scene,
                    &selection,
                    sim.steps,
                    &sim.config,
                    sim.collider.as_deref(),
                    &sim.bindings,
                )
                .map_err(|e| body_path(e, shorthand))?;
                (json!(estimate),"Lower bound before dynamic contacts. No substeps executed; max_steps_before_contacts is optimistic.", forge_geom::CountBounds::default())
            }
            _ => {
                return Err(problem(
                    "preflight.unsupported_operation",
                    "/op",
                    "unsupported operation",
                    format!("Use one of: {}.", OPS.join(", ")),
                ))
            }
        };
        // The kernel and the transactional QA pass have different limits.
        // A successful standalone primitive may still be too large to review.
        let before = self.scene.triangle_count() as u64;
        let retained = before.saturating_sub(replaced);
        let min = retained.saturating_add(added.min);
        let max = retained.saturating_add(added.max);
        let limit = transaction::GEOMETRY_BUDGET as u64;
        let status = if min > limit {
            "over_limit"
        } else if max > limit {
            "uncertain"
        } else {
            "within_limit"
        };
        let budget =
            json!({"before":before,"after":{"min":min,"max":max},"limit":limit,"status":status});
        Ok(
            json!({"op":op,"revision":self.revision(),"read_only":true,"estimate":estimate,"scope":scope,"transaction_triangles":budget}),
        )
    }
}

/// Command file for 'validate --preflight': either the command object itself
/// or a single-command recipe, as printed by 'schema --op'. Never replay a
/// batch implicitly: callers must opt into a separate, existing base scene.
pub fn read_preflight(path: &Path, base: Option<&Path>) -> Checked<Value> {
    preflight_value(&read_request(path)?, base)
}

/// As above, retaining the submitted numeric values for optional JSON Patch
/// tests on rejected requests. Never re-open the file to compose a proposal.
pub fn read_preflight_detailed(path: &Path, base: Option<&Path>) -> DiagnosticResult<Value> {
    let input = read_request(path)?;
    preflight_value(&input, base).map_err(|e| EditDiagnostic::from(e).with_patch(&input))
}

fn read_request(path: &Path) -> Checked<Value> {
    const LIMIT: u64 = 4 * 1024 * 1024;
    let io_error = |e: std::io::Error| {
        problem(
            "preflight.read",
            "",
            e.to_string(),
            "Use a readable YAML or JSON command file.",
        )
    };
    let mut bytes = Vec::new();
    fs::File::open(path)
        .map_err(io_error)?
        .take(LIMIT + 1)
        .read_to_end(&mut bytes)
        .map_err(io_error)?;
    if bytes.len() as u64 > LIMIT {
        return Err(problem(
            "preflight.input_limit",
            "",
            "preflight request exceeds 4 MiB",
            "Provide one compact command; use --scene for an explicit base.",
        ));
    }
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let value: Value = match ext.as_str() {
        "json" => serde_json::from_slice(&bytes).map_err(|e| {
            problem(
                "input.json",
                "",
                e.to_string(),
                "Check the JSON line and column.",
            )
        })?,
        "yaml" | "yml" => serde_yaml::from_slice(&bytes).map_err(|e| {
            problem(
                "input.yaml",
                "",
                e.to_string(),
                "Check indentation and quoted strings.",
            )
        })?,
        _ => {
            return Err(problem(
                "preflight.format",
                "",
                "expected .json, .yaml or .yml",
                "Save the single command as YAML or JSON.",
            ))
        }
    };
    Ok(value)
}
fn preflight_value(value: &Value, base: Option<&Path>) -> Checked<Value> {
    let (raw, prefix) = if let Some(batch) = value.get("commands") {
        let valid = value.as_object().is_some_and(|map| {
            map.keys()
                .all(|k| matches!(k.as_str(), "commands" | "name"))
        }) && value.get("name").is_none_or(Value::is_string);
        if !valid || !batch.as_array().is_some_and(|a| a.len() == 1) {
            return Err(problem(
                "preflight.single_command",
                "/commands",
                "expected a recipe containing exactly one command",
                "Move prerequisite commands into the explicit --scene file.",
            ));
        }
        (&batch[0], "/commands/0")
    } else {
        (value, "")
    };
    let session = if let Some(path) = base {
        read_source(path)
            .and_then(|(document, recipe_authoring)| {
                let mut base = Session::from_document(document)?;
                if let Some(authored) = recipe_authoring {
                    base.authoring = authored;
                }
                Ok(base)
            })
            .map_err(|e| {
                problem(
                    "preflight.base_scene",
                    "",
                    e.to_string(),
                    "Validate the explicit --scene document separately.",
                )
            })?
    } else {
        Session::new("Preflight")
    };
    session.preflight(raw).map_err(|e| e.under(prefix))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cost_queries_preserve_pending_tokens() {
        let mut s = Session::new("draft");
        let box_part = json!({"op":"create_part","id":"parcel","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}});
        let proposed = transaction::execute(json!({"commands":[box_part]}), &mut s).unwrap();
        let hash = proposed["planHash"].as_str().unwrap();
        let graph = json!({"op":"geo_node_graph","id":"former","graph":{"nodes":[
            {"type":"primitive","primitive":{"type":"box","size":[1,1,1]}}],"output":0}});
        s.preflight(&graph).unwrap();
        assert!(s
            .preflight(&json!({"op":"physics_sim","parts":["not-created"],"steps":1}))
            .is_err());
        assert!(s.scene().parts.is_empty() && s.revision() == 0);
        transaction::execute(json!({"planHash":hash}), &mut s).unwrap();
        assert_eq!(s.revision(), 1);
        assert!(s.scene().part("parcel").is_some());
        assert!(s.scene().part("former").is_none());
    }
}
