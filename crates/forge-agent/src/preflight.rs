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
    hint: &str,
) -> KernelDiagnostic {
    KernelDiagnostic::new(code, path, message, hint)
}

fn body_path(mut e: KernelDiagnostic, parts: bool) -> KernelDiagnostic {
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

impl Session {
    /// Check one procedural edit. Returned counts are bounds in named units,
    /// never promises of elapsed time, memory use, or valid geometric output.
    pub fn preflight(&self, raw: &Value) -> Checked<Value> {
        let op = raw.get("op").and_then(Value::as_str).unwrap_or("");
        if !matches!(op, "geo_node_graph" | "physics_sim") {
            return Err(problem(
                "preflight.unsupported_operation",
                "/op",
                "preflight requires one geo_node_graph or physics_sim command",
                "Use forge3d schema --op geo_node_graph --format yaml-example to see a request.",
            ));
        }
        let command = Command::deserialize(raw).map_err(|e| {
            problem(
                "command.invalid",
                "",
                format!("invalid {op}: {e}"),
                "Check the operation fields with forge3d schema --op NAME.",
            )
        })?;
        let (estimate, scope) = match command {
            Command::GeoNodeGraph {
                id,
                parent,
                graph,
                transform,
                material,
                ..
            } => {
                valid_id(&id).map_err(|e| {
                    problem(
                        "part.invalid_id",
                        "/id",
                        e.to_string(),
                        "Use a unique part identifier.",
                    )
                })?;
                if self.scene.part(&id).is_some() {
                    return Err(problem(
                        "part.duplicate",
                        "/id",
                        "the output part already exists",
                        "Choose a new id; inspect_scene lists existing part names.",
                    ));
                }
                if let Some(parent) = parent {
                    self.scene.world_matrix(&parent).map_err(|e| {
                        problem(
                            "part.parent",
                            "/parent",
                            e.to_string(),
                            "Create the parent first, or omit parent for a root part.",
                        )
                    })?;
                }
                checked_transform(transform).map_err(|e| {
                    problem(
                        "part.transform",
                        "/transform",
                        e.to_string(),
                        "Use one rotation representation and finite, nonzero scale.",
                    )
                })?;
                if let Some(value) = material {
                    value.resolve().map_err(|e| {
                        problem(
                            "part.material",
                            "/material",
                            e.to_string(),
                            "Use a known preset or provide explicit PBR fields.",
                        )
                    })?;
                }
                let estimate = graph.preflight_detailed().map_err(|e| e.under("/graph"))?;
                (json!(estimate),"One work unit is a produced vertex or polygon corner. Deferred nodes, placement and final topology require evaluation.")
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
                (json!(estimate),"Lower bound before dynamic contacts. No substeps executed; max_steps_before_contacts is optimistic.")
            }
            _ => {
                return Err(problem(
                    "preflight.unsupported_operation",
                    "/op",
                    "unsupported operation",
                    "Use geo_node_graph or physics_sim.",
                ))
            }
        };
        Ok(
            json!({"op":op,"revision":self.revision(),"read_only":true,"estimate":estimate,"scope":scope}),
        )
    }
}

/// Command file for 'validate --preflight': either the command object itself
/// or a single-command recipe, as printed by 'schema --op'. Never replay a
/// batch implicitly: callers must opt into a separate, existing base scene.
pub fn read_preflight(path: &Path, base: Option<&Path>) -> Checked<Value> {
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
        (&value, "")
    };
    let session = if let Some(path) = base {
        read_document(path)
            .and_then(Session::from_document)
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
