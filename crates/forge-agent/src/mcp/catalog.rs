//! Catalog entries use the very same tool definitions as full schema export.
//! Mini examples always start from an empty session and require no assets.
//! The last command is the selected operation, after any prerequisites.
use super::*;
use forge_core::McpToolsetProfile::{
    self as Profile, Compact, Core, Paint, RenderQa, RigAnim, Sculpt,
};

pub(super) const PROMPT: &str = "forge3d_recipe";
const PROFILES: [Profile; 6] = [Core, Sculpt, Paint, RigAnim, RenderQa, Compact];

/// Explicitly select a discovery profile or inspect one operation, never both.
/// Operation lookup reads only built-in definitions. It does not resolve
/// files, touch session state or run the example.
pub(super) fn selector_schema() -> Value {
    let mut shape = schema(
        json!({
            "profile":{"type":"string","enum":PROFILES},
            "op":enum_of(recipe::OPS),
            "include_schema":{"type":"boolean","default":false,
                "description":"Return the full standalone command schema as well as the example. Use with op only."}
        }),
        &[],
    );
    shape["oneOf"] = json!([{"required":["profile"]},{"required":["op"]}]);
    shape["dependentRequired"] = json!({"include_schema":["op"]});
    shape
}

pub(super) fn select(args: Value, session: &mut Session) -> DiagnosticResult<Value> {
    use crate::diagnostic::field;
    let usage = || {
        field("toolset.request","","select one profile or look up one operation",
        "Send only profile to switch. For a read-only command example pass op and optionally include_schema.")
    };
    let fields = args.as_object().ok_or_else(usage)?;
    let active = session.toolset_profile;
    if let Some(value) = fields.get("profile") {
        if fields.len() != 1 {
            return Err(usage());
        }
        let profile: Profile = serde_json::from_value(value.clone()).map_err(|_| {
            field(
                "toolset.profile",
                "/profile",
                "unknown toolset profile",
                "Choose compact, core, sculpt, paint, rig_anim or render_qa.",
            )
        })?;
        session.toolset_profile = profile;
        return Ok(
            json!({"profile":profile,"previous":active,"list_changed":active!=profile,"next":"tools/list"}),
        );
    }
    if !fields.contains_key("op")
        || fields
            .keys()
            .any(|key| !matches!(key.as_str(), "op" | "include_schema"))
    {
        return Err(usage());
    }
    let details = fields
        .get("include_schema")
        .map(|v| {
            v.as_bool().ok_or_else(|| {
                field(
                    "toolset.option",
                    "/include_schema",
                    "expected boolean",
                    "Pass true or omit include_schema.",
                )
            })
        })
        .transpose()?
        .unwrap_or_default();
    let op = fields["op"].as_str().ok_or_else(|| {
        field(
            "toolset.operation",
            "/op",
            "expected a recipe operation name",
            "Use the op enum in the load_toolset input schema.",
        )
    })?;
    let op = canonical(op).map_err(|e| {
        field(
            "toolset.operation",
            "/op",
            e.to_string(),
            "Use an exact recipe operation name, not an MCP-only tool.",
        )
    })?;
    let shape = if details {
        command_schema(op)?
    } else {
        recipe::definitions(ToolQuery::Catalog)
            .remove(op)
            .ok_or_else(|| err("missing operation definition"))?
    };
    let batch = commands(op)?;
    let mut output = entry(op, &shape);
    output["profile"] = json!(active);
    output["list_changed"] = false.into();
    output["read_only"] = true.into();
    output["units"] = "metres, +Y up, linear RGB; simulation vectors +Z up".into();
    output["example"] = json!({"commands":batch});
    output["usage"]=if batch.iter().any(|c|matches!(c["op"].as_str(),Some("checkpoint"|"rollback"))){
        "Fresh session only. Use the direct tools in order, omitting op. History controls cannot run inside a plan."
    }else{
        "For a fresh session: inspect_scene view:summary then plan_scene_edit with these commands, if_revision and review_only:true. Review QA; examples never run here."
    }.into();
    if details {
        output["schema"] = shape;
    }
    Ok(output)
}

fn profiles(op: &str) -> impl Iterator<Item = Profile> + '_ {
    PROFILES.into_iter().filter(move |&p| visible_tool(p, op))
}

/// Bounded deterministic suggestions: never interpolate uncontrolled text into
/// executable examples. Long tokens are not candidates for autocorrection.
pub(crate) fn closest<'a>(
    input: &str,
    names: impl IntoIterator<Item = &'a str>,
) -> Option<&'a str> {
    if input.is_empty() || input.len() > 64 || !input.is_ascii() {
        return None;
    }
    let input = input.to_ascii_lowercase().replace('-', "_");
    let score = |candidate: &str| {
        let mut row = [0usize; 65];
        for (i, slot) in row.iter_mut().enumerate().take(input.len() + 1) {
            *slot = i;
        }
        // A common one-keystroke error is an adjacent swap ("szie").
        // Keep the prior two rows of restricted Damerau distance on stack.
        let mut previous = row;
        for (i, a) in candidate.bytes().enumerate() {
            let saved = row;
            let mut diagonal = row[0];
            row[0] = i + 1;
            for (j, b) in input.bytes().enumerate() {
                let next = row[j + 1];
                row[j + 1] =
                    (diagonal + usize::from(!a.eq_ignore_ascii_case(&b))).min(next.min(row[j]) + 1);
                if i > 0
                    && j > 0
                    && a.eq_ignore_ascii_case(&input.as_bytes()[j - 1])
                    && candidate.as_bytes()[i - 1].eq_ignore_ascii_case(&b)
                {
                    row[j + 1] = row[j + 1].min(previous[j - 1] + 1);
                }
                diagonal = next;
            }
            previous = saved;
        }
        row[input.len()]
    };
    names
        .into_iter()
        .filter(|name| name.len() <= 64 && name.is_ascii())
        .map(|name| (score(name), name))
        .min()
        .filter(|(distance, _)| *distance <= (input.len() / 3).clamp(1, 3))
        .map(|(_, name)| name)
}

fn canonical(op: &str) -> Result<&'static str> {
    if op == "attach_to" {
        return Ok("attach_part");
    }
    recipe::OPS
        .iter()
        .copied()
        .find(|&name| name == op)
        .ok_or_else(|| {
            let suggestion = closest(op, recipe::OPS.iter().copied())
                .map(|name| format!("; did you mean {name:?}?"))
                .unwrap_or_default();
            err(format!(
                "unknown recipe operation {:?}{suggestion}; run forge3d schema --list",
                op.chars().take(80).collect::<String>()
            ))
        })
}

fn entry(op: &str, shape: &Value) -> Value {
    let required: Vec<_> = shape["required"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|name| *name != "op")
        .collect();
    json!({"op":op, "description":shape["description"],"required":required,
        "profiles":profiles(op).collect::<Vec<_>>()})
}

/// Short list of recipe commands (not the larger family of MCP-only tools).
pub fn command_catalog() -> Value {
    let defs = recipe::definitions(ToolQuery::Catalog);
    let entries: Vec<_> = recipe::OPS.iter().map(|op| entry(op, &defs[*op])).collect();
    json!({"commands":entries,"units":"metres, +Y up, linear RGB; simulation vectors +Z up",
        "usage":"Select an op with forge3d schema --op NAME [--format yaml-example|mcp-example] or prompts/get forge3d_recipe with arguments.op. Examples include prerequisites; use a fresh session."})
}

/// Standalone JSON Schema for exactly one command. Its example is the command
/// itself, not the enclosing recipe; request YAML for a complete scene.
pub fn command_schema(op: &str) -> Result<Value> {
    let op = canonical(op)?;
    let mut shape = recipe::definitions(ToolQuery::Single(op))
        .remove(op)
        .ok_or_else(|| err("missing operation schema"))?;
    shape["$schema"] = text(recipe::SCHEMA_URI);
    shape["title"] = text(&format!("Forge3D-RS: {op}"));
    shape["examples"] = json!([commands(op)?
        .pop()
        .ok_or_else(|| err("missing example command"))?]);
    Ok(shape)
}

fn commands(op: &str) -> Result<Vec<Value>> {
    let op = canonical(op)?;
    let base = || {
        json!({"op":"create_part","id":"base","primitive":{"type":"box","size":[1,1,1]},
        "transform":{"translation":[0,0.5,0]}})
    };
    let cap = || {
        json!({"op":"create_part","id":"cap","parent":"base","primitive":{"type":"box","size":[0.6,0.2,0.6]},
        "transform":{"translation":[0,0.6,0]}})
    };
    let sphere = || {
        json!({"op":"create_part","id":"orb","primitive":{"type":"icosphere","radius":0.5,"subdivisions":2},
        "transform":{"translation":[0,0.5,0]}})
    };
    let bevel =
        || json!({"op":"add_modifier","id":"base","modifier":{"type":"bevel","width":0.04}});
    let layer = || json!({"op":"manage_sculpt_layer","part":"orb","name":"detail","operation":{"type":"create"}});
    let checkpoint = || json!({"op":"checkpoint","name":"plain"});
    let material = || json!({"op":"set_material","id":"base","material":"warm_brass"});
    // Reuse complex scene contracts from the validated street vignette.
    let dusk = |name: &str| -> Result<Value> {
        let scene: Value = serde_yaml::from_str(YAML_EXAMPLE).map_err(|e| err(e.to_string()))?;
        scene["commands"]
            .as_array()
            .into_iter()
            .flatten()
            .find(|cmd| cmd["op"] == name)
            .cloned()
            .ok_or_else(|| err(format!("missing reference command for {name}")))
    };
    Ok(match op {
        "create_part" => vec![base()],
        "geo_node_graph" => vec![dusk(op)?],
        "physics_sim" => vec![dusk("geo_node_graph")?, dusk(op)?],
        "transform_part" => vec![
            base(),
            json!({"op":op,"id":"base","transform":{"translation":[0,0.5,0],"rotation_deg":[0,35,0]}}),
        ],
        "add_modifier" => vec![base(), bevel()],
        "remove_modifier" => vec![base(), bevel(), json!({"op":op,"id":"base","index":0})],
        "move_modifier" => vec![
            base(),
            bevel(),
            json!({"op":"add_modifier","id":"base","modifier":{"type":"weighted_normals"}}),
            json!({"op":op,"id":"base","from":1,"to":0}),
        ],
        "offset_face_uv" => vec![
            base(),
            json!({"op":"apply_modifier","id":"base","modifier":{"type":"unwrap","mode":"box"}}),
            json!({"op":op,"id":"base","face":0,"offset":[0.01,0]}),
        ],
        "set_socket" => vec![
            base(),
            json!({"op":op,"id":"base","name":"hinge","socket":{"position":[0,0.5,0],"normal":[0,1,0]}}),
        ],
        "attach_part" => vec![
            base(),
            cap(),
            json!({"op":op,"parent":"base","child":"cap","parent_socket":"top","child_socket":"bottom"}),
        ],
        "boolean_op" => vec![
            base(),
            json!({"op":"create_part","id":"cut","primitive":{"type":"box","size":[0.4,1.4,0.4]},
            "transform":{"translation":[0,0.5,0]}}),
            json!({"op":op,"left":"base","right":"cut","operation":"difference"}),
        ],
        "set_material" => vec![base(), material()],
        "apply_modifier"
        | "set_environment"
        | "add_light"
        | "set_camera"
        | "apply_decal"
        | "assign_shader_graph" => vec![dusk("create_part")?, dusk(op)?],
        "sculpt_stroke" => vec![
            sphere(),
            layer(),
            json!({"op":op,"part":"orb","layer":"detail",
            "path":{"type":"polyline","points":[[-0.1,0.5,0.49],[0.1,0.5,0.49]]},"brush":{"kind":"inflate","radius":0.18,"strength":0.08}}),
        ],
        "sculpt_stamp" => vec![
            sphere(),
            layer(),
            json!({"op":op,"part":"orb","layer":"detail","point":[0,0.5,0.5],
            "brush":{"kind":"inflate","radius":0.2,"strength":0.1}}),
        ],
        "remesh_isotropic" => vec![sphere(), json!({"op":op,"part":"orb","edge_length":0.12})],
        "manage_sculpt_layer" => vec![sphere(), layer()],
        "manage_mask_region" => vec![
            sphere(),
            json!({"op":op,"part":"orb","name":"crown","space":"local",
            "operation":{"type":"define_bounds","min":[-1,0.25,-1],"max":[1,1,1]}}),
        ],
        "pose_joint" => vec![
            base(),
            cap(),
            json!({"op":op,"id":"turntable","definition":{"id":"turntable","kind":"revolute",
            "parent":"base","child":"cap","parent_socket":"top","child_socket":"bottom","axis":[0,1,0],"min_degrees":-90,"max_degrees":90},
            "angles_degrees":[30,0,0]}),
        ],
        "checkpoint" => vec![base(), checkpoint()],
        "rollback" => vec![
            base(),
            checkpoint(),
            material(),
            json!({"op":op,"name":"plain"}),
        ],
        _ => return Err(err("missing operation example")),
    })
}

fn example(op: &str) -> Result<Value> {
    Ok(json!({"name":format!("Example: {}", canonical(op)?),"commands":commands(op)?}))
}

pub fn command_yaml(op: &str) -> Result<String> {
    let scene = example(op)?;
    // JSON flow values are valid YAML 1.2. Keep vector fields on a line.
    let mut lines = format!("name: {}\ncommands:\n", scene["name"]);
    for command in scene["commands"].as_array().into_iter().flatten() {
        let fields = command
            .as_object()
            .ok_or_else(|| err("invalid example command"))?;
        let name = command["op"]
            .as_str()
            .ok_or_else(|| err("missing example op"))?;
        lines.push_str(&format!("  - op: {name}\n"));
        for (key, value) in fields {
            if key != "op" {
                lines.push_str(&format!("    {key}: {value}\n"));
            }
        }
    }
    Ok(lines)
}

/// Fully executable on an empty session. No rendering, exporting, file access
/// or duplicate enumeration of large tool schemas in these focused examples.
pub fn command_requests(op: &str) -> Result<Vec<Value>> {
    let mut requests = recipe::handshake();
    let mut profile = Core;
    let call = |lines: &mut Vec<Value>, name: &str, arguments: Value| {
        lines.push(json!({"jsonrpc":"2.0","id":lines.len(),"method":"tools/call","params":{"name":name,"arguments":arguments}}));
    };
    for mut cmd in commands(op)? {
        let name = cmd
            .as_object_mut()
            .and_then(|m| m.remove("op"))
            .ok_or_else(|| err("missing op"))?;
        let name = name.as_str().ok_or_else(|| err("invalid op"))?;
        if !visible_tool(profile, name) {
            profile = profiles(name)
                .next()
                .ok_or_else(|| err("no MCP profile for command"))?;
            call(&mut requests, "load_toolset", json!({"profile":profile}));
        }
        call(&mut requests, name, cmd);
    }
    call(&mut requests, "inspect_scene", json!({}));
    Ok(requests)
}

pub(super) fn prompt(args: Option<&Value>) -> Result<Value> {
    #[derive(serde::Deserialize, Default)]
    #[serde(deny_unknown_fields)]
    struct Request {
        op: Option<String>,
    }
    let request: Request = args
        .map(|v| serde_json::from_value(v.clone()))
        .transpose()
        .map_err(|e| err(format!("invalid recipe prompt arguments: {e}")))?
        .unwrap_or_default();
    let content = if let Some(op) = request.op {
        let op = canonical(&op)?;
        let shape = command_schema(op)?;
        let mut detail = entry(op, &shape);
        let mut arguments = shape["examples"][0].clone();
        if let Some(object) = arguments.as_object_mut() {
            object.remove("op");
        }
        detail["example_recipe"] = example(op)?;
        detail["mcp_call_after_prerequisites"] = json!({"name":op,"arguments":arguments});
        detail["usage"] = text("Example only. Use a fresh session or adapt identifiers before editing. For exact fields: forge3d schema --op NAME.");
        detail
    } else {
        command_catalog()
    };
    Ok(
        json!({"description":"Forge3D recipe reference and standalone examples","messages":[
        {"role":"user","content":{"type":"text","text":content.to_string()}}]}),
    )
}
