//! Shared geometry and simulation schemas; used verbatim by MCP and
//! forge3d schema. Keep topology checks in the bounded Rust evaluators.
use super::*;

fn list(item: Value, min: u32, max: u32) -> Value {
    object([
        ("type", text("array")),
        ("items", item),
        ("minItems", min.into()),
        ("maxItems", max.into()),
    ])
}
fn flag() -> Value {
    object([("type", text("boolean"))])
}
fn positive() -> Value {
    json!({"type":"number","exclusiveMinimum":0})
}
fn seed() -> Value {
    integer_range(0, u32::MAX)
}
fn index() -> Value {
    integer_range(0, 255)
}
fn pair(value: Value) -> Value {
    list(value, 2, 2)
}
fn node_schema() -> Value {
    one_of(vec![
        tagged(
            "primitive",
            &[("primitive", primitive_schema())],
            &["primitive"],
        ),
        tagged(
            "transform",
            &[("input", index()), ("transform", recipe::transform())],
            &["input", "transform"],
        ),
        tagged(
            "modifier",
            &[("input", index()), ("modifier", modifier_schema())],
            &["input", "modifier"],
        ),
        tagged(
            "boolean",
            &[
                ("left", index()),
                ("right", index()),
                (
                    "op",
                    enum_of(&["union", "difference", "intersect", "intersection"]),
                ),
            ],
            &["left", "right", "op"],
        ),
        tagged("join", &[("inputs", list(index(), 1, 256))], &["inputs"]),
        tagged(
            "spline_sweep",
            &[
                ("profile", list(vecn(2), 3, 256)),
                ("path", list(vecn(3), 2, u32::MAX)),
                ("subdivisions", integer_range(1, 128)),
            ],
            &["profile", "path", "subdivisions"],
        ),
        tagged(
            "loft",
            &[("profiles", list(list(vecn(3), 3, u32::MAX), 2, u32::MAX))],
            &["profiles"],
        ),
        tagged(
            "recursive",
            &[
                ("input", index()),
                ("branches", list(recipe::transform(), 1, 32)),
                ("depth", integer_range(0, 24)),
                ("include_intermediate", flag()),
            ],
            &["input", "branches", "depth"],
        ),
        tagged(
            "city",
            &[
                ("input", index()),
                ("grid", pair(integer_range(1, 100_000))),
                ("spacing", pair(positive())),
                ("floors", pair(integer_range(1, 4096))),
                ("seed", seed()),
            ],
            &["input", "grid", "spacing", "floors"],
        ),
        tagged(
            "terrain",
            &[
                ("size", pair(positive())),
                ("cells", pair(integer_range(1, 512))),
                ("amplitude", json!({"type":"number","minimum":0})),
                ("frequency", positive()),
                ("octaves", integer_range(1, 12)),
                ("seed", seed()),
            ],
            &["size", "cells", "amplitude", "frequency"],
        ),
        tagged(
            "scatter",
            &[
                ("surface", index()),
                ("instance", index()),
                ("count", integer_range(1, 100_000)),
                ("min_distance", positive()),
                ("slope_deg", pair(scalar_limits(0., 180.))),
                ("curvature_deg", pair(scalar_limits(0., 180.))),
                ("align_to_normal", flag()),
                ("seed", seed()),
            ],
            &["surface", "instance", "count", "min_distance"],
        ),
    ])
}

pub(super) const GEOMETRY_KEYS: &[&str] = &["id", "graph"];
pub(super) const SIMULATION_KEYS: &[&str] = &["steps"];

pub(super) fn geometry() -> Value {
    let mut graph = schema(
        object([("nodes", list(node_schema(), 1, 256)), ("output", index())]),
        &["nodes", "output"],
    );
    graph["description"]=text("Zero-based references must point to earlier nodes. City and terrain use XZ, heights use +Y. Join concatenates shells; boolean merges solids. Scatter emits copies only. Angles are ordered degree intervals, dimensions are metres. A seed makes repeated layouts reproducible.");
    schema(
        object([
            ("id", string()),
            ("label", string()),
            ("parent", string()),
            (
                "contact_role",
                enum_of(&["structural", "parent_child", "surface_attached", "decal"]),
            ),
            ("surface_attached", flag()),
            ("graph", graph),
            ("transform", recipe::transform()),
            ("material", recipe::material()),
            ("placement", placement_schema()),
        ]),
        GEOMETRY_KEYS,
    )
}

fn velocity() -> Value {
    let mut vector = list(scalar_limits(-1e4, 1e4), 3, 3);
    vector["description"] =
        text("Authored Z-up simulation vector (X, -world Z, world Y), SI units.");
    vector
}

fn config() -> Value {
    let springs = schema(
        object([
            ("mass_kg", scalar_limits(1e-6, 1e5)),
            ("stiffness_n_m", scalar_limits(1e-6, 1e7)),
            ("damping_ns_m", scalar_limits(0., 1e5)),
            ("bend_stiffness_n_m", scalar_limits(0., 1e7)),
            ("thickness_m", scalar_limits(0., 10.)),
        ]),
        &[],
    );
    let contact = schema(
        object([
            ("floor_z_m", scalar_limits(0., 1e6)),
            ("friction", scalar_limits(0., 1.)),
            ("restitution", scalar_limits(0., 1.)),
            ("use_mesh_proxy", flag()),
        ]),
        &[],
    );
    let mut config = schema(
        object([
            ("timestep_s", scalar_limits(1e-6, 0.1)),
            ("substeps", integer_range(1, 64)),
            ("iterations", integer_range(1, 64)),
            ("gravity_m_s2", velocity()),
            ("spring", springs),
            ("contact", contact),
        ]),
        &[],
    );
    config["default"] = json!(forge_core::PhysicsSimConfig::default());
    config
}

fn binding() -> Value {
    // Serde accepts both omission and an explicit null. A solver repair
    // can reset a handle by pointer without replacing either keyframe.
    let handle = || one_of(vec![vecn(2), json!({"type":"null"})]);
    let key = schema(
        object([
            ("time_s", number()),
            ("value", number()),
            ("interpolation", enum_of(&["stepped", "bezier"])),
            ("in_handle", handle()),
            ("out_handle", handle()),
        ]),
        &["time_s", "value"],
    );
    let modifier = one_of(vec![
        tagged(
            "cycles",
            &[("before", flag()), ("after", flag())],
            &["before", "after"],
        ),
        tagged(
            "noise",
            &[
                ("amplitude", json!({"type":"number","minimum":0})),
                ("frequency_hz", positive()),
                ("seed", integer()),
            ],
            &["amplitude", "frequency_hz", "seed"],
        ),
    ]);
    let curve = schema(
        object([
            ("keys", list(key, 1, 4096)),
            ("modifiers", list(modifier, 0, 64)),
        ]),
        &["keys"],
    );
    let channel = schema(
        object([
            ("type", enum_of(&["translation", "rotation"])),
            ("axis", axis_schema()),
        ]),
        &["type", "axis"],
    );
    let mut binding = schema(
        object([("target", string()), ("channel", channel), ("curve", curve)]),
        &["target", "channel", "curve"],
    );
    binding["description"]=text("Drive a rigid body or deformable pins. Channels: world Y-up translation in metres or XYZ rotations in radians. Use increasing key times. Bezier handles are absolute [seconds,value] pairs; keep their times ordered within the segment. Omit or use null to reset a handle.");
    binding
}

pub(super) fn simulation() -> Value {
    let mut parts = list(string(), 1, 64);
    parts["uniqueItems"] = true.into();
    let mut pins = list(integer_range(0, u32::MAX), 0, 65_536);
    pins["uniqueItems"] = true.into();
    let mut body = schema(
        object([
            ("part", string()),
            ("kind", enum_of(&["rigid", "cloth", "soft_body"])),
            ("mass_kg", scalar_limits(1e-6, 1e5)),
            ("velocity_m_s", velocity()),
            ("pinned_vertices", pins),
        ]),
        &["part"],
    );
    body["description"]=text("One distinct scene part. Defaults to a 1 kg rigid convex solid at rest. Pins are zero-based mesh vertices for cloth and soft bodies only.");
    let mut s = schema(
        object([
            ("parts", parts),
            ("bodies", list(body, 1, 64)),
            ("steps", integer_range(1, 4096)),
            ("config", config()),
            ("collider", string()),
            ("bindings", list(binding(), 0, 384)),
        ]),
        SIMULATION_KEYS,
    );
    s["oneOf"] = json!([{"required":["parts"]},{"required":["bodies"]}]);
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    fn graph() -> Value {
        json!({"id":"parcel","graph":{"nodes":[
            {"type":"primitive","primitive":{"type":"box","size":[0.6,0.4,0.5]}},
            {"type":"transform","input":0,"transform":{"rotation_deg":[0,28,0]}}],"output":1},
            "transform":{"translation":[0,1.1,0]}})
    }

    #[test]
    fn graph_and_physics_profiles_share_the_executable_recipe_vocabulary() {
        let recipe = recipe_schema();
        let find = |profile, op: &str| {
            schemas(profile)
                .as_array()
                .unwrap()
                .iter()
                .find(|t| t["name"] == op)
                .map(|t| t["inputSchema"].clone())
        };
        for op in ["geo_node_graph", "physics_sim"] {
            let tool = find(McpToolsetProfile::Core, op).unwrap();
            for (field, shape) in tool["properties"].as_object().unwrap() {
                assert_eq!(*shape, recipe["$defs"][op]["properties"][field]);
            }
            assert!(find(McpToolsetProfile::Paint, op).is_none());
        }
        assert!(find(McpToolsetProfile::RigAnim, "physics_sim").is_some());
        let nodes = &recipe["$defs"]["geo_node_graph"]["properties"]["graph"]["properties"]
            ["nodes"]["items"]["oneOf"];
        assert_eq!(nodes.as_array().unwrap().len(), 11);
        for ty in [
            "primitive",
            "transform",
            "modifier",
            "boolean",
            "join",
            "spline_sweep",
            "loft",
            "recursive",
            "city",
            "terrain",
            "scatter",
        ] {
            assert!(nodes
                .as_array()
                .unwrap()
                .iter()
                .any(|n| n["properties"]["type"]["const"] == ty));
        }
    }

    #[test]
    fn simulation_reports_belong_to_their_edit_and_errors_are_atomic() {
        let mut session = Session::new("Atomic physics");
        let root = std::env::current_dir().unwrap();
        run_tool("geo_node_graph", graph(), &mut session, &root).unwrap();
        let before = session.scene().clone();
        for edit in [
            json!({"parts":["parcel"],"bodies":[],"steps":1}),
            json!({"steps":1}),
            json!({"parts":["parcel"],"steps":1,"config":{"contact":{"unknown":0}}}),
            json!({"bodies":[{"part":"parcel","kind":"cloth","pinned_vertices":[999]}],"steps":1}),
            json!({"parts":["parcel","missing"],"steps":2}),
            json!({"parts":["parcel"],"steps":5,"bindings":[{"target":"parcel","channel":{"type":"scale","axis":"y"},"curve":{"keys":[{"time_s":0,"value":1}]}}]}),
        ] {
            assert!(run_tool("physics_sim", edit, &mut session, &root).is_err());
            assert_eq!(session.scene(), &before);
            assert_eq!(session.revision(), 1);
        }
        let mut invalid = graph();
        invalid["id"] = "other".into();
        invalid["graph"]["nodes"][1]["input"] = 1.into();
        assert!(run_tool("geo_node_graph", invalid, &mut session, &root).is_err());
        assert_eq!(session.revision(), 1);
        run_tool("checkpoint", json!({"name":"air"}), &mut session, &root).unwrap();
        let edit = json!({"steps":60,"parts":["parcel"],"config":{"contact":{"restitution":0}}});
        let report = run_tool("physics_sim", edit, &mut session, &root).unwrap();
        assert_eq!(report["simulation"]["steps"], 60);
        assert_eq!(report["simulation"]["bodies"][0]["part"], "parcel");
        assert!(report["simulation"]["floor_contacts"].as_u64().unwrap() > 0);
        assert!((session.scene().parts[0].transform.translation.y - 0.2).abs() < 0.003);
        let rollback = run_tool("rollback", json!({"name":"air"}), &mut session, &root).unwrap();
        assert!(rollback.get("simulation").is_none());
        assert_eq!(session.scene(), &before);
    }

    #[test]
    fn kinematic_bezier_binding_uses_engine_y_and_transaction_only_commits_once() {
        let mut s = Session::new("Bound motion");
        let mut create = graph();
        create["op"] = "geo_node_graph".into();
        let motion = json!({"op":"physics_sim","bodies":[{"part":"parcel","mass_kg":2}],
            "steps":60,"bindings":[{"target":"parcel","channel":{"type":"translation","axis":"y"},
                "curve":{"keys":[{"time_s":0,"value":0,"interpolation":"bezier"},{"time_s":1,"value":0.5}]}}]});
        let preview =
            crate::transaction::execute(json!({"commands":[create,motion]}), &mut s).unwrap();
        assert_eq!(s.revision(), 0);
        assert!(s.scene().parts.is_empty());
        let commit = json!({"planHash":preview["planHash"]});
        crate::transaction::execute(commit.clone(), &mut s).unwrap();
        assert!((s.scene().parts[0].transform.translation.y - 1.6).abs() < 1e-5);
        // One publication, two edit deltas (part creation and simulation).
        assert_eq!(s.revision(), 2);
        assert_eq!(s.changes_since(0).len(), 2);
        assert!(crate::transaction::execute(commit, &mut s).is_err());
        assert_eq!(s.revision(), 2);
    }
}
