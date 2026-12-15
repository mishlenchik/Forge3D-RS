use forge_core::{KernelDiagnostic, ShaderNodeGraph};
use serde_json::{json, Value};
fn recipe() -> Value {
    json!({
        "nodes":[
            {"type":"noise","scale":9,"octaves":4,"seed":2},
            {"type":"color_ramp","factor":{"node":0},"stops":[
                {"at":0,"linear_rgb":[0.12,0.18,0.5]},
                {"at":1,"linear_rgb":[1,0.93,0.75]}
            ]},
            {"type":"principled_bsdf","base_color":{"node":1},
                "roughness":{"node":0},"metallic":{"constant":0.1},
                "subsurface":{"weight":{"constant":0.12},"radius_m":[0.1,0.2,0.3]},
                "transmission":{"weight":{"constant":0.2},"ior":1.46}}
        ],"surface":2,
        "world":{"hdri_key":"studio","lighting_strength":1,"camera_backdrop":{"node":1}}
    })
}

fn diagnose(raw: &Value, code: &str, path: &str) -> KernelDiagnostic {
    let graph: ShaderNodeGraph = serde_json::from_value(raw.clone()).unwrap();
    let before = graph.clone();
    let issue = graph.validate_detailed().unwrap_err();
    assert_eq!(graph, before);
    assert_eq!(issue.to_string(), graph.validate().unwrap_err().0);
    assert_eq!((issue.code, issue.path.as_str()), (code, path));
    assert!(raw.pointer(path).is_some());
    assert!(!issue.hint.is_empty());
    issue
}

#[test]
fn unique_compatible_references_replay_using_absolute_command_pointers() {
    for (path, bad, code, want) in [
        ("/nodes/2/base_color/node", 0, "shader.socket_type", 1),
        ("/nodes/2/roughness/node", 1, "shader.socket_type", 0),
        ("/nodes/1/factor/node", 1, "shader.forward_reference", 0),
        ("/nodes/1/factor/node", 2, "shader.forward_reference", 0),
        ("/nodes/1/factor/node", 55, "shader.missing_node", 0),
        ("/surface", 0, "shader.socket_type", 2),
        ("/world/camera_backdrop/node", 2, "shader.socket_type", 1),
        ("/nodes/0/octaves", 19, "shader.parameter", 16),
    ] {
        let mut raw = recipe();
        *raw.pointer_mut(path).unwrap() = json!(bad);
        let error = diagnose(&raw, code, path)
            .under("/binding/graph")
            .under("/commands/0");
        let mut request =
            json!({"commands":[{"op":"assign_shader_graph","binding":{"graph":raw}}]});
        let full = format!("/commands/0/binding/graph{path}");
        assert_eq!(error.path, full);
        let wire = serde_json::to_value(error).unwrap();
        let edits = wire["suggested_values"].as_object().unwrap();
        assert_eq!(edits.len(), 1);
        assert_eq!(edits[&full], json!(want));
        for (k, v) in edits {
            *request.pointer_mut(k).unwrap() = v.clone();
        }
        let fixed = &request["commands"][0]["binding"]["graph"];
        let yaml = serde_yaml::to_string(fixed).unwrap();
        let restored: ShaderNodeGraph = serde_yaml::from_str(&yaml).unwrap();
        restored.validate_detailed().unwrap();
    }
}

#[test]
fn no_socket_repair_is_fabricated_when_ambiguous_or_only_available_later() {
    let mut raw = recipe();
    raw["nodes"][2]["base_color"] = json!({"node":0});
    let ramp = raw["nodes"][1].take();
    raw["nodes"][1] = json!({"type":"curvature_pointiness","gain":1});
    raw["nodes"].as_array_mut().unwrap().push(ramp.clone());
    let path = "/nodes/2/base_color/node";
    let issue = diagnose(&raw, "shader.socket_type", path);
    assert!(issue.suggested_values.is_none());
    raw["nodes"][2]["base_color"] = json!({"node":3});
    assert!(diagnose(&raw, "shader.forward_reference", path)
        .suggested_values
        .is_none());
    let mut raw = recipe();
    raw["nodes"].as_array_mut().unwrap().push(ramp);
    raw["world"]["camera_backdrop"] = json!({"node":0});
    let issue = diagnose(&raw, "shader.socket_type", "/world/camera_backdrop/node");
    assert!(issue.suggested_values.is_none());
    assert!(issue.hint.contains("[1, 3]"));
}

#[test]
fn parameter_paths_cover_nested_literals_and_disconnected_producers() {
    let mut raw = recipe();
    raw["world"]["camera_backdrop"] = json!({"constant":[0.1,0.2,0.3]});
    raw["nodes"].as_array_mut().unwrap().extend([
        json!({"type":"voronoi","scale":3,"jitter":0.5,"seed":1}),
        json!({"type":"brick","size_m":[0.5,0.25],"mortar_m":0.124}),
        json!({"type":"curvature_pointiness","gain":0.1}),
    ]);
    serde_json::from_value::<ShaderNodeGraph>(raw.clone())
        .unwrap()
        .validate()
        .unwrap();
    for (path, value) in [
        ("/nodes/0/scale", json!(0)),
        ("/nodes/1/stops/0/at", json!(-0.5)),
        ("/nodes/1/stops/1/linear_rgb/2", json!(1.1)),
        ("/nodes/2/metallic/constant", json!(1.1)),
        ("/nodes/2/subsurface/weight/constant", json!(-1)),
        ("/nodes/2/subsurface/radius_m/1", json!(101)),
        ("/nodes/2/transmission/weight/constant", json!(2)),
        ("/nodes/2/transmission/ior", json!(0.5)),
        ("/nodes/3/jitter", json!(1.1)),
        ("/nodes/4/size_m/0", json!(0)),
        ("/nodes/4/mortar_m", json!(0.125)),
        ("/nodes/5/gain", json!(-1)),
        ("/world/hdri_key", json!("private\nasset")),
        ("/world/lighting_strength", json!(1000001)),
        ("/world/camera_backdrop/constant/2", json!(-1)),
    ] {
        let mut broken = raw.clone();
        *broken.pointer_mut(path).unwrap() = value;
        let issue = diagnose(&broken, "shader.parameter", path);
        assert!(issue.suggested_values.is_none());
        assert!(!issue.to_string().contains("private"));
    }
    raw["nodes"][1]["stops"][1]["at"] = json!(0);
    diagnose(&raw, "shader.ramp_order", "/nodes/1/stops/1/at");
}

#[test]
fn graph_and_ramp_limits_are_reported_as_entry_counts() {
    let mut raw = recipe();
    let stop = raw["nodes"][1]["stops"][0].clone();
    raw["nodes"][1]["stops"] = Value::Array(vec![stop; 65]);
    let issue = diagnose(&raw, "shader.ramp_count", "/nodes/1/stops");
    assert_eq!((issue.requested, issue.limit), (Some(65), Some(64)));
    let node = raw["nodes"][0].clone();
    raw["nodes"] = Value::Array(vec![node; 257]);
    let issue = diagnose(&raw, "shader.node_count", "/nodes");
    assert_eq!((issue.requested, issue.limit), (Some(257), Some(256)));
}
