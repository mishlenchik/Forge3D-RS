//! Direct primitive calls and graph producers must not disagree.
use forge_geom::{primitive, GeoNodeGraph, MeshEstimate, Primitive};
use serde_json::{json, Value};

fn one(spec: &Value) -> (Primitive, GeoNodeGraph) {
    let direct = serde_json::from_value(spec.clone()).unwrap();
    let graph =
        serde_json::from_value(json!({"nodes":[{"type":"primitive","primitive":spec}],"output":0}))
            .unwrap();
    (direct, graph)
}

fn verify(spec: Value) -> MeshEstimate {
    let (shape, graph) = one(&spec);
    let estimate = shape.preflight_detailed().unwrap();
    assert_eq!(estimate, graph.preflight_detailed().unwrap().output);
    let out = shape.evaluate_detailed().unwrap();
    assert_eq!(out, graph.evaluate_detailed().unwrap());
    assert_eq!(out, primitive(&shape).unwrap());
    let corners = out.faces.iter().map(Vec::len).sum::<usize>();
    for (range, n) in [
        (estimate.vertices, out.positions.len()),
        (estimate.faces, out.faces.len()),
        (estimate.corners, corners),
        (estimate.triangles, out.triangle_count()),
    ] {
        assert!((range.min..=range.max).contains(&(n as u64)), "{spec}");
    }
    estimate
}

#[test]
fn every_standalone_primitive_uses_the_graph_bounds_and_builds_the_same_mesh() {
    for spec in [
        json!({"type":"box","size":[1,2,3]}),
        json!({"type":"uv_sphere","radius":1,"rings":6,"segments":8}),
        json!({"type":"icosphere","radius":1,"subdivisions":1}),
        json!({"type":"cylinder","radius":0.5,"height":2,"segments":12}),
        json!({"type":"cone","radius":1,"height":2,"segments":12}),
        json!({"type":"torus","major_radius":1,"minor_radius":0.125,"segments":12,"sides":6}),
        json!({"type":"lathe","profile":[[1,0],[1,0.5],[0,1]],"segments":12}),
        json!({"type":"lathe_open","profile":[[1,0],[1,1]],"segments":12}),
        json!({"type":"sweep","profile":[[0,0],[1,0],[0,1]],"path":[[0,0,0],[0,1,0]]}),
        json!({"type":"loft","profiles":[[[0,0,0],[1,0,0],[0,0,1]],[[0,1,0],[1,1,0],[0,1,1]]]}),
    ] {
        let e = verify(spec);
        assert_eq!(e.triangles.min, e.triangles.max);
    }
}

#[test]
fn invalid_fields_target_the_same_input_in_a_graph_and_a_single_command() {
    for (spec, code, path) in [
        (
            json!({"type":"box","size":[1,0,2]}),
            "primitive.invalid",
            "/size/1",
        ),
        (
            json!({"type":"cylinder","radius":-1,"height":1}),
            "primitive.invalid",
            "/radius",
        ),
        (
            json!({"type":"cone","radius":1,"height":0}),
            "primitive.invalid",
            "/height",
        ),
        (
            json!({"type":"torus","major_radius":1,"minor_radius":-1}),
            "primitive.invalid",
            "/minor_radius",
        ),
        (
            json!({"type":"lathe_open","profile":[[1,0],[0,1]]}),
            "primitive.invalid",
            "/profile/1/0",
        ),
        (
            json!({"type":"sweep","profile":[[0,0],[1,0],[0,1]],"path":[[0,0,0],[0,0,0]]}),
            "primitive.invalid",
            "/path/1",
        ),
        (
            json!({"type":"sweep","profile":[[0,0],[1,0],[0,1],[0,0]],"path":[[0,0,0],[0,2,0]]}),
            "primitive.profile_duplicate",
            "/profile/3",
        ),
        (
            json!({"type":"sweep","profile":[[0,0],[2,2],[2,0],[0,2]],"path":[[0,0,0],[0,2,0]]}),
            "primitive.profile_intersection",
            "/profile/3",
        ),
    ] {
        let (shape, graph) = one(&spec);
        let issue = shape.preflight_detailed().unwrap_err();
        assert_eq!(issue, shape.evaluate_detailed().unwrap_err());
        assert_eq!((issue.code, issue.path.as_str()), (code, path));
        assert!(spec.pointer(path).is_some());
        let root = issue.under("/primitive").under("/nodes/0");
        let nested = graph.evaluate_detailed().unwrap_err();
        assert_eq!(nested.path, root.path);
        assert_eq!(nested.hint, root.hint);
        assert!(nested.code.starts_with("graph."));
        assert!(!root.message.contains("node 0"));
    }
}

#[test]
fn discrete_repairs_are_scoped_and_replay_without_silently_changing_the_source() {
    for (spec, key, expected) in [
        (
            json!({"type":"uv_sphere","radius":1,"segments":1024,"rings":1024}),
            "rings",
            487,
        ),
        (
            json!({"type":"torus","major_radius":1,"minor_radius":0.2,"segments":1024,"sides":1024}),
            "sides",
            488,
        ),
        (
            json!({"type":"cylinder","radius":1,"height":2,"segments":2}),
            "segments",
            3,
        ),
        (
            json!({"type":"icosphere","radius":1,"subdivisions":8}),
            "subdivisions",
            7,
        ),
    ] {
        let (shape, graph) = one(&spec);
        let original = shape.clone();
        let direct = shape.preflight_detailed().unwrap_err();
        let nested = graph.preflight_detailed().unwrap_err();
        assert_eq!(
            direct.clone().under("/nodes/0/primitive").suggested_values,
            nested.suggested_values
        );
        let edit = direct.under("/primitive").under("/commands/0");
        let path = format!("/commands/0/primitive/{key}");
        let plan = serde_json::to_value(&edit).unwrap();
        assert_eq!(edit.path, path);
        assert_eq!(plan["suggested_values"][&path], expected);
        let mut request = json!({"commands":[{"primitive":spec}]});
        *request.pointer_mut(&path).unwrap() = plan["suggested_values"][&path].clone();
        let fixed = &request["commands"][0]["primitive"];
        let (replay, dag) = one(fixed);
        assert_eq!(
            replay.preflight_detailed().unwrap(),
            dag.preflight_detailed().unwrap().output
        );
        if key == "segments" {
            verify(fixed.clone());
        }
        assert_eq!(shape, original);
    }
}

#[test]
fn a_dynamic_path_failure_does_not_blame_the_profile() {
    let (shape, _) = one(&json!({"type":"sweep","profile":[[0,0],[1,0],[0,1]],
        "path":[[0,0,0],[0,1,0],[0,0,0]]}));
    shape.preflight_detailed().unwrap();
    let issue = shape.evaluate_detailed().unwrap_err();
    assert_eq!(
        (issue.code, issue.path.as_str()),
        ("primitive.sweep", "/path")
    );
    assert!(issue.hint.contains("reversal"));
}
