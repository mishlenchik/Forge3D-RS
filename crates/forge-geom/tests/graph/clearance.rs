use forge_core::{Mesh, SuggestedMetres, Vec3};
use forge_geom::{apply_modifier, is_watertight, primitive, GeoNodeGraph, Modifier, Primitive};
use serde_json::{json, Value};

fn block(size: Vec3) -> Mesh {
    primitive(&Primitive::Box { size }).unwrap()
}
fn apply_edit(input: &Mesh, spec: Value, field: &str) -> f32 {
    let op: Modifier = serde_json::from_value(spec.clone()).unwrap();
    let saved = input.clone();
    let issue = op.preflight_detailed(input).unwrap_err();
    assert_eq!(issue, op.evaluate_detailed(input).unwrap_err());
    assert_eq!(issue.code, "modifier.clearance");
    assert!(issue.message.contains("face") && issue.message.contains("edge"));
    let d = issue.under("/modifier").under("/commands/0");
    let path = format!("/commands/0/modifier/{field}");
    assert_eq!(d.path, path);
    let mut raw = json!({"commands":[{"modifier":spec}]});
    let wire = serde_json::to_value(d).unwrap();
    let replacement = &wire["suggested_values"][&path];
    assert!(replacement.is_number(), "{wire}");
    *raw.pointer_mut(&path).unwrap() = replacement.clone();
    let new: Modifier = serde_json::from_value(raw["commands"][0]["modifier"].clone()).unwrap();
    let size = new.preflight_detailed(input).unwrap();
    let out = new.evaluate_detailed(input).unwrap();
    assert_eq!(out, apply_modifier(input, &new).unwrap());
    assert!(is_watertight(&out));
    assert_eq!(saved, *input);
    assert!((size.triangles.min..=size.triangles.max).contains(&(out.triangle_count() as u64)));
    replacement.as_f64().unwrap() as f32
}

#[test]
fn repair_clearance_for_all_metric_operators_without_changing_the_original() {
    let input = block(Vec3::ONE);
    for (spec, field) in [
        (json!({"type":"bevel","width":1}), "width"),
        (json!({"type":"bevel_limited","width":1}), "width"),
        (json!({"type":"solidify","thickness":1}), "thickness"),
        (json!({"type":"inset","faces":[0,1,1],"amount":1}), "amount"),
    ] {
        let v = apply_edit(&input, spec, field);
        assert!((v - 0.25).abs() < 1e-6, "{field}: {v}");
    }
}

#[test]
fn later_narrow_faces_control_the_suggestion_and_negative_thickness_keeps_its_sign() {
    let prism = block(Vec3::new(2., 0.5, 4.));
    for ids in [[0, 3], [3, 0]] {
        let spec = json!({"type":"inset","faces":ids,"amount":2.});
        assert!((apply_edit(&prism, spec, "amount") - 0.125).abs() < 1e-6);
    }
    let mut inside_out = block(Vec3::ONE);
    for f in &mut inside_out.faces {
        f.reverse();
    }
    let v = apply_edit(
        &inside_out,
        json!({"type":"solidify","thickness":-1}),
        "thickness",
    );
    assert!((v + 0.25).abs() < 1e-6);
    for n in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert!(SuggestedMetres::new(n).is_none());
    }
}

#[test]
fn a_graph_uses_actual_geometry_for_clearance_and_returns_a_local_edit() {
    let mut raw = json!({"nodes":[
        {"type":"primitive","primitive":{"type":"box","size":[1,1,1]}},
        {"type":"modifier","input":0,"modifier":{"type":"bevel","width":1}}
    ],"output":1});
    let graph: GeoNodeGraph = serde_json::from_value(raw.clone()).unwrap();
    graph.preflight_detailed().unwrap();
    let issue = graph.evaluate_detailed().unwrap_err();
    let path = "/nodes/1/modifier/width";
    assert_eq!(
        (issue.code, issue.path.as_str()),
        ("graph.modifier_clearance", path)
    );
    let wire = serde_json::to_value(issue).unwrap();
    assert_eq!(wire["suggested_values"][path], 0.25);
    *raw.pointer_mut(path).unwrap() = wire["suggested_values"][path].clone();
    let fixed: GeoNodeGraph = serde_json::from_value(raw).unwrap();
    assert_eq!(fixed.evaluate_detailed().unwrap().triangle_count(), 44);
}

#[test]
fn a_filter_that_selects_no_edge_does_not_request_an_unneeded_shrink() {
    let input = block(Vec3::ONE);
    let op: Modifier = serde_json::from_value(json!({"type":"bevel_limited",
        "width":100,"angle_degrees":180}))
    .unwrap();
    op.preflight_detailed(&input).unwrap();
    assert_eq!(
        op.evaluate_detailed(&input).unwrap(),
        apply_modifier(&input, &op).unwrap()
    );
}
