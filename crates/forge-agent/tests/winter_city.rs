//! Whole-recipe checks: scene authoring and protocol must agree on geometry.
use forge_agent::{mcp, read_scene, telemetry, Session};
use serde_json::{json, Value};
use std::{io::Cursor, path::Path};

#[test]
fn midnight_line_keeps_structural_contacts_and_baked_material_inputs() {
    let scene = read_scene(
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/winter_city_showcase.yaml")
            .as_path(),
    )
    .unwrap();
    let info = telemetry(&scene).unwrap();
    assert!(info.watertight && info.overlap_warnings.is_empty());
    assert_eq!(info.non_manifold_edges, 0);
    assert!(!info.surface_contacts.is_empty());
    assert_eq!(info.part_count, 99);
    assert_eq!(scene.lights.len(), 10);
    assert_eq!(scene.cameras.len(), 4);
    assert!(scene.cameras.iter().any(|c| c.name == "street"));
    assert!(scene.cameras.iter().any(|c| c.name == "postcard"));
    assert!(scene
        .shader_bindings
        .iter()
        .flat_map(|b| &b.graph.nodes)
        .any(|node| matches!(node, forge_core::ShaderNode::Brick { .. })));
    assert!(scene
        .shader_bindings
        .iter()
        .flat_map(|b| &b.graph.nodes)
        .any(|node| matches!(node, forge_core::ShaderNode::Noise { .. })));
    assert!(scene.decals.iter().any(|decal| decal.target == "gallery"));
    assert!(scene
        .parts
        .iter()
        .any(|p| p.material.emissive.iter().any(|v| *v > 1.)));
    assert!(scene.environment.unwrap().fog_height_falloff > 0.);
}

#[test]
fn mcp_and_recipe_agree_on_the_pinned_sleeve_and_soft_impact() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/hanging_sleeve.yaml");
    let scene = read_scene(&path).unwrap();
    let yaml: Value = serde_yaml::from_slice(&std::fs::read(&path).unwrap()).unwrap();
    let mut s = Session::new(scene.name.clone());
    let pins = |s: &Session| {
        let sleeve = s.scene().part("sleeve").unwrap();
        let m = s.scene().world_matrix("sleeve").unwrap();
        [0, 1].map(|i| m.transform_point3(sleeve.mesh.positions[i]))
    };
    let mut before = None;
    for (index, mut cmd) in yaml["commands"]
        .as_array()
        .unwrap()
        .clone()
        .into_iter()
        .enumerate()
    {
        let op = cmd.as_object_mut().unwrap().remove("op").unwrap();
        if op == "physics_sim" {
            before = Some(pins(&s));
        }
        let request = json!({"jsonrpc":"2.0","id":index,"method":"tools/call","params":{"name":op,"arguments":cmd}});
        let mut out = Vec::new();
        mcp::serve(
            Cursor::new(format!("{request}\n")),
            &mut out,
            &mut s,
            path.parent().unwrap(),
        )
        .unwrap();
        let reply: Value = serde_json::from_slice(&out).unwrap();
        let payload = &reply["result"]["structuredContent"];
        assert_eq!(payload["ok"], true, "{reply}");
        if op == "physics_sim" {
            let report = &payload["result"]["simulation"];
            assert_eq!(report["steps"], 30);
            assert_eq!(report["substeps"], 120);
            assert!(report["floor_contacts"].as_u64().unwrap() > 0);
            assert!(report["minimum_z_m"].as_f64().unwrap() >= 0.);
            let gel = report["bodies"]
                .as_array()
                .unwrap()
                .iter()
                .find(|v| v["part"] == "gel")
                .unwrap();
            assert!((gel["volume_ratio"].as_f64().unwrap() - 1.).abs() < 0.001);
        }
    }
    for (from, to) in before.unwrap().into_iter().zip(pins(&s)) {
        assert!((to - from - forge_core::Vec3::X * 0.15).length() < 1e-5);
    }
    assert_eq!(s.scene(), &scene);
}
