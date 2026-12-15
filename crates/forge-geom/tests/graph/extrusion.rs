use super::graph;
use forge_core::{Mesh, Vec3};
use forge_geom::{apply_modifier, is_manifold, Modifier};
use serde_json::{json, Value};

fn grid(n: u32) -> Mesh {
    let mut out = Mesh::default();
    for y in 0..=n {
        for x in 0..=n {
            out.positions.push(Vec3::new(x as f32, y as f32, 0.));
            if x < n && y < n {
                let a = y * (n + 1) + x;
                out.faces.push(vec![a, a + 1, a + n + 2, a + n + 1]);
            }
        }
    }
    out
}

fn repair(mesh: &Mesh, spec: Value, code: &str, field: &str) -> Value {
    let saved = mesh.clone();
    let op: Modifier = serde_json::from_value(spec.clone()).unwrap();
    let issue = op.preflight_detailed(mesh).unwrap_err();
    assert_eq!(issue, op.evaluate_detailed(mesh).unwrap_err());
    assert_eq!((issue.code, issue.path.as_str()), (code, field));
    assert!(apply_modifier(mesh, &op).is_err());
    let issue = issue.under("/modifier").under("/commands/0");
    let mut command = json!({"commands":[{"modifier":spec}]});
    let raw = serde_json::to_value(issue).unwrap();
    assert!(command.pointer(raw["path"].as_str().unwrap()).is_some());
    for (path, value) in raw["suggested_values"].as_object().unwrap() {
        *command.pointer_mut(path).unwrap() = value.clone();
    }
    let corrected = command["commands"][0]["modifier"].clone();
    let op: Modifier = serde_json::from_value(corrected.clone()).unwrap();
    let estimate = op.preflight_detailed(mesh).unwrap();
    let output = op.evaluate_detailed(mesh).unwrap();
    assert_eq!(apply_modifier(mesh, &op).unwrap(), output);
    assert!(is_manifold(&output));
    assert_eq!(estimate.triangles.min, output.triangle_count() as u64);
    assert_eq!(mesh, &saved);
    corrected
}

#[test]
fn a_single_bridge_retains_selection_order_duplicates_and_unrelated_islands() {
    let input = grid(4);
    for ids in [vec![0, 5, 5, 15], vec![5, 0, 0, 15]] {
        let spec = json!({"type":"extrude_faces","faces":ids,"distance":0.2});
        let corrected = repair(&input, spec, "modifier.pinched_region", "/faces/1");
        let mut expected = ids;
        expected.push(1);
        assert_eq!(corrected["faces"], json!(expected));
    }
    // Only the final selection matters; a later bridge repairs the pinch.
    let op = Modifier::ExtrudeFaces {
        faces: vec![0, 5, 1, 15],
        distance: 0.2,
    };
    op.preflight_detailed(&input).unwrap();
    op.evaluate_detailed(&input).unwrap();
}

#[test]
fn no_partial_or_oversized_selection_replacement() {
    for (n, faces) in [(5, vec![0, 6, 18, 24]), (2, [0, 3].repeat(32))] {
        let m = grid(n);
        let op = Modifier::ExtrudeFaces {
            faces,
            distance: 0.2,
        };
        let issue = op.preflight_detailed(&m).unwrap_err();
        assert_eq!(issue.code, "modifier.pinched_region");
        assert!(issue.suggested_values.is_none());
    }
}

#[test]
fn repeated_boundary_alias_and_perpendicular_edges_receive_compatible_offsets() {
    let mesh = grid(1);
    for (edges, expected) in [
        (json!([[0, 1], [1, 0]]), [0., -1., 0.]),
        (json!([[0, 1], [1, 3]]), [0., 0., 1.]),
    ] {
        let corrected = repair(
            &mesh,
            json!({"type":"extrude_edges","edges":edges,"offset":[1,0,0]}),
            "modifier.extrusion_offset",
            "/offset",
        );
        let actual: [f32; 3] = serde_json::from_value(corrected["offset"].clone()).unwrap();
        assert_eq!(actual, expected);
    }
}

#[test]
fn graph_paths_name_the_bad_entry_but_the_edit_replaces_the_full_selection() {
    let mut nodes = json!([
       {"type":"primitive","primitive":{"type":"icosphere","radius":1,"subdivisions":1}},
       {"type":"modifier","input":0,"modifier":{"type":"extrude_faces","faces":[0,1,1],"distance":0.18}}
    ]);
    let original = graph(nodes.clone());
    original.preflight_detailed().unwrap();
    let issue = original.evaluate_detailed().unwrap_err();
    assert_eq!(issue.code, "graph.modifier_pinched");
    assert_eq!(issue.path, "/nodes/1/modifier/faces/1");
    let wire = serde_json::to_value(issue).unwrap();
    let replacement = &wire["suggested_values"]["/nodes/1/modifier/faces"];
    assert_eq!(replacement.as_array().unwrap().len(), 4);
    nodes[1]["modifier"]["faces"] = replacement.clone();
    assert!(is_manifold(&graph(nodes).evaluate_detailed().unwrap()));
}

#[test]
fn clipped_torus_caps_and_closed_shell_collisions_get_signed_distances() {
    use forge_geom::{primitive, Primitive};
    for (source, faces, distance) in [
        (
            Primitive::Torus {
                major_radius: 1.,
                minor_radius: 0.4,
                segments: 12,
                sides: 6,
            },
            (0..72).collect::<Vec<_>>(),
            0.9f32,
        ),
        (
            Primitive::Box {
                size: Vec3::new(1.5, 0.8, 2.),
            },
            vec![0, 1],
            -0.4f32,
        ),
        (
            Primitive::Cylinder {
                radius: 0.3,
                height: 1.5,
                segments: 12,
            },
            vec![0],
            -1.5f32,
        ),
        // All vertices stay distinct, but the signed volumes cancel.
        (
            Primitive::Sweep {
                profile: vec![
                    forge_core::Vec2::ZERO,
                    forge_core::Vec2::X,
                    forge_core::Vec2::new(0.25, 0.25),
                    forge_core::Vec2::Y,
                ],
                path: vec![Vec3::ZERO, Vec3::Z],
            },
            vec![0],
            -2.0f32,
        ),
    ] {
        let mesh = primitive(&source).unwrap();
        let corrected = repair(
            &mesh,
            json!({"type":"extrude_faces","faces":faces,"distance":distance}),
            "modifier.extrusion_distance",
            "/distance",
        );
        let proposed: f32 = serde_json::from_value(corrected["distance"].clone()).unwrap();
        assert_eq!(proposed.signum(), distance.signum());
        assert!(proposed.abs() < distance.abs());
    }
}

#[test]
fn graph_streams_real_lift_geometry_and_replays_the_repair() {
    let mut nodes = json!([
       {"type":"primitive","primitive":{"type":"torus","major_radius":1,"minor_radius":0.4,"segments":12,"sides":6}},
       {"type":"modifier","input":0,"modifier":{"type":"extrude_faces","faces":(0..72).collect::<Vec<_>>(),"distance":0.9}}
    ]);
    let path = "/nodes/1/modifier/distance";
    let issue = graph(nodes.clone()).evaluate_detailed().unwrap_err();
    assert_eq!(
        (issue.code, issue.path.as_str()),
        ("graph.modifier_distance", path)
    );
    assert!(issue.message.contains("face "));
    let raw = serde_json::to_value(issue).unwrap();
    nodes[1]["modifier"]["distance"] = raw["suggested_values"][path].clone();
    assert!(forge_geom::is_watertight(
        &graph(nodes).evaluate_detailed().unwrap()
    ));
}

#[test]
fn opposing_face_normals_are_not_a_distance_problem() {
    let m = Mesh {
        positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
        faces: vec![vec![0, 1, 2], vec![0, 2, 1]],
        ..Mesh::default()
    };
    let op = Modifier::ExtrudeFaces {
        faces: vec![0, 1],
        distance: 0.1,
    };
    let issue = op.preflight_detailed(&m).unwrap_err();
    assert_eq!(issue, op.evaluate_detailed(&m).unwrap_err());
    assert_eq!(
        (issue.code, issue.path.as_str()),
        ("modifier.extrusion_normals", "/faces")
    );
    assert!(issue.suggested_values.is_none());
}

#[test]
fn no_bridge_when_it_would_fold_the_new_side_walls() {
    let m = forge_geom::primitive(&forge_geom::Primitive::Icosphere {
        radius: 1.,
        subdivisions: 1,
    })
    .unwrap();
    let op = Modifier::ExtrudeFaces {
        faces: vec![0, 1],
        distance: -10.,
    };
    let issue = op.preflight_detailed(&m).unwrap_err();
    assert_eq!(issue.code, "modifier.pinched_region");
    assert!(issue.suggested_values.is_none());
}
