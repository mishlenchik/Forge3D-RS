//! Forecasting a real modifier must respect half-edge welding, caller IDs,
//! repeated selections and topology-dependent cap removal.
use forge_core::{Mesh, Vec3};
use forge_geom::{apply_modifier, primitive, GeoNodeGraph, Modifier, Primitive};
use serde_json::{json, Value};
fn cube() -> Mesh {
    primitive(&Primitive::Box {
        size: Vec3::splat(2.),
    })
    .unwrap()
}
fn panel() -> Mesh {
    Mesh {
        positions: vec![Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y, Vec3::Y],
        faces: vec![vec![0, 1, 2, 3]],
        ..Default::default()
    }
}
fn modifier(spec: Value) -> Modifier {
    serde_json::from_value(spec).unwrap()
}
fn cases() -> Vec<(Mesh, Value)> {
    let input = cube();
    vec![
        (input.clone(), json!({"type":"bevel","width":0.05})),
        (
            input.clone(),
            json!({"type":"bevel_limited","width":0.05,"weights":[{"edge":[0,1],"weight":0.5}]}),
        ),
        (panel(), json!({"type":"solidify","thickness":0.1})),
        (
            panel(),
            json!({"type":"solidify","thickness":-0.1,"fill_rim":false}),
        ),
        (input.clone(), json!({"type":"mirror","axis":"x"})),
        (
            input.clone(),
            json!({"type":"array","count":3,"offset":[3,0,0]}),
        ),
        (
            input.clone(),
            json!({"type":"array","count":3,"offset":[2,0,0]}),
        ),
        (input.clone(), json!({"type":"catmull_clark","levels":1})),
        (input.clone(), json!({"type":"subdivision","levels":2})),
        (
            input.clone(),
            json!({"type":"auto_smooth","angle_degrees":90}),
        ),
        (input.clone(), json!({"type":"weighted_normals"})),
        (
            input.clone(),
            json!({"type":"extrude_faces","faces":[0,0],"distance":0.1}),
        ),
        (
            input.clone(),
            json!({"type":"extrude_faces","faces":[0,2],"distance":0.1}),
        ),
        (
            panel(),
            json!({"type":"extrude_edges","edges":[[0,1],[1,0]],"offset":[0,0,1]}),
        ),
        (
            input.clone(),
            json!({"type":"inset","faces":[1,1,0],"amount":0.1}),
        ),
        (
            input.clone(),
            json!({"type":"noise","amplitude":0.05,"frequency":2}),
        ),
        (input.clone(), json!({"type":"normals","mode":"smooth"})),
        (panel(), json!({"type":"normals","mode":"flat"})),
        (input, json!({"type":"unwrap","mode":"box"})),
    ]
}

#[test]
fn all_operator_families_match_the_legacy_mesh_and_bound_all_counts() {
    // Raw (render vertices, editable polygons, triangles) measured before
    // introducing the standalone planner. Distinct vs touching arrays differ.
    let expected = [
        (24, 26, 44),
        (26, 7, 16),
        (24, 6, 12),
        (8, 2, 4),
        (32, 10, 20),
        (72, 18, 36),
        (40, 14, 28),
        (26, 24, 48),
        (98, 96, 192),
        (8, 6, 12),
        (24, 6, 12),
        (32, 10, 20),
        (34, 12, 24),
        (8, 2, 4),
        (32, 14, 28),
        (8, 6, 12),
        (8, 6, 12),
        (4, 1, 2),
        (24, 6, 12),
    ];
    let fixtures = cases();
    assert_eq!(fixtures.len(), expected.len());
    for ((input, spec), expected) in fixtures.into_iter().zip(expected) {
        let op = modifier(spec.clone());
        let saved = input.clone();
        let estimate = op.preflight_detailed(&input).unwrap();
        let output = op.evaluate_detailed(&input).unwrap();
        assert_eq!(input, saved);
        assert_eq!(output, apply_modifier(&input, &op).unwrap());
        assert_eq!(
            (
                output.positions.len(),
                output.faces.len(),
                output.triangle_count()
            ),
            expected,
            "{spec}"
        );
        for (range, n) in [
            (estimate.vertices, expected.0),
            (estimate.faces, expected.1),
            (estimate.corners, output.faces.iter().map(Vec::len).sum()),
            (estimate.triangles, expected.2),
        ] {
            assert!(
                (range.min..=range.max).contains(&(n as u64)),
                "{spec}: {range:?}, actual={n}"
            );
        }
        if !matches!(
            op,
            Modifier::Array { .. } | Modifier::Mirror { .. } | Modifier::BevelLimited { .. }
        ) {
            assert_eq!(estimate.triangles.min, estimate.triangles.max, "{spec}");
        }
    }
}

fn reject(mesh: &Mesh, spec: Value, code: &str, path: &str) {
    let op = modifier(spec.clone());
    let snapshot = mesh.clone();
    let e = op.preflight_detailed(mesh).unwrap_err();
    assert_eq!(op.evaluate_detailed(mesh).unwrap_err(), e);
    assert_eq!((e.code, e.path.as_str()), (code, path), "{e}");
    let full = e.under("/modifier").under("/commands/0");
    let request = json!({"commands":[{"modifier":spec}]});
    assert!(request.pointer(&full.path).is_some());
    assert_eq!(*mesh, snapshot);
}

#[test]
fn surface_seams_are_not_boundaries_and_aliases_cannot_carry_duplicate_weights() {
    let mesh = cube();
    let [a, b] = [mesh.faces[0][0], mesh.faces[0][1]];
    let alias = [a, b].map(|k| {
        mesh.positions
            .iter()
            .enumerate()
            .find(|(i, p)| *i != k as usize && **p == mesh.positions[k as usize])
            .unwrap()
            .0
    });
    reject(
        &mesh,
        json!({"type":"bevel_limited","width":0.02,"weights":[
            {"edge":[a,b],"weight":0.5},{"edge":alias,"weight":0.7}
        ]}),
        "modifier.duplicate_edge",
        "/weights/1/edge",
    );
    reject(
        &mesh,
        json!({"type":"extrude_edges","edges":[[a,b]],"offset":[0,1,0]}),
        "modifier.boundary_edge",
        "/edges/0",
    );
    reject(
        &panel(),
        json!({"type":"extrude_edges","edges":[[0,1],[0,2]],"offset":[0,1,0]}),
        "modifier.missing_edge",
        "/edges/1",
    );
    reject(
        &panel(),
        json!({"type":"bevel","width":0.1}),
        "modifier.open_mesh",
        "",
    );
}

#[test]
fn invalid_ranges_target_the_requested_sample_and_malformed_input_is_not_indexed() {
    let mesh = cube();
    for (spec, path) in [
        (
            json!({"type":"inset","amount":0.1,"faces":[0,6]}),
            "/faces/1",
        ),
        (
            json!({"type":"extrude_edges","edges":[[0,24]],"offset":[1,0,0]}),
            "/edges/0/1",
        ),
        (
            json!({"type":"bevel_limited","width":0.1,"weights":[{"edge":[64,0],"weight":1}]}),
            "/weights/0/edge/0",
        ),
        (
            json!({"type":"bevel_limited","width":0.1,"weights":[{"edge":[0,1],"weight":1.5}]}),
            "/weights/0/weight",
        ),
        (
            json!({"type":"noise","amplitude":0.1,"frequency":1e20}),
            "/frequency",
        ),
    ] {
        reject(&mesh, spec, "modifier.invalid", path);
    }
    let mut malformed = panel();
    malformed.faces[0].clear();
    for op in [
        json!({"type":"normals","mode":"flat"}),
        json!({"type":"subdivision"}),
    ] {
        reject(&malformed, op, "modifier.input", "");
    }
}

#[test]
fn graphs_defer_boundary_topology_but_not_index_errors() {
    let graph = |edge: [u32; 2]| {
        serde_json::from_value::<GeoNodeGraph>(json!({"nodes":[
        {"type":"primitive","primitive":{"type":"box","size":[2,2,2]}},
        {"type":"modifier","input":0,"modifier":{"type":"extrude_edges","edges":[edge],"offset":[0,1,0]}}
    ],"output":1})).unwrap()
    };
    graph([0, 1]).preflight_detailed().unwrap();
    let e = graph([0, 1]).evaluate_detailed().unwrap_err();
    assert_eq!(
        (e.code, e.path.as_str()),
        ("graph.modifier_boundary", "/nodes/1/modifier/edges/0")
    );
    let e = graph([0, 33]).preflight_detailed().unwrap_err();
    assert_eq!(e.path, "/nodes/1/modifier/edges/0/1");
}

#[test]
fn capacity_edits_use_original_array_size_and_last_subdivision_half_edges() {
    let mesh = primitive(&Primitive::UvSphere {
        radius: 1.,
        segments: 64,
        rings: 32,
    })
    .unwrap();
    for (spec, target, expected) in [
        (
            json!({"type":"array","offset":[3,0,0],"count":1000}),
            "count",
            488,
        ),
        (json!({"type":"catmull_clark","levels":6}), "levels", 3),
    ] {
        let op = modifier(spec.clone());
        let e = op.preflight_detailed(&mesh).unwrap_err().under("/modifier");
        let mut request = json!({"modifier":spec});
        let path = format!("/modifier/{target}");
        assert_eq!(e.path, path);
        let wire = serde_json::to_value(e).unwrap();
        let value = &wire["suggested_values"][&path];
        assert_eq!(value, expected);
        *request.pointer_mut(&path).unwrap() = value.clone();
        modifier(request["modifier"].clone())
            .preflight_detailed(&mesh)
            .unwrap();
        *request.pointer_mut(&path).unwrap() = json!(expected + 1);
        modifier(request["modifier"].clone())
            .preflight_detailed(&mesh)
            .unwrap_err();
    }
}
