use super::{cube, graph};
use forge_core::{Mesh, Vec3};
use forge_geom::{apply_modifier, HalfEdgeMesh, Modifier, Primitive};
use serde_json::json;

#[test]
fn exact_caps_require_matching_coordinates_not_nearness_or_matching_extents() {
    let input = Primitive::Box { size: Vec3::ONE }
        .evaluate_detailed()
        .unwrap();
    for (offset, n) in [
        (Vec3::X, 20),
        (-Vec3::X, 20),
        (Vec3::Z, 20),
        (Vec3::X * f32::from_bits(1f32.to_bits() + 1), 24),
        (Vec3::new(1., 0.01, 0.), 24),
    ] {
        let op: Modifier =
            serde_json::from_value(json!({"type":"array","count":2,"offset":offset})).unwrap();
        let estimate = op.preflight_detailed(&input).unwrap();
        assert_eq!((estimate.triangles.min, estimate.triangles.max), (n, n));
        let actual = op.evaluate_bounded(&input, n).unwrap();
        assert_eq!(actual.triangle_count() as u64, n);
        assert_eq!(actual, apply_modifier(&input, &op).unwrap());
        let issue = op.evaluate_bounded(&input, n - 1).unwrap_err();
        assert_eq!(issue.requested, Some(n));
        assert!(issue.message.contains("at least"));
    }
}

#[test]
fn radial_copies_retain_authored_seams_on_rotation() {
    let input = Primitive::Box { size: Vec3::ONE }
        .evaluate_detailed()
        .unwrap();
    let op: Modifier =
        serde_json::from_value(json!({"type":"array","count":4,"axis":"y","center":[2,0,0]}))
            .unwrap();
    let estimate = op.preflight_detailed(&input).unwrap();
    assert_eq!((estimate.triangles.min, estimate.triangles.max), (48, 48));
    assert_eq!((estimate.vertices.min, estimate.vertices.max), (96, 96));
    let result = op.evaluate_bounded(&input, 48).unwrap();
    for i in 0..4 {
        let start = i * input.uvs.len();
        assert_eq!(&result.uvs[start..start + input.uvs.len()], &input.uvs);
    }
}

#[test]
fn exactly_repeated_copies_point_to_the_placement_not_to_a_topology_failure() {
    let mut g = graph(json!([
        cube(), {"type":"transform","input":0,"transform":{"translation":[2,0,0]}},
        {"type":"join","inputs":[0,1]},
        {"type":"modifier","input":2,"modifier":{"type":"array","count":2,"offset":[2,0,0]}}
    ]));
    g.preflight_detailed().unwrap();
    let issue = g.evaluate_detailed().unwrap_err();
    assert_eq!(
        (issue.code, issue.path.as_str()),
        ("graph.array_layout", "/nodes/3/modifier/offset")
    );
    g.nodes.pop();
    g.output = 2;
    let input = g.evaluate_detailed().unwrap();
    let op: Modifier =
        serde_json::from_value(json!({"type":"array","count":2,"offset":[2,0,0]})).unwrap();
    let issue = op.preflight_detailed(&input).unwrap_err();
    assert_eq!(
        (issue.code, issue.path.as_str()),
        ("modifier.array_layout", "/offset")
    );
    assert_eq!(issue, op.evaluate_detailed(&input).unwrap_err());
    assert!(apply_modifier(&input, &op).is_err());
}

#[test]
fn high_valence_inputs_must_fit_raw_corner_storage_before_expansion() {
    // A finite cyclic map with one fan of eight half-edges at every
    // vertex. Both face and vertex counts pass their individual budgets.
    let n = 127u32;
    let input = Mesh {
        positions: (0..n)
            .map(|i| {
                let a = std::f32::consts::TAU * i as f32 / n as f32;
                Vec3::new(a.cos(), a.sin(), (i % 5) as f32)
            })
            .collect(),
        faces: (0..n)
            .map(|i| [0, 1, 5, 14, 37, 36, 32, 23].map(|d| (i + d) % n).to_vec())
            .collect(),
        ..Default::default()
    };
    let t = HalfEdgeMesh::new(&input).unwrap();
    assert!(t.closed());
    assert_eq!(t.half_edges.len(), 1016);
    let op: Modifier =
        serde_json::from_value(json!({"type":"array","count":6000,"offset":[3,0,0]})).unwrap();
    let issue = op.preflight_detailed(&input).unwrap_err();
    assert_eq!(
        (issue.code, issue.path.as_str()),
        ("modifier.array_limit", "/count")
    );
    assert_eq!(
        (issue.requested, issue.limit),
        (Some(6_096_000), Some(6_000_000))
    );
    assert_eq!(issue, op.evaluate_detailed(&input).unwrap_err());
    assert_eq!(
        serde_json::to_value(issue).unwrap()["suggested_values"]["/count"],
        6_000_000 / 1016
    );
    assert!(apply_modifier(&input, &op).is_err());
}
