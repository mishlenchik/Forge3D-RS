//! A scene uses an inclusive remaining allowance, not an upper-estimate
//! cutoff. Its triangle limit belongs to one result, not the whole DAG.
use super::{cube, field, graph};
use forge_core::{KernelDiagnostic, Vec3};
use forge_geom::{Modifier, Primitive};
use serde_json::json;

fn check_limit(err: KernelDiagnostic, minimum: u64, limit: u64, early: bool) {
    assert_eq!(
        (err.code, err.path.as_str()),
        ("geometry.triangle_limit", "")
    );
    assert_eq!((err.requested, err.limit), (Some(minimum), Some(limit)));
    let verb = if early { "at least" } else { "produced" };
    assert!(
        err.message.contains(&format!("{verb} {minimum} triangles")),
        "{err}"
    );
    let command = err.under("/primitive").under("/commands/7");
    assert_eq!(command.path, "/commands/7/primitive");
    assert!(command.suggested_values.is_none());
}

#[test]
fn primitives_keep_exact_boundary_geometry_and_reject_a_large_shape_early() {
    let p = Primitive::Box { size: Vec3::ONE };
    let mesh = p.evaluate_detailed().unwrap();
    for limit in [12, 350_000, u64::MAX] {
        assert_eq!(p.evaluate_bounded(limit).unwrap(), mesh);
    }
    for limit in [0, 1, 11] {
        check_limit(p.evaluate_bounded(limit).unwrap_err(), 12, limit, true);
    }
    let large: Primitive = serde_json::from_value(json!({"type":"torus",
        "major_radius":1,"minor_radius":0.25,"segments":512,"sides":512}))
    .unwrap();
    check_limit(
        large.evaluate_bounded(350_000).unwrap_err(),
        524_288,
        350_000,
        true,
    );
    let bad = Primitive::Box { size: Vec3::ZERO };
    assert_eq!(
        bad.evaluate_bounded(0).unwrap_err(),
        bad.preflight_detailed().unwrap_err()
    );
}

#[test]
fn a_proven_overflow_preempts_runtime_work_but_never_caps_intermediates() {
    let invalid = graph(json!([
        cube(),
        {"type":"transform","input":0,"transform":{"translation":[3,0,0]}},
        {"type":"boolean","left":0,"right":1,"op":"intersect"},
        field(0.,1)
    ]));
    let triangles = graph(json!([field(0., 1)]))
        .evaluate_detailed()
        .unwrap()
        .triangle_count() as u64;
    // Two triangles per top cell, two side triangles and one bottom
    // triangle for every edge of the perimeter.
    assert_eq!(triangles, 2 * 12 * 10 + 3 * 2 * (12 + 10));
    check_limit(
        invalid.evaluate_bounded(triangles - 1).unwrap_err(),
        triangles,
        triangles - 1,
        true,
    );
    assert_eq!(
        invalid.evaluate_bounded(triangles).unwrap_err().code,
        "graph.csg_empty"
    );
    let mut g = graph(json!([field(0.,1),cube(),{"type":"join","inputs":[0,1]}]));
    g.output = 1;
    let expected = g.evaluate_detailed().unwrap();
    assert_eq!(expected.triangle_count(), 12);
    assert_eq!(g.evaluate_bounded(12).unwrap(), expected);
}

#[test]
fn deferred_boolean_is_checked_after_csg_and_before_join_expansion() {
    let mut g = graph(json!([
        cube(),
        {"type":"transform","input":0,"transform":{"translation":[3,0,0]}},
        {"type":"boolean","left":0,"right":1,"op":"union"},
        {"type":"join","inputs":[2,2,2]}
    ]));
    let estimate = g.preflight_detailed().unwrap();
    assert!(estimate.output.triangles.min < 71 && estimate.output.triangles.max > 72);
    check_limit(g.evaluate_bounded(71).unwrap_err(), 72, 71, true);
    assert_eq!(
        g.evaluate_bounded(72).unwrap(),
        g.evaluate_detailed().unwrap()
    );
    g.output = 2;
    check_limit(g.evaluate_bounded(23).unwrap_err(), 24, 23, false);
    assert_eq!(
        g.evaluate_bounded(24).unwrap(),
        g.evaluate_detailed().unwrap()
    );
}

#[test]
fn welded_counts_gate_bevel_before_application_in_a_graph_and_standalone() {
    let input = Primitive::Box { size: Vec3::ONE }
        .evaluate_detailed()
        .unwrap();
    let saved = input.clone();
    let op = Modifier::Bevel { width: 1. };
    let g = graph(json!([cube(),{"type":"modifier","input":0,"modifier":op}]));
    assert!(g.preflight_detailed().unwrap().output.triangles.min < 44);
    check_limit(op.evaluate_bounded(&input, 43).unwrap_err(), 44, 43, true);
    check_limit(g.evaluate_bounded(43).unwrap_err(), 44, 43, true);
    assert_eq!(
        op.evaluate_bounded(&input, 44).unwrap_err().code,
        "modifier.clearance"
    );
    assert_eq!(
        g.evaluate_bounded(44).unwrap_err().code,
        "graph.modifier_clearance"
    );
    assert_eq!(saved, input);
}

#[test]
fn touching_array_is_charged_for_real_faces_not_the_uncut_maximum() {
    let input = Primitive::Box { size: Vec3::ONE }
        .evaluate_detailed()
        .unwrap();
    let op: Modifier =
        serde_json::from_value(json!({"type":"array","count":3,"offset":[1,0,0]})).unwrap();
    let estimate = op.preflight_detailed(&input).unwrap().triangles;
    let result = op.evaluate_detailed(&input).unwrap();
    assert_eq!((estimate.min, estimate.max), (28, 28));
    assert_eq!(result.triangle_count(), 28);
    check_limit(op.evaluate_bounded(&input, 27).unwrap_err(), 28, 27, true);
    assert_eq!(op.evaluate_bounded(&input, 28).unwrap(), result);
    let shade = Modifier::WeightedNormals { angle_degrees: 30. };
    check_limit(
        shade.evaluate_bounded(&result, 27).unwrap_err(),
        28,
        27,
        true,
    );
    assert_eq!(
        shade.evaluate_bounded(&result, 28).unwrap(),
        shade.evaluate_detailed(&result).unwrap()
    );
}

#[test]
fn a_weighted_filter_with_no_selected_edges_uses_the_post_build_fallback() {
    let input = Primitive::Box { size: Vec3::ONE }
        .evaluate_detailed()
        .unwrap();
    let op: Modifier =
        serde_json::from_value(json!({"type":"bevel_limited","width":0.1,"angle_degrees":180}))
            .unwrap();
    let estimate = op.preflight_detailed(&input).unwrap().triangles;
    assert!(estimate.min < 11 && estimate.max > 12);
    check_limit(op.evaluate_bounded(&input, 11).unwrap_err(), 12, 11, false);
    assert_eq!(
        op.evaluate_bounded(&input, 12).unwrap(),
        op.evaluate_detailed(&input).unwrap()
    );
}
