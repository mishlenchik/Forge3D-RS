//! Profile validity is stronger than topological closure: winding number
//! two around a five-pointed star still gives a nonzero signed cap area.
use forge_geom::{is_watertight, primitive, signed_volume, GeoNodeGraph, Primitive};
use serde_json::{json, Value};

fn spec(p: Value) -> Value {
    json!({"type":"primitive","primitive":p})
}
fn section(kind: &str, profile: Value) -> Value {
    let path = json!([[0, 0, 0], [0, 2, 0]]);
    match kind {
        "sweep" => spec(json!({"type":"sweep","profile":profile,"path":path})),
        "spline_sweep" => {
            json!({"type":"spline_sweep","profile":profile,"path":path,"subdivisions":4})
        }
        "loft" | "primitive_loft" => {
            let ring = |y| {
                profile
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|p| json!([p[0], y, p[1]]))
                    .collect::<Vec<_>>()
            };
            let profile = json!({"type":"loft","profiles":[ring(0),ring(2)]});
            if kind == "loft" {
                profile
            } else {
                spec(profile)
            }
        }
        _ => unreachable!(),
    }
}

fn fault(node: Value, code: &str, path: &str) {
    if let Some(raw) = node.get("primitive") {
        let spec: Primitive = serde_json::from_value(raw.clone()).unwrap();
        assert!(primitive(&spec).is_err());
    }
    let graph = json!({"nodes":[node],"output":0});
    let nodes: GeoNodeGraph = serde_json::from_value(graph.clone()).unwrap();
    let issue = nodes.preflight_detailed().unwrap_err();
    assert_eq!(issue, nodes.evaluate_detailed().unwrap_err());
    let d = issue.under("/graph").under("/commands/0");
    assert_eq!(d.code, code, "{d}");
    assert_eq!(d.path, format!("/commands/0/graph/nodes/0{path}"), "{d}");
    let request = json!({"commands":[{"graph":graph}]});
    assert!(request.pointer(&d.path).is_some(), "{d}");
    assert!(!d.hint.is_empty());
}

#[test]
fn star_bowtie_and_repeated_closing_samples_are_rejected_before_geometry() {
    let examples = [
        (
            json!([[0, 5], [3, -4], [-5, 2], [5, 2], [-3, -4]]),
            "graph.profile_intersection",
            3,
        ),
        (
            json!([[0, 0], [2, 2], [2, 0], [0, 2]]),
            "graph.profile_intersection",
            3,
        ),
        (
            json!([[0, 0], [1, 0], [1, 1], [0, 1], [0, 0]]),
            "graph.profile_duplicate",
            4,
        ),
        (
            json!([[0, 0], [1, 0], [1, 0], [0, 1]]),
            "graph.profile_duplicate",
            2,
        ),
        (
            json!([[0, 0], [2, 0], [1, 0], [1, 1], [0, 1]]),
            "graph.profile_intersection",
            2,
        ),
    ];
    for (kind, base) in [
        ("sweep", "/primitive/profile"),
        ("spline_sweep", "/profile"),
        ("loft", "/profiles/0"),
        ("primitive_loft", "/primitive/profiles/0"),
    ] {
        for (profile, code, i) in &examples {
            fault(section(kind, profile.clone()), code, &format!("{base}/{i}"));
        }
    }
}

#[test]
fn meridian_and_loft_issues_identify_the_conflicting_authored_sample() {
    for kind in ["lathe", "lathe_open"] {
        fault(
            spec(json!({"type":kind,"profile":[[1,0],[2,3],[1,2],[2,1],[2,4]],"segments":6})),
            "graph.profile_intersection",
            "/primitive/profile/3",
        );
        fault(
            spec(json!({"type":kind,"profile":[[1,0],[0,1],[1,2]]})),
            "graph.parameter",
            "/primitive/profile/1/0",
        );
    }
    fault(
        spec(json!({"type":"lathe","profile":[[1,0],[0.5,0],[1,1]]})),
        "graph.profile_intersection",
        "/primitive/profile/1",
    );
    let mut loft = section("loft", json!([[0, 0], [1, 0], [1, 1], [0, 1]]));
    loft["profiles"][1][2] = loft["profiles"][0][2].clone();
    fault(loft.clone(), "graph.profile_duplicate", "/profiles/1/2");
    loft["profiles"][1].as_array_mut().unwrap().pop();
    fault(loft, "graph.profile_length", "/profiles/1");
}

#[test]
fn angled_concave_sections_keep_volume_and_implicit_closure() {
    let ring = json!([[0, 0], [2, 0], [2, 2], [1, 1], [0, 2]]);
    for kind in ["sweep", "spline_sweep", "loft", "primitive_loft"] {
        for reverse in [false, true] {
            let mut points = ring.clone();
            if reverse {
                points.as_array_mut().unwrap().reverse();
            }
            let node = section(kind, points);
            let graph: GeoNodeGraph =
                serde_json::from_value(json!({"nodes":[node],"output":0})).unwrap();
            let estimate = graph.preflight_detailed().unwrap();
            let out = graph.evaluate_detailed().unwrap();
            assert!(is_watertight(&out));
            assert!((signed_volume(&out) - 6.).abs() < 1e-6);
            assert_eq!(estimate.output.triangles.min, out.triangle_count() as u64);
            if let Some(raw) = node.get("primitive") {
                let direct = primitive(&serde_json::from_value(raw.clone()).unwrap()).unwrap();
                assert_eq!(out, direct);
            }
        }
    }
}

fn cap_points(n: usize, cog: bool) -> Vec<forge_core::Vec2> {
    (0..n)
        .map(|i| {
            let angle = std::f64::consts::TAU * i as f64 / n as f64;
            let r = if cog && i % 4 < 2 { 0.9 } else { 1.0 };
            forge_core::Vec2::new((r * angle.cos()) as f32, (r * angle.sin()) as f32)
        })
        .collect()
}

#[test]
fn only_oversized_clipped_sweep_caps_consume_the_ear_budget() {
    use forge_core::Vec3;
    let path = vec![Vec3::ZERO, Vec3::new(0.1, 3., 1.), Vec3::new(0.2, 6., 3.)];
    let shape = Primitive::Sweep {
        profile: cap_points(4100, true),
        path: path.clone(),
    };
    let issue = shape.preflight_detailed().unwrap_err();
    assert_eq!(issue, shape.evaluate_detailed().unwrap_err());
    assert_eq!(
        (issue.code, issue.path.as_str()),
        ("primitive.clip_limit", "/profile")
    );
    assert_eq!((issue.requested, issue.limit), (Some(4100), Some(4096)));
    let graph = GeoNodeGraph {
        nodes: vec![forge_geom::GeoNode::Primitive { primitive: shape }],
        output: 0,
    };
    let err = graph.preflight_detailed().unwrap_err();
    assert_eq!(
        (err.code, err.path.as_str()),
        ("graph.clip_limit", "/nodes/0/primitive/profile")
    );
    let exact = Primitive::Sweep {
        profile: cap_points(4096, true),
        path,
    };
    exact.preflight_detailed().unwrap();
    let longer = Primitive::Sweep {
        profile: cap_points(4100, false),
        path: vec![Vec3::ZERO, Vec3::Z],
    };
    let estimate = longer.preflight_detailed().unwrap();
    let result = longer.evaluate_detailed().unwrap();
    assert_eq!(estimate.triangles.min, result.triangle_count() as u64);
    assert!(is_watertight(&result));
}

#[test]
fn loft_reports_the_offending_end_not_an_unclipped_middle_ring() {
    let ring = |height, cog| {
        cap_points(4100, cog)
            .into_iter()
            .map(|v| v.extend(height))
            .collect::<Vec<_>>()
    };
    let profiles = vec![ring(0., false), ring(1., true), ring(2., false)];
    Primitive::Loft {
        profiles: profiles.clone(),
    }
    .preflight_detailed()
    .unwrap();
    for end in [0, 2] {
        let mut p = profiles.clone();
        p[end] = ring(end as f32, true);
        let shape = Primitive::Loft {
            profiles: p.clone(),
        };
        let issue = shape.preflight_detailed().unwrap_err();
        assert_eq!(issue.path, format!("/profiles/{end}"));
        let graph = GeoNodeGraph {
            nodes: vec![forge_geom::GeoNode::Loft { profiles: p }],
            output: 0,
        };
        let err = graph.preflight_detailed().unwrap_err();
        assert_eq!(err.code, "graph.clip_limit");
        assert_eq!(err.path, format!("/nodes/0/profiles/{end}"));
    }
}
