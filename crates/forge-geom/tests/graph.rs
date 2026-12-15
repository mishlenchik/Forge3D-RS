use forge_core::{Mesh, Vec3};
use forge_geom::{is_watertight, signed_volume, GeoNodeGraph};
use serde_json::{json, Value};

fn graph(nodes: Value) -> GeoNodeGraph {
    let output = nodes.as_array().unwrap().len() - 1;
    serde_json::from_value(json!({"nodes":nodes,"output":output})).unwrap()
}

fn cube() -> Value {
    json!({"type":"primitive","primitive":{"type":"box","size":[1,1,1]}})
}

fn field(amplitude: f32, seed: u32) -> Value {
    json!({"type":"terrain","size":[8,10],"cells":[12,10],"amplitude":amplitude,
           "frequency":0.4,"seed":seed})
}

fn solid(m: &Mesh) {
    assert!(is_watertight(m));
    assert!(signed_volume(m) > 0.);
    assert_eq!(m.normals.len(), m.positions.len());
    assert!(m.normals.iter().all(|n| n.is_normalized()));
}

#[test]
fn branching_csg_and_modifier_replay_does_not_mutate_shared_inputs() {
    let mut g = graph(json!([
        cube(),
        {"type":"transform","input":0,"transform":{"translation":[0.75,0,0]}},
        {"type":"boolean","left":0,"right":1,"op":"union"},
        {"type":"transform","input":0,"transform":{"scale":[0.25,2,0.25]}},
        {"type":"boolean","left":2,"right":3,"op":"difference"},
        {"type":"modifier","input":4,"modifier":{"type":"weighted_normals"}},
    ]));
    let saved = serde_json::to_vec(&g).unwrap();
    let result = g.evaluate().unwrap();
    solid(&result);
    assert!((signed_volume(&result) - 1.6875).abs() < 1e-5);
    assert_eq!(saved, serde_json::to_vec(&g).unwrap());
    assert_eq!(
        result,
        serde_json::from_slice::<GeoNodeGraph>(&saved)
            .unwrap()
            .evaluate()
            .unwrap()
    );
    g.output = 0;
    assert!((signed_volume(&g.evaluate().unwrap()) - 1.).abs() < 1e-5);
}

#[test]
fn transformed_copies_preserve_winding_normals_uvs_and_fan_diagonal() {
    let g = graph(json!([
        cube(),
        {"type":"modifier","input":0,"modifier":{"type":"unwrap","mode":"box"}},
        {"type":"transform","input":1,
         "transform":{"scale":[-1,2,1],"translation":[3,0,0],"rotation_deg":[0,0,90]}},
        {"type":"join","inputs":[1,2]}
    ]));
    let result = g.evaluate().unwrap();
    solid(&result);
    assert!((signed_volume(&result) - 3.).abs() < 1e-5);
    assert_eq!(result.uvs.len(), result.positions.len());
    for t in result.triangles() {
        let [a, b, c] = t.map(|i| result.positions[i as usize]);
        assert!((b - a).cross(c - a).dot(result.normals[t[0] as usize]) > 0.);
    }
}

#[test]
fn recursive_city_and_terrain_are_deterministic_and_seed_local() {
    let grammar = graph(json!([
        cube(),
        {"type":"recursive","input":0,"depth":3,"branches":[
            {"translation":[-1,1,0],"scale":[0.5,0.5,0.5]},
            {"translation":[1,1,0],"scale":[0.5,0.5,0.5]}],"include_intermediate":true}
    ]));
    let tree = grammar.evaluate().unwrap();
    assert_eq!(tree.triangle_count(), 15 * 12);
    solid(&tree);
    let city = graph(json!([cube(),
        {"type":"city","input":0,"grid":[6,3],"spacing":[2,2],"floors":[2,5],"seed":5}
    ]))
    .evaluate()
    .unwrap();
    solid(&city);
    assert_eq!(city.triangle_count(), 18 * 12);
    assert_eq!(city.bounds().unwrap().min.y, 0.);
    assert_eq!(city.bounds().unwrap().size().x, 11.);
    assert!((2. ..=5.).contains(&city.bounds().unwrap().max.y));
    let terrain = graph(json!([field(1., 17)])).evaluate().unwrap();
    solid(&terrain);
    assert_eq!(
        terrain,
        graph(json!([cube(), field(1., 17)])).evaluate().unwrap()
    );
    assert_ne!(terrain, graph(json!([field(1., 18)])).evaluate().unwrap());
}

#[test]
fn scatter_respects_poisson_spacing_face_slope_and_curvature_in_world_metres() {
    let mut nodes = json!([
        field(0.,7), cube(),
        {"type":"scatter","surface":0,"instance":1,"count":24,"min_distance":0.8,
         "slope_deg":[0,1],"curvature_deg":[0,1],"align_to_normal":true,"seed":901}
    ]);
    let result = graph(nodes.clone()).evaluate().unwrap();
    assert_eq!(result, graph(nodes.clone()).evaluate().unwrap());
    let anchors: Vec<_> = result
        .positions
        .as_chunks::<24>()
        .0
        .iter()
        .map(|p| {
            forge_core::Aabb::from_points(p.iter().copied())
                .unwrap()
                .center()
        })
        .collect();
    assert_eq!(anchors.len(), 24);
    for (i, &a) in anchors.iter().enumerate() {
        assert_eq!(a.y, 0.);
        assert!(a.x.abs() < 4. && a.z.abs() < 5.);
        assert!(anchors[..i].iter().all(|&b| a.distance(b) >= 0.79999));
    }
    nodes[2]["slope_deg"] = json!([10, 70]);
    assert!(graph(nodes.clone()).evaluate().is_err());
    nodes[2]["slope_deg"] = json!([0, 1]);
    nodes[2]["curvature_deg"] = json!([20, 50]);
    assert!(graph(nodes.clone()).evaluate().is_err());
    nodes[2]["curvature_deg"] = json!([0, 180]);
    nodes[2]["min_distance"] = json!(100);
    assert!(graph(nodes)
        .evaluate()
        .unwrap_err()
        .0
        .contains("scatter packed"));
}

#[test]
fn curved_sweep_and_corresponding_profile_loft_close() {
    let sweep = graph(json!([{
        "type":"spline_sweep","profile":[[-0.05,-0.05],[0.05,-0.05],[0.05,0.05],[-0.05,0.05]],
        "path":[[0,0,0],[0,1,0],[0.5,2,0]],"subdivisions":4
    }]))
    .evaluate()
    .unwrap();
    solid(&sweep);
    assert_eq!(sweep.triangle_count(), 8 * 4 * 2 + 4);
    let loft = graph(json!([{"type":"loft","profiles":[
        [[0,0,0],[1,0,0],[0,0,1]],[[0,2,0],[0.8,2,0],[0,2,0.8]]
    ]}]))
    .evaluate()
    .unwrap();
    solid(&loft);
    assert_eq!(loft.triangle_count(), 8);
}

#[test]
fn invalid_graphs_fail_with_context_before_budget_exhaustion() {
    for nodes in [
        json!([{"type":"join","inputs":[0]}]),
        json!([cube(),{"type":"join","inputs":[]}]),
        json!([cube(),{"type":"transform","input":0,"transform":{"scale":[1,0,1]}}]),
        json!([cube(),{"type":"recursive","input":0,"depth":24,"branches":[{},{}]}]),
        json!([cube(),{"type":"city","input":0,"grid":[4294967295u32,4294967295u32],"spacing":[1,1],"floors":[1,2]}]),
        json!([{"type":"terrain","size":[1,2],"cells":[1,513],"amplitude":1,"frequency":1}]),
    ] {
        assert!(graph(nodes).evaluate().is_err());
    }
    let mut disconnected = graph(json!([cube(),{"type":"join","inputs":[3]}]));
    disconnected.output = 0;
    assert!(disconnected.evaluate().unwrap_err().0.contains("node 1"));
    let mut g = graph(json!([cube()]));
    g.output = 1;
    assert!(g.evaluate().is_err());
    assert!(serde_json::from_value::<GeoNodeGraph>(
        json!({"nodes":[{"type":"join","inputs":[0],"typo":0}],"output":0})
    )
    .is_err());
    assert!(
        serde_json::from_value::<GeoNodeGraph>(json!({"nodes":[],"output":0,"file":"x"})).is_err()
    );
    assert_eq!(
        graph(json!([cube()]))
            .evaluate()
            .unwrap()
            .bounds()
            .unwrap()
            .size(),
        Vec3::ONE
    );
}

fn check_estimate(g: GeoNodeGraph) -> Mesh {
    let saved = serde_json::to_vec(&g).unwrap();
    let report = g.preflight().unwrap();
    assert_eq!(g.preflight_detailed().unwrap(), report);
    assert_eq!(serde_json::to_vec(&g).unwrap(), saved);
    let m = g.evaluate().unwrap_or_else(|e| panic!("{g:?} {e}"));
    let size = report.output;
    for (b, n) in [
        (size.vertices, m.positions.len()),
        (size.faces, m.faces.len()),
        (size.corners, m.faces.iter().map(Vec::len).sum()),
        (size.triangles, m.triangle_count()),
    ] {
        assert!(
            (b.min..=b.max).contains(&(n as u64)),
            "{g:?} actual {n}, estimate {b:?}"
        );
    }
    assert!(report.peak_live_units.min <= report.work_units.min);
    assert!(report.peak_live_units.max <= report.work_units.max);
    m
}

#[test]
fn read_only_graph_estimate_counts_shared_inputs_and_last_use_exactly() {
    let g = graph(json!([
        cube(),{"type":"city","input":0,"grid":[2,3],"spacing":[3,4],"floors":[1,8]},cube(),
        {"type":"transform","input":1,"transform":{"translation":[1,1,1]}},
        {"type":"join","inputs":[0,3,0]}
    ]));
    let report = g.preflight().unwrap();
    assert_eq!(report.unused_nodes, [2]);
    assert!(report.deferred_nodes.is_empty());
    assert_eq!(report.output.triangles.min, 96);
    assert_eq!(report.output.triangles.max, 96);
    assert_eq!((report.work_units.min, report.work_units.max), (1056, 1056));
    assert_eq!(
        (report.peak_live_units.min, report.peak_live_units.max),
        (720, 720)
    );
    let wire = serde_json::to_value(&report).unwrap();
    assert_eq!(wire["limits"]["vertices_per_mesh"], 1_000_000);
    assert_eq!(wire["limits"]["work_units"], 24_000_000);
    check_estimate(g.clone());

    let mut before = g;
    before.output = 0;
    let report = before.preflight().unwrap();
    assert_eq!(report.unused_nodes, [1, 2, 3, 4]);
    assert_eq!(report.work_units.min, 1056);
    assert_eq!(check_estimate(before).triangle_count(), 12);
}

#[test]
fn graph_estimate_brackets_generated_meshes_including_clipping_and_seams() {
    for p in [
        json!({"type":"box","size":[1,2,3]}),
        json!({"type":"icosphere","radius":0.4,"subdivisions":2}),
        json!({"type":"uv_sphere","radius":1,"segments":6,"rings":2}),
        json!({"type":"cylinder","height":2,"radius":1,"segments":12}),
        json!({"type":"cone","height":1,"radius":1,"top_radius":0,"segments":9}),
        json!({"type":"cone","height":1,"radius":1,"top_radius":0.1,"segments":11}),
        json!({"type":"torus","major_radius":2,"minor_radius":0.5,"segments":12,"sides":8}),
        json!({"type":"lathe","profile":[[0,-1],[0.2,-0.5],[0.3,0.5],[0,1]],"segments":6}),
        json!({"type":"lathe_open","profile":[[1,0],[0.7,1],[1,2]],"segments":12}),
        json!({"type":"sweep","profile":[[0,0],[1,0],[0.4,0.4],[0,1]],"path":[[0,0,0],[0,1,0]]}),
        json!({"type":"loft","profiles":[[[0,0,0],[1,0,0],[0,0,1]],[[0,2,0],[1,2,0],[0,2,1]]]}),
    ] {
        let g = graph(json!([{"type":"primitive","primitive":p}]));
        let triangles = g.preflight().unwrap().output.triangles;
        assert_eq!(triangles.min, triangles.max);
        check_estimate(g);
    }
    check_estimate(graph(json!([
        field(0.5,42),cube(),
        {"type":"scatter","surface":0,"instance":1,"count":4,"min_distance":1},
        {"type":"join","inputs":[0,2]}
    ])));
    for modifier in [
        json!({"type":"normals","mode":"flat"}),
        json!({"type":"weighted_normals"}),
        json!({"type":"unwrap","mode":"box"}),
        json!({"type":"catmull_clark","levels":2}),
        json!({"type":"array","count":4,"offset":[1,0,0]}),
        json!({"type":"solidify","thickness":0.03}),
        json!({"type":"bevel","width":0.03}),
        json!({"type":"noise","amplitude":0.01,"frequency":2}),
        json!({"type":"inset","amount":0.03,"faces":[0]}),
    ] {
        check_estimate(graph(
            json!([cube(),{"type":"modifier","input":0,"modifier":modifier}]),
        ));
    }
}

#[test]
fn impossible_work_and_fanout_fail_before_running_any_producer() {
    // A path reversal is a geometric failure. The later static budget error
    // must win, proving that the evaluator never started the sweep.
    let g = graph(json!([
        {"type":"primitive","primitive":{"type":"sweep","profile":[[0,0],[1,0],[0,1]],
          "path":[[0,0,0],[0,1,0],[0,0,0]]}},
        cube(),{"type":"city","input":1,"grid":[256,256],"spacing":[1,1],"floors":[1,2]}
    ]));
    let err = g.preflight_detailed().unwrap_err();
    assert_eq!(
        (err.code, err.path.as_str()),
        ("graph.vertex_limit", "/nodes/2/grid")
    );
    assert_eq!(
        (err.requested, err.limit),
        (Some(1_572_864), Some(1_000_000))
    );
    assert_eq!(g.evaluate().unwrap_err().0, err.to_string());
    let mut value = json!([cube()]);
    for _ in 0..13 {
        value.as_array_mut().unwrap().push(json!({
            "type":"city","input":0,"grid":[200,200],"spacing":[1,1],"floors":[1,1]
        }));
    }
    let err = graph(value).preflight_detailed().unwrap_err();
    assert_eq!(
        (err.code, err.path.as_str()),
        ("graph.work_limit", "/nodes/13")
    );
    assert_eq!(err.requested, Some(24_960_048));
    let branches = vec![json!({}); 32];
    let err = graph(json!([cube(),{"type":"recursive","input":0,"depth":24,"branches":branches}]))
        .preflight_detailed()
        .unwrap_err();
    assert_eq!(err.requested, Some(u64::MAX));
    assert_eq!(err.limit, Some(100_000));
}

#[test]
fn typed_graph_errors_target_correctable_input_and_defer_real_geometry() {
    for (nodes, path) in [
        (
            json!([cube(),{"type":"join","inputs":[0,1]}]),
            "/nodes/1/inputs/1",
        ),
        (
            json!([cube(),{"type":"boolean","left":0,"right":4,"op":"union"}]),
            "/nodes/1/right",
        ),
        (
            json!([cube(),{"type":"scatter","surface":0,"instance":1,"count":4,"min_distance":1}]),
            "/nodes/1/instance",
        ),
        (
            json!([cube(),{"type":"recursive","input":0,"depth":3,"branches":[{},{"scale":[0,1,0]}]}]),
            "/nodes/1/branches/1",
        ),
        (
            json!([{"type":"primitive","primitive":{"type":"icosphere","radius":1,"subdivisions":20}}]),
            "/nodes/0/primitive/subdivisions",
        ),
        (
            json!([{"type":"primitive","primitive":{"type":"uv_sphere","radius":1,"segments":1024,"rings":1024}}]),
            "/nodes/0/primitive/rings",
        ),
        (
            json!([cube(),{"type":"modifier","input":0,"modifier":{"type":"array","count":10001,"offset":[1,1,1]}}]),
            "/nodes/1/modifier/count",
        ),
    ] {
        let g = graph(nodes);
        let error = g.preflight_detailed().unwrap_err();
        assert_eq!(error.path, path);
        assert!(!error.hint.is_empty());
        assert_eq!(g.preflight().unwrap_err().0, error.to_string());
        assert!(serde_json::to_value(&g).unwrap().pointer(path).is_some());
    }
    let g = graph(json!([
        cube(),{"type":"modifier","modifier":{"type":"weighted_normals"},"input":0},
        {"type":"city","input":1,"grid":[250,200],"spacing":[1,1],"floors":[1,1]}
    ]));
    assert_eq!(g.preflight().unwrap().deferred_nodes, [1, 2]);
    let err = g.evaluate().unwrap_err().0;
    assert!(
        err.contains("[graph.vertex_limit] /nodes/2/grid") && err.contains("1200000"),
        "{err}"
    );
}

fn runtime_error(nodes: Value, code: &str, path: &str) -> forge_geom::KernelDiagnostic {
    let g = graph(nodes);
    let before = serde_json::to_value(&g).unwrap();
    g.preflight_detailed().unwrap();
    let error = g.evaluate_detailed().unwrap_err();
    assert_eq!(error.code, code, "{error}");
    assert_eq!(error.path, path, "{error}");
    assert!(before.pointer(path).is_some());
    assert_eq!(g.evaluate().unwrap_err().0, error.to_string());
    assert_eq!(serde_json::to_value(&g).unwrap(), before);
    error
}

#[test]
fn dynamic_csg_errors_address_the_operand_or_empty_operation_without_changing_set_semantics() {
    let mut nodes = json!([cube(),
        {"type":"transform","input":0,"transform":{"translation":[3,0,0]}},
        {"type":"boolean","left":0,"right":1,"op":"intersect"}
    ]);
    let empty = runtime_error(nodes.clone(), "graph.csg_empty", "/nodes/2/op");
    assert!(empty.hint.contains("2 m gap on X"));
    assert!(empty.requested.is_none() && empty.limit.is_none());
    assert!(serde_json::to_value(&empty)
        .unwrap()
        .get("suggested_values")
        .is_none());
    let mut inputs = graph(nodes.clone());
    inputs.nodes.pop();
    inputs.output = 1;
    let right = inputs.evaluate_detailed().unwrap();
    inputs.output = 0;
    let left = inputs.evaluate_detailed().unwrap();
    assert_eq!(
        forge_geom::boolean(&left, &right, forge_geom::BooleanOp::Intersect).unwrap(),
        Mesh::default()
    );
    nodes[2]["op"] = json!("difference");
    nodes[2]["right"] = json!(0);
    let difference = runtime_error(nodes.clone(), "graph.csg_empty", "/nodes/2/op");
    assert!(difference.hint.contains("cutter"));
    nodes[1] = json!({"type":"primitive","primitive":{"type":"lathe_open",
         "profile":[[0.5,-0.5],[0.5,0.5]],"segments":8}});
    for (side, other) in [("left", "right"), ("right", "left")] {
        nodes[2][side] = json!(1);
        nodes[2][other] = json!(0);
        let issue = runtime_error(
            nodes.clone(),
            "graph.csg_operand",
            &format!("/nodes/2/{side}"),
        );
        assert!(issue.message.contains("closed solids"));
    }
    nodes[1] = json!({"type":"transform","input":0,"transform":{"translation":[1,1,1]}});
    nodes[2]["op"] = json!("union");
    runtime_error(nodes, "graph.csg_operation", "/nodes/2/op");
}

#[test]
fn scatter_recommends_filters_that_include_a_real_face_not_independent_extrema() {
    let mut nodes = json!([cube(),{"type":"scatter","surface":0,"instance":0,
        "count":1,"min_distance":0.25,"slope_deg":[20,40],"curvature_deg":[20,40]}]);
    let both = runtime_error(nodes.clone(), "graph.scatter_filters", "/nodes/1");
    assert!(both.hint.contains("slope_deg to [0, 40]"));
    assert!(both.hint.contains("curvature_deg to [20, 90]"));
    let mounted = both.clone().under("/graph").under("/commands/3");
    assert_eq!(mounted.path, "/commands/3/graph/nodes/1");
    let json = serde_json::to_value(&mounted).unwrap();
    assert_eq!(
        json["suggested_values"],
        json!({
            "/commands/3/graph/nodes/1/slope_deg":[0,40],
            "/commands/3/graph/nodes/1/curvature_deg":[20,90]
        })
    );
    let mut command = json!({"commands":[null,null,null,{"graph":{"nodes":nodes,"output":1}}]});
    for (path, value) in json["suggested_values"].as_object().unwrap() {
        *command.pointer_mut(path).unwrap() = value.clone();
    }
    let fixed: GeoNodeGraph =
        serde_json::from_value(command["commands"][3]["graph"].clone()).unwrap();
    assert_eq!(fixed.evaluate_detailed().unwrap().triangle_count(), 12);
    nodes[1]["slope_deg"] = json!([0, 40]);
    let curve = runtime_error(
        nodes.clone(),
        "graph.scatter_curvature",
        "/nodes/1/curvature_deg",
    );
    assert!(curve.hint.contains("[20, 90]"));
    nodes[1]["curvature_deg"] = json!([20, 90]);
    nodes[1]["slope_deg"] = json!([20, 40]);
    let slope = runtime_error(nodes.clone(), "graph.scatter_slope", "/nodes/1/slope_deg");
    assert!(slope.hint.contains("[0, 40]"));
    nodes[1]["slope_deg"] = json!([0, 40]);
    assert_eq!(
        graph(nodes.clone())
            .evaluate_detailed()
            .unwrap()
            .triangle_count(),
        12
    );
    nodes[1]["min_distance"] = json!(1e-20);
    runtime_error(nodes, "graph.scatter_precision", "/nodes/1/min_distance");

    // A flat terrain has vertical walls and locally flat patches, but no
    // single triangle satisfying both filters. One adjustment must suffice.
    let mut nodes = json!([field(0.,7),cube(),{"type":"scatter","surface":0,"instance":1,
        "count":1,"min_distance":0.25,"slope_deg":[89,91],"curvature_deg":[0,5]}]);
    let issue = runtime_error(
        nodes.clone(),
        "graph.scatter_curvature",
        "/nodes/2/curvature_deg",
    );
    let values = serde_json::to_value(&issue).unwrap();
    assert_eq!(
        values["suggested_values"],
        json!({"/nodes/2/curvature_deg":[0,90]})
    );
    nodes[2]["curvature_deg"] = values["suggested_values"]["/nodes/2/curvature_deg"].clone();
    assert_eq!(
        graph(nodes).evaluate_detailed().unwrap().triangle_count(),
        12
    );
}

#[test]
fn scatter_packing_hints_replay_with_the_smaller_attempt_budget() {
    let mut packed_late = false;
    for seed in 0..40 {
        let mut nodes = json!([cube(),{"type":"scatter","surface":0,"instance":0,
            "count":32,"min_distance":0.76,"slope_deg":[0,0],"seed":seed}]);
        let error = graph(nodes.clone()).evaluate_detailed().unwrap_err();
        assert_eq!(error.code, "graph.scatter_packing");
        assert_eq!(error.path, "/nodes/1/count");
        // A sample count is not a proof of the physical packing limit.
        assert_eq!((error.requested, error.limit), (None, None));
        let report = serde_json::to_value(&error).unwrap();
        let suggested = report["suggested_values"]["/nodes/1/count"]
            .as_u64()
            .unwrap() as usize;
        let packed: usize = error
            .message
            .split("scatter packed ")
            .nth(1)
            .unwrap()
            .split_whitespace()
            .next()
            .unwrap()
            .parse()
            .unwrap();
        packed_late |= suggested < packed;
        nodes[1]["count"] = json!(suggested);
        assert_eq!(
            graph(nodes).evaluate_detailed().unwrap().triangle_count(),
            suggested * 12
        );
    }
    assert!(
        packed_late,
        "fixture needs an anchor accepted after its own smaller budget"
    );
}

#[test]
fn detailed_evaluation_keeps_static_and_deferred_budget_fields_intact() {
    let mut nodes = json!([cube(),
        {"type":"transform","input":0,"transform":{"translation":[3,0,0]}},
        {"type":"boolean","left":0,"right":1,"op":"union"},
        {"type":"city","input":2,"grid":[200,200],"spacing":[5,5],"floors":[1,1]}
    ]);
    let g = graph(nodes.clone());
    let error = g.evaluate_detailed().unwrap_err();
    assert!(g.preflight_detailed().is_ok());
    assert_eq!(
        serde_json::to_value(&error).unwrap()["suggested_values"]["/nodes/3/grid"],
        json!([144, 144])
    );
    assert_eq!(
        (error.code, error.path.as_str()),
        ("graph.vertex_limit", "/nodes/3/grid")
    );
    assert_eq!(
        (error.requested, error.limit),
        (Some(1_920_000), Some(1_000_000))
    );
    nodes[3]["input"] = json!(4);
    let invalid = graph(nodes);
    assert_eq!(
        invalid.evaluate_detailed().unwrap_err(),
        invalid.preflight_detailed().unwrap_err()
    );
}

#[test]
fn detailed_evaluation_preserves_dynamic_transform_and_sweep_paths() {
    runtime_error(
        json!([cube(),{"type":"transform","input":0,
        "transform":{"translation":[1e20,1e20,1e20]}}]),
        "graph.transform",
        "/nodes/1/transform",
    );
    runtime_error(
        json!([{"type":"primitive","primitive":{"type":"sweep",
        "profile":[[0,0],[1,0],[0,1]],"path":[[0,0,0],[0,1,0],[0,0,0]]}}]),
        "graph.sweep",
        "/nodes/0/primitive/path",
    );
}

fn replay_budget_edit(nodes: Value, path: &str) -> (Value, forge_geom::GeoGraphEstimate) {
    let g = graph(nodes);
    let e = g.preflight_detailed().unwrap_err();
    let mut wire = serde_json::to_value(&g).unwrap();
    let report = serde_json::to_value(&e).unwrap();
    let edit = report["suggested_values"][path].clone();
    assert!(!edit.is_null(), "{e}");
    *wire.pointer_mut(path).unwrap() = edit.clone();
    let fixed: GeoNodeGraph = serde_json::from_value(wire).unwrap();
    let counts = fixed.preflight_detailed().unwrap();
    assert!(counts.work_units.max <= counts.limits.work_units);
    assert!(counts.output.vertices.max <= counts.limits.vertices_per_mesh);
    assert!(counts.output.faces.max <= counts.limits.faces_per_mesh);
    assert!(counts.output.corners.max <= counts.limits.corners_per_mesh);
    (edit, counts)
}

#[test]
fn repeat_budget_edits_respect_mesh_work_and_shape_instead_of_only_copy_count() {
    for (grid, want) in [
        ([256, 256], [204, 204]),
        ([u32::MAX, 1], [41666, 1]),
        ([1, u32::MAX], [1, 41666]),
        ([512, 256], [288, 144]),
    ] {
        let (edit, _) = replay_budget_edit(
            json!([cube(),
                {"type":"city","input":0,"grid":grid,"spacing":[2,3],"floors":[1,7]}
            ]),
            "/nodes/1/grid",
        );
        assert_eq!(edit, json!(want));
    }
    let (depth, _) = replay_budget_edit(
        json!([cube(),
            {"type":"recursive","input":0,"branches":[{},{}],"depth":24,"include_intermediate":true}
        ]),
        "/nodes/1/depth",
    );
    assert_eq!(depth, 14);
    let (count, _) = replay_budget_edit(
        json!([cube(),
            {"type":"scatter","surface":0,"instance":0,"count":100001,"min_distance":0.005}
        ]),
        "/nodes/1/count",
    );
    assert_eq!(count, 41666);
    // A source with seam splits has only a three-vertex lower bound.
    // A copy limit based on that bound would be too high.
    let (count, _) = replay_budget_edit(
        json!([cube(),
            {"type":"modifier","input":0,"modifier":{"type":"weighted_normals"}},
            {"type":"scatter","surface":0,"instance":1,"count":100001,"min_distance":0.005}
        ]),
        "/nodes/2/count",
    );
    assert_eq!(count, 41666);

    let mut nodes = json!([cube()]);
    for _ in 0..13 {
        nodes.as_array_mut().unwrap().push(json!({
            "type":"city","input":0,"grid":[200,200],"spacing":[1,1],"floors":[1,1]
        }));
    }
    let (last, count) = replay_budget_edit(nodes, "/nodes/13/grid");
    assert_eq!(last, json!([141, 141]));
    assert_eq!(count.work_units.max, 23_994_336);
}

#[test]
fn no_unproven_repeat_edit_when_prior_uncertainty_already_spans_the_work_limit() {
    let mut nodes = json!([cube()]);
    for _ in 0..4 {
        nodes
            .as_array_mut()
            .unwrap()
            .push(json!({"type":"boolean","left":0,"right":0,"op":"union"}));
    }
    nodes.as_array_mut().unwrap().push(json!({
        "type":"city","input":0,"grid":[256,256],"spacing":[1,1],"floors":[1,7]
    }));
    let e = graph(nodes).preflight_detailed().unwrap_err();
    assert_eq!(e.code, "graph.vertex_limit");
    assert!(e.suggested_values.is_none());
}

#[path = "graph/profiles.rs"]
mod profiles;

#[path = "graph/primitives.rs"]
mod primitives;

#[path = "graph/modifiers.rs"]
mod modifiers;

#[path = "graph/clearance.rs"]
mod clearance;

#[path = "graph/triangle_limit.rs"]
mod triangle_limit;

#[path = "graph/arrays.rs"]
mod arrays;

#[path = "graph/extrusion.rs"]
mod extrusion;
