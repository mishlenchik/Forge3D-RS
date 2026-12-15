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
