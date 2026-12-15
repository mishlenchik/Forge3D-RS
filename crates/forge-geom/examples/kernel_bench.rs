//! Release workload for procedural generation, cloth, and shared-joint IK.
//! Run with cargo run --release -p forge-geom --example kernel_bench
use forge_core::{
    Bone, BonePose, IkChain, Mesh, Part, PhysicsSimConfig, Quat, Scene, SceneBody, SceneBodyKind,
    Skeleton, Transform, Vec3,
};
use forge_geom::{
    preflight_scene_motion, simulate_scene_bodies, solve_ik_chains, GeoNode, GeoNodeGraph,
    Primitive,
};
use std::{hint::black_box, time::Instant};

fn city() -> GeoNodeGraph {
    GeoNodeGraph {
        nodes: vec![
            GeoNode::Primitive {
                primitive: Primitive::Box {
                    size: Vec3::new(5., 3., 5.),
                },
            },
            GeoNode::City {
                input: 0,
                grid: [64, 64],
                spacing: [9., 9.],
                floors: [1, 18],
                seed: 38,
            },
            GeoNode::Terrain {
                size: [580., 580.],
                cells: [128, 128],
                frequency: 0.01,
                amplitude: 4.,
                octaves: 5,
                seed: 1,
            },
            GeoNode::Primitive {
                primitive: Primitive::Cone {
                    top_radius: 0.,
                    radius: 0.35,
                    height: 2.,
                    segments: 8,
                },
            },
            GeoNode::Scatter {
                surface: 2,
                instance: 3,
                count: 4096,
                min_distance: 1.2,
                slope_deg: [0., 30.],
                curvature_deg: [0., 35.],
                align_to_normal: true,
                seed: 19,
            },
            GeoNode::Join {
                inputs: vec![1, 2, 4],
            },
        ],
        output: 5,
    }
}

fn cloth(n: u32) -> (Scene, SceneBody) {
    let mut mesh = Mesh::default();
    for z in 0..=n {
        for x in 0..=n {
            mesh.positions
                .push(Vec3::new(x as f32 / n as f32, 1.4, z as f32 / n as f32));
            if z < n && x < n {
                let i = z * (n + 1) + x;
                mesh.faces.push(vec![i, i + n + 1, i + n + 2, i + 1]);
            }
        }
    }
    let scene = Scene {
        parts: vec![Part {
            id: "cloth".into(),
            mesh,
            ..Default::default()
        }],
        ..Default::default()
    };
    let spec = SceneBody {
        kind: SceneBodyKind::Cloth,
        pinned_vertices: vec![0, n],
        ..SceneBody::rigid("cloth")
    };
    (scene, spec)
}

fn rig() -> (Skeleton, [IkChain; 2]) {
    let bone = |id: &str, parent: Option<usize>, translation: Vec3| Bone {
        name: id.into(),
        parent,
        bind: Transform {
            translation,
            ..Default::default()
        },
        limits: None,
    };
    let s = Skeleton {
        bones: vec![
            bone("base", None, Vec3::ZERO),
            bone("x", Some(0), Vec3::X),
            bone("y", Some(0), Vec3::Y),
        ],
    };
    let request = |id: &str| IkChain {
        bones: vec!["base".into(), id.into()],
        target: Vec3::ZERO,
        pole: None,
        tolerance_m: 1e-5,
        iterations: 32,
    };
    (s, [request("x"), request("y")])
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let graph = city();
    let json = serde_json::to_string(&graph)?;
    let start = Instant::now();
    for _ in 0..1_000 {
        black_box(black_box(&graph).preflight()?);
    }
    let per_forecast = start.elapsed() / 1_000;
    let forecast = graph.preflight_detailed()?;
    println!(
        "forecast nodes={} triangles={}..={} peak_units={}..={} per_call={per_forecast:?}",
        forecast.node_count,
        forecast.output.triangles.min,
        forecast.output.triangles.max,
        forecast.peak_live_units.min,
        forecast.peak_live_units.max
    );
    let start = Instant::now();
    let built = serde_json::from_str::<GeoNodeGraph>(&json)?.evaluate()?;
    let time = start.elapsed();
    assert_eq!(built, graph.evaluate()?);
    assert_eq!(forecast.output.triangles.min, built.triangle_count() as u64);
    assert_eq!(forecast.output.triangles.max, built.triangle_count() as u64);
    let vertices = forecast.output.vertices;
    assert!((vertices.min..=vertices.max).contains(&(built.positions.len() as u64)));
    println!(
        "graph bytes={} vertices={} triangles={} parse+evaluate={time:?} replay=identical",
        json.len(),
        built.positions.len(),
        built.triangle_count()
    );
    let n = 24;
    let (mut scene, body) = cloth(n);
    let original = scene.parts[0].mesh.positions.clone();
    let mut cfg = PhysicsSimConfig::default();
    cfg.spring.stiffness_n_m = 8000.;
    cfg.spring.damping_ns_m = 0.011;
    let start = Instant::now();
    let estimate =
        preflight_scene_motion(&scene, std::slice::from_ref(&body), 120, &cfg, None, &[])?;
    println!(
        "simulation forecast min_work={} limit={} substeps={} setup={:?}",
        estimate.minimum_work_units,
        estimate.work_limit,
        estimate.substeps,
        start.elapsed()
    );
    let start = Instant::now();
    let report = simulate_scene_bodies(&mut scene, &[body], 120, &cfg, None)?;
    let time = start.elapsed();
    for i in [0, n as usize] {
        assert_eq!(original[i], scene.parts[0].mesh.positions[i]);
    }
    assert!(report.minimum_z_m >= 0.);
    assert_eq!(report.substeps, estimate.substeps);
    println!(
        "cloth particles={} frames={} substeps={} max_strain={:.6} total={time:?} per_frame={:?}",
        original.len(),
        report.steps,
        report.substeps,
        report.max_strain,
        time / report.steps
    );
    let (s, mut goals) = rig();
    let mut max_error = 0f32;
    let start = Instant::now();
    for i in 0..1000 {
        let t = i as f32 / 1000.;
        let q = Quat::from_rotation_z(1.2 * t) * Quat::from_rotation_x(0.6 * t);
        goals[0].target = q * Vec3::X;
        goals[1].target = q * Vec3::Y;
        let solution = solve_ik_chains(black_box(&s), &goals, &BonePose::new())?;
        assert!(solution.converged);
        for &e in solution.residuals_m.values() {
            max_error = max_error.max(e);
        }
    }
    println!(
        "ik solves=1000 max_error_m={max_error:.8} per_solve={:?}",
        start.elapsed() / 1000
    );
    Ok(())
}
