//! Release workload for procedural generation, cloth, animation, and shared-joint IK.
//! Run with cargo run --release -p forge-geom --example kernel_bench
use forge_core::{
    AnimationCurve, AnimationCurveBinding, AnimationCurveChannel, Axis3, Bone, BonePose,
    CurveInterpolation, CurveKey, IkChain, Mesh, Part, PhysicsSimConfig, Quat, Scene, SceneBody,
    SceneBodyKind, Skeleton, Transform, Vec2, Vec3,
};
use forge_geom::{
    diagnostics, evaluate_fcurve, preflight_scene_motion, primitive, simulate_scene_bodies,
    simulate_scene_motion, solve_ik_chains, GeoNode, GeoNodeGraph, Primitive,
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

fn playback() -> forge_core::Result<()> {
    let mut scene = Scene {
        parts: vec![Part {
            id: "target".into(),
            mesh: primitive(&Primitive::Box { size: Vec3::ONE })?,
            transform: Transform {
                translation: Vec3::Y * 2.,
                ..Default::default()
            },
            ..Default::default()
        }],
        ..Default::default()
    };
    let bodies = [SceneBody::rigid("target")];
    let keys = (0..4096)
        .map(|i| CurveKey {
            time_s: i as f32 / 60.,
            value: (i as f32 * 0.003).sin() * 0.1,
            interpolation: CurveInterpolation::Bezier,
            in_handle: None,
            out_handle: None,
        })
        .collect();
    let bindings = [AnimationCurveBinding {
        target: "target".into(),
        channel: AnimationCurveChannel::Translation { axis: Axis3::X },
        curve: AnimationCurve {
            keys,
            modifiers: vec![],
        },
    }];
    let cfg = PhysicsSimConfig::default();
    let forecast = preflight_scene_motion(&scene, &bodies, 1600, &cfg, None, &bindings)?;
    let start = Instant::now();
    let report =
        simulate_scene_motion(&mut scene, &bodies, 1600, &cfg, None, black_box(&bindings))?;
    let time = start.elapsed();
    let center = report.bodies[0].center_m.x;
    let curve = &bindings[0].curve;
    let expected = evaluate_fcurve(curve, report.steps as f32 * cfg.timestep_s)?;
    assert!((center - expected).abs() < 1e-6);
    assert_eq!(report.substeps, forecast.substeps);
    println!(
        "playback keys={} substeps={} min_work={} end_x_m={center:.8} total={time:?}",
        curve.keys.len(),
        report.substeps,
        forecast.minimum_work_units
    );
    Ok(())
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

/// Geometric QA only: no parser, renderer, MCP or viewport startup.
fn audit() -> forge_core::Result<()> {
    let sphere = primitive(&Primitive::UvSphere {
        radius: 1.,
        segments: 96,
        rings: 48,
    })?;
    let mut scene = Scene {
        parts: vec![Part {
            id: "object".into(),
            transform: Transform {
                translation: Vec3::Y,
                ..Default::default()
            },
            mesh: sphere,
            ..Default::default()
        }],
        ..Default::default()
    };
    let run = |case: &str, scene: &Scene, expected: usize| -> forge_core::Result<()> {
        let report = diagnostics(scene, 1e-6)?;
        assert_eq!(report.triangles, expected);
        assert_eq!(report.non_manifold_edges, 0);
        assert_eq!(report.intersections, 0);
        let mut times = Vec::new();
        for _ in 0..9 {
            let start = Instant::now();
            let actual = diagnostics(black_box(scene), 1e-6)?;
            times.push(start.elapsed());
            assert_eq!(report, actual);
        }
        times.sort_unstable();
        println!("audit {case} triangles={expected} median={:?}", times[4]);
        Ok(())
    };
    run("sphere", &scene, 9024)?;

    // Interleaved grids share an OBB but no building occupies a street.
    let grid = GeoNodeGraph {
        nodes: vec![
            GeoNode::Primitive {
                primitive: Primitive::Box { size: Vec3::ONE },
            },
            GeoNode::City {
                input: 0,
                grid: [32, 32],
                spacing: [4., 4.],
                floors: [1, 1],
                seed: 0,
            },
        ],
        output: 1,
    }
    .evaluate()?;
    scene.parts.clear();
    for (id, x) in [("even", 0.), ("odd", 2.)] {
        scene.parts.push(Part {
            id: id.into(),
            mesh: grid.clone(),
            transform: Transform {
                translation: Vec3::X * x,
                ..Default::default()
            },
            ..Default::default()
        });
    }
    assert_eq!(diagnostics(&scene, 1e-6)?.floating_parts, 2);
    run("empty-streets", &scene, 24_576)
}

fn cap() -> Result<(), Box<dyn std::error::Error>> {
    const POINTS: usize = 4096;
    let profile = (0..POINTS)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / POINTS as f64;
            let radius = if i % 4 < 2 { 1.0 } else { 0.9 };
            Vec2::new((radius * a.cos()) as f32, (radius * a.sin()) as f32)
        })
        .collect();
    let p = Primitive::Sweep {
        profile,
        path: vec![Vec3::ZERO, Vec3::Z],
    };
    let start = Instant::now();
    let m = p.evaluate_detailed()?;
    let ms = start.elapsed().as_secs_f64() * 1000.;
    assert_eq!(m.triangle_count(), 4 * POINTS - 4);
    assert!(forge_geom::is_watertight(&m));
    assert_eq!(m, p.evaluate_detailed()?);
    println!(
        "sweep samples={POINTS} triangles={} build_ms={ms:.3} replay=exact",
        m.triangle_count()
    );
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    audit()?;
    cap()?;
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
    playback()?;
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
