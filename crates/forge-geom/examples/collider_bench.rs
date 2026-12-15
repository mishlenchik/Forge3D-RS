//! Run in release mode. Pass --stress to also exercise the dynamic work
//! limit and the suggested shorter replay. This deliberately visits hundreds
//! of millions of candidates; no such workload runs in normal tests.
use forge_core::{
    KernelSuggestion, Mesh, Part, PhysicsSimConfig, Scene, SceneBody, Transform, Vec3,
};
use forge_geom::{preflight_scene_motion_detailed, simulate_scene_motion_detailed, Primitive};
use std::time::Instant;

fn grid() -> Mesh {
    const N: u32 = 64;
    let mut mesh = Mesh::default();
    for z in 0..=N {
        for x in 0..=N {
            let f = |i| 2. * i as f32 / N as f32 - 1.;
            mesh.positions.push(Vec3::new(f(x), 0., f(z)));
            let a = z * (N + 1) + x;
            if x < N && z < N {
                mesh.faces
                    .extend([vec![a, a + N + 1, a + 1], vec![a + 1, a + N + 1, a + N + 2]]);
            }
        }
    }
    mesh
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let stress = match std::env::args().nth(1).as_deref() {
        None => false,
        Some("--stress") => true,
        _ => return Err("usage: collider_bench [--stress]".into()),
    };
    let cfg = PhysicsSimConfig {
        gravity_m_s2: Vec3::ZERO,
        substeps: 1,
        iterations: 2,
        ..Default::default()
    };
    let bodies = [SceneBody::rigid("box")];
    let collider = Some("platform");
    let mut scene = Scene {
        parts: vec![
            Part {
                id: "box".into(),
                mesh: Primitive::Box {
                    size: Vec3::splat(0.2),
                }
                .evaluate_detailed()?,
                transform: Transform {
                    translation: Vec3::Y,
                    ..Default::default()
                },
                ..Default::default()
            },
            Part {
                id: "platform".into(),
                ..Default::default()
            },
        ],
        ..Default::default()
    };
    let plane = grid();
    let repeated = Mesh {
        positions: vec![Vec3::new(-1., 0., -1.), Vec3::Z, Vec3::new(1., 0., -1.)],
        faces: vec![vec![0, 1, 2]; plane.triangle_count()],
        ..Default::default()
    };
    for (case, mesh) in [("grid", plane), ("coincident", repeated)] {
        let triangles = mesh.triangle_count();
        scene.parts[1].mesh = mesh;
        let mut samples = vec![];
        for _ in 0..7 {
            let mut copy = scene.clone();
            let start = Instant::now();
            let result =
                simulate_scene_motion_detailed(&mut copy, &bodies, 64, &cfg, collider, &[])?;
            samples.push(start.elapsed());
            assert_eq!(result.proxy_contacts, 0);
            assert_eq!(copy.parts[0].transform.translation, Vec3::Y);
        }
        samples.sort_unstable();
        println!(
            "{case} triangles={triangles} steps=64 prepare+solve_median={:?}",
            samples[samples.len() / 2]
        );
    }
    if !stress {
        return Ok(());
    }

    // Touching but not penetrating. All lower supports must visit every
    // coincident candidate; zero reported contacts does not mean zero work.
    scene.parts[1].transform.translation.y = 0.9;
    let original = scene.clone();
    let steps = 4096;
    let forecast = preflight_scene_motion_detailed(&scene, &bodies, steps, &cfg, collider, &[])?;
    let error = simulate_scene_motion_detailed(&mut scene, &bodies, steps, &cfg, collider, &[])
        .unwrap_err();
    assert!(
        scene == original,
        "the failed solver published a partial scene"
    );
    assert_eq!(error.code, "simulation.dynamic_work_limit");
    assert_eq!(error.limit, Some(forecast.work_limit));
    assert!(error.requested.is_some_and(|n| n > forecast.work_limit));
    println!(
        "fixed={} rollback=ok error={}",
        forecast.minimum_work_units,
        serde_json::to_string(&error)?
    );
    let Some(KernelSuggestion::Integer(n)) = error
        .suggested_values
        .as_ref()
        .and_then(|v| v.get("/steps"))
    else {
        return Err("expected a shorter completed prefix".into());
    };
    let prefix = u32::try_from(*n)?;
    assert!((1..steps).contains(&prefix));
    let result = simulate_scene_motion_detailed(&mut scene, &bodies, prefix, &cfg, collider, &[])?;
    assert_eq!(result.steps, prefix);
    assert_eq!(result.proxy_contacts, 0);
    assert_eq!(scene.parts[0].transform.translation, Vec3::Y);
    assert!(scene.parts[1] == original.parts[1]);
    println!("replay={prefix} contacts=0");
    Ok(())
}
