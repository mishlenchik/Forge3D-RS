use forge_core::*;
use forge_geom::*;
use std::collections::BTreeMap;
fn figure(mesh: Mesh) -> Scene {
    Scene {
        name: "test".into(),
        parts: vec![Part {
            id: "body".into(),
            mesh,
            ..Default::default()
        }],
        ..Default::default()
    }
}
fn limb() -> Mesh {
    let mut p = vec![];
    for i in 0..=32 {
        let h = (i as f32 - 16.) / 16.;
        let r = 0.19 - 0.06 * (-(h * 10.).powi(2)).exp();
        p.push(Vec2::new(r, h));
    }
    primitive(&Primitive::Lathe {
        profile: p,
        segments: 48,
    })
    .unwrap()
}
fn skeleton(n: usize) -> Skeleton {
    Skeleton {
        bones: (0..n)
            .map(|i| Bone {
                name: format!("joint_{i}"),
                parent: i.checked_sub(1),
                limits: None,
                bind: Transform {
                    translation: Vec3::Y * if i == 0 { -1. } else { 1. },
                    ..Default::default()
                },
            })
            .collect(),
    }
}
fn chain(n: usize, target: Vec3) -> IkChain {
    IkChain {
        bones: (0..n).map(|i| format!("joint_{i}")).collect(),
        target,
        pole: Some(Vec3::Z),
        tolerance_m: 1e-5,
        iterations: 128,
    }
}
#[test]
fn analysis_welds_seams_measures_triangle_clearance_and_normalizes_pivots() {
    let mesh = primitive(&Primitive::Box { size: Vec3::ONE }).unwrap();
    let mut scene = figure(mesh);
    scene.parts[0].transform.scale = Vec3::new(-2., 1., 0.5);
    scene.parts[0].transform.translation = Vec3::new(7., 3., 1.);
    let mut second = scene.parts[0].clone();
    second.id = "socket".into();
    second.parent = Some("body".into());
    second.transform = Transform {
        translation: Vec3::Y * 1.25,
        ..Default::default()
    };
    scene.parts.push(second);
    let mut normalized = normalize_imported_scene(&scene).unwrap();
    for p in &normalized.parts {
        assert_eq!(p.transform.scale, Vec3::ONE);
        assert_eq!(p.mesh.bounds().unwrap().center(), Vec3::ZERO);
        assert!(signed_volume(&p.mesh) > 0.);
    }
    let a = analyze_imported_mesh(&scene, None).unwrap();
    assert_eq!(a.facts.connected_shells, 2);
    assert_eq!(a.facts.clearances.len(), 1);
    assert!((a.facts.clearances[0].distance_m - 0.25).abs() < 1e-5);
    assert!(a.facts.wall_thickness.unwrap().valid_fraction > 0.98);
    assert!(a.semantic_tags.iter().any(|p| p.label == "joint_candidate"));
    normalized.parts[1].transform.translation = Vec3::Y * 0.9 + Vec3::X * 0.1;
    assert_eq!(
        analyze_imported_mesh(&normalized, None)
            .unwrap()
            .facts
            .clearances[0]
            .distance_m,
        0.
    );
}
#[test]
fn uv_union_is_not_sum_of_overlapping_charts() {
    let mut scene = figure(Mesh {
        positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
        faces: vec![vec![0, 1, 2]],
        uvs: vec![Vec2::ZERO, Vec2::X, Vec2::Y],
        ..Default::default()
    });
    let mut other = scene.parts[0].clone();
    other.id = "copy".into();
    other.transform.translation = Vec3::Z;
    scene.parts.push(other);
    let a = analyze_imported_mesh(&scene, None).unwrap();
    assert!((a.facts.uv_coverage.unwrap() - 0.5).abs() < 0.003);
    assert_eq!(a.facts.wall_thickness.unwrap().valid_rays, 0);
}
#[test]
fn retopo_watertight_shrinkwrapped_triple_rings_and_no_filled_handles() {
    let m = limb();
    let detected = detect_joint_centers(&m).unwrap();
    assert!(detected.iter().any(|x| x.y.abs() < 1e-5));
    let cfg = RetopoConfig {
        target_faces: 480,
        joint_loop_spacing_m: 0.035,
        ..Default::default()
    };
    let result = auto_retopology(&m, &[], &cfg).unwrap();
    let q = result.faces.iter().filter(|f| f.len() == 4).count();
    eprintln!(
        "limb before={} after={} quads={} ratio={:.6} detected={detected:?}",
        m.triangle_count(),
        result.faces.len(),
        q,
        signed_volume(&result) / signed_volume(&m)
    );
    assert!(is_watertight(&result));
    assert!(q * 10 > result.faces.len() * 8);
    assert!(result.faces.len() < m.triangle_count() / 2);
    let bvh = SculptBvh::new(&m).unwrap();
    assert!(result
        .positions
        .iter()
        .all(|p| bvh.closest(*p).unwrap().distance < 1e-5));
    for z in [-0.035f32, 0., 0.035] {
        let mut degree = vec![0; result.positions.len()];
        for f in &result.faces {
            for (&a, &b) in f.iter().zip(f.iter().cycle().skip(1)) {
                if [a, b]
                    .iter()
                    .all(|&i| (result.positions[i as usize].y - z).abs() < 1e-5)
                {
                    degree[a as usize] += 1;
                }
            }
        }
        assert!(degree.iter().filter(|&&x| x == 2).count() >= 6);
        assert!(degree.iter().all(|&x| x == 0 || x == 2));
    }
    let torus = primitive(&Primitive::Torus {
        major_radius: 1.,
        minor_radius: 0.2,
        segments: 48,
        sides: 20,
    })
    .unwrap();
    let torus = auto_retopology(&torus, &[], &cfg).unwrap();
    let t = HalfEdgeMesh::new(&torus).unwrap();
    assert!(t.closed());
    assert_eq!(
        t.mesh.positions.len() + t.mesh.faces.len(),
        t.half_edges.len() / 2
    );
}
#[test]
fn heat_and_geodesic_preserve_volume_under_bending() {
    let m = auto_retopology(
        &limb(),
        &[Vec3::ZERO],
        &RetopoConfig {
            target_faces: 800,
            ..Default::default()
        },
    )
    .unwrap();
    let s = skeleton(3);
    for method in [SkinningMethod::Geodesic, SkinningMethod::Heat] {
        let weights = auto_skin_mesh(
            &m,
            &s,
            &SkinningConfig {
                method,
                max_influences: 2,
                ..Default::default()
            },
        )
        .unwrap();
        assert!(weights
            .iter()
            .all(|w| (w.weights.iter().sum::<f32>() - 1.).abs() < 1e-6 && w.weights[2] == 0.));
        let blend = weights.iter().filter(|w| w.weights[1] > 0.1).count();
        assert!(blend > 8);
        let doc = RigDocument {
            scene: figure(m.clone()),
            skeleton: s.clone(),
            skins: BTreeMap::from([("body".into(), weights)]),
            ..Default::default()
        };
        let pose = BonePose::from([("joint_1".into(), Quat::from_rotation_z(0.8))]);
        let scene = skin_pose(&doc, &pose, SkinningMode::DualQuaternion).unwrap();
        let bent = &scene.parts[0].mesh;
        let ratio = signed_volume(bent) / signed_volume(&m);
        eprintln!("method={method:?} mixed={blend} bend=0.8rad volume_ratio={ratio:.6}");
        assert!(is_watertight(bent));
        assert!((0.92..1.08).contains(&ratio));
    }
}
#[test]
fn analytic_and_fabrik_reach_target_with_preserved_lengths() {
    for n in [3, 5] {
        let s = skeleton(n);
        let c = chain(n, Vec3::new(0.8, 0.45, 0.1));
        let delta = solve_ik(&s, &c, &BonePose::new()).unwrap();
        let mats = solve_fk(&s, &delta).unwrap();
        let err = mats[n - 1].w_axis.truncate().distance(c.target);
        eprintln!("links={} residual_m={err}", n - 1);
        assert!(err < 0.0001);
        for pair in mats.windows(2) {
            assert!((pair[0].w_axis.distance(pair[1].w_axis) - 1.).abs() < 1e-5)
        }
        let unreachable = chain(n, Vec3::X * 40.);
        let mats = solve_fk(&s, &solve_ik(&s, &unreachable, &BonePose::new()).unwrap()).unwrap();
        assert!((mats[0].w_axis.distance(mats[n - 1].w_axis) - (n - 1) as f32).abs() < 1e-5);
    }
}
#[test]
fn fcurve_deterministic_handles_cycles_noise_and_overlapping_drivers() {
    let blocked = action_envelope(0., 1., 1., 0., 0.12, 0.2).unwrap();
    let mut c = spline_blocking(&blocked, 0.).unwrap();
    assert_eq!(evaluate_fcurve(&blocked, 0.1).unwrap(), 0.);
    assert!(evaluate_fcurve(&c, 0.1).unwrap() < 0.);
    assert!(evaluate_fcurve(&c, 0.66).unwrap() > 1.);
    let delayed = spline_blocking(&blocked, 0.15).unwrap();
    assert_eq!(evaluate_fcurve(&delayed, 0.1).unwrap(), 0.);
    let ordinary = evaluate_fcurve(&c, 0.1).unwrap();
    c.keys[0].out_handle = Some(Vec2::new(0.001, 0.5));
    assert!(evaluate_fcurve(&c, 0.1).unwrap() > ordinary);
    c.modifiers.push(CurveModifier::Cycles {
        before: true,
        after: true,
    });
    assert!(
        (evaluate_fcurve(&c, 1.125).unwrap() - evaluate_fcurve(&c, -0.875).unwrap()).abs() < 1e-6
    );
    c.modifiers.push(CurveModifier::Noise {
        amplitude: 0.1,
        frequency_hz: 7.,
        seed: 99,
    });
    let values: Vec<_> = (0..100)
        .map(|i| evaluate_fcurve(&c, i as f32 * 0.01).unwrap().to_bits())
        .collect();
    for i in (0..100).rev() {
        assert_eq!(
            values[i],
            evaluate_fcurve(&c, i as f32 * 0.01).unwrap().to_bits()
        );
    }
    let a = ActionConstraint {
        driver: "blink".into(),
        target_bone: "joint_1".into(),
        axis: Axis3::Z,
        angle: blocked,
    };
    let pose = apply_action_constraints(
        &skeleton(3),
        &BonePose::new(),
        &[a],
        &BTreeMap::from([("blink".into(), 1.)]),
    )
    .unwrap();
    assert!(pose["joint_1"].abs_diff_eq(Quat::from_rotation_z(1.), 1e-6));
}
#[test]
fn planted_anchor_and_full_surface_do_not_penetrate() {
    let c = FloorContactConstraint {
        bone: "joint_0".into(),
        floor_z: 0.,
        start_s: 0.2,
        end_s: 0.8,
        anchor: Some(Vec3::new(1.5, -0.2, 0.)),
    };
    assert_eq!(
        lock_floor_contact(-Vec3::ONE, &c, 0.4).unwrap(),
        c.anchor.unwrap()
    );
    assert_eq!(lock_floor_contact(-Vec3::ONE, &c, 0.).unwrap().z, 0.);
    let m = limb();
    let doc = RigDocument {
        skins: BTreeMap::from([(
            "body".into(),
            vec![VertexSkinWeights::rigid(0); m.positions.len()],
        )]),
        scene: figure(m),
        skeleton: skeleton(3),
        ..Default::default()
    };
    let clip = AuthoredCurveClip {
        name: "drop".into(),
        duration_s: 1.,
        bindings: vec![AnimationCurveBinding {
            target: "joint_0".into(),
            channel: AnimationCurveChannel::Translation { axis: Axis3::Y },
            curve: action_envelope(0., -3., 1., 0., 0.1, 0.1).unwrap(),
        }],
    };
    for i in 0..=20 {
        let scene =
            sample_authored_clip_scene(&doc, &clip, std::slice::from_ref(&c), i as f32 / 20.)
                .unwrap();
        let b = scene.bounds().unwrap().unwrap();
        assert!(b.min.y >= -1e-6);
        if (4..=16).contains(&i) {
            assert!((b.center().x - 1.5).abs() < 1e-5);
        }
    }
}

#[test]
fn sketch3d_sweeps_in_all_axes_with_closed_caps_and_expected_volume() {
    let n = 16;
    let radius = 0.025;
    for axis in [Vec3::X, -Vec3::Y, Vec3::Z] {
        let stroke = Sketch3DStroke {
            points: vec![Vec3::ONE, Vec3::ONE + axis * 2.],
            radius_m: radius,
            radial_segments: n,
        };
        let m = sketch_to_mesh(&stroke).unwrap();
        let topology = HalfEdgeMesh::new(&m).unwrap();
        assert!(topology.closed());
        assert_eq!(topology.mesh.positions.len(), 2 * n);
        assert_eq!(m.triangle_count(), 4 * n - 4);
        assert_eq!(m.normals.len(), m.positions.len());
        assert!(m.normals.iter().all(|n| n.is_normalized()));
        assert!(m.normals.iter().any(|n| n.dot(axis) > 0.9999));
        assert!(m.normals.iter().any(|n| n.dot(axis) < -0.9999));
        let expected =
            n as f64 * f64::from(radius).powi(2) * (std::f64::consts::TAU / n as f64).sin();
        assert!((signed_volume(&m) / expected - 1.).abs() < 1e-5);
        eprintln!(
            "Sketch3D axis={axis:?} caps=2 welded_vertices={} triangles={} volume_m3={:.10}",
            topology.mesh.positions.len(),
            m.triangle_count(),
            signed_volume(&m)
        );
    }
}

#[test]
fn sketch3d_transported_bends_are_watertight_and_deterministic() {
    let stroke = Sketch3DStroke {
        points: vec![Vec3::ZERO, Vec3::Y, Vec3::ONE, Vec3::new(2., 1., 1.)],
        radius_m: 0.04,
        radial_segments: 12,
    };
    let m = sketch_to_mesh(&stroke).unwrap();
    assert_eq!(m, sketch_to_mesh(&stroke).unwrap());
    assert!(is_watertight(&m));
    assert!(signed_volume(&m) > 0.);
    let t = HalfEdgeMesh::new(&m).unwrap();
    for p in &stroke.points {
        let ring: Vec<_> = t
            .mesh
            .positions
            .iter()
            .copied()
            .filter(|q| (q.distance(*p) - stroke.radius_m).abs() < 1e-6)
            .collect();
        assert_eq!(ring.len(), stroke.radial_segments);
        assert!(p.distance(ring.iter().sum::<Vec3>() / ring.len() as f32) < 1e-6);
    }
    eprintln!(
        "Sketch3D nonplanar stroke: samples={} triangles={} watertight=true repeat=identical",
        stroke.points.len(),
        m.triangle_count()
    );
}

#[test]
fn sketch3d_rejects_bad_samples_and_local_folds() {
    let mut stroke = Sketch3DStroke {
        points: vec![],
        radius_m: 0.1,
        radial_segments: 12,
    };
    for points in [
        vec![],
        vec![Vec3::ZERO],
        vec![Vec3::ZERO, Vec3::NAN],
        vec![Vec3::ZERO, Vec3::Y, Vec3::Y],
        vec![Vec3::ZERO, Vec3::Y, Vec3::Y * 0.5],
        vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::ZERO],
        vec![Vec3::ZERO, Vec3::Y, Vec3::Y + Vec3::X * 0.001],
        vec![
            Vec3::ZERO,
            Vec3::Y,
            Vec3::Y + Vec3::X * 0.15,
            Vec3::X * 0.15,
        ],
    ] {
        stroke.points = points;
        assert!(sketch_to_mesh(&stroke).is_err());
    }
    stroke.points = vec![Vec3::ZERO, Vec3::X];
    stroke.radial_segments = usize::MAX;
    assert!(sketch_to_mesh(&stroke).is_err());
    stroke.radial_segments = 8;
    for radius in [0., -1., f32::INFINITY, f32::NAN] {
        stroke.radius_m = radius;
        assert!(sketch_to_mesh(&stroke).is_err());
    }
}
