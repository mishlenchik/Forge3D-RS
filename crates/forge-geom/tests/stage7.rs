use forge_core::*;
use forge_geom::*;

fn platform() -> Mesh {
    Mesh {
        positions: vec![
            Vec3::new(-2., 0.6, -2.),
            Vec3::new(-2., 0.6, 2.),
            Vec3::new(2., 0.6, 2.),
            Vec3::new(2., 0.6, -2.),
        ],
        faces: vec![vec![0, 1, 2], vec![0, 2, 3]],
        ..Default::default()
    }
}
fn box_mesh() -> Mesh {
    primitive(&Primitive::Box { size: Vec3::ONE }).unwrap()
}
fn skeleton() -> Skeleton {
    Skeleton {
        bones: vec![Bone {
            name: "pin".into(),
            parent: None,
            bind: Transform::default(),
            limits: None,
        }],
    }
}

#[test]
fn sketch_freehand_splines_tubes_and_beveled_ribbons() {
    let s = Sketch3DStroke {
        points: vec![
            Vec3::ZERO,
            Vec3::new(0.22, 0.05, -0.03),
            Vec3::new(0.32, 0.18, 0.02),
            Vec3::new(0.68, 0.08, 0.15),
        ],
        radius_m: 0.008,
        radial_segments: 12,
    };
    let sampled = resample_sketch3d(&s, 8).unwrap();
    assert_eq!(sampled.points.len(), 25);
    assert_eq!(
        sampled
            .points
            .iter()
            .step_by(8)
            .copied()
            .collect::<Vec<_>>(),
        s.points
    );
    let tube = sketch_spline_tube(&s, 8).unwrap();
    let ribbon = sketch_ribbon(&sampled, 0.002, Vec3::Z).unwrap();
    assert_eq!(tube, sketch_to_mesh(&sampled).unwrap());
    for m in [&tube, &ribbon] {
        assert!(is_watertight(m));
        assert!(signed_volume(m) > 0.);
        assert!(m.normals.iter().all(|v| v.is_normalized()));
    }
    assert!(signed_volume(&tube) > signed_volume(&ribbon) * 5.);
    assert!(sketch_ribbon(&s, 0., Vec3::Z).is_err());
    assert!(sketch_ribbon(&s, 0.002, Vec3::NAN).is_err());
    assert!(resample_sketch3d(&s, 0).is_err());
    assert!(resample_sketch3d(&s, usize::MAX).is_err());
    eprintln!(
        "spline samples=25 tube_triangles={} ribbon_triangles={} watertight=true",
        tube.triangle_count(),
        ribbon.triangle_count()
    );
}

#[test]
fn sketch_surface_projection_bounds_and_barycentric_attachment() {
    let mut mesh = platform();
    let tree = SculptBvh::new(&mesh).unwrap();
    let s = Sketch3DStroke {
        points: vec![Vec3::Y, Vec3::new(0.6, 1., 0.3), Vec3::new(0.9, 0.7, -0.2)],
        radius_m: 0.005,
        radial_segments: 10,
    };
    for mode in [SketchProjection::Nearest, SketchProjection::Ray(-Vec3::Y)] {
        let (fixed, hits) = snap_sketch3d(&s, &tree, mode, 0.5, 0.002).unwrap();
        assert!(hits.iter().all(|h| h.normal.dot(Vec3::Y) > 0.9999));
        assert!(fixed.points.iter().all(|p| (p.y - 0.602).abs() < 1e-6));
        assert!(is_watertight(&sketch_to_mesh(&fixed).unwrap()));
    }
    assert!(snap_sketch3d(&s, &tree, SketchProjection::Ray(Vec3::Y), 0.5, 0.).is_err());
    assert!(snap_sketch3d(&s, &tree, SketchProjection::Nearest, 0.05, 0.).is_err());
    let pin = SurfacePin::bind(&mesh, s.points[1], 0.002).unwrap();
    let initial = pin.sample(&mesh).unwrap();
    let delta = Vec3::new(0.25, -0.04, 0.08);
    for p in &mut mesh.positions {
        *p += delta;
    }
    assert!((pin.sample(&mesh).unwrap() - initial - delta).length() < 1e-6);
    mesh.positions.clear();
    assert!(pin.sample(&mesh).is_err());
}

#[test]
fn negative_scale_pivot_inverted_normal_and_winding_recovery_keep_indices() {
    let mut mesh = box_mesh();
    mesh.faces[1].reverse();
    mesh.faces[4].reverse();
    for n in &mut mesh.normals {
        *n = -*n;
    }
    for q in &mut mesh.positions {
        *q += Vec3::new(0.8, -0.4, 0.7);
    }
    let scene = Scene {
        name: "dirty".into(),
        parts: vec![Part {
            id: "import".into(),
            mesh: mesh.clone(),
            transform: Transform {
                scale: Vec3::new(-1.3, 0.4, 1.7),
                translation: Vec3::new(2., -1.2, 3.9),
                ..Default::default()
            },
            ..Default::default()
        }],
        ..Default::default()
    };
    let report = analyze_imported_mesh(&scene, None).unwrap();
    assert_eq!(report.facts.connected_shells, 1);
    assert!(report
        .semantic_tags
        .iter()
        .any(|t| t.label == "orientation_anomaly"));
    let (part, stats, delta) = prepare_imported_body(&scene).unwrap();
    assert_eq!(stats.flipped_faces, 2);
    assert_eq!(stats.opposed_normals, mesh.positions.len());
    assert_eq!(part.mesh.positions.len(), mesh.positions.len());
    assert_eq!(part.mesh.bounds().unwrap().min.y, 0.);
    assert_eq!(part.transform, Transform::default());
    let world = scene.world_matrix("import").unwrap();
    for (&original, &fixed) in mesh.positions.iter().zip(&part.mesh.positions) {
        assert!((world.transform_point3(original) + delta).distance(fixed) < 1e-6);
    }
    assert!(is_watertight(&part.mesh) && signed_volume(&part.mesh) > 0.);
    let repaired = repair_imported_mesh(&part.mesh).unwrap();
    assert_eq!(repaired.1.flipped_faces, 0);
    assert_eq!(repaired.1.opposed_normals, 0);
    assert!(is_watertight(
        &auto_retopology(&mesh, &[], &RetopoConfig::default()).unwrap()
    ));
    let w = auto_skin_mesh(&mesh, &skeleton(), &SkinningConfig::default()).unwrap();
    assert_eq!(w, vec![VertexSkinWeights::rigid(0); mesh.positions.len()]);
    mesh.faces.push(mesh.faces[0].clone());
    assert!(repair_imported_mesh(&mesh).is_err());
    assert!(auto_skin_mesh(&mesh, &skeleton(), &SkinningConfig::default()).is_err());
}

#[test]
fn rigid_proxy_crossing_wins_before_floor_and_respects_restitution() {
    let proxy = MeshCollider::from_engine_mesh(&platform()).unwrap();
    let mut cfg = PhysicsSimConfig {
        timestep_s: 0.1,
        substeps: 1,
        ..Default::default()
    };
    cfg.contact.use_mesh_proxy = true;
    cfg.contact.restitution = 0.5;
    let body = RigidState {
        translation_m: Vec3::Z,
        velocity_m_s: Vec3::new(0.4, 0., -20.),
    };
    let supports = [Vec3::new(0., 0., -0.1), Vec3::new(0., 0., 0.12)];
    let mut a = body;
    assert!(a.advance(&supports, &cfg, None).is_err());
    assert_eq!(a, body);
    let stats = a.advance(&supports, &cfg, Some(&proxy)).unwrap();
    assert!(stats.proxy_contacts > 0);
    assert_eq!(stats.floor_contacts, 0);
    assert!(a.velocity_m_s.z > 10. && a.velocity_m_s.x.abs() < 1e-5);
    assert!((stats.minimum_z_m - 0.6).abs() < 1e-6);
    let mut b = body;
    cfg.contact.use_mesh_proxy = false;
    let floor = b.advance(&supports, &cfg, None).unwrap();
    assert_eq!(floor.minimum_z_m, 0.);
    assert_eq!(b.translation_m.z, 0.1);
    eprintln!(
        "swept rigid impact: floor_z_m={} platform_z_m={} v_after={:?}",
        floor.minimum_z_m, stats.minimum_z_m, a.velocity_m_s
    );
}

#[test]
fn spring_strap_drape_motion_is_deterministic_and_rejects_bad_pins_atomically() {
    let proxy = MeshCollider::from_engine_mesh(&platform()).unwrap();
    let mut cfg = PhysicsSimConfig::default();
    cfg.contact.use_mesh_proxy = true;
    cfg.spring.stiffness_n_m = 750.;
    let start: Vec<_> = (0..8)
        .map(|i| Vec3::new(0.05 * i as f32, 0., 0.72))
        .collect();
    let mut a = SpringStrap::new(start.clone()).unwrap();
    let mut b = a.clone();
    let mut contacts = 0;
    for i in 0..90 {
        let pin = Vec3::new(0.01 * (i as f32 * 0.1).sin(), 0., 0.72);
        let stats = a.advance(pin, &cfg, Some(&proxy)).unwrap();
        b.advance(pin, &cfg, Some(&proxy)).unwrap();
        contacts += stats.proxy_contacts;
        assert!(stats.minimum_z_m >= 0.6 - 1e-6);
        assert_eq!(a.points()[0], pin);
    }
    assert_eq!(a, b);
    assert!(contacts > 0);
    assert!(a.points().last().unwrap().z < start.last().unwrap().z - 0.06);
    assert!(a.advance(Vec3::NAN, &cfg, Some(&proxy)).is_err());
    assert!(a.advance(Vec3::ZERO, &cfg, Some(&proxy)).is_err());
    assert!(a.advance(start[0], &cfg, None).is_err());
    assert_eq!(a, b);
    eprintln!(
        "spring: 90 frames proxy_constraints={contacts} end_z_m={}",
        a.points().last().unwrap().z
    );
}

#[test]
fn full_deformed_skin_lands_on_floor_after_stepped_bezier_evaluation() {
    let mesh = box_mesh();
    let skeleton = skeleton();
    let weights = auto_skin_mesh(&mesh, &skeleton, &SkinningConfig::default()).unwrap();
    let doc = RigDocument {
        scene: Scene {
            name: "contact".into(),
            parts: vec![Part {
                id: "body".into(),
                mesh,
                ..Default::default()
            }],
            ..Default::default()
        },
        skeleton,
        skins: std::collections::BTreeMap::from([("body".into(), weights)]),
        ..Default::default()
    };
    let stepped = AnimationCurve {
        keys: [0., 1.]
            .map(|time_s| CurveKey {
                time_s,
                value: 0.6 * time_s,
                interpolation: CurveInterpolation::Stepped,
                in_handle: None,
                out_handle: None,
            })
            .to_vec(),
        modifiers: vec![],
    };
    let smooth = spline_blocking(&stepped, 0.).unwrap();
    assert_eq!(evaluate_fcurve(&stepped, 0.5).unwrap(), 0.);
    assert!((evaluate_fcurve(&smooth, 0.5).unwrap() - 0.3).abs() < 1e-6);
    let clip = AuthoredCurveClip {
        name: "turn".into(),
        duration_s: 1.,
        bindings: vec![AnimationCurveBinding {
            target: "pin".into(),
            channel: AnimationCurveChannel::Rotation { axis: Axis3::X },
            curve: smooth,
        }],
    };
    let mut body = RigidState::default();
    let cfg = PhysicsSimConfig::default();
    let mut max_error = 0f32;
    for frame in 0..=60 {
        let (scene, s) =
            sample_secondary_clip(&doc, &clip, frame as f32 / 60., &mut body, &cfg, None).unwrap();
        let part = &scene.parts[0];
        let min = part
            .mesh
            .positions
            .iter()
            .map(|&p| {
                FloorContactConstraint::engine_to_authored(
                    part.transform.matrix().transform_point3(p),
                )
                .z
            })
            .fold(f32::INFINITY, f32::min);
        assert_eq!(s.minimum_z_m, min);
        assert!(min >= 0.);
        max_error = max_error.max(min);
    }
    assert!(max_error < 1e-6);
    eprintln!(
        "F-Curve -> skin -> rigid: sampled 61 poses, maximum ground residual {} mm",
        max_error * 1000.
    );
}
