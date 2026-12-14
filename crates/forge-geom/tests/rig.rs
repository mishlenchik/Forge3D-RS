use forge_core::*;
use forge_geom::*;
fn two_bones() -> Skeleton {
    Skeleton {
        bones: vec![
            Bone {
                name: "anchor".into(),
                parent: None,
                bind: Transform::default(),
                limits: None,
            },
            Bone {
                name: "joint".into(),
                parent: Some(0),
                bind: Transform {
                    translation: Vec3::Y,
                    ..Default::default()
                },
                limits: Some(JointLimits::SwingTwist {
                    axis: Vec3::Z,
                    max_swing_degrees: 0.,
                    min_twist_degrees: 0.,
                    max_twist_degrees: 45.,
                }),
            },
        ],
    }
}
fn block() -> Part {
    Part {
        id: "organic".into(),
        mesh: primitive(&Primitive::Box {
            size: Vec3::new(0.4, 1., 0.2),
        })
        .unwrap(),
        transform: Transform {
            translation: Vec3::Y * 0.5,
            ..Default::default()
        },
        ..Default::default()
    }
}
#[test]
fn clamped_parent_relative_pose_and_invalid_quaternion() {
    let skeleton = two_bones();
    let pose = BonePose::from([
        ("anchor".into(), Quat::from_rotation_x(0.5)),
        ("joint".into(), Quat::from_rotation_z(2.)),
    ]);
    let m = pose_world_matrices(&skeleton, &pose).unwrap();
    let expected =
        m[0] * Mat4::from_translation(Vec3::Y) * Mat4::from_rotation_z(45f32.to_radians());
    assert!(m[1].abs_diff_eq(expected, 1e-5));
    assert!(
        pose_world_matrices(&skeleton, &BonePose::from([("joint".into(), Quat::NAN)])).is_err()
    );
}
#[test]
fn heat_binding_welds_uv_seams_and_rigid_parts_have_one_influence() {
    let p = block();
    let mut q = p.clone();
    q.id = "joint".into();
    let mut doc = RigDocument {
        skeleton: two_bones(),
        scene: Scene {
            name: "thermal".into(),
            parts: vec![p, q],
            ..Default::default()
        },
        ..Default::default()
    };
    auto_bind(&mut doc).unwrap();
    assert!(doc.skins["joint"]
        .iter()
        .all(|v| *v == VertexSkinWeights::rigid(1)));
    let weights = &doc.skins["organic"];
    let vertices = &doc.scene.parts[0].mesh.positions;
    for (i, w) in weights.iter().enumerate() {
        assert!((w.weights.iter().sum::<f32>() - 1.).abs() < 1e-6 && w.weights[1] > 0.);
        for (j, p) in vertices.iter().enumerate() {
            if vertices[i] == *p {
                assert_eq!(*w, weights[j]);
            }
        }
    }
}
#[test]
fn dual_quaternions_preserve_radius_during_twist_while_lbs_interpolates() {
    let p = block();
    let mut doc = RigDocument {
        skeleton: two_bones(),
        ..Default::default()
    };
    doc.skeleton.bones[1].bind.translation = Vec3::ZERO;
    doc.skins.insert(
        p.id.clone(),
        vec![VertexSkinWeights::normalized([(0, 0.5), (1, 0.5)]).unwrap(); p.mesh.positions.len()],
    );
    doc.scene.parts.push(p);
    let pose = BonePose::from([("joint".into(), Quat::from_rotation_z(45f32.to_radians()))]);
    let a = skin_pose(&doc, &pose, SkinningMode::LinearBlend).unwrap();
    let b = skin_pose(&doc, &pose, SkinningMode::DualQuaternion).unwrap();
    let at = |s: &Scene| {
        s.parts[0]
            .transform
            .matrix()
            .transform_point3(s.parts[0].mesh.positions[0])
    };
    let rest = at(&doc.scene);
    assert!(at(&a).length() < rest.length());
    assert!(at(&b).distance(Quat::from_rotation_z(22.5f32.to_radians()) * rest) < 1e-6);
    assert_eq!(a.parts[0].mesh.faces, doc.scene.parts[0].mesh.faces);
}
#[test]
fn thickness_does_not_filter_misses_or_thin_hits() {
    let mut thin = block();
    thin.transform.scale.z = 0.005;
    let mut scene = Scene {
        name: "coupon".into(),
        parts: vec![thin],
        ..Default::default()
    };
    let r = global_thickness(&scene, 2500, 0.002).unwrap();
    assert_eq!(r.attempted_rays, 2500);
    assert_eq!(r.valid_rays, 2500);
    assert!(r.sub_threshold_hits > 2400);
    assert!((r.min_thickness_m.unwrap() - 0.001).abs() < 1e-6);
    scene.parts[0].mesh.faces.truncate(1);
    let misses = global_thickness(&scene, 2500, 0.002).unwrap();
    assert_eq!(misses.valid_rays, 0);
    assert_eq!(misses.misses_by_part["organic"], 2500);
}
#[test]
fn helio_audit_bind_demo_and_max() {
    let doc = helio_v2().unwrap();
    assert_eq!(doc.clips[0].name, "idle_and_scan");
    assert_eq!(doc.scene.parts.len(), doc.skins.len());
    assert_eq!(doc.skeleton.bones.len(), 16);
    assert!(doc.skins["torso"].iter().any(|w| w.weights[1] > 0.));
    let fast = global_thickness(&doc.scene, 2500, 0.002).unwrap();
    let full = full_surface_thickness(&doc.scene, 0.002).unwrap();
    assert_eq!(full.attempted_rays, doc.scene.triangle_count());
    for r in [fast, full] {
        eprintln!("HELIO {r:?}");
        assert!(
            r.valid_fraction >= 0.98
                && r.min_thickness_m.unwrap() >= 0.002
                && r.sub_threshold_hits == 0
        );
    }
    for pose in [
        BonePose::new(),
        helio_pose(25., 24., 35.),
        helio_pose(25., 24., 45.),
    ] {
        let scene = skin_pose(&doc, &pose, SkinningMode::LinearBlend).unwrap();
        let d = diagnostics(&scene, 0.00005).unwrap();
        assert_eq!(
            (d.floating_parts, d.intersections, d.non_manifold_edges),
            (0, 0, 0),
            "{d:?}"
        );
        assert!(d.report.disconnected.is_empty());
    }
}
