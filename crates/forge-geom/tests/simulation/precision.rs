use super::{
    block, drive, preflight_scene_motion_detailed, scene, settings, simulate_scene_motion_detailed,
    AnimationCurveChannel, Axis3, Part, Quat, SceneBody, SceneBodyKind, Transform, Vec3,
};

fn frame(x: f32) -> Part {
    Part {
        id: "origin".into(),
        transform: Transform {
            translation: Vec3::new(x, 0., -x),
            ..Default::default()
        },
        ..Default::default()
    }
}

#[test]
fn small_rotated_bodies_keep_a_tenth_millimetre_translation_at_eight_kilometres() {
    let mut cfg = settings();
    cfg.gravity_m_s2 = Vec3::ZERO;
    cfg.substeps = 1;
    cfg.iterations = 2;
    cfg.spring.thickness_m = 0.;
    cfg.spring.damping_ns_m = 0.;
    let expected = Vec3::X * 0.0001;
    for kind in [
        SceneBodyKind::Rigid,
        SceneBodyKind::Cloth,
        SceneBodyKind::SoftBody,
    ] {
        for side in [0.001, 0.01, 0.1] {
            let mut p = block("part", Vec3::Y, Vec3::splat(side));
            p.transform.rotation = Quat::from_rotation_x(0.13)
                * Quat::from_rotation_y(0.14)
                * Quat::from_rotation_z(0.16);
            p.parent = Some("origin".into());
            let body = SceneBody {
                kind,
                velocity_m_s: Vec3::X * 0.001,
                ..SceneBody::rigid("part")
            };
            let mut s = scene(vec![p.clone(), frame(8192.)]);
            let saved = s.clone();
            let bodies = [body];
            let estimate =
                preflight_scene_motion_detailed(&s, &bodies, 6, &cfg, None, &[]).unwrap();
            assert_eq!(estimate.welded_vertices, 8);
            assert_eq!(s, saved);
            let report =
                simulate_scene_motion_detailed(&mut s, &bodies, 6, &cfg, None, &[]).unwrap();
            assert!(report.bodies[0]
                .center_m
                .abs_diff_eq(Vec3::new(8192., 8192., 1.), 1e-6));
            assert_eq!(report.floor_contacts, 0);
            assert_eq!(s.parts[1], saved.parts[1]);
            let next = &s.parts[0];
            for (&a, &b) in p.mesh.positions.iter().zip(&next.mesh.positions) {
                let before = p.transform.matrix().transform_point3(a);
                let after = next.transform.matrix().transform_point3(b);
                assert!(
                    (after - before).abs_diff_eq(expected, 1e-6),
                    "{kind:?} {side} {before} {after}"
                );
            }
        }
    }
}

#[test]
fn floor_correction_and_proxy_motion_do_not_depend_on_horizontal_coordinates() {
    let mut cfg = settings();
    cfg.contact.floor_z_m = 0.2;
    for proxy in [None, Some("platform")] {
        let at = |x| {
            let mut p = block("part", Vec3::Y * 1.293, Vec3::splat(0.5));
            p.parent = Some("origin".into());
            let mut platform = block("platform", Vec3::Y * 0.4, Vec3::new(3., 0.2, 3.));
            platform.parent = Some("origin".into());
            let mut s = scene(vec![p, platform, frame(x)]);
            let result = simulate_scene_motion_detailed(
                &mut s,
                &[SceneBody::rigid("part")],
                64,
                &cfg,
                proxy,
                &[],
            )
            .unwrap();
            assert_eq!(result.floor_contacts > 0, proxy.is_none());
            assert_eq!(result.proxy_contacts > 0, proxy.is_some());
            let min = s.part_world_bounds("part").unwrap().unwrap().min.y;
            assert_eq!(min, result.minimum_z_m);
            assert!(min >= cfg.contact.floor_z_m);
            (
                s.parts[0].transform,
                min,
                result.floor_contacts,
                result.proxy_contacts,
            )
        };
        let reference = at(0.);
        assert_eq!(at(8192.), reference);
        assert_eq!(at(-8192.), reference);
    }
}

#[test]
fn a_curve_rotation_about_the_body_does_not_orbit_a_distant_parent() {
    let cfg = settings();
    let at = |x| {
        let mut p = block("part", Vec3::new(0.17, 1.6, 0.15), Vec3::splat(0.01));
        p.parent = Some("origin".into());
        p.transform.rotation = Quat::from_rotation_x(0.2);
        let before = p.transform;
        let mut s = scene(vec![frame(x), p]);
        let mut binding = drive("part", Axis3::Y, 0.03);
        binding.channel = AnimationCurveChannel::Rotation { axis: Axis3::Y };
        binding.curve.keys[1].time_s = cfg.timestep_s;
        simulate_scene_motion_detailed(
            &mut s,
            &[SceneBody::rigid("part")],
            1,
            &cfg,
            None,
            &[binding],
        )
        .unwrap();
        let after = s.parts[1].transform;
        assert_eq!(after.translation, before.translation);
        assert_ne!(after.rotation, before.rotation);
        after
    };
    assert_eq!(at(0.), at(8192.));
}

#[test]
fn minimum_height_matches_published_vertices_through_deep_rotations() {
    for floor in [0., 0.2] {
        let mut cfg = settings();
        cfg.contact.floor_z_m = floor;
        cfg.gravity_m_s2 = Vec3::ZERO;
        cfg.substeps = 1;
        cfg.iterations = 2;
        for i in 1..=16 {
            let mut s = scene(vec![]);
            let mut parent = None;
            for k in 0..2 + i % 5 {
                let r = (i + 7 * k) as f32;
                let rotation = Quat::from_rotation_z(0.117 * r)
                    * Quat::from_rotation_x(0.113 * r)
                    * Quat::from_rotation_y(0.187 * r);
                let translation = if k == 0 {
                    Vec3::new(8192., floor, -8192.)
                } else {
                    Vec3::new(0.012, -0.008, 0.006)
                };
                let id = format!("frame-{k}");
                s.parts.push(Part {
                    id: id.clone(),
                    parent,
                    transform: Transform {
                        translation,
                        rotation,
                        ..Default::default()
                    },
                    ..Default::default()
                });
                parent = Some(id);
            }
            let mut b = block(
                "body",
                Vec3::new(0.025, 0.008, 0.003),
                Vec3::new(0.3, 0.27, 0.2),
            );
            b.parent = parent;
            s.parts.push(b);
            let report = simulate_scene_motion_detailed(
                &mut s,
                &[SceneBody::rigid("body")],
                1,
                &cfg,
                None,
                &[],
            )
            .unwrap();
            let actual = s.part_world_bounds("body").unwrap().unwrap().min.y;
            assert!(actual >= floor);
            assert_eq!(report.minimum_z_m, actual);
            assert_eq!(report.bodies[0].minimum_z_m, actual);
        }
    }
}

#[test]
fn preflight_rejects_distant_collapsed_proxy_but_keeps_tiny_local_features() {
    let mut proxy = super::sheet("platform", 2, 0., 0.0002);
    proxy.transform.translation = Vec3::X * 8192.;
    let mut s = scene(vec![block("part", Vec3::Y, Vec3::splat(0.2)), proxy]);
    let bodies = [SceneBody::rigid("part")];
    let cfg = settings();
    let saved = s.clone();
    let error =
        preflight_scene_motion_detailed(&s, &bodies, 1, &cfg, Some("platform"), &[]).unwrap_err();
    assert_eq!(error.code, "simulation.collider_mesh");
    assert_eq!(error.path, "/collider");
    assert!(error.message.contains("solver frame"));
    let live = simulate_scene_motion_detailed(&mut s, &bodies, 1, &cfg, Some("platform"), &[])
        .unwrap_err();
    assert_eq!(error, live);
    assert_eq!(saved, s);

    // Rebasing around the nearby body makes this same surface representable.
    s.parts[0].transform.translation.x = 8192.;
    preflight_scene_motion_detailed(&s, &bodies, 1, &cfg, Some("platform"), &[]).unwrap();
    assert_eq!(
        simulate_scene_motion_detailed(&mut s, &bodies, 1, &cfg, Some("platform"), &[])
            .unwrap()
            .proxy_contacts,
        0
    );
}

#[test]
fn mirrored_static_platform_has_the_same_support_side_after_staging() {
    let mut cfg = settings();
    cfg.timestep_s = 0.1;
    cfg.substeps = 1;
    cfg.contact.restitution = 0.5;
    let body = SceneBody {
        velocity_m_s: -Vec3::Z * 20.,
        ..SceneBody::rigid("part")
    };
    let drop = |scale| {
        let mut proxy = super::sheet("platform", 1, 0.6, 4.);
        proxy.transform.scale.x = scale;
        let mut s = scene(vec![block("part", Vec3::Y * 1.5, Vec3::splat(0.25)), proxy]);
        let report = simulate_scene_motion_detailed(
            &mut s,
            std::slice::from_ref(&body),
            1,
            &cfg,
            Some("platform"),
            &[],
        )
        .unwrap();
        assert!(report.proxy_contacts > 0);
        assert_eq!(report.floor_contacts, 0);
        report
    };
    assert_eq!(drop(-1.), drop(1.));
}
