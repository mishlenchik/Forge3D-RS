use forge_core::{
    AnimationCurve, AnimationCurveBinding, AnimationCurveChannel, Axis3, CurveInterpolation,
    CurveKey, Mesh, Part, PhysicsSimConfig, Quat, Scene, SceneBody, SceneBodyKind, Transform, Vec2,
    Vec3,
};
use forge_geom::{
    is_watertight, preflight_scene_motion, preflight_scene_motion_detailed, primitive,
    signed_volume, simulate_scene, simulate_scene_bodies, simulate_scene_motion,
    simulate_scene_motion_detailed, spline_blocking, Primitive,
};

fn scene(parts: Vec<Part>) -> Scene {
    Scene {
        parts,
        ..Default::default()
    }
}
fn block(id: &str, p: Vec3, size: Vec3) -> Part {
    Part {
        id: id.into(),
        transform: Transform {
            translation: p,
            ..Default::default()
        },
        mesh: primitive(&Primitive::Box { size }).unwrap(),
        ..Default::default()
    }
}
fn settings() -> PhysicsSimConfig {
    let mut cfg = PhysicsSimConfig::default();
    cfg.contact.restitution = 0.;
    cfg
}
fn sheet(id: &str, n: usize, y: f32, width: f32) -> Part {
    let mut mesh = Mesh::default();
    for row in 0..=n {
        for col in 0..=n {
            let u = col as f32 / n as f32;
            let v = row as f32 / n as f32;
            mesh.positions
                .push(Vec3::new((u - 0.5) * width, y, (v - 0.5) * width));
            mesh.uvs.push(Vec2::new(u, v));
            mesh.normals.push(Vec3::Y);
            if row > 0 && col > 0 {
                let i = ((row - 1) * (n + 1) + col - 1) as u32;
                mesh.faces
                    .push(vec![i, i + n as u32 + 1, i + n as u32 + 2, i + 1]);
            }
        }
    }
    Part {
        id: id.into(),
        mesh,
        ..Default::default()
    }
}
fn fabric(id: &str, kind: SceneBodyKind) -> SceneBody {
    SceneBody {
        kind,
        mass_kg: 0.4,
        ..SceneBody::rigid(id)
    }
}
fn drive(id: &str, axis: Axis3, delta: f32) -> AnimationCurveBinding {
    let curve = AnimationCurve {
        keys: [0., 1.]
            .map(|t| CurveKey {
                time_s: t,
                value: delta * t,
                interpolation: CurveInterpolation::Stepped,
                in_handle: None,
                out_handle: None,
            })
            .to_vec(),
        modifiers: vec![],
    };
    AnimationCurveBinding {
        target: id.into(),
        channel: AnimationCurveChannel::Translation { axis },
        curve,
    }
}

#[test]
fn rigid_stack_settles_without_drift_or_order_dependence() {
    let mut scene = scene(
        (0..4)
            .map(|i| {
                block(
                    &format!("b{i}"),
                    Vec3::Y * (0.9 + 1.1 * i as f32),
                    Vec3::ONE,
                )
            })
            .collect(),
    );
    let mut replay = scene.clone();
    let mut parts: Vec<_> = scene.parts.iter().map(|p| p.id.clone()).collect();
    let cfg = settings();
    let report = simulate_scene(&mut scene, &parts, 180, &cfg, None).unwrap();
    parts.reverse();
    let other = simulate_scene(&mut replay, &parts, 180, &cfg, None).unwrap();
    assert_eq!((report.clone(), &scene), (other, &replay));
    assert!(report.floor_contacts > 0 && report.body_contacts > 0);
    assert!(report.minimum_z_m >= 0.);
    for (i, p) in scene.parts.iter().enumerate() {
        assert!(
            (p.transform.translation.y - (0.5 + i as f32)).abs() < 0.002,
            "{:?}",
            report.bodies
        );
        assert!(p.transform.rotation.abs_diff_eq(Quat::IDENTITY, 1e-6));
    }
    assert!(serde_json::to_string(&report).is_ok());
}

#[test]
fn convex_sat_rejects_aabb_false_positive_and_transfers_angular_impulse() {
    let size = Vec3::new(3., 0.5, 0.3);
    let mut a = block("a", Vec3::Y * 2., size);
    a.transform.rotation = Quat::from_rotation_y(0.785);
    let mut b = a.clone();
    b.id = "b".into();
    b.transform.translation += a.transform.rotation * Vec3::Z * 0.5;
    let mut separated = scene(vec![a, b]);
    let mut cfg = settings();
    cfg.gravity_m_s2 = Vec3::ZERO;
    let ids = ["a".to_owned(), "b".to_owned()];
    assert!(separated
        .part_world_bounds("a")
        .unwrap()
        .unwrap()
        .overlaps(separated.part_world_bounds("b").unwrap().unwrap(), 0.));
    let report = simulate_scene(&mut separated, &ids, 1, &cfg, None).unwrap();
    assert_eq!(report.body_contacts, 0);
    let mut impact = scene(vec![
        block("a", Vec3::Y * 2., Vec3::ONE),
        block("b", Vec3::new(1.05, 2.4, 0.), Vec3::ONE),
    ]);
    let mut first = SceneBody::rigid("a");
    first.velocity_m_s = Vec3::X * 2.;
    let mut second = SceneBody::rigid("b");
    second.mass_kg = 2.;
    let report = simulate_scene_bodies(&mut impact, &[first, second], 6, &cfg, None).unwrap();
    let [a, b] = &report.bodies[..] else {
        panic!("expected two bodies")
    };
    assert!(report.body_contacts > 0);
    assert!(a.angular_velocity_rad_s.length() > 0.01 && b.velocity_m_s.x > 0.);
    assert!((a.velocity_m_s + 2. * b.velocity_m_s - 2. * Vec3::X).length() < 1e-5);
    assert_ne!(impact.parts[0].transform.rotation, Quat::IDENTITY);
}

#[test]
fn swept_static_mesh_proxy_catches_a_fast_body_before_the_floor() {
    let mut s = scene(vec![
        sheet("platform", 1, 0.6, 4.),
        block("cube", Vec3::Y * 1.5, Vec3::splat(0.25)),
    ]);
    let platform = s.parts[0].clone();
    let mut body = SceneBody::rigid("cube");
    body.velocity_m_s = -Vec3::Z * 20.;
    let mut cfg = settings();
    cfg.timestep_s = 0.1;
    cfg.substeps = 1;
    cfg.contact.restitution = 0.5;
    let report = simulate_scene_bodies(&mut s, &[body], 1, &cfg, Some("platform")).unwrap();
    assert!(report.proxy_contacts > 0 && report.floor_contacts == 0);
    assert!((report.minimum_z_m - 0.6).abs() < 1e-5, "{report:?}");
    assert!(report.bodies[0].velocity_m_s.z > 9.);
    assert_eq!(platform, s.parts[0]);
}

#[test]
fn cloth_keeps_pins_uvs_and_winding_and_follows_eased_curves() {
    let mut s = scene(vec![sheet("cape", 5, 1.5, 1.)]);
    let mut cfg = settings();
    cfg.spring.stiffness_n_m = 8000.;
    cfg.spring.damping_ns_m = 0.04;
    let rest = s.parts[0].mesh.clone();
    let mut body = fabric("cape", SceneBodyKind::Cloth);
    body.pinned_vertices = vec![0, 5];
    let mut binding = drive("cape", Axis3::X, 0.3);
    binding.curve = spline_blocking(&binding.curve, 0.).unwrap();
    let report = simulate_scene_motion(&mut s, &[body], 30, &cfg, None, &[binding]).unwrap();
    let m = &s.parts[0].mesh;
    for i in [0, 5] {
        assert!(m.positions[i].abs_diff_eq(rest.positions[i] + Vec3::X * 0.15, 1e-6));
    }
    assert!(m.positions[35].y < 1.35);
    assert_eq!(rest.uvs, m.uvs);
    assert_eq!(rest.faces, m.faces);
    assert!(m.normals.iter().all(|n| n.is_normalized()));
    assert!(report.max_strain < 0.12 && report.max_strain > 0.);
    assert!(report.minimum_z_m >= 0.);
}

#[test]
fn soft_shell_preserves_volume_and_welds_split_render_vertices() {
    let mut s = scene(vec![block("gel", Vec3::Y * 0.85, Vec3::splat(0.6))]);
    let body = fabric("gel", SceneBodyKind::SoftBody);
    let mut cfg = settings();
    cfg.spring.stiffness_n_m = 1200.;
    let before = signed_volume(&s.parts[0].mesh);
    let report = simulate_scene_bodies(&mut s, &[body], 90, &cfg, None).unwrap();
    let after = signed_volume(&s.parts[0].mesh);
    assert!(is_watertight(&s.parts[0].mesh));
    assert!((after / before - 1.).abs() < 0.01, "{report:?}");
    assert!((report.bodies[0].volume_ratio.unwrap() - after / before).abs() < 1e-5);
    assert!(report.floor_contacts > 0 && report.minimum_z_m >= 0.);
    assert_eq!(s.parts[0].mesh.positions.len(), 24);
}

#[test]
fn kinematic_elevator_drives_a_dynamic_convex_body() {
    let mut s = scene(vec![
        block("platform", Vec3::Y * 0.5, Vec3::ONE),
        block("passenger", Vec3::Y * 1.5, Vec3::ONE),
    ]);
    let mut binding = drive("platform", Axis3::Y, 0.75);
    binding.curve = spline_blocking(&binding.curve, 0.).unwrap();
    let bodies = [SceneBody::rigid("platform"), SceneBody::rigid("passenger")];
    let report = simulate_scene_motion(&mut s, &bodies, 60, &settings(), None, &[binding]).unwrap();
    assert!(report.body_contacts > 0);
    assert!((s.parts[0].transform.translation.y - 1.25).abs() < 1e-5);
    assert!(
        (s.parts[1].transform.translation.y - 2.25).abs() < 0.003,
        "{report:?}"
    );
}

#[test]
fn particle_contacts_transfer_momentum_to_a_movable_rigid_support() {
    let mut s = scene(vec![
        block("support", Vec3::Y * 2., Vec3::ONE),
        sheet("fabric", 2, 2.55, 0.6),
    ]);
    let mut cfg = settings();
    cfg.gravity_m_s2 = Vec3::ZERO;
    cfg.spring.damping_ns_m = 0.;
    let mut cloth = fabric("fabric", SceneBodyKind::Cloth);
    cloth.velocity_m_s = Vec3::NEG_Z;
    let result =
        simulate_scene_bodies(&mut s, &[cloth, SceneBody::rigid("support")], 8, &cfg, None)
            .unwrap();
    assert!(result.body_contacts > 0);
    assert!(s.parts[0].transform.translation.y < 1.999);
    assert!(result.bodies[1].velocity_m_s.z < 0.);
}

#[test]
fn transformed_parent_preserves_local_scale_and_world_floor() {
    let root = Part {
        id: "root".into(),
        transform: Transform {
            translation: Vec3::Y * 0.25,
            scale: Vec3::new(2., 0.5, 2.),
            ..Default::default()
        },
        ..Default::default()
    };
    let mut cube = block("cube", Vec3::Y * 2., Vec3::ONE);
    cube.parent = Some(root.id.clone());
    let mut s = scene(vec![root.clone(), cube]);
    let report = simulate_scene(&mut s, &["cube".into()], 90, &settings(), None).unwrap();
    assert!(report.minimum_z_m >= 0. && report.minimum_z_m < 1e-5);
    assert_eq!(s.parts[0], root);
    assert_eq!(s.parts[1].transform.scale, Vec3::ONE);
}

#[test]
fn invalid_and_conflicting_motion_is_atomic() {
    let mut s = scene(vec![
        block("box", Vec3::Y * 0.5, Vec3::ONE),
        sheet("cape", 2, 0.7, 1.),
    ]);
    let initial = s.clone();
    let mut cfg = settings();
    let body = SceneBody::rigid("box");
    assert!(simulate_scene(&mut s, &["box".into(), "box".into()], 1, &cfg, None).is_err());
    assert!(simulate_scene(&mut s, &["box".into()], 1, &cfg, Some("box")).is_err());
    assert!(simulate_scene(&mut s, &["box".into()], u32::MAX, &cfg, None).is_err());
    assert!(simulate_scene(&mut s, &["cape".into()], 1, &cfg, None).is_err());
    assert!(simulate_scene_bodies(
        &mut s,
        &[fabric("cape", SceneBodyKind::SoftBody)],
        1,
        &cfg,
        None
    )
    .is_err());
    let mut bad = drive("box", Axis3::Y, -1.);
    bad.curve = spline_blocking(&bad.curve, 0.).unwrap();
    assert!(
        simulate_scene_motion(&mut s, std::slice::from_ref(&body), 60, &cfg, None, &[bad]).is_err()
    );
    let binding = drive("missing", Axis3::X, 0.);
    assert!(simulate_scene_motion(&mut s, &[body], 1, &cfg, None, &[binding]).is_err());
    cfg.contact.use_mesh_proxy = true;
    assert!(simulate_scene(&mut s, &["box".into()], 1, &cfg, None).is_err());
    assert_eq!(s, initial);
}

#[test]
fn offset_loaded_stack_settles_but_unsupported_overhang_tips() {
    let cfg = settings();
    let parts = ["base".to_owned(), "top".to_owned()];
    for offset in [0.2, 0.7] {
        let mut s = scene(vec![
            block("base", Vec3::Y * 0.5, Vec3::ONE),
            block("top", Vec3::new(offset, 1.6, 0.), Vec3::ONE),
        ]);
        let report = simulate_scene(&mut s, &parts, 180, &cfg, None).unwrap();
        assert!(report.minimum_z_m >= 0.);
        let t = s.parts[1].transform;
        if offset < 0.5 {
            assert!(
                (t.translation - Vec3::new(offset, 1.5, 0.)).length() < 0.002,
                "{t:?}"
            );
            assert!(t.rotation.abs_diff_eq(Quat::IDENTITY, 1e-5));
        } else {
            assert!(t.translation.y < 1., "{t:?}");
            assert!(!t.rotation.abs_diff_eq(Quat::IDENTITY, 1e-3));
        }
    }
}

#[test]
fn cloth_vertices_cannot_tunnel_through_another_panels_interior() {
    // The upper panel is much smaller than a single face below it. Its
    // vertices never approach any lower vertex, even at the crossing.
    let mut lower = sheet("lower", 1, 1., 2.);
    let mut upper = sheet("upper", 1, 1.3, 0.18);
    for p in &mut upper.mesh.positions {
        *p += Vec3::new(0.36, 0., 0.12);
    }
    let mut cfg = settings();
    cfg.gravity_m_s2 = Vec3::ZERO;
    cfg.spring.damping_ns_m = 0.;
    cfg.timestep_s = 0.1;
    cfg.substeps = 1;
    let mut moving = fabric("upper", SceneBodyKind::Cloth);
    moving.velocity_m_s = Vec3::NEG_Z * 6.;
    let mut anchor = fabric("lower", SceneBodyKind::Cloth);
    anchor.pinned_vertices = vec![0, 1, 2];
    anchor.mass_kg = 10000.;
    let mut separate = scene(vec![lower.clone(), upper.clone()]);
    let report = simulate_scene_bodies(&mut separate, &[moving, anchor], 1, &cfg, None).unwrap();
    assert!(report.body_contacts >= 4, "{report:?}");
    assert!(separate.parts[1].mesh.positions.iter().all(|p| p.y > 1.001));
    // The same two panels in a single render part exercise self contact
    // without counting adjacent triangles or duplicating pinned particles.
    lower.mesh.positions.extend(upper.mesh.positions);
    lower.mesh.normals.extend(upper.mesh.normals);
    lower.mesh.uvs.extend(upper.mesh.uvs);
    lower.mesh.faces.extend(
        upper
            .mesh
            .faces
            .into_iter()
            .map(|f| f.into_iter().map(|i| i + 4).collect::<Vec<_>>()),
    );
    let mut joined = scene(vec![lower]);
    let mut spec = fabric("lower", SceneBodyKind::Cloth);
    spec.pinned_vertices = vec![0, 1, 2, 3];
    spec.velocity_m_s = Vec3::NEG_Z * 6.;
    let report = simulate_scene_bodies(&mut joined, &[spec], 1, &cfg, None).unwrap();
    assert!(report.body_contacts >= 4);
    for (i, v) in joined.parts[0].mesh.positions.iter().enumerate() {
        let target = if i < 4 {
            1.
        } else {
            1. + cfg.spring.thickness_m
        };
        assert!((v.y - target).abs() < 1e-6, "{i}: {v:?}");
    }
}

fn fast_settings() -> PhysicsSimConfig {
    let mut cfg = settings();
    cfg.gravity_m_s2 = Vec3::ZERO;
    cfg.contact.restitution = 1.;
    cfg.substeps = 1;
    cfg.timestep_s = 0.1;
    cfg
}

#[test]
fn fast_translating_convex_pairs_bounce_at_impact_not_at_the_end_pose() {
    let mut a = SceneBody::rigid("left");
    let mut b = SceneBody::rigid("right");
    a.velocity_m_s = Vec3::X * 40.;
    b.velocity_m_s = Vec3::NEG_X * 40.;
    for gap in [0., 1.2] {
        let mut s = scene(vec![
            block("left", Vec3::new(-2., 2., 0.), Vec3::ONE),
            block("right", Vec3::new(2., 2. + gap, 0.), Vec3::ONE),
        ]);
        let result =
            simulate_scene_bodies(&mut s, &[a.clone(), b.clone()], 1, &fast_settings(), None)
                .unwrap();
        let hit = gap == 0.;
        assert_eq!(result.body_contacts > 0, hit, "{result:?}");
        for (i, body) in result.bodies.iter().enumerate() {
            let sign = if i == 0 { 1. } else { -1. };
            let end = if hit { -3. } else { 2. };
            let speed = if hit { -40. } else { 40. };
            assert!((body.center_m.x - end * sign).abs() < 1e-5, "{result:?}");
            assert!((body.velocity_m_s.x - speed * sign).abs() < 1e-5);
            assert!(body.angular_velocity_rad_s.length() < 1e-5);
        }
    }
}

#[test]
fn multiple_moving_impacts_are_ordered_within_one_substep() {
    let mut s = scene(vec![
        block("z", Vec3::new(-3., 2., 0.), Vec3::ONE),
        block("a", Vec3::Y * 2., Vec3::ONE),
        block("m", Vec3::new(3., 2., 0.), Vec3::ONE),
    ]);
    let mut first = SceneBody::rigid("z");
    first.velocity_m_s = Vec3::X * 60.;
    let result = simulate_scene_bodies(
        &mut s,
        &[first, SceneBody::rigid("a"), SceneBody::rigid("m")],
        1,
        &fast_settings(),
        None,
    )
    .unwrap();
    assert!(result.body_contacts >= 2, "{result:?}");
    for (body, (x, v)) in result.bodies.iter().zip([(2., 0.), (5., 60.), (-1., 0.)]) {
        assert!((body.center_m.x - x).abs() < 1e-5, "{result:?}");
        assert!((body.velocity_m_s.x - v).abs() < 1e-5);
    }
}

#[test]
fn continuous_impulses_follow_the_two_mass_restitution_solution() {
    for (ma, mb) in [(0.5, 4.), (1., 1.), (7., 0.25)] {
        for bounce in [0., 0.2, 0.75, 1.] {
            let mut cfg = fast_settings();
            cfg.contact.restitution = bounce;
            let mut a = SceneBody::rigid("a");
            a.mass_kg = ma;
            a.velocity_m_s = Vec3::X * 26.;
            let mut b = SceneBody::rigid("b");
            b.mass_kg = mb;
            b.velocity_m_s = Vec3::NEG_X * 26.;
            let mut parts = scene(vec![
                block("a", Vec3::new(-1.5, 2., 0.), Vec3::splat(0.5)),
                block("b", Vec3::new(1.5, 2., 0.), Vec3::splat(1.5)),
            ]);
            let report = simulate_scene_bodies(&mut parts, &[a, b], 1, &cfg, None).unwrap();
            let momentum = (ma - mb) * 26.;
            let after = [
                (momentum - mb * bounce * 52.) / (ma + mb),
                (momentum + ma * bounce * 52.) / (ma + mb),
            ];
            let impact = 2. / 52.;
            for (i, (body, speed)) in report.bodies.iter().zip(after).enumerate() {
                let sign = if i == 0 { 1. } else { -1. };
                let end = sign * (-1.5 + 26. * impact) + speed * (cfg.timestep_s - impact);
                assert!(
                    (body.velocity_m_s.x - speed).abs() < 1e-5
                        && (body.center_m.x - end).abs() < 1e-5,
                    "{report:?}"
                );
            }
        }
    }
}

#[test]
fn fast_pair_does_not_hit_through_a_static_proxy_or_publish_conflicting_drives() {
    let mut s = scene(vec![
        sheet("platform", 1, 1.5, 4.),
        block("above", Vec3::Y * 3., Vec3::splat(0.25)),
        block("below", Vec3::Y * 0.5, Vec3::splat(0.25)),
    ]);
    let below = s.parts[2].clone();
    let mut moving = SceneBody::rigid("above");
    moving.velocity_m_s = Vec3::NEG_Z * 40.;
    let cfg = fast_settings();
    let report = simulate_scene_bodies(
        &mut s,
        &[moving, SceneBody::rigid("below")],
        1,
        &cfg,
        Some("platform"),
    )
    .unwrap();
    assert_eq!(s.parts[2], below);
    assert!(
        report.proxy_contacts > 0 && report.body_contacts == 0 && report.floor_contacts == 0,
        "{report:?}"
    );
    assert!(report.bodies[0].velocity_m_s.z > 39.);
    let mut conflict = scene(vec![
        block("a", Vec3::new(-2., 2., 0.), Vec3::ONE),
        block("b", Vec3::new(2., 2., 0.), Vec3::ONE),
    ]);
    let saved = conflict.clone();
    let mut bindings = [drive("a", Axis3::X, 4.), drive("b", Axis3::X, -4.)];
    for b in &mut bindings {
        b.curve.keys[1].time_s = cfg.timestep_s;
    }
    let selected = [SceneBody::rigid("a"), SceneBody::rigid("b")];
    let error =
        simulate_scene_motion(&mut conflict, &selected, 1, &cfg, None, &bindings).unwrap_err();
    assert!(error.0.contains("prescribed rigid sweeps"), "{error:?}");
    assert_eq!(conflict, saved);
}

#[test]
fn dense_convex_pair_resolves_inside_the_default_solver_budget() {
    let ball = primitive(&Primitive::Icosphere {
        radius: 0.5,
        subdivisions: 3,
    })
    .unwrap();
    assert_eq!(ball.triangle_count(), 1280);
    let part = |id: &str, x: f32| Part {
        id: id.into(),
        mesh: ball.clone(),
        transform: Transform {
            translation: Vec3::new(x, 2., 0.),
            ..Default::default()
        },
        ..Default::default()
    };
    let mut scene = scene(vec![part("left", 0.), part("right", 0.98)]);
    let cfg = PhysicsSimConfig {
        gravity_m_s2: Vec3::ZERO,
        ..settings()
    };
    let report =
        simulate_scene(&mut scene, &["left".into(), "right".into()], 1, &cfg, None).unwrap();
    assert!(report.body_contacts > 0);
    let [a, b] = &report.bodies[..] else {
        panic!("missing sphere")
    };
    let distance = a.center_m.distance(b.center_m);
    // These are polyhedra, not sphere proxies: the gap is slightly below a diameter.
    assert!((0.999..1.).contains(&distance), "{distance}");
    assert!((a.center_m.x + b.center_m.x - 0.98).abs() < 1e-6);
}

#[test]
fn motion_preflight_counts_welding_fixed_work_and_pins_without_edits() {
    let mut s = scene(vec![
        block("solid", Vec3::new(-4., 2., 0.), Vec3::ONE),
        sheet("cloth", 2, 2., 1.),
        block("gel", Vec3::new(4., 2., 0.), Vec3::ONE),
    ]);
    let original = s.clone();
    let mut bodies = [
        SceneBody::rigid("solid"),
        fabric("gel", SceneBodyKind::SoftBody),
        fabric("cloth", SceneBodyKind::Cloth),
    ];
    bodies[2].pinned_vertices = vec![0, 2];
    let drives = [drive("cloth", Axis3::X, 0.1)];
    let cfg = PhysicsSimConfig {
        substeps: 2,
        iterations: 3,
        ..settings()
    };
    let p = preflight_scene_motion_detailed(&s, &bodies, 2, &cfg, None, &drives).unwrap();
    assert_eq!(s, original);
    assert_eq!(
        (
            p.body_count,
            p.rigid_count,
            p.cloth_count,
            p.soft_body_count,
            p.driven_count
        ),
        (3, 1, 1, 1, 1)
    );
    assert_eq!(
        (
            p.render_vertices,
            p.welded_vertices,
            p.pinned_particles,
            p.triangles
        ),
        (57, 25, 2, 32)
    );
    assert_eq!((p.substeps, p.solver_passes), (4, 12));
    // 992 base units, 12*(17 particle-solid probes + 9*27+8 grid
    // visits), 4*17 mandatory BVH root queries and 4*50 mandatory
    // self-query visits for the 20 facets. Actual contacts cost extra.
    assert_eq!(p.minimum_work_units, 4476);
    assert_eq!(p.max_steps_before_contacts, 4096);
    let json = serde_json::to_value(&p).unwrap();
    assert_eq!(json["work_limit"], 250_000_000);
    bodies.reverse();
    assert_eq!(
        preflight_scene_motion(&s, &bodies, 2, &cfg, None, &drives).unwrap(),
        p
    );
    let result = simulate_scene_motion(&mut s, &bodies, 2, &cfg, None, &drives).unwrap();
    assert_eq!(result.bodies.len(), p.body_count);
    assert_eq!(result.substeps, p.substeps);
}

#[test]
fn motion_preflight_limits_run_before_topology_and_refine_for_contact_work() {
    let mut s = scene(vec![block("cube", Vec3::Y, Vec3::ONE)]);
    s.parts[0].mesh.faces[0][0] = u32::MAX;
    let selected = [SceneBody::rigid("cube")];
    let cfg = PhysicsSimConfig {
        iterations: 64,
        substeps: 64,
        ..settings()
    };
    let e = preflight_scene_motion_detailed(&s, &selected, 4000, &cfg, None, &[]).unwrap_err();
    assert_eq!(
        (e.code, e.path.as_str()),
        ("simulation.work_limit", "/steps")
    );
    assert_eq!(
        (e.requested, e.limit),
        (Some(507_904_000), Some(250_000_000))
    );
    assert_eq!(
        simulate_scene_bodies(&mut s, &selected, 4000, &cfg, None)
            .unwrap_err()
            .0,
        e.to_string()
    );
    let mut s = scene(vec![sheet("a", 16, 2., 1.), sheet("b", 16, 3., 1.)]);
    let saved = s.clone();
    let panels = [
        fabric("a", SceneBodyKind::Cloth),
        fabric("b", SceneBodyKind::Cloth),
    ];
    let mut cfg = settings();
    let e = preflight_scene_motion_detailed(&s, &panels, 1500, &cfg, None, &[]).unwrap_err();
    assert_eq!(e.code, "simulation.work_limit");
    assert_eq!(e.requested, Some(357_960_000));
    assert!(simulate_scene_bodies(&mut s, &panels, 1500, &cfg, None).is_err());
    assert_eq!(s, saved);
    let short = preflight_scene_motion(&s, &panels, 1, &cfg, None, &[]).unwrap();
    assert_eq!(
        short.max_steps_before_contacts as u64,
        250_000_000 / 238_640
    );
    cfg.spring.thickness_m = 0.;
    let no_contact = preflight_scene_motion(&s, &panels, 1500, &cfg, None, &[]).unwrap();
    assert_eq!(no_contact.minimum_work_units, 39_384_000);
}

#[test]
fn motion_diagnostics_follow_request_order_and_explain_seam_pins_and_drives() {
    let s = scene(vec![
        block("cube", Vec3::Y, Vec3::ONE),
        sheet("banner", 2, 2., 1.),
    ]);
    let cfg = settings();
    let mut bodies = [SceneBody::rigid("cube"), SceneBody::rigid("banner")];
    // "banner" sorts first, but the requested path must remain index 1.
    let diagnose = |b: &[SceneBody], curves: &[AnimationCurveBinding]| {
        preflight_scene_motion_detailed(&s, b, 1, &cfg, None, curves).unwrap_err()
    };
    let e = diagnose(&bodies, &[]);
    assert_eq!(
        (e.code, e.path.as_str()),
        ("simulation.rigid_shape", "/bodies/1/part")
    );
    bodies[1].kind = SceneBodyKind::Cloth;
    let curve = drive("banner", Axis3::X, 1.);
    assert_eq!(
        diagnose(&bodies, std::slice::from_ref(&curve)).code,
        "simulation.missing_pins"
    );
    bodies[1].pinned_vertices = vec![0];
    let e = diagnose(&bodies, &[curve.clone(), curve]);
    assert_eq!(
        (e.code, e.path.as_str()),
        ("simulation.duplicate_drive", "/bindings/1/channel")
    );
    bodies[0].kind = SceneBodyKind::SoftBody;
    let positions = &s.parts[0].mesh.positions;
    let id = positions
        .iter()
        .enumerate()
        .skip(1)
        .find(|(_, p)| **p == positions[0])
        .unwrap()
        .0;
    bodies[0].pinned_vertices = vec![0, id as u32];
    let one = preflight_scene_motion(&s, &bodies[..1], 1, &cfg, None, &[]).unwrap();
    assert_eq!((one.pinned_particles, one.welded_vertices), (1, 8));
    bodies[0].pinned_vertices = (0..positions.len())
        .filter(|&i| !positions[..i].contains(&positions[i]))
        .map(|i| i as u32)
        .collect();
    assert_eq!(bodies[0].pinned_vertices.len(), 8);
    let e = diagnose(&bodies, &[]);
    assert_eq!(
        (e.code, e.path.as_str()),
        ("simulation.all_pinned", "/bodies/0/pinned_vertices")
    );
    assert!(e.hint.contains("welded"));
}

#[test]
fn estimate_nests_leaf_diagnostics_below_the_submission_object() {
    let s = scene(vec![sheet("panel", 2, 1., 1.)]);
    let mut bodies = [fabric("panel", SceneBodyKind::Cloth)];
    let mut cfg = settings();
    cfg.spring.thickness_m = -1.;
    let err = preflight_scene_motion_detailed(&s, &bodies, 1, &cfg, None, &[]).unwrap_err();
    assert_eq!(err.path, "/config/spring/thickness_m");
    cfg.spring.thickness_m = 0.002;
    bodies[0].pinned_vertices = vec![0, 8, 8];
    let err = preflight_scene_motion_detailed(&s, &bodies, 1, &cfg, None, &[]).unwrap_err();
    assert_eq!(err.path, "/bodies/0/pinned_vertices/2");
    assert_eq!(
        err.under("/commands/7").path,
        "/commands/7/bodies/0/pinned_vertices/2"
    );
}

#[test]
fn work_budget_hints_propose_shorter_trials_only_if_one_step_can_fit() {
    let s = scene(vec![block("cube", Vec3::Y, Vec3::ONE)]);
    let bodies = [SceneBody::rigid("cube")];
    let cfg = PhysicsSimConfig {
        iterations: 64,
        substeps: 64,
        ..settings()
    };
    let error = preflight_scene_motion_detailed(&s, &bodies, 4000, &cfg, None, &[]).unwrap_err();
    let report = serde_json::to_value(error.under("/commands/7")).unwrap();
    let trial = report["suggested_values"]["/commands/7/steps"]
        .as_u64()
        .unwrap() as u32;
    assert_eq!(trial, 984);
    let next = preflight_scene_motion_detailed(&s, &bodies, trial, &cfg, None, &[]).unwrap();
    assert!(next.minimum_work_units <= next.work_limit / 2);
    let hard = preflight_scene_motion_detailed(&s, &bodies, 4097, &cfg, None, &[]).unwrap_err();
    assert_eq!(
        serde_json::to_value(hard).unwrap()["suggested_values"]["/steps"],
        4096
    );

    let s = scene(vec![sheet("dense", 177, 2., 1.)]);
    let cloth = [fabric("dense", SceneBodyKind::Cloth)];
    let error = preflight_scene_motion_detailed(&s, &cloth, 1, &cfg, None, &[]).unwrap_err();
    assert_eq!(error.code, "simulation.work_limit");
    assert!(error.suggested_values.is_none());
    assert!(error.hint.contains("even one step"));
}

#[test]
fn detailed_motion_preserves_preflight_errors_and_the_exact_successful_result() {
    let s = scene(vec![
        block("z", Vec3::Y * 0.8, Vec3::ONE),
        sheet("a", 2, 2., 1.),
    ]);
    let mut bad = s.clone();
    let cfg = settings();
    let mut specs = [SceneBody::rigid("z"), SceneBody::rigid("a")];
    let before = preflight_scene_motion_detailed(&s, &specs, 5, &cfg, None, &[]).unwrap_err();
    assert_eq!(
        simulate_scene_motion_detailed(&mut bad, &specs, 5, &cfg, None, &[]).unwrap_err(),
        before
    );
    assert_eq!(bad, s);
    specs[1] = fabric("a", SceneBodyKind::Cloth);
    let mut classic = s.clone();
    let mut detailed = s;
    let a = simulate_scene_motion(&mut classic, &specs, 5, &cfg, None, &[]).unwrap();
    let b = simulate_scene_motion_detailed(&mut detailed, &specs, 5, &cfg, None, &[]).unwrap();
    assert_eq!((a, classic), (b, detailed));
}

#[test]
fn late_pin_floor_conflict_reports_original_body_and_substep_without_partial_publication() {
    let mut s = scene(vec![
        block("z", Vec3::new(5., 2., 0.), Vec3::ONE),
        sheet("a", 1, 1., 1.),
    ]);
    let saved = s.clone();
    let mut specs = [SceneBody::rigid("z"), fabric("a", SceneBodyKind::Cloth)];
    specs[0].velocity_m_s = Vec3::X;
    specs[1].pinned_vertices = vec![0, 1];
    let mut cfg = fast_settings();
    cfg.substeps = 2;
    let mut curve = drive("a", Axis3::Y, -2.);
    curve.curve.keys[1].time_s = cfg.timestep_s * 2.;
    let drivers = [curve];
    preflight_scene_motion_detailed(&s, &specs, 3, &cfg, None, &drivers).unwrap();
    let error =
        simulate_scene_motion_detailed(&mut s, &specs, 3, &cfg, None, &drivers).unwrap_err();
    assert_eq!(error.code, "simulation.boundary");
    assert_eq!(error.path, "/bodies/1/pinned_vertices");
    assert!(error.message.contains("step 2, substep 2/2"), "{error}");
    assert_eq!(s, saved);
    assert_eq!(
        simulate_scene_motion(&mut s, &specs, 3, &cfg, None, &drivers)
            .unwrap_err()
            .0,
        error.to_string()
    );
    assert_eq!(s, saved);
}

#[test]
fn late_curve_overflow_and_mutually_driven_sweeps_keep_original_request_indices() {
    let mut s = scene(vec![
        block("a", Vec3::new(-2., 2., 0.), Vec3::ONE),
        block("b", Vec3::new(2., 2., 0.), Vec3::ONE),
    ]);
    let saved = s.clone();
    let cfg = fast_settings();
    let specs = [SceneBody::rigid("b"), SceneBody::rigid("a")];
    let mut curves = [drive("b", Axis3::X, -4.), drive("a", Axis3::X, 4.)];
    for drive in &mut curves {
        drive.curve.keys[1].time_s = cfg.timestep_s;
    }
    let e = simulate_scene_motion_detailed(&mut s, &specs, 1, &cfg, None, &curves).unwrap_err();
    assert_eq!(e.code, "simulation.contact_pair");
    assert_eq!(e.path, "/bodies/0/part");
    assert!(e.message.contains("bodies 1 and 0"), "{e}");
    assert_eq!(s, saved);
    let mut bindings = [drive("b", Axis3::X, 0.1), drive("a", Axis3::Y, 0.2)];
    bindings[1]
        .curve
        .modifiers
        .push(forge_core::CurveModifier::Noise {
            amplitude: 0.01,
            frequency_hz: f32::MAX,
            seed: 11,
        });
    preflight_scene_motion_detailed(&s, &specs, 12, &cfg, None, &bindings).unwrap();
    let e = simulate_scene_motion_detailed(&mut s, &specs, 12, &cfg, None, &bindings).unwrap_err();
    assert_eq!(e.code, "simulation.curve_sample");
    assert_eq!(e.path, "/bindings/1/curve");
    assert!(e.message.contains("step 11, substep 1/1"), "{e}");
    assert_eq!(s, saved);
}

#[test]
fn dynamic_budget_replays_only_the_completed_prefix_not_the_overrunning_frame() {
    let mut s = scene(vec![
        block("lower", Vec3::Y * 0.5, Vec3::ONE),
        block("upper", Vec3::Y * 1.5, Vec3::ONE),
    ]);
    let saved = s.clone();
    let specs = [SceneBody::rigid("upper"), SceneBody::rigid("lower")];
    let cfg = PhysicsSimConfig {
        iterations: 39,
        substeps: 25,
        gravity_m_s2: Vec3::ZERO,
        ..Default::default()
    };
    // 4,000 * 25 * (39 * 64 + 4) fills the fixed budget exactly, leaving
    // no room for the dynamic SAT and resting support queries.
    let estimate = preflight_scene_motion_detailed(&s, &specs, 4000, &cfg, None, &[]).unwrap();
    assert_eq!(estimate.minimum_work_units, estimate.work_limit);
    let error = simulate_scene_motion_detailed(&mut s, &specs, 4000, &cfg, None, &[]).unwrap_err();
    assert_eq!(s, saved);
    assert_eq!(error.code, "simulation.dynamic_work_limit");
    assert_eq!(error.limit, Some(estimate.work_limit));
    assert!(error.requested.unwrap() > estimate.work_limit);
    let json = serde_json::to_value(&error).unwrap();
    let trial = json["suggested_values"]["/steps"].as_u64().unwrap() as u32;
    assert!(trial > 0 && trial < 4000);
    assert!(error.message.starts_with(&format!("step {},", trial + 1)));
    let report = simulate_scene_motion_detailed(&mut s, &specs, trial, &cfg, None, &[]).unwrap();
    assert_eq!(report.steps, trial);
    assert!(report.body_contacts > 0);
}

#[test]
fn nonuniform_parent_shear_is_addressed_before_publishing_other_staged_parts() {
    let mut parent = block("parent", Vec3::Y * 4., Vec3::ONE);
    parent.transform.scale = Vec3::new(2., 1., 1.);
    let mut child = block("z", Vec3::ZERO, Vec3::ONE);
    child.parent = Some("parent".into());
    let mut s = scene(vec![
        parent,
        child,
        block("a", Vec3::new(5., 3., 0.), Vec3::ONE),
    ]);
    let saved = s.clone();
    let mut specs = [SceneBody::rigid("z"), SceneBody::rigid("a")];
    specs[1].velocity_m_s = Vec3::X;
    let cfg = fast_settings();
    let mut binding = drive("z", Axis3::Z, 0.5);
    binding.channel = AnimationCurveChannel::Rotation { axis: Axis3::Z };
    binding.curve.keys[1].time_s = cfg.timestep_s;
    let e = simulate_scene_motion_detailed(&mut s, &specs, 1, &cfg, None, &[binding]).unwrap_err();
    assert_eq!(e.code, "simulation.publish");
    assert_eq!(e.path, "/bodies/0/part");
    assert!(e.message.contains("shear"), "{e}");
    assert_eq!(s, saved);
}

#[path = "simulation/strips.rs"]
mod strips;

#[path = "simulation/hinge.rs"]
mod hinge;

#[path = "simulation/precision.rs"]
mod precision;

#[test]
fn static_proxy_forecast_counts_welded_supports_and_particles_each_pass() {
    let s = scene(vec![
        sheet("platform", 1, 0.2, 4.),
        block("cube", Vec3::Y * 1.5, Vec3::splat(0.25)),
        sheet("fabric", 3, 2., 0.5),
    ]);
    let specs = [
        SceneBody::rigid("cube"),
        fabric("fabric", SceneBodyKind::Cloth),
    ];
    let cfg = settings();
    let plain = preflight_scene_motion(&s, &specs, 12, &cfg, None, &[]).unwrap();
    let guarded = preflight_scene_motion(&s, &specs, 12, &cfg, Some("platform"), &[]).unwrap();
    assert_eq!(guarded.welded_vertices, 8 + 16);
    assert_eq!(
        guarded.minimum_work_units - plain.minimum_work_units,
        24 * guarded.solver_passes
    );
}

#[test]
fn static_proxy_limit_rejects_before_simulating_or_editing() {
    let mut s = scene(vec![
        sheet("platform", 1, 0.2, 4.),
        block("cube", Vec3::Y * 1.5, Vec3::splat(0.25)),
    ]);
    let saved = s.clone();
    let cfg = PhysicsSimConfig {
        iterations: 40,
        substeps: 40,
        ..Default::default()
    };
    let specs = [SceneBody::rigid("cube")];
    let plain = preflight_scene_motion(&s, &specs, 4096, &cfg, None, &[]).unwrap();
    let preflight =
        preflight_scene_motion_detailed(&s, &specs, 4096, &cfg, Some("platform"), &[]).unwrap_err();
    let error = simulate_scene_motion_detailed(&mut s, &specs, 4096, &cfg, Some("platform"), &[])
        .unwrap_err();
    assert_eq!(error, preflight);
    assert_eq!(s, saved);
    assert_eq!(error.code, "simulation.work_limit");
    assert_eq!(error.path, "/steps");
    assert_eq!(
        error.requested,
        Some(plain.minimum_work_units + 8 * plain.solver_passes)
    );
    assert_eq!(error.limit, Some(plain.work_limit));
}
