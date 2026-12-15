use forge_core::*;
use forge_geom::*;

fn bone(name: &str, parent: Option<usize>, offset: Vec3) -> Bone {
    Bone {
        name: name.into(),
        parent,
        bind: Transform {
            translation: offset,
            ..Default::default()
        },
        limits: None,
    }
}

fn branch() -> Skeleton {
    Skeleton {
        bones: vec![
            bone("base", None, Vec3::ZERO),
            bone("x", Some(0), Vec3::X),
            bone("y", Some(0), Vec3::Y),
            bone("other", None, Vec3::X * 4.),
            bone("other_tip", Some(3), Vec3::Z),
        ],
    }
}

fn chain(names: &[&str], target: Vec3) -> IkChain {
    IkChain {
        bones: names.iter().map(|s| s.to_string()).collect(),
        target,
        pole: Some(Vec3::Z),
        tolerance_m: 1e-5,
        iterations: 64,
    }
}

fn targets(offset: Vec3) -> [IkChain; 3] {
    let q = Quat::from_rotation_z(1.2) * Quat::from_rotation_x(0.63);
    [
        chain(&["base", "x"], offset + q * Vec3::X),
        chain(&["base", "y"], offset + q * Vec3::Y),
        chain(&["other", "other_tip"], Vec3::X * 4. + Vec3::Y),
    ]
}

#[test]
fn shared_rotation_refines_both_effectors_and_independent_limb_without_order_bias() {
    let s = branch();
    let mut requests = targets(Vec3::ZERO);
    let input = BonePose::from([("x".into(), Quat::from_rotation_y(0.42))]);
    let solution = solve_ik_chains(&s, &requests, &input).unwrap();
    assert!(
        solution.converged && solution.iterations > 0,
        "{solution:?}"
    );
    assert_eq!(solution.pose["x"], input["x"]);
    let fk = solve_fk(&s, &solution.pose).unwrap();
    for (i, goal) in [1, 2, 4].into_iter().zip(&requests) {
        assert!(fk[i].w_axis.truncate().distance(goal.target) <= goal.tolerance_m);
        assert!(solution.residuals_m[&s.bones[i].name] <= goal.tolerance_m);
    }
    requests.reverse();
    assert_eq!(solve_ik_chains(&s, &requests, &input).unwrap(), solution);
    assert!(serde_json::to_string(&solution).is_ok());
}

#[test]
fn constraints_and_unreachable_targets_report_residuals_not_false_success() {
    let mut s = branch();
    s.bones[0].limits = Some(JointLimits::Euler {
        min_degrees: Vec3::ZERO,
        max_degrees: Vec3::ZERO,
    });
    let goals = [
        chain(&["base", "x"], Vec3::X * 10.),
        chain(&["base", "y"], Vec3::X),
    ];
    let solution = solve_ik_chains(&s, &goals, &BonePose::new()).unwrap();
    assert!(!solution.converged);
    assert!((solution.residuals_m["x"] - 9.).abs() < 1e-5);
    assert!((solution.residuals_m["y"] - 2f32.sqrt()).abs() < 1e-5);
    let fk = solve_fk(&s, &solution.pose).unwrap();
    assert_eq!(fk[1].w_axis.truncate(), Vec3::X);
    assert_eq!(fk[2].w_axis.truncate(), Vec3::Y);
}

#[test]
fn rejects_corrupt_chains_before_publishing_an_inconsistent_solution() {
    let s = branch();
    let c = chain(&["base", "x"], Vec3::X);
    for invalid in [
        vec![],
        vec![c.clone(), c.clone()],
        vec![chain(&["base", "other_tip"], Vec3::X)],
        vec![chain(&["base", "x"], Vec3::NAN)],
        vec![chain(&["x"], Vec3::X)],
        vec![chain(&["base", "missing"], Vec3::X)],
        vec![c; 33],
    ] {
        assert!(solve_ik_chains(&s, &invalid, &BonePose::new()).is_err());
    }
}

fn curve(start: f32, end: f32) -> AnimationCurve {
    let keys = [(0., start), (1., end)]
        .map(|(time_s, value)| CurveKey {
            time_s,
            value,
            interpolation: CurveInterpolation::Stepped,
            in_handle: None,
            out_handle: None,
        })
        .to_vec();
    AnimationCurve {
        keys,
        modifiers: vec![],
    }
}

fn box_part(id: &str, translation: Vec3) -> Part {
    Part {
        id: id.into(),
        transform: Transform {
            translation,
            ..Default::default()
        },
        mesh: primitive(&Primitive::Box { size: Vec3::ONE }).unwrap(),
        ..Default::default()
    }
}

fn body() -> RigDocument {
    let mut doc = RigDocument {
        skeleton: Skeleton {
            bones: vec![
                bone("fixed", None, Vec3::ZERO),
                bone("twist", Some(0), Vec3::ZERO),
            ],
        },
        ..Default::default()
    };
    doc.scene.parts.push(box_part("body", Vec3::Y));
    let cfg = SkinningConfig {
        method: SkinningMethod::Geodesic,
        ..Default::default()
    };
    auto_skin_parts(&mut doc, &["body".into()], &cfg).unwrap();
    assert!(doc.skins["body"]
        .iter()
        .all(|w| w.weights == [0.5, 0.5, 0., 0.]));
    doc
}

#[test]
fn authored_twist_and_secondary_motion_preserve_volume_with_geodesic_dq() {
    let doc = body();
    let block = curve(0., 120f32.to_radians());
    let smooth = spline_blocking(&block, 0.).unwrap();
    assert_eq!(evaluate_fcurve(&block, 0.5).unwrap(), 0.);
    assert!((evaluate_fcurve(&smooth, 0.5).unwrap() - 60f32.to_radians()).abs() < 1e-5);
    let mut clip = AuthoredCurveClip {
        name: "twist".into(),
        duration_s: 1.,
        bindings: vec![AnimationCurveBinding {
            target: "twist".into(),
            channel: AnimationCurveChannel::Rotation { axis: Axis3::Y },
            curve: smooth,
        }],
    };
    let linear = sample_authored_clip_scene(&doc, &clip, &[], 1.).unwrap();
    let mode = SkinningMode::DualQuaternion;
    let dq = sample_authored_clip_scene_with_mode(&doc, &clip, &[], 1., mode).unwrap();
    let volume = |s: &Scene| signed_volume(&s.parts[0].mesh);
    assert!((volume(&linear) - 0.25).abs() < 1e-5);
    assert!((volume(&dq) - 1.).abs() < 1e-5);
    let mut state = RigidState::default();
    let cfg = PhysicsSimConfig::default();
    let (scene, stats) =
        sample_secondary_clip_with_mode(&doc, &clip, 1., &mut state, &cfg, None, mode).unwrap();
    assert!(stats.minimum_z_m >= 0. && state.velocity_m_s.z < 0.);
    assert!((volume(&scene) - 1.).abs() < 1e-5);
    let previous = state;
    clip.bindings[0].channel = AnimationCurveChannel::Scale { axis: Axis3::Y };
    clip.bindings[0].curve = curve(1., 2.);
    assert!(
        sample_secondary_clip_with_mode(&doc, &clip, 1., &mut state, &cfg, None, mode).is_err()
    );
    assert_eq!(state, previous);
}

#[test]
fn selected_bind_uses_world_space_and_is_atomic_on_failure() {
    let mut doc = RigDocument {
        skeleton: Skeleton {
            bones: vec![
                bone("left", None, Vec3::ZERO),
                bone("right", None, Vec3::X * 10.),
            ],
        },
        ..Default::default()
    };
    let parent = box_part("parent", Vec3::X * 10.);
    let mut child = box_part("child", Vec3::ZERO);
    child.parent = Some("parent".into());
    child.transform.scale.x = -1.;
    doc.scene.parts = vec![parent, child];
    let cfg = SkinningConfig {
        method: SkinningMethod::Geodesic,
        ..Default::default()
    };
    auto_skin_parts(&mut doc, &["child".into()], &cfg).unwrap();
    assert!(doc.skins["child"]
        .iter()
        .all(|w| *w == VertexSkinWeights::rigid(1)));
    let original = doc.clone();
    for invalid in [
        vec!["parent".into(), "missing".into()],
        vec!["parent".into(), "parent".into()],
    ] {
        assert!(auto_skin_parts(&mut doc, &invalid, &cfg).is_err());
        assert_eq!(doc, original);
    }
}

#[test]
fn sampled_authored_translation_is_applied_before_ik_and_floor_after() {
    let mut doc = RigDocument {
        skeleton: branch(),
        ..Default::default()
    };
    let p = box_part("marker", Vec3::X);
    doc.skins.insert(
        p.id.clone(),
        vec![VertexSkinWeights::rigid(1); p.mesh.positions.len()],
    );
    doc.scene.parts.push(p);
    let clip = AuthoredCurveClip {
        name: "lift".into(),
        duration_s: 1.,
        bindings: vec![AnimationCurveBinding {
            target: "base".into(),
            channel: AnimationCurveChannel::Translation { axis: Axis3::Y },
            curve: curve(0., 2.),
        }],
    };
    let goals = targets(Vec3::Y * 2.);
    let mode = SkinningMode::DualQuaternion;
    let (free, solution) = sample_ik_clip_scene(&doc, &clip, &goals, &[], 1., mode).unwrap();
    assert!(solution.converged, "{solution:?}");
    let center = free.part_world_bounds("marker").unwrap().unwrap().center();
    // The transformed AABB center for this symmetric cube is the effector.
    assert!(center.distance(goals[0].target) < 1e-5, "{center:?}");
    let contact = FloorContactConstraint {
        bone: "x".into(),
        floor_z: 0.,
        start_s: 0.,
        end_s: 1.,
        anchor: None,
    };
    let (grounded, _) = sample_ik_clip_scene(&doc, &clip, &goals, &[contact], 1., mode).unwrap();
    let m = grounded.world_matrix("marker").unwrap();
    let floor = grounded.parts[0]
        .mesh
        .positions
        .iter()
        .map(|&v| m.transform_point3(v).y)
        .fold(f32::INFINITY, f32::min);
    assert!(floor.abs() < 1e-5);
}

#[test]
fn shared_effector_half_turns_do_not_stall_at_the_jacobian_singularity() {
    let s = branch();
    let mut requests = targets(Vec3::ZERO);
    // A deterministic orientation grid, including 180° around each axis
    // and opposite targets whose initial local derivative is zero.
    let step = std::f32::consts::FRAC_PI_4;
    for z in 0..8 {
        for x in 0..8 {
            for y in 0..8 {
                let q = Quat::from_rotation_z(z as f32 * step)
                    * Quat::from_rotation_x(x as f32 * step)
                    * Quat::from_rotation_y(y as f32 * step);
                requests[0].target = q * Vec3::X;
                requests[1].target = q * Vec3::Y;
                let sol = solve_ik_chains(&s, &requests[..2], &BonePose::new()).unwrap();
                assert!(sol.converged, "angles zxy={z},{x},{y}: {sol:?}");
            }
        }
    }
}
