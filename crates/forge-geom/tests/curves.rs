use forge_core::{
    AnimationCurve, AnimationCurveBinding, AnimationCurveChannel, Axis3, CurveInterpolation,
    CurveKey, CurveModifier, Part, PhysicsSimConfig, Scene, SceneBody, Transform, Vec2, Vec3,
};
use forge_geom::{
    evaluate_fcurve, preflight_scene_motion_detailed, primitive, simulate_scene_motion_detailed,
    CurveSampler, Primitive,
};
use serde_json::json;

fn key(time_s: f32, value: f32) -> CurveKey {
    CurveKey {
        time_s,
        value,
        interpolation: CurveInterpolation::Bezier,
        in_handle: None,
        out_handle: None,
    }
}

fn ramp(start: f32, end: f32) -> AnimationCurve {
    AnimationCurve {
        keys: vec![key(start, 0.), key(end, 1.)],
        modifiers: vec![],
    }
}

#[test]
fn short_segments_keep_their_shape_when_shifted_far_from_the_time_origin() {
    for start in [0., 1_000_000., -1_000_000.] {
        for span in [0.125, 1., 16.] {
            let curve = ramp(start, start + span);
            let sampler = CurveSampler::new(&curve).unwrap();
            assert_eq!(sampler.sample(start + span * 0.5).unwrap(), 0.5);
        }
    }
    let mut base = ramp(0., 1.);
    base.keys[0].out_handle = Some(Vec2::new(0.125, -0.2));
    base.keys[1].in_handle = Some(Vec2::new(0.75, 1.5));
    let mut shifted = base.clone();
    for k in &mut shifted.keys {
        k.time_s += 1_000_000.;
        for h in [&mut k.in_handle, &mut k.out_handle].into_iter().flatten() {
            h.x += 1_000_000.;
        }
    }
    for i in 0..=16 {
        let time = i as f32 / 16.;
        assert_eq!(
            evaluate_fcurve(&base, time).unwrap(),
            evaluate_fcurve(&shifted, time + 1_000_000.).unwrap()
        );
    }
    let extreme = ramp(-f32::MAX, f32::MAX);
    assert_eq!(evaluate_fcurve(&extreme, 0.).unwrap(), 0.5);
}

#[test]
fn immutable_sampler_supports_random_access_cycles_and_noise() {
    let mut curve = ramp(-0.5, 1.5);
    curve.keys.insert(1, key(0.125, 1.25));
    curve.keys[0].interpolation = CurveInterpolation::Stepped;
    curve.modifiers = vec![
        CurveModifier::Cycles {
            before: true,
            after: true,
        },
        CurveModifier::Noise {
            amplitude: 0.025,
            frequency_hz: 5.,
            seed: 91,
        },
    ];
    let sampler = CurveSampler::new(&curve).unwrap();
    let rendered: Vec<_> = (0..1000)
        .map(|i| sampler.sample(i as f32 / 100. - 4.).unwrap().to_bits())
        .collect();
    for i in (0..1000).rev() {
        let t = i as f32 / 100. - 4.;
        assert_eq!(rendered[i], evaluate_fcurve(&curve, t).unwrap().to_bits());
        assert_eq!(rendered[i], sampler.sample(t).unwrap().to_bits());
    }
    assert!(sampler.sample(f32::NAN).is_err());
    assert!(CurveSampler::new(&AnimationCurve::default()).is_err());
}

fn motion() -> (Scene, [SceneBody; 1]) {
    let part = Part {
        id: "part".into(),
        transform: Transform {
            translation: Vec3::Y * 2.,
            ..Default::default()
        },
        mesh: primitive(&Primitive::Box { size: Vec3::ONE }).unwrap(),
        ..Default::default()
    };
    (
        Scene {
            parts: vec![part],
            ..Default::default()
        },
        [SceneBody::rigid("part")],
    )
}

fn binding(curve: AnimationCurve) -> AnimationCurveBinding {
    AnimationCurveBinding {
        target: "part".into(),
        channel: AnimationCurveChannel::Translation { axis: Axis3::X },
        curve,
    }
}

#[test]
fn crossing_handles_fail_before_the_first_step_and_can_be_restored_in_wire_coordinates() {
    let (mut scene, bodies) = motion();
    let original = scene.clone();
    let mut curve = ramp(0., 1.);
    curve.keys[0].out_handle = Some(Vec2::new(0.95, 0.));
    curve.keys[1].in_handle = Some(Vec2::new(0.05, 1.));
    let bindings = [binding(curve)];
    let cfg = PhysicsSimConfig::default();
    let e =
        preflight_scene_motion_detailed(&scene, &bodies, 30, &cfg, None, &bindings).unwrap_err();
    assert_eq!(e.code, "simulation.invalid_curve");
    assert_eq!(e.path, "/bindings/0/curve/keys/0/out_handle/0");
    assert_eq!(
        simulate_scene_motion_detailed(&mut scene, &bodies, 30, &cfg, None, &bindings).unwrap_err(),
        e
    );
    assert_eq!(scene, original);
    let mut request = json!({"commands":[{"bindings":bindings}]});
    let issue = serde_json::to_value(e.under("/commands/0")).unwrap();
    let edits = &issue["suggested_values"];
    assert_eq!(
        edits,
        &json!({
            "/commands/0/bindings/0/curve/keys/0/out_handle":null,
            "/commands/0/bindings/0/curve/keys/1/in_handle":null
        })
    );
    for (path, value) in edits.as_object().unwrap() {
        *request.pointer_mut(path).unwrap() = value.clone();
    }
    let fixed: Vec<AnimationCurveBinding> =
        serde_json::from_value(request["commands"][0]["bindings"].clone()).unwrap();
    let report =
        simulate_scene_motion_detailed(&mut scene, &bodies, 30, &cfg, None, &fixed).unwrap();
    assert!((report.bodies[0].center_m.x - 0.5).abs() < 1e-6);
}

#[test]
fn long_animated_sequences_use_a_binary_lookup_not_a_key_scan_at_every_substep() {
    let (mut scene, bodies) = motion();
    let keys = (0..4096)
        .map(|i| key(i as f32 / 60., (i as f32 * 0.003).sin() * 0.1))
        .collect();
    let bindings = [binding(AnimationCurve {
        keys,
        modifiers: vec![],
    })];
    let cfg = PhysicsSimConfig {
        substeps: 64,
        ..Default::default()
    };
    let estimate =
        preflight_scene_motion_detailed(&scene, &bodies, 4096, &cfg, None, &bindings).unwrap();
    assert_eq!(estimate.minimum_work_units, (31 * 6 + 13) * 4096 * 64);
    assert_eq!(estimate.max_steps_before_contacts, 4096);
    let report =
        simulate_scene_motion_detailed(&mut scene, &bodies, 8, &cfg, None, &bindings).unwrap();
    let expected = evaluate_fcurve(&bindings[0].curve, 8. * cfg.timestep_s).unwrap();
    assert!((report.bodies[0].center_m.x - expected).abs() < 1e-6);
    let mut invalid = bindings;
    invalid[0].curve.keys.push(key(1000., 0.));
    let e = preflight_scene_motion_detailed(&scene, &bodies, 1, &cfg, None, &invalid).unwrap_err();
    assert_eq!(e.code, "simulation.curve_keys");
    assert_eq!((e.requested, e.limit), (Some(4097), Some(4096)));
}
