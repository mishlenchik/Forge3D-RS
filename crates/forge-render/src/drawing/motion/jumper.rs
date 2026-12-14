//! Small original articulated courier. Metres, 24 fps; independent shell,
//! suspension and delayed aerial controls. Only the sole path is constrained.
use forge_core::*;
use forge_geom::{evaluate_fcurve, lock_floor_contact, primitive, spline_blocking, Primitive};
use Vec3 as V;
fn curve(time: f32, keys: &[(f32, f32)], delay: f32) -> Result<f32> {
    let block = AnimationCurve {
        keys: keys
            .iter()
            .map(|&(f, value)| CurveKey {
                time_s: f / 24.,
                value,
                interpolation: CurveInterpolation::Stepped,
                in_handle: None,
                out_handle: None,
            })
            .collect(),
        modifiers: vec![],
    };
    if time < 6. / 24. {
        evaluate_fcurve(&block, time)
    } else {
        evaluate_fcurve(&spline_blocking(&block, delay / 24.)?, time)
    }
}
fn root(t: f32) -> Result<(f32, f32)> {
    let x = curve(t, &[(0., -0.30), (6., -0.30), (17., 0.30), (27., 0.30)], 0.)?;
    let h = curve(
        t,
        &[(0., 0.), (6., 0.), (13., 0.40), (17., -0.012), (27., 0.)],
        0.,
    )?;
    Ok((x, h))
}
pub(super) fn sole(frame: f32, sign: i32) -> Result<V> {
    let t = frame / 24.;
    let (x, h) = root(t)?;
    let s = sign as f32;
    let z = -s * 0.054;
    let floor = FloorContactConstraint {
        bone: format!("sole{sign}"),
        floor_z: 0.,
        start_s: if frame <= 6. { 0. } else { 17. / 24. },
        end_s: if frame <= 6. { 6. / 24. } else { 27. / 24. },
        anchor: Some(V::new(
            if frame <= 6. { -0.30 } else { 0.30 } + s * 0.175,
            -z,
            0.,
        )),
    };
    let sole = FloorContactConstraint::authored_to_engine(lock_floor_contact(
        V::new(
            x + s * (0.175 + h * 0.32),
            -z - s * h * 0.23,
            h * (1. + 0.18 * s),
        ),
        &floor,
        t,
    )?);
    Ok(sole)
}
pub(super) fn poses() -> Result<Vec<Scene>> {
    let mut out = vec![];
    // Rounded inner lips and rolled outer shells; no infinitely sharp cylinder rims.
    let mut boot = primitive(&Primitive::Lathe {
        profile: [
            (0.86, 0.),
            (0.96, 0.06),
            (1., 0.26),
            (0.95, 0.72),
            (0.76, 0.97),
            (0.63, 1.),
        ]
        .map(|(r, h)| Vec2::new(r, h))
        .to_vec(),
        segments: 32,
    })?;
    for p in &mut boot.positions {
        p.x = p.x.signum() * p.x.abs().powf(0.55);
        p.z = p.z.signum() * p.z.abs().powf(0.55)
    }
    let shell = primitive(&Primitive::Lathe {
        profile: [
            (0.5, -1.),
            (0.77, -0.87),
            (0.94, -0.61),
            (1., -0.29),
            (1., 0.28),
            (0.94, 0.61),
            (0.76, 0.87),
            (0.5, 1.),
        ]
        .map(|(r, h)| Vec2::new(r, h))
        .to_vec(),
        segments: 40,
    })?;
    let pivot = primitive(&Primitive::Lathe {
        profile: [
            (0.76, -1.),
            (0.97, -0.9),
            (1., -0.77),
            (1., 0.79),
            (0.96, 0.94),
            (0.82, 1.),
        ]
        .map(|(r, h)| Vec2::new(r, h))
        .to_vec(),
        segments: 24,
    })?;
    let glass = primitive(&Primitive::UvSphere {
        radius: 1.,
        segments: 32,
        rings: 16,
    })?;
    let axial = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    let mat = |c: [f32; 4], metallic, roughness| Material {
        base_color: c,
        metallic,
        roughness,
        name: "brushed_steel".into(),
        ..Default::default()
    };
    let lacquer = mat([0.78, 0.082, 0.013, 1.], 0.34, 0.36);
    let carbon = mat([0.036, 0.047, 0.062, 1.], 0.6, 0.45);
    let steel = mat([0.29, 0.38, 0.46, 1.], 0.83, 0.26);
    let ceramic = mat([0.022, 0.076, 0.125, 1.], 0.67, 0.3);
    let led = Material {
        emissive: [0.015, 1.6, 3.8],
        ..ceramic.clone()
    };
    for (frame, title) in [
        (1, "HOLD"),
        (5, "ANTICIPATION"),
        (9, "LAUNCH"),
        (13, "APEX"),
        (19, "OVERSHOOT"),
        (27, "SETTLE"),
    ] {
        let t = frame as f32 / 24.;
        let (x, h) = root(t)?;
        let lift = curve(
            t,
            &[
                (0., 0.54),
                (4., 0.32),
                (6., 0.32),
                (9., 0.64),
                (13., 0.50),
                (17., 0.58),
                (19., 0.31),
                (23., 0.594),
                (27., 0.54),
            ],
            0.,
        )?;
        let pitch = curve(
            t,
            &[
                (0., 0.),
                (4., 0.40),
                (6., 0.40),
                (10., -0.21),
                (14., 0.24),
                (19., 0.43),
                (23., -0.11),
                (27., 0.),
            ],
            0.,
        )?;
        let antenna = curve(
            t,
            &[
                (0., 0.28),
                (4., 0.91),
                (6., 0.91),
                (10., -0.39),
                (14., 0.5),
                (19., 0.92),
                (23., -0.16),
                (27., 0.28),
            ],
            1.3,
        )?;
        let tilt = Quat::from_rotation_y(0.39)
            * Quat::from_rotation_x(pitch)
            * Quat::from_rotation_z(-pitch * 0.68);
        let hub = V::new(x + pitch * 0.12, lift + h.max(0.), 0.);
        let center = hub + tilt * V::Y * 0.257;
        let mut scene = Scene {
            name: format!("KESTREL / F{frame:02}    {title}"),
            parts: vec![],
            ..Default::default()
        };
        let mut part =
            |id: &str, m: &Mesh, translation: V, rotation: Quat, scale: V, material: &Material| {
                scene.parts.push(Part {
                    id: id.into(),
                    mesh: m.clone(),
                    transform: Transform {
                        translation,
                        rotation,
                        scale,
                        rotation_deg: None,
                    },
                    material: material.clone(),
                    ..Default::default()
                })
            };
        let at = |a, b, c| center + tilt * V::new(a, b, c);
        part(
            "hull",
            &shell,
            center,
            tilt,
            V::new(0.322, 0.247, 0.246),
            &lacquer,
        );
        part(
            "protective-lip",
            &pivot,
            at(0., -0.172, 0.),
            tilt,
            V::new(0.295, 0.027, 0.226),
            &carbon,
        );
        part(
            "hip",
            &pivot,
            hub,
            tilt,
            V::new(0.184, 0.092, 0.13),
            &ceramic,
        );
        for (i, (r, z, depth, m)) in [
            (0.176, 0.18, 0.068, &carbon),
            (0.151, 0.239, 0.036, &steel),
            (0.130, 0.268, 0.019, &ceramic),
            (0.105, 0.281, 0.017, &led),
            (0.092, 0.294, 0.017, &carbon),
            (0.055, 0.309, 0.025, &ceramic),
            (0.025, 0.329, 0.009, &led),
        ]
        .into_iter()
        .enumerate()
        {
            part(
                &format!("aperture{i}"),
                if i > 4 { &glass } else { &pivot },
                at(0., 0.017, z),
                tilt * axial,
                V::new(r, depth, r),
                m,
            );
        }
        let stalk = tilt * Quat::from_rotation_z(antenna);
        let root = at(-0.146, 0.206, 0.);
        part(
            "telemetry",
            &pivot,
            root + stalk * V::Y * 0.118,
            stalk,
            V::new(0.012, 0.121, 0.012),
            &carbon,
        );
        part(
            "cap",
            &shell,
            root + stalk * V::Y * 0.24,
            stalk,
            V::splat(0.031),
            &led,
        );
        for sign in [-1, 1] {
            let s = sign as f32;
            let hip = hub + tilt * V::X * (s * 0.138);
            let sole = sole(frame as f32, sign)?;
            let ankle = sole + V::Y * 0.092;
            let knee = ankle.lerp(hip, 0.5)
                + V::new(0.32 + s * 0.68, 0., 1.) * (0.038 + (0.65 - lift) * 0.43);
            part(
                &format!("sole{sign}"),
                &boot,
                sole,
                Quat::from_rotation_y(0.25),
                V::new(0.104, 0.043, 0.152),
                &carbon,
            );
            part(
                &format!("shoe{sign}"),
                &boot,
                sole + V::Y * 0.037,
                Quat::from_rotation_y(0.25),
                V::new(0.094, 0.068, 0.132),
                &lacquer,
            );
            for (j, (a, b)) in [(ankle, knee), (knee, hip)].into_iter().enumerate() {
                let axis = Quat::from_rotation_arc(V::Y, (b - a).normalize());
                let d = a.distance(b);
                part(
                    &format!("rod{sign}-{j}"),
                    &pivot,
                    a.lerp(b, 0.5),
                    axis,
                    V::new(0.046, d * 0.54, 0.046),
                    &steel,
                );
                part(
                    &format!("cuff{sign}-{j}"),
                    &pivot,
                    a.lerp(b, 0.33),
                    axis,
                    V::new(0.063, d * 0.23, 0.063),
                    &ceramic,
                );
            }
            part(
                &format!("knee{sign}"),
                &shell,
                knee,
                axial,
                V::new(0.082, 0.079, 0.082),
                &carbon,
            );
            part(
                &format!("knee-cap{sign}"),
                &pivot,
                knee + V::Z * 0.075,
                axial,
                V::new(0.05, 0.014, 0.05),
                &steel,
            );
            let roll = tilt * Quat::from_rotation_z(s * (0.9 + pitch));
            part(
                &format!("pod{sign}"),
                &pivot,
                at(0.305 * s, 0., 0.),
                roll,
                V::new(0.081, 0.119, 0.092),
                &ceramic,
            );
            part(
                &format!("tip{sign}"),
                &pivot,
                at(0.305 * s, 0., 0.) - roll * V::Y * 0.088,
                roll,
                V::new(0.084, 0.024, 0.095),
                &steel,
            );
            for j in 0..3 {
                part(
                    &format!("vent{sign}-{j}"),
                    &pivot,
                    at(
                        s * (0.184 + j as f32 * 0.027),
                        0.015,
                        0.199 - j as f32 * 0.021,
                    ),
                    tilt,
                    V::new(0.008, 0.041, 0.011),
                    &carbon,
                );
            }
        }
        out.push(scene);
    }
    Ok(out)
}

#[test]
fn grounded_poses_and_true_interpolated_swing() -> Result<()> {
    let frames = poses()?;
    assert_eq!(frames.len(), 6);
    for sign in [-1, 1] {
        for (i, frame) in [1., 5., 9., 13., 19., 27.].into_iter().enumerate() {
            let point = sole(frame, sign)?;
            let bounds = frames[i]
                .part_world_bounds(&format!("sole{sign}"))?
                .unwrap();
            assert!((bounds.min.y - point.y).abs() < 0.00001);
            if i == 2 || i == 3 {
                assert!(point.y > 0.1)
            } else {
                assert_eq!(point.y, 0.)
            }
        }
        assert_eq!(sole(1., sign)?, sole(5., sign)?);
        assert_eq!(sole(19., sign)?, sole(27., sign)?);
        assert!(sole(8.5, sign)?.y < sole(9., sign)?.y);
    }
    Ok(())
}
