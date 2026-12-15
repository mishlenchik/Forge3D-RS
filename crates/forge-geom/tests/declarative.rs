#[path = "declarative/contact_precision.rs"]
mod contact_precision;
use forge_core::{
    Aabb, Bone, BonePose, ContactRole, DecalFace, DecalImage, DecalPattern, Mat4, Part, Quat,
    Scene, Skeleton, SurfaceDecal, Transform, Vec2, Vec3,
};
use forge_geom::{
    decal_sample, decal_uv, diagnostics, pose_world_matrices, primitive, validation_diagnostics,
    world_sockets, Primitive, Sockets,
};

fn cube(id: &str, center: Vec3) -> Part {
    Part {
        id: id.into(),
        transform: Transform {
            translation: center,
            ..Default::default()
        },
        mesh: primitive(&Primitive::Box { size: Vec3::ONE }).unwrap(),
        ..Default::default()
    }
}

fn pair(x: f32) -> Scene {
    Scene {
        parts: vec![cube("wall", Vec3::ZERO), cube("post", Vec3::X * x)],
        ..Default::default()
    }
}

#[test]
fn degree_input_composes_with_parent_sockets_and_bone_pose_once() {
    let mut scene = pair(0.);
    let t = Transform {
        rotation_deg: Some([33., 79., -12.]),
        ..Default::default()
    };
    let expected = Mat4::from_rotation_z(-12f32.to_radians())
        * Mat4::from_rotation_y(79f32.to_radians())
        * Mat4::from_rotation_x(33f32.to_radians());
    scene.parts[0].transform = t;
    scene.parts[1].parent = Some("wall".into());
    scene.parts[1].transform = serde_json::from_str(r#"{"rotation_deg":[0,90,0]}"#).unwrap();
    let sockets = world_sockets(&scene, "post", &Sockets::new()).unwrap();
    assert!(sockets["front"]
        .position
        .abs_diff_eq(expected.transform_vector3(Vec3::X * 0.5), 1e-6));
    let rig = Skeleton {
        bones: vec![Bone {
            name: "root".into(),
            parent: None,
            bind: t,
            limits: None,
        }],
    };
    let delta = Quat::from_rotation_y(0.25);
    let pose = BonePose::from([("root".into(), delta)]);
    let world = pose_world_matrices(&rig, &pose).unwrap();
    assert!(world[0].abs_diff_eq(expected * Mat4::from_quat(delta), 1e-6));
}

#[test]
fn validation_splits_contacts_at_five_mm_and_preserves_raw_physics() {
    let contact = vec![["post".to_string(), "wall".to_string()]];
    for depth in [0., 0.0005, 0.0049, 0.005, 0.0051, 0.9] {
        let scene = pair(1. - depth);
        let d = validation_diagnostics(&scene, 1e-5).unwrap();
        assert_eq!(d.floating_parts, 0);
        assert!(d.report.disconnected.is_empty());
        if depth < 0.005 {
            assert_eq!(d.report.surface_contacts, contact);
            assert!(d.report.clipping.is_empty());
        } else {
            assert!(d.report.surface_contacts.is_empty());
            assert_eq!(d.report.clipping, contact);
        }
        let raw = diagnostics(&scene, 1e-5).unwrap();
        assert_eq!(raw.intersections, usize::from(depth > 0.));
    }
    let separated = validation_diagnostics(&pair(1.005), 1e-5).unwrap();
    assert_eq!(separated.floating_parts, 2);
    assert!(separated.report.surface_contacts.is_empty());
    assert!(separated.report.clipping.is_empty());
}

#[test]
fn sloped_wall_uses_real_face_support_not_aabb_depth() {
    let mut scene = pair(0.);
    let tilt = Quat::from_rotation_z(std::f32::consts::FRAC_PI_4);
    for part in &mut scene.parts {
        for v in &mut part.mesh.positions {
            *v = tilt * *v;
        }
    }
    scene.parts[1].transform.translation = tilt * Vec3::new(0.998, 0.35, 0.);
    let d = validation_diagnostics(&scene, 1e-5).unwrap();
    assert_eq!(d.report.surface_contacts.len(), 1);
    assert_eq!(d.intersections, 0);
    scene.parts[1].transform.translation = tilt * Vec3::new(0.98, 0.35, 0.);
    assert_eq!(
        validation_diagnostics(&scene, 1e-5).unwrap().intersections,
        1
    );
}

#[test]
fn only_explicit_surface_roles_and_direct_joints_suppress_deep_warnings() {
    let mut scene = pair(0.7);
    let inspect = |s: &Scene| validation_diagnostics(s, 1e-5).unwrap();
    for role in [ContactRole::SurfaceAttached, ContactRole::Decal] {
        scene.parts[1].contact_role = role;
        assert_eq!(inspect(&scene).intersections, 0);
        assert_eq!(diagnostics(&scene, 1e-5).unwrap().intersections, 1);
    }
    scene.parts[1].contact_role = ContactRole::Structural;
    scene.parts[1].surface_attached = true;
    assert_eq!(inspect(&scene).intersections, 0);
    scene.parts[1].surface_attached = false;
    scene.parts[1].parent = Some("wall".into());
    let d = inspect(&scene);
    assert_eq!((d.intersections, d.floating_parts), (0, 0));
    assert!(d.report.surface_contacts.is_empty());
    let mut sibling = cube("lamp", Vec3::X * 0.4);
    sibling.parent = Some("wall".into());
    sibling.contact_role = ContactRole::ParentChild;
    scene.parts.push(sibling);
    assert_eq!(
        inspect(&scene).report.clipping,
        vec![["lamp".to_string(), "post".to_string()]]
    );
    let mut contained = pair(0.);
    contained.parts[1].transform.scale = Vec3::splat(0.002);
    // A thin object buried deep inside another is not shallow contact.
    assert_eq!(inspect(&contained).intersections, 1);
}

#[test]
fn all_six_planar_frames_are_front_facing_clipped_and_not_mirrored() {
    use DecalFace::*;
    let b = Aabb {
        min: Vec3::splat(-1.),
        max: Vec3::ONE,
    };
    for (face, right, up) in [
        (PosX, -Vec3::Z, Vec3::Y),
        (NegX, Vec3::Z, Vec3::Y),
        (PosY, Vec3::X, -Vec3::Z),
        (NegY, Vec3::X, Vec3::Z),
        (PosZ, Vec3::X, Vec3::Y),
        (NegZ, -Vec3::X, Vec3::Y),
    ] {
        let d = SurfaceDecal {
            face,
            size: [0.5, 0.5],
            ..Default::default()
        };
        let n = right.cross(up);
        let at = |p, normal| decal_uv(&d, b, p, normal, None);
        assert_eq!(
            at(n + 0.25 * right - 0.25 * up, n),
            Some(Vec2::new(0.75, 0.25))
        );
        assert_eq!(at(n + 0.51 * right, n), None);
        assert_eq!(at(n * 1.02, n), None);
        assert_eq!(at(-n, -n), None);
        assert_eq!(at(n, right), None);
        assert_eq!(at(n, right + n), None);
    }
}

#[test]
fn uv_target_and_rotated_footprint_never_wrap() {
    let b = Aabb {
        min: Vec3::ZERO,
        max: Vec3::ONE,
    };
    let d = SurfaceDecal {
        face: DecalFace::Uv,
        center: [0.8, 0.7],
        size: [0.8, 0.2],
        rotation_deg: 90.,
        ..Default::default()
    };
    let at = |uv| decal_uv(&d, b, Vec3::ZERO, Vec3::ZERO, uv);
    assert_eq!(at(None), None);
    assert_eq!(at(Some(Vec2::new(0.8, 1.02))), None);
    assert_eq!(at(Some(Vec2::new(0.95, 0.7))), None);
    assert!(at(Some(Vec2::new(0.8, 0.9)))
        .unwrap()
        .abs_diff_eq(Vec2::new(0.75, 0.5), 1e-6));
}

#[test]
fn decal_sampler_agrees_on_top_row_and_filters_in_linear_premultiplied_space() {
    let mut d = SurfaceDecal {
        pattern: Some(DecalPattern::Stencil),
        stencil: vec!["#.".into(), ".#".into()],
        ..Default::default()
    };
    assert_eq!(decal_sample(&d, Vec2::Y, None)[3], 1.);
    assert_eq!(decal_sample(&d, Vec2::ZERO, None)[3], 0.);
    d.pattern = None;
    d.stencil.clear();
    d.image = Some("mural.png".into());
    let image = DecalImage {
        width: 1,
        height: 2,
        rgba: vec![128, 0, 0, 255, 0, 255, 0, 0],
    };
    let mid = decal_sample(&d, Vec2::splat(0.5), Some(&image));
    assert!((mid[0] - 0.21586).abs() < 1e-5);
    assert_eq!(&mid[1..], &[0., 0., 0.5]);
    assert_eq!(decal_sample(&d, Vec2::Y, Some(&image))[3], 1.);
    assert_eq!(decal_sample(&d, Vec2::ZERO, Some(&image)), [0.; 4]);
    assert_eq!(decal_sample(&d, Vec2::ONE, None), [0.; 4]);
}

#[test]
fn shallow_crossed_beams_use_their_actual_edge_normal() {
    // The shortest translation follows the cross product of the long
    // edges, not any world axis or individual face normal.
    let outer = Quat::from_rotation_z(0.37) * Quat::from_rotation_x(-0.31);
    for depth in [0.002, 0.008] {
        let mut scene = pair(0.);
        let angle = std::f32::consts::FRAC_PI_4;
        let width = 0.2;
        for (part, (size, rotate)) in scene.parts.iter_mut().zip([
            (Vec3::new(3., width, width), Quat::from_rotation_x(angle)),
            (Vec3::new(width, width, 3.), Quat::from_rotation_z(angle)),
        ]) {
            part.mesh = primitive(&Primitive::Box { size }).unwrap();
            for p in &mut part.mesh.positions {
                *p = outer * rotate * *p;
            }
        }
        scene.parts[1].transform.translation = outer * Vec3::Y * (width * 2f32.sqrt() - depth);
        let result = validation_diagnostics(&scene, 1e-5).unwrap();
        assert_eq!(
            result.report.surface_contacts.len(),
            usize::from(depth < 0.005)
        );
        assert_eq!(result.intersections, usize::from(depth >= 0.005));
        assert_eq!(diagnostics(&scene, 1e-5).unwrap().intersections, 1);
    }
}
