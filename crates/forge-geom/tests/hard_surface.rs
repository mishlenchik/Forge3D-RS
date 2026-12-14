use forge_core::{Mesh, Part, Quat, Scene, Transform, Vec2, Vec3};
use forge_geom::*;
use std::collections::BTreeMap;
fn cube() -> Mesh {
    primitive(&Primitive::Box {
        size: Vec3::splat(2.),
    })
    .unwrap()
}
fn modify(m: &Mesh, modifier: Modifier) -> Mesh {
    let out = apply_modifier(m, &modifier).unwrap();
    assert_eq!(out, apply_modifier(m, &modifier).unwrap());
    assert!(out.normals.iter().all(|v| v.is_normalized()));
    out
}
fn part(id: &str, mesh: Mesh, v: Vec3) -> Part {
    Part {
        id: id.into(),
        mesh,
        transform: Transform {
            translation: v,
            ..Default::default()
        },
        ..Default::default()
    }
}
fn scene(a: Mesh, b: Mesh) -> Scene {
    Scene {
        name: "join".into(),
        parts: vec![part("target", a, Vec3::ZERO), part("child", b, Vec3::ZERO)],
        ..Default::default()
    }
}
fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-5, "{a} not near {b}")
}
#[test]
fn weighted_bevel_and_stack_replay() {
    let base = cube();
    let before = base.clone();
    let mut stack = ModifierStack {
        modifiers: vec![
            Modifier::BevelLimited {
                width: 0.2,
                angle_degrees: 30.,
                weights: vec![EdgeWeight {
                    edge: [0, 1],
                    weight: 0.5,
                }],
            },
            Modifier::WeightedNormals { angle_degrees: 55. },
        ],
    };
    let result = stack.evaluate(&base).unwrap();
    assert!(is_watertight(&result));
    assert_eq!(result.faces.len(), 7);
    near(signed_volume(&result), 8. - 0.01);
    assert_eq!(stack.evaluate(&base).unwrap(), result);
    assert_eq!(base, before);
    stack.modifiers.clear();
    assert_eq!(stack.evaluate(&base).unwrap(), before);
    let none = modify(
        &base,
        Modifier::BevelLimited {
            width: 0.25,
            angle_degrees: 95.,
            weights: vec![],
        },
    );
    near(signed_volume(&none), 8.);
    let cylinder = primitive(&Primitive::Cylinder {
        radius: 1.,
        height: 2.,
        segments: 64,
    })
    .unwrap();
    let chamfer = modify(
        &cylinder,
        Modifier::BevelLimited {
            width: 0.1,
            angle_degrees: 30.,
            weights: vec![],
        },
    );
    assert!(is_watertight(&chamfer));
    assert_eq!(chamfer.faces.len(), 2 + 3 * 64);
    assert!(signed_volume(&chamfer) < signed_volume(&cylinder));
}

#[test]
fn auto_smooth_and_weighted_normals() {
    let b = cube();
    assert_eq!(auto_smooth(&b, 60.).unwrap().positions.len(), 24);
    assert_eq!(auto_smooth(&b, 120.).unwrap().positions.len(), 8);
    let c = modify(&b, Modifier::Bevel { width: 0.04 });
    let plain = auto_smooth(&c, 55.).unwrap();
    let weighted = weighted_normals(&c, 55.).unwrap();
    assert_eq!(weighted, c);
    let n = |m: &Mesh| m.normals[m.faces[0][0] as usize].dot(-Vec3::Y);
    assert!(n(&weighted) > 0.9999 && n(&weighted) > n(&plain));
    let a = modify(&b, Modifier::CatmullClark { levels: 1 });
    let other = modify(&b, Modifier::Subdivision { levels: 1 });
    assert_eq!(a, other);
}

#[test]
fn open_shade_solidify_and_rims() {
    let open = primitive(&Primitive::LatheOpen {
        profile: vec![Vec2::new(1., -1.), Vec2::new(1., 1.)],
        segments: 48,
    })
    .unwrap();
    assert!(is_manifold(&open) && !is_watertight(&open));
    let shell = modify(
        &open,
        Modifier::Solidify {
            thickness: 0.1,
            fill_rim: true,
        },
    );
    assert!(is_watertight(&shell));
    assert_eq!(shell.faces.len(), 48 * 4);
    assert!((signed_volume(&shell) - std::f64::consts::TAU * 0.19).abs() < 0.01);
    let unfilled = modify(
        &open,
        Modifier::Solidify {
            thickness: -0.1,
            fill_rim: false,
        },
    );
    assert!(is_manifold(&unfilled) && !is_watertight(&unfilled));
    let closed = modify(
        &cube(),
        Modifier::Solidify {
            thickness: 0.1,
            fill_rim: true,
        },
    );
    near(signed_volume(&closed), 8. - 1.8f64.powi(3));
    let shade = primitive(&Primitive::LatheOpen {
        profile: vec![
            Vec2::new(0.108, -0.06),
            Vec2::new(0.07, 0.04),
            Vec2::new(0.03, 0.06),
        ],
        segments: 64,
    })
    .unwrap();
    assert!(is_watertight(&modify(
        &shade,
        Modifier::Solidify {
            thickness: 0.002,
            fill_rim: true
        }
    )));
}
#[test]
fn welded_mirror_and_straddling_bisection() {
    let mut half = cube();
    for p in &mut half.positions {
        p.x += 1. + 1e-6
    }
    let mirror = Modifier::Mirror {
        axis: Axis::X,
        plane: 0.,
        weld: 1e-5,
    };
    let full = modify(&half, mirror.clone());
    near(signed_volume(&full), 16.);
    assert!(is_watertight(&full));
    assert_eq!(full.faces.len(), 10);
    let balanced = modify(&cube(), mirror);
    near(signed_volume(&balanced), 8.);
    assert!(is_watertight(&balanced));
}
#[test]
fn linear_touching_and_polar_arrays() {
    let b = cube();
    let linear = modify(
        &b,
        Modifier::Array {
            count: 4,
            offset: Vec3::X * 2.,
            axis: None,
            angle_degrees: 360.,
            center: Vec3::ZERO,
        },
    );
    assert!(is_watertight(&linear));
    near(signed_volume(&linear), 32.);
    let radial = modify(
        &b,
        Modifier::Array {
            count: 4,
            offset: Vec3::ZERO,
            axis: Some(Axis::Y),
            angle_degrees: 360.,
            center: -Vec3::X * 4.,
        },
    );
    assert!(is_watertight(&radial));
    near(signed_volume(&radial), 32.);
    near(radial.bounds().unwrap().size().x as f64, 10.);
    near(radial.bounds().unwrap().size().z as f64, 10.);
}
#[test]
fn socket_alignment_and_inherited_scale() {
    let mut s = scene(cube(), cube());
    s.parts[0].transform.scale = Vec3::new(2., 1., 0.8);
    s.parts[0].transform.rotation = Quat::from_rotation_z(0.57);
    s.parts[0].transform.translation = Vec3::new(3., 4., 5.);
    s.parts[1].parent = Some("target".into());
    s.parts[1].transform.scale = Vec3::splat(0.5);
    let mut target = Sockets::new();
    target.insert(
        "pin".into(),
        Socket {
            position: Vec3::new(1., 0.75, 0.),
            normal: Vec3::X,
        },
    );
    let mut custom = BTreeMap::new();
    custom.insert("target".into(), target.clone());
    let a = world_sockets(&s, "target", &target).unwrap();
    assert_eq!(a.len(), 8);
    attach_to(&mut s, "child", "left", "target", "pin", &custom).unwrap();
    let b = world_sockets(&s, "child", &Sockets::new()).unwrap();
    assert!(b["left"].position.distance(a["pin"].position) < 1e-5);
    attach_to(&mut s, "child", "bottom", "target", "top", &custom).unwrap();
    let b = world_sockets(&s, "child", &Sockets::new()).unwrap();
    assert!(b["bottom"].position.distance(a["top"].position) < 1e-5);
    let d = diagnostics(&s, 1e-5).unwrap();
    assert_eq!((d.floating_parts, d.intersections), (0, 0));
    align_axis(&mut s, "child", "target", Axis::X).unwrap();
    let b = world_sockets(&s, "child", &Sockets::new()).unwrap();
    near(b["center"].position.x as f64, a["center"].position.x as f64);
    assert!(place_on_top_of(&mut s, "target", "child").is_err());
}
#[test]
fn exact_surface_flush_on_sloping_and_hollow_supports() {
    let mut s = scene(cube(), cube());
    s.parts[0].transform.rotation = Quat::from_rotation_z(0.5);
    s.parts[1].transform.translation.x = -0.75;
    s.parts[1].transform.scale = Vec3::splat(0.1);
    place_flush(&mut s, "child", "target", Axis::Y, true, false, 0.).unwrap();
    assert!(s.part_world_bounds("child").unwrap().unwrap().min.y < 1.);
    let d = diagnostics(&s, 1e-5).unwrap();
    assert_eq!((d.floating_parts, d.intersections), (0, 0));
    let ring = primitive(&Primitive::Torus {
        major_radius: 2.,
        minor_radius: 0.5,
        segments: 32,
        sides: 16,
    })
    .unwrap();
    let mut s = scene(ring, cube());
    s.parts[1].transform.scale = Vec3::splat(0.15);
    assert!(place_on_top_of(&mut s, "child", "target").is_err());
    let d = diagnostics(&s, 1e-5).unwrap();
    assert_eq!((d.floating_parts, d.intersections), (2, 0));
    assert_eq!(spatial_report(&s, 1e-5).unwrap().clipping.len(), 1);
}
#[test]
fn diagnostic_counts_containment_tangency_crossing_and_open_edges() {
    let mut s = scene(cube(), cube());
    let d = |s: &Scene| diagnostics(s, 1e-5).unwrap();
    assert_eq!(d(&s).intersections, 1);
    s.parts[1].transform.scale = Vec3::splat(0.3);
    let contained = d(&s);
    assert_eq!(
        (
            contained.intersections,
            contained.triangles,
            contained.quads,
            contained.non_manifold_edges
        ),
        (1, 24, 12, 0)
    );
    let whitelisted =
        diagnostics_excluding(&s, 1e-5, &[["target".into(), "child".into()]]).unwrap();
    assert_eq!(whitelisted.intersections, 0);
    s.parts[1].transform.translation.x = 1.3;
    assert_eq!((d(&s).intersections, d(&s).floating_parts), (0, 0));
    s.parts[1].transform.translation.x = 1.2;
    assert_eq!(d(&s).intersections, 1);
    s.parts[1].transform.rotation = Quat::from_rotation_y(0.4);
    assert_eq!(d(&s).intersections, 1);
    s.parts[1].transform.translation.x = 4.;
    s.parts[1].mesh.faces.pop();
    let report = d(&s);
    assert_eq!(
        (
            report.intersections,
            report.floating_parts,
            report.non_manifold_edges
        ),
        (0, 2, 4)
    );
    assert_eq!(report, d(&s));
}

#[test]
fn array_rotates_authored_normals_and_keeps_uv_seams() {
    let chamfer = modify(
        &cube(),
        Modifier::BevelLimited {
            width: 0.08,
            angle_degrees: 22.,
            weights: vec![],
        },
    );
    let uv = unwrap_uv(&chamfer, UvMode::Box).unwrap();
    let copies = modify(
        &uv,
        Modifier::Array {
            count: 4,
            offset: Vec3::ZERO,
            axis: Some(Axis::Y),
            angle_degrees: 360.,
            center: Vec3::X * 5.,
        },
    );
    assert_eq!(copies.uvs, uv.uvs.repeat(4));
    let begin = uv.positions.len();
    for (&n, &np) in uv.normals.iter().zip(&copies.normals[begin..]) {
        assert!(np.distance(Quat::from_rotation_y(std::f32::consts::FRAC_PI_2) * n) < 1e-6)
    }
}
