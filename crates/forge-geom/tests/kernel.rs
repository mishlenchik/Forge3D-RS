use forge_core::{Mesh, Part, Quat, Scene, Transform, Vec2, Vec3};
use forge_geom::*;
use std::f64::consts::PI;
fn solid(p: Primitive) -> Mesh {
    let m = primitive(&p).unwrap();
    assert!(is_watertight(&m), "{p:?}");
    assert!(signed_volume(&m) > 0.);
    assert_eq!(m.positions.len(), m.normals.len());
    assert!(m.normals.iter().all(|n| n.is_normalized()));
    m
}
fn cube(d: f32) -> Mesh {
    solid(Primitive::Box {
        size: Vec3::splat(d),
    })
}
fn translate(mut m: Mesh, by: Vec3) -> Mesh {
    for p in &mut m.positions {
        *p += by
    }
    m
}
fn near(a: f64, b: f64, eps: f64) {
    assert!((a - b).abs() < eps, "{a} != {b}")
}
fn fixture() -> Mesh {
    Mesh {
        positions: vec![Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y, Vec3::Y],
        faces: vec![vec![0, 1, 2, 3]],
        ..Default::default()
    }
}
fn op(m: &Mesh, o: Modifier) -> Mesh {
    let n = apply_modifier(m, &o).unwrap();
    assert_eq!(n, apply_modifier(m, &o).unwrap());
    if is_watertight(m) {
        assert!(is_watertight(&n), "{o:?}")
    }
    n
}

#[test]
fn half_edge_links_and_manifold_errors() {
    let m = cube(2.);
    let t = HalfEdgeMesh::new(&m).unwrap();
    assert_eq!(t.mesh.positions.len(), 8);
    assert_eq!(t.half_edges.len(), 24);
    for (i, h) in t.half_edges.iter().enumerate() {
        assert_eq!(t.half_edges[h.twin.unwrap()].twin, Some(i));
        assert_eq!(t.half_edges[h.next].prev, i);
    }
    let mut n = t.mesh.clone();
    n.faces.pop();
    assert!(is_manifold(&n) && !is_watertight(&n));
    n.faces[0].reverse();
    assert!(!is_manifold(&n));
    n.faces[0][0] = 9999;
    assert!(!is_manifold(&n));
    let mut n = t.mesh.clone();
    let off = n.positions.len() as u32;
    n.positions
        .extend(t.mesh.positions.iter().map(|p| *p + Vec3::splat(2.)));
    n.faces.extend(
        t.mesh
            .faces
            .iter()
            .map(|f| f.iter().map(|v| v + off).collect()),
    );
    assert!(
        !is_manifold(&n),
        "two closed shells sharing one corner form a bow-tie"
    );
}

#[test]
fn shape_volumes_and_bounds() {
    let b = solid(Primitive::Box {
        size: Vec3::new(2., 3., 4.),
    });
    near(signed_volume(&b), 24., 1e-8);
    assert_eq!(b.bounds().unwrap().size(), Vec3::new(2., 3., 4.));
    let uv = solid(Primitive::UvSphere {
        radius: 1.,
        segments: 48,
        rings: 32,
    });
    near(signed_volume(&uv), 4. * PI / 3., 0.03);
    assert_eq!(uv.bounds().unwrap().size(), Vec3::splat(2.));
    let ico = solid(Primitive::Icosphere {
        radius: 1.,
        subdivisions: 2,
    });
    assert_eq!(ico.faces.len(), 320);
    assert_eq!(ico.positions.len(), 162);
    near(signed_volume(&ico), 4. * PI / 3., 0.16);
    let cyl = solid(Primitive::Cylinder {
        radius: 1.,
        height: 2.,
        segments: 64,
    });
    near(signed_volume(&cyl), 2. * PI, 0.012);
    let cone = solid(Primitive::Cone {
        radius: 1.,
        top_radius: 0.,
        height: 3.,
        segments: 64,
    });
    near(signed_volume(&cone), PI, 0.01);
    let frustum = solid(Primitive::Cone {
        radius: 1.,
        top_radius: 0.5,
        height: 3.,
        segments: 64,
    });
    near(signed_volume(&frustum), PI * 1.75, 0.01);
    let torus = solid(Primitive::Torus {
        major_radius: 2.,
        minor_radius: 0.5,
        segments: 64,
        sides: 32,
    });
    near(signed_volume(&torus), PI * PI, 0.09);
    assert_eq!(torus.bounds().unwrap().size(), Vec3::new(5., 1., 5.));
}

#[test]
fn lathe_sweep_loft_and_concave_caps() {
    let lathe = solid(Primitive::Lathe {
        profile: vec![Vec2::new(1., 0.), Vec2::new(1., 1.), Vec2::new(0., 2.)],
        segments: 64,
    });
    near(signed_volume(&lathe), PI * 4. / 3., 0.01);
    let profile = vec![
        Vec2::ZERO,
        Vec2::X * 2.,
        Vec2::new(2., 1.),
        Vec2::ONE,
        Vec2::new(1., 2.),
        Vec2::Y * 2.,
    ];
    let sweep = solid(Primitive::Sweep {
        profile: profile.clone(),
        path: vec![Vec3::ZERO, Vec3::Z * 3.],
    });
    near(signed_volume(&sweep), 9., 1e-6);
    let loft = solid(Primitive::Loft {
        profiles: vec![
            profile.iter().map(|p| p.extend(0.)).collect(),
            profile.iter().map(|p| p.extend(2.)).collect(),
        ],
    });
    near(signed_volume(&loft), 6., 1e-6);
    solid(Primitive::Sweep {
        profile: vec![Vec2::X, Vec2::Y, -Vec2::X, -Vec2::Y],
        path: vec![Vec3::ZERO, Vec3::Z * 4., Vec3::Z * 8. + Vec3::X * 3.],
    });
}

#[test]
fn shading_and_uv_seams_preserve_topology() {
    let m = cube(1.);
    assert_eq!(m.positions.len(), 24);
    let smooth = op(
        &m,
        Modifier::Normals {
            mode: NormalMode::Smooth,
        },
    );
    assert_eq!(smooth.positions.len(), 8);
    for (&p, &n) in smooth.positions.iter().zip(&smooth.normals) {
        assert!(p.normalize().dot(n) > 0.99999);
    }
    let weighted = op(
        &smooth,
        Modifier::Normals {
            mode: NormalMode::AngleWeighted,
        },
    );
    let flat = op(
        &weighted,
        Modifier::Normals {
            mode: NormalMode::Flat,
        },
    );
    assert_eq!(flat.positions.len(), 24);
    for f in &flat.faces {
        assert!(f
            .iter()
            .all(|&v| flat.normals[v as usize] == flat.normals[f[0] as usize]));
    }
    for mode in [UvMode::Box, UvMode::Angle] {
        let u = op(&smooth, Modifier::Unwrap { mode });
        assert_eq!(u.positions.len(), u.uvs.len());
        assert!(u
            .uvs
            .iter()
            .all(|p| p.min_element() > 0. && p.max_element() < 1.));
        for [a, b, c] in u.triangles() {
            let uv = |i: u32| u.uvs[i as usize];
            assert!((uv(a) - uv(c)).perp_dot(uv(b) - uv(c)).abs() > 1e-6);
        }
        assert_eq!(
            recalculate_normals(&u, NormalMode::Smooth).unwrap().uvs,
            u.uvs
        );
    }
}
#[test]
fn angle_weighting_uses_actual_corner_angles() {
    let m = Mesh {
        positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Y + Vec3::Z],
        faces: vec![vec![0, 1, 2], vec![0, 2, 3]],
        ..Default::default()
    };
    let n = op(
        &m,
        Modifier::Normals {
            mode: NormalMode::AngleWeighted,
        },
    );
    assert!(n.normals[0].dot((Vec3::X + 2. * Vec3::Z).normalize()) > 0.99999);
}

#[test]
fn inset_bevel_extrude_subdivide_and_noise() {
    let m = cube(2.);
    let extruded = op(
        &m,
        Modifier::ExtrudeFaces {
            faces: vec![1],
            distance: 0.5,
        },
    );
    near(signed_volume(&extruded), 10., 1e-6);
    near(extruded.bounds().unwrap().max.y as f64, 1.5, 1e-6);
    let multi = op(
        &m,
        Modifier::ExtrudeFaces {
            faces: vec![1, 2],
            distance: 0.2,
        },
    );
    assert_eq!(multi.faces.len(), 12);
    let inset = op(
        &m,
        Modifier::Inset {
            faces: vec![1],
            amount: 0.25,
        },
    );
    near(signed_volume(&inset), 8., 1e-6);
    assert_eq!(inset.faces.len(), 10);
    let edges = op(
        &fixture(),
        Modifier::ExtrudeEdges {
            edges: vec![[0, 1], [1, 2]],
            offset: Vec3::Z,
        },
    );
    assert_eq!(edges.faces.len(), 3);
    assert!(is_manifold(&edges));
    assert!(!is_watertight(&edges));
    let bevel = op(&m, Modifier::Bevel { width: 0.2 });
    assert_eq!(bevel.faces.len(), 26);
    assert!(signed_volume(&bevel) > 7. && signed_volume(&bevel) < 8.);
    let sub = op(&m, Modifier::Subdivision { levels: 2 });
    assert_eq!(sub.faces.len(), 96);
    let plane = op(&fixture(), Modifier::Subdivision { levels: 1 });
    assert_eq!(plane.faces.len(), 4);
    assert!(plane.positions.contains(&Vec3::new(0.125, 0.125, 0.)));
    let noisy = |seed| {
        op(
            &sub,
            Modifier::Noise {
                amplitude: 0.015,
                frequency: 3.,
                seed,
            },
        )
    };
    assert_ne!(noisy(123).positions, noisy(124).positions);
}

#[test]
fn boolean_overlapping_nested_identical_disjoint_and_touching() {
    let a = cube(2.);
    for (b, overlap) in [
        (translate(cube(2.), Vec3::X), 4.),
        (translate(cube(2.), Vec3::ONE), 1.),
        (cube(1.), 1.),
        (a.clone(), 8.),
        (translate(cube(2.), Vec3::X * 3.), 0.),
        (translate(cube(2.), Vec3::X * 2.), 0.),
    ] {
        let vb = signed_volume(&b);
        for (op, expected) in [
            (BooleanOp::Union, 8. + vb - overlap),
            (BooleanOp::Intersect, overlap),
            (BooleanOp::Difference, 8. - overlap),
        ] {
            let c = boolean(&a, &b, op).unwrap_or_else(|e| panic!("{op:?} {overlap}: {e}"));
            assert_eq!(c, boolean(&a, &b, op).unwrap());
            if expected == 0. {
                assert!(c.faces.is_empty())
            } else {
                assert!(is_watertight(&c))
            }
            near(signed_volume(&c), expected, 1e-5);
        }
    }
}
#[test]
fn csg_through_hole() {
    let a = cube(2.);
    let b = solid(Primitive::Cylinder {
        radius: 0.5,
        height: 4.,
        segments: 24,
    });
    for op in [
        BooleanOp::Difference,
        BooleanOp::Intersect,
        BooleanOp::Union,
    ] {
        let m = boolean(&a, &b, op).unwrap();
        assert!(is_watertight(&m));
        let half = signed_volume(&b) / 2.;
        let v = match op {
            BooleanOp::Difference => 8. - half,
            BooleanOp::Intersect => half,
            BooleanOp::Union => 8. + half,
        };
        near(signed_volume(&m), v, 1e-5);
    }
}
#[test]
fn spatial_contacts_and_separation() {
    let part = |id: &str, offset: f32| Part {
        id: id.into(),
        mesh: cube(1.),
        transform: Transform {
            translation: Vec3::X * offset,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut scene = Scene {
        name: "contacts".into(),
        parts: vec![part("a", 0.), part("b", 0.9), part("c", 1.9), part("d", 4.)],
        ..Default::default()
    };
    let report = spatial_report(&scene, 0.001).unwrap();
    assert_eq!(report.clipping, vec![["a".to_string(), "b".to_string()]]);
    assert_eq!(report.floating, vec!["d"]);
    assert_eq!(report.disconnected.len(), 2);
    scene.parts.truncate(2);
    for p in &mut scene.parts {
        p.transform.rotation = Quat::from_rotation_z(std::f32::consts::FRAC_PI_4);
        p.transform.scale = Vec3::new(4., 0.2, 0.2);
    }
    assert!(scene
        .part_world_bounds("a")
        .unwrap()
        .unwrap()
        .overlaps(scene.part_world_bounds("b").unwrap().unwrap(), 0.));
    let report = spatial_report(&scene, 0.001).unwrap();
    assert!(report.clipping.is_empty());
    assert_eq!(report.floating.len(), 2);
}

#[test]
fn schema_and_input_guards() {
    let p: Primitive =
        serde_json::from_str(r#"{"type":"cylinder","radius":1,"height":2}"#).unwrap();
    assert_eq!(
        p,
        Primitive::Cylinder {
            radius: 1.,
            height: 2.,
            segments: 32
        }
    );
    assert!(
        serde_json::from_str::<Primitive>(r#"{"type":"box","size":[1,1,1],"typo":0}"#).is_err()
    );
    assert!(primitive(&Primitive::UvSphere {
        radius: 1.,
        segments: 1,
        rings: 1
    })
    .is_err());
    assert!(primitive(&Primitive::Box { size: Vec3::NAN }).is_err());
    assert!(primitive(&Primitive::Torus {
        major_radius: 1.,
        minor_radius: 2.,
        segments: 4,
        sides: 4
    })
    .is_err());
    assert!(primitive(&Primitive::Icosphere {
        radius: 1.,
        subdivisions: 32
    })
    .is_err());
    let m = cube(1.);
    for op in [
        Modifier::Bevel { width: 0.5 },
        Modifier::ExtrudeEdges {
            edges: vec![[0, 1]],
            offset: Vec3::Y,
        },
        Modifier::ExtrudeFaces {
            faces: vec![9],
            distance: 1.,
        },
        Modifier::Inset {
            faces: vec![],
            amount: 0.01,
        },
        Modifier::Subdivision { levels: 32 },
        Modifier::Noise {
            amplitude: 1.,
            frequency: f32::NAN,
            seed: 0,
        },
    ] {
        assert!(apply_modifier(&m, &op).is_err());
    }
    assert!(boolean(&m, &fixture(), BooleanOp::Union).is_err());
}

#[test]
fn csg_oblique_planes_and_curved_cutters() {
    let a = cube(2.);
    for mut b in [
        cube(1.7),
        solid(Primitive::Icosphere {
            radius: 0.9,
            subdivisions: 2,
        }),
        solid(Primitive::UvSphere {
            radius: 0.93,
            segments: 32,
            rings: 16,
        }),
        solid(Primitive::Cylinder {
            radius: 0.55,
            height: 3.5,
            segments: 24,
        }),
    ] {
        let q = Quat::from_rotation_x(0.3) * Quat::from_rotation_z(0.9);
        for v in &mut b.positions {
            *v = q * *v + Vec3::new(0.8, 0.1, 0.4)
        }
        let mut r = vec![];
        for operation in [
            BooleanOp::Difference,
            BooleanOp::Intersect,
            BooleanOp::Union,
        ] {
            let m = boolean(&a, &b, operation)
                .unwrap_or_else(|e| panic!("{} faces {operation:?}: {e}", b.faces.len()));
            assert!(is_watertight(&m));
            r.push(signed_volume(&m));
        }
        near(r[0] + r[1], signed_volume(&a), 1e-5);
        near(r[2] - r[0], signed_volume(&b), 1e-5);
    }
}
#[test]
fn csg_dense_randomized() {
    let a = cube(2.);
    let sphere = solid(Primitive::UvSphere {
        radius: 0.72,
        segments: 32,
        rings: 16,
    });
    for i in 0..10 {
        let mut b = sphere.clone();
        let q = Quat::from_rotation_x(0.19 * i as f32) * Quat::from_rotation_y(0.33 * i as f32);
        for v in &mut b.positions {
            *v = q * *v + Vec3::new(0.93, 0.07 * i as f32, 0.1 * i as f32);
        }
        let m = boolean(&a, &b, BooleanOp::Difference).unwrap_or_else(|e| panic!("step {i}: {e}"));
        assert!(is_watertight(&m));
    }
}

#[test]
fn consecutive_welded_positions_are_rejected_before_twin_lookup() {
    for seam in [false, true] {
        let mut mesh = Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
            faces: vec![vec![0, 0, 1, 2]],
            uvs: vec![Vec2::ZERO, Vec2::X, Vec2::Y],
            ..Default::default()
        };
        if seam {
            mesh.positions.push(Vec3::new(-0., 0., 0.));
            mesh.uvs.push(Vec2::ONE);
            mesh.faces[0][1] = 3;
        }
        for _ in 0..4 {
            let before = mesh.clone();
            assert_eq!(
                HalfEdgeMesh::new(&mesh).unwrap_err().0,
                "polygon repeats a vertex"
            );
            assert!(!is_manifold(&mesh));
            assert!(!is_watertight(&mesh));
            let op = Modifier::Subdivision { levels: 1 };
            assert!(apply_modifier(&mesh, &op).is_err());
            let issue = op.preflight_detailed(&mesh).unwrap_err();
            assert_eq!((issue.code, issue.path.as_str()), ("modifier.input", ""));
            assert_eq!(issue, op.evaluate_detailed(&mesh).unwrap_err());
            assert_eq!(mesh, before);
            mesh.faces[0].rotate_left(1);
        }
    }
}

#[path = "kernel/audit.rs"]
mod audit;
