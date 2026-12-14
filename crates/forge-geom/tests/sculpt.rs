use forge_core::*;
use forge_geom::*;
use std::collections::BTreeMap;
use std::time::Instant;
fn sphere(subdivisions: u32) -> Mesh {
    primitive(&Primitive::Icosphere {
        radius: 1.,
        subdivisions,
    })
    .unwrap()
}
fn state(n: u32) -> SculptState {
    SculptState {
        reference: sphere(n),
        ..Default::default()
    }
}
fn brush(kind: SculptBrushKind) -> SculptBrushConfig {
    SculptBrushConfig {
        kind,
        radius: 0.42,
        strength: 0.43,
        ..Default::default()
    }
}
fn stamp(p: Vec3) -> StrokePath3D {
    StrokePath3D::Polyline { points: vec![p] }
}
fn verify(m: &Mesh) {
    assert!(is_watertight(m));
    assert!(signed_volume(m) > 0.);
    assert!(m.positions.iter().all(|v| v.is_finite()));
    assert!(m.normals.iter().all(|v| v.is_normalized()));
    for [a, b, c] in m.triangles() {
        let v = |i: u32| m.positions[i as usize];
        assert!((v(b) - v(a)).cross(v(c) - v(a)).length_squared() > 0.);
    }
}

#[test]
fn bvh_matches_brute_force_and_projects() {
    let m = sphere(3);
    let tree = SculptBvh::new(&m).unwrap();
    for p in [Vec3::X, Vec3::Y * 0.96, Vec3::new(-0.8, 0.4, 0.2)] {
        let mut actual = tree.radius_vertices(p, 0.34);
        actual.sort();
        let expected: Vec<_> = m
            .positions
            .iter()
            .enumerate()
            .filter_map(|(i, v)| (v.distance(p) <= 0.34).then_some(i as u32))
            .collect();
        assert_eq!(actual, expected);
    }
    let hit = tree.raycast(Vec3::Z * 3., -Vec3::Z).unwrap();
    assert!(hit.position.distance(Vec3::Z) < 1e-5);
    assert!((hit.distance - 2.).abs() < 1e-5 && hit.normal.z > 0.98);
    assert!(tree.raycast(Vec3::Z * 2., Vec3::Y).is_none());
    let nearest = tree.closest(Vec3::X * 1.4).unwrap();
    assert!(nearest.position.distance(Vec3::X) < 1e-5);
    assert!(tree
        .radius_triangles(nearest.position, 1e-4)
        .contains(&nearest.triangle));
    assert!(tree.radius_vertices(Vec3::NAN, 1.).is_empty());
}
#[test]
fn deterministic_brushes_no_nan_no_tears() {
    use SculptBrushKind::*;
    let path = StrokePath3D::Spline {
        points: vec![
            Vec3::Z,
            Vec3::new(0.08, 0.05, 1.02),
            Vec3::new(0.14, 0.09, 1.08),
        ],
    };
    for kind in [
        ClayStrips,
        DrawSharp,
        Crease,
        Inflate,
        Deflate,
        Grab,
        SnakeHook,
        SmoothLaplacian,
        FlattenScrape,
        Pinch,
        Mask,
    ] {
        let mut a = state(2);
        let mut b = a.clone();
        let old = a.reference.clone();
        let r = sculpt_stroke(&mut a, &path, &brush(kind), None).unwrap();
        let second = sculpt_stroke(&mut b, &path, &brush(kind), None).unwrap();
        assert_eq!(a, b);
        assert_eq!(r, second);
        assert!(r.stroke_bounds.is_some());
        if kind == Mask {
            assert_eq!(a.reference, old);
            assert!(a.mask.iter().any(|&v| v > 0.));
        } else {
            assert!(r.displaced_vertices > 0, "{kind:?}");
            assert_ne!(a.reference.positions, old.positions);
        }
        verify(&evaluate_sculpt(&a).unwrap());
    }
}
#[test]
fn ray_uv_and_mirror_radial_paths() {
    let mut s = state(3);
    let ray = StrokePath3D::Rays {
        rays: vec![SurfaceRay {
            origin: Vec3::X * 2.,
            direction: -Vec3::X,
        }],
    };
    let mut c = brush(SculptBrushKind::Inflate);
    c.symmetry.radial_count = 4;
    c.symmetry.mirror_x = true;
    c.symmetry.mirror_z = true;
    c.symmetry.mirror_y = true;
    let before = s.reference.clone();
    let r = sculpt_stroke(&mut s, &ray, &c, None).unwrap();
    assert_eq!(r.samples, 4);
    for v in [Vec3::X, Vec3::Z, -Vec3::X, -Vec3::Z] {
        let i = before
            .positions
            .iter()
            .position(|&q| q.distance(v) < 1e-5)
            .unwrap();
        assert!(s.reference.positions[i].dot(v) > 1.02);
    }
    let mut s = state(2);
    s.reference = unwrap_uv(&s.reference, UvMode::Angle).unwrap();
    let uv = s.reference.uvs[0];
    let result = sculpt_stroke(
        &mut s,
        &StrokePath3D::Uv { points: vec![uv] },
        &brush(SculptBrushKind::Crease),
        None,
    )
    .unwrap();
    assert!(result.displaced_vertices > 0);
    verify(&s.reference);
}
#[test]
fn taubin_preserves_volume_on_noisy_closed_mesh() {
    let mut s = state(3);
    s.reference = apply_modifier(
        &s.reference,
        &Modifier::Noise {
            amplitude: 0.05,
            frequency: 12.,
            seed: 34,
        },
    )
    .unwrap();
    let volume = signed_volume(&s.reference);
    let base = s.reference.positions.clone();
    let mut c = brush(SculptBrushKind::SmoothLaplacian);
    c.strength = 0.85;
    for _ in 0..5 {
        sculpt_stroke(&mut s, &stamp(Vec3::Y), &c, None).unwrap();
    }
    verify(&s.reference);
    assert!((signed_volume(&s.reference) / volume - 1.).abs() < 2e-6);
    assert_ne!(s.reference.positions, base);
    let variation = |v: &[Vec3]| {
        v.iter()
            .filter(|p| p.y > 0.93)
            .map(|p| (p.length() - 1.).powi(2))
            .sum::<f32>()
    };
    assert!(variation(&s.reference.positions) < variation(&base));
}
#[test]
fn named_mask_restricts_and_blurs() {
    let mut s = state(3);
    let p = stamp(Vec3::Y);
    let mut c = brush(SculptBrushKind::Mask);
    c.strength = 1.;
    c.falloff = FalloffCurve::Constant;
    c.region = Some("crest".into());
    sculpt_stroke(&mut s, &p, &c, None).unwrap();
    let n = s.regions["crest"].vertex_indices.len();
    assert!(n > 0 && n < s.reference.positions.len());
    c.kind = SculptBrushKind::Inflate;
    assert_eq!(
        sculpt_stroke(&mut s, &p, &c, None)
            .unwrap()
            .displaced_vertices,
        0
    );
    mask_op(&mut s, MaskOp::Invert).unwrap();
    assert_eq!(
        sculpt_stroke(&mut s, &p, &c, None)
            .unwrap()
            .displaced_vertices,
        n
    );
    mask_op(&mut s, MaskOp::Blur).unwrap();
    assert!(s.mask.iter().any(|&v| v > 0. && v < 1.));
    mask_op(&mut s, MaskOp::Clear).unwrap();
    assert!(s.mask.iter().all(|&v| v == 0.));
}
#[test]
fn named_layers_reversible_bake_and_delete() {
    let mut s = state(2);
    let original = s.reference.clone();
    let c = brush(SculptBrushKind::Inflate);
    sculpt_stroke(&mut s, &stamp(Vec3::Z), &c, Some("brow")).unwrap();
    assert_eq!(original, s.reference);
    let full = evaluate_sculpt(&s).unwrap();
    layer_op(&mut s, "brow", LayerOp::SetWeight { weight: 0.5 }).unwrap();
    let half = evaluate_sculpt(&s).unwrap();
    for (i, &v) in half.positions.iter().enumerate() {
        assert!(v.distance((full.positions[i] + original.positions[i]) * 0.5) < 1e-6)
    }
    layer_op(&mut s, "brow", LayerOp::Mute { muted: true }).unwrap();
    assert_eq!(original, evaluate_sculpt(&s).unwrap());
    layer_op(&mut s, "brow", LayerOp::Mute { muted: false }).unwrap();
    layer_op(&mut s, "brow", LayerOp::Bake).unwrap();
    assert_eq!(s.reference, half);
    assert!(s.layers.is_empty());
    layer_op(&mut s, "test", LayerOp::Create).unwrap();
    layer_op(&mut s, "test", LayerOp::Delete).unwrap();
    assert!(s.layers.is_empty());
}
fn edge_stats(m: &Mesh, goal: f32, center: Option<Vec3>) -> (f32, f32, f32) {
    let mut ratios = vec![];
    for f in m.triangles() {
        for i in 0..3 {
            let (p, q) = (
                m.positions[f[i] as usize],
                m.positions[f[(i + 1) % 3] as usize],
            );
            if center.is_none_or(|c| c.distance((p + q) * 0.5) < 0.38) {
                ratios.push(p.distance(q) / goal)
            }
        }
    }
    assert!(!ratios.is_empty());
    let lo = ratios.iter().copied().fold(f32::INFINITY, f32::min);
    let hi = ratios.iter().copied().fold(f32::NEG_INFINITY, f32::max);
    let mean = ratios.iter().sum::<f32>() / ratios.len() as f32;
    (lo, mean, hi)
}
#[test]
fn local_dyntopo_remains_watertight_and_transfers_layers() {
    let mut s = state(2);
    let old = s.reference.clone();
    let mut mask = brush(SculptBrushKind::Mask);
    mask.region = Some("top".into());
    sculpt_stroke(&mut s, &stamp(Vec3::Y), &mask, None).unwrap();
    let mut c = brush(SculptBrushKind::ClayStrips);
    c.radius = 0.5;
    c.dyntopo_edge_length = Some(0.078);
    let r = sculpt_stroke(&mut s, &stamp(Vec3::Z), &c, Some("brow")).unwrap();
    assert!(r.displaced_vertices > 0);
    let m = evaluate_sculpt(&s).unwrap();
    verify(&m);
    assert!(m.positions.len() > old.positions.len());
    assert!(old
        .positions
        .iter()
        .filter(|v| v.z < 0.)
        .all(|v| m.positions.contains(v)));
    assert_eq!(s.mask.len(), m.positions.len());
    assert_eq!(s.layers[0].deltas.len(), m.positions.len());
    assert!(!s.regions["top"].vertex_indices.is_empty());
    let (lo, mean, hi) = edge_stats(&m, 0.078, Some(Vec3::Z));
    eprintln!("local edge / target: {lo} .. {mean} .. {hi}");
    assert!(hi <= 1.34 && lo >= 0.45);
}
#[test]
fn isotropic_remesh_splits_and_collapses() {
    for (sub, goal) in [(1, 0.12), (3, 0.24)] {
        let source = sphere(sub);
        let m = remesh_isotropic(&source, goal).unwrap();
        verify(&m);
        let (lo, mean, hi) = edge_stats(&m, goal, None);
        eprintln!("isotropic {sub}: {lo} .. {mean} .. {hi}");
        assert!(hi <= 1.35 && lo >= 0.45 && mean > 0.65 && mean < 1.26);
        assert!((signed_volume(&m) / signed_volume(&source) - 1.).abs() < 0.08);
        if sub == 1 {
            assert!(m.positions.len() > source.positions.len())
        } else {
            assert!(m.positions.len() < source.positions.len())
        }
        assert_eq!(m, remesh_isotropic(&source, goal).unwrap());
    }
}
#[test]
fn clamps_and_rejections_are_atomic() {
    let mut s = state(2);
    let old = s.clone();
    let mut c = brush(SculptBrushKind::Grab);
    c.radius = f32::NAN;
    assert!(sculpt_stroke(&mut s, &stamp(Vec3::X), &c, None).is_err());
    assert_eq!(s, old);
    c.kind = SculptBrushKind::Inflate;
    c.radius = 0.5;
    c.strength = 1e30;
    let r = sculpt_stroke(&mut s, &stamp(Vec3::X), &c, None).unwrap();
    assert!(!r.warnings.is_empty());
    verify(&s.reference);
    let old = s.clone();
    let miss = StrokePath3D::Rays {
        rays: vec![SurfaceRay {
            origin: Vec3::Z * 3.,
            direction: Vec3::Y,
        }],
    };
    assert!(sculpt_stroke(&mut s, &miss, &c, None).is_err());
    assert_eq!(old, s);
    for f in [
        FalloffCurve::Smooth,
        FalloffCurve::Spherical,
        FalloffCurve::SharpTip,
        FalloffCurve::Constant,
    ] {
        assert_eq!(brush_falloff(f, 0.), 1.);
        assert_eq!(brush_falloff(f, 1.01), 0.);
        assert!((0.0..=1.).contains(&brush_falloff(f, 0.5)));
    }
}
#[test]
fn joint_limits_keep_socket_anchor() {
    let mut scene = Scene {
        name: "assembly".into(),
        parts: vec![
            Part {
                id: "root".into(),
                mesh: sphere(1),
                ..Default::default()
            },
            Part {
                id: "jaw".into(),
                parent: Some("root".into()),
                mesh: sphere(1),
                ..Default::default()
            },
        ],
        ..Default::default()
    };
    let mut j = KinematicJoint {
        id: "hinge".into(),
        kind: JointKind::Revolute,
        parent: "root".into(),
        child: "jaw".into(),
        parent_socket: "bottom".into(),
        child_socket: "top".into(),
        axis: Vec3::X,
        min_degrees: -15.,
        max_degrees: 30.,
        angles_degrees: Vec3::ZERO,
    };
    pose_joint(&mut scene, &j, Vec3::X * 200.).unwrap();
    let rot = scene.parts[1].transform.rotation;
    assert!(rot.angle_between(Quat::from_rotation_x(30f32.to_radians())) < 1e-3);
    j.angles_degrees = Vec3::X * 30.;
    pose_joint(&mut scene, &j, Vec3::ZERO).unwrap();
    assert!(
        scene.parts[1]
            .transform
            .rotation
            .angle_between(Quat::IDENTITY)
            < 1e-3
    );
    j.kind = JointKind::Ball;
    j.angles_degrees = Vec3::ZERO;
    let mut sockets = BTreeMap::new();
    sockets.insert(
        "root".into(),
        BTreeMap::from([(
            "pin".into(),
            Socket {
                position: Vec3::new(0.05, -1., 0.1),
                normal: Vec3::Z,
            },
        )]),
    );
    j.parent_socket = "pin".into();
    pose_joint_with_sockets(&mut scene, &j, Vec3::new(12., -200., 40.), &sockets).unwrap();
    let target = world_sockets(&scene, "root", &sockets["root"]).unwrap()["pin"];
    let moving = world_sockets(&scene, "jaw", &Sockets::new()).unwrap()["top"];
    assert!(target.position.distance(moving.position) < 1e-6);
}
#[test]
#[ignore = "run cargo test --release -p forge-geom --test sculpt query_timing -- --ignored --nocapture"]
fn query_timing() {
    let m = sphere(6);
    let start = Instant::now();
    let tree = SculptBvh::new(&m).unwrap();
    eprintln!(
        "built BVH for {} triangles in {:?}",
        m.triangle_count(),
        start.elapsed()
    );
    let mut times = vec![];
    let mut hits = 0;
    for k in 0..1000 {
        let p = Quat::from_rotation_y(k as f32 * 0.019) * Vec3::X;
        let start = Instant::now();
        hits += std::hint::black_box(tree.radius_vertices(p, 0.08)).len();
        hits += std::hint::black_box(tree.radius_triangles(p, 0.08)).len();
        times.push(start.elapsed().as_nanos());
    }
    times.sort_unstable();
    eprintln!("paired vertex + triangle radius queries on 1 m sphere r=0.08m: p50={} ns p95={} ns p99={} ns, {} hits total",times[500],times[950],times[990],hits);
    assert!(hits > 0);
}

#[test]
fn organic_lathe_projection_symmetry_and_layer_transfer() {
    let profile = [
        [0., 0.],
        [0.041, 0.],
        [0.094, 0.015],
        [0.124, 0.052],
        [0.137, 0.098],
        [0.131, 0.14],
        [0.107, 0.174],
        [0.077, 0.19],
        [0.042, 0.202],
        [0., 0.209],
    ]
    .map(Vec2::from_array)
    .to_vec();
    let raw = primitive(&Primitive::Lathe {
        profile,
        segments: 64,
    })
    .unwrap();
    let mut s = SculptState {
        reference: apply_modifier(&raw, &Modifier::CatmullClark { levels: 1 }).unwrap(),
        ..Default::default()
    };
    let stroke = StrokePath3D::Rays {
        rays: [
            [0.035, 0.131],
            [0.056, 0.147],
            [0.081, 0.161],
            [0.10, 0.162],
        ]
        .map(|[x, y]| SurfaceRay {
            origin: Vec3::new(x, y, 0.35),
            direction: -Vec3::Z,
        })
        .to_vec(),
    };
    let mut c = brush(SculptBrushKind::ClayStrips);
    c.radius = 0.033;
    c.strength = 0.31;
    c.dyntopo_edge_length = Some(0.013);
    c.symmetry.mirror_x = true;
    let r = sculpt_stroke(&mut s, &stroke, &c, Some("brow")).unwrap();
    assert!(r.displaced_vertices > 50);
    remesh_sculpt(&mut s, 0.012).unwrap();
    let out = evaluate_sculpt(&s).unwrap();
    verify(&out);
    assert_eq!(out.positions.len(), s.layers[0].deltas.len());
    layer_op(&mut s, "brow", LayerOp::Mute { muted: true }).unwrap();
    let original = evaluate_sculpt(&s).unwrap();
    verify(&original);
    assert!(signed_volume(&out) > signed_volume(&original));
}
#[test]
fn dyntopo_miss_is_a_noop() {
    let mut s = state(2);
    let old = s.clone();
    let mut c = brush(SculptBrushKind::Inflate);
    c.dyntopo_edge_length = Some(0.03);
    let r = sculpt_stroke(&mut s, &stamp(Vec3::Y * 6.), &c, Some("absent")).unwrap();
    assert_eq!(old, s);
    assert_eq!(r.displaced_vertices, 0);
    assert!(r.stroke_bounds.is_none());
}
