//! Crossing strips with no vertex in the opposing strip footprint.
use super::*;
fn crossed_strips(offset: f32) -> (Scene, [SceneBody; 2], PhysicsSimConfig) {
    let mut lower = sheet("lower", 1, 1., 4.);
    let mut upper = sheet("upper", 1, 1.3, 4.);
    for p in &mut lower.mesh.positions {
        p.z *= 0.05;
    }
    for p in &mut upper.mesh.positions {
        p.x = p.x * 0.05 + offset;
    }
    let mut cfg = settings();
    cfg.gravity_m_s2 = Vec3::ZERO;
    cfg.timestep_s = 0.1;
    cfg.substeps = 1;
    cfg.spring.damping_ns_m = 0.;
    let mut support = fabric("lower", SceneBodyKind::Cloth);
    support.pinned_vertices = vec![0, 1, 2];
    support.mass_kg = 10000.;
    let mut free = fabric("upper", SceneBodyKind::Cloth);
    free.velocity_m_s = Vec3::NEG_Z * 6.;
    (scene(vec![lower, upper]), [support, free], cfg)
}

fn strip_center_y(mesh: &Mesh, first: usize) -> f32 {
    mesh.positions[first..first + 4]
        .iter()
        .map(|p| p.y)
        .sum::<f32>()
        / 4.
}

#[test]
fn crossing_thin_strips_keep_their_order_without_any_vertex_face_hit() {
    // Each vertex lands nearly two metres outside the other strip. Only the
    // interiors of the two long edges and their triangulation diagonals meet.
    for shift in [0., 0.25, 1.5] {
        let (mut s, mut specs, cfg) = crossed_strips(shift);
        let mut replay = s.clone();
        let report = simulate_scene_bodies(&mut s, &specs, 1, &cfg, None).unwrap();
        assert!(report.body_contacts > 0);
        let upper = strip_center_y(&s.parts[1].mesh, 0);
        assert!(upper >= 1.001, "at x={shift}, center={upper}");
        specs.reverse();
        let other = simulate_scene_bodies(&mut replay, &specs, 1, &cfg, None).unwrap();
        assert_eq!((report, s), (other, replay));
    }
    for (shift, thickness) in [(2.5, 0.002), (0., 0.)] {
        let (mut s, specs, mut cfg) = crossed_strips(shift);
        cfg.spring.thickness_m = thickness;
        let report = simulate_scene_bodies(&mut s, &specs, 1, &cfg, None).unwrap();
        assert_eq!(report.body_contacts, 0);
        assert!((strip_center_y(&s.parts[1].mesh, 0) - 0.7).abs() < 1e-5);
    }
}

#[test]
fn nonadjacent_strips_in_one_body_self_collide_but_shared_local_edges_do_not() {
    let (mut s, _, cfg) = crossed_strips(0.);
    let upper = s.parts.pop().unwrap().mesh;
    let lower = &mut s.parts[0].mesh;
    lower.positions.extend(upper.positions);
    lower.uvs.extend(upper.uvs);
    lower.normals.extend(upper.normals);
    lower.faces.extend(
        upper
            .faces
            .into_iter()
            .map(|f| f.into_iter().map(|i| i + 4).collect::<Vec<_>>()),
    );
    let mut body = fabric("lower", SceneBodyKind::Cloth);
    body.pinned_vertices = vec![0, 1, 2, 3];
    body.velocity_m_s = Vec3::NEG_Z * 6.;
    let report = simulate_scene_bodies(&mut s, &[body], 1, &cfg, None).unwrap();
    assert!(report.body_contacts > 0);
    assert!(strip_center_y(&s.parts[0].mesh, 4) > 1.001);
    assert_eq!(strip_center_y(&s.parts[0].mesh, 0), 1.);
    let mut flat = scene(vec![sheet("cloth", 6, 2., 1.)]);
    let before = flat.clone();
    let panel = fabric("cloth", SceneBodyKind::Cloth);
    let report = simulate_scene_bodies(&mut flat, &[panel], 1, &cfg, None).unwrap();
    assert_eq!(report.body_contacts, 0);
    assert_eq!(flat.parts[0].mesh.positions, before.parts[0].mesh.positions);
}

#[test]
fn colliding_kinematic_strip_edges_reject_the_step_without_publication() {
    let (mut s, mut specs, cfg) = crossed_strips(0.);
    specs[1].pinned_vertices = vec![0, 2];
    let saved = s.clone();
    let mut curve = drive("upper", Axis3::Y, -0.6);
    curve.curve.keys[1].time_s = cfg.timestep_s;
    let issue =
        simulate_scene_motion_detailed(&mut s, &specs, 1, &cfg, None, &[curve]).unwrap_err();
    assert_eq!(issue.code, "simulation.surface_contact");
    assert_eq!(issue.path, "/bodies/1/pinned_vertices");
    assert!(issue.message.contains("pinned deformable edges"), "{issue}");
    assert_eq!(s, saved);
}

// On each projected triangle pair the height difference is affine. Its
// minimum over their intersection occurs at an original projected vertex
// or an edge intersection. Neither a centroid nor an AABB is sufficient.
fn min_gap(lower: &Mesh, upper: &Mesh) -> f64 {
    fn xy(p: Vec3) -> [f64; 2] {
        [p.x as f64, p.z as f64]
    }
    fn sub(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
        [a[0] - b[0], a[1] - b[1]]
    }
    fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
        a[0] * b[1] - a[1] * b[0]
    }
    fn height([a, b, c]: [Vec3; 3], point: [f64; 2]) -> Option<f64> {
        let (e, f, p) = (sub(xy(b), xy(a)), sub(xy(c), xy(a)), sub(point, xy(a)));
        let (u, v) = (cross(p, f) / cross(e, f), cross(e, p) / cross(e, f));
        let w = 1. - u - v;
        if u.min(v).min(w) < -1e-8 {
            return None;
        }
        Some(w * f64::from(a.y) + u * f64::from(b.y) + v * f64::from(c.y))
    }
    let mut best = f64::INFINITY;
    for first in lower.triangles() {
        let a = first.map(|i| lower.positions[i as usize]);
        for second in upper.triangles() {
            let b = second.map(|i| upper.positions[i as usize]);
            let mut visit = |p| {
                if let (Some(base), Some(top)) = (height(a, p), height(b, p)) {
                    best = best.min(top - base);
                }
            };
            for p in a.into_iter().chain(b) {
                visit(xy(p));
            }
            for i in 0..3 {
                let p = xy(a[i]);
                let e = sub(xy(a[(i + 1) % 3]), p);
                for j in 0..3 {
                    let q = xy(b[j]);
                    let f = sub(xy(b[(j + 1) % 3]), q);
                    let d = cross(e, f);
                    if d.abs() > 1e-15 {
                        let u = cross(sub(q, p), f) / d;
                        visit([p[0] + e[0] * u, p[1] + e[1] * u]);
                    }
                }
            }
        }
    }
    best
}

#[test]
fn clearance_is_preserved_over_projected_triangle_intersections() {
    let verify = |theta: f32, shift: f32| {
        let (mut s, specs, cfg) = crossed_strips(shift);
        let rotate = Quat::from_rotation_y(theta);
        let center = Vec3::X * shift;
        for p in &mut s.parts[1].mesh.positions {
            *p = rotate * (*p - center) + center;
        }
        simulate_scene_bodies(&mut s, &specs, 1, &cfg, None).unwrap();
        let gap = min_gap(&s.parts[0].mesh, &s.parts[1].mesh);
        let min = f64::from(cfg.spring.thickness_m) - 1e-5;
        assert!(
            gap.is_finite() && gap >= min,
            "theta {theta}, offset {shift}: gap {gap}"
        );
    };
    // Keep exact regressions involving nearly parallel edges near a corner.
    for theta in [0., 0.2, 0.7, 1.0, 1.25, 1.5] {
        for i in -40..=40 {
            verify(theta, i as f32 * 0.05);
        }
    }
    for angle in 0..=40 {
        for i in -100..=100 {
            verify(angle as f32 * 0.039, i as f32 * 0.02);
        }
    }
}
