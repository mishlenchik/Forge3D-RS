//! An initially horizontal panel sweeps a smaller, fast-moving patch.
//! The patch enters the supporting plane outside the panel, then would pass
//! through the interior before the end of the very same substep.
use super::*;
fn hinged_panel(reverse: bool, lateral: f32) -> (Scene, [SceneBody; 2], PhysicsSimConfig) {
    let mut cfg = settings();
    cfg.gravity_m_s2 = Vec3::ZERO;
    cfg.timestep_s = 0.1;
    cfg.substeps = 1;
    cfg.spring.damping_ns_m = 0.;
    let panel = |id: &str, points: [Vec3; 3]| Part {
        id: id.into(),
        mesh: Mesh {
            positions: points.map(|p| Vec3::new(p.x, 1. + p.z, -p.y)).to_vec(),
            faces: vec![if reverse {
                vec![2, 1, 0]
            } else {
                vec![0, 1, 2]
            }],
            ..Default::default()
        },
        ..Default::default()
    };
    let lower = panel("hinge", [Vec3::ZERO, Vec3::X, Vec3::Y]);
    let p = Vec3::new(-0.625 + lateral, 0., -0.1875);
    let upper = panel("patch", [p, p + Vec3::X * 0.02, p + Vec3::Y * 0.02]);
    let mut hinge = fabric("hinge", SceneBodyKind::Cloth);
    hinge.pinned_vertices = vec![0, 1];
    hinge.velocity_m_s = Vec3::Z * 10.;
    hinge.mass_kg = 10000.;
    let mut patch = fabric("patch", SceneBodyKind::Cloth);
    patch.velocity_m_s = Vec3::splat(10.);
    (scene(vec![lower, upper]), [hinge, patch], cfg)
}
fn hinge_distance(s: &Scene) -> f32 {
    let f = &s.parts[0].mesh.positions;
    let n = (f[1] - f[0]).cross(f[2] - f[0]).normalize();
    s.parts[1]
        .mesh
        .positions
        .iter()
        .map(|&p| n.dot(p - f[0]))
        .fold(f32::INFINITY, f32::min)
}

#[test]
fn fast_patch_keeps_its_clearance_from_a_hinged_panel_in_one_substep() {
    for reversed in [false, true] {
        for offset in [0., -0.04, 0.02] {
            let (mut s, mut bodies, cfg) = hinged_panel(reversed, offset);
            let mut replay = s.clone();
            let report = simulate_scene_bodies(&mut s, &bodies, 1, &cfg, None).unwrap();
            assert!(report.body_contacts > 0);
            let gap = hinge_distance(&s);
            assert!(
                gap >= cfg.spring.thickness_m - 1e-6,
                "gap={gap}, offset={offset}"
            );
            bodies.reverse();
            let other = simulate_scene_bodies(&mut replay, &bodies, 1, &cfg, None).unwrap();
            assert_eq!((report, s), (other, replay));
        }
        let (mut missed, bodies, cfg) = hinged_panel(reversed, -0.3);
        let report = simulate_scene_bodies(&mut missed, &bodies, 1, &cfg, None).unwrap();
        assert_eq!(report.body_contacts, 0);
        assert!(hinge_distance(&missed) < -0.14);
    }
}
