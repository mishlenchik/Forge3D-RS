use super::{cube, ContactRole, Part, Quat, Scene, Transform, Vec3};
use forge_geom::{diagnostics, spatial_report, validation_diagnostics};

const T: f32 = 0.0001;

/// Author all submillimetre deltas in a common local coordinate system.
/// The child's actual f32 translation must survive parent composition.
fn fixture(shift: f32, side: f32, gap: f32, role: ContactRole, direct: bool) -> Scene {
    let mut box_a = cube("left", Vec3::ZERO);
    box_a.transform.scale = Vec3::splat(side);
    box_a.parent = Some("platform".into());
    let mut box_b = cube("right", Vec3::ZERO);
    box_b.contact_role = role;
    if direct {
        box_b.parent = Some("left".into());
        box_b.transform.translation.x = 1. + gap / side;
    } else {
        box_b.parent = Some("platform".into());
        box_b.transform.scale = Vec3::splat(side);
        box_b.transform.translation.x = side + gap;
    }
    let root = Part {
        id: "platform".into(),
        transform: Transform {
            translation: Vec3::new(1.1, 0.743, -0.817) * shift,
            rotation: Quat::from_rotation_x(0.13)
                * Quat::from_rotation_y(0.14)
                * Quat::from_rotation_z(0.16),
            ..Default::default()
        },
        ..Default::default()
    };
    Scene {
        parts: vec![box_b, box_a, root],
        ..Default::default()
    }
}

#[test]
fn contacts_are_translation_invariant_without_making_parentage_a_physical_joint() {
    for role in [
        ContactRole::Structural,
        ContactRole::ParentChild,
        ContactRole::SurfaceAttached,
        ContactRole::Decal,
    ] {
        for direct in [false, true] {
            let excluded =
                direct || matches!(role, ContactRole::SurfaceAttached | ContactRole::Decal);
            for (gap, apart, wall) in [
                (0., false, false),
                (0.00005, false, false),
                (0.0006, true, false),
                (-0.002, false, false),
                (-0.008, false, true),
            ] {
                let base = fixture(0., 0.01, gap, role, direct);
                let reference = validation_diagnostics(&base, T).unwrap();
                let broad = spatial_report(&base, T).unwrap();
                let raw = diagnostics(&base, T).unwrap();
                assert_eq!(reference.floating_parts, if apart { 2 } else { 0 });
                assert_eq!(reference.report.disconnected.is_empty(), !apart);
                assert_eq!(reference.intersections, usize::from(wall && !excluded));
                assert_eq!(
                    reference.report.surface_contacts.len(),
                    usize::from(!apart && !wall && !excluded)
                );
                assert_eq!(raw.intersections, usize::from(gap < -T));
                assert_eq!(broad.disconnected, reference.report.disconnected);
                for shift in [2048., 8192.] {
                    let mut moved = fixture(shift, 0.01, gap, role, direct);
                    assert_eq!(validation_diagnostics(&moved, T).unwrap(), reference);
                    assert_eq!(diagnostics(&moved, T).unwrap(), raw);
                    assert_eq!(spatial_report(&moved, T).unwrap(), broad);
                    moved.parts.reverse();
                    assert_eq!(validation_diagnostics(&moved, T).unwrap(), reference);
                }
            }
        }
    }
}

#[test]
fn a_mirrored_sheared_parent_preserves_a_small_shared_face_and_a_true_gap() {
    for (gap, apart) in [(0., false), (0.0006, true)] {
        let mut scene = fixture(8192., 0.003, gap, ContactRole::Structural, false);
        scene.parts[2].parent = Some("site".into());
        scene.parts[2].transform.translation = Vec3::ZERO;
        scene.parts.push(Part {
            id: "site".into(),
            transform: Transform {
                translation: Vec3::splat(8192.),
                scale: Vec3::new(-1.25, 0.75, 0.8),
                rotation_deg: Some([32., -14., 5.]),
                ..Default::default()
            },
            ..Default::default()
        });
        let report = validation_diagnostics(&scene, T).unwrap();
        assert_eq!(report.floating_parts, if apart { 2 } else { 0 });
        assert_eq!(report.report.surface_contacts.len(), usize::from(!apart));
        assert_eq!(report.intersections, 0);
        assert_eq!(
            diagnostics(&scene, T).unwrap().report.disconnected,
            report.report.disconnected
        );
        // An OBB may cover the shear-induced gap. Only a missed true
        // contact would violate the broad phase's conservative contract.
        if !apart {
            assert!(spatial_report(&scene, T).unwrap().disconnected.is_empty());
        }
    }
}

#[test]
fn cached_parent_paths_still_reject_unknown_and_cyclic_ancestors() {
    for (name, reason) in [
        ("missing", "unknown part missing"),
        ("left", "scene graph cycle"),
    ] {
        let mut scene = fixture(0., 0.1, 0., ContactRole::Structural, false);
        scene.parts[2].parent = Some(name.into());
        assert!(diagnostics(&scene, T).unwrap_err().0.contains(reason));
        assert!(spatial_report(&scene, T).unwrap_err().0.contains(reason));
    }
}
