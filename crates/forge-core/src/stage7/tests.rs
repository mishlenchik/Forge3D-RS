use super::*;
use crate::{FloorContactConstraint, Transform, Vec3};
use SyncOrigin::*;

fn push(state: &mut LiveSyncState, origin: SyncOrigin, edit: SyncEdit) -> Result<()> {
    let base = state.revision();
    state.apply_from(
        origin,
        &LiveSceneSyncDelta {
            scene: LiveSceneId(7),
            base,
            revision: LiveRevision(base.0 + 1),
            origin,
            edit,
        },
    )
}
#[test]
fn pin_cannot_be_spoofed_or_replayed() {
    let mut s = LiveSyncState::new(LiveSceneId(7));
    let (lock, bone, pose) = (LiveLockId(21), LiveBoneId(3), Transform::default());
    let pin = SyncEdit::Protect {
        value: HumanOverride::PinnedBonePose(PinnedBonePose { lock, bone, pose }),
    };
    assert!(push(&mut s, AiCore, pin).is_err());
    push(&mut s, StudioViewport, pin).unwrap();
    let edit = SyncEdit::SetBone { bone, pose };
    assert!(push(&mut s, AiCore, edit).is_err());
    assert!(push(&mut s, AiCore, SyncEdit::ReplaceScene { sha256: [3; 32] }).is_err());
    let d = LiveSceneSyncDelta {
        scene: LiveSceneId(7),
        base: LiveRevision(1),
        revision: LiveRevision(2),
        origin: StudioViewport,
        edit: SyncEdit::Unlock { lock },
    };
    assert!(s.apply_from(AiCore, &d).is_err());
    assert_eq!(s.revision(), LiveRevision(1));
    s.apply_from(StudioViewport, &d).unwrap();
    assert!(s.apply_from(StudioViewport, &d).is_err());
    push(&mut s, AiCore, edit).unwrap();
    assert!(s.locks().is_empty());
    assert!(LiveSceneSyncDelta {
        base: LiveRevision(u64::MAX),
        revision: LiveRevision(0),
        ..d
    }
    .validate()
    .is_err());
    assert!(std::mem::size_of::<LiveSceneSyncDelta>() < 256);
}

#[test]
fn mask_blocks_overlap_not_adjacent_pixels() {
    let mut s = LiveSyncState::new(LiveSceneId(7));
    let layer = LiveLayerId(8);
    let rect = PaintRect {
        min: [2, 2],
        max: [5, 5],
    };
    let mask = ProtectedPaintMask {
        lock: LiveLockId(1),
        layer,
        rect,
    };
    push(
        &mut s,
        StudioViewport,
        SyncEdit::Protect {
            value: HumanOverride::ProtectedPaintMask(mask),
        },
    )
    .unwrap();
    let paint = |start| SyncEdit::Paint {
        layer,
        rect: PaintRect {
            min: [start, 0],
            max: [9, 8],
        },
        linear_rgba: [1.; 4],
    };
    assert!(push(&mut s, AiCore, paint(4)).is_err());
    push(&mut s, AiCore, paint(5)).unwrap();
    assert!(push(&mut s, AiCore, paint(9)).is_err());
    assert_eq!(s.revision(), LiveRevision(2));
}

#[test]
fn shader_rejects_cycles_bad_sockets_and_bad_ramp() {
    use ShaderNode::*;
    let mut graph = ShaderNodeGraph {
        nodes: vec![
            Noise {
                scale: 9.,
                octaves: 4,
                seed: 1,
            },
            Voronoi {
                scale: 3.,
                jitter: 0.5,
                seed: 2,
            },
            CurvaturePointiness { gain: 3. },
            ColorRamp {
                factor: ScalarSocket::Node(ShaderNodeId(0)),
                stops: vec![
                    RampStop {
                        at: 0.,
                        linear_rgb: [0.; 3],
                    },
                    RampStop {
                        at: 1.,
                        linear_rgb: [1.; 3],
                    },
                ],
            },
            PrincipledBSDF {
                base_color: ColorSocket::Node(ShaderNodeId(3)),
                roughness: ScalarSocket::Node(ShaderNodeId(1)),
                metallic: ScalarSocket::Constant(0.1),
                subsurface: SubsurfaceScattering {
                    weight: ScalarSocket::Node(ShaderNodeId(2)),
                    radius_m: [0.01; 3],
                },
                transmission: Transmission {
                    weight: ScalarSocket::Constant(0.3),
                    ior: 1.46,
                },
            },
        ],
        surface: ShaderNodeId(4),
        world: WorldLightPath {
            hdri_key: "studio".into(),
            lighting_strength: 1.,
            camera_backdrop: ColorSocket::Constant([0.08; 3]),
        },
    };
    graph.validate().unwrap();
    graph.world.camera_backdrop = ColorSocket::Node(ShaderNodeId(1));
    assert!(graph.validate().is_err());
    graph.world.camera_backdrop = ColorSocket::Node(ShaderNodeId(3));
    if let ColorRamp { factor, .. } = &mut graph.nodes[3] {
        *factor = ScalarSocket::Node(ShaderNodeId(3));
    }
    assert!(graph.validate().is_err());
    if let ColorRamp { factor, stops } = &mut graph.nodes[3] {
        *factor = ScalarSocket::Constant(0.5);
        stops[1].at = 0.;
    }
    assert!(graph.validate().is_err());
}
#[test]
fn physics_bounds_and_frames() {
    let mut c = PhysicsSimConfig::default();
    c.validate().unwrap();
    assert_eq!(
        FloorContactConstraint::authored_to_engine(c.gravity_m_s2),
        -9.81 * Vec3::Y
    );
    c.contact.floor_z_m = -0.001;
    assert!(c.validate().is_err());
    c.contact.floor_z_m = 0.;
    c.spring.mass_kg = f32::NAN;
    assert!(c.validate().is_err());
}
#[test]
fn telemetry_requires_rollback_and_complete_recovery() {
    use AutopilotFault::*;
    let mut report = AutopilotBenchmarkReport {
        input_id: "fixture".into(),
        seed: 9,
        policy: RecoveryPolicy {
            max_attempts: 3,
            min_wall_mm: 2.,
            max_gap_mm: 0.,
            max_uv_error: 0.001,
        },
        trials: [BrokenCoordinates, FloatingParts, ThinWalls, UvSeamArtifacts]
            .into_iter()
            .enumerate()
            .map(|(i, fault)| AutopilotTrial {
                case_id: i as u32,
                fault,
                rejection: Some("rejected".into()),
                before_digest: "a".into(),
                after_rollback_digest: "a".into(),
                final_digest: "b".into(),
                invalid_commits: 0,
                proposed_tool: Some("repair".into()),
                executed_tool: Some("repair".into()),
                attempts: 1,
                accepted_edits: 1,
                elapsed_us: 12,
                observed: Some(AssetObservation {
                    invalid_coordinates: 0,
                    max_gap_mm: 0.,
                    min_wall_mm: 2.,
                    max_uv_error: 0.,
                    errors: 0,
                    warnings: 0,
                }),
            })
            .collect(),
    };
    assert!(report.passed());
    report.trials[0].invalid_commits = 1;
    assert_eq!(report.recovered_count(), 3);
    assert!(!report.passed());
    report.trials[0].invalid_commits = 0;
    report.trials[1].observed.as_mut().unwrap().min_wall_mm = 1.9;
    assert!(!report.passed());
    report.trials.remove(1);
    assert!(!report.passed());
    report.trials[0].after_rollback_digest = "c".into();
    assert_eq!(report.recovered_count(), 2);
}

#[test]
fn scene_body_rejects_invalid_or_ambiguous_inputs() {
    let mut body = SceneBody::rigid("panel");
    body.validate(4).unwrap();
    assert!(body.validate(0).is_err());
    body.pinned_vertices = vec![0];
    assert!(body.validate(4).is_err());
    body.kind = SceneBodyKind::Cloth;
    body.validate(4).unwrap();
    for pins in [vec![0, 0], vec![0, 4], vec![u32::MAX]] {
        body.pinned_vertices = pins;
        assert!(body.validate(4).is_err());
    }
    body.pinned_vertices = vec![];
    for mass in [0., -1., f32::NAN, f32::INFINITY] {
        body.mass_kg = mass;
        assert!(body.validate(4).is_err());
    }
    body.mass_kg = 1.;
    body.velocity_m_s = Vec3::NAN;
    assert!(body.validate(4).is_err());
    body.velocity_m_s = Vec3::ZERO;
    body.part = "  ".into();
    assert!(body.validate(4).is_err());
}
