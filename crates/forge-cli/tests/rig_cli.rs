use forge_core::{Bone, RigDocument, Scene, Skeleton, Transform, Vec3};
use forge_geom::{primitive, Primitive};
use serde_json::{json, Value};
use std::{
    fs,
    path::PathBuf,
    process::{Command, Output},
    time::{SystemTime, UNIX_EPOCH},
};

struct Temp(PathBuf);
impl Temp {
    fn new() -> Self {
        let root = std::env::temp_dir().join(format!(
            "forge3d-rig-cli-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir(&root).unwrap();
        Self(root)
    }
}
impl Drop for Temp {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn run(dir: &Temp, args: &[&str]) -> Output {
    let out = Command::new(env!("CARGO_BIN_EXE_forge3d"))
        .current_dir(&dir.0)
        .args(args)
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{args:?}: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    out
}

#[test]
fn rig_commands_bind_pose_and_audit_in_fresh_processes() {
    let dir = Temp::new();
    let mesh = primitive(&Primitive::Box {
        size: Vec3::new(0.04, 0.02, 0.01),
    })
    .unwrap();
    let mut fixture = RigDocument {
        scene: Scene {
            parts: vec![
                forge_core::Part {
                    id: "plate_a".into(),
                    mesh: mesh.clone(),
                    ..Default::default()
                },
                forge_core::Part {
                    id: "plate_b".into(),
                    mesh,
                    transform: Transform {
                        translation: Vec3::X * 0.08,
                        ..Default::default()
                    },
                    ..Default::default()
                },
            ],
            ..Default::default()
        },
        skeleton: Skeleton {
            bones: vec![
                Bone {
                    name: "plate_a".into(),
                    parent: None,
                    bind: Transform::default(),
                    limits: None,
                },
                Bone {
                    name: "plate_b".into(),
                    parent: None,
                    bind: Transform {
                        translation: Vec3::X * 0.08,
                        ..Default::default()
                    },
                    limits: None,
                },
            ],
        },
        ..Default::default()
    };
    // Export an unbound fixture, then ensure bind actually writes the weights.
    fixture.skins.clear();
    fs::write(
        dir.0.join("unbound.json"),
        serde_json::to_vec(&fixture).unwrap(),
    )
    .unwrap();
    fs::write(
        dir.0.join("pose.json"),
        serde_json::to_vec(&json!({"plate_a":[0.,0.,0.70710677,0.70710677]})).unwrap(),
    )
    .unwrap();
    run(&dir, &["rig_auto_bind", "unbound.json", "bound.json"]);
    let bound: RigDocument =
        serde_json::from_slice(&fs::read(dir.0.join("bound.json")).unwrap()).unwrap();
    assert_eq!(bound.skins.len(), 2);
    run(
        &dir,
        &[
            "pose_set",
            "bound.json",
            "pose.json",
            "posed.json",
            "dual_quaternion",
        ],
    );
    let posed: Scene =
        serde_json::from_slice(&fs::read(dir.0.join("posed.json")).unwrap()).unwrap();
    assert!(
        (posed
            .part_world_bounds("plate_a")
            .unwrap()
            .unwrap()
            .size()
            .x
            - 0.02)
            .abs()
            < 1e-6
    );
    let audit = run(
        &dir,
        &[
            "pose_clearance_audit",
            "bound.json",
            "pose.json",
            "dual_quaternion",
        ],
    );
    let report: Value = serde_json::from_slice(&audit.stdout).unwrap();
    assert_eq!(report["passed"], true);
    assert_eq!(
        report["rigid_self_contact_rest_parts"],
        json!(["plate_a", "plate_b"])
    );
    assert!((report["minimum_clearance_mm"].as_f64().unwrap() - 50.).abs() < 1e-4);
}

#[test]
fn doctor_real_fast_and_explicit_disk_checks() {
    let dir = Temp::new();
    for (args, disk) in [
        (&["doctor"][..], false),
        (&["doctor", "--filesystem"][..], true),
    ] {
        let out = run(&dir, args);
        let report: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(report["status"], "passed");
        assert_eq!(report["mcp"]["tools"], forge_agent::mcp::CORE_TOOLS.len());
        assert_eq!(report["interchange"]["filesystem_checked"], disk);
        assert_eq!(report["interchange"]["probe"]["glb"]["triangles"], 12);
        assert_eq!(report["interchange"]["probe"]["gltf"]["triangles"], 12);
    }
}

#[test]
fn native_smoke_rejects_invalid_or_existing_destinations_before_gpu() {
    let dir = Temp::new();
    fs::write(dir.0.join("existing.png"), b"do not replace").unwrap();
    for (path, message) in [
        ("frame.txt", ".png extension"),
        ("existing.png", "will not overwrite"),
    ] {
        let out = Command::new(env!("CARGO_BIN_EXE_forge3d"))
            .current_dir(&dir.0)
            .args(["gpu-smoke", path])
            .output()
            .unwrap();
        assert!(!out.status.success());
        assert!(out.stdout.is_empty());
        assert!(String::from_utf8_lossy(&out.stderr).contains(message));
    }
    assert_eq!(
        fs::read(dir.0.join("existing.png")).unwrap(),
        b"do not replace"
    );
    assert!(!dir.0.join("frame.txt").exists());
}

#[test]
fn surface_study_export_and_writes_fail_closed_before_baking() {
    let dir = Temp::new();
    fs::create_dir(dir.0.join("occupied")).unwrap();
    fs::write(dir.0.join("occupied/previous"), b"keep").unwrap();
    for args in [
        &[
            "surface-study",
            "absent",
            "2048",
            "--export-approved",
            "missing.png",
        ][..],
        &["surface-study", "occupied", "2048", "--bake-only"][..],
        &["surface-study", "invalid", "4097"][..],
    ] {
        let out = Command::new(env!("CARGO_BIN_EXE_forge3d"))
            .current_dir(&dir.0)
            .args(args)
            .output()
            .unwrap();
        assert!(!out.status.success(), "{args:?}");
        assert!(out.stdout.is_empty(), "{args:?}");
    }
    assert!(!dir.0.join("absent").exists());
    assert!(!dir.0.join("invalid").exists());
    assert!(!dir.0.join("occupied/surface_study.glb").exists());
    assert_eq!(fs::read(dir.0.join("occupied/previous")).unwrap(), b"keep");
}

#[test]
fn textured_rtx_smoke_rejects_invalid_glb_before_creating_frame() {
    let dir = Temp::new();
    fs::write(dir.0.join("fake.glb"), b"this is not a binary glTF").unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_forge3d"))
        .current_dir(&dir.0)
        .args(["gpu-smoke", "frame.png", "--input", "fake.glb"])
        .output()
        .unwrap();
    assert!(!out.status.success());
    assert!(out.stdout.is_empty());
    assert!(String::from_utf8_lossy(&out.stderr).contains("not a binary glTF"));
    assert!(!dir.0.join("frame.png").exists());
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1);
}
