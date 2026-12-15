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
        assert!(report["concurrent_probes"].is_boolean());
        if disk {
            assert_eq!(report["concurrent_probes"], false);
        }
        for value in ["render", "mcp", "interchange"] {
            let component = report[value]["elapsed_ms"].as_f64().unwrap();
            assert!(component >= 0. && component <= report["elapsed_ms"].as_f64().unwrap());
        }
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
            .args(["bench", "gpu-smoke", path])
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
            "bench",
            "surface-study",
            "absent",
            "2048",
            "--export-approved",
            "missing.png",
        ][..],
        &["bench", "surface-study", "occupied", "2048", "--bake-only"][..],
        &["bench", "surface-study", "invalid", "4097"][..],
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
        .args(["bench", "gpu-smoke", "frame.png", "--input", "fake.glb"])
        .output()
        .unwrap();
    assert!(!out.status.success());
    assert!(out.stdout.is_empty());
    assert!(String::from_utf8_lossy(&out.stderr).contains("not a binary glTF"));
    assert!(!dir.0.join("frame.png").exists());
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1);
}

#[test]
fn authoring_help_schema_and_executable_example() {
    let dir = Temp::new();
    let help = String::from_utf8(run(&dir, &["--help"]).stdout).unwrap();
    let bench = String::from_utf8(run(&dir, &["bench", "--help"]).stdout).unwrap();
    for hidden in [
        "startup",
        "review-plan",
        "stage6-checkpoint",
        "stage7-rtx",
        "demo-owl",
        "helio-v2",
        "helio-pbr",
    ] {
        assert!(!help.contains(hidden));
        assert!(bench.contains(hidden));
    }
    let schema: Value = serde_json::from_slice(&run(&dir, &["schema"]).stdout).unwrap();
    assert_eq!(
        schema["properties"]["commands"]["items"]["oneOf"]
            .as_array()
            .unwrap()
            .len(),
        26
    );
    for op in ["geo_node_graph", "physics_sim"] {
        assert!(schema["properties"]["commands"]["items"]["oneOf"]
            .as_array()
            .unwrap()
            .iter()
            .any(|entry| entry["$ref"] == format!("#/$defs/{op}")));
        assert_eq!(schema["$defs"][op]["properties"]["op"]["const"], op);
    }
    fs::write(
        dir.0.join("dusk.yaml"),
        run(&dir, &["schema", "--format", "yaml-example"]).stdout,
    )
    .unwrap();
    let summary: Value =
        serde_json::from_slice(&run(&dir, &["validate", "dusk.yaml"]).stdout).unwrap();
    assert_eq!(summary["overlap_warnings"], json!([]));
    assert!(summary["surface_contacts"].is_array());
    assert_eq!(summary["watertight"], true);
    for flags in [
        vec!["--camera", "missing"],
        vec!["--beauty", "--diagnostic"],
        vec!["--camera"],
        vec!["--label-page", "0"],
        vec!["--label-page", "2", "--beauty"],
        vec!["--label-page", "1", "--label-page", "1"],
        vec!["--label-page", "no"],
        vec!["--samples", "4"],
        vec!["--beauty", "--samples", "2"],
        vec!["--beauty", "--samples", "4", "--samples", "4"],
        vec!["--beauty", "--samples", "4", "--require-rtx4060"],
    ] {
        let out = Command::new(env!("CARGO_BIN_EXE_forge3d"))
            .current_dir(&dir.0)
            .args(["render", "dusk.yaml", "bad.png"])
            .args(&flags)
            .output()
            .unwrap();
        assert!(!out.status.success());
        assert!(!dir.0.join("bad.png").exists());
    }
}

#[cfg(feature = "viewer")]
#[test]
fn glb_viewport_snapshot_is_headless_and_fails_closed() {
    let dir = Temp::new();
    let fixture = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../forge-viewer/tests/fixtures/live_rig.glb");
    let render = |extra: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_forge3d"))
            .current_dir(&dir.0)
            .args(["preview", "--snapshot"])
            .arg(&fixture)
            .arg("map.png")
            .args(extra)
            .env_remove("DISPLAY")
            .env_remove("WAYLAND_DISPLAY")
            .output()
            .unwrap()
    };
    let out = render(&["--mode", "normal"]);
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let metadata: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(metadata["headless"], true);
    let before = fs::read(dir.0.join("map.png")).unwrap();
    assert_eq!(&before[..8], b"\x89PNG\r\n\x1a\n");
    assert!(metadata.get("lod").is_none());
    let full = render(&["--mode", "normal", "--triangle-budget", "8388608"]);
    assert!(
        full.status.success(),
        "{}",
        String::from_utf8_lossy(&full.stderr)
    );
    let info: Value = serde_json::from_slice(&full.stdout).unwrap();
    assert_eq!(
        info["lod"]["source_triangles"],
        info["lod"]["selected_triangles"]
    );
    assert_eq!(info["lod"]["target_met"], true);
    assert_eq!(fs::read(dir.0.join("map.png")).unwrap(), before);
    for flags in [
        &["--mode", "none"][..],
        &["--triangle-budget", "0"],
        &["--triangle-budget", "1.5"],
        &["--triangle-budget", "8", "--triangle-budget", "16"],
        &["--triangle-budget"],
        &["--mode", "normal", "--mode", "beauty"],
        &["--camera", "missing"],
        &["--camera"],
    ] {
        assert!(!render(flags).status.success());
        assert_eq!(fs::read(dir.0.join("map.png")).unwrap(), before);
    }
}

#[test]
fn diagnostic_label_pagination_preserves_existing_outputs_on_invalid_pages() {
    let dir = Temp::new();
    fs::write(dir.0.join("scene.yaml"), forge_agent::mcp::YAML_EXAMPLE).unwrap();
    let render = |options: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_forge3d"))
            .env("FORGE_RENDER_BACKEND", "cpu")
            .current_dir(&dir.0)
            .args(["render", "scene.yaml", "result.png", "640", "480"])
            .args(options)
            .output()
            .unwrap()
    };
    let first = render(&["--diagnostic", "--label-page", "1"]);
    assert!(
        first.status.success(),
        "{}",
        String::from_utf8_lossy(&first.stderr)
    );
    let report: Value = serde_json::from_slice(&first.stdout).unwrap();
    assert_eq!(report["label_page"], 1);
    assert!(report["label_pages"].as_u64().unwrap() >= 1);
    let before = fs::read(dir.0.join("result.png")).unwrap();
    assert!(!render(&["--diagnostic", "--label-page", "999"])
        .status
        .success());
    assert_eq!(fs::read(dir.0.join("result.png")).unwrap(), before);
    let beauty = render(&["--beauty", "--samples", "4"]);
    assert!(
        beauty.status.success(),
        "{}",
        String::from_utf8_lossy(&beauty.stderr)
    );
    assert_eq!(
        serde_json::from_slice::<Value>(&beauty.stdout).unwrap()["samples"],
        4
    );
}

#[test]
fn mcp_recipe_example_produces_real_beauty_diagnostics_and_export() {
    use std::{io::Write, process::Stdio};
    let dir = Temp::new();
    let requests = run(&dir, &["schema", "--format", "mcp-example"]).stdout;
    let mut child = Command::new(env!("CARGO_BIN_EXE_forge3d"))
        .current_dir(&dir.0)
        .env("FORGE_RENDER_BACKEND", "cpu")
        .args(["mcp", ".", "Dusk"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    // Drain responses while writing to avoid Windows pipe capacity deadlock.
    let mut input = child.stdin.take().unwrap();
    let sender = std::thread::spawn(move || input.write_all(&requests));
    let out = child.wait_with_output().unwrap();
    sender.join().unwrap().unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let mut replies = 0;
    for packet in serde_json::Deserializer::from_slice(&out.stdout).into_iter::<Value>() {
        let packet = packet.unwrap();
        assert!(
            packet.get("error").is_none() && packet["result"]["isError"] != true,
            "{packet}"
        );
        if packet.get("id").is_some() {
            replies += 1;
        }
    }
    assert_eq!(
        replies,
        forge_agent::mcp::example_requests().unwrap().len() - 1
    );
    for name in ["dusk-beauty.png", "dusk-diagnostic.png"] {
        assert!(fs::read(dir.0.join(name))
            .unwrap()
            .starts_with(b"\x89PNG\r\n\x1a\n"));
    }
    assert!(fs::read(dir.0.join("dusk.glb"))
        .unwrap()
        .starts_with(b"glTF"));
}
