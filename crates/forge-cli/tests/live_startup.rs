#![cfg(all(feature = "viewer", target_os = "linux"))]
use std::{
    path::Path,
    process::{Command, Stdio},
};

#[test]
fn live_requires_a_real_display_while_headless_can_replay_without_one() {
    let fixture =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../forge-viewer/tests/fixtures/live_rig.glb");
    let run = |mode: &str| {
        Command::new(env!("CARGO_BIN_EXE_forge3d"))
            .arg("preview")
            .arg(mode)
            .arg(&fixture)
            .env_remove("DISPLAY")
            .env_remove("WAYLAND_DISPLAY")
            .env_remove("WAYLAND_SOCKET")
            .stdin(Stdio::null())
            .output()
            .unwrap()
    };
    let native = run("--live");
    assert!(
        !native.status.success(),
        "unexpected successful startup without a display"
    );
    assert!(
        native.stdout.is_empty(),
        "MCP must not start before the viewport is ready"
    );
    let offscreen = run("--live-headless");
    assert!(
        offscreen.status.success(),
        "{}",
        String::from_utf8_lossy(&offscreen.stderr)
    );
}
