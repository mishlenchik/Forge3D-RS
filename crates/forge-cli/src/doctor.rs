//! Small verified health probes. GPU initialization is an explicit deeper check.
use forge_core::{ForgeError, Part, Result, Scene, Transform, Vec3};
use serde_json::{json, Value};
use std::{
    fs,
    path::PathBuf,
    time::{Instant, SystemTime, UNIX_EPOCH},
};

fn err(e: impl Into<String>) -> ForgeError {
    ForgeError(e.into())
}

pub fn run(gpu: bool, filesystem: bool) -> Result<()> {
    let started = Instant::now();
    let stage = Instant::now();
    let backend = if gpu {
        match forge_render::probe_backend()? {
            forge_render::Backend::Cpu => {
                json!({"status":"passed","backend":"cpu","adapter_checked":true,"software_fallback":true})
            }
            forge_render::Backend::Wgpu(adapter) => {
                json!({"status":"passed","backend":"wgpu","adapter_checked":true,"adapter":adapter})
            }
        }
    } else {
        forge_render::probe_cpu()?;
        json!({"status":"passed","backend":"cpu","adapter_checked":false,"software_fallback":true})
    };
    let render_ms = ms(stage);
    // Workloads are independent. Overlap only the two *in-memory* probes,
    // retaining the real MCP exchange and both full exporter/importer checks.
    // No implicit CPU-only path for --gpu, no speculative filesystem writes.
    let worker = if !gpu && !filesystem {
        std::thread::Builder::new()
            .spawn(|| timed(|| probe_interchange(false)))
            .ok()
    } else {
        None
    };
    let concurrent = worker.is_some();
    let ((tools, schema_ms), (gltf, export_ms)) = if let Some(worker) = worker {
        let schema = timed(forge_agent::mcp::doctor_schema_probe);
        // Join even if the MCP probe failed. Never leave a detached worker
        // or turn a round-trip failure into a successful health report.
        let roundtrip = worker
            .join()
            .map_err(|_| err("interchange probe panicked"))?;
        (schema?, roundtrip?)
    } else {
        // This is also the safe path if the host disallows new threads.
        (
            timed(forge_agent::mcp::doctor_schema_probe)?,
            timed(|| probe_interchange(filesystem))?,
        )
    };

    let elapsed = ms(started);
    println!(
        "{}",
        serde_json::to_string_pretty(&json!({
            "status":"passed",
            "mode":if gpu {"adapter_probe"} else {"fast_cpu"},
            "elapsed_ms":elapsed,
            "concurrent_probes":concurrent,
            "target_ms":5.0,
            "within_5_ms":!gpu && !filesystem && elapsed < 5.0,
            "target_scope":"The <5 ms release gate is the median of 21 fresh standard process wall times, not elapsed_ms in this individual report.",
            "render":{"probe":backend,"elapsed_ms":render_ms},
            "mcp":{"status":"passed","tools":tools,"elapsed_ms":schema_ms},
            "interchange":{"probe":gltf,"filesystem_checked":filesystem,"elapsed_ms":export_ms}
        }))
        .map_err(|e| err(e.to_string()))?
    );
    Ok(())
}

fn timed<T>(probe: impl FnOnce() -> Result<T>) -> Result<(T, f64)> {
    let started = Instant::now();
    let result = probe()?;
    Ok((result, ms(started)))
}

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1000.0
}

struct ProbeDirectory(PathBuf);
impl ProbeDirectory {
    fn new() -> Result<Self> {
        let base = std::env::temp_dir();
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_err(|e| err(e.to_string()))?
            .as_nanos();
        let builder = &mut fs::DirBuilder::new();
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            builder.mode(0o700);
        }
        for n in 0..5 {
            let p = base.join(format!("forge3d-doctor-{}-{now}-{n}", std::process::id()));
            match builder.create(&p) {
                Ok(()) => return Ok(Self(p)),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => (),
                Err(e) => return Err(e.into()),
            }
        }
        Err(err("cannot create the private doctor scratch directory"))
    }
}
impl Drop for ProbeDirectory {
    fn drop(&mut self) {
        for name in ["probe.gltf", "probe.glb", "probe.bin"] {
            let _ = fs::remove_file(self.0.join(name));
        }
        let _ = fs::remove_dir(&self.0);
    }
}
fn probe_interchange(filesystem: bool) -> Result<Value> {
    // This fixture explicitly requires exporter and importer to agree about hierarchy,
    // transforms, actual geometry and PBR; it does not just check extensions.
    let mut session = forge_agent::Session::new("Forge doctor");
    let command=serde_json::from_str(r#"{"op":"create_part","id":"part","primitive":{"type":"box","size":[0.05,0.07,0.1]},"material":"warm_brass","transform":{"translation":[0.1,0.15,0.2]}}"#)
        .map_err(|e| err(format!("doctor fixture command: {e}")))?;
    session.execute(command)?;
    let mut scene: Scene = session.into_scene();
    scene.parts.insert(
        0,
        Part {
            id: "mount".into(),
            label: "Hierarchy fixture".into(),
            transform: Transform {
                translation: Vec3::new(0.3, 0.2, 0.1),
                ..Transform::default()
            },
            ..Part::default()
        },
    );
    scene.parts[1].parent = Some("mount".into());
    let mut result = serde_json::Map::new();
    let disk = filesystem.then(ProbeDirectory::new).transpose()?;
    for ext in ["glb", "gltf"] {
        let (round, bytes) = if let Some(dir) = &disk {
            let path = dir.0.join(format!("probe.{ext}"));
            forge_io::export_scene(&scene, &path)?;
            (forge_io::import_scene(&path)?, fs::read(&path)?)
        } else {
            forge_io::roundtrip_gltf_in_memory(&scene, ext == "glb")?
        };
        let doc = if ext == "glb" {
            if bytes.len() < 20
                || bytes.get(..4) != Some(b"glTF")
                || le(&bytes, 4)? != 2
                || le(&bytes, 8)? as usize != bytes.len()
                || bytes.get(16..20) != Some(b"JSON")
            {
                return Err(err("invalid glTF 2.0 GLB header"));
            }
            let end = 20usize
                .checked_add(le(&bytes, 12)? as usize)
                .ok_or_else(|| err("invalid GLB JSON length"))?;
            bytes
                .get(20..end)
                .ok_or_else(|| err("truncated GLB JSON"))?
        } else {
            &bytes
        };
        let doc: Value = serde_json::from_slice(doc)
            .map_err(|e| err(format!("invalid {ext} JSON document: {e}")))?;
        if doc["asset"]["version"] != "2.0"
            || !doc["meshes"].is_array()
            || !doc["nodes"].is_array()
            || !doc["buffers"].is_array()
        {
            return Err(err(format!(
                "{ext} did not produce glTF 2.0 scene, nodes, mesh and buffer records"
            )));
        }
        let part = round
            .part("part")
            .ok_or_else(|| err("round-trip lost part"))?;
        let box_before = scene.bounds()?.ok_or_else(|| err("fixture empty"))?;
        let box_after = round
            .bounds()?
            .ok_or_else(|| err("round-trip lost bounds"))?;
        if round.triangle_count() != 12
            || part.parent.as_deref() != Some("mount")
            || !box_before.min.abs_diff_eq(box_after.min, 1e-6)
            || !box_before.max.abs_diff_eq(box_after.max, 1e-6)
            || (part.material.metallic - scene.parts[1].material.metallic).abs() > 1e-6
        {
            return Err(err(format!(
                "{ext} round-trip changed topology, transform, hierarchy or metalness"
            )));
        }
        result.insert(
            ext.into(),
            json!({"status":"passed","triangles":round.triangle_count(),"bytes":bytes.len()}),
        );
    }
    Ok(Value::Object(result))
}
fn le(b: &[u8], offset: usize) -> Result<u32> {
    let number = b
        .get(offset..offset + 4)
        .ok_or_else(|| err("truncated GLB header"))?;
    Ok(u32::from_le_bytes([
        number[0], number[1], number[2], number[3],
    ]))
}
