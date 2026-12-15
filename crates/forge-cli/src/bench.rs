//! Reproducible acceptance probes. Only run this exact executable, with fixed
//! arguments. Never time a shell, drop warmups from startup, or equate the
//! doctor's internal stopwatch with observed process latency.
use forge_core::{ForgeError, Result};
use serde_json::{json, Value};
use std::{env, fs, process::Command, time::Instant};

fn error(s: impl Into<String>) -> ForgeError {
    ForgeError(s.into())
}
fn parse(bytes: &[u8]) -> Result<Value> {
    serde_json::from_slice(bytes).map_err(|e| error(format!("invalid benchmark response: {e}")))
}

fn summary(samples: &[u64]) -> Value {
    let mut sorted = samples.to_vec();
    sorted.sort_unstable();
    let millis = |ns: u64| ns as f64 / 1_000_000.;
    let p = |percentile: usize| millis(sorted[(percentile * sorted.len()).div_ceil(100) - 1]);
    json!({"samples_ns":samples,"first_ms":millis(samples[0]),"p50_ms":p(50),"p95_ms":p(95)})
}

fn validate_doctor(probe: &Value) -> Result<()> {
    if probe["mode"] != "fast_cpu"
        || probe["interchange"]["filesystem_checked"] != false
        || [
            "/status",
            "/render/probe/status",
            "/mcp/status",
            "/interchange/probe/glb/status",
            "/interchange/probe/gltf/status",
        ]
        .iter()
        .any(|p| probe.pointer(p).and_then(Value::as_str) != Some("passed"))
    {
        return Err(error("doctor failed the CPU, MCP or interchange probe"));
    }
    Ok(())
}

pub fn startup(enforce: bool) -> Result<()> {
    const RUNS: usize = 21;
    let exe = env::current_exe()?;
    let cases: [(&str, &[&str]); 4] = [
        ("doctor", &["doctor"]),
        ("help", &["--help"]),
        ("version", &["--version"]),
        ("catalog", &["schema", "--list"]),
    ];
    let mut results = json!({});
    let mut stages = Vec::with_capacity(RUNS);
    for (name, args) in cases {
        let mut timings = Vec::with_capacity(RUNS);
        for _ in 0..RUNS {
            let start = Instant::now();
            let output = Command::new(&exe).args(args).output()?;
            timings.push(start.elapsed().as_nanos() as u64);
            if !output.status.success() {
                return Err(error(format!(
                    "bench startup: {name} exited with {}",
                    output.status
                )));
            }
            // Parse and validate *outside* the timer, after each child exits.
            match name {
                "doctor" => {
                    let probe = parse(&output.stdout)?;
                    validate_doctor(&probe)?;
                    stages.push(json!({
                        "total":probe["elapsed_ms"],"mcp":probe["mcp"]["elapsed_ms"],
                        "concurrent_probes":probe["concurrent_probes"],
                        "render":probe["render"]["elapsed_ms"],"interchange":probe["interchange"]["elapsed_ms"]
                    }));
                }
                "help" if output.stdout == super::HELP.as_bytes() => {}
                "version"
                    if output.stdout
                        == concat!("forge3d ", env!("CARGO_PKG_VERSION"), "\n").as_bytes() => {}
                "catalog"
                    if parse(&output.stdout)?["commands"]
                        .as_array()
                        .is_some_and(|list| list.iter().any(|e| e["op"] == "geo_node_graph")) => {}
                _ => {
                    return Err(error(format!(
                        "bench startup: unexpected response from {name}"
                    )))
                }
            }
        }
        results[name] = summary(&timings);
    }
    let under = results["doctor"]["p50_ms"].as_f64().is_some_and(|v| v < 5.);
    let release = !cfg!(debug_assertions);
    // Hash only after timing. Reading the binary up front changes cache state.
    let digest = crate::sha::sha256(fs::File::open(&exe)?)?;
    let report = json!({
        "benchmark":"startup","version":env!("CARGO_PKG_VERSION"),
        "os":env::consts::OS,"arch":env::consts::ARCH,"debug_assertions":!release,
        "method":"21 consecutive fresh processes per command. Doctor first. Includes spawn, stdout capture and exit. No discarded runs; OS caches not flushed.",
        "runs_per_command":RUNS,"wall":results,"doctor_internal_ms":stages,
        "binary_sha256":digest,"binary_bytes":exe.metadata()?.len(),
        "target":{"command":"doctor","statistic":"p50_ms","strictly_below":5.0,"met":under,"release_eligible":release}
    });
    println!("{report}");
    if enforce && (!under || !release) {
        return Err(error(
            "release doctor gate not met; use a release build with median wall time below 5 ms",
        ));
    }
    Ok(())
}

fn review_case(segments: u32) -> Result<Value> {
    let mut commands = vec![json!({"op":"create_part","id":"object",
        "primitive":{"type":"uv_sphere","radius":1,"segments":segments,"rings":segments/2},
        "transform":{"translation":[0,1,0]}})];
    for i in 1..=23 {
        commands.push(json!({"op":"set_environment","environment":{"fog_density":0.002*i as f64,"fog_height_falloff":0.6}}));
    }
    let mut request = json!({"jsonrpc":"2.0","id":1,"method":"tools/call",
        "params":{"name":"plan_scene_edit","arguments":{"commands":commands,"review_only":true}}})
    .to_string();
    request.push('\n');
    let root = env::current_dir()?;
    let mut session = forge_agent::Session::new("Review latency");
    let mut baseline = Vec::new();
    let mut timings = Vec::new();
    let triangles = segments * (segments - 2);
    for i in 0..=5 {
        let mut packet = Vec::new();
        let start = Instant::now();
        forge_agent::mcp::serve(request.as_bytes(), &mut packet, &mut session, &root)?;
        let duration = start.elapsed().as_nanos() as u64;
        let response = parse(&packet)?;
        let body = &response["result"]["structuredContent"];
        if body["ok"] != true
            || body["result"]["phase"] != "reviewed"
            || body["result"]["candidate"]["triangle_count"] != triangles
            || body["result"]["command_count"] != 24
            || body["result"].get("planHash").is_some()
            || session.revision() != 0
            || !session.scene().parts.is_empty()
        {
            return Err(error(
                "review changed the live scene or returned an invalid candidate",
            ));
        }
        if i == 0 {
            baseline = packet;
        } else {
            if baseline != packet {
                return Err(error("repeated MCP review is not deterministic"));
            }
            timings.push(duration);
        }
    }
    Ok(
        json!({"segments":segments,"triangles":triangles,"command_count":24,"revision":0,
        "wire_bytes":baseline.len(),"wire_sha256":crate::sha::sha256(baseline.as_slice())?,
        "wall":summary(&timings)}),
    )
}

pub fn review() -> Result<()> {
    let cases = [review_case(64)?, review_case(96)?];
    println!(
        "{}",
        json!({"benchmark":"review-plan","version":env!("CARGO_PKG_VERSION"),
        "os":env::consts::OS,"arch":env::consts::ARCH,"debug_assertions":cfg!(debug_assertions),
        "method":"In-process MCP over JSON lines. One warmup and five timed read-only reviews per scene. Includes parsing, edits, QA and response serialization; excludes process startup and OS pipes.",
        "cases":cases})
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wall_order_preserves_the_first_invocation_and_uses_nearest_rank() {
        let ns = (1..=21).rev().map(|i| i * 1_000_000).collect::<Vec<u64>>();
        let report = summary(&ns);
        assert_eq!(report["first_ms"], 21.0);
        assert_eq!(report["p50_ms"], 11.0);
        assert_eq!(report["p95_ms"], 20.0);
        assert_eq!(report["samples_ns"], json!(ns));
    }
    #[test]
    fn no_partial_doctor_results_count_as_success() {
        let mut result = json!({"mode":"fast_cpu","status":"passed",
            "mcp":{"status":"passed"},"render":{"probe":{"status":"passed"}},
            "interchange":{"filesystem_checked":false,"probe":{"glb":{"status":"passed"},"gltf":{"status":"passed"}}}});
        validate_doctor(&result).unwrap();
        result["interchange"]["probe"]["glb"] = Value::Null;
        assert!(validate_doctor(&result).is_err());
    }
}
