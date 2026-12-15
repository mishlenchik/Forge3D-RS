//! Verify agent-facing examples via new CLI processes, including real MCP stdio.
use serde_json::{json, Value};
use std::{
    fs,
    io::Write,
    path::PathBuf,
    process::{Command, Output, Stdio},
    time::{SystemTime, UNIX_EPOCH},
};

struct Scratch(PathBuf);
impl Scratch {
    fn new() -> Self {
        let root = std::env::temp_dir().join(format!(
            "forge3d-recipe-dx-{}-{}",
            std::process::id(),
            SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir(&root).unwrap();
        Self(root)
    }
    fn cli(&self, args: &[&str]) -> Command {
        let mut command = Command::new(env!("CARGO_BIN_EXE_forge3d"));
        command.args(args).current_dir(&self.0);
        command
    }
    fn run(&self, args: &[&str]) -> Vec<u8> {
        let out = self.cli(args).output().unwrap();
        assert!(
            out.status.success(),
            "{args:?}: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        out.stdout
    }
    fn fail(&self, args: &[&str]) -> Output {
        let out = self.cli(args).output().unwrap();
        assert!(!out.status.success(), "{args:?}");
        out
    }
    fn json(&self, args: &[&str]) -> Value {
        serde_json::from_slice(&self.run(args)).unwrap()
    }
    fn mcp(&self, input: &[u8]) -> Vec<Value> {
        let mut child = self
            .cli(&["mcp"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        child.stdin.take().unwrap().write_all(input).unwrap();
        let out = child.wait_with_output().unwrap();
        assert!(
            out.status.success(),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
        String::from_utf8(out.stdout)
            .unwrap()
            .lines()
            .map(|line| serde_json::from_str(line).unwrap())
            .collect()
    }
    fn rpc(&self, input: &[Value]) -> Vec<Value> {
        let lines = input.iter().map(|v| format!("{v}\n")).collect::<String>();
        self.mcp(lines.as_bytes())
    }
}
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn compact_discovery_executes_every_recipe_and_mcp_example_from_scratch() {
    let dir = Scratch::new();
    let catalog = dir.json(&["schema", "--list"]);
    assert!(catalog.to_string().len() < 6000);
    let full = dir.json(&["schema"]);
    let ops = catalog["commands"].as_array().unwrap();
    assert_eq!(ops.len(), full["$defs"].as_object().unwrap().len());
    for item in ops {
        let op = item["op"].as_str().unwrap();
        let shape = dir.json(&["schema", "--op", op]);
        assert_eq!(shape["properties"], full["$defs"][op]["properties"]);
        assert_eq!(shape["examples"][0]["op"], op);
        assert!(!item["profiles"].as_array().unwrap().is_empty());
        let yaml = dir.run(&["schema", "--op", op, "--format", "yaml-example"]);
        fs::write(dir.0.join("scene.yaml"), yaml).unwrap();
        let mut telemetry = dir.json(&["validate", "scene.yaml"]);
        assert_eq!(telemetry["watertight"], true, "{op}");
        let requests = dir.run(&["schema", "--format", "mcp-example", "--op", op]);
        let responses = dir.mcp(&requests);
        for packet in &responses {
            assert!(
                packet.get("error").is_none() && packet["result"]["isError"] != true,
                "{op}: {packet}"
            );
        }
        let inspection = &responses.last().unwrap()["result"]["structuredContent"];
        assert_eq!(inspection["ok"], true, "{op}");
        // Compare identical f32 world bounds, not JSON decimal spellings.
        let mut reported = inspection["telemetry"].clone();
        let bounds = |value: &mut Value| {
            serde_json::from_value::<forge_core::Aabb>(value["bounding_box"].take()).unwrap()
        };
        assert_eq!(bounds(&mut reported), bounds(&mut telemetry), "{op}");
        assert_eq!(reported, telemetry, "{op}");
        assert_eq!(
            fs::read_dir(&dir.0).unwrap().count(),
            1,
            "{op}: no side effects"
        );
    }
}

#[test]
fn mcp_recipe_prompt_is_read_only_and_unknown_ops_have_bounded_suggestions() {
    let dir = Scratch::new();
    let responses = dir.rpc(&[
        json!({"jsonrpc":"2.0","id":1,"method":"prompts/list"}),
        json!({"jsonrpc":"2.0","id":2,"method":"prompts/get","params":{"name":"forge3d_recipe"}}),
        json!({"jsonrpc":"2.0","id":3,"method":"prompts/get","params":{"name":"forge3d_recipe","arguments":{"op":"physics_sim"}}}),
        json!({"jsonrpc":"2.0","id":4,"method":"prompts/get","params":{"name":"forge3d_recipe","arguments":{"op":"physcis_sim"}}}),
        json!({"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"inspect_scene","arguments":{}}}),
    ]);
    assert!(responses[0]["result"]["prompts"]
        .as_array()
        .unwrap()
        .iter()
        .any(|p| p["name"] == "forge3d_recipe"));
    let body = |i: usize| {
        serde_json::from_str::<Value>(
            responses[i]["result"]["messages"][0]["content"]["text"]
                .as_str()
                .unwrap(),
        )
        .unwrap()
    };
    assert_eq!(body(1), dir.json(&["schema", "--list"]));
    let detail = body(2);
    assert_eq!(detail["example_recipe"]["commands"][1]["op"], "physics_sim");
    let call = &detail["mcp_call_after_prerequisites"];
    assert_eq!(call["name"], "physics_sim");
    assert_eq!(call["arguments"]["parts"], json!(["parcel"]));
    assert!(call["arguments"].get("op").is_none());
    assert_eq!(responses[3]["error"]["code"], -32602);
    assert!(responses[3]["error"]["message"]
        .as_str()
        .unwrap()
        .contains("physics_sim"));
    assert_eq!(
        responses[4]["result"]["structuredContent"]["result"]["revision"],
        0
    );
    for flags in [
        &["schema", "--op", "???"][..],
        &["schema", "--list", "--op", "add_light"],
        &["schema", "--op", "add_light", "--op", "add_light"],
        &["schema", "--op", "apply_decal", "--format", "invalid"],
        &["schema", "--op", "--format", "json"],
        &["schema", "--op", &"a".repeat(1024)],
    ] {
        let output = dir.fail(flags);
        assert!(output.stdout.is_empty() && output.stderr.len() < 400);
    }
    assert_eq!(
        dir.json(&["schema", "--op", "attach_to"]),
        dir.json(&["schema", "--op", "attach_part"])
    );
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn preflight_bounds_cover_single_recipe_and_active_scene_without_side_effects() {
    let dir = Scratch::new();
    let path = |s: &str| dir.0.join(s);
    fs::write(
        path("part.yaml"),
        dir.run(&[
            "schema",
            "--op",
            "geo_node_graph",
            "--format",
            "yaml-example",
        ]),
    )
    .unwrap();
    let graph = dir.json(&["validate", "--preflight", "part.yaml"]);
    assert_eq!(graph["result"]["read_only"], true);
    assert!(
        graph["result"]["estimate"]["output"]["triangles"]["min"]
            .as_u64()
            .unwrap()
            > 0
    );
    let sim = dir.json(&["schema", "--op", "physics_sim"])["examples"][0].clone();
    fs::write(path("sim.json"), sim.to_string()).unwrap();
    let missing = dir.fail(&["validate", "--preflight", "sim.json"]);
    let error: Value = serde_json::from_slice(&missing.stdout).unwrap();
    assert_eq!(error["diagnostic"]["path"], "/parts/0");
    let cost = dir.json(&[
        "validate",
        "--preflight",
        "sim.json",
        "--scene",
        "part.yaml",
    ]);
    assert_eq!(cost["result"]["estimate"]["body_count"], 1);
    assert_eq!(cost["result"]["estimate"]["steps"], sim["steps"]);
    let sleeve = include_str!("../../../examples/hanging_sleeve.yaml");
    let (base, physics) = sleeve.split_once("  - op: physics_sim").unwrap();
    fs::write(path("base.yaml"), base).unwrap();
    fs::write(
        path("physics.yaml"),
        format!("op: physics_sim{}", physics.replace("\n    ", "\n")),
    )
    .unwrap();
    let result = dir.json(&[
        "validate",
        "--preflight",
        "physics.yaml",
        "--scene",
        "base.yaml",
    ]);
    let estimate = &result["result"]["estimate"];
    for (k, value) in [
        ("body_count", 2),
        ("substeps", 120),
        ("welded_vertices", 72),
        ("pinned_particles", 2),
        ("minimum_work_units", 315600),
    ] {
        assert_eq!(estimate[k], value, "{result}");
    }
    let bad = dir.fail(&["validate", "--preflight", "base.yaml"]);
    let body: Value = serde_json::from_slice(&bad.stdout).unwrap();
    assert_eq!(body["diagnostic"]["code"], "preflight.single_command");
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 4);
}

#[test]
fn mcp_preflight_is_bounded_read_only_and_returns_actionable_json_pointers() {
    let dir = Scratch::new();
    let graph = json!({"op":"geo_node_graph","id":"tower","graph":{
        "nodes":[{"type":"primitive","primitive":{"type":"box","size":[1,1,1]}},
                 {"type":"city","input":0,"grid":[256,256],"spacing":[1,1],"floors":[1,2]}],"output":1}});
    let mut small = graph.clone();
    small["graph"]["nodes"][1]["grid"] = json!([3, 3]);
    let simulation = json!({"op":"physics_sim","parts":["parcel"],"steps":8});
    let call = |id: u32, name: &str, args: Value| json!({"jsonrpc":"2.0","id":id,"method":"tools/call","params":{"name":name,"arguments":args}});
    let records=dir.rpc(&[
        call(1,"plan_scene_edit",json!({"preflight":graph})),
        call(2,"plan_scene_edit",json!({"preflight":small})),
        call(3,"plan_scene_edit",json!({"preflight":simulation})),
        call(4,"plan_scene_edit",json!({"preflight":graph,"planHash":"not_a_token"})),
        call(5,"create_part",json!({"id":"parcel","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,1,0]}})),
        call(6,"plan_scene_edit",json!({"preflight":simulation})),
        call(7,"inspect_scene",json!({})),
    ]);
    let data = |i: usize| &records[i]["result"]["structuredContent"];
    let d = &data(0)["diagnostic"];
    assert_eq!(d["code"], "graph.vertex_limit");
    assert_eq!(d["path"], "/preflight/graph/nodes/1/grid");
    assert_eq!(d["requested"], 1_572_864);
    assert_eq!(d["limit"], 1_000_000);
    assert!(d["hint"].as_str().is_some_and(|v| !v.is_empty()));
    assert_eq!(data(1)["result"]["revision"], 0);
    assert_eq!(data(1)["result"]["estimate"]["node_count"], 2);
    assert_eq!(data(2)["diagnostic"]["path"], "/preflight/parts/0");
    assert_eq!(data(3)["diagnostic"]["code"], "preflight.exclusive");
    assert_eq!(data(5)["result"]["estimate"]["body_count"], 1);
    assert_eq!(data(6)["result"]["revision"], 1);
    assert_eq!(data(6)["result"]["parts"].as_array().unwrap().len(), 1);
    for i in [0, 1, 2, 3, 5] {
        assert!(data(i).get("qa_diagnostics").is_none());
        assert!(data(i).get("telemetry").is_none());
        assert!(data(i)["result"].get("planHash").is_none());
        assert!(records[i].to_string().len() < 4096);
    }
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}
