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
fn compact_startup_loads_one_exact_operation_and_preserves_pending_plans() {
    let dir = Scratch::new();
    assert!(String::from_utf8_lossy(&dir.run(&["mcp", "--help"])).contains("--profile"));
    for args in [
        vec!["mcp", "--profile"],
        vec!["mcp", "--profile", "missing"],
        vec!["mcp", "--profile", "paint", "--profile", "core"],
        vec!["mcp", "--other", "compact"],
        vec!["mcp", "--profile", "compact", ".", "Scene", "too-many"],
    ] {
        assert!(String::from_utf8_lossy(&dir.fail(&args).stderr).contains("usage: forge3d mcp"));
    }
    let requests = [
        json!({"jsonrpc":"2.0","id":1,"method":"initialize"}),
        json!({"jsonrpc":"2.0","id":2,"method":"tools/list"}),
        json!({"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"load_toolset","arguments":{"op":"geo_node_graph"}}}),
        json!({"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"load_toolset","arguments":{"op":"geo_node_graph","include_schema":true}}}),
        json!({"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"load_toolset","arguments":{"profile":"core"}}}),
        json!({"jsonrpc":"2.0","id":6,"method":"tools/list"}),
        json!({"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"load_toolset","arguments":{"profile":"compact"}}}),
        json!({"jsonrpc":"2.0","id":8,"method":"tools/list"}),
    ];
    let input = requests
        .iter()
        .map(|p| format!("{p}\n"))
        .collect::<String>();
    let mut child = dir
        .cli(&["mcp", ".", "Compact client", "--profile", "compact"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    child
        .stdin
        .take()
        .unwrap()
        .write_all(input.as_bytes())
        .unwrap();
    let out = child.wait_with_output().unwrap();
    assert!(out.status.success());
    let packets = String::from_utf8(out.stdout)
        .unwrap()
        .lines()
        .map(|s| serde_json::from_str::<Value>(s).unwrap())
        .collect::<Vec<_>>();
    assert_eq!(packets.len(), 10);
    for index in [5, 8] {
        assert_eq!(packets[index]["method"], "notifications/tools/list_changed");
    }
    let compact = &packets[1]["result"]["tools"];
    assert_eq!(compact.as_array().unwrap().len(), 8);
    assert_eq!(*compact, packets[9]["result"]["tools"]);
    let core = &packets[6]["result"]["tools"];
    assert!(compact.to_string().len() * 4 < core.to_string().len());
    let short = &packets[2]["result"]["structuredContent"]["result"];
    assert_eq!(short["profile"], "compact");
    assert_eq!(short["list_changed"], false);
    assert_eq!(short["read_only"], true);
    assert!(short.get("schema").is_none());
    let full = &packets[3]["result"]["structuredContent"]["result"];
    assert_eq!(
        full["schema"],
        dir.json(&["schema", "--op", "geo_node_graph"])
    );
    assert_eq!(short["example"], full["example"]);
    assert_eq!(short["required"], full["required"]);
    assert!(short.to_string().len() < 2048);
    assert_eq!(
        packets[4]["result"]["structuredContent"]["result"]["previous"],
        "compact"
    );

    let mut rpc = RpcClient::start(&dir);
    let example = rpc.tool("load_toolset", json!({"op":"create_part"}));
    let commands = &example["result"]["example"]["commands"];
    let review = rpc.plan(json!({"commands":commands,"review_only":true,"if_revision":0}));
    assert_eq!(review["ok"], true, "{review}");
    let planned = rpc.plan(json!({"commands":commands,"if_revision":0}));
    let token = planned["result"]["planHash"].clone();
    assert!(token.is_string());
    for (args, code) in [
        (json!({"op":"cretate_part"}), "toolset.operation"),
        (
            json!({"op":"create_part","include_schema":"yes"}),
            "toolset.option",
        ),
        (
            json!({"op":"create_part","profile":"paint"}),
            "toolset.request",
        ),
        (json!({"profile":"missing"}), "toolset.profile"),
        (
            json!({"profile":"paint","include_schema":true}),
            "toolset.request",
        ),
    ] {
        let response = rpc.tool("load_toolset", args);
        assert_eq!(response["diagnostic"]["code"], code, "{response}");
    }
    let lookup = rpc.tool("load_toolset", json!({"op":"physics_sim"}));
    assert_eq!(lookup["result"]["profile"], "core");
    assert!(lookup.get("telemetry").is_none());
    assert_eq!(rpc.plan(json!({"planHash":token}))["ok"], true);
    let status = rpc.tool("inspect_scene", json!({"view":"summary"}));
    assert_eq!(status["result"]["revision"], 1);
    assert_eq!(status["result"]["part_count"], 1);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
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
        let mut definition = shape.clone();
        for field in ["examples", "title", "$schema"] {
            assert!(definition.as_object_mut().unwrap().remove(field).is_some());
        }
        assert_eq!(definition, full["$defs"][op], "{op}");
        assert_eq!(item["description"], shape["description"], "{op}");
        let expected: Vec<_> = shape["required"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|s| *s != "op")
            .collect();
        assert_eq!(item["required"], json!(expected), "{op}");
        if op == "attach_part" {
            assert_eq!(dir.json(&["schema", "--op", "attach_to"]), shape);
        }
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
    ] {
        assert_eq!(estimate[k], value, "{result}");
    }
    let work = estimate["minimum_work_units"].as_u64().unwrap();
    assert!(work >= 315_600 && work <= estimate["work_limit"].as_u64().unwrap());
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
    assert_eq!(
        d["suggested_values"]["/preflight/graph/nodes/1/grid"],
        json!([204, 204])
    );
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

fn problem_graph() -> Value {
    json!({"op":"geo_node_graph","id":"flake","graph":{"nodes":[
        {"type":"primitive","primitive":{"type":"box","size":[1,1,1]}},
        {"type":"scatter","surface":0,"instance":0,"count":1,"min_distance":0.25,
         "slope_deg":[20,40],"curvature_deg":[20,40]}],"output":1}})
}

#[test]
fn diagnostics_locate_nested_fields_and_escape_real_json_pointer_keys() {
    let dir = Scratch::new();
    let write = |recipe: Value| {
        fs::write(dir.0.join("scene.json"), recipe.to_string()).unwrap();
        let out = dir.fail(&["validate", "--diagnostics", "scene.json"]);
        let json: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(json["ok"], false);
        json["diagnostic"].clone()
    };
    let first = json!({"op":"set_environment","environment":{}});
    let check = |cmd: Value, code: &str, suffix: &str| {
        let issue = write(json!({"commands":[first,cmd]}));
        assert_eq!(issue["command"], 2, "{issue}");
        assert_eq!(issue["code"], code, "{issue}");
        assert_eq!(issue["path"], format!("/commands/1{suffix}"), "{issue}");
        issue
    };
    let mut graph = problem_graph();
    graph["graph"]["nodes"][0]["primitive"]["size"] = json!([1.0, "2", 3.0]);
    check(
        graph.clone(),
        "command.type",
        "/graph/nodes/0/primitive/size/1",
    );
    graph["graph"]["nodes"][0]["primitive"]["size"] = json!([1.0, 2.0]);
    check(
        graph.clone(),
        "command.length",
        "/graph/nodes/0/primitive/size",
    );
    graph["graph"]["nodes"][0]["primitive"] = json!({"type":"box","szie":[1.,2.,3.]});
    let typo = check(
        graph,
        "command.unknown_field",
        "/graph/nodes/0/primitive/szie",
    );
    assert!(typo["hint"].as_str().unwrap().contains("size"));
    check(
        json!({"op":"create_part","id":"tube","primitive":{"type":"open_lathe","profile":[[1,0],[1,"bad"]]}}),
        "command.type",
        "/primitive/profile/1/1",
    );
    check(
        json!({"op":"physics_sim","parts":["missing"],"steps":1}),
        "simulation.unknown_part",
        "/parts/0",
    );
    let typo = check(
        json!({"op":"phsyics_sim"}),
        "command.unknown_operation",
        "/op",
    );
    assert!(typo["message"].as_str().unwrap().contains("physics_sim"));
    check(
        json!({"op":"create_part","a/b~c":1}),
        "command.unknown_field",
        "/a~1b~0c",
    );
    check(
        json!({"op":"create_part","id":"broken","primitive":{"type":"box","size":[1,0,1]}}),
        "primitive.invalid",
        "/primitive/size/1",
    );
    let issue = check(
        json!({"op":"zz".repeat(20000)}),
        "command.unknown_operation",
        "/op",
    );
    assert!(issue.to_string().len() < 700);
    fs::write(
        dir.0.join("broken.yaml"),
        "commands:\n  - op: create_part\n    id: a\n    primitive: {type: box, size: [1, 2]}\n",
    )
    .unwrap();
    let out = dir.fail(&["validate", "broken.yaml"]);
    assert!(String::from_utf8(out.stderr)
        .unwrap()
        .contains("/commands/0/primitive/size"));
    assert!(out.stdout.is_empty());
    fs::write(dir.0.join("broken.yaml"), "commands: [oops\n").unwrap();
    let out = dir.fail(&["validate", "--diagnostics", "broken.yaml"]);
    let parsed: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(parsed["diagnostic"]["code"], "input.yaml");
}

#[test]
fn diagnostics_allow_review_and_replay_of_real_scatter_failures() {
    let dir = Scratch::new();
    let mut recipe = json!({"commands":[problem_graph()]});
    let path = dir.0.join("flake.json");
    fs::write(&path, recipe.to_string()).unwrap();
    let response = dir.fail(&["validate", "--diagnostics", "flake.json"]);
    let failed: Value = serde_json::from_slice(&response.stdout).unwrap();
    let d = &failed["diagnostic"];
    assert_eq!(d["code"], "graph.scatter_filters");
    assert_eq!(d["op"], "geo_node_graph");
    assert_eq!(d["command"], 1);
    assert_eq!(d["path"], "/commands/0/graph/nodes/1");
    assert_eq!(d["suggested_values"].as_object().unwrap().len(), 2);
    let mut stale = recipe.clone();
    let last_test = d["suggested_patch"][1]["path"].as_str().unwrap();
    *stale.pointer_mut(last_test).unwrap() = json!([1, 2]);
    let unchanged = stale.clone();
    assert!(!apply_reviewed_patch(&mut stale, d));
    assert_eq!(
        stale, unchanged,
        "a late stale test must not partly edit the request"
    );
    let mut guarded = recipe.clone();
    assert!(apply_reviewed_patch(&mut guarded, d));
    assert_eq!(
        fs::read_to_string(&path).unwrap(),
        recipe.to_string(),
        "no silent repair"
    );
    // Apply to the local test copy after review. Revalidate as a fresh process.
    for (pointer, value) in d["suggested_values"].as_object().unwrap() {
        *recipe.pointer_mut(pointer).unwrap() = value.clone();
    }
    assert_eq!(guarded, recipe);
    fs::write(dir.0.join("fixed.json"), recipe.to_string()).unwrap();
    let valid = dir.json(&["validate", "--diagnostics", "fixed.json"]);
    assert_eq!(valid["telemetry"]["triangle_count"], 12);
    assert_eq!(valid["ok"], true);
    let call = |i: u32, tool: &str, args: Value| json!({"jsonrpc":"2.0","id":i,"method":"tools/call","params":{"name":tool,"arguments":args}});
    let mut bad = problem_graph();
    bad.as_object_mut().unwrap().remove("op");
    let mut fixed = recipe["commands"][0].clone();
    fixed.as_object_mut().unwrap().remove("op");
    let records=dir.rpc(&[
        call(1,"geo_node_graph",bad),
        call(2,"plan_scene_edit",json!({"commands":[{"op":"create_part","id":"draft","primitive":{"type":"box","size":[1,1,1]}},problem_graph()]})),
        call(3,"physics_sim",json!({"steps":1,"parts":["draft"]})),
        call(4,"inspect_scene",json!({})),
        call(5,"geo_node_graph",fixed),
        call(6,"inspect_scene",json!({})),
    ]);
    for (i, prefix) in [(0, ""), (1, "/commands/1")] {
        let failed = &records[i]["result"];
        assert_eq!(failed["isError"], true);
        let issue = &failed["structuredContent"]["diagnostic"];
        assert_eq!(issue["path"], format!("{prefix}/graph/nodes/1"));
        assert_eq!(
            issue["suggested_values"][format!("{prefix}/graph/nodes/1/slope_deg")],
            json!([0, 40])
        );
    }
    assert_eq!(
        records[2]["result"]["structuredContent"]["diagnostic"]["path"],
        "/parts/0"
    );
    assert_eq!(
        records[3]["result"]["structuredContent"]["result"]["revision"],
        0
    );
    assert_eq!(records[4]["result"]["isError"], false);
    assert_eq!(
        records[5]["result"]["structuredContent"]["result"]["revision"],
        1
    );
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 2);
}

#[test]
fn compact_mcp_inspection_preserves_filters_and_refuses_mixed_revisions() {
    let dir = Scratch::new();
    let call = |id: u32, name: &str, arguments: Value| json!({"jsonrpc":"2.0","id":id,"method":"tools/call","params":{"name":name,"arguments":arguments}});
    let part = |i: u32| {
        let mut args = json!({"id":format!("tile_{i}"),"label":"窓".repeat(256),
            "material":{"name":if i.is_multiple_of(2){"ice"}else{"glass"}},
            "primitive":{"type":"box","size":[1,1,1]},
            "transform":{"translation":[2*i,0.5,0]}});
        if i != 0 {
            args["parent"] = json!("tile_0");
        }
        call(if i == 8 { 17 } else { i + 1 }, "create_part", args)
    };
    let inspect = |id: u32, args: Value| call(id, "inspect_scene", args);
    let filter = json!({"view":"parts","limit":2,"id_prefix":"tile_","parent":"tile_0","material":"ice","include_bounds":true});
    let mut queries = (0..8).map(part).collect::<Vec<_>>();
    let mut next = filter.clone();
    next["if_revision"] = 8.into();
    next["offset"] = 6.into();
    queries.extend([
        inspect(9, json!({"view":"summary"})),
        inspect(10, filter.clone()),
        inspect(11, next.clone()),
        inspect(12, json!({"view":"parts","offset":2})),
        inspect(13, json!({"view":"summary","limit":2})),
        inspect(14, json!({"view":"parts","limit":0})),
        inspect(15, json!({"view":"parts","id_prefix":"none"})),
        inspect(16, json!({})),
        part(8),
        inspect(18, next),
        inspect(19, filter),
        inspect(20, json!({"view":"parts","limit":null})),
    ]);
    let records = dir.rpc(&queries);
    let data = |i: usize| &records[i]["result"]["structuredContent"];
    assert_eq!(data(8)["result"]["part_count"], 8);
    assert_eq!(data(8)["result"]["next"]["arguments"]["if_revision"], 8);
    assert_eq!(data(9)["result"]["next"], queries[10]["params"]);
    assert_eq!(data(9)["result"]["parts"][0]["id"], "tile_2");
    assert!(data(9)["result"]["parts"][0]["world_aabb_m"].is_object());
    assert!(data(9)["result"]["parts"][0]["label"]
        .as_str()
        .unwrap()
        .ends_with('…'));
    assert_eq!(data(10)["result"]["parts"][0]["id"], "tile_6");
    assert!(data(10)["result"].get("next").is_none());
    for (i, code) in [
        (11, "inspect.revision_required"),
        (12, "inspect.summary_options"),
        (13, "inspect.limit"),
        (17, "inspect.stale_revision"),
        (19, "inspect.request"),
    ] {
        assert_eq!(records[i]["result"]["isError"], true, "{}", records[i]);
        assert_eq!(data(i)["diagnostic"]["code"], code);
    }
    assert_eq!(data(14)["result"]["parts"], json!([]));
    assert!(data(15)["qa_diagnostics"].is_object());
    assert_eq!(data(15)["result"]["parts"].as_array().unwrap().len(), 8);
    assert_eq!(data(18)["result"]["revision"], 9);
    assert!(records[8].to_string().len() * 4 < records[15].to_string().len());
    for i in [8, 9, 10, 11, 12, 13, 14, 17, 18, 19] {
        assert!(data(i).get("telemetry").is_none() && data(i).get("qa_diagnostics").is_none());
        assert!(data(i).get("state_delta").is_none());
    }
}

#[test]
fn failed_driven_sweep_reports_selection_in_request_order_and_rolls_back() {
    let dir = Scratch::new();
    let block = |id: &str, x: i32| {
        json!({"op":"create_part","id":id,
        "primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[x,2,0]}})
    };
    let drive = |target: &str, delta: i32| {
        json!({"target":target,"channel":{"type":"translation","axis":"x"},
        "curve":{"keys":[{"time_s":0,"value":0,"interpolation":"stepped"},{"time_s":0.1,"value":delta}]}})
    };
    // The scene is in a,b order but callers ask for b,a. A stepped crossing
    // exceeds what either body can correct under kinematic animation.
    let simulation = json!({"op":"physics_sim","steps":1,"parts":["b","a"],
        "config":{"timestep_s":0.1,"substeps":1,"gravity_m_s2":[0,0,0],"contact":{"restitution":1}},
        "bindings":[drive("b",-4),drive("a",4)]});
    let recipe = json!({"commands":[block("a",-2),block("b",2),simulation]});
    fs::write(dir.0.join("sweep.json"), recipe.to_string()).unwrap();
    let output = dir.fail(&["validate", "--diagnostics", "sweep.json"]);
    let failed: Value = serde_json::from_slice(&output.stdout).unwrap();
    let issue = &failed["diagnostic"];
    assert_eq!(issue["code"], "simulation.contact_pair", "{failed}");
    assert_eq!(issue["path"], "/commands/2/parts/0");
    assert_eq!(issue["command"], 3);
    assert_eq!(issue["op"], "physics_sim");
    assert_eq!(
        recipe.pointer(issue["path"].as_str().unwrap()).unwrap(),
        "b"
    );
    let call = |id: u32, name: &str, arguments: Value| json!({"jsonrpc":"2.0","id":id,"method":"tools/call","params":{"name":name,"arguments":arguments}});
    let invoke = |id: u32, mut command: Value| {
        let name = command.as_object_mut().unwrap().remove("op").unwrap();
        call(id, name.as_str().unwrap(), command)
    };
    let scan = |id: u32| {
        call(
            id,
            "inspect_scene",
            json!({"view":"parts","include_bounds":true}),
        )
    };
    let mut detailed = simulation.clone();
    detailed.as_object_mut().unwrap().remove("parts");
    detailed["bodies"] = json!([{"part":"b"},{"part":"a"}]);
    let mut safe = simulation.clone();
    safe["bindings"] = json!([drive("b", 1), drive("a", -1)]);
    let records = dir.rpc(&[
        invoke(1, block("a", -2)),
        invoke(2, block("b", 2)),
        scan(3),
        call(4, "plan_scene_edit", json!({"preflight":simulation})),
        invoke(5, simulation),
        call(6, "plan_scene_edit", json!({"commands":[detailed]})),
        scan(7),
        invoke(8, safe),
        scan(9),
    ]);
    let data = |i: usize| &records[i]["result"]["structuredContent"];
    assert_eq!(
        data(3)["result"]["estimate"]["driven_count"],
        2,
        "{}",
        data(3)
    );
    for (i, pointer) in [(4, "/parts/0"), (5, "/commands/0/bodies/0/part")] {
        assert_eq!(
            data(i)["diagnostic"]["code"],
            "simulation.contact_pair",
            "{}",
            data(i)
        );
        assert_eq!(data(i)["diagnostic"]["path"], pointer);
        assert!(data(i)["diagnostic"]["hint"].is_string());
    }
    assert_eq!(data(2), data(6), "no partial motion or revision changed");
    assert_eq!(data(7)["ok"], true, "{}", data(7));
    assert_eq!(data(8)["result"]["revision"], 3);
    assert_ne!(data(2)["result"]["parts"], data(8)["result"]["parts"]);
}

/// A streamed client can commit a hash returned by an earlier response.
struct RpcClient {
    child: std::process::Child,
    input: Option<std::process::ChildStdin>,
    output: std::io::BufReader<std::process::ChildStdout>,
    id: u64,
    last_image: Option<String>,
}
impl RpcClient {
    fn start(dir: &Scratch) -> Self {
        let mut child = dir
            .cli(&["mcp"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let input = child.stdin.take().unwrap();
        let output = std::io::BufReader::new(child.stdout.take().unwrap());
        Self {
            child,
            input: Some(input),
            output,
            id: 0,
            last_image: None,
        }
    }
    fn tool(&mut self, name: &str, arguments: Value) -> Value {
        use std::io::BufRead;
        self.id += 1;
        let raw = json!({"jsonrpc":"2.0","id":self.id,"method":"tools/call","params":{"name":name,"arguments":arguments}});
        let writer = self.input.as_mut().unwrap();
        writeln!(writer, "{raw}").unwrap();
        writer.flush().unwrap();
        let mut line = String::new();
        assert_ne!(self.output.read_line(&mut line).unwrap(), 0);
        let mut reply: Value = serde_json::from_str(&line).unwrap();
        // load_toolset acknowledges its request and then notifies clients.
        // An unsolicited message is never the next tools/call result.
        if reply.get("id").is_none() {
            assert_eq!(
                reply["method"], "notifications/tools/list_changed",
                "{reply}"
            );
            line.clear();
            assert_ne!(self.output.read_line(&mut line).unwrap(), 0);
            reply = serde_json::from_str(&line).unwrap();
        }
        assert_eq!(reply["id"], self.id);
        let result = &reply["result"];
        let structured = &result["structuredContent"];
        assert_eq!(
            result["isError"],
            !structured["ok"].as_bool().unwrap(),
            "{reply}"
        );
        assert_eq!(
            serde_json::from_str::<Value>(result["content"][0]["text"].as_str().unwrap()).unwrap(),
            *structured
        );
        let blocks = result["content"].as_array().unwrap();
        self.last_image = match blocks.as_slice() {
            [_] => None,
            [_, png] => {
                assert_eq!(png["type"], "image");
                assert_eq!(png["mimeType"], "image/png");
                Some(png["data"].as_str().unwrap().to_string())
            }
            _ => panic!("unexpected MCP content"),
        };
        structured.clone()
    }
    fn plan(&mut self, args: Value) -> Value {
        self.tool("plan_scene_edit", args)
    }
}
impl Drop for RpcClient {
    fn drop(&mut self) {
        self.input.take();
        let _ = self.child.wait();
    }
}

#[test]
fn reviews_compare_candidates_and_keep_pending_hash_even_on_qa_or_revision_failure() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let block = |id: &str, x: i32, y: f64| {
        json!({"op":"create_part","id":id,
        "primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[x,y,0]}})
    };
    let approved = json!([block("chosen", 0, 0.5)]);
    let p = rpc.plan(json!({"commands":approved,"if_revision":0}));
    assert_eq!(p["ok"], true, "{p}");
    let token = p["result"]["planHash"].as_str().unwrap();
    let alt = json!([block("left", -2, 0.5), block("right", 2, 0.5)]);
    let compare = rpc.plan(json!({"commands":alt,"if_revision":0,"review_only":true}));
    let review = &compare["result"];
    assert_eq!(review["phase"], "reviewed", "{compare}");
    assert_eq!(review["candidate"]["part_count"], 2);
    assert_eq!(review["candidate"]["triangle_count"], 24);
    assert_eq!(
        review["candidate"]["world_aabb_m"]["min"],
        json!([-2.5, 0.0, -0.5])
    );
    assert_eq!(review["read_only"], true);
    assert_eq!(review["published"], false);
    assert!(review["critique"].is_object() && review["qa"].is_object());
    assert!(review.get("planHash").is_none());
    let floor: Vec<_> = (0..10)
        .map(|i| block(&format!("foot{i}"), 2 * i, -0.5))
        .collect();
    let invalid = rpc.plan(json!({"commands":floor,"if_revision":0,"review_only":true}));
    let fail = &invalid["diagnostic"];
    assert_eq!(fail["code"], "transaction.floor", "{invalid}");
    assert_eq!(fail["path"], "/commands");
    assert_eq!(fail["qa"]["counts"]["floor_parts"], 10);
    assert_eq!(fail["qa"]["floor_penetration_m_by_part"]["foot0"], 1.0);
    assert_eq!(
        fail["qa"]["floor_penetration_m_by_part"]
            .as_object()
            .unwrap()
            .len(),
        4
    );
    assert_eq!(fail["qa"]["truncated"], true);
    let stale = rpc.plan(json!({"if_revision":9,"commands":[{"op":"set_environment",
        "environment":{"hdri_path":"missing.hdr"}}]}));
    assert_eq!(stale["diagnostic"]["code"], "transaction.stale_revision");
    assert_eq!(stale["diagnostic"]["path"], "/if_revision");
    assert_eq!(stale["revision"], 0);
    for r in [&stale, &invalid, &compare] {
        assert!(
            r.get("state_delta").is_none()
                && r.get("telemetry").is_none()
                && r.get("qa_diagnostics").is_none()
        );
    }
    for extra in [
        json!({"review_only":false}),
        json!({"commands":null}),
        json!({"if_revision":0}),
    ] {
        let mut mixed = extra;
        mixed["planHash"] = token.into();
        assert_eq!(
            rpc.plan(mixed)["diagnostic"]["code"],
            "transaction.exclusive"
        );
    }
    assert_eq!(
        rpc.plan(json!({"commands":approved,"if_revision":null}))["diagnostic"]["code"],
        "transaction.revision"
    );
    assert_eq!(
        rpc.tool("inspect_scene", json!({"view":"summary"}))["result"]["revision"],
        0
    );
    let committed = rpc.plan(json!({"planHash":token}));
    assert_eq!(committed["result"]["published"], true, "{committed}");
    assert_eq!(committed["result"]["revision"], 1);
    let parts = rpc.tool("inspect_scene", json!({"view":"parts"}));
    assert_eq!(parts["result"]["part_count"], 1);
    assert_eq!(parts["result"]["parts"][0]["id"], "chosen");
    assert_eq!(rpc.plan(json!({"planHash":token}))["ok"], false);
    assert_eq!(
        rpc.plan(json!({"commands":alt,"if_revision":0}))["diagnostic"]["code"],
        "transaction.stale_revision"
    );
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn probe_mcp_review_image_matches_committed_scene_without_writing_the_png() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let empty = rpc.tool(
        "inspect_scene",
        json!({"view":"frame","include_image":true}),
    );
    assert_eq!(empty["diagnostic"]["code"], "frame.empty");
    assert!(rpc.last_image.is_none());
    let commands = json!([
        {"op":"create_part","id":"tower","primitive":{"type":"box","size":[1,1,1]},
            "transform":{"translation":[0,0.5,0]},"material":{"name":"slate","base_color":[0.02,0.05,0.2,1]}},
        {"op":"set_camera","camera":{"name":"front","position":[0,0.5,4],"target":[0,0.5,0]}},
        {"op":"set_camera","camera":{"name":"away","position":[0,0.5,4],"target":[0,0.5,8]}}
    ]);
    let preview=rpc.plan(json!({"commands":commands,"frame":"image","camera":"front","aspect_ratio":2,"if_revision":0}));
    assert_eq!(preview["ok"], true, "{preview}");
    let probe = &preview["result"]["frame"];
    assert_eq!(probe["backend"], "cpu");
    assert_eq!(probe["width"], 256);
    assert_eq!(probe["height"], 128);
    assert_eq!(probe["image_content_index"], 1);
    assert_eq!(probe["visible_parts"], 1);
    assert_eq!(probe["largest_visible"][0]["id"], "tower");
    let png = rpc.last_image.take().unwrap();
    assert!(png.starts_with("iVBORw0KGgo") && png.len() < 384 * 1024);
    assert!(!preview.to_string().contains("iVBORw"));
    let metrics =
        rpc.plan(json!({"commands":commands,"frame":"metrics","review_only":true,"camera":"away"}));
    assert_eq!(
        metrics["result"]["frame"]["flags"],
        json!(["no_visible_geometry"]),
        "{metrics}"
    );
    assert!(rpc.last_image.is_none());
    assert!(metrics["result"].get("planHash").is_none());
    assert_eq!(
        rpc.plan(
            json!({"commands":commands,"frame":"image","review_only":true,"camera":"missing"})
        )["diagnostic"]["code"],
        "frame.camera"
    );
    assert!(rpc.last_image.is_none());
    let info = rpc.tool("inspect_scene", json!({"view":"summary"}));
    assert_eq!(info["result"]["part_count"], 0);
    let commit = rpc.plan(json!({"planHash":preview["result"]["planHash"]}));
    assert_eq!(commit["result"]["published"], true, "{commit}");
    let revision = commit["result"]["revision"].as_u64().unwrap();
    assert!(rpc.last_image.is_none());
    let observed = rpc.tool(
        "inspect_scene",
        json!({"view":"frame","include_image":true,"aspect_ratio":2,
        "camera":"front","if_revision":revision}),
    );
    assert_eq!(&observed["result"]["frame"], probe);
    assert_eq!(rpc.last_image.take().unwrap(), png);
    assert!(observed.to_string().len() < 2048);
    for (args, code) in [
        (
            json!({"view":"frame","include_image":true,"if_revision":0}),
            "inspect.stale_revision",
        ),
        (
            json!({"view":"frame","include_bounds":false}),
            "inspect.frame_options",
        ),
        (json!({"view":"frame","limit":3}), "inspect.frame_options"),
        (
            json!({"view":"summary","include_image":true}),
            "inspect.frame_options",
        ),
        (json!({"view":"frame","aspect_ratio":0.01}), "frame.aspect"),
        (json!({"view":"frame","camera":"unknown"}), "frame.camera"),
    ] {
        let rejected = rpc.tool("inspect_scene", args);
        assert_eq!(rejected["diagnostic"]["code"], code, "{rejected}");
        assert!(rpc.last_image.is_none());
    }
    let report = rpc.tool(
        "inspect_scene",
        json!({"view":"frame","camera":"front","aspect_ratio":2}),
    );
    assert_eq!(
        report["result"]["frame"]["geometry_pixels"],
        probe["geometry_pixels"]
    );
    assert!(report["result"]["frame"]
        .get("image_content_index")
        .is_none());
    assert!(rpc.last_image.is_none());
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn exposure_action_replays_metered_hdr_luma_and_cannot_publish_or_cancel_a_plan() {
    let dir = Scratch::new();
    let path = dir.0.join("inside.hdr");
    let mut hdr = b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 1 +X 1\n".to_vec();
    hdr.extend_from_slice(&[128, 128, 128, 129]);
    fs::write(&path, &hdr).unwrap();
    let mut rpc = RpcClient::start(&dir);
    let wall = json!({"id":"panel","primitive":{"type":"box","size":[1,1,1]},
        "transform":{"translation":[0,0.5,0]}});
    let camera = json!({"camera":{"name":"front","position":[0,0.5,3],"target":[0,0.5,0],
        "fov_deg":40,"aperture":0.05,"focal_distance":1.8}});
    let environment = json!({"hdri_path":"inside.hdr","exposure":-8,"fog_density":0.015625,"fog_base_height":1.25});
    for (name, args) in [
        ("create_part", wall),
        ("set_camera", camera),
        ("set_environment", json!({"environment":environment})),
    ] {
        let accepted = rpc.tool(name, args);
        assert_eq!(accepted["ok"], true, "{accepted}");
    }
    let pending=rpc.plan(json!({"commands":[{"op":"transform_part","id":"panel","transform":{"translation":[0.125,0.5,0]}}]}));
    let token = json!({"planHash":pending["result"]["planHash"]});
    let before = rpc.tool("inspect_scene", json!({"view":"summary"}));
    let revision = before["result"]["revision"].clone();
    let args = json!({"focus":"exposure","part":"panel","camera":"front","aspect_ratio":1.6});
    let measured = rpc.tool("propose_next_action", args.clone());
    assert_eq!(measured["ok"], true, "{measured}");
    assert!(!measured.to_string().contains(dir.0.to_str().unwrap()));
    assert!(measured.to_string().len() < 2304);
    assert!(rpc.last_image.is_none() && measured.get("telemetry").is_none());
    let recommendation = &measured["result"];
    let study = &recommendation["exposure"];
    assert_eq!(study["state"], "review", "{study}");
    assert_eq!(study["scope"], "part");
    assert_eq!(study["tested"], 7);
    assert_eq!(study["revision"], revision);
    assert_eq!(recommendation["tool"], "plan_scene_edit");
    let review = &recommendation["arguments"];
    assert_eq!(review["if_revision"], revision);
    assert_eq!(review["review_only"], true);
    assert_eq!(review["focus_part"], "panel");
    let replacement = &review["commands"][0];
    assert_eq!(replacement["op"], "set_environment");
    assert_eq!(replacement["environment"]["hdri_path"], "inside.hdr");
    for key in ["fog_density", "fog_base_height"] {
        assert_eq!(replacement["environment"][key], environment[key]);
    }
    assert_eq!(
        replacement["environment"]["exposure"],
        study["selected"]["exposure"]
    );
    let mut with_image = args.clone();
    with_image["include_image"] = true.into();
    let rendered = rpc.tool("propose_next_action", with_image);
    assert_eq!(rendered["result"]["arguments"], *review);
    let proof = &rendered["result"]["exposure"];
    assert_eq!(proof["qa_checked"], false);
    assert_eq!(proof["image_content_index"], 1);
    assert_eq!(proof["image_exposure"], study["selected"]["exposure"]);
    let selected = rpc.last_image.take().unwrap();
    let preview = rpc.plan(review.clone());
    assert_eq!(preview["ok"], true, "{preview}");
    assert!(preview["result"].get("planHash").is_none());
    assert_eq!(rpc.last_image.as_ref(), Some(&selected));
    assert_eq!(
        preview["result"]["frame"]["focus_luma8"],
        study["selected"]["luma8"]
    );
    let original = rpc.tool(
        "inspect_scene",
        json!({"view":"frame","camera":"front","focus_part":"panel","aspect_ratio":1.6}),
    );
    assert_eq!(
        original["result"]["frame"]["focus_luma8"],
        study["baseline"]["luma8"]
    );
    for (request, field) in [
        (json!({"focus":"exposure","part":"missing"}), "/part"),
        (
            json!({"focus":"exposure","include_image":"true"}),
            "/include_image",
        ),
        (
            json!({"focus":"visibility","include_image":true,"part":"panel"}),
            "/include_image",
        ),
        (json!({"focus":"exposure","min_wall_m":0.01}), "/min_wall_m"),
        (json!({"focus":"exposure","camera":"unknown"}), "/camera"),
        (
            json!({"focus":"exposure","aspect_ratio":0.01}),
            "/aspect_ratio",
        ),
    ] {
        let error = rpc.tool("propose_next_action", request);
        assert_eq!(error["diagnostic"]["path"], field, "{error}");
    }
    fs::rename(&path, dir.0.join("hold.hdr")).unwrap();
    let denied = rpc.tool("propose_next_action", args);
    assert_eq!(denied["diagnostic"]["code"], "frame.asset");
    assert!(!denied.to_string().contains(dir.0.to_str().unwrap()));
    fs::rename(dir.0.join("hold.hdr"), &path).unwrap();
    assert_eq!(rpc.tool("inspect_scene", json!({"view":"summary"})), before);
    assert_eq!(rpc.plan(token)["ok"], true);
    assert_eq!(
        rpc.plan(review.clone())["diagnostic"]["code"],
        "transaction.stale_revision"
    );
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1);
    assert_eq!(fs::read(path).unwrap(), hdr);
}

#[test]
fn visibility_action_selects_a_real_camera_and_replays_exactly_without_publishing() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let mut commands = vec![
        json!({"op":"create_part","id":"plaque","primitive":{"type":"box","size":[1,1,0.2]},"transform":{"translation":[0,0.5,0]}}),
        json!({"op":"create_part","id":"sign","primitive":{"type":"box","size":[1,1,0.2]},"transform":{"translation":[0,0.5,1]}}),
        json!({"op":"set_camera","camera":{"name":"front","position":[0,0.5,4],"target":[0,0.5,0]}}),
    ];
    for command in &mut commands {
        let op = command.as_object_mut().unwrap().remove("op").unwrap();
        let row = rpc.tool(op.as_str().unwrap(), command.clone());
        assert_eq!(row["ok"], true, "{row}");
    }
    let ask = json!({"focus":"visibility","part":"plaque","camera":"front","aspect_ratio":1.6});
    let only = rpc.tool("propose_next_action", ask.clone());
    assert_eq!(
        only["result"]["visibility"]["selected"]["state"], "occluded",
        "{only}"
    );
    assert_eq!(
        only["result"]["visibility"]["selected"]["first_blocker"]["id"],
        "sign"
    );
    assert_eq!(only["result"]["tool"], "inspect_scene");
    assert!(rpc.last_image.is_none());
    for name in ["back", "same"] {
        let result = rpc.tool(
            "set_camera",
            json!({"camera":{"name":name,"position":[0,0.5,-4],"target":[0,0.5,0]}}),
        );
        assert_eq!(result["ok"], true);
    }
    let plan =
        rpc.plan(json!({"commands":[{"op":"set_environment","environment":{"exposure":0.15}}]}));
    let proposal = rpc.tool("propose_next_action", ask.clone());
    assert_eq!(proposal["ok"], true, "{proposal}");
    assert!(rpc.last_image.is_none() && proposal.get("telemetry").is_none());
    assert!(proposal.to_string().len() < 2048);
    let result = &proposal["result"];
    let summary = &result["visibility"];
    assert_eq!(summary["tested_views"], 3);
    assert_eq!(summary["omitted_views"], 0);
    assert_eq!(summary["baseline"]["visible_pixels"], 0);
    assert_eq!(summary["selected"]["camera"], "back");
    let advised = &result["arguments"];
    assert_eq!(advised["focus_part"], "plaque");
    assert_eq!(advised["camera"], "back");
    assert_eq!(advised["if_revision"], 5);
    assert_eq!(advised["if_revision"], summary["revision"]);
    let replay = rpc.tool(result["tool"].as_str().unwrap(), advised.clone());
    assert_eq!(
        replay["result"]["frame"]["focus"]["visible_pixels"],
        summary["selected"]["visible_pixels"]
    );
    assert_eq!(replay["result"]["frame"]["focus"]["state"], "visible");
    assert!(rpc.last_image.take().unwrap().starts_with("iVBORw"));
    let tie = rpc.tool(
        "propose_next_action",
        json!({"focus":"visibility","part":"plaque","camera":"same"}),
    );
    assert_eq!(tie["result"]["arguments"]["camera"], "same");
    for (arg, path) in [
        (json!({"focus":"visibility"}), "/part"),
        (
            json!({"focus":"visibility","part":"plaque","min_wall_m":0.01}),
            "/min_wall_m",
        ),
        (
            json!({"focus":"visibility","part":"plaque","camera":"side"}),
            "/camera",
        ),
        (json!({"focus":"visibility","part":"plaqu"}), "/part"),
    ] {
        let issue = rpc.tool("propose_next_action", arg);
        assert_eq!(issue["diagnostic"]["path"], path, "{issue}");
        assert!(!issue.to_string().contains("telemetry"));
    }
    let publish = rpc.plan(json!({"planHash":plan["result"]["planHash"]}));
    assert_eq!(publish["result"]["published"], true, "{publish}");
    let stale = rpc.tool("inspect_scene", advised.clone());
    assert_eq!(stale["diagnostic"]["code"], "inspect.stale_revision");
    assert!(rpc.last_image.is_none());
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn focused_review_names_front_depth_blockers_and_does_not_change_published_state() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let commands = json!([
        {"op":"create_part","id":"plaque","primitive":{"type":"box","size":[1,1,0.2]},"transform":{"translation":[0,0.5,0]}},
        {"op":"create_part","id":"screen","primitive":{"type":"box","size":[1,1,0.2]},"transform":{"translation":[0,0.5,1]}},
        {"op":"set_camera","camera":{"name":"front","position":[0,0.5,4],"target":[0,0.5,0]}}
    ]);
    let approved = rpc
        .plan(json!({"commands":commands,"frame":"image","focus_part":"plaque","camera":"front"}));
    assert_eq!(approved["ok"], true, "{approved}");
    let first = &approved["result"]["frame"];
    let focus = &first["focus"];
    assert_eq!(focus["state"], "occluded", "{focus}");
    assert_eq!(focus["visible_pixels"], 0);
    assert_eq!(focus["blockers"][0]["id"], "screen");
    assert_eq!(focus["projected_pixels"], focus["blockers"][0]["pixels"]);
    let png = rpc.last_image.take().unwrap();
    for arg in [
        json!({"commands":commands,"focus_part":"plaque","review_only":true}),
        json!({"commands":commands,"frame":"image","focus_part":null,"review_only":true}),
        json!({"commands":commands,"frame":"image","focus_part":"  ","review_only":true}),
        json!({"commands":commands,"frame":"metrics","focus_part":"é".repeat(65),"review_only":true}),
        json!({"commands":commands,"frame":"metrics","focus_part":"plaqu","review_only":true}),
    ] {
        let rejected = rpc.plan(arg);
        assert_eq!(
            rejected["diagnostic"]["code"], "frame.focus_part",
            "{rejected}"
        );
        assert_eq!(rejected["diagnostic"]["path"], "/focus_part");
        assert!(rpc.last_image.is_none());
    }
    let mut alternative = commands.clone();
    alternative[1]["transform"]["translation"][0] = json!(1.5);
    let reviewed = rpc.plan(
        json!({"commands":alternative,"frame":"metrics","focus_part":"plaque","review_only":true}),
    );
    assert_eq!(
        reviewed["result"]["frame"]["focus"]["state"], "visible",
        "{reviewed}"
    );
    assert!(rpc.last_image.is_none() && reviewed["result"].get("planHash").is_none());
    let committed = rpc.plan(json!({"planHash":approved["result"]["planHash"]}));
    assert_eq!(committed["result"]["published"], true, "{committed}");
    // A published batch advances one revision per replayed command.
    let revision = committed["result"]["revision"].as_u64().unwrap();
    assert_eq!(revision, 3);
    let actual=rpc.tool("inspect_scene",json!({"view":"frame","include_image":true,"focus_part":"plaque","camera":"front","if_revision":revision}));
    assert_eq!(actual["ok"], true, "{actual}");
    assert_eq!(&actual["result"]["frame"], first);
    assert_eq!(rpc.last_image.take().unwrap(), png);
    assert!(actual.to_string().len() < 3072);
    let typo = rpc.tool(
        "inspect_scene",
        json!({"view":"frame","focus_part":"screne","include_image":true}),
    );
    assert_eq!(typo["diagnostic"]["path"], "/focus_part", "{typo}");
    assert!(typo["diagnostic"]["hint"]
        .as_str()
        .unwrap()
        .contains("screen"));
    assert!(rpc.last_image.is_none());
    let invalid = rpc.tool(
        "inspect_scene",
        json!({"view":"parts","focus_part":"screen"}),
    );
    assert_eq!(invalid["diagnostic"]["code"], "inspect.frame_options");
    let observed = rpc.tool(
        "inspect_scene",
        json!({"view":"frame","focus_part":"screen"}),
    );
    assert_eq!(
        observed["result"]["frame"]["focus"]["visible_fraction_in_frame"],
        1.0
    );
    assert_eq!(observed["result"]["revision"], revision);
    assert!(rpc.last_image.is_none());
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 0);
}

#[test]
fn crossing_bezier_handles_return_replayable_null_repairs_in_every_call_shape() {
    let dir = Scratch::new();
    let part = json!({"op":"create_part","id":"cargo","primitive":{"type":"box","size":[1,1,1]},
        "transform":{"translation":[0,1,0]}});
    let motion = json!({"op":"physics_sim","parts":["cargo"],"steps":30,"bindings":[{
        "target":"cargo","channel":{"type":"translation","axis":"x"},
        "curve":{"keys":[
            {"time_s":0,"value":0,"interpolation":"bezier","out_handle":[0.95,0]},
            {"time_s":1,"value":1,"in_handle":[0.05,1]}
        ]}
    }]});
    let mut recipe = json!({"commands":[part,motion]});
    fs::write(dir.0.join("crossing.json"), recipe.to_string()).unwrap();
    let error = dir.fail(&["validate", "--diagnostics", "crossing.json"]);
    let document: Value = serde_json::from_slice(&error.stdout).unwrap();
    let check = |diagnostic: &Value, prefix: &str| {
        let head = format!("{prefix}/bindings/0/curve/keys");
        assert_eq!(
            diagnostic["code"], "simulation.invalid_curve",
            "{diagnostic}"
        );
        assert_eq!(diagnostic["path"], format!("{head}/0/out_handle/0"));
        let patches = diagnostic["suggested_values"].as_object().unwrap();
        let patch = diagnostic["suggested_patch"].as_array().unwrap();
        assert_eq!(patch.len(), 4);
        assert_eq!(
            patch[0],
            json!({"op":"test","path":format!("{head}/0/out_handle"),"value":[0.95,0]})
        );
        assert_eq!(
            patch[1],
            json!({"op":"test","path":format!("{head}/1/in_handle"),"value":[0.05,1]})
        );
        assert!(patch[2..]
            .iter()
            .all(|op| op["op"] == "replace" && op.get("value") == Some(&Value::Null)));
        assert_eq!(patches.len(), 2);
        assert_eq!(
            patches.get(&format!("{head}/0/out_handle")),
            Some(&Value::Null)
        );
        assert_eq!(
            patches.get(&format!("{head}/1/in_handle")),
            Some(&Value::Null)
        );
    };
    check(&document["diagnostic"], "/commands/1");
    assert_eq!(document["diagnostic"]["command"], 2);
    let mut rpc = RpcClient::start(&dir);
    let mut args = part.clone();
    args.as_object_mut().unwrap().remove("op");
    assert_eq!(rpc.tool("create_part", args)["ok"], true);
    let estimate = rpc.plan(json!({"preflight":motion}));
    check(&estimate["diagnostic"], "/preflight");
    let preview = rpc.plan(json!({"commands":[motion],"review_only":true}));
    check(&preview["diagnostic"], "/commands/0");
    let mut direct = motion.clone();
    direct.as_object_mut().unwrap().remove("op");
    check(&rpc.tool("physics_sim", direct)["diagnostic"], "");
    assert_eq!(
        rpc.tool("inspect_scene", json!({"view":"summary"}))["result"]["revision"],
        1
    );
    for (pointer, value) in document["diagnostic"]["suggested_values"]
        .as_object()
        .unwrap()
    {
        *recipe.pointer_mut(pointer).unwrap() = value.clone();
    }
    fs::write(dir.0.join("repaired.json"), recipe.to_string()).unwrap();
    assert_eq!(
        dir.json(&["validate", "--diagnostics", "repaired.json"])["ok"],
        true
    );
    let repaired = recipe["commands"][1].clone();
    let ready = rpc.plan(json!({"preflight":repaired}));
    assert_eq!(ready["result"]["estimate"]["driven_count"], 1, "{ready}");
    let plan = rpc.plan(json!({"commands":[repaired],"if_revision":1}));
    assert_eq!(plan["ok"], true, "{plan}");
    let committed = rpc.plan(json!({"planHash":plan["result"]["planHash"]}));
    assert_eq!(committed["result"]["revision"], 2, "{committed}");
    let page = rpc.tool(
        "inspect_scene",
        json!({"view":"parts","include_bounds":true}),
    );
    let min_x = page["result"]["parts"][0]["world_aabb_m"]["min"][0]
        .as_f64()
        .unwrap();
    assert!(
        min_x.abs() < 1e-5,
        "expected +0.5 m at t=0.5, got min x {min_x}"
    );
}

#[test]
fn declarative_failures_share_precise_fields_without_publishing_bad_edits() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let wall = json!({"op":"create_part","id":"wall","primitive":{"type":"box","size":[1,1,1]},
        "material":{"name":"clay"},"transform":{"translation":[0,0.5,0]}});
    let key = json!({"op":"add_light","light":{"name":"key"}});
    let lens = json!({"op":"set_camera","camera":{"name":"front","fov_deg":40}});
    for command in [&wall, &key, &lens] {
        let reply = rpc.tool(command["op"].as_str().unwrap(), command.clone());
        assert_eq!(reply["ok"], true, "{reply}");
    }
    let graph = dir.json(&["schema", "--op", "assign_shader_graph"])["examples"][0]["binding"]
        ["graph"]
        .clone();
    assert!(graph.is_object());
    let before = rpc.tool("inspect_scene", json!({}));
    let cases = [
        (
            json!({"op":"set_environment","environment":{"sky_color":[0,1,-0.5]}}),
            "environment.invalid",
            "/environment/sky_color/2",
        ),
        (
            json!({"op":"set_environment","environment":{"fog_height_falloff":-3}}),
            "environment.invalid",
            "/environment/fog_height_falloff",
        ),
        (
            json!({"op":"set_environment","environment":{"exposure":-40}}),
            "environment.invalid",
            "/environment/exposure",
        ),
        (key.clone(), "light.duplicate", "/light/name"),
        (
            json!({"op":"add_light","light":{"kind":"spot","direction":[0,0,0]}}),
            "light.invalid",
            "/light/direction",
        ),
        (
            json!({"op":"add_light","light":{"kind":"spot","inner_cone_deg":12,"outer_cone_deg":9}}),
            "light.invalid",
            "/light/outer_cone_deg",
        ),
        (
            json!({"op":"add_light","light":{"intensity":-1}}),
            "light.invalid",
            "/light/intensity",
        ),
        (
            json!({"op":"set_camera","camera":{"name":"front","fov_deg":180}}),
            "camera.invalid",
            "/camera/fov_deg",
        ),
        (
            json!({"op":"set_camera","camera":{"position":[0,0,0]}}),
            "camera.invalid",
            "/camera/target",
        ),
        (
            json!({"op":"set_camera","camera":{"focal_distance":0}}),
            "camera.invalid",
            "/camera/focal_distance",
        ),
        (
            json!({"op":"apply_decal","decal":{"target":"wall"}}),
            "decal.invalid",
            "/decal/pattern",
        ),
        (
            json!({"op":"apply_decal","decal":{"target":"wall","pattern":"rings","size":[1,1.2]}}),
            "decal.invalid",
            "/decal/size/1",
        ),
        (
            json!({"op":"apply_decal","decal":{"target":"wall","pattern":"stencil","stencil":[".#","#"]}}),
            "decal.invalid",
            "/decal/stencil/1",
        ),
        (
            json!({"op":"apply_decal","decal":{"target":"wll","pattern":"snowflakes"}}),
            "scene.unknown_target",
            "/decal/target",
        ),
        (
            json!({"op":"assign_shader_graph","binding":{"material":"clay","part":"wall","graph":graph}}),
            "binding.target",
            "/binding",
        ),
        (
            json!({"op":"assign_shader_graph","binding":{"material":"clya","graph":graph}}),
            "scene.unknown_target",
            "/binding/material",
        ),
        (
            json!({"op":"transform_part","id":"wall","transform":{"rotation":[0,0,0,1],"rotation_deg":[0,90,0]}}),
            "transform.rotation_conflict",
            "/transform/rotation_deg",
        ),
        (
            json!({"op":"geo_node_graph","id":"snow","graph":{"output":1,"nodes":[
            {"type":"primitive","primitive":{"type":"box","size":[1,1,1]}},
            {"type":"transform","input":0,"transform":{"rotation":[0,0,0,0]}}]}}),
            "transform.zero_quaternion",
            "/graph/nodes/1/transform/rotation",
        ),
    ];
    for (cmd, code, path) in cases {
        let check = |reply: &Value, prefix: &str| {
            let issue = &reply["diagnostic"];
            assert_eq!(issue["code"], code, "{reply}");
            assert_eq!(issue["path"], format!("{prefix}{path}"), "{reply}");
            let hint = issue["hint"].as_str().unwrap();
            assert!(!hint.is_empty() && hint.len() < 300);
            if code == "scene.unknown_target" {
                assert!(
                    hint.contains(if path.ends_with("material") {
                        "clay"
                    } else {
                        "wall"
                    }),
                    "{hint}"
                );
            }
        };
        let mut args = cmd.clone();
        let op = args.as_object_mut().unwrap().remove("op").unwrap();
        check(&rpc.tool(op.as_str().unwrap(), args), "");
        check(
            &rpc.plan(json!({"commands":[cmd],"if_revision":3,"review_only":true})),
            "/commands/0",
        );
        let doc = json!({"commands":[wall,key,lens,cmd]});
        fs::write(dir.0.join("candidate.json"), doc.to_string()).unwrap();
        let out = dir.fail(&["validate", "--diagnostics", "candidate.json"]);
        check(&serde_json::from_slice(&out.stdout).unwrap(), "/commands/3");
    }
    assert_eq!(
        rpc.tool("inspect_scene", json!({}))["result"],
        before["result"]
    );
    let update = rpc.tool(
        "set_camera",
        json!({"camera":{"name":"front","fov_deg":55}}),
    );
    assert_eq!(update["ok"], true);
    let scene = rpc.tool("inspect_scene", json!({}));
    assert_eq!(scene["result"]["revision"], 4);
    assert_eq!(scene["result"]["cameras"].as_array().unwrap().len(), 1);
    assert_eq!(scene["result"]["cameras"][0]["fov_deg"], 55.);
}

#[test]
fn primitive_forecasts_and_execution_return_the_same_repairable_errors() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let probe = |primitive: Value| json!({"op":"create_part","id":"parcel","primitive":primitive,"transform":{"translation":[0,0.5,0]}});
    let simple = probe(json!({"type":"box","size":[1,1,1]}));
    let original = rpc.plan(json!({"commands":[simple]}));
    let token = original["result"]["planHash"].as_str().unwrap();
    let forecast = rpc.plan(json!({"preflight":simple}));
    assert_eq!(
        forecast["result"]["transaction_triangles"],
        json!({"before":0,"after":{"min":12,"max":12},"limit":350000,"status":"within_limit"})
    );
    let mesh = &forecast["result"]["estimate"]["output"];
    assert_eq!(forecast["result"]["revision"], 0);
    assert_eq!(forecast["result"]["read_only"], true);
    assert_eq!(mesh["triangles"], json!({"min":12,"max":12}));
    let graph = json!({"op":"geo_node_graph","id":"copy","graph":{"nodes":[{"type":"primitive","primitive":simple["primitive"]}],"output":0}});
    assert_eq!(
        rpc.plan(json!({"preflight":graph}))["result"]["estimate"]["output"],
        *mesh
    );
    fs::write(
        dir.0.join("box.yaml"),
        dir.run(&["schema", "--op", "create_part", "--format", "yaml-example"]),
    )
    .unwrap();
    assert_eq!(
        dir.json(&["validate", "--preflight", "box.yaml"])["result"]["estimate"]["output"],
        *mesh
    );
    let sphere = probe(json!({"type":"uv_sphere","radius":1,"segments":1024,"rings":1024}));
    let invalid =
        probe(json!({"type":"sweep","profile":[[0,0],[2,2],[2,0],[0,2]],"path":[[0,0,0],[0,2,0]]}));
    let with = |key: &str, value: Value| {
        let mut cmd = simple.clone();
        cmd[key] = value;
        cmd
    };
    for (bad, code, tail) in [
        (
            sphere.clone(),
            "primitive.profile_limit",
            "/primitive/rings",
        ),
        (
            invalid,
            "primitive.profile_intersection",
            "/primitive/profile/3",
        ),
        (
            probe(json!({"type":"torus","major_radius":1,"minor_radius":-0.2})),
            "primitive.invalid",
            "/primitive/minor_radius",
        ),
        (
            with("transform", json!({"scale":[1,0,1]})),
            "part.transform",
            "/transform/scale/1",
        ),
        (
            with("material", json!({"base_color":[0,0,2,1]})),
            "part.material",
            "/material/base_color/2",
        ),
        (
            with("material", json!({"emissive":[2,1,-0.1]})),
            "part.material",
            "/material/emissive/2",
        ),
        (
            with("material", json!("warm_brsaS")),
            "part.material",
            "/material",
        ),
        (
            with("material", json!({"metalic":1.0})),
            "command.unknown_field",
            "/material/metalic",
        ),
        (with("parent", json!("bad")), "part.parent", "/parent"),
    ] {
        let check = |reply: &Value, prefix: &str| {
            let key = format!("{prefix}{tail}");
            let issue = &reply["diagnostic"];
            assert_eq!(issue["code"], code, "{reply}");
            assert_eq!(issue["path"], key, "{reply}");
            if tail == "/material/metalic" {
                assert!(issue["hint"].as_str().unwrap().contains("metallic"))
            }
            if tail == "/material" {
                assert!(issue["hint"].as_str().unwrap().contains("warm_brass"))
            }
            if tail == "/primitive/rings" {
                assert_eq!(issue["suggested_values"][&key], 487, "{reply}");
            }
        };
        check(&rpc.plan(json!({"preflight":bad})), "/preflight");
        check(
            &rpc.plan(json!({"commands":[bad],"review_only":true})),
            "/commands/0",
        );
        let mut args = bad.clone();
        args.as_object_mut().unwrap().remove("op");
        check(&rpc.tool("create_part", args), "");
        fs::write(
            dir.0.join("case.json"),
            json!({"commands":[bad]}).to_string(),
        )
        .unwrap();
        for flag in ["--preflight", "--diagnostics"] {
            let failed = dir.fail(&["validate", flag, "case.json"]);
            check(
                &serde_json::from_slice(&failed.stdout).unwrap(),
                "/commands/0",
            );
        }
    }
    // A local suggestion is not an acceptance: replay explicitly on a copy.
    let mut request = json!({"preflight":sphere});
    let old = request.clone();
    let reply = rpc.plan(request.clone());
    let issue = &reply["diagnostic"];
    let key = issue["path"].as_str().unwrap();
    *request.pointer_mut(key).unwrap() = issue["suggested_values"][key].clone();
    let repaired = rpc.plan(request);
    assert_eq!(
        repaired["result"]["estimate"]["output"]["triangles"]["max"],
        995_328
    );
    assert_eq!(
        repaired["result"]["transaction_triangles"]["status"],
        "over_limit"
    );
    assert_eq!(old["preflight"]["primitive"]["rings"], 1024);
    let reversal = probe(
        json!({"type":"sweep","profile":[[0,0],[1,0],[0,1]],"path":[[0,0,0],[0,1,0],[0,0,0]]}),
    );
    assert_eq!(rpc.plan(json!({"preflight":reversal}))["ok"], true);
    let failed = rpc.plan(json!({"commands":[reversal],"review_only":true}));
    assert_eq!(failed["diagnostic"]["code"], "primitive.sweep");
    assert_eq!(failed["diagnostic"]["path"], "/commands/0/primitive/path");
    assert_eq!(
        rpc.tool("inspect_scene", json!({"view":"summary"}))["result"]["part_count"],
        0
    );
    assert_eq!(rpc.plan(json!({"planHash":token}))["ok"], true);
    let copy = rpc.plan(json!({"preflight":graph}));
    assert_eq!(copy["result"]["transaction_triangles"]["after"]["max"], 24);
    assert_eq!(
        rpc.plan(json!({"preflight":simple}))["diagnostic"]["code"],
        "part.duplicate"
    );
}

#[test]
fn shader_socket_suggestions_are_scoped_to_the_draft_and_replay_explicitly() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let part = json!({"op":"create_part","id":"wall","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}});
    assert_eq!(rpc.tool("create_part", part.clone())["ok"], true);
    let graph = dir.json(&["schema", "--op", "assign_shader_graph"])["examples"][0]["binding"]
        ["graph"]
        .clone();
    let good = json!({"op":"assign_shader_graph","binding":{"part":"wall","graph":graph}});
    for (loc, bad, code, repair) in [
        ("/nodes/2/base_color/node", 0, "shader.socket_type", Some(1)),
        (
            "/nodes/1/factor/node",
            1,
            "shader.forward_reference",
            Some(0),
        ),
        ("/nodes/1/factor/node", 55, "shader.missing_node", Some(0)),
        ("/surface", 0, "shader.socket_type", Some(2)),
        ("/nodes/1/stops/1/at", 0, "shader.ramp_order", None),
        ("/nodes/1/stops/1/linear_rgb/2", 2, "shader.parameter", None),
    ] {
        let mut candidate = good.clone();
        let at = format!("/binding/graph{loc}");
        *candidate.pointer_mut(&at).unwrap() = bad.into();
        let check = |packet: &Value, prefix: &str| {
            let issue = &packet["diagnostic"];
            let path = format!("{prefix}{at}");
            assert_eq!(issue["path"], path, "{packet}");
            assert_eq!(issue["code"], code, "{packet}");
            if let Some(index) = repair {
                assert_eq!(issue["suggested_values"][&path], index, "{packet}");
            } else {
                assert!(issue.get("suggested_values").is_none());
            }
        };
        let request = json!({"commands":[candidate],"if_revision":1,"review_only":true});
        let failed = rpc.plan(request.clone());
        check(&failed, "/commands/0");
        check(
            &rpc.tool(
                "assign_shader_graph",
                json!({"binding":candidate["binding"]}),
            ),
            "",
        );
        fs::write(
            dir.0.join("graph.json"),
            json!({"commands":[part,candidate]}).to_string(),
        )
        .unwrap();
        let out = dir.fail(&["validate", "--diagnostics", "graph.json"]);
        check(&serde_json::from_slice(&out.stdout).unwrap(), "/commands/1");
        if repair.is_some() {
            let mut reviewed = request.clone();
            let issue = &failed["diagnostic"];
            let key = issue["path"].as_str().unwrap();
            *reviewed.pointer_mut(key).unwrap() = issue["suggested_values"][key].clone();
            assert_eq!(reviewed["commands"][0], good);
            let repaired = rpc.plan(reviewed);
            assert_eq!(repaired["ok"], true, "{repaired}");
        }
    }
    let scene = rpc.tool("inspect_scene", json!({}));
    assert_eq!(scene["result"]["revision"], 1);
    assert_eq!(scene["result"]["shader_bindings"], json!([]));
}

#[test]
fn plan_hash_tracks_image_bytes_and_existing_scene_assets_not_just_paths() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let file = dir.0.join("poster.png");
    let paint = |rgba: [u8; 4]| {
        forge_io::write_baked_png(&file, 1, 1, &rgba, true).unwrap();
        fs::metadata(&file).unwrap().len()
    };
    let red = [255, 16, 24, 255];
    let blue = [24, 16, 255, 255];
    let size = paint(red);
    let request = json!({"commands":[
        {"op":"create_part","id":"wall","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}},
        {"op":"apply_decal","decal":{"target":"wall","image":"poster.png"}},
        {"op":"set_environment","environment":{"hdri_path":"poster.png"}}
    ],"frame":"image","if_revision":0});
    let token = |reply: &Value| {
        assert_eq!(reply["ok"], true, "{reply}");
        assert_eq!(
            reply["result"]["checked_assets"],
            json!({"files":1,"bytes":size})
        );
        assert!(!reply.to_string().contains(dir.0.to_str().unwrap()));
        reply["result"]["planHash"].as_str().unwrap().to_owned()
    };
    let refused = |reply: &Value| {
        assert_eq!(
            reply["diagnostic"]["code"], "transaction.asset_changed",
            "{reply}"
        );
        assert_eq!(reply["diagnostic"]["path"], "/planHash");
        assert!(reply.get("state_delta").is_none());
        assert!(!reply.to_string().contains(dir.0.to_str().unwrap()));
    };
    let first = token(&rpc.plan(request.clone()));
    let picture = rpc.last_image.take().unwrap();
    // Equal lengths must not be mistaken for equal reviews.
    assert_eq!(paint(blue), size);
    refused(&rpc.plan(json!({"planHash":first})));
    assert!(rpc.last_image.is_none());
    assert_eq!(
        rpc.tool("inspect_scene", json!({"view":"summary"}))["result"]["part_count"],
        0
    );
    // A refusal consumes the stale token, even if the previous bytes return.
    paint(red);
    assert_eq!(rpc.plan(json!({"planHash":first}))["ok"], false);
    paint(blue);
    let second = token(&rpc.plan(request));
    assert_ne!(rpc.last_image.take().unwrap(), picture);
    assert_ne!(first, second);
    // Rewriting the very same image, or editing an unrelated file, is safe.
    paint(blue);
    fs::write(dir.0.join("other.txt"), "updated").unwrap();
    let accepted = rpc.plan(json!({"planHash":second}));
    assert_eq!(accepted["result"]["revision"], 3);
    let camera =
        json!({"commands":[{"op":"set_camera","camera":{"name":"review"}}],"if_revision":3});
    let missing = token(&rpc.plan(camera.clone()));
    fs::rename(&file, dir.0.join("old.png")).unwrap();
    refused(&rpc.plan(json!({"planHash":missing})));
    paint(blue);
    let changed = token(&rpc.plan(camera.clone()));
    paint(red);
    refused(&rpc.plan(json!({"planHash":changed})));
    #[cfg(unix)]
    {
        let linked = token(&rpc.plan(camera.clone()));
        fs::hard_link(&file, dir.0.join("alias.png")).unwrap();
        refused(&rpc.plan(json!({"planHash":linked})));
    }
    let current = rpc.tool("inspect_scene", json!({}));
    assert_eq!(current["result"]["revision"], 3);
    assert_eq!(current["result"]["cameras"], json!([]));
    assert_eq!(current["result"]["environment"]["hdri_path"], "poster.png");
}

#[test]
fn asset_budget_rejects_before_hashing_or_decoding_an_oversize_preview() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let file = fs::File::create(dir.0.join("large.png")).unwrap();
    file.set_len(64 * 1024 * 1024 + 1).unwrap();
    drop(file);
    let commands = json!([
        {"op":"create_part","id":"wall","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}},
        {"op":"apply_decal","decal":{"target":"wall","image":"large.png"}}
    ]);
    let review = rpc.plan(json!({"commands":commands,"review_only":true}));
    assert_eq!(review["ok"], true, "{review}");
    assert!(review["result"].get("checked_assets").is_none());
    let refused = rpc.plan(json!({"commands":commands,"frame":"image"}));
    assert_eq!(
        refused["diagnostic"]["code"], "transaction.asset_limit",
        "{refused}"
    );
    assert!(rpc.last_image.is_none());
    assert_eq!(
        rpc.tool("inspect_scene", json!({}))["result"]["revision"],
        0
    );
}

#[test]
fn modifier_forecasts_use_the_evaluated_mesh_and_distinguish_bake_from_append() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let source = json!({"op":"create_part","id":"block","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}});
    let stage = |op: &str, modifier: Value| json!({"op":op,"id":"block","modifier":modifier});
    let inset = stage(
        "add_modifier",
        json!({"type":"inset","faces":[0],"amount":0.1}),
    );
    let normals = stage("add_modifier", json!({"type":"weighted_normals"}));
    let baked = stage("apply_modifier", json!({"type":"weighted_normals"}));
    let estimate = |request: &Value, commands: &[Value]| {
        fs::write(
            dir.0.join("base.json"),
            json!({"commands":commands}).to_string(),
        )
        .unwrap();
        fs::write(dir.0.join("edit.json"), request.to_string()).unwrap();
        dir.json(&[
            "validate",
            "--preflight",
            "edit.json",
            "--scene",
            "base.json",
        ])["result"]
            .clone()
    };
    let absent = rpc.plan(json!({"preflight":inset}));
    assert_eq!(absent["diagnostic"]["code"], "modifier.unknown_part");
    assert_eq!(absent["diagnostic"]["path"], "/preflight/id");
    assert_eq!(rpc.tool("create_part", source.clone())["ok"], true);
    for (modifier, code, tail) in [
        (
            json!({"type":"extrude_edges","edges":[[0,1]],"offset":[0,1,0]}),
            "modifier.boundary_edge",
            "/modifier/edges/0",
        ),
        (
            json!({"type":"inset","amount":0.1,"faces":[0,6]}),
            "modifier.invalid",
            "/modifier/faces/1",
        ),
    ] {
        for op in ["add_modifier", "apply_modifier"] {
            let cmd = stage(op, modifier.clone());
            for (packet, prefix) in [
                (rpc.plan(json!({"preflight":cmd})), "/preflight"),
                (
                    rpc.plan(json!({"commands":[cmd],"review_only":true})),
                    "/commands/0",
                ),
                (rpc.tool(op, cmd.clone()), ""),
            ] {
                assert_eq!(packet["diagnostic"]["code"], code, "{packet}");
                assert_eq!(packet["diagnostic"]["path"], format!("{prefix}{tail}"));
            }
        }
    }
    let preview = rpc.plan(json!({"preflight":inset}));
    let cli = estimate(&inset, std::slice::from_ref(&source));
    assert_eq!(preview["result"]["estimate"], cli["estimate"]);
    assert_eq!(cli["estimate"]["stack"], json!({"before":0,"after":1}));
    assert_eq!(cli["estimate"]["input_triangles"], 12);
    assert_eq!(
        cli["transaction_triangles"]["after"],
        json!({"min":20,"max":20})
    );
    assert_eq!(
        rpc.tool("inspect_scene", json!({}))["result"]["revision"],
        1
    );
    let applied = rpc.tool("add_modifier", inset.clone());
    assert_eq!(applied["telemetry"]["triangle_count"], 20, "{applied}");
    // Both the live process and an explicit CLI recipe retain the prior stack.
    for (cmd, depth) in [(&normals, 2), (&baked, 0)] {
        let cli = estimate(cmd, &[source.clone(), inset.clone()]);
        let active = rpc.plan(json!({"preflight":cmd}));
        assert_eq!(active["result"]["estimate"], cli["estimate"], "{active}");
        assert_eq!(cli["estimate"]["stack"], json!({"before":1,"after":depth}));
        assert_eq!(cli["transaction_triangles"]["before"], 20);
        assert_eq!(
            cli["transaction_triangles"]["after"],
            json!({"min":20,"max":20})
        );
    }
    let soft = json!({"op":"physics_sim","bodies":[{"kind":"soft_body","part":"block"}],"steps":1});
    fs::write(dir.0.join("soft.json"), soft.to_string()).unwrap();
    let out = dir.fail(&[
        "validate",
        "--preflight",
        "soft.json",
        "--scene",
        "base.json",
    ]);
    let refusal: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(refusal["diagnostic"]["code"], "physics.editable_stack");
    assert_eq!(refusal["diagnostic"]["path"], "/bodies/0/part");
    let mut expected = refusal["diagnostic"].clone();
    expected["path"] = json!("/preflight/bodies/0/part");
    assert_eq!(rpc.plan(json!({"preflight":soft}))["diagnostic"], expected);
    let stack = rpc.tool("inspect_scene", json!({}));
    assert_eq!(stack["result"]["revision"], 2);
    assert_eq!(
        stack["result"]["parts"][0]["modifiers"]
            .as_array()
            .unwrap()
            .len(),
        1
    );
    assert_eq!(rpc.tool("apply_modifier", baked)["ok"], true);
    let result = rpc.tool("inspect_scene", json!({}));
    assert_eq!(result["result"]["revision"], 3);
    assert_eq!(result["result"]["parts"][0]["modifiers"], json!([]));
    assert_eq!(result["result"]["parts"][0]["triangle_count"], 20);
}

#[test]
fn incremental_appends_equal_exact_replay_after_removal_and_reordering() {
    let mut session = forge_agent::Session::new("stack");
    let edit = |session: &mut forge_agent::Session, cmd: Value| {
        session
            .execute(serde_json::from_value(cmd).unwrap())
            .unwrap();
    };
    edit(
        &mut session,
        json!({"op":"create_part","id":"block","primitive":{"type":"box","size":[1,1,1]}}),
    );
    let base = session.scene().parts[0].mesh.clone();
    let check = |s: &forge_agent::Session| {
        let ops = forge_geom::ModifierStack {
            modifiers: s.modifiers("block").to_vec(),
        };
        assert_eq!(ops.evaluate(&base).unwrap(), s.scene().parts[0].mesh);
    };
    for modifier in [
        json!({"type":"inset","faces":[0],"amount":0.1}),
        json!({"type":"weighted_normals"}),
        json!({"type":"subdivision","levels":1}),
        json!({"type":"auto_smooth","angle_degrees":40}),
    ] {
        edit(
            &mut session,
            json!({"op":"add_modifier","id":"block","modifier":modifier}),
        );
        check(&session);
    }
    edit(
        &mut session,
        json!({"op":"move_modifier","id":"block","from":3,"to":1}),
    );
    check(&session);
    for index in [1, 2, 0, 0] {
        edit(
            &mut session,
            json!({"op":"remove_modifier","id":"block","index":index}),
        );
        check(&session);
    }
    assert!(session.modifiers("block").is_empty());
    assert_eq!(session.scene().parts[0].mesh, base);
}

/// Minimal model-side interpreter for the exact RFC 6902 subset we emit.
/// The server never accepts a patch or mutates the failing request itself.
fn apply_reviewed_patch(source: &mut Value, issue: &Value) -> bool {
    let patch = issue["suggested_patch"]
        .as_array()
        .unwrap_or_else(|| panic!("no patch: {issue}"));
    let count = issue["suggested_values"].as_object().unwrap().len();
    assert_eq!(patch.len(), count * 2);
    let (tests, replacements) = patch.split_at(count);
    for (test, replacement) in tests.iter().zip(replacements) {
        assert_eq!(test["op"], "test");
        assert_eq!(replacement["op"], "replace");
        assert_eq!(test["path"], replacement["path"]);
        let pointer = test["path"].as_str().unwrap();
        assert_eq!(replacement["value"], issue["suggested_values"][pointer]);
        if source.pointer(pointer) != Some(&test["value"]) {
            return false;
        }
    }
    for replacement in replacements {
        let pointer = replacement["path"].as_str().unwrap();
        *source.pointer_mut(pointer).unwrap() = replacement["value"].clone();
    }
    true
}

#[test]
fn guarded_extrusion_repairs_are_reusable_across_yaml_and_mcp_without_invalidating_plans() {
    let fixtures = [
        (
            json!({"type":"icosphere","radius":1,"subdivisions":1}),
            json!({"type":"extrude_faces","faces":[0,1,1],"distance":0.18}),
            "modifier.pinched_region",
            "faces/1",
            "faces",
            json!([0, 1, 1, 3]),
        ),
        (
            json!({"type":"torus","major_radius":1,"minor_radius":0.4,"segments":12,"sides":6}),
            json!({"type":"extrude_faces","faces":(0..72).collect::<Vec<_>>(),"distance":0.9}),
            "modifier.extrusion_distance",
            "distance",
            "distance",
            json!(0.45_f32),
        ),
    ];
    for (primitive, modifier, code, target, replacement, expected) in fixtures {
        let dir = Scratch::new();
        let mut rpc = RpcClient::start(&dir);
        let base = json!({"op":"create_part","id":"source","primitive":primitive,
            "transform":{"translation":[0,3,0]}});
        let op = json!({"op":"apply_modifier","id":"source","modifier":modifier});
        let source = json!({"commands":[base,op]});
        let yaml = format!("commands:\n  - {base}\n  - {op}\n");
        let path = dir.0.join("draft.yaml");
        fs::write(&path, &yaml).unwrap();
        let bad = dir.fail(&["validate", "--diagnostics", "draft.yaml"]);
        let failed: Value = serde_json::from_slice(&bad.stdout).unwrap();
        let issue = &failed["diagnostic"];
        assert_eq!(issue["code"], code, "{issue}");
        assert_eq!(issue["path"], format!("/commands/1/modifier/{target}"));
        let field = format!("/commands/1/modifier/{replacement}");
        let mut fixed = source.clone();
        assert!(apply_reviewed_patch(&mut fixed, issue));
        assert_eq!(fixed.pointer(&field), Some(&expected));
        assert!(
            !apply_reviewed_patch(&mut fixed, issue),
            "an old patch cannot be replayed"
        );
        assert_eq!(fs::read_to_string(&path).unwrap(), yaml);
        fs::write(dir.0.join("approved.json"), fixed.to_string()).unwrap();
        let valid = dir.json(&["validate", "--diagnostics", "approved.json"]);
        assert_eq!(valid["ok"], true, "{valid}");
        let plan = rpc.plan(json!({"commands":[base]}));
        let token = json!({"planHash":plan["result"]["planHash"]});
        let mut review = json!({"commands":[base,op],"review_only":true,"if_revision":0});
        let refused = rpc.plan(review.clone());
        assert_eq!(refused["read_only"], true);
        assert_eq!(
            refused["diagnostic"]["suggested_patch"],
            issue["suggested_patch"]
        );
        assert!(apply_reviewed_patch(&mut review, &refused["diagnostic"]));
        let replay = rpc.plan(review);
        assert_eq!(replay["ok"], true, "{replay}");
        assert_eq!(
            replay["result"]["candidate"]["triangle_count"],
            valid["telemetry"]["triangle_count"]
        );
        assert_eq!(
            rpc.tool("inspect_scene", json!({"view":"summary"}))["result"]["revision"],
            0
        );
        assert_eq!(rpc.plan(token)["ok"], true);
        let mut direct = json!({"id":"source","modifier":modifier});
        let denied = rpc.tool("apply_modifier", direct.clone());
        assert_eq!(denied["diagnostic"]["path"], format!("/modifier/{target}"));
        assert!(apply_reviewed_patch(&mut direct, &denied["diagnostic"]));
        assert_eq!(direct["modifier"], fixed["commands"][1]["modifier"]);
        assert_eq!(rpc.tool("apply_modifier", direct)["ok"], true);
        assert_eq!(
            rpc.tool("inspect_scene", json!({"view":"summary"}))["result"]["revision"],
            2
        );
    }
}

#[test]
fn metric_repairs_target_only_the_offending_width_and_need_explicit_replay() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let source = json!({"op":"create_part","id":"unit","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}});
    let stage = json!({"op":"add_modifier","id":"unit","modifier":{"type":"bevel","width":1}});
    let graph = json!({"op":"geo_node_graph","id":"other","transform":{"translation":[2,0.5,0]},
        "graph":{"nodes":[{"type":"primitive","primitive":source["primitive"]},
            {"type":"modifier","input":0,"modifier":stage["modifier"]}],"output":1}});
    let repair = |mut original: Value, packet: &Value, path: &str| {
        let code = if path.contains("/nodes/") {
            "graph.modifier_clearance"
        } else {
            "modifier.clearance"
        };
        let d = &packet["diagnostic"];
        assert_eq!(d["code"], code, "{packet}");
        assert_eq!(d["path"], path);
        assert_eq!(d["suggested_values"], json!({(path):0.25}));
        let mut guarded = original.clone();
        assert!(apply_reviewed_patch(&mut guarded, d));
        assert_eq!(guarded.pointer(path), Some(&json!(0.25)));
        let width = original.pointer_mut(path).unwrap();
        assert_eq!(*width, 1);
        *width = d["suggested_values"][path].clone();
        original
    };
    let file = json!({"commands":[source,stage]});
    fs::write(dir.0.join("bevel.json"), file.to_string()).unwrap();
    let failed = dir.fail(&["validate", "--diagnostics", "bevel.json"]);
    let packet: Value = serde_json::from_slice(&failed.stdout).unwrap();
    let fixed = repair(file.clone(), &packet, "/commands/1/modifier/width");
    assert_eq!(
        fixed,
        repair(file.clone(), &rpc.plan(file), "/commands/1/modifier/width")
    );
    fs::write(dir.0.join("copy.json"), fixed.to_string()).unwrap();
    dir.run(&["validate", "--diagnostics", "copy.json"]);
    assert_eq!(rpc.tool("create_part", source)["ok"], true);
    let estimate = json!({"preflight":stage});
    fs::write(
        dir.0.join("block.json"),
        json!({"commands":[fixed["commands"][0]]}).to_string(),
    )
    .unwrap();
    fs::write(dir.0.join("step.json"), stage.to_string()).unwrap();
    let failed = dir.fail(&[
        "validate",
        "--preflight",
        "step.json",
        "--scene",
        "block.json",
    ]);
    let refused: Value = serde_json::from_slice(&failed.stdout).unwrap();
    let standalone = repair(stage.clone(), &refused, "/modifier/width");
    assert_eq!(standalone, fixed["commands"][1]);
    let corrected = repair(
        estimate.clone(),
        &rpc.plan(estimate),
        "/preflight/modifier/width",
    );
    assert_eq!(rpc.plan(corrected)["ok"], true);
    let direct = repair(
        stage.clone(),
        &rpc.tool("add_modifier", stage.clone()),
        "/modifier/width",
    );
    let plan = json!({"commands":[stage]});
    let preview = repair(plan.clone(), &rpc.plan(plan), "/commands/0/modifier/width");
    assert_eq!(direct, preview["commands"][0]);
    // A graph preflight predicts cost only. Clearance needs evaluated faces.
    assert_eq!(rpc.plan(json!({"preflight":graph}))["ok"], true);
    let candidate = json!({"commands":[graph],"review_only":true});
    let repaired = repair(
        candidate.clone(),
        &rpc.plan(candidate),
        "/commands/0/graph/nodes/1/modifier/width",
    );
    assert_eq!(
        rpc.plan(repaired)["result"]["candidate"]["triangle_count"],
        56
    );
    let pending = rpc.plan(preview);
    assert_eq!(
        pending["result"]["candidate"]["triangle_count"], 44,
        "{pending}"
    );
    let before = rpc.tool("inspect_scene", json!({}));
    assert_eq!(before["result"]["revision"], 1);
    assert_eq!(before["result"]["parts"][0]["triangle_count"], 12);
    let token = json!({"planHash":pending["result"]["planHash"]});
    assert_eq!(rpc.plan(token.clone())["ok"], true);
    assert_eq!(rpc.plan(token)["ok"], false);
    let after = rpc.tool("inspect_scene", json!({}));
    assert_eq!(after["result"]["revision"], 2);
    assert_eq!(after["result"]["parts"][0]["triangle_count"], 44);
    assert_eq!(after["result"]["parts"][0]["modifiers"][0]["width"], 0.25);
}

#[test]
fn transactional_triangle_allowances_consider_prior_edits_and_replaced_geometry() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let cube = json!({"op":"create_part","id":"cube","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}});
    let torus =
        |n| json!({"type":"torus","major_radius":1,"minor_radius":0.25,"segments":n,"sides":n});
    let part = |n| json!({"op":"create_part","id":"ring","primitive":torus(n),"transform":{"translation":[3,2,0]}});
    let small = part(16);
    let large = part(512);
    let graph = json!({"op":"geo_node_graph","id":"world","graph":{"nodes":[{"type":"primitive","primitive":torus(512)}],"output":0}});
    let planned = rpc.plan(json!({"commands":[cube]}));
    let token = planned["result"]["planHash"].as_str().unwrap();
    let check = |response: &Value, pointer: &str| {
        let issue = &response["diagnostic"];
        assert_eq!(issue["code"], "geometry.triangle_limit", "{response}");
        assert_eq!(issue["path"], pointer);
        assert_eq!(issue["requested"], 524_288);
        assert_eq!(issue["limit"], 349_988);
        assert!(issue["message"]
            .as_str()
            .unwrap()
            .contains("at least 524288 triangles"));
        assert!(response.get("state_delta").is_none());
    };
    for (cmd, field) in [(&large, "primitive"), (&graph, "graph")] {
        let estimate = rpc.plan(json!({"preflight":cmd}));
        assert_eq!(
            estimate["result"]["transaction_triangles"]["status"], "over_limit",
            "{estimate}"
        );
        check(
            &rpc.plan(json!({"commands":[cube,cmd],"review_only":true})),
            &format!("/commands/1/{field}"),
        );
    }
    assert_eq!(
        rpc.tool("inspect_scene", json!({}))["result"]["revision"],
        0
    );
    assert_eq!(rpc.plan(json!({"planHash":token}))["ok"], true);
    assert_eq!(rpc.tool("create_part", small)["ok"], true);
    for op in ["add_modifier", "apply_modifier"] {
        // A 16x16 torus contains 512 triangles. Subdivision replaces those
        // triangles; the retained 12 triangles are from the other part only.
        let command = json!({"op":op,"id":"ring","modifier":{"type":"subdivision","levels":5}});
        let forecast = rpc.plan(json!({"preflight":command}));
        let budget = &forecast["result"]["transaction_triangles"];
        assert_eq!(budget["before"], 524, "{forecast}");
        assert_eq!(budget["after"]["min"], 524_300);
        assert_eq!(budget["status"], "over_limit");
        check(
            &rpc.plan(json!({"commands":[command]})),
            "/commands/0/modifier",
        );
    }
    let unchanged = rpc.tool("inspect_scene", json!({}));
    assert_eq!(unchanged["result"]["revision"], 2);
    assert_eq!(unchanged["result"]["parts"][1]["triangle_count"], 512);
    assert_eq!(unchanged["result"]["parts"][1]["modifiers"], json!([]));
}

#[test]
fn off_grid_hdr_light_changes_measurements_without_publishing_a_lamp() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let wall = json!({"op":"create_part","id":"wall","primitive":{"type":"box","size":[1,1,1]},
        "transform":{"translation":[0,0.5,0]}});
    let lens = json!({"op":"set_camera","camera":{"name":"front","position":[0,0.5,3],
        "target":[0,0.5,0],"fov_deg":40}});
    let mut measure = |bright: bool| {
        let mut hdr = b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 128 +X 256\n".to_vec();
        for y in 0..128 {
            for x in 0..256 {
                // The previous nearest lookup only visited even coordinates.
                let rgb = if bright && (x, y) == (177, 47) {
                    [224, 168, 96, 141]
                } else {
                    [48, 60, 96, 124]
                };
                hdr.extend_from_slice(&rgb);
            }
        }
        fs::write(dir.0.join("outside.hdr"), hdr).unwrap();
        let sky = json!({"op":"set_environment","environment":{"hdri_path":"outside.hdr"}});
        let assessment = rpc.plan(json!({"commands":[wall,lens,sky],"if_revision":0,
            "frame":"metrics","camera":"front","review_only":true}));
        assert_eq!(assessment["ok"], true, "{assessment}");
        let result = &assessment["result"];
        assert_eq!(result["candidate"]["lights"], 0);
        assert_eq!(result["read_only"], true);
        assert!(result.get("planHash").is_none());
        result["frame"]["foreground_luma8"]["p50"].as_u64().unwrap()
    };
    let dark = measure(false);
    let sunny = measure(true);
    assert!(sunny > dark + 35, "dark={dark} sunny={sunny}");
    assert_eq!(
        measure(false),
        dark,
        "no stale map after changing the same path"
    );
    let summary = rpc.tool("inspect_scene", json!({"view":"summary"}));
    assert_eq!(summary["result"]["revision"], 0);
    assert_eq!(summary["result"]["lighting"]["lights"], 0);
}

#[test]
fn environment_and_mural_formats_fail_early_and_support_real_radiance_files() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let wall = json!({"op":"create_part","id":"wall","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}});
    assert_eq!(rpc.tool("create_part", wall.clone())["ok"], true);
    for (command, location, code) in [
        (
            json!({"op":"set_environment","environment":{"hdri_path":"sky.exr"}}),
            "/environment/hdri_path",
            "asset.format",
        ),
        (
            json!({"op":"set_environment","environment":{"hdri_preset":"unavailable"}}),
            "/environment/hdri_preset",
            "environment.invalid",
        ),
        (
            json!({"op":"apply_decal","decal":{"target":"wall","image":"poster.jpg"}}),
            "/decal/image",
            "asset.format",
        ),
    ] {
        let direct = rpc.tool(command["op"].as_str().unwrap(), command.clone());
        let plan = rpc.plan(json!({"commands":[command],"review_only":true}));
        let doc = json!({"commands":[wall,command]});
        fs::write(dir.0.join("bad.json"), doc.to_string()).unwrap();
        let result = dir.fail(&["validate", "--diagnostics", "bad.json"]);
        let cli: Value = serde_json::from_slice(&result.stdout).unwrap();
        for (packet, prefix) in [(direct, ""), (plan, "/commands/0"), (cli, "/commands/1")] {
            let issue = &packet["diagnostic"];
            assert_eq!(issue["code"], code, "{packet}");
            assert_eq!(issue["path"], format!("{prefix}{location}"));
            let hint = issue["hint"].as_str().unwrap();
            assert!(hint.contains("PNG") || hint.contains("studio7"), "{packet}");
        }
    }
    assert_eq!(
        rpc.tool("inspect_scene", json!({}))["result"]["revision"],
        1
    );
    let mut hdr = b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 1 +X 2\n".to_vec();
    hdr.extend_from_slice(&[240, 180, 90, 128, 80, 100, 160, 129]);
    fs::write(dir.0.join("sky.HdR"), &hdr).unwrap();
    let cmd = json!({"op":"set_environment","environment":{"hdri_path":"sky.HdR"}});
    let pending = rpc.plan(json!({"commands":[cmd],"frame":"image"}));
    assert_eq!(pending["ok"], true, "{pending}");
    assert_eq!(pending["result"]["checked_assets"]["bytes"], hdr.len());
    let frame = rpc.last_image.take().unwrap();
    assert_eq!(
        rpc.plan(json!({"planHash":pending["result"]["planHash"]}))["ok"],
        true
    );
    assert_eq!(
        rpc.tool(
            "inspect_scene",
            json!({"view":"frame","include_image":true})
        )["ok"],
        true
    );
    assert_eq!(rpc.last_image.take().unwrap(), frame);
    fs::write(
        dir.0.join("sky.json"),
        json!({"commands":[wall,cmd]}).to_string(),
    )
    .unwrap();
    dir.run(&[
        "render",
        "sky.json",
        "sky-frame.png",
        "640",
        "480",
        "--beauty",
        "--samples",
        "1",
    ]);
    assert!(fs::metadata(dir.0.join("sky-frame.png")).unwrap().len() > 1024);
}

#[test]
fn guarded_previews_reject_stale_destinations_and_keep_the_pending_transaction() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let part = |id: &str, x: i32| {
        json!({"op":"create_part","id":id,
         "primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[x,0.5,0]}})
    };
    let first = rpc.plan(json!({"commands":[part("first",0)],"if_revision":0}));
    let done = rpc.plan(json!({"planHash":first["result"]["planHash"]}));
    assert_eq!(done["result"]["revision"], 1, "{done}");
    let pending = rpc.plan(json!({"commands":[part("second",1)],"if_revision":1}));
    let token = pending["result"]["planHash"].clone();
    assert!(token.is_string(), "{pending}");
    let profile = rpc.tool("load_toolset", json!({"profile":"render_qa"}));
    assert_eq!(profile["ok"], true, "{profile}");
    for (tool, mut args) in [
        (
            "render_preview",
            json!({"path":"frame.png","width":96,"height":64,"beauty":true}),
        ),
        (
            "render_closeup",
            json!({"path":"detail.png","width":640,"height":480,"target":{"type":"part","id":"first"}}),
        ),
    ] {
        let output = dir.0.join(args["path"].as_str().unwrap());
        fs::write(&output, b"do not replace").unwrap();
        for expected in [json!(0), json!(2), json!(null), json!("1"), json!(-1)] {
            args["if_revision"] = expected.clone();
            let r = rpc.tool(tool, args.clone());
            let code = if expected.as_u64().is_some() {
                "render.stale_revision"
            } else {
                "render.if_revision"
            };
            assert_eq!(r["ok"], false, "{r}");
            assert_eq!(r["diagnostic"]["path"], "/if_revision", "{r}");
            assert_eq!(r["diagnostic"]["code"], code, "{r}");
            assert_eq!(r["revision"], 1);
            assert_eq!(r["scene_mutated"], false);
            assert_eq!(r["qa_checked"], false);
            assert!(r.get("telemetry").is_none());
            assert_eq!(fs::read(&output).unwrap(), b"do not replace");
        }
        args["if_revision"] = 1.into();
        let r = rpc.tool(tool, args);
        assert_eq!(r["ok"], true, "{r}");
        assert_eq!(r["revision"], 1);
        assert_eq!(r["scene_mutated"], false);
        assert_eq!(r["qa_checked"], false);
        assert!(r.get("qa_diagnostics").is_none() && r.get("telemetry").is_none());
        assert!(fs::read(output).unwrap().starts_with(b"\x89PNG\r\n\x1a\n"));
    }
    let p = rpc.tool("load_toolset", json!({"profile":"core"}));
    assert_eq!(p["ok"], true, "{p}");
    let committed = rpc.plan(json!({"planHash":token}));
    assert_eq!(committed["result"]["revision"], 2, "{committed}");
    let stale = rpc.tool(
        "render_preview",
        json!({"path":"invalid.ext","camera":"missing","if_revision":1}),
    );
    assert_eq!(stale["diagnostic"]["code"], "render.stale_revision");
    assert_eq!(stale["revision"], 2);
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 2);
}

#[test]
fn label_part_finds_the_same_sheet_and_never_maps_a_hidden_instance_to_a_sibling() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let cameras = json!({"op":"set_camera","camera":{"name":"front","position":[0,0.5,4],"target":[0,0.5,0],"fov_deg":45}});
    let mut commands = vec![cameras];
    for (id, label, x, z) in [
        ("left", " Copper   Bell ", -0.7, 0.),
        ("right", "copper bell", 0.7, 0.),
        ("behind", "Copper Bell", 0., 6.),
    ] {
        commands.push(json!({"op":"create_part","id":id,"label":label,"primitive":{"type":"box","size":[0.8,0.8,0.8]},
            "transform":{"translation":[x,0.5,z]}}));
    }
    for mut args in commands.clone() {
        let op = args.as_object_mut().unwrap().remove("op").unwrap();
        let accepted = rpc.tool(op.as_str().unwrap(), args);
        assert_eq!(accepted["ok"], true, "{accepted}");
    }
    let before = rpc.tool("inspect_scene", json!({"view":"summary"}));
    let recipe = json!({"name":"Shared labels","commands":commands});
    fs::write(
        dir.0.join("labels.yaml"),
        serde_json::to_vec(&recipe).unwrap(),
    )
    .unwrap();
    let selected = dir.json(&[
        "render",
        "labels.yaml",
        "selected.png",
        "640",
        "480",
        "--camera",
        "front",
        "--label-part",
        "left",
    ]);
    let proof = &selected["label_focus"];
    assert_eq!(proof["visible_instances"], 2, "{selected}");
    assert_eq!(proof["part"], "left");
    assert_eq!(proof["leader_part"], "right");
    assert_ne!(proof["part_anchor_px"], proof["leader_anchor_px"]);
    assert_eq!(selected["label_page"], proof["last_page"]);
    let index = selected["label_page"].as_u64().unwrap().to_string();
    let manual = dir.json(&[
        "render",
        "labels.yaml",
        "page.png",
        "640",
        "480",
        "--camera",
        "front",
        "--label-page",
        &index,
    ]);
    let png = dir.0.join("selected.png");
    let original = fs::read(&png).unwrap();
    if selected["backend"] == "Cpu" && manual["backend"] == "Cpu" {
        assert_eq!(fs::read(dir.0.join("page.png")).unwrap(), original);
    }
    let mut args = json!({"path":"from-mcp.png","camera":"front","width":640,"height":480,"label_part":"left"});
    let actual = rpc.tool("render_preview", args.clone());
    assert_eq!(actual["result"]["label_focus"], *proof, "{actual}");
    assert_eq!(actual["result"]["label_page"], selected["label_page"]);
    args["path"] = "selected.png".into();
    for patch in [
        json!({"label_part":"absent"}),
        json!({"label_part":"behind"}),
        json!({"label_page":1}),
        json!({"beauty":true}),
        json!({"overlays":{}}),
        json!({"use_last_section":true}),
    ] {
        let mut bad = args.clone();
        bad.as_object_mut()
            .unwrap()
            .extend(patch.as_object().unwrap().clone());
        let failure = rpc.tool("render_preview", bad);
        assert_eq!(failure["ok"], false, "{failure}");
        assert_eq!(fs::read(&png).unwrap(), original);
    }
    assert_eq!(rpc.tool("inspect_scene", json!({"view":"summary"})), before);
    dir.fail(&[
        "render",
        "labels.yaml",
        "selected.png",
        "640",
        "480",
        "--label-part",
        "behind",
    ]);
    dir.fail(&[
        "render",
        "labels.yaml",
        "selected.png",
        "640",
        "480",
        "--label-page",
        "1",
        "--label-part",
        "left",
    ]);
    dir.fail(&[
        "render",
        "labels.yaml",
        "selected.png",
        "640",
        "480",
        "--beauty",
        "--label-part",
        "left",
    ]);
    assert_eq!(fs::read(&png).unwrap(), original);
}

#[test]
fn studio_limits_and_times_fail_before_missing_assets_or_output_claims() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let result = rpc.tool("load_toolset", json!({"profile":"render_qa"}));
    assert_eq!(result["ok"], true, "{result}");
    let paint = "render_painted_preview";
    let strip = "render_animation_strip";
    fs::write(dir.0.join("reserved.png"), b"original").unwrap();
    for (tool, args, code, pointer) in [
        (
            paint,
            json!({"width":639,"height":479}),
            "render.dimension",
            "/width",
        ),
        (
            paint,
            json!({"width":640,"height":479}),
            "render.dimension",
            "/height",
        ),
        (
            paint,
            json!({"width":4096,"height":4096}),
            "render.pixel_budget",
            "",
        ),
        (
            paint,
            json!({"pose":{"clip":"walk","time_seconds":-1}}),
            "render.pose_time",
            "/pose/time_seconds",
        ),
        (
            strip,
            json!({"times_s":[0]}),
            "render.strip_count",
            "/times_s",
        ),
        (
            strip,
            json!({"times_s":[0,-1]}),
            "render.strip_time",
            "/times_s/1",
        ),
        (
            strip,
            json!({"times_s":[0,1,1.00000001]}),
            "render.strip_time",
            "/times_s/2",
        ),
        (
            strip,
            json!({"times_s":[0,1],"height":95}),
            "render.dimension",
            "/height",
        ),
        (
            strip,
            json!({"times_s":[0,1],"width":1601}),
            "render.dimension",
            "/width",
        ),
        (
            strip,
            json!({"times_s":[0,1,2,3,4,5,6,7,8,9,10,11],"width":1600,"height":1600}),
            "render.strip_budget",
            "",
        ),
    ] {
        let mut request = args;
        request["path"] = "reserved.png".into();
        let result = rpc.tool(tool, request.clone());
        let issue = &result["diagnostic"];
        assert_eq!(result["ok"], false, "{result}");
        assert_eq!(issue["op"], tool, "{result}");
        assert_eq!(issue["code"], code, "{result}");
        assert_eq!(issue["path"], pointer, "{result}");
        if code == "render.strip_budget" {
            assert_eq!(issue["requested"], 30720000);
            assert_eq!(issue["limit"], 30000000);
            let suggested = &issue["suggested_values"];
            assert_eq!(suggested, &json!({"/width":1581,"/height":1581}));
            request["width"] = suggested["/width"].clone();
            request["height"] = suggested["/height"].clone();
            let retry = rpc.tool(tool, request);
            assert_eq!(retry["ok"], false);
            assert_ne!(retry["diagnostic"]["code"], "render.strip_budget");
        }
    }
    assert_eq!(fs::read(dir.0.join("reserved.png")).unwrap(), b"original");
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1);
    assert_eq!(
        rpc.tool("inspect_scene", json!({"view":"summary"}))["result"]["revision"],
        0
    );
}

#[test]
fn beauty_thumbnails_match_mcp_and_diagnostics_refuse_invalid_extents_without_writes() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let panel = json!({"id":"panel","primitive":{"type":"box","size":[1,1,1]},
        "transform":{"translation":[0,0.5,0]}});
    assert_eq!(rpc.tool("create_part", panel.clone())["ok"], true);
    let mut command = panel;
    command["op"] = "create_part".into();
    let recipe = json!({"name":"Thumbnail","commands":[command]});
    fs::write(
        dir.0.join("small.yaml"),
        serde_json::to_vec(&recipe).unwrap(),
    )
    .unwrap();
    let info = rpc.tool("inspect_scene", json!({"view":"summary"}));
    let sentinel = dir.0.join("original.png");
    fs::write(&sentinel, b"preserve").unwrap();
    let invalid = dir.fail(&["render", "missing.yaml", "original.png", "640", "400"]);
    let stderr = String::from_utf8_lossy(&invalid.stderr);
    assert!(
        stderr.contains("render.dimension") && stderr.contains("/height") && stderr.contains("480"),
        "{stderr}"
    );
    let invalid = dir.fail(&[
        "render",
        "missing.yaml",
        "original.png",
        "63",
        "64",
        "--beauty",
    ]);
    let stderr = String::from_utf8_lossy(&invalid.stderr);
    assert!(
        stderr.contains("beauty") && stderr.contains("/width") && !stderr.contains("diagnostic"),
        "{stderr}"
    );
    let invalid = dir.fail(&[
        "render",
        "missing.yaml",
        "original.png",
        "2001",
        "1500",
        "--beauty",
        "--samples",
        "4",
    ]);
    assert!(String::from_utf8_lossy(&invalid.stderr).contains("render.sample_budget"));

    for (name, mut args, code, pointer) in [
        (
            "render_preview",
            json!({"height":400}),
            "render.dimension",
            "/height",
        ),
        (
            "render_preview",
            json!({"width":0,"beauty":true}),
            "render.dimension",
            "/width",
        ),
        (
            "render_preview",
            json!({"beauty":true,"width":2001,"height":1500,"samples":4}),
            "render.sample_budget",
            "/samples",
        ),
        (
            "render_preview",
            json!({"beauty":true,"width":4096,"height":4096}),
            "render.pixel_budget",
            "",
        ),
        (
            "render_preview",
            json!({"beauty":true,"width":1.25}),
            "render.integer",
            "/width",
        ),
        (
            "render_preview",
            json!({"beauty":true,"samples":2}),
            "render.samples",
            "/samples",
        ),
        (
            "render_preview",
            json!({"beauty":true,"label_page":1}),
            "render.page",
            "/label_page",
        ),
        (
            "render_preview",
            json!({"beauty":true,"overlays":{}}),
            "render.overlay_mode",
            "/overlays",
        ),
        (
            "render_preview",
            json!({"beauty":true,"camera":"elsewhere"}),
            "render.camera",
            "/camera",
        ),
        (
            "render_preview",
            json!({"use_last_section":"false"}),
            "render.flag",
            "/use_last_section",
        ),
        (
            "render_preview",
            json!({"widht":320}),
            "render.unknown_field",
            "/widht",
        ),
        (
            "render_closeup",
            json!({"target":{"type":"part","id":"panel"},"height":128}),
            "render.dimension",
            "/height",
        ),
    ] {
        args["path"] = "original.png".into();
        let refused = rpc.tool(name, args.clone());
        let issue = &refused["diagnostic"];
        assert_eq!(issue["code"], code, "{refused}");
        assert_eq!(issue["path"], pointer, "{refused}");
        assert_eq!(issue["op"], name, "{refused}");
        if issue.get("suggested_values").is_some() {
            assert!(apply_reviewed_patch(&mut args, issue));
            if code == "render.sample_budget" {
                assert_eq!(args["samples"], 1);
                assert_eq!(issue["requested"], 3_001_500);
                assert_eq!(issue["limit"], 3_000_000);
            }
        }
        assert_eq!(fs::read(&sentinel).unwrap(), b"preserve");
    }

    for (w, h, n) in [(64u32, 64u32, 1), (96, 192, 4), (640, 400, 1)] {
        let cli = dir.json(&[
            "render",
            "small.yaml",
            "thumb.png",
            &w.to_string(),
            &h.to_string(),
            "--beauty",
            "--samples",
            &n.to_string(),
        ]);
        let mcp = rpc.tool(
            "render_preview",
            json!({"path":"mcp.png","width":w,"height":h,"beauty":true,"samples":n}),
        );
        assert_eq!(mcp["ok"], true, "{mcp}");
        assert!(mcp["result"]["backend"].is_string());
        for field in ["width", "height", "samples"] {
            assert_eq!(mcp["result"][field], cli[field]);
        }
        let png = fs::read(dir.0.join("mcp.png")).unwrap();
        assert_eq!(&png[16..20], &w.to_be_bytes());
        assert_eq!(&png[20..24], &h.to_be_bytes());
        if cli["backend"] == "Cpu" && mcp["result"]["backend"] == "Cpu" {
            assert_eq!(png, fs::read(dir.0.join("thumb.png")).unwrap());
        }
    }
    for (name, args) in [
        (
            "render_preview",
            json!({"path":"sheet.png","width":640,"height":480,"overlays":{}}),
        ),
        (
            "render_closeup",
            json!({"path":"close.png","width":640,"height":480,"target":{"type":"part","id":"panel"}}),
        ),
    ] {
        let result = rpc.tool(name, args);
        assert_eq!(result["ok"], true, "{result}");
        assert!(result["result"]["backend"].is_string());
    }
    assert_eq!(rpc.tool("inspect_scene", json!({"view":"summary"})), info);
    assert_eq!(fs::read(&sentinel).unwrap(), b"preserve");
}

#[test]
fn rendering_preserves_source_pngs_and_rechecks_scene_inputs_before_export() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let file = dir.0.join("poster.png");
    forge_io::write_baked_png(&file, 1, 1, &[16, 116, 236, 255], true).unwrap();
    let original = fs::read(&file).unwrap();
    let wall = json!({"op":"create_part","id":"wall","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}});
    let decal = json!({"op":"apply_decal","decal":{"target":"wall","image":"poster.png"}});
    let sky = json!({"op":"set_environment","environment":{"hdri_path":"poster.png"}});
    for image in [sky, decal.clone()] {
        fs::write(
            dir.0.join("scene.json"),
            json!({"commands":[wall,image]}).to_string(),
        )
        .unwrap();
        for option in ["--beauty", "--diagnostic"] {
            let out = dir.fail(&["render", "scene.json", "poster.png", "640", "480", option]);
            assert!(
                String::from_utf8_lossy(&out.stderr).contains("asset.output_conflict"),
                "{out:?}"
            );
            assert_eq!(fs::read(&file).unwrap(), original);
        }
    }
    assert_eq!(rpc.tool("create_part", wall)["ok"], true);
    assert_eq!(rpc.tool("apply_decal", decal)["ok"], true);
    for beauty in [false, true] {
        let failed = rpc.tool(
            "render_preview",
            json!({"path":"poster.png","beauty":beauty,"width":640,"height":480}),
        );
        assert_eq!(
            failed["diagnostic"]["code"], "asset.output_conflict",
            "{failed}"
        );
        assert_eq!(failed["diagnostic"]["path"], "/path");
        assert_eq!(fs::read(&file).unwrap(), original);
    }
    fs::rename(&file, dir.0.join("offline.png")).unwrap();
    for (tool, args) in [
        (
            "render_preview",
            json!({"path":"preview.png","beauty":true,"width":640,"height":480}),
        ),
        ("export_model", json!({"path":"missing.glb"})),
        ("inspect_scene", json!({"view":"frame"})),
    ] {
        let packet = rpc.tool(tool, args);
        assert_eq!(packet["diagnostic"]["code"], "frame.asset", "{packet}");
        assert!(!packet.to_string().contains(dir.0.to_str().unwrap()));
    }
    assert!(!dir.0.join("preview.png").exists() && !dir.0.join("missing.glb").exists());
    fs::rename(dir.0.join("offline.png"), &file).unwrap();
    let r = rpc.tool(
        "render_preview",
        json!({"path":"preview.png","beauty":true,"width":640,"height":480,"samples":1}),
    );
    assert_eq!(r["ok"], true, "{r}");
    assert!(dir.0.join("preview.png").exists());
    assert_eq!(fs::read(&file).unwrap(), original);
    assert_eq!(
        rpc.tool("inspect_scene", json!({}))["result"]["revision"],
        2
    );
}

#[test]
fn array_forecasts_explain_coincident_caps_and_rotation_sweep_on_real_meshes() {
    let dir = Scratch::new();
    let mut rpc = RpcClient::start(&dir);
    let source = json!({"op":"create_part","id":"bar","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}});
    assert_eq!(rpc.tool("create_part", source.clone())["ok"], true);
    fs::write(
        dir.0.join("bar.json"),
        json!({"commands":[source]}).to_string(),
    )
    .unwrap();
    for (settings, n, removed, degrees) in [
        (json!({"count":3,"offset":[1,0,0]}), 28, 8, 0.0),
        (json!({"count":3,"offset":[2,0,0]}), 36, 0, 0.0),
        (json!({"count":4,"axis":"y","center":[2,0,0]}), 48, 0, 90.0),
    ] {
        let mut edit = json!({"op":"add_modifier","id":"bar","modifier":settings});
        edit["modifier"]["type"] = json!("array");
        let forecast = rpc.plan(json!({"preflight":edit}));
        let estimate = &forecast["result"]["estimate"];
        assert_eq!(
            estimate["output"]["triangles"],
            json!({"min":n,"max":n}),
            "{forecast}"
        );
        assert_eq!(estimate["array"]["raw_triangles"], n + removed);
        assert_eq!(estimate["array"]["removed_cap_triangles"], removed);
        assert_eq!(estimate["array"]["step_degrees"], degrees);
        assert_eq!(estimate["array"]["copies"], settings["count"]);
        fs::write(dir.0.join("edit.json"), edit.to_string()).unwrap();
        let cli = dir.json(&[
            "validate",
            "--preflight",
            "edit.json",
            "--scene",
            "bar.json",
        ]);
        assert_eq!(cli["result"]["estimate"], *estimate);
        let review = rpc.plan(json!({"commands":[edit],"review_only":true}));
        assert_eq!(
            review["result"]["candidate"]["triangle_count"], n,
            "{review}"
        );
    }
    let first = json!({"op":"add_modifier","id":"bar","modifier":{"type":"array","count":2,"offset":[2,0,0]}});
    assert_eq!(rpc.tool("add_modifier", first.clone())["ok"], true);
    // The second array would duplicate a box already in the evaluated stack.
    for (response, prefix) in [
        (rpc.plan(json!({"preflight":first})), "/preflight"),
        (
            rpc.plan(json!({"commands":[first],"review_only":true})),
            "/commands/0",
        ),
        (rpc.tool("add_modifier", first), ""),
    ] {
        assert_eq!(
            response["diagnostic"]["code"], "modifier.array_layout",
            "{response}"
        );
        assert_eq!(
            response["diagnostic"]["path"],
            format!("{prefix}/modifier/offset")
        );
    }
    let live = rpc.tool("inspect_scene", json!({}));
    assert_eq!(live["result"]["revision"], 2);
    assert_eq!(live["result"]["parts"][0]["triangle_count"], 24);
}
