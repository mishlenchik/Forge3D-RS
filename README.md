# Forge3D-RS · v0.8.0

[Русский](README.ru.md) · [Agent skill](.agents/skills/forge3d-rs/SKILL.md) · [CLI](crates/forge-cli/USAGE.md) · [Architecture](PLAN.md)

Model, inspect and export 3D assets from Rust, a terminal or an MCP client. Start from a scene recipe or a GLB, measure clearances before committing edits, and check the result in an AgX diagnostic sheet.

![HELIO satin metal and directional brush marks](docs/assets/helio_v2_satin_macro.png)

**HELIO.** Layered 3D paint separates satin metal from matte brush marks through roughness as well as color.

## Build a lamp

Use stable Rust and a native linker. On Windows install MSVC C++ Build Tools and the Windows SDK. Run from the repository root. After building, put `target/release` on PATH or call `./target/release/forge3d` directly.

```sh
cargo build --release
forge3d doctor
forge3d skill
forge3d export crates/forge-cli/examples/studio-lamp.yaml lamp.glb
forge3d render lamp.glb lamp.png 1280 960
```

Run `forge3d preview --live lamp.glb` to open the interactive viewport. Keep stdin open. Use `forge3d preview --live-bench lamp.glb` for a windowless IPC test.

## Winter City and declarative recipes

Start with [Midnight Line 24](examples/winter_city_showcase.yaml): a tram on wet rails below a clock tower, a tiled fox mural and snow-covered roofs. Run from the repository root with fresh output names.

```sh
forge3d validate examples/winter_city_showcase.yaml
forge3d render examples/winter_city_showcase.yaml north.png 1920 1200 --beauty --samples 4 --camera street
forge3d render examples/winter_city_showcase.yaml sheet.png 2240 1440 --diagnostic --label-page 1 --camera street
forge3d export examples/winter_city_showcase.yaml north.glb
forge3d preview --snapshot north.glb mural.png --camera postcard --mode albedo
```

The scene has 99 parts, 38,104 triangles, four named cameras and ten lights. The diagnostic JSON reports `label_pages`; increase `--label-page` to inspect the remaining labels. The albedo snapshot reads the exported textures through the Studio viewport without opening a window. For the original smaller street, use [winter_city_v08.yaml](examples/winter_city_v08.yaml).

The lit frame combines height-dependent fog and light shafts with a single indirect bounce, screen-space contact shadows, reflections and HDR glare. Occluded and off-screen contributions use a bounded voxel approximation. The GLB carries meshes, embedded maps, perspective cameras and punctual lights. Other viewers need not reproduce Forge's fog, reflections or post-processing.

For a smaller scene, run the following in a fresh directory with the binary on PATH. The [YAML example](crates/forge-agent/src/mcp/example.yaml) includes Euler XYZ degrees, bevels, sky, point/spot/directional lights, a named camera, a procedural snow shader and a projected mural. The last command replays the same operations over MCP and writes two PNGs and a GLB to a separate folder.

```sh
forge3d schema > recipe.schema.json
forge3d schema --format yaml-example > dusk.yaml
forge3d validate dusk.yaml
forge3d render dusk.yaml dusk.png 960 640 --beauty --camera street
forge3d render dusk.yaml sheet.png 1280 960 --diagnostic
forge3d export dusk.yaml dusk.glb
mkdir dusk-session
forge3d schema --format mcp-example | forge3d mcp dusk-session Dusk
```

The schema describes ordered **recipes**, not resolved meshes. Each `op` becomes the MCP tool name; pass the rest of that mapping as its arguments. See [exact YAML and MCP inputs](.agents/skills/forge3d-rs/SKILL.md). Geometry references, shader wiring and file access are checked at runtime. Review deep `overlap_warnings` separately from shallow `surface_contacts` (<5 mm); explicit parent/child joints and attached decorations are filtered.

## A smaller context for agents

```sh
forge3d schema --list
forge3d schema --op geo_node_graph --format yaml-example > parcel.yaml
forge3d validate --preflight parcel.yaml
forge3d schema --op physics_sim --format mcp-example
```

`schema --list` summarizes all 26 operations. Use `schema --op NAME` for the exact fields, profile and runnable example, or ask MCP for the `forge3d_recipe` prompt with `{"op":"physics_sim"}`. Preflight accepts `create_part`, `geo_node_graph`, `add_modifier`, `apply_modifier` and `physics_sim`. Check `transaction_triangles.status` for the separate QA limit. With an existing part named `parcel`, call `plan_scene_edit` with `{"preflight":{"op":"physics_sim","parts":["parcel"],"steps":40}}`. It estimates cost without allocating output geometry, stepping the solver or replacing an existing preview token. Review the returned limits rather than treating the estimate as success. Then preview `commands` and commit only the reviewed `planHash`.

For a small model context, launch `forge3d mcp --profile compact`. Eight tools cover discovery, inspection, transactional edits, rendering and export. Call `load_toolset` with `{"op":"create_part"}` for a read-only example; add `include_schema: true` for all fields. Review `example.commands` on a fresh scene before editing. Send `{"profile":"core"}` separately to switch back and relist. Profiles are discovery filters, not access controls.

For a short MCP overview, call `inspect_scene` with `{"view":"summary"}`. Follow `result.next.arguments` without changing the revision to page through parts. If an edit fails, run `forge3d validate --diagnostics scene.yaml` and look at `diagnostic.path` and `hint`. Review any `suggested_values` before trying them. If present, `diagnostic.suggested_patch` tests the original values before replacing them on a copy. Review and revalidate that copy. Forge3D never applies the patch for you.

To see a proposal before committing it, add `"review_only":true,"frame":"image"` to a `plan_scene_edit` request with `commands`. The reply includes a small CPU beauty PNG as an MCP image, not a file. A text-only client can use `"frame":"metrics"` to measure which parts are visible. Add `"focus_part":"tram"` to find which parts block the tram and how much of its in-frame silhouette is visible. See [visual review](crates/forge-cli/USAGE.md#review-an-image-without-writing-a-file).

Ask `propose_next_action` with `{"focus":"visibility","part":"tram"}` for a better existing camera angle before moving geometry. It returns a revision-guarded inspection, not an edit.

For exposure, try `propose_next_action` with `{"focus":"exposure","camera":"street","part":"tram","include_image":true}`. The CPU measures the visible part and checks a bounded exposure range. The returned action previews a comparison or inspects the current image without applying edits. The optional PNG in `content[1]` previews the selected exposure even if scene QA would block a plan. It never approves an edit.

The [hanging sleeve example](examples/hanging_sleeve.yaml) drives two cloth pins with a Bezier curve and drops a soft body. Its intentionally open cloth is not a printable solid: use `render` or `export` rather than expecting the watertightness gate to pass.

## A GLB through the pipeline

![Barramundi Fish import, repair, joint loops and motion](docs/assets/stage7_dirty_glb_gauntlet.png)

A deliberately damaged [Microsoft sample](NOTICE) went through repair, automatic joint loops, rigging and secondary motion. Retopology produced **1,942 quads in 2,316 faces**. The validated GLB holds one contact pose. Separate AV1 clips in MP4 and WebM carry 48 animated frames at 24 fps.

![Textured contact pose rendered offscreen on an RTX 4060](docs/assets/Stage7-Gauntlet-RTX4060.png)

### Windows reference measurements

NVIDIA GeForce RTX 4060 Laptop GPU · driver 610.88 · Vulkan. Both runs used the same 4,446-triangle fixture.

| Measurement | Original | Rebuild |
| --- | ---: | ---: |
| Offscreen 1600 × 1200 frame, wall time | 411.34 ms | 379.50 ms |
| MCP to viewport apply, p50 | 0.175 ms | 0.179 ms |
| MCP to viewport apply, p95 | 0.312 ms | 0.295 ms |
| Delivered part edits | 128/128 | 128/128 |

One frame per run, with CPU visibility and GPU WGSL shading. IPC measures headless application of serial 1 mm edits, excluding load, drawing and presentation. These are not FPS or screen latency figures.

## Connect an agent

Create a dedicated writable scene directory. Replace both absolute paths below for your system. Use `forge3d mcp` for batch work, not the live viewport.

**[Claude Desktop](https://modelcontextprotocol.io/docs/develop/connect-local-servers)** (`claude_desktop_config.json`) and **[Cursor](https://cursor.com/docs/mcp)** (`.cursor/mcp.json`) use this JSON. Merge the entry into any existing `mcpServers` object.

```json
{
  "mcpServers": {
    "forge3d": {
      "command": "C:/Forge3D-RS/target/release/forge3d.exe",
      "args": ["mcp", "C:/ForgeScenes", "Studio"]
    }
  }
}
```

**[Codex CLI](https://developers.openai.com/codex/mcp/)** uses TOML, not JSON. Run the command **or** add the table to `~/.codex/config.toml`.

```sh
codex mcp add forge3d -- "C:/Forge3D-RS/target/release/forge3d.exe" mcp "C:/ForgeScenes" Studio
```

```toml
[mcp_servers.forge3d]
command = "C:/Forge3D-RS/target/release/forge3d.exe"
args = ["mcp", "C:/ForgeScenes", "Studio"]
```

**[Generic stdio](https://modelcontextprotocol.io/specification/latest/basic/transports)**: use these launch fields in your client’s schema. Exchange one JSON-RPC message per line; keep stdout for MCP.

```json
{"command":"/opt/forge3d/bin/forge3d","args":["mcp","/srv/forge-scenes","Studio"]}
```

Try: *“Import lamp.glb, distinguish measured facts from inferred parts, and report the narrowest sampled wall. Do not edit the input.”*

[MIT OR Apache-2.0](LICENSE) · [Credits](NOTICE) · [Contributing](CONTRIBUTING.md) · [Security](SECURITY.md)
