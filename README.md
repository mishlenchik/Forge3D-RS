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

From the repository root, run `forge3d validate examples/winter_city_v08.yaml`, then `forge3d render examples/winter_city_v08.yaml city.png 1600 1000 --beauty --camera street`. Omit `--beauty` for the four-panel sheet. Internal fixtures are under `forge3d bench --help`.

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
