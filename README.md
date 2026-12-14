# Forge3D-RS · v0.7.0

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
