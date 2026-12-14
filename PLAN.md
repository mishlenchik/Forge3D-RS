# Architecture and contracts

Forge3D-RS is an independent Rust implementation. [sculta](https://github.com/wrong-nebula/sculta) informed the headless CLI/MCP design; do not copy upstream code.

| Crate | Responsibility |
| --- | --- |
| `forge-core` | Shared documents, transforms, rig, shader, paint, physics and live-sync contracts |
| `forge-geom` | Half-edge topology, modifiers, sculpting, UVs, retopology, skinning and simulation |
| `forge-render` | Studio diagnostics, PBR maps, stroke projection, shader generation and AV1 |
| `forge-io` | Asset interchange, GLB skins, clips, textures and document preservation |
| `forge-agent` | Scene sessions, MCP schemas, guarded edits, guidance and fault injection |
| `forge-cli` | `forge3d` commands, process boundaries and live IPC |
| `forge-viewer` | Native viewport, local overrides, replay and reload |

## Invariants

- Keep engine and glTF coordinates right-handed, +Y up, in metres. Wind exterior faces counterclockwise. Use parent-local transforms and stable part IDs. Convert to Z-up explicitly at the authored animation boundary.
- Keep source facts separate from semantic guesses. A sampled wall thickness is not proof of the global minimum. Do not reuse vertex-indexed attributes after changing topology without transferring or rebuilding them.
- Publish a guarded edit only from its reviewed revision and digest. Reject stale revisions and respect human paint and pose locks. Keep the source GLB immutable during live edits.
- Validate the exported bytes rather than an earlier preview. Separate visual review from structural checks; distinguish IPC timing from drawing and display latency.

## v0.8.0 · Declarative studio

- Keep scene inputs in forge-core: optional environment, named lights and cameras, ordered surface decals and validated graph bindings. Call `Scene::validate_declarative` at transaction boundaries. A part binding overrides a material binding.
- Accept a quaternion **or** `rotation_deg` (fixed X then Y then Z), canonicalizing to a quaternion at load. Linear RGB, exposure in stops, vertical FOV in degrees and metres remain common across render and export.
- Use local-face normalized UVs (origin bottom left) for murals, with one PNG or one procedural pattern per decal. Keep paint on the target surface; do not add coplanar geometry.
- Separate intentional attachment and shallow contacts (<5 mm) from genuine overlaps. Keep four-view diagnostics distinct from clean camera renders. Verify Winter City on CPU and native Vulkan, check exported GLB and inspect both outputs before publication.
