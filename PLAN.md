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
