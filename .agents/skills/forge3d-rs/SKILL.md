---
name: forge3d-rs
description: Use Forge3D-RS for 3D modeling, retopology, sculpting, layered 3D painting, procedural WGSL shaders, rigging, physics animation, or validated GLB export via Rust, CLI and MCP.
---

# Forge3D-RS v0.7.0

## Standard AI agent workflow

1. **Choose a session.** Start `forge3d mcp <existing-directory> <scene-name>` on a private working copy. Initialize MCP, call `tools/list`, then `load_toolset` with `{"profile":"core"}`. Relist tools on each profile change. Profiles filter discovery, not permissions. Use relative, non-hidden paths under the session root.
2. **Establish scale.** Work right-handed in metres, +Y up, CCW exterior. On GLB import, separate `ImportedAssetReport` facts (bounds, topology, skins and clips) from inferred joint tags. Keep the original rig. Place Sketch3D guides or block out closed, named volumes; align sockets before bevels. Reproject guides and rebuild UVs and weights if retopology changes indices.
3. **Measure before committing.** Check bounds and manifold status with scene inspection. Use `inspect_spatial` for surface hits, section cuts and `measure_clearance`. Its 96 wall samples are not a global minimum. Check hinge clearance at rest and at extremes. Preview `plan_scene_edit` with 1–24 `commands`; review intersections, floor and topology. Only commit with `{"planHash":"…"}` from that revision. A rejected batch leaves the scene unchanged. Reinspect, then use `propose_next_action` as a suggestion, never an automatic retry.
4. **Refine by profile.** In `sculpt`, mask features and add detail on separate layers. In `paint`, unwrap and bake first, import the textured GLB, then project `paint_stroke_3d` in rest-space metres. Compare a seam-crossing stroke with its layer hidden and visible. In `rig_anim`, block Stepped keys before fitting Bezier handles. Test foot plants, overshoot and contact between keyframes.
5. **Inspect the result.** Switch to `render_qa`. Review AgX studio, front, side and topology views; inspect close-ups and a motion strip or decoded video. Check the silhouette, seams, contacts and temporal continuity. Export to a new file with `export_model` or `export_painted_glb`. Reopen it, verify expected clips and materials, then run Khronos glTF-Validator on those exact bytes. Resolve warnings and errors before release.

## Working systems map

| System | Use and limits |
| --- | --- |
| Geometry | Pure-Rust B-Mesh-style polygon editing uses half-edges. Keep Bevel, Solidify, Mirror, Array, Catmull-Clark and weighted normals in the non-destructive modifier stack. Connect parts with sockets. |
| Sculpt and retopology | BVH raycasts, local Dyntopo, masks and sculpt layers. Rust `sketch_to_mesh` creates watertight ribbons and tubes. Auto-Retopology places joint loops; Barramundi Fish yielded 1,942/2,316 quads (83.85%), not a universal ratio. |
| Surface | GPU 3D paint, stencils, Smudge, Multiply, Overlay, SoftLight and directional bristles. Inspect padded 2K albedo, roughness, metallic, tangent normal, AO and curvature maps. |
| Shaders | Build a typed Rust `ShaderNodeGraph` in dependency order: Noise, Voronoi or CurvaturePointiness → ColorRamp → PrincipledBSDF. Validate before compiling to WGSL. SSS is approximate; glass refracts the environment. `WorldLightPath` separates HDRI lighting from the camera backdrop. |
| Motion | Auto-rig, IK/FK, F-curves and spring cloth/strap simulation. Convert engine `(x,y,z)` to authored Z-up `(x,-z,y)`. Test 0 mm floor locks only during planted intervals; check the proxy collider independently. Rust exports AV1 in MP4 or WebM. |
| Viewport | Headless Vulkan uses CPU coverage and GPU shading; interactive Studio is separate. Windows MCP-to-apply p50 was 0.179 ms for 128 part edits, excluding drawing and presentation. |

For live editing, use `forge3d preview --live asset.glb` only for an intended desktop session, or `--live-headless` without a window. Keep stdio open. Read `inspect_spatial {}` for `live.revision` and human overrides. Send `apply_live_delta` only against that revision. Never bypass `PinnedBonePose` or `ProtectedPaintMask`. On conflict, reread state. Edits are in memory; author structural changes offline.

Repository examples: [paint](../../../docs/assets/helio_v2_satin_macro.png) · [topology and motion](../../../docs/assets/stage7_dirty_glb_gauntlet.png) · [Vulkan frame](../../../docs/assets/Stage7-Gauntlet-RTX4060.png).
