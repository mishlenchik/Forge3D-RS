---
name: forge3d-rs
description: Use Forge3D-RS for 3D modeling, retopology, sculpting, layered 3D painting, procedural WGSL shaders, rigging, physics animation, or validated GLB export via Rust, CLI and MCP.
---

# Forge3D-RS v0.8.0

## Standard AI agent workflow

1. **Choose a session.** Start `forge3d mcp <existing-directory> <scene-name>` on a private working copy. Initialize MCP, call `tools/list`, then `load_toolset` with `{"profile":"core"}`. Relist tools on each profile change. Profiles filter discovery, not permissions. Use relative, non-hidden paths under the session root.
2. **Establish scale.** Work right-handed in metres, +Y up, CCW exterior. On GLB import, separate `ImportedAssetReport` facts (bounds, topology, skins and clips) from inferred joint tags. Keep the original rig. Place Sketch3D guides or block out closed, named volumes; align sockets before bevels. Reproject guides and rebuild UVs and weights if retopology changes indices.
3. **Measure before committing.** Check bounds and manifold status with scene inspection. Use `inspect_spatial` for surface hits, section cuts and `measure_clearance`. Its 96 wall samples are not a global minimum. Check hinge clearance at rest and at extremes. Preview `plan_scene_edit` with 1–24 `commands`; review intersections, floor and topology. Only commit with `{"planHash":"…"}` from that revision. A rejected batch leaves the scene unchanged. Reinspect, then use `propose_next_action` as a suggestion, never an automatic retry.
4. **Refine by profile.** In `sculpt`, mask features and add detail on separate layers. In `paint`, unwrap and bake first, import the textured GLB, then project `paint_stroke_3d` in rest-space metres. Compare a seam-crossing stroke with its layer hidden and visible. In `rig_anim`, block Stepped keys before fitting Bezier handles. Test foot plants, overshoot and contact between keyframes.
5. **Inspect the result.** Switch to `render_qa`. Review AgX studio, front, side and topology views; inspect close-ups and a motion strip or decoded video. Check the silhouette, seams, contacts and temporal continuity. Export to a new file with `export_model` or `export_painted_glb`. Reopen it, verify expected clips and materials, then run Khronos glTF-Validator on those exact bytes. Resolve warnings and errors before release.

## Author a scene without reading Rust

Generate a complete YAML recipe, its Draft 2020-12 schema, and the same example as executable MCP JSON lines. Run from a fresh directory with `forge3d` on PATH. The CLI examples below use a POSIX shell and a separate empty MCP output directory.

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

The last command creates `dusk-beauty.png`, `dusk-diagnostic.png` and `dusk.glb` in that session. For an individual YAML command, move `op` to MCP `params.name` and pass the remaining fields as `params.arguments`. Keep order. For example:

```yaml
- op: set_camera
  camera: {name: street, position: [0, 1.5, 4.5], target: [0, 1, 0], fov_deg: 39}
```

```json
{"jsonrpc":"2.0","id":41,"method":"tools/call","params":{"name":"set_camera","arguments":{"camera":{"name":"street","position":[0,1.5,4.5],"target":[0,1,0],"fov_deg":39}}}}
```

- `create_part.transform` / `transform_part.transform`: use `rotation_deg: [0, -12, 0]` in fixed XYZ order **or** a quaternion, not both. Set a part's `label` for readable callouts. Use `parent` only for real hierarchy. For attached decoration, use `contact_role: surface_attached` or `surface_attached: true`. Contacts shallower than 5 mm appear in `surface_contacts`, not `overlap_warnings`. Do not mask structural penetrations. Rig and transaction audits stay conservative.
- `set_environment.environment`: linear `sky_color` and optional `sky_top`, exposure in stops, fog density in inverse metres. Use `hdri_preset: studio7` or a local lat-long PNG via `hdri_path`, not both. `add_light.light`: unique name and `kind: point|spot|directional`. HDR `material.emissive` above 1 produces bloom. Add a real lamp for cast light. `set_camera.camera` replaces the same name. Use `focal_distance` and `aperture` (diameter) in metres for focus blur. Use `render_preview` with `{"path":"view.png","beauty":true,"camera":"street"}` in `render_qa`; omit `beauty` for diagnostics.
- `assign_shader_graph.binding`: choose `part` or `material`, then `graph`. Sockets are `{constant: 0.8}`, `{constant: [1, 1, 1]}` or `{node: 0}` referring to earlier producers. `surface` points to the final BSDF. Part bindings override material bindings.
- `apply_decal.decal`: give `target` and `face` (e.g. `pos_z`), normalized bottom-left `center` and `size`, then one `pattern` (rings, snowflakes, stripes, stencil) or local `image` (still PNG). For a stencil, supply equal-width `stencil` rows of `#` and `.`. Paths are relative to the recipe or MCP root. Use `face: uv` only on UV-mapped meshes.

The repository example is `examples/winter_city_v08.yaml`. Use camera `street` and the same validate/render/export sequence. Internal studies live under `forge3d bench --help`.

## Working systems map

| System | Use and limits |
| --- | --- |
| Geometry | Pure-Rust B-Mesh-style polygon editing uses half-edges. Keep Bevel, Solidify, Mirror, Array, Catmull-Clark and weighted normals in the non-destructive modifier stack. Connect parts with sockets. |
| Sculpt and retopology | BVH raycasts, local Dyntopo, masks and sculpt layers. Rust `sketch_to_mesh` creates watertight ribbons and tubes. Auto-Retopology places joint loops; Barramundi Fish yielded 1,942/2,316 quads (83.85%), not a universal ratio. |
| Surface | GPU 3D paint, stencils, Smudge, Multiply, Overlay, SoftLight and directional bristles. Inspect padded 2K albedo, roughness, metallic, tangent normal, AO and curvature maps. |
| Shaders | Bind a typed `ShaderNodeGraph` using `assign_shader_graph` in dependency order: Noise, Voronoi or CurvaturePointiness → ColorRamp → PrincipledBSDF. Validate before compiling to WGSL. SSS is approximate; glass refracts the environment. `WorldLightPath` separates HDRI lighting from the camera backdrop. |
| Motion | Auto-rig, IK/FK, F-curves and spring cloth/strap simulation. Convert engine `(x,y,z)` to authored Z-up `(x,-z,y)`. Test 0 mm floor locks only during planted intervals; check the proxy collider independently. Rust exports AV1 in MP4 or WebM. |
| Viewport | Headless Vulkan uses CPU coverage and GPU shading; interactive Studio is separate. Windows MCP-to-apply p50 was 0.179 ms for 128 part edits, excluding drawing and presentation. |

For live editing, use `forge3d preview --live asset.glb` only for an intended desktop session, or `--live-headless` without a window. Keep stdio open. Read `inspect_spatial {}` for `live.revision` and human overrides. Send `apply_live_delta` only against that revision. Never bypass `PinnedBonePose` or `ProtectedPaintMask`. On conflict, reread state. Edits are in memory; author structural changes offline.

Repository examples: [paint](../../../docs/assets/helio_v2_satin_macro.png) · [topology and motion](../../../docs/assets/stage7_dirty_glb_gauntlet.png) · [Vulkan frame](../../../docs/assets/Stage7-Gauntlet-RTX4060.png).
