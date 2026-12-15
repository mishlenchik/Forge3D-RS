---
name: forge3d-rs
description: Use Forge3D-RS for 3D modeling, retopology, sculpting, layered 3D painting, procedural WGSL shaders, rigging, physics animation, or validated GLB export via Rust, CLI and MCP.
---

# Forge3D-RS v0.8.0

## Standard AI agent workflow

1. **Choose a session.** Start `forge3d mcp <existing-directory> <scene-name>` on a private working copy. Initialize MCP and call `tools/list`. Default `core`; for a small context start with `--profile compact` (eight tools). Call `load_toolset` with `{"op":"create_part"}` for a read-only example or add `include_schema:true` for exact fields. Start from a fresh session, review `example.commands` via `plan_scene_edit` with `review_only:true`; do not put checkpoints or rollbacks inside plans. Pass `{"profile":"core"}` separately to change discovery and relist after a change. Profiles do not change permissions. Use relative, non-hidden paths under the session root.
2. **Establish scale.** Work right-handed in metres, +Y up, CCW exterior. On GLB import, separate `ImportedAssetReport` facts (bounds, topology, skins and clips) from inferred joint tags. Keep the original rig. Place Sketch3D guides or block out closed, named volumes; align sockets before bevels. Reproject guides and rebuild UVs and weights if retopology changes indices.
3. **Measure before committing.** Check bounds and manifold status with scene inspection. Use `inspect_spatial` for surface hits, section cuts and `measure_clearance`. Its 96 wall samples are not a global minimum. Check hinge clearance at rest and at extremes. Preview `plan_scene_edit` with 1–24 `commands`; review intersections, floor and topology. Only commit with `{"planHash":"…"}` from that revision. A rejected batch leaves the scene unchanged. Reinspect, then use `propose_next_action` as a suggestion, never an automatic retry.
4. **Refine by profile.** In `sculpt`, mask features and add detail on separate layers. In `paint`, unwrap and bake first, import the textured GLB, then project `paint_stroke_3d` in rest-space metres. Compare a seam-crossing stroke with its layer hidden and visible. In `rig_anim`, block Stepped keys before fitting Bezier handles. Test foot plants, overshoot and contact between keyframes.
5. **Inspect the result.** Switch to `render_qa`. Review AgX studio, front, side and topology views; inspect close-ups and a motion strip or decoded video. Check the silhouette, seams, contacts and temporal continuity. Export to a new file with `export_model` or `export_painted_glb`. Reopen it, verify expected clips and materials, then run Khronos glTF-Validator on those exact bytes. Resolve warnings and errors before release.

## Author a scene without reading Rust

For small contexts, start with `forge3d schema --list`. Select one command with `forge3d schema --op physics_sim`. Add `--format yaml-example` for a runnable scene or `--format mcp-example` for calls in a **fresh** session. These focused examples create no files. MCP `prompts/get` with `{"name":"forge3d_recipe"}` returns the same catalog. Add `"arguments":{"op":"physics_sim"}` to see prerequisites and an example call without running it.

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
- `set_environment.environment`: linear `sky_color` and optional `sky_top`, exposure in stops, fog density in inverse metres. Use `hdri_preset: studio7` or a local lat-long Radiance HDR (`.hdr`) or still PNG (`.png`) via `hdri_path`, not both. `add_light.light`: unique name and `kind: point|spot|directional`. HDR `material.emissive` above 1 produces bloom. Add a real lamp for cast light. `set_camera.camera` replaces the same name. Use `focal_distance` and `aperture` (diameter) in metres for focus blur. Use `render_preview` with `{"path":"view.png","beauty":true,"camera":"street"}` in `render_qa`; omit `beauty` for diagnostics.
- `assign_shader_graph.binding`: choose `part` or `material`, then `graph`. Sockets are `{constant: 0.8}`, `{constant: [1, 1, 1]}` or `{node: 0}` referring to earlier producers. `surface` points to the final BSDF. Part bindings override material bindings.
- `apply_decal.decal`: give `target` and `face` (e.g. `pos_z`), normalized bottom-left `center` and `size`, then one `pattern` (rings, snowflakes, stripes, stencil) or local `image` (still PNG). For a stencil, supply equal-width `stencil` rows of `#` and `.`. Paths are relative to the recipe or MCP root. Use `face: uv` only on UV-mapped meshes.

- `geo_node_graph`: supply an `id` and `graph: {nodes: [...], output: 0}`. Use 1–256 nodes and reference earlier indices. Node types: `primitive`, `transform`, `modifier`, `boolean`, `join`, `spline_sweep`, `loft`, `recursive`, `city`, `terrain` and `scatter`. Scatter emits instances only; join the source back in to retain it. Set a seed for repeatable layouts.
- `physics_sim`: give `parts` (1 kg each) **or** `bodies` (`rigid`, `cloth`, `soft_body`), plus `steps`. Use 1–64 bodies and 1–4096 steps; work budgets also apply. Use closed convex shapes for moving rigid bodies. An optional `collider` names a static mesh. State vectors and `floor_z_m` follow simulation Z-up. Translation and rotation curve bindings use engine world Y-up, in metres and radians respectively. Bound rigid parts become kinematic. Cloth drives require pins. The pose is baked into the scene, not saved as a timeline. See `examples/hanging_sleeve.yaml`.
- For snow, feed `noise` to a color ramp. For running-bond masonry use `{type: brick, size_m: [0.376, 0.174], mortar_m: 0.016, seed: 411}`. The scalar is zero at a joint and 0.72–1 inside a brick. Projection uses the dominant world normal. Mortar must be less than half the shorter side. Height fog uses `fog_density` at world Y=`fog_base_height`, decaying upward with `fog_height_falloff` per metre.
- Before an expensive `create_part`, `geo_node_graph`, `add_modifier`, `apply_modifier` or `physics_sim`, pass **only** `{"preflight":{"op":"physics_sim","parts":["parcel"],"steps":40}}` to `plan_scene_edit`, substituting one tagged command. The parcel must already exist. Read `result.estimate` or `diagnostic.{code,path,hint}`. Check `result.transaction_triangles.status` separately: reduce detail if `over_limit`; `uncertain` needs evaluation. These are cost bounds, not QA; no output mesh, solver steps or plan token. CLI: `forge3d validate --preflight command.yaml [--scene base.yaml]`. The command file accepts a tagged object or a one-command recipe. Only an explicitly supplied base is evaluated.
- In an `array` modifier, `count` includes the original. An optional `axis` rotates each successive instance by `angle_degrees / count` before adding the linear offset. For an existing part, inspect `estimate.array.removed_cap_triangles` to distinguish joined from separate copies. A rejected `modifier.array_layout` needs a different offset or rotation, not another subdivision.
- For a large scene, call `inspect_scene` with `{"view":"summary"}` or `{"view":"parts","id_prefix":"tower","limit":8,"include_bounds":true}`. Exact `parent` and `material` filters are optional. Follow `result.next.arguments` unchanged until `next` is absent. On `inspect.stale_revision`, discard stale pages and restart. Compact pages omit QA. Use `{}` for full detail in a regular session; check human locks via `inspect_spatial` in live mode.
- Measure the current frame with `inspect_scene` and `{"view":"frame","camera":"street","aspect_ratio":1.6,"include_image":true}`. Omit `camera` for automatic choice and `include_image` for text only. For a candidate add `"frame":"metrics"` or `"frame":"image"` to a commands preview. See `result.frame`; optional image is MCP `content[1]`. The CPU probe (256 px long side) measures front-most geometry and display luma. Flags are cues, not proof. Check a full render before delivery.
- Add `"focus_part":"tram"` to either frame request for that exact part ID. Read `frame.focus.state`, `blockers`, `touches_edge` and `visible_fraction_in_frame` (null = no samples). Compare another camera before moving anything. A part outside the frame is not necessarily occluded.
- To find a clearer existing angle, call `propose_next_action` with `{"focus":"visibility","part":"tram","camera":"street","aspect_ratio":1.6}`. Up to eight lenses are compared by geometry, not exposure. Execute the returned `inspect_scene` arguments unchanged to see the selected view; compare again if the revision changed.
- To check very dark or bright subjects, call `propose_next_action` with `{"focus":"exposure","camera":"street","part":"tram","include_image":true}`. Omit part to meter all visible geometry. Compare `result.exposure.baseline` and `selected`; the selected PNG in `content[1]` is not QA approval. Never publish without approval. An ordinary frame includes `focus_luma8` only for a visible focus part.
- Compare alternatives in `plan_scene_edit` with `{"commands":[…],"if_revision":N,"review_only":true}` where `N` is the revision from `inspect_scene`. This runs candidate QA but does not replace a pending plan. Check `result.candidate`, `critique`, `planned_adjustments`, and `diagnostic.qa` on refusal. On a stale revision inspect again. For a token, send the chosen commands without `review_only`, then check the exact preview before submitting only `planHash`.
- Plans check referenced image contents, including images already in the candidate scene. On `transaction.asset_changed`, preview the commands again, review the updated frame and use only the new token. Inspect `result.checked_assets` for distinct files and encoded bytes.
- Run `forge3d validate --diagnostics scene.yaml` for machine-readable errors. Parse stdout even on a nonzero exit. Read `diagnostic.code`, `path` and `hint` (MCP: under `structuredContent`). JSON Pointer indices are zero-based, relative to the document or MCP arguments. The optional `command` number is one-based. Review any `suggested_values` by pointer, then revalidate the edited copy. Do not silently apply suggestions. If present, review `suggested_patch` against a copy of the exact parsed input: check every `test` before any `replace`, then re-run validation or `review_only`. This guards the targeted values, not the whole document or revision.
- `propose_next_action` accepts `focus` values `visual`, `lighting`, `framing`, `composition` and `wall_thickness` in addition to geometry, paint and animation. Pass `camera`, `part`, `aspect_ratio` and `min_wall_m` as needed. These estimates use scene data, not image recognition. To preview bounded repairs, pass `auto_fix: true` with `commands` to `plan_scene_edit`. Review the suggested changes and remaining warnings before sending **only** `planHash`. Always inspect an actual render before delivery.
- For cleaner edges, use `render_preview` with `beauty: true, samples: 4` (at most 3 MP output) or `--beauty --samples 4`. Choose `samples: 1` for fast iteration. With diagnostics, use one-based `label_page` and read `label_pages`, or specify `label_part` instead to jump to an exact visible ID. `label_focus` identifies shared labels, the leader and the last continuation page. Overlay requests use the default diagnostic view.
- Pass the `inspect_scene` revision as `if_revision` to `render_preview` or `render_closeup` for a compact reply without QA. On `render.stale_revision` nothing is written: inspect again, then confirm your target. The guard covers authoring edits, not pose, section or external file changes.

The full reference is `examples/winter_city_showcase.yaml`. Validate it, render `street` in beauty and diagnostic modes, export `city.glb`, then check `forge3d preview --snapshot city.glb mural.png --camera postcard --mode albedo`. That last command reads the exported embedded maps through the Studio rasterizer without opening a window. It is not a replacement for the lit beauty frame. For the original street use `examples/winter_city_v08.yaml`. Internal studies live under `forge3d bench --help`.

## Working systems map

| System | Use and limits |
| --- | --- |
| Geometry | Pure-Rust B-Mesh-style polygon editing uses half-edges. Keep Bevel, Solidify, Mirror, Array, Catmull-Clark and weighted normals in the non-destructive modifier stack. Connect parts with sockets. |
| Sculpt and retopology | BVH raycasts, local Dyntopo, masks and sculpt layers. Rust `sketch_to_mesh` creates watertight ribbons and tubes. Auto-Retopology places joint loops; Barramundi Fish yielded 1,942/2,316 quads (83.85%), not a universal ratio. |
| Surface | GPU 3D paint, stencils, Smudge, Multiply, Overlay, SoftLight and directional bristles. Inspect padded 2K albedo, roughness, metallic, tangent normal, AO and curvature maps. |
| Shaders | Bind a typed `ShaderNodeGraph` using `assign_shader_graph` in dependency order: Noise, Brick, Voronoi or CurvaturePointiness → ColorRamp → PrincipledBSDF. Validate before compiling to WGSL. SSS is approximate; glass refracts the environment. `WorldLightPath` separates HDRI lighting from the camera backdrop. |
| Motion | Auto-rig, IK/FK, F-curves and spring cloth/strap simulation. Convert engine `(x,y,z)` to authored Z-up `(x,-z,y)`. Test 0 mm floor locks only during planted intervals; check the proxy collider independently. Rust exports AV1 in MP4 or WebM. |
| Viewport | Headless Vulkan uses CPU coverage and GPU shading; interactive Studio is separate. Windows MCP-to-apply p50 was 0.179 ms for 128 part edits, excluding drawing and presentation. |

For live editing, use `forge3d preview --live asset.glb` only for an intended desktop session, or `--live-headless` without a window. Keep stdio open. Read `inspect_spatial {}` for `live.revision` and human overrides. Send `apply_live_delta` only against that revision. Never bypass `PinnedBonePose` or `ProtectedPaintMask`. On conflict, reread state. Edits are in memory; author structural changes offline.

Repository examples: [paint](../../../docs/assets/helio_v2_satin_macro.png) · [topology and motion](../../../docs/assets/stage7_dirty_glb_gauntlet.png) · [Vulkan frame](../../../docs/assets/Stage7-Gauntlet-RTX4060.png).
