# Forge3D command line and authoring protocol

```sh
cargo build --release
target/release/forge3d version
target/release/forge3d inspect crates/forge-cli/examples/studio-lamp.yaml
target/release/forge3d export crates/forge-cli/examples/studio-lamp.yaml lamp.glb
target/release/forge3d render crates/forge-cli/examples/studio-lamp.yaml lamp.png 1800 1200
target/release/forge3d preview lamp.glb
python3 crates/forge-cli/examples/mcp_lamp.py target/release/forge3d output
```

The CLI can read a resolved Forge3D Scene JSON/YAML file, a recipe with `name` and an ordered `commands` array, or a supported interchange asset selected by extension. `forge3d run recipe.yaml resolved.json` writes the editable scene. `forge3d validate` treats an empty or non-watertight scene as a nonzero exit code; deep interpenetrations are listed in `overlap_warnings`; shallow contacts (<5 mm) are reported separately in `surface_contacts`.

Run `forge3d schema` for the complete Draft 2020-12 recipe schema or `forge3d schema --format yaml-example` for a runnable recipe. Use `render <input.yaml> <output.png> --beauty --camera street` for a clean frame or `--diagnostic` for four views. Each command is a mapping tagged by `op`, for example: `create_part`, `transform_part`, `apply_modifier`, `boolean_op`, `set_material`, `checkpoint`, `rollback`. Primitives, modifiers and placements are tagged by `type`. See the example for JSON/YAML-compatible command structure, and request MCP `tools/list` for schema. Coordinates are right-handed and Y-up. TRS translation, rotation (`rotation_deg` fixed XYZ or `rotation` [x,y,z,w] quaternion), and scale are relative to parent; placement is evaluated in world space. Transform fields default to identity as a replacement; placement-only leaves other fields unchanged. Direct children move with a transformed parent. `flush_with` solves exact support contact from projected world triangles, `snap_to_surface` casts to actual target triangles, and `mirror_across` reflects geometry across a world axis plane. A failed edit leaves the scene untouched.

MCP uses one UTF-8 JSON-RPC message per line, no stdout progress logs, and standard initialize / initialized notification / tools/list / tools/call. Start it with `forge3d mcp [--profile NAME] OUTPUT_DIRECTORY [SCENE_NAME]`; the directory must exist. Output paths are relative to it, cannot escape via symlinks or traversal, and only allowed mesh/image extensions are accepted. Full scene-edit results, including tool execution errors, include triangle count, world-space bounding box, watertight status and deep overlap pairs in `structuredContent.telemetry`. Read-only cost queries, discovery and live sync omit this full telemetry. Potential floating parts and disconnected assemblies are also listed. Overlap warnings exclude declared parent/child and attached parts and are capped at 128. Use the conservative pose audit for engineering checks. `checkpoint` saves an in-memory revision (up to 128); `rollback` restores a named revision. Use CLI `--no-default-features` at build time to omit the optional GUI:

```sh
cargo build --release -p forge-cli --no-default-features
```

## Agent discovery and read-only cost checks

For short contexts, launch `forge3d mcp --profile compact`. The initial list has eight tools: load_toolset, inspect_scene, inspect_spatial, get_changes_since, propose_next_action, plan_scene_edit, render_preview and export_model. Default is still `core`; `paint`, `sculpt`, `rig_anim` and `render_qa` can also be selected at startup. Profiles filter discovery, **not** access. A live session keeps its independent restrictions.

- `load_toolset {"op":"create_part"}` returns a small read-only reference with prerequisites in `result.example.commands`. Add `"include_schema":true` for the same exact command schema as `forge3d schema --op create_part`. Lookup does not run commands, cancel plans, inspect assets, change profiles or send a change notification.
- On an empty scene, inspect `{"view":"summary"}`, then send `example.commands` to `plan_scene_edit` along with `if_revision` and `review_only:true` to review a candidate. Normal QA still applies. Checkpoints and rollbacks are direct history tools, not transaction commands.
- `load_toolset {"profile":"core"}` switches the advertised list. After a change expect one `notifications/tools/list_changed` and repeat `tools/list`. Profile selection and command lookup are separate requests.

Start with `forge3d schema --list`, then use `schema --op <name>` for just one JSON Schema and its example. `--format yaml-example` emits a runnable recipe; `--format mcp-example` emits newline-delimited requests including prerequisites. In MCP, `prompts/get` with `name: forge3d_recipe` returns the same catalog; add `arguments: {op: ...}` for one entry. `load_toolset` filters discovery, not permissions.

```sh
forge3d schema --op geo_node_graph --format yaml-example > parcel.yaml
forge3d validate --preflight parcel.yaml
printf '%s\n' '{"op":"physics_sim","parts":["parcel"],"steps":40}' > fall.json
forge3d validate --preflight fall.json --scene parcel.yaml
```

The command file accepts one tagged command or a one-command YAML/JSON recipe (4 MiB maximum). Only an explicit `--scene` is evaluated to build context. Physics checks transformed meshes, colliders and pins without advancing time. Geometry estimates count generated vertices and polygon corners without materializing meshes. Bounds can be conservative, deferred geometry may still fail and contacts can raise simulation cost.

Use `create_part` for a standalone primitive, `geo_node_graph` for a procedural graph, `add_modifier` or `apply_modifier` for an existing part, and `physics_sim` for an existing selection. Modifier previews use the current evaluated mesh. `estimate.stack.before` and `after` distinguish appending an editable stage from baking and clearing the stack. A YAML/JSON recipe passed to `--scene` retains its live modifier stack for the estimate; an exported mesh is already baked. For geometry, read `result.estimate.output`: each count has inclusive `min` and `max` (equal means exact). Vertices include UV and normal splits, and corners count polygon indices. A budget fix can satisfy the kernel but still exceed the scene-wide transaction limit. Check `result.transaction_triangles.status`: `over_limit` cannot fit a plan, `uncertain` spans the limit, and `within_limit` only certifies this one count. Use lower tessellation or fewer instances before requesting a full review.

Transactions check the 350,000-triangle QA limit after **every** command. For a primitive, graph or modifier, a proven lower bound above the remaining allowance returns `geometry.triangle_limit` before expansion. The diagnostic's `limit` is this output's allowance, excluding only geometry that stays in the scene. Replacing a mesh frees its old triangle count. An uncertain estimate is not an automatic failure: the actual result is checked too. Standalone recipe execution and direct tools retain their separate kernel limits.

For an existing part, an `array` modifier preflight examines the actual transformed positions before emitting faces. Read `result.estimate.array`: `copies` includes the original, `raw_triangles` counts all copies before joining, and `removed_cap_triangles` counts triangles removed at identical opposing faces. For example, three 1 m cubes with `offset: [1, 0, 0]` have 36 raw triangles and 28 remaining. A 2 m offset leaves 36. For radial arrays, `step_degrees` is the total sweep divided by count (a full 4-copy turn uses 90° steps). Use a centre away from the source and enough space between copies. A graph preflight without an evaluated input can still return a range.

When a shader socket refers to a missing, later or incompatible node, `diagnostic.path` points to the exact reference. A `suggested_values` entry can identify the only compatible earlier producer. Check its artistic intent before replaying: node indices are zero-based and relative to that graph.

Use the equivalent MCP call against the active scene. Omit `--scene`; MCP does not read a base file. A cost query never issues or invalidates `planHash`.

```json
{"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"plan_scene_edit","arguments":{"preflight":{"op":"physics_sim","parts":["parcel"],"steps":40}}}}
```

Inspect `structuredContent.result.estimate` on success or `structuredContent.diagnostic` on failure. The JSON Pointer identifies the rejected field (e.g. `/preflight/parts/0`); check `code`, `hint` and optional `requested`/`limit`. CLI failures print the diagnostic as JSON on stdout and exit nonzero. To preview actual edits, send `commands` instead. Review the edits, QA and optional `auto_fix` adjustments, then submit the exact token alone as `{"planHash":"…"}`. No file exports are allowed inside the transaction.

### Inspect a large scene without filling the context

Pass these argument objects to `inspect_scene`. Full detail, sockets and QA are still available with `{}` in a regular session. Compact views omit telemetry and QA, and never change a pending edit.

- `{"view":"summary"}`: counts, camera names, scene revision and a link to the first page. Set `include_bounds` to measure the scene's world-space bounding box in metres.
- `{"view":"parts","id_prefix":"tower","limit":8,"include_bounds":true}`: IDs, hierarchy, materials, triangles and optional world bounds. Filters `id_prefix`, `material` and `parent` all have to match. Material and parent filters use exact names and IDs. Display labels may be shortened; IDs are exact.
- For the next page, repeat `result.next.name` with `result.next.arguments` unchanged until `next` is absent. Expect up to 12 rows by default (maximum 32); a 3 KiB row budget can end the page sooner. The offset is a scene index, not a count of matches. On `inspect.stale_revision` discard older pages and start again. In live mode use `inspect_spatial` to check human locks before edits.

### Locate a recipe error

Run `forge3d validate --diagnostics scene.yaml` to execute and validate the entire recipe in memory. On failure, parse the JSON on stdout even though the command exits nonzero. The CLI returns `diagnostic`; an MCP error returns `structuredContent.diagnostic`. Read `code`, `message` and `hint`. A JSON Pointer in `path` starts at the document root or the MCP arguments object. For example, `/commands/1/graph/nodes/0/primitive/size` means the first node in the **second** command. The optional `command` number is one-based. An empty pointer refers to the whole input.

When present, `suggested_values` maps pointers to proposed replacements. Check the change against the intended design, edit a copy, then validate or preflight again. Neither an error nor its suggested values apply an edit.

For compact, explicit numeric fields, `diagnostic.suggested_patch` also provides an optional JSON Patch (RFC 6902). For example, a unit box with a 1 m bevel in the second command can produce:

```json
[
  {"op":"test","path":"/commands/1/modifier/width","value":1},
  {"op":"replace","path":"/commands/1/modifier/width","value":0.25}
]
```

Review the design change first. Run the patch on a private copy of the **same parsed input** (MCP: the arguments, not the JSON-RPC envelope). All tests precede all replacements. If any test fails, discard the patch and diagnose the current input again. A replacement may be an entire face selection or JSON `null` for a curve handle; do not turn it into a deletion. The guards cover those values only, not a reordered scene or changed revision. Validate the result again or submit it with `review_only:true` and the original `if_revision`. Do not pass a patch as a command or plan token.

Forge3D does not apply suggestions. Patches are omitted for missing, overlapping or unsupported targets, arrays longer than 64 numbers, more than four changes, payloads over 4 KiB, and recipe files over 4 MiB. Local fixes need not resolve the next validation error.

For example, a 1 m bevel on a 1 m cube collapses the edges. A standalone modifier preflight can inspect the current faces, so `modifier.clearance` may suggest `{"/preflight/modifier/width":0.25}` **in metres**. In a procedural graph the new faces do not exist at preflight time. Use a read-only review to evaluate them: look for `graph.modifier_clearance` and a path such as `/commands/0/graph/nodes/1/modifier/width`. Apply the proposed number to a copy of that exact request only if the smaller bevel suits the design. Review it again before asking for a commit token.

### Repair a curve without replacing keyframes

A `physics_sim` binding uses absolute `[seconds,value]` pairs for its Bézier handles. Keep times ordered between the segment's two key times. The following pair goes backwards from 0.95 s to 0.05 s:

```json
[{"time_s":0,"value":0,"interpolation":"bezier","out_handle":[0.95,0]},{"time_s":1,"value":1,"in_handle":[0.05,1]}]
```

For `simulation.invalid_curve`, inspect `suggested_values`. A proposed `null` resets just the indicated handle to automatic interpolation. Replace that field's value with JSON `null` or omit the field. Never drop the key itself or rewrite times without checking animation intent. Repeat the preflight, preview and inspect motion before committing. For a complete example, see [Hanging sleeve](../../examples/hanging_sleeve.yaml).

### Compare alternatives without replacing an approved plan

1. Read `inspect_scene` with `{"view":"summary"}` and save its integer `revision`.
2. In `plan_scene_edit`, set `if_revision` to that value and `review_only` to `true`. For example, in a new session:

```json
{"commands":[{"op":"create_part","id":"block","primitive":{"type":"box","size":[1,1,1]},"transform":{"translation":[0,0.5,0]}}],"if_revision":0,"review_only":true}
```

3. Compare `result.candidate` (bounds and counts), `qa`, `critique` and `planned_adjustments`. This evaluates the real commands, unlike a cost estimate. It cannot publish a scene, issue a token or invalidate another plan. On a QA refusal, inspect `diagnostic.qa`: counts cover all detected failures, with up to four examples per category. On `transaction.stale_revision`, inspect again and reassess the proposed edit instead of incrementing the revision yourself.
4. Send the chosen commands with the same `if_revision` and no `review_only` flag to request a new plan. An ordinary preview replaces the pending plan. Review its exact result, then send only `{"planHash":"…"}`. A token is single-use, and no other field is accepted on commit.

Image-backed plans include a content check for every distinct decal and environment image referenced by the candidate, including unchanged parts. `result.checked_assets` reports file count and encoded bytes, not private paths. Limit: 128 files, 64 MiB per file, 128 MiB combined. A geometry-only `review_only` neither reads image bytes nor creates a token. If the file changes or vanishes before commit, `transaction.asset_changed` leaves the scene untouched and consumes the token. Restore or update the image and review a new plan. Committing does not embed or freeze files for later renders.

Render to a different PNG from every sky or mural source. `asset.output_conflict` means the destination is still used by the scene. If an image disappears between edits, MCP rejects a new frame or glTF export with `frame.asset`. Restore the file under the session root, then retry.

### Review an image without writing a file

Add `"frame":"image"` to a `plan_scene_edit` preview to see the candidate **after** any reviewed adjustments. Keep `"review_only":true` while comparing alternatives. Use `"frame":"metrics"` instead for a text-only client. To inspect the current scene, pass these arguments to `inspect_scene`:

```json
{"view":"frame","camera":"street","aspect_ratio":1.6,"include_image":true}
```

Omit `camera` to use the first camera or automatic framing. Omit `include_image` for measurements only. Use `if_revision` to guard an inspection. Read `structuredContent.result.frame`; an optional PNG is the separate MCP image in `content[1]`. It is never repeated in the JSON or written by this call.

To see **why** a part is missing, add `"focus_part":"tram"` to either frame request. `frame.focus` compares its isolated silhouette on the same lens with front-most pixels in the full scene, without changing camera fit or RGB. Check `projected_pixels`, `visible_pixels`, `visible_fraction_in_frame` and the three largest `blockers`. A null fraction means no pixel was sampled, not that the part is hidden. `outside_frame`, `behind_camera`, `not_sampled` and exact lost depth ties are separate cases. The denominator excludes off-screen pixels; check `touches_edge` and try another camera before moving geometry.

To choose an existing view without moving the subject, ask `propose_next_action` for `{"focus":"visibility","part":"tram","camera":"street","aspect_ratio":1.6}`. It measures the baseline first, then authored lenses in order (up to eight views, at most 1.4 million source triangles across them). With no authored camera, it uses the automatic fit. The score rewards visible pixels and visible fraction, penalizing silhouettes at the frame edge. Ties keep the first tested view. If no view sees the part, it suggests inspecting the largest projected silhouette. Read `result.visibility`, then call `result.tool` with the returned `arguments` unchanged to request that actual image. Its revision guard rejects stale advice. The comparison itself uses geometry only: no image access, shading, pending plan or edit.

To meter a view, call `propose_next_action` with `{"focus":"exposure","camera":"street","aspect_ratio":1.6,"part":"tram","include_image":true}`. Omit `part` for all visible geometry, never sky. This reads referenced images and makes one bounded CPU Beauty pass. If at least 32 pixels are visible and the median is extreme or ≥20% of pixels are nearly black or white, it tries offsets of ±1, ±2 and ±4 stops in memory. Each trial reuses the original linear radiance and reapplies AgX and the same lens blur. The score first reduces near-black/near-white pixels, then favors a median within 55–200 (display RGB8 luma). A candidate cannot increase the extreme fraction over all visible geometry by more than five percentage points.

With `include_image:true` the same pass also returns the selected image in `content[1]`, or the current view when there is no improvement. See `result.exposure.image_exposure` and `image_content_index`. This only compares tones. It never authorizes a command or bypasses floor, self-contact or other strict geometry checks. On an architectural scene a below-ground foundation can block a transaction even when scene validation has zero overlap warnings; the PNG remains available for visual review. Omit `include_image` for text-only clients.

Compare `result.exposure.baseline` and `selected`. The suggested action is a revision-guarded `plan_scene_edit` with `review_only:true` and `frame:"image"`, or an inspection if the proposal would not help. It never changes the current scene or pending plan. Respect artistic intent, especially intentionally black surfaces and light emitters. Recheck the actual returned image and `frame.focus_luma8` (omitted if invisible) or `frame.foreground_luma8` before requesting a new plan token.

The probe renders a deterministic, single-sample **CPU beauty** frame with a 256-pixel long side. It accepts at most 4,096 parts and 350,000 triangles. Visibility counts the front-most rasterized surface at each pixel centre. A tiny, transparent or occluded object may not be represented accurately. `bounds_xywh_px` starts at the upper left; `centroid_uv` and `coverage` are normalized to the image. Only geometry pixels contribute to the display luma percentiles. Flags are prompts for inspection, not automatic defects:

- `no_visible_geometry`: verify camera position and target before changing lights.
- `small_projection` (under 2% coverage) or `touches_frame`: compare a closer or wider view. Intended close-ups and ground planes often touch an edge.
- `dark_shadows` or `bright_highlights`: at least 20% of geometry pixels are at or below 5 or at or above 250 on the 0–255 luma scale. `narrow_tone_range` means the 5th and 95th percentiles differ by fewer than 16 levels. Check intent before changing exposure.

Always inspect a full-resolution render before delivery.

## Lights, effects and output

- Use `set_environment` for sky, relative HDRI and height fog. Fog density is specified at `fog_base_height` and falls exponentially with `fog_height_falloff` per metre above it. `add_light` supports point, directional and spot lights. `set_camera` uses a named perspective camera.
- `set_environment` accepts one source: `hdri_preset: studio7` (alias: `studio`) or `hdri_path` pointing to a local lat-long Radiance HDR (`.hdr`) or still PNG. Convert OpenEXR before using it. Paths resolve under the recipe directory or MCP root. The 128×64 lighting dome is filtered in linear light using solid-angle weights when downsampling. CPU and WGSL use the same bilinear, seam-wrapped longitude and clamped poles. Small, bright sources contribute energy even between output samples. Diffuse lighting uses a degree-two cosine convolution. Rough reflections blend the filtered map with its broad response, not a full GGX integral. At most one intense, compact source is split out for a directional PCF shadow; this does not add a light to the exported scene. A dark HDRI no longer triggers a synthetic studio lamp.
- `apply_decal` projects an image or a built-in pattern without a second coplanar mesh. Use `assign_shader_graph` for procedural material graphs. A `brick` node samples the dominant world-normal projection and outputs zero at mortar joints.
- Reuse a PNG path across decals. One render or glTF bake shares its decoded pixels, and the next job reloads it. Still PNGs only, up to 4096×4096 and 64 MiB each. Per job: 128 distinct PNGs, 128 MiB of PNG input and 128 MiB of decoded RGBA. A PNG sky counts toward the render budget.
- `render --beauty --samples 4` supersamples at twice each dimension (up to 3 MP output); `--samples 1` requests a single sample. For the default diagnostic sheet use `--label-page N` (one-based) and read `label_pages` from the result. In MCP, set `beauty: true` with `samples: 4` or pass `label_page` to `render_preview`.
- To jump to a specific label without rendering each page, run `render examples/winter_city_showcase.yaml labels.png 2240 1440 --camera street --label-part tram` or call `render_preview` with `label_part:"tram"`. Use an exact visible part ID instead of `label_page`. The regular `label_page` and `label_pages` response fields remain. `label_focus.last_page` covers a long caption continued on later pages. `part_anchor_px`, `leader_anchor_px` and `label_left_center_px` are in whole-sheet pixels, top-left origin. A shared caption has `visible_instances > 1`; `leader_part` identifies the representative. A hidden part does not select a sibling and never replaces an output. Try `propose_next_action` with `focus:"visibility"` for another angle.
- To save a specific **authoring revision**, take `inspect_scene` → `result.revision` and pass it as `if_revision` to `render_preview` or `render_closeup`. Stale calls fail before resolving assets, destinations or targets. Check the latest parts and camera before retrying; do not substitute the current revision automatically. Guarded replies include top-level `revision`, `scene_mutated:false` and `qa_checked:false` instead of legacy telemetry. This guard does not version pose, section or external files, and a successful request still writes its PNG. Omit `if_revision` for the regular response.
- For a low-cost composition pass, use `render scene.yaml thumb.png 256 160 --beauty --samples 1` or `render_preview` with `beauty: true`. Beauty accepts ≥64×64; diagnostic sheets and closeups need ≥640×480. CLI/MCP limit both sides to 4096 and output to 12 MP (3 MP at four samples). An invalid extent is rejected before rendering. Inspect `diagnostic.path` and review `suggested_values` together; avoid changing `samples` if an exact sampling contract matters. Successful MCP preview and closeup responses identify the backend that finished the frame.
- In `render_qa`, `render_painted_preview` follows the diagnostic bounds above. A `render_animation_strip` uses 2–12 strictly increasing `times_s`, 96–1600 pixels per frame side (default 512×384), 30 MP across all frames. A 12×1600×1600 request exceeds that budget: retry at 1581×1581. `render.strip_time` pinpoints the first invalid index. Validate before adding `include_frames: true`; published files require unused output names.
- `forge3d preview --snapshot scene.glb albedo.png --camera postcard --mode albedo` checks embedded GLB maps headlessly. It uses the [viewport](../forge-viewer/README.md), not the lit renderer. `forge3d bench --help` lists development-only studies.
- Add `--triangle-budget 32000` for an opt-in meshlet preview. Read `lod.selected_triangles`, `minimum_triangles`, `within_budget` and `target_met`. A low budget never drops parts to make the number fit. Omit the flag for exact visual QA.

## Measuring the CLI and MCP separately

- `forge3d bench startup` measures 21 fresh processes each for `doctor`, `--help`, `--version`, and `schema --list`, in that order. It checks real responses, including both interchange formats. JSON includes raw nanoseconds, first run, median, 95th percentile and binary SHA-256. Includes process exit and output capture. No discarded starts and no OS cache flush, so this is not a cold boot. Use `bench startup --enforce` to fail after reporting if debug assertions are enabled or the median `doctor` wall time is at least 5 ms. Ordinary `doctor` can overlap the independent in-memory GLB/glTF round trips with the MCP check. When `concurrent_probes` is true their individual elapsed times must not be added. Restricted hosts fall back to serial checks; `--filesystem` and `--gpu` are always serial.
- `forge3d bench review-plan` measures an existing in-process MCP session with a sphere and 23 environment edits in one read-only batch. Each of two scenes has one warmup and five measured requests. The check covers parsing, geometry, QA and serialization, not process creation or interprocess transport. Results must match byte for byte and the live revision must stay zero.

## Hard-surface workflows

```sh
target/release/forge3d doctor
FORGE_RENDER_BACKEND=wgpu target/release/forge3d doctor --gpu
python3 crates/forge-cli/examples/mcp_industrial_lamp.py target/release/forge3d output --write-recipe output/lamp.json
target/release/forge3d inspect output/lamp.json
```

The industrial lamp demo writes `lamp_final.glb`, `lamp_diagnostic_4view.png` and `lamp_qa.json` through real MCP calls. Its optional `lamp.json` captures the same declarative edit sequence for reproducible rebuilds. `doctor` uses an actual lightweight CPU shader packet, the real MCP dispatcher/schemas, and GLB/glTF exporter/importer round trips. `doctor --gpu` also probes the adapter, dispatch and readback; it can legitimately take longer than 50 ms or report CPU fallback. The JSON reports measured elapsed time and whether the latency target was reached, not a guarantee for other computers.

- `add_modifier` appends to a live per-part stack and evaluates from its preserved base mesh. `remove_modifier` and `move_modifier` edit that stack with zero-based indices. Failed edits roll back atomically; checkpoints preserve both geometry and authoring metadata. Legacy `apply_modifier` and an in-place Boolean bake the evaluated geometry and clear the applicable stack. Mesh export and resolved Scene JSON bake final geometry; keep the original recipe for live-stack editing.
- `set_socket` records a finite part-local position and optional unit direction under a name. Built-ins `top`, `bottom`, `front`, `back`, `left`, `right` and `center` come from evaluated geometry; `inspect_scene` returns world socket positions. `attach_part` moves a child socket to the target socket without rotation or implicit reparenting. Set the part's `parent` at creation when the connection should move as an assembly.
- New presets: `anodized_aluminum`, `brushed_steel`, `matte_powdercoat`, `warm_brass`, `frosted_acrylic`, and `emissive_led`. Previous names remain valid.
- Full scene-edit results include `qa_diagnostics` with bounding box in metres and centimetres, triangle/quad budgets, watertight and non-manifold counts, and suggested commands for floating/clipping candidates. These suggestions are not automatically applied: intentional fastener fits and articulated joints may overlap.

## AI sculpting and spatial workflow

```sh
forge3d skill
forge3d bench demo-owl output
forge3d inspect output/hybrid_hero_recipe.json
forge3d render_closeup output/hybrid_hero.glb cranium matcap_terracotta_clay closeup.png
```

The demo is a Rust MCP client wired into the binary, and it needs no external interpreter. It requests the workflow prompt, uses real ray hits for sculpting, creates articulated hardware, checks the pose, and writes the final GLB, diagnostic sheet, MatCap and AgX close-ups, exact replayable JSON recipe and spatial observation report. Use `--no-render` for geometry-only smoke checks.

MCP `initialize` exposes the same instructions as the CLI. Fetch `forge3d_sculpt_and_build_guide` with `prompts/get`. Detailed tool/input JSON schemas are in `tools/list`.

- Sculpt strokes and stamps accept world coordinates by default, projected rays or UV, or `space: "local"` for model-space positions. World radius on a non-uniform scale is conservatively converted using its smallest axis, with a warning that falloff is elliptical. Mirror/radial axes are local. UV strokes need valid UVs.
- Use `manage_mask_region` to define a named subset by world box, vertex IDs, or mask threshold. Activating it adds or replaces protected vertices. Restrict a brush's `region` to paint only a named subset; a named region and a painted mask are separate concepts.
- `inspect_spatial` distinguishes exact triangle ray hits, exact mesh-to-mesh surface separation, and **sampled** wall thickness (exact hit distances on chosen rays, not a proof of global minimum). Its section result includes closed contours, metric area including holes, and reflected-boundary sample deviation. Use `render_preview` with `use_last_section: true` to overlay a section in the diagnostic sheet.
- All committed MCP edits increment a revision and return a geometry delta. `get_changes_since` reads the last 96 reports with explicit history-truncation detection. Displacement counts are for matched vertices; re-indexed topology is flagged separately. Wall minima are sampled, and are absent when the scope or opposing surface cannot be measured.
- Author joints on a real scene parent/child pair; `pose_joint` uses a rest definition and absolute bounded degrees requests. GLB/glTF preserve the posed hierarchy, joint metadata and linked sculpt state; preserve the authoring recipe to recover custom socket definitions for future re-posing. OBJ/STL are evaluated-mesh-only.
- Use `render_closeup` to frame a part, named region, joint or last stroke. Compare-before uses one common camera; use the last stroke target to compare its pre-edit geometry rather than unrelated later operations.

## Final Stage 5 HELIO v2 textures

On a cloud or development host with WGPU, create a fresh directory and reproducibly
rebuild the approved 607-chart HELIO atlas, bake its per-face materials at 2048²
with 64 ambient-occlusion samples, and export the embedded PBR rig:

```sh
forge3d bench helio-pbr output-helio
forge3d bench textured-preview presentation.png --input output-helio/helio_v2_textured.glb
```

The bake records validated UV statistics, exact artifact SHA-256 hashes, and the
actual adapter. The camera uses the GLB's validated presentation key at
`idle_and_scan` 1.65 s; the GLB also retains its playable rig/animation. Cloud
preview may use a disclosed **software WGPU** adapter and is not native GPU
evidence.

For Windows hardware evidence, run the headless native command on the RTX 4060
host through the no-window wrapper, not through the interactive viewer:

```text
forge3d.exe bench gpu-smoke frame.png --input output-helio/helio_v2_textured.glb
```

The command requires the discrete NVIDIA RTX 4060 or Laptop GPU on Vulkan or
DX12, rejects fallback adapters, and refuses to declare success without the
embedded 2K maps and pose. Its JSON ties the executable, GLB bytes consumed,
and PNG produced together using SHA-256. The non-textured `gpu-smoke frame.png`
remains available for legacy device diagnostics but is not Stage 5 release
evidence. New outputs never overwrite existing files.
