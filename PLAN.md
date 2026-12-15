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

## Procedural geometry and simulation contracts

- Use `SceneEnvironment::fog_optical_depth` for both camera and light segments.
  `fog_base_height` is engine Y in metres, `fog_height_falloff` is inverse
  metres; zero falloff restores homogeneous fog. The brick scalar uses
  dominant-normal world projection, metric cell size and a mortar width
  strictly smaller than half the shorter side.
  Use `ShaderNodeGraph::validate_detailed()` for literal and socket failures
  before compiling a material. Mount its pointers under `/binding/graph`.
  A replacement node index is suggested only when exactly one producer
  has the required output type and is available to the consumer. Review
  the intended look before accepting a replacement.
- `validation_diagnostics` keeps direct joints and surface overlays connected
  without hiding sibling collisions. Shallow classification needs a separating
  translation below 5 mm, not just two nearby vertices: BVH support tests
  include skew edge pairs. On inconclusive dense edge sets keep the warning.
  Parent transforms are composed in double precision for reports. Keep
  submillimetre offsets local to a shared placement; fractional coordinates
  already rounded away in the f32 recipe cannot be recovered. The public
  `Obb` is still f32, but scene-wide broad and narrow tests never round-trip
  through it. Parentage and overlay roles do not bridge empty space.
  `diagnostics` remains the strict physical audit. Validate positions,
  topology and transforms even for isolated geometry, but create a triangle
  BVH only for parts reaching the narrow phase. A point outside all closed
  component bounds has zero winding; otherwise keep the signed sum over
  every shell so reversed cavity walls cancel. The read-only watertight
  check requires a single fan per welded vertex, opposite edge pairs and
  nonzero signed volume, not just an even number of incident faces.
- `GeoNodeGraph` is a producer-first list of up to 256 nodes and a zero-based
  output index. Every reference points backward. Primitive, modifier, boolean,
  transform, join, spline sweep and loft can feed a recursive transform rule,
  a seeded city grid, or slope/dihedral-filtered Poisson scatter on terrain.
  Seeds belong to nodes. Release intermediates after their final consumer;
  reject excessive fan-out and impossible packing instead of silently truncating.
  Joining concatenates shells, not a solid union. Keep a normal or UV channel
  only if every input supplies it.
  Sweep sections and loft rings close themselves: omit a repeated last
  sample. A lathe meridian includes the implicit radial end caps unless
  open. Reject crossings, reversals along the same edge and duplicate
  samples before building faces; a topologically closed star can still
  self-intersect. Check finite edges in 3D, not just their projection.
  Concave or collinear caps require ear clipping. From 256 corners a
  double-precision spatial index and blocker notifications preserve the
  first-valid-ear order without rescanning the entire ring at every step.
  Caps requiring clipping are limited to 4,096 points; strictly convex
  caps and interior loft rings do not use this budget. Preflight reports
  `primitive.clip_limit` or `graph.clip_limit` on the offending `profile`
  or `profiles/<index>`, not on the sweep path.
  A per-profile CPU budget of 16 million broad-phase visits covers all
  rings of a single loft. This does not test distant parts of a sweep or
  different rings against each other for global self-intersection.
  `Primitive::preflight_detailed()` and `Primitive::evaluate_detailed()`
  use the same checks for one shape; mount their paths under `/primitive`
  for a standalone creation command. Sample-count hints are optional
  replacements, not automatic edits. Recheck the rest of a recipe after
  changing tessellation, especially face or vertex selections.
  `Modifier::preflight_detailed(&mesh)` validates against the actual input
  and refines counts using its welded half-edges. Index edges by render
  vertices and faces by input polygon. An apparent UV seam is not an open
  boundary. Repeated region selections are idempotent; repeated weights
  for the same welded bevel edge are an error. `evaluate_detailed(&mesh)`
  returns a new mesh or a diagnostic under the same modifier-relative path.
  Mount these under `/modifier`. For arrays, check the raw copy budget
  (including six million corners) before placement. Resolve shared caps
  using exact world coordinates and opposite winding. A real source gives
  an exact remaining triangle count before emitting polygons. Abstract
  graph inputs, mirror clipping and normal splits may retain intervals.
  Extruded face regions may be separate but must not pinch together at
  a single vertex. For a short selection, a checked one-face bridge may
  be offered as a complete replacement array. Parallel boundary extrusion
  can suggest transverse offset components in metres. These fixes check
  the local defect, not every later intersection or modeling constraint.
  For small meshes (up to 16,384 corners, 64 corners per polygon and
  1,048,576 summed cubed polygon sizes), the lift trial streams the real
  cap and rim positions through ear clipping without storing output faces.
  On closed shells it also checks vertex collisions and signed volume.
  `modifier.extrusion_distance` may offer a smaller signed distance in
  metres after these checks. Large edits defer clipping to the builder.
  Inset, full and weighted bevel, and solidify inspect each offset edge.
  `modifier.clearance` can suggest a smaller signed value in metres after
  a second pass over all relevant edges. It is a local clearance check;
  it does not prove that unrelated regions will not intersect.
  Call `GeoNodeGraph::preflight_detailed` to check resource bounds before
  generating meshes. Its diagnostics carry a stable `code`, a JSON Pointer
  relative to the graph, a repair hint, and counts for exceeded budgets.
  Each `{min,max}` interval is exact when both ends match. Work units mean
  vertices plus polygon corners, not bytes or milliseconds. Unused producers
  still count. Deferred counts (CSG, clipping, normal splits) are refined as
  inputs become available; a forecast is not a topology or packing guarantee.
  `evaluate_detailed` preserves that diagnostic format through execution.
  For a transaction, pass its remaining triangle allowance to
  `Primitive::evaluate_bounded(limit)`, `GeoNodeGraph::evaluate_bounded(limit)`
  or `Modifier::evaluate_bounded(&mesh, limit)`. The inclusive limit applies
  only to the replacement or new result; exclude the old part when counting
  the rest of the scene. A proven excess rejects before construction. Check
  deferred sizes again on the finished mesh. `geometry.triangle_limit`
  points to the operation root, with a requested minimum and the allowance.
  Intermediate graph nodes still obey independent kernel work limits.
  Empty CSG is a graph error (the standalone boolean still allows empty sets).
  Scatter suggests a real face's angle ranges or a count reached within the
  smaller replay budget. A packed count is not a proof of maximum density.
  When offered, `suggested_values` maps graph-relative JSON Pointers to
  candidate replacements. Review them together and re-evaluate the full graph.
  `KernelDiagnostic::under` relocates both error and suggestion pointers.
  Repeat budgets use upper bounds through the failing node, preserving the
  longer grid axis. These edits cannot predict later nodes or packing success.
- `MeshletHierarchy` is a separate, render-only preprocessing path, not a
  replacement for editable topology. It accepts up to 8,388,608 input triangles
  subject to vertex and cluster budgets. Leaf clusters preserve fan triangles;
  coarser patches collapse to existing endpoints while protecting boundaries,
  sharp edges and split attributes. Select a complete cut with `select_lod`
  or a wgpu clip-space subset with `select_visible`. The camera must be in
  mesh space. Use zero pixel error for original detail. Only cull normal cones
  for one-sided materials. Rebuild after changing source geometry. Large
  builds use up to four concurrent workers, publishing patches in Morton
  order. Pass 1 to `build_with_workers` inside an existing worker pool.
  A preview with a triangle cap can reuse `MeshletSelector::default()` and
  call `select_lod(&tree, view, budget)`. The borrowed cluster IDs still
  address original render vertices through `global_triangles()`. Spend
  detail on the largest projected errors first, replacing entire patches.
  `target_met` reports whether the original view survived the limit.
  Below `tree.minimum_triangles()`, return the coarsest complete cut with
  `within_budget=false`; never cut a hole to claim a smaller count.
  For repeated CPU extraction, bind the source once with `materializer`.
  A changed source, duplicate cluster or mixed parent/descendant cut is an
  error. Partial visibility, including an empty subset, is valid.
- `simulate_scene_motion` stages 1–64 selected bodies for 1–4,096 steps within
  a shared work budget. Part vertices, transforms and animation channels use
  engine Y-up; gravity, initial velocity and reported motion use authored Z-up.
  Rest shapes exclude world translation. The solver uses a shared horizontal
  origin from the first canonical body; floor heights and report centers stay
  absolute. Parent composition and publication use double precision before
  converting back to f32 local transforms and mesh samples. For fine details
  far from zero, author positions relative to a nearby parent; the wire
  format cannot encode submillimetre changes to a distant absolute f32.
  `Scene::world_matrix_with_transform` previews one local edit in the exact
  matrix order used after publication. Use it for final floor checks: a
  precomposed parent can round differently with two or more ancestors.
  Mass is per body. Rigid parts need closed convex shells. Fast translating
  pairs use swept SAT in impact order; other pairs use discrete SAT with
  bottom-up support for stationary vertical loads. Increase substeps for
  angular motion. Optional static triangle proxies sweep supports
  through a BVH, not full moving-mesh CCD. The floor is always nonnegative.
  Cloth uses welded XPBD stretch, shear and bend links; a soft body additionally
  conserves volume per closed shell. Positive thickness enables swept
  vertex–triangle and nonparallel interior edge–edge checks between panels
  and for nonadjacent self-contacts. A single triangle BVH enumerates pairs;
  the solver isolates coplanarity roots, skips out-of-bounds crossings
  and distributes load using the first finite-feature impact.
  Exactly parallel segments and persistent coplanar sliding are not general
  edge CCD. Pins address original render vertices. Translation (m) and rotation (rad)
  curves drive rigid motion or pin positions about the initial center, never
  rest scale. No part is published on validation or solver failure.
  `preflight_scene_motion_detailed` stages the same body geometry and pin
  constraints without advancing time, creating the static collision BVH or
  editing the scene. It checks a static collider in the solver frame, including
  mirrored face winding and precision loss at large distances. Execution
  reuses the compact triangle list without building a sculpt vertex index.
  A diagnostic points into the original request, not the
  solver's sorted order. `minimum_work_units` includes mandatory particle
  probes, triangle-pair tree visits and grid walks. A static collider adds a
  root query per welded support or particle per pass. The solver clips lookups
  to the swept segment or local contact skin, charging all visited nodes and
  candidate triangles, even for overlapping surfaces with no resulting contact.
  `max_steps_before_contacts` is optimistic: reserve
  headroom for actual contacts, sweep iterations and BVH traversal. A suggested
  step count on a work-limit error is a shorter trial, not a guarantee. No
  step edit is offered if even one step exceeds the fixed budget.
  Use `simulate_scene_motion_detailed` to preserve preflight errors and
  locate simulation failures without preparing the request twice. It reports
  one-based steps and substeps, with zero-based pointers in caller order.
  Dynamic work errors can offer a shorter, already completed prefix.
  Reuse `CurveSampler` for repeated F-curve evaluation. Active Bezier
  spans validate handle order before simulation; a suggested JSON null
  restores the nominal handle without changing the key time or value.
  Time inversion uses span-local f64 coordinates. Simulation charges a
  binary lookup and the modifier walk per substep, not a full key scan.
- `auto_skin_parts` binds a selection in world space without replacing other
  assignments. `solve_ik_chains` seeds analytic/FABRIK chains and jointly
  refines up to 32 distinct effectors under joint limits. Inspect per-effector
  residuals and convergence. `sample_ik_clip_scene` applies authored curves,
  IK, contacts, then skinning. Choose dual quaternions for rigid joint matrices
  to avoid twist collapse; use linear blending for animated scale or shear.

### Reproducing kernel checks

```sh
cargo test --locked -p forge-core -p forge-geom
cargo clippy --locked -p forge-core -p forge-geom --all-targets -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --locked -p forge-core -p forge-geom --no-deps
cargo test --release --locked -p forge-geom --test atlas --test sculpt --test voxel -- --ignored --nocapture
cargo run --release --locked -p forge-geom --example kernel_bench
cargo run --release --locked -p forge-geom --example meshlet_bench -- 1024
cargo run --release --locked -p forge-geom --example collider_bench
```

The first example measures contact diagnostics, a 4,096-point cog sweep,
graph replay, pinned cloth, 4,096-key playback and shared-joint IK.
The second builds 2,097,152 terrain triangles and measures preprocessing and
cut selection separately. The third compares static proxy setup and 64
stationary steps on a grid and on coincident triangles. Append `-- --stress`
to that command to verify a dynamic work-limit failure, atomic rollback and
replay of the suggested prefix. The optional probe intentionally exhausts
the entire solver budget and can take minutes. None of these examples measure
drawing, GPU frame rate, export, or CLI cold start. Measure those separately.
