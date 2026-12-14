# Rig and release probes
```sh
forge3d bench helio-v2 out --preview-only
forge3d bench helio-v2 out                  # complete render/export and raw diagnostics
forge3d bench helio-v2 out --no-render      # quicker geometric checks and animated GLB only
forge3d rig_auto_bind in.json bound.json
forge3d pose_set bound.json pose.json posed.json dual_quaternion
forge3d pose_clearance_audit bound.json pose.json dual_quaternion reviewed_options.json
python3 crates/forge-cli/qa/doctor_benchmark.py path/to/release/forge3d doctor_21_runs.json
forge3d doctor --filesystem           # explicit real-disk companion and GLB I/O check
forge3d doctor --gpu                  # shader device dispatch and reference readback
```
A rig input is a JSON `RigDocument` with a rest `scene`, valid parent-before-child
`skeleton.bones`, and optional rigid authoring assignments and `clips`. Pose JSON
maps a bone name to a unit quaternion `[x,y,z,w]` in bind-local space. Omit a bone
to keep its rest delta identity. Euler and swing/twist constraints are checked
by the geometry layer.

`reviewed_options.json` is optional and only carries physically intentional
contacts, e.g. `{"intentional_pairs":[["pin","socket"]]}`. Each named pair is
still measured and appears in the output. Clearance is not a signed penetration
depth; an overlap reports zero clearance. Positive values are triangle-surface
gaps. Near-touching pairs at the stated 0.01 mm tolerance and non-incident
same-part triangle contacts fail the audit unless an interpart pair was explicitly
reviewed, and reviewed pairs are never allowed positive-volume penetration. Intrapart testing excludes adjacency (the faces share welded vertices);
it isn't a generic fold-over/certified manifold proof nor a swept-motion test. For proven rigidly posed parts, same-part distances are invariant and evaluated in rest to prevent rotation-dependent tessellation artifacts. Interpart distances always use actual posed geometry.
The maximum and dynamic poses in the demo are discrete independent checks.

The complete demo's JSON preserves both deterministic area-stratified thickness
and a full per-triangle sampling pass. Both report missed rays; a pass is never
inferred from a clean presentation render. The per-pose audit leaves the animated
GLB export intact even when acceptance fails, for debugging, with explicit flags.

Default doctor avoids synchronous temporary-path work. It still exercises the
same real glTF and GLB encoders/decoders in memory, MCP line protocol/schema checks,
and CPU studio shading. `--filesystem` additionally verifies actual companion
file I/O. `--gpu` visits the shader adapter path; neither optional mode is
included in the five-millisecond wall-time target.

## Stage 5: surface pipeline

```bash
forge3d bench surface-study output/surface-2k 2048 --preview-only
forge3d bench surface-study output/surface-2k 2048
forge3d bench surface-study output/surface-4k 4096
NODE_PATH=/path/to/node_modules \
  node crates/forge-io/qa/validate_baked_glb.cjs output/surface-2k/surface_study.glb output/surface-2k/khronos.json 2048
forge3d bench gpu-smoke output/native_gpu_frame.png
```

The coupon fuses a chamfered hard-surface plate and organic sphere, cuts a real bore, unwraps
the resulting mesh and bakes PNG maps plus a textured GLB. Preview-only renders the
geometry before the texture bake. The bake is an off-screen wgpu compute operation.
A software WGPU adapter on CI is reported as such. The separate native smoke
requires a hardware adapter and does not use a CPU fallback; Windows does not open a
window, use browser automation or capture the screen. `doctor` without flags is
still the CPU-only startup probe.

A UV seam creates new vertex IDs, not in-place edits to the original mesh or rig.
Do not attach pre-unwrap weights to a seam-duplicated mesh without remapping them
through `UvAtlas.source_vertices`. Voxel operations approximate input geometry at
the specified cell size and are not a substitute for precision BSP on mechanical
dimensions. Increase resolution (smaller cells) deliberately within the cell budget.
