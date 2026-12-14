# Stage 6 checkpoint workflow (no release packaging)

The engine is Rust. Optional external verification is PowerShell for hidden Windows child launches and the 21-process wall-clock measurement, and Khronos glTF-Validator for interoperability.

```text
forge3d bench analyze-imported input.glb ImportedAssetReport.json
forge3d bench retopo-compare input.glb new-retopo-proof [--part <id>]
forge3d bench stage6-checkpoint helio_v2_textured.glb new-cloud-proof
forge3d bench stage6-rtx helio_v2_textured.glb new-native-proof
```

All are file-only. The Windows benchmark uses the strict RTX route; it will not substitute an iGPU, a 4060 Ti, CPU, or llvmpipe for the requested NVIDIA RTX 4060. The native proof launcher is `forge-viewer/windows-stage6-checkpoint.ps1` and records executable/input SHA-256 and child output. The scene and original GLB do not change in the checkpoint run. Painted Helio and the six-frame Kestrel timing experiment are distinct outputs.

For Linux control, use `python3 crates/forge-cli/qa/doctor_benchmark.py <binary> <proof.json>` after compute jobs are idle. The external runner launches 21 independent processes with the standard arguments, does not warm up/discard measurements/flush caches, and reports outer wall versus in-process measurements. Physical OS page-cache coldness is not implied. The standard CLI itself also offers explicit deeper filesystem and adapter probes, which are not mixed into the default benchmark.

## MCP setup

Discovery profiles specify which schemas are advertised, not an authorization boundary: existing integrations holding a previous tool name can continue to invoke it. Ask `tools/list` after `load_toolset` changes the profile. Ready profiles have stable schema order and emit `notifications/tools/list_changed` after the transition only. Local input/output sandbox restrictions are identical across profiles.

- **Geometry:** `import_asset {"path":"asset.glb"}`, then inspect facts vs tentative semantic tags. `auto_retopology` writes a new scene JSON instead of altering the imported asset.
- **Guarded transform:** `plan_scene_edit {"commands":[{"op":"transform_part","id":"foot","transform":{"translation":[0,0.08,0]}}]}` checks exact vertices against the Y-up floor and scene collision/closed topology. Successful preview returns an exact session/revision-bound `planHash`. Send only `{"planHash":"<returned hash>"}` to commit. Separate direct tools remain useful for deliberately open sketches; the transaction is deliberately conservative and rejects non-incident self-contacts and boundary edges. A failed preview or commit publishes nothing.
- **Paint:** choose Paint profile, import the existing atlas GLB, and supply a layer (unique ID) and typed rest-surface samples from the scene. Existing imported layer images are preserved, can have opacity/visibility edited, and new strokes are added under different IDs. Render a preview, then export a new `.glb` path, retaining the native skin and clips. Color layer storage is sRGB; input brush colors are linear. Previews require complete matching PBR maps, tangent and UV channels. Live MCP painting currently replays the bounded stack from immutable base; renderer per-stroke timings exclude that setup and atlas prepass.
- **Animation:** an existing standard glTF animation can be sampled directly by qualified name and measured times. A newly authored clip can use Stepped or Bezier curves and explicit contact intervals. The strip previews the floor constraint together with the curve; GLB retains original authored curve metadata and standard sampled channels, not solver-live IK/floor controls. Imported rendering can be scrubbed in the viewer. `propose_next_action` reports a suggested exact call; it never performs one.

QA reports and benchmark paths refer to checkpoint outputs only. Do not create a Stage 6 release package until the person has visually accepted the four checkpoint items.
