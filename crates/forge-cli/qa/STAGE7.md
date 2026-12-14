# Stage 7 • MCP verification

## Weak-client replay

Use a fresh trace filename; an existing trace is never overwritten.

```sh
forge3d eval autopilot --seed 707 --trace recovery.jsonl > AutopilotBenchmarkReport.json
```

A report is a typed `forge_core::AutopilotBenchmarkReport`. Exit 0 requires `passed()`; timings are wall microseconds and vary. The 12 trials use four fault families, a seeded plate location and dimension, perturbation strength and chart selection. No live model or network is involved. This is **not** a general mesh-repair or arbitrary-model benchmark.

Each trace group contains the initial plate and revision; four pairs of literal JSON-RPC requests/responses through the stdio dispatcher (bad preview, suggestion, corrected preview, digest-only commit); then the final document and trial. The input work order's checks are enabled only by this benchmark. A regular MCP project does not silently acquire the plate's tolerance, coordinate envelope or seam rules. The digest covers authoring document and scene revision; it excludes the rejection itself. Recovery never trusts the claimed fault label. The measured scratch scene determines which constraint failed. The suggested action must be an actual planned scene edit; a preview or unchanged asset is not a recovery.

* Work order: the cap footprint must fit on the axis-aligned plate. Contact is tested from the two planar surfaces and horizontal separation, not just origins. For these axis-aligned orthogonal solids, minimum separation between opposite planes is exact minimum thickness. Penetration, clipping, closure and manifoldness remain subject to the regular transaction checks.
* For this test's linear procedural RGB texture, each atlas face encodes normalized local XYZ. The checker evaluates the original chart basis at the candidate UVs and compares corresponding seam corners. The largest absolute channel difference on a straight shared edge is attained at one of its endpoints. This test is not a raster-texture filtering certificate.
* The guard is opt-in, not a replacement for production mesh QA. Rejected edits never publish. The JSON-Lines stream includes measurements for rejected candidates as well as final QA.

## Live IPC

```sh
forge3d preview --live-headless gauntlet.glb < live-input.jsonl > live-output.jsonl
forge3d preview --live-bench gauntlet.glb
```

The headless command starts a viewport **replica process**, not a capture or GUI. For an intentional interactive session on a workstation use `--live` instead. MCP in live mode is newline-delimited on stdin/stdout. Keep stdin open while editing. Changes are in memory; these modes never overwrite the input GLB. The child endpoint is a pair of private inherited pipes and never a public listening socket. No MCP action can claim a viewport identity. One revision per mutation, maximum 4096 bytes per ingress frame, and up to 65,536 in-memory journal entries per session. Structural edits and legacy unscoped writes are refused live, including old plans. Only the viewport can explicitly unlock. A revision gap or full outbound channel triggers restoration from the unchanged source and verified commit journal. A closed peer is not silently recreated.

Example with an asset that supports painting (use actual revision, atlas size and locks returned by inspection):

```json
{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"inspect_spatial","arguments":{}}}
{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"apply_live_delta","arguments":{"delta":{"scene":1,"origin":"ai_core","base":0,"revision":1,"edit":{"type":"paint","layer":0,"rect":{"min":[1,1],"max":[3,3]},"linear_rgba":[0.07,0.4,0.2,1]}}}}}
```

The benchmark times 128 serial 1-mm part movements, first movement included. It measures from just before MCP request parsing to application in the viewport child using the same host's UNIX microseconds; the separately reported round trip includes receipt of the acknowledgement. This measures state transport and application, **not** drawing, presentation, load, shader startup or all possible mutation types. The maximum must be below 20,000 µs. Missing, unexpected or reordered acknowledgements fail the benchmark. The automated skinned-fixture test separately exercises actual bone transforms, mask boundaries, protected pixel values, stale and forged origins, unauthorized edits, human unlock and replay.
