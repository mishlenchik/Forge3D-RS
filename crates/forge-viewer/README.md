# Forge3D native preview

`forge3d preview model.glb` (or a scene JSON file) opens the optional winit/egui studio viewport. Linux needs a graphical X11 session or XWayland; headless modeling and diagnostic rendering do not need a window. The CLI can omit the viewer with `--no-default-features`.

Drag to orbit, right-drag or middle-drag to pan, and scroll to zoom. Use the top bar to switch between Beauty AgX, Cavity Clay, Curvature, depth-tested Wireframe and AOV passes. Click a part in the scene tree to inspect and highlight it. **Frame all** recenters the camera; **Frame selected** or **F** focuses the selected part. With **Live reload** enabled, an atomic replacement of the source file refreshes geometry, materials and scene tree while keeping the camera. A temporarily invalid file leaves the last valid scene visible and reports the parse error. Use **Reload** after editing just an external glTF buffer or MTL.

The viewport employs a bounded software rasterizer for scene shading and presents it in the native egui window using OpenGL. It is separate from the high-resolution diagnostic renderer. The in-memory viewport and egui draw tests do not require a native display.

Use **Detail** to choose a triangle budget while orbiting in Beauty or Wireframe. The first reduced view builds a meshlet hierarchy, then camera moves reuse it. The status bar shows how many triangles were selected, including the complete minimum when a budget is too small. This display-only option starts off. It never replaces authored geometry. Diagnostic passes, clip playback, bone pinning and paint protection use original triangles. Reloads and accepted changes discard the old hierarchy.

## Live editing and headless passes

`forge3d preview --live model.glb` opens a Studio replica over private pipes. Keep stdin open for the MCP authority. The viewport signals readiness only after native initialization; an unavailable display is an error, not a successful start. `preview --live-headless` replays the same protocol without a window. `preview --live-bench` measures delivery and application, not frame rate or display latency.

Use **Cameras** to recall an authored lens or store up to 16 session-local views. Bookmarks preserve the target, orbit, distance and vertical field of view; they do not rewrite the model. **Play** loops the selected clip locally. A pinned bone pose survives playback and a protected paint region remains a viewport-only tint. Mutations are applied only after the authority acknowledges the edit. Per-primitive embedded UV0 PNG materials are read-only, not one shared editable atlas.

```sh
forge3d preview --snapshot north.glb mural.png --mode albedo --camera postcard
```

The 1280×800 snapshot uses the named GLB camera, otherwise the first lens or a fit view. Modes: `beauty`, `clay`, `wireframe`, `curvature`, `albedo`, `normal`, `depth`, `roughness`, `metallic`, `occlusion`, `emission`. Depth is displayed as white near the eye, mid-grey at the target and black by twice the target distance. Emission uses the display transform. These are inspection images, not HDR passes. Use `forge3d render … --beauty` for scene lights, volumetric fog, bloom and indirect lighting.

For a lighter snapshot use `--triangle-budget 32000`. The cut uses the selected lens and original vertex indices, including seams, normals and atlas UVs. Every part reserves its minimum before the remaining budget is divided across refinable meshes. The JSON `lod` object reports source, minimum and selected triangle counts. If even a complete minimum is too large, `within_budget` is false; the snapshot includes that minimum rather than silently omitting objects. `target_met` indicates full original detail. No simplification is written to the model or used for export or physics. Omit the flag for an exact snapshot.

## Sculpt inspection

When opening SculptDocument JSON or a Forge-authored GLB/glTF, select a sculpted part to expose its real **Sculpt Layers** weights (0–1) and mute controls. Geometry recalculates immediately; invalid combinations preserve the last valid result. Slider edits are preview-local and do not overwrite the source file. Reloading restores the values authored on disk. The render bar includes **Beauty AgX**, view-relative **Cavity Clay**, and **Curvature** (blue concave bends and warm convex ridges), alongside wireframe.

A native directory watcher requests a repaint on writes and atomic replacements. The first changed frame uses a reduced pixel budget and requests the next frame immediately at the original full resolution; when no watcher is available the app checks file timestamps every 12 ms. Larger textures use up to four CPU row ranges, producing the same color and depth as the single-threaded pass. Run `cargo test --release -p forge-viewer repeated_atomic_save_reloads_preview_and_reports_latency -- --nocapture` for 20 atomic writes on the same 800×530 layout. The test reports reduced and full-resolution egui texture submission separately and verifies both texture sizes. It does not measure native display scan-out or set an upper bound for arbitrary-sized documents.

## Windows MSVC smoke

On Windows with the Rust MSVC toolchain and Visual Studio Build Tools installed, run `powershell -File crates/forge-viewer/windows-smoke.ps1` from the repository root. It builds the normal CLI with its native viewer, then initializes and paints the actual viewer with an in-memory egui context. This neither opens a window nor sends mouse or keyboard input. `-CompileOnly` compiles the smoke test without running it; a cross-compiled executable is not evidence of a runtime pass.

For native Windows GPU verification, run `powershell -File crates/forge-viewer/windows-gpu-smoke.ps1 -OutPath target/windows-gpu-smoke.png` (add `-Forge3dPath path/to/forge3d.exe` to use a prebuilt binary). The script runs the off-screen `gpu-smoke` CLI, checks the hardware adapter and backend, decodes the PNG to reject blank output, and saves adapter metadata and the PNG hash in the sibling JSON report. It rejects software adapters and CPU fallback. It opens no application window or browser and sends no input. Linux software-renderer output and Windows cross-compilation are not substitutes for this runtime test.

### Stage 6 live GLB playback

`forge3d preview model.glb` uses the stock GLB timeline rather than a flattened
static model when animations or editable paint layers are present. The timeline
has play/pause, rewind, a clip picker and a seconds scrubber. Playback follows elapsed
wall time (it can skip displayed frames on heavy meshes), reuses PNG texture data
during scrubbing, and reduces dynamic render resolution. Halting playback restores
the normal preview resolution. Editable paint-layer checkboxes recompose just the
albedo in linear light; PBR data maps stay loaded and the source file is never
mutated by toggling. The normal scene/GLB reload watcher remains active.
 
The native Windows checkpoint proof is separate from the interactive preview:
`windows-stage6-checkpoint.ps1` invokes only hidden child processes, requires the
exact input GLB and release executable SHA-256 and records the observed RTX 4060
adapter and real PNGs. Its 21 ordinary `doctor` processes have no intentional
warm-up, discard, or OS cache-eviction. It reports wall time (including process
launch and stdout capture) separately from the child's internal stopwatch.
