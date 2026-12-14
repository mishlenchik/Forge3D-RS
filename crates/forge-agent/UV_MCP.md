# Non-destructive MCP texture workflow

Example `tools/call` arguments for an authored part `collar`:

```json
{"part":"collar","width":2048,"height":2048,"padding":4,"atlas_path":"collar_uv.json"}
```

Send the arguments to `uv_unwrap`. Omit density to fit automatically, or set
`texels_per_unit` to require a specific number of texels per metre. The tool
returns verified coverage, chart count, and density. The optional JSON file
contains the complete atlas and the original vertex index for each seam
duplicate. The authored mesh, pose, skin weights, clips, and revision do not
change. `source:"rig_bind"` unwraps the active rig's bind geometry rather than
the posed preview. Retain the original rig independently.

Then send these arguments to `bake_pbr_maps`:

```json
{"part":"collar","path":"collar_pbr.glb","diagnostics":{"normal":"collar_normal.png","curvature":"collar_curvature.png","ao":"collar_ao.png"}}
```

The matching square atlas is reused. If a scene edit makes the atlas stale,
run `uv_unwrap` again. A pose preview does not invalidate a bind atlas, but
re-binding does. The GLB packages selected PBR images and represents a
standalone static part in world metres; it is not a replacement for an
animated rig. By default, all six maps are selected and AO uses 64 samples. For a faster draft, explicitly request fewer AO samples. Map overrides are
`albedo`, `normal`, `roughness`, `metallic`, `ao`, and `curvature`.
Optional diagnostic PNGs must be named in the selected map set. Output paths
are session-relative, and existing files are never overwritten.

Baking requires real WGPU execution. The tool reports its adapter and
labels a software WGPU adapter as such; it never substitutes a CPU-only image.
Use low resolution for draft visual review before the 2K or 4K bake.
