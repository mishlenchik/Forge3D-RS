# Headless rendering and material baking

## Bake contract

`bake_pbr_maps(&UvAtlas, &Material, &BakeConfig)` requires the default
`gpu` feature and a wgpu adapter with compute support. There is no procedural
image fallback in Rust. The returned `BakedPbr.adapter` reports the actual
adapter: a GL llvmpipe or other software run is not a hardware benchmark.

The input is one material on a triangulated mesh with a non-overlapping UV set.
Bake in the same mesh coordinates as the exported asset. Distances use that
mesh's units, not an unapplied object transform. The square output resolution is
64–4096. To preserve the requested linear density use a square atlas at the
same resolution. For a differently sized input, padding is scaled by the
smaller of the two resolution ratios, rounded to pixels. The baker accepts up
to 220,000 triangles, a 400-million-pixel aggregate UV raster bounding-box
budget (450 million including edge samples), one-ring valence up to 4096,
1–64 AO rays per site (64 by default), a finite positive AO distance and
normal strength in [0, 8]. A texel-center coverage check is not an exact UV
intersection proof.

1. CPU preprocessing computes UV coverage with edge dilation. Subpixel
   centroids and half-pixel edge samples seed empty cells only; existing pixel
   centers remain authoritative. The CPU also builds per-corner tangent
   bases, position-welded geometry neighborhoods and a stackless BVH.
   It builds a barycentric lattice with more sites on larger triangles,
   bounded to 1.2 million sites. No CPU rays supply the AO map.
2. The first WGSL pass traces a cosine-weighted sequence rotated per site.
   The origin moves out along the geometric face normal by 0.26 geometric
   texels, capped at 0.05% of model extent and 1% of ray reach, with a
   floating-point minimum. Rays ignore the source triangle. Closed shells
   use signed volume to distinguish exits from entrances, including reversed
   winding; a closest exit at a buried mating surface is not an occluder.
   Open sheets remain two-sided. The nearest entrance shadows according to
   distance with smoothstep out to ray reach. No brightness floor is used.
   The shader also evaluates signed, angle-weighted local surface
   bending at the mesh vertices. This is a dimensionless curvature diagnostic,
   not a measurement of inverse radius.
3. The second WGSL pass interpolates visibility and curvature at every
   covered texel and evaluates spatially coherent wear, roughness and the
   analytical slope of a procedural height field. Per-triangle UV derivatives
   and per-corner Gram–Schmidt tangents match the GLB exporter. The tangent
   normal is procedural relief on the existing mesh, not a projection from
   a separate high-resolution source. A zero strength gives a flat normal.
4. If AO is requested, a WGSL bilateral pass resolves small directional
   variations with a three-pixel radius, rejecting samples outside the same
   UV chart. Slabs include a halo so a readback boundary is not a filter
   boundary. Without explicit charts the filter stays within each triangle.
5. The CPU reads RGBA8 blocks and separates the requested channels. Row zero
   is UV v=0. Base-color RGB is sRGB; every other channel is linear. The
   packed ORM texture stores AO (R), roughness (G), metallic (B). Missing
   roughness or metallic is the material constant; missing AO is 1. Normal
   RGB is XYZ remapped to [0, 1], +V green. Curvature is neutral at 0.5,
   darker in recesses, lighter on ridges. Unrequested buffers are empty.

## Headless checks

`bake_pbr_materials` accepts a palette and one material index per atlas
triangle. The shared AO/curvature pass sees all assembled geometry, while
the normal, base color, roughness and metalness kernels use per-face
finishes and preserve the same UV padding. Emissive factors remain per
material in the exported scene.

`render_textured_frame_on` consumes the decoded GLB's posed vertices, UVs,
per-vertex tangents, material factors and four embedded maps. The CPU fits
camera and light projections, builds projected vertices, and composites a
soft ground shadow behind GPU output. The wgpu adapter draws the actual
indexed triangles into a 2048² light-depth map, then shades a separate
offscreen color/depth target with decoded sRGB albedo, tangent normal,
roughness, metalness, and linear ambient occlusion. The fragment pass uses
PCF shadows, GGX direct and environment lighting, emission and an AgX
display transform. Up to 4.2 MP a four-sample resolve antialiases silhouettes.
There is no CPU renderer on this path. `None` permits a software wgpu device
for cloud QA. An explicit vendor/model selects only matching physical hardware,
as for `render_native_frame_on`. Curvature is an auxiliary map, not an extra
brightness multiplier.

`render_native_frame` is a strict single-frame hardware test. It uses the
shared software rasterizer and requires successful shader dispatches and
readbacks on a **discrete or integrated** adapter on a primary wgpu backend.
Software shading is prohibited in this path. No native window or screen
capture is needed. A failed attempt does not certify any existing file.
The named variant `render_native_frame_on` narrows this to discrete
Vulkan/DX12 adapters matching the requested PCI vendor and model before
rendering. For example, `0x10de, "RTX 4060"` admits the Laptop GPU, not a Ti.

Run the focused GPU checks and full-size single-material HELIO atlas test
from the workspace root (POSIX shell):

```sh
export FORGE_RENDER_BACKEND=wgpu
cargo test --locked -p forge-render bake -- --nocapture
mkdir -p target/helio-map-check
FORGE_BAKE_PREVIEW="$PWD/target/helio-map-check" \
  cargo test --locked -p forge-render helio_atlas_preview -- --nocapture
```

The second invocation assembles the neutral model in world coordinates and
uses one anodized material for diagnostics. Its timer includes bake input
preparation, shader compilation/dispatch, readback and output unpacking,
but excludes UV unwrapping and PNG encoding. This is not a replacement for
the rigged, multi-material release asset.
Set `FORGE_BAKE_PREVIEW_2K_ONLY=1` alongside `FORGE_BAKE_PREVIEW` to skip
4K for a checkpoint. The test also writes little-endian per-face UV triples
(six f32s), chart IDs (one u32 per triangle) and part ranges for inspection.
