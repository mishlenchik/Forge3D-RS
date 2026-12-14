# Forge3D interchange

`import_scene(path)` detects a local `.glb`, `.gltf`, `.obj` or `.stl` from its suffix. `export_scene(scene, path)` writes the selected format. GLB is self-contained, while glTF JSON writes a sibling BIN and OBJ writes a sibling MTL. Keep those files together when moving the asset.

GLB/glTF 2.0 support indexed triangles, triangle strips and fans; export produces indexed triangles. Scene hierarchy and representable node TRS, normals, primary UVs, base color, metallic, roughness, emissive and transmission are preserved. A multi-material input mesh becomes one child part per primitive. The scalar scene model does not carry texture images, skinning, vertex color, morph targets or animations. Sheared node matrices and line/point primitives return errors rather than silently changing the geometry.

OBJ bakes world transforms and preserves polygon groups, corner UVs and normals, and scalar material properties in the sibling MTL. Concave polygons are triangulated. STL writes binary triangle data in world coordinates; import recognizes binary and ASCII STL. STL has no material, UV or hierarchy data. Local sidecar references cannot escape the model directory. Back up any existing export target before using the same path.

Run `cargo test -p forge-io` for hierarchy/PBR/attribute and OBJ/STL round-trips, concavity, and malformed/path traversal input tests.

## Sculpt interchange and print pre-flight

`export_document(&SculptDocument, path)` evaluates live layer weights with the modeling kernel before writing mesh positions. GLB/glTF preserve standard glTF parent-child relationships and carry layer, mask, region and kinematic joint definitions in versioned `extras.forge3d`; other glTF viewers render the evaluated mesh without needing this metadata. `import_document(path)` also handles plain native Scene JSON and ordinary OBJ/STL. JSON is the other lossless authoring format.

On untextured glTF exports, `COLOR_0` stores a normalized grayscale multiplier computed from signed local dihedral bends and eight deterministic, BVH-accelerated near-field hemispherical rays per geometric vertex. It is a mesh-local bake, not global scene AO; it does not include neighboring separately modeled parts. The shared scalar material representation does not bind external textures. UVs are retained for reuse even when Khronos validation reports their optional untextured use as an informational message.

`preflight_stl(&Scene)` and both STL export entry points validate actual world-space fan triangles and weld coincident seams before checking half-edge incidence, orientation, connected vertex fans, and positive enclosed volume. Invalid files are rejected before opening the destination. This topology pre-flight does not certify a slicer result, minimum printable wall thickness, or absence of all geometric self-intersections; fuse overlapping shells in the modeling kernel before export if required by your slicer.

## Skeletal GLB export

`export_rig(&RigDocument, path)` writes a standard GLB 2.0 skin with one shared bone hierarchy, inverse bind matrices and normalized `JOINTS_0`/`WEIGHTS_0`. Skinned mesh vertices and normals are baked to their rest-scene coordinates and exported on identity-transform scene roots; the bone parent hierarchy carries all the animation. Unskinned descendants retain any rest transform anchors they need. Animation clips emit time and bone-local quaternion keys with linear interpolation, so ordinary glTF viewers can play them without Forge metadata. glTF playback uses standard linear blend skinning, not the modeling kernel's optional dual-quaternion mode. Plain `import_scene` still returns static scene data, not editable rig authoring data.

With the Khronos `gltf-validator` Node package on the module path, run `node crates/forge-io/qa/validate_helio_glb.cjs hybrid_hero.glb khronos.json` to check strict zero validator errors and warnings, skin accessors and actual animation key angles for the HELIO hero.

## Baked PBR GLB

`export_baked_pbr_glb(&UvAtlas, &Material, &BakedPbr, path)` writes a self-contained GLB with embedded PNGs. The base color is sRGB, and the other maps are linear. Occlusion, roughness and metallic use R/G/B of one packed image when all are present. A normal map uses explicit per-corner tangents with glTF handedness; no vertical image flip or extra legacy cavity-color multiplier is applied. Empty maps use the ordinary scalar material settings or are omitted. Curvature is a named auxiliary image referred to from `extras.forge3d.curvatureImage`; Khronos reports an informational unused-image notice because it is not a standard material input.

`write_baked_png(path, width, height, rgba, srgb)` writes a standalone tightly packed RGBA8 map, top row first. Set `srgb` only for color. With the Khronos `gltf-validator` Node package on the module path, run `node crates/forge-io/qa/validate_baked_glb.cjs textured.glb khronos.json 2048` to verify the fully baked example has valid PNGs at the selected resolution and standard glTF material, UV, and tangent bindings.

### Stage 6 animated and painted GLB

`import_animated_glb` / `export_animated_glb` preserve the stock JSON document,
accessors, embedded resources, skin hierarchy and joint-weight buffers. The archive
accepts self-contained GLB; open traditional GLTF companions through the ordinary
scene importer, not the editable GLB archive. Editable clips are stored under
`extras.forge3d.authoredCurves` and emitted as interoperability channels: all-step
tracks export STEP; mixed/Bezier/procedural tracks are sampled as LINEAR at 120 Hz
plus exact authored event times (including the predecessor of step events). Stock
STEP/LINEAR/CUBICSPLINE channels on imported files remain in their original form;
the preview evaluates native TRS tracks, including cubic Hermite and shortest-arc
quaternion sampling. Morph-weight tracks are archive-preserved but not previewed.
The optional legacy `RigDocument` authoring projection is single-skin/rotation
clips; the native GLB is the authoritative round-trip owner.

`set_paint_layers` embeds two independent things: stock composited PBR PNGs (base
color, tangent normal and metallic/roughness/occlusion) and editable individual
albedo planes plus unchanged base coat in `extras.forge3d.paintLayers`. The latter
do not affect rendering in standard glTF viewers. `composite_paint_layers`
recomposes visibility/opacity in linear color; the independent data maps remain
asset-wide. Host the shared atlas in RGBA8 PNG for the Forge textured preview; other
embedded glTF material sets are preserved even when the local shared-atlas preview
falls back to scalar materials.

Validate a production 2K asset with:
```sh
NODE_PATH=/path/to/qa/node_modules node crates/forge-io/qa/validate_animated_glb.cjs input.glb validation.json 2048
```
