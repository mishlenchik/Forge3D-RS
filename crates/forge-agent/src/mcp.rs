//! MCP JSON-RPC 2.0 over newline-delimited stdio.
use crate::{diagnostic, err, rig, validate_dimensions, DiagnosticResult, Session};
use forge_core::{
    Aabb, BonePose, ForgeError, McpToolsetProfile, Result, RigDocument, SculptOverlays,
    SculptRenderStyle, SkinningMode, SpatialQuery,
};
use forge_render::RenderOptions;
use serde_json::{json, Value};
use std::{
    io::{BufRead, Read, Write},
    path::{Component, Path, PathBuf},
};

pub(crate) mod catalog;
pub(crate) mod frame;
mod inspect;
mod recipe;
mod world;
pub use catalog::{command_catalog, command_requests, command_schema, command_yaml};
pub(crate) use recipe::MATERIAL_PRESETS;
pub use recipe::{example_requests, recipe_schema, YAML_EXAMPLE};

const MAX_LINE: usize = 4 * 1024 * 1024;
const VERSION: &str = "2025-11-25";

// Build serde_json values by moving nested trees, not re-serializing Value at
// each schema wrapper. These are the actual line-protocol schemas, including
// when exercised by doctor.
fn object<const N: usize>(fields: [(&str, Value); N]) -> Value {
    // Most schema objects contain 1–4 keys. Avoid collecting an intermediate
    // sorted buffer for every tiny map; serde_json still preserves key order.
    let mut obj = serde_json::Map::new();
    for (name, value) in fields {
        obj.insert(name.to_owned(), value);
    }
    Value::Object(obj)
}
fn text(s: &str) -> Value {
    Value::String(s.to_owned())
}
fn one_of(variants: Vec<Value>) -> Value {
    object([("oneOf", Value::Array(variants))])
}
pub(crate) fn schema(properties: Value, required: &[&str]) -> Value {
    object([
        ("type", text("object")),
        ("properties", properties),
        (
            "required",
            Value::Array(required.iter().map(|s| text(s)).collect()),
        ),
        ("additionalProperties", Value::Bool(false)),
    ])
}
pub(crate) fn tool(name: &str, description: &str, input: Value) -> Value {
    object([
        ("name", text(name)),
        ("description", text(description)),
        ("inputSchema", input),
    ])
}
fn number() -> Value {
    object([("type", text("number"))])
}
fn vecn(n: u32) -> Value {
    object([
        ("type", text("array")),
        ("items", number()),
        ("minItems", n.into()),
        ("maxItems", n.into()),
    ])
}
pub(crate) fn string() -> Value {
    object([("type", text("string"))])
}
fn integer() -> Value {
    object([("type", text("integer")), ("minimum", 0.into())])
}
pub(crate) fn enum_of(v: &[&str]) -> Value {
    object([
        ("type", text("string")),
        ("enum", Value::Array(v.iter().map(|s| text(s)).collect())),
    ])
}
fn tagged<const N: usize>(tag: &str, keys: [(&str, Value); N], required: &[&str]) -> Value {
    let mut obj = serde_json::Map::new();
    obj.insert("type".into(), object([("const", text(tag))]));
    for (k, v) in keys {
        obj.insert(k.into(), v);
    }
    let names = std::iter::once("type")
        .chain(required.iter().copied())
        .collect::<Vec<_>>();
    schema(Value::Object(obj), &names)
}
fn primitive_schema() -> Value {
    let mut variants = vec![
        tagged("box", [("size", vecn(3))], &["size"]),
        tagged(
            "uv_sphere",
            [
                ("radius", number()),
                ("segments", integer()),
                ("rings", integer()),
            ],
            &["radius"],
        ),
        tagged(
            "icosphere",
            [("radius", number()), ("subdivisions", integer())],
            &["radius"],
        ),
        tagged(
            "cylinder",
            [
                ("radius", number()),
                ("height", number()),
                ("segments", integer()),
            ],
            &["radius", "height"],
        ),
        tagged(
            "cone",
            [
                ("radius", number()),
                ("top_radius", number()),
                ("height", number()),
                ("segments", integer()),
            ],
            &["radius", "height"],
        ),
        tagged(
            "torus",
            [
                ("major_radius", number()),
                ("minor_radius", number()),
                ("segments", integer()),
                ("sides", integer()),
            ],
            &["major_radius", "minor_radius"],
        ),
        tagged(
            "lathe",
            [
                ("profile", json!({"type":"array","items":vecn(2)})),
                ("segments", integer()),
            ],
            &["profile"],
        ),
        tagged(
            "lathe_open",
            [
                ("profile", json!({"type":"array","items":vecn(2)})),
                ("segments", integer()),
            ],
            &["profile"],
        ),
        tagged(
            "sweep",
            [
                ("profile", json!({"type":"array","items":vecn(2)})),
                ("path", json!({"type":"array","items":vecn(3)})),
            ],
            &["profile", "path"],
        ),
        tagged(
            "loft",
            [(
                "profiles",
                json!({"type":"array","items":{"type":"array","items":vecn(3)}}),
            )],
            &["profiles"],
        ),
    ];
    for (canonical, alias) in [("lathe", "revolve"), ("lathe_open", "open_lathe")] {
        if let Some(shape) = variants
            .iter_mut()
            .find(|v| v["properties"]["type"]["const"] == canonical)
        {
            shape["properties"]["type"] = enum_of(&[canonical, alias]);
        }
    }
    one_of(variants)
}
fn modifier_schema() -> Value {
    let faces = json!({"type":"array","items":integer()});
    let edge = json!({"type":"array","items":integer(),"minItems":2,"maxItems":2});
    let edges = json!({"type":"array","items":edge.clone()});
    let axis = enum_of(&["x", "y", "z"]);
    one_of(vec![
        tagged("bevel", [("width", number())], &["width"]),
        tagged(
            "extrude_faces",
            [("faces", faces.clone()), ("distance", number())],
            &["faces", "distance"],
        ),
        tagged(
            "extrude_edges",
            [("edges", edges), ("offset", vecn(3))],
            &["edges", "offset"],
        ),
        tagged(
            "inset",
            [("faces", faces), ("amount", number())],
            &["faces", "amount"],
        ),
        tagged("subdivision", [("levels", integer())], &[]),
        tagged(
            "noise",
            [
                ("amplitude", number()),
                ("frequency", number()),
                ("seed", integer()),
            ],
            &["amplitude", "frequency"],
        ),
        tagged(
            "normals",
            [("mode", enum_of(&["smooth", "flat", "angle_weighted"]))],
            &["mode"],
        ),
        tagged("unwrap", [("mode", enum_of(&["box", "angle"]))], &["mode"]),
        tagged(
            "bevel_limited",
            [
                ("width", number()),
                ("angle_degrees", number()),
                (
                    "weights",
                    json!({"type":"array","items":schema(json!({"edge":edge,"weight":number()}),&["edge","weight"])}),
                ),
            ],
            &["width"],
        ),
        tagged(
            "solidify",
            [
                ("thickness", number()),
                ("fill_rim", json!({"type":"boolean"})),
            ],
            &["thickness"],
        ),
        tagged(
            "mirror",
            [
                ("axis", axis.clone()),
                ("plane", number()),
                ("weld", number()),
            ],
            &["axis"],
        ),
        tagged(
            "array",
            [
                (
                    "count",
                    json!({"type":"integer","minimum":1,"maximum":10000,"description":"Total placements, including the original."}),
                ),
                ("offset", vecn(3)),
                ("axis", axis),
                (
                    "angle_degrees",
                    json!({"type":"number","default":360,"description":"Total sweep around axis. Step = sweep / count; the end point is excluded."}),
                ),
                ("center", vecn(3)),
            ],
            &["count"],
        ),
        tagged("catmull_clark", [("levels", integer())], &[]),
        tagged("weighted_normals", [("angle_degrees", number())], &[]),
        tagged("auto_smooth", [("angle_degrees", number())], &[]),
    ])
}

fn placement_schema() -> Value {
    let axis = enum_of(&["x", "y", "z"]);
    let side = enum_of(&["positive", "negative"]);
    let surface = [
        ("target", string()),
        ("axis", axis.clone()),
        ("side", side),
        ("center", json!({"type":"boolean"})),
        ("gap", number()),
    ];
    one_of(vec![
        tagged(
            "place_on_top_of",
            [
                ("target", string()),
                ("gap", number()),
                ("center", json!({"type":"boolean"})),
            ],
            &["target"],
        ),
        tagged("flush_with", surface.clone(), &["target"]),
        tagged("snap_to_surface", surface, &["target"]),
        tagged(
            "align_center",
            [
                ("target", string()),
                ("axes", json!({"type":"array","items":axis.clone()})),
            ],
            &["target"],
        ),
        tagged(
            "mirror_across",
            [
                ("target", string()),
                ("axis", axis),
                ("coordinate", number()),
            ],
            &[],
        ),
    ])
}

fn ray_schema() -> Value {
    schema(
        json!({"origin":vecn(3),"direction":vecn(3)}),
        &["origin", "direction"],
    )
}
fn arr(item: Value) -> Value {
    object([("type", text("array")), ("items", item)])
}
fn axis_schema() -> Value {
    enum_of(&["x", "y", "z"])
}
fn space_schema() -> Value {
    enum_of(&["local", "world"])
}
fn scalar_limits(lo: f32, hi: f32) -> Value {
    json!({"type":"number","minimum":lo,"maximum":hi})
}
fn style_schema() -> Value {
    enum_of(&[
        "agx_pbr",
        "matcap_terracotta_clay",
        "curvature_thickness_heatmap",
    ])
}
fn path_schema() -> Value {
    one_of(vec![
        tagged("polyline", [("points", arr(vecn(3)))], &["points"]),
        tagged("spline", [("points", arr(vecn(3)))], &["points"]),
        tagged("rays", [("rays", arr(ray_schema()))], &["rays"]),
        tagged("uv", [("points", arr(vecn(2)))], &["points"]),
    ])
}
fn brush_schema() -> Value {
    schema(
        json!({
            "kind":enum_of(&["clay_strips","draw_sharp","crease","inflate","deflate","grab","snake_hook","smooth_laplacian","flatten_scrape","pinch","mask"]),
            "radius":number(),"strength":number(),"falloff":enum_of(&["smooth","spherical","sharp_tip","constant"]),
            "symmetry":schema(json!({"mirror_x":{"type":"boolean"},"mirror_y":{"type":"boolean"},"mirror_z":{"type":"boolean"},"radial_count":integer(),"radial_axis":axis_schema(),"origin":vecn(3)}),&[]),
            "dyntopo_edge_length":number(),"region":string()
        }),
        &[],
    )
}
fn layer_schema() -> Value {
    one_of(vec![
        tagged("create", [], &[]),
        tagged(
            "set_weight",
            [("weight", scalar_limits(0., 1.))],
            &["weight"],
        ),
        tagged("mute", [("muted", json!({"type":"boolean"}))], &["muted"]),
        tagged("bake", [], &[]),
        tagged("delete", [], &[]),
    ])
}
fn mask_schema() -> Value {
    one_of(vec![
        tagged("clear", [], &[]),
        tagged("invert", [], &[]),
        tagged("blur", [], &[]),
        tagged(
            "define_indices",
            [("indices", arr(integer()))],
            &["indices"],
        ),
        tagged(
            "define_bounds",
            [("min", vecn(3)), ("max", vecn(3))],
            &["min", "max"],
        ),
        tagged("from_mask", [("threshold", number())], &[]),
        tagged("activate", [("replace", json!({"type":"boolean"}))], &[]),
        tagged("delete", [], &[]),
    ])
}
fn joint_schema() -> Value {
    schema(
        json!({"id":string(),"kind":enum_of(&["revolute","ball"]),"parent":string(),"child":string(),"parent_socket":string(),"child_socket":string(),"axis":vecn(3),"min_degrees":number(),"max_degrees":number(),"angles_degrees":vecn(3)}),
        &[
            "id",
            "kind",
            "parent",
            "child",
            "parent_socket",
            "child_socket",
            "axis",
            "min_degrees",
            "max_degrees",
        ],
    )
}
fn spatial_schema() -> Value {
    one_of(vec![
        tagged(
            "sample_surface",
            [
                ("part", string()),
                ("region", string()),
                ("rays", arr(ray_schema())),
                ("count", integer()),
            ],
            &["part"],
        ),
        tagged(
            "measure_clearance",
            [("part", string()), ("other", string())],
            &["part"],
        ),
        tagged(
            "slice_cross_section",
            [
                ("part", string()),
                ("axis", axis_schema()),
                ("offset", number()),
            ],
            &["part", "axis", "offset"],
        ),
    ])
}
fn target_schema() -> Value {
    one_of(vec![
        tagged("part", [("id", string())], &["id"]),
        tagged(
            "region",
            [("part", string()), ("name", string())],
            &["part", "name"],
        ),
        tagged("joint", [("id", string())], &["id"]),
        tagged("last_stroke", [], &[]),
    ])
}
fn overlays_schema() -> Value {
    schema(
        json!({"symmetry_axis":axis_schema(),"symmetry_offset":number(),"cross_sections":arr(arr(vecn(3)))}),
        &[],
    )
}
fn pose_schema() -> Value {
    json!({"type":"object","description":"Bone name → unit quaternion [x,y,z,w], local rotation after bind. An empty map resets the rig.","properties":{},"required":[],"additionalProperties":vecn(4)})
}
fn skinning_schema() -> Value {
    enum_of(&["linear_blend", "dual_quaternion"])
}

fn integer_range(lo: u32, hi: u32) -> Value {
    object([
        ("type", text("integer")),
        ("minimum", lo.into()),
        ("maximum", hi.into()),
    ])
}

fn uv_tools() -> [Value; 2] {
    let size = integer_range(64, 4096);
    let path_description =
        "Choose a new, session-relative output file; existing files are never overwritten.";
    let bake_maps = json!({
        "type":"array","minItems":1,"maxItems":6,"uniqueItems":true,
        "items":enum_of(&["albedo","normal","roughness","metallic","ao","curvature"])
    });
    [
        tool("uv_unwrap","Compute and validate a non-overlapping metric UV atlas for an evaluated scene part or bind-rig part. Replaces the session's one cached atlas without modifying the scene or rig. Optionally save the full atlas and the seam-to-source map.",
            schema(json!({
                "part":string(),"source":enum_of(&["scene","rig_bind"]),
                "width":size,"height":size,"padding":integer_range(1,64),
                "texels_per_unit":scalar_limits(0.000001,1000000.0),
                "atlas_path":{"type":"string","description":path_description}
            }), &["part"])),
        tool("bake_pbr_maps","Use real WGPU on the matching cached square atlas; bake selected maps into a standalone textured GLB. Does not modify scene, bind weights, or clips. Requested map PNGs are optional; a software WGPU adapter is labeled, never a CPU-only fallback.",
            schema(json!({
                "part":string(),"path":{"type":"string","description":path_description},
                "resolution":size,"maps":bake_maps,"ao_samples":integer_range(1,64),
                "ao_distance":scalar_limits(0.000001,100.0),
                "normal_strength":scalar_limits(0.0,8.0),
                "diagnostics":schema(json!({
                    "normal":{"type":"string","description":path_description},
                    "curvature":{"type":"string","description":path_description},
                    "ao":{"type":"string","description":path_description}
                }),&[])
            }), &["part","path"]))
    ]
}

pub const CORE_TOOLS: &[&str] = &[
    "load_toolset",
    "plan_scene_edit",
    "propose_next_action",
    "inspect_scene",
    "get_changes_since",
    "inspect_spatial",
    "create_part",
    "geo_node_graph",
    "physics_sim",
    "transform_part",
    "apply_modifier",
    "add_modifier",
    "remove_modifier",
    "move_modifier",
    "set_socket",
    "attach_part",
    "boolean_op",
    "set_material",
    "set_environment",
    "add_light",
    "set_camera",
    "apply_decal",
    "assign_shader_graph",
    "offset_face_uv",
    "checkpoint",
    "rollback",
    "export_model",
    "import_asset",
    "analyze_imported_mesh",
    "auto_retopology",
];
const SHARED: &[&str] = &[
    "load_toolset",
    "plan_scene_edit",
    "propose_next_action",
    "inspect_scene",
    "get_changes_since",
    "inspect_spatial",
];

pub(crate) fn visible_tool(profile: McpToolsetProfile, name: &str) -> bool {
    use McpToolsetProfile::{Core, Paint, RenderQa, RigAnim, Sculpt};
    if SHARED.contains(&name) {
        return true;
    }
    match profile {
        Core => CORE_TOOLS.contains(&name),
        Sculpt => matches!(
            name,
            "sculpt_stroke"
                | "sculpt_stamp"
                | "remesh_isotropic"
                | "manage_sculpt_layer"
                | "manage_mask_region"
                | "render_closeup"
                | "apply_modifier"
                | "auto_retopology"
                | "checkpoint"
                | "rollback"
        ),
        Paint => matches!(
            name,
            "uv_unwrap"
                | "apply_decal"
                | "assign_shader_graph"
                | "offset_face_uv"
                | "bake_pbr_maps"
                | "import_asset"
                | "analyze_imported_mesh"
                | "paint_stroke_3d"
                | "set_paint_layer"
                | "render_painted_preview"
                | "export_painted_glb"
                | "render_closeup"
        ),
        RigAnim => matches!(
            name,
            "pose_joint"
                | "physics_sim"
                | "rig_auto_bind"
                | "pose_set"
                | "pose_clearance_audit"
                | "set_animation_curves"
                | "render_animation_strip"
                | "import_asset"
                | "analyze_imported_mesh"
                | "export_painted_glb"
                | "render_preview"
        ),
        RenderQa => matches!(
            name,
            "render_preview"
                | "set_environment"
                | "add_light"
                | "set_camera"
                | "apply_decal"
                | "assign_shader_graph"
                | "render_closeup"
                | "render_painted_preview"
                | "render_animation_strip"
                | "analyze_imported_mesh"
                | "pose_clearance_audit"
                | "export_model"
                | "export_painted_glb"
        ),
    }
}

fn schemas(profile: McpToolsetProfile) -> Value {
    Value::Array(tool_list(ToolQuery::Profile(profile)))
}

/// Match authors' entry points before allocating heavy nested schemas.
/// Catalog builds just the required names; Single is also used for error paths.
#[derive(Clone, Copy)]
enum ToolQuery<'a> {
    Profile(McpToolsetProfile),
    Recipe,
    Single(&'a str),
    Catalog,
}

impl ToolQuery<'_> {
    fn includes(self, name: &str) -> bool {
        match self {
            Self::Profile(profile) => visible_tool(profile, name),
            Self::Single(op) => op == name,
            Self::Recipe | Self::Catalog => recipe::OPS.contains(&name),
        }
    }
}

fn tool_list(query: ToolQuery<'_>) -> Vec<Value> {
    use std::cell::LazyCell;
    let mut items = Vec::new();
    // Keep one source of truth for required keys, whether serving the compact
    // catalog, a full recipe, a single operation or an MCP phase profile.
    macro_rules! add {
        ($name:literal, $description:literal, schema($fields:expr, $required:expr $(,)?)) => {
            add!($name, $description, schema($fields, $required), $required);
        };
        ($name:literal, $description:literal, $schema:expr, $required:expr) => {
            add!($name, $description, if matches!(query, ToolQuery::Catalog) {
                let keys: &[&str] = $required;
                json!({"required":keys})
            } else {
                $schema
            });
        };
        ($name:literal, $description:literal, $schema:expr) => {
            if query.includes($name) {
                items.push(tool($name, $description, $schema));
            }
        };
    }
    let material = LazyCell::new(recipe::material);
    let transform = LazyCell::new(recipe::transform);
    add!(
        "set_environment",
        "Replace sky, HDRI, exposure and fog.",
        schema(
            object([("environment", recipe::environment())]),
            &["environment"]
        )
    );
    add!(
        "add_light",
        "Add a uniquely named point, directional or spot source.",
        schema(object([("light", recipe::light())]), &["light"])
    );
    add!(
        "set_camera",
        "Create or replace a named perspective camera.",
        schema(object([("camera", recipe::camera())]), &["camera"])
    );
    add!("apply_decal","Add a local face or UV mural to an existing part. PNG files must be under the session root.",schema(object([("decal",recipe::decal())]),&["decal"]));
    add!(
        "assign_shader_graph",
        "Bind or replace a typed shader graph on one material name or part ID.",
        schema(object([("binding", recipe::binding())]), &["binding"])
    );
    add!(
        "offset_face_uv",
        "Offset one face whose UV corners are not shared.",
        schema(
            json!({"id":string(),"face":integer(),"offset":vecn(2)}),
            &["id", "face", "offset"]
        )
    );
    let placement = LazyCell::new(placement_schema);
    add!("geo_node_graph","Evaluate a bounded procedural geometry graph into a new part. Reference earlier nodes by index; output selects the resulting mesh.",world::geometry(),world::GEOMETRY_KEYS);
    add!("physics_sim","Simulate and bake a scene pose. Supply either parts (1 kg rigid) or bodies (rigid, cloth or soft_body), steps and optional static mesh collider or animation drives. Simulation vectors use authored Z-up, scene geometry uses Y-up.",world::simulation(),world::SIMULATION_KEYS);
    add!(
        "create_part",
        "Create a real primitive, optionally parent it and place it relative to an existing part.",
        schema(
            object([
                ("id", string()),
                ("label", string()),
                ("parent", string()),
                (
                    "contact_role",
                    enum_of(&["structural", "parent_child", "surface_attached", "decal"])
                ),
                ("surface_attached", object([("type", text("boolean"))])),
                ("primitive", primitive_schema()),
                ("transform", (*transform).clone()),
                ("material", (*material).clone()),
                ("placement", (*placement).clone())
            ]),
            &["id", "primitive"]
        )
    );
    add!(
        "transform_part",
        "Set local TRS and/or solve placement against an existing part in world space.",
        schema(
            object([
                ("id", string()),
                ("transform", (*transform).clone()),
                ("placement", (*placement).clone())
            ]),
            &["id"]
        )
    );
    add!(
        "apply_modifier",
        "Bake a geometry operator into the selected evaluated mesh and clear its live stack.",
        schema(
            object([("id", string()), ("modifier", modifier_schema())]),
            &["id", "modifier"]
        )
    );
    add!(
        "add_modifier",
        "Append a live stage to the evaluated mesh. Reordering or removal replays the preserved base.",
        schema(
            object([("id",string()),("modifier",modifier_schema())]),
            &["id", "modifier"]
        )
    );
    add!(
        "remove_modifier",
        "Remove the zero-based modifier index and recalculate from the preserved base mesh.",
        schema(json!({"id":string(),"index":integer()}), &["id", "index"])
    );
    add!(
        "move_modifier",
        "Move a live stack entry from one zero-based index to another.",
        schema(
            json!({"id":string(),"from":integer(),"to":integer()}),
            &["id", "from", "to"]
        )
    );
    add!(
        "set_socket",
        "Add or replace a named socket with part-local position and optional normal.",
        schema(
            json!({"id":string(),"name":string(),"socket":schema(json!({"position":vecn(3),"normal":vecn(3)}),&["position"])}),
            &["id", "name", "socket"]
        )
    );
    add!("attach_part","Translate an existing part so its socket coincides with a target socket. Built-ins: top, bottom, front, back, left, right and center. Does not reparent or rotate.",schema(json!({"child":string(),"child_socket":string(),"parent":string(),"parent_socket":string()}),&["child","child_socket","parent","parent_socket"]));
    add!(
        "boolean_op",
        "Evaluate world-space CSG. Keep the right operand with remove_operand=false.",
        schema(
            json!({"left":string(),"right":string(),"operation":enum_of(&["union","difference","intersect","intersection"]),"result_id":string(),"remove_operand":{"type":"boolean","default":true}}),
            &["left", "right", "operation"]
        )
    );
    add!(
        "set_material",
        "Assign a builtin preset or linear PBR parameters.",
        schema(
            object([("id", string()), ("material", (*material).clone())]),
            &["id", "material"]
        )
    );
    add!(
        "inspect_scene",
        "Use view:summary for counts, view:parts for pages (follow next.arguments), or view:frame for measured CPU beauty, optionally focus_part for visibility and include_image:true. Compact views are read-only and skip geometry QA. Empty arguments return full detail and QA.",
        inspect::input_schema()
    );
    add!(
        "checkpoint",
        "Save an inexpensive named in-memory snapshot.",
        schema(json!({"name":string()}), &["name"])
    );
    add!(
        "rollback",
        "Restore the scene from a named in-memory snapshot.",
        schema(json!({"name":string()}), &["name"])
    );
    add!(
        "render_preview",
        "Four-panel PNG with one-based label_page, or beauty=true with optional samples 1 or 4 (4x up to 3 MP). Overlays use the default diagnostic view.",
        schema(
            json!({"path":string(),"beauty":{"type":"boolean"},"camera":string(),"width":integer(),"height":integer(),"label_page":integer_range(1,u32::MAX),"samples":{"type":"integer","enum":[1,4]},"overlays":overlays_schema(),"use_last_section":{"type":"boolean"},"posed_rig":{"type":"boolean"}}),
            &["path"]
        )
    );
    add!(
        "export_model",
        "Export .glb, .gltf, .json, .obj or .stl. GLB/glTF/JSON preserve sculpt/joint authoring.",
        schema(
            json!({"path":string(),"rig":{"type":"boolean","description":"Export the active rig's rest geometry, skins and clips (.glb or .json), not its preview pose."}}),
            &["path"]
        )
    );
    add!("sculpt_stroke","Apply a deterministic world-space (default) or local/UV/raycast sculpt path; add to an optional named layer.",schema(json!({"part":string(),"path":path_schema(),"brush":brush_schema(),"layer":string(),"space":space_schema()}),&["part","path","brush"]));
    add!(
        "sculpt_stamp",
        "Single sculpt point, UV or projected ray. Supply exactly one.",
        schema(
            json!({"part":string(),"point":vecn(3),"ray":ray_schema(),"uv":vecn(2),"brush":brush_schema(),"layer":string(),"space":space_schema()}),
            &["part", "brush"]
        )
    );
    add!(
        "remesh_isotropic",
        "Redistribute triangle edge lengths by a bounded metric target; transfer authoring data.",
        schema(
            json!({"part":string(),"edge_length":number(),"space":space_schema()}),
            &["part", "edge_length"]
        )
    );
    add!(
        "manage_sculpt_layer",
        "Create, weight, mute, bake or delete a named non-destructive sculpt layer.",
        schema(
            json!({"part":string(),"name":string(),"operation":layer_schema()}),
            &["part", "name", "operation"]
        )
    );
    add!(
        "manage_mask_region",
        "Edit protected-vertex weights and manually/visually named regions.",
        schema(
            json!({"part":string(),"name":string(),"operation":mask_schema(),"space":space_schema()}),
            &["part", "operation"]
        )
    );
    add!(
        "pose_joint",
        "Pose a defined revolute or ball joint. Supply definition once, then only id and angles.",
        schema(
            json!({"id":string(),"definition":joint_schema(),"angles_degrees":vecn(3)}),
            &["id", "angles_degrees"]
        )
    );
    add!("rig_auto_bind","Bind and activate an independent rig. Supply an inline rig document, a session-relative rig JSON file, or a skeleton for the authored scene. Resets its pose.",schema(json!({"document":{"type":"object","properties":{},"required":[]},"source":string(),"skeleton":{"type":"object","properties":{},"required":[]}}),&[]));
    add!("pose_set","Replace the active rig's skeletal pose. Renders this pose with render_preview posed_rig=true; leaves the authoring scene untouched.",schema(json!({"pose":pose_schema(),"skinning":skinning_schema()}),&["pose"]));
    add!("pose_clearance_audit","Audit the active or supplied pose without editing it. Reports exact world triangle distance, contacts, volume overlaps and intrapart crossings.",schema(json!({"pose":pose_schema(),"skinning":skinning_schema(),"intentional_pairs":arr(json!({"type":"array","minItems":2,"maxItems":2,"items":string()}))}),&[]));
    add!("inspect_spatial","Read exact triangle hits/minimum separation, sampled wall thickness, or metric cross-sections.",schema(json!({"query":spatial_schema()}),&["query"]));
    add!(
        "get_changes_since",
        "Return recent geometry state deltas without making an edit.",
        schema(json!({"revision":integer()}), &["revision"])
    );
    add!("render_closeup","Frame a part, region, joint, or last stroke; optionally compare against pre-edit geometry using exactly one camera.",schema(json!({"path":string(),"target":target_schema(),"style":style_schema(),"compare_before":{"type":"boolean"},"width":integer(),"height":integer()}),&["path","target"]));
    if matches!(query, ToolQuery::Profile(McpToolsetProfile::Paint)) {
        items.extend(uv_tools());
    }
    add!("load_toolset","Change which Forge3D tool schemas tools/list advertises. The schema order is stable for each profile.",
        schema(json!({"profile":enum_of(&["core","sculpt","paint","rig_anim","render_qa"])}),&["profile"]));
    add!("plan_scene_edit","Pass preflight alone to estimate one primitive, graph, modifier or simulation. Preview commands against if_revision from inspect_scene. Use review_only:true to compare candidates with QA and critique without issuing or cancelling a planHash. auto_fix shows proposed repairs. Commit with the exact planHash alone. Preview again after changing any referenced image.",{
        let mut input=schema(json!({"commands":{"type":"array","minItems":1,"maxItems":24,"items":{"type":"object","properties":{"op":string()},"required":["op"],"additionalProperties":true}},
            "preflight":{"type":"object","properties":{"op":enum_of(crate::preflight::OPS)},"required":["op"],"additionalProperties":true,
                "description":"Same fields as the named MCP tool plus op. Physics and modifiers require existing parts. Costs are bounds, not a topology guarantee."},
            "if_revision":{"type":"integer","minimum":0,"description":"Reject a stale commands batch before resolving assets. Use the revision from inspect_scene."},
            "review_only":{"type":"boolean","default":false,"description":"Evaluate the full candidate without changing the current plan token. Send the chosen commands again without this flag to request a planHash."},
            "frame":{"enum":["metrics","image"],"type":"string","description":"Measure the candidate with a CPU beauty pass. image attaches PNG as separate MCP content. Omit for geometry-only QA."},
            "focus_part":frame::focus_schema(),
            "floor_y_m":number(),"planHash":string(),"auto_fix":{"type":"boolean"},"camera":string(),
            "aspect_ratio":scalar_limits(0.1,10.),"min_wall_m":scalar_limits(1e-6,1.)}),&[]);
        input["oneOf"]=json!([{"required":["commands"]},{"required":["planHash"]},{"required":["preflight"]}]);
        input["dependentRequired"]=json!({"focus_part":["frame"]});
        input["if"]=json!({"anyOf":[{"required":["planHash"]},{"required":["preflight"]}]});
        input["then"]=json!({"maxProperties":1});
        input
    });
    add!("propose_next_action","Inspect geometry, lighting, frames, walls, UVs or animation. With focus:visibility and part, compare authored cameras without shading. Use focus:exposure for measured CPU Beauty bracketing, optionally on one part. Return one exact tool call without applying it.",{
        let mut input=schema(json!({"focus":enum_of(&["geometry","paint","animation","visual","lighting","framing","composition","wall_thickness","visibility","exposure"]),
            "part":string(),"camera":string(),"aspect_ratio":scalar_limits(0.1,10.),"min_wall_m":scalar_limits(1e-6,1.)}),&[]);
        input["if"]=json!({"required":["focus"],"properties":{"focus":{"enum":["visibility","exposure"]}}});
        input["then"]=json!({"properties":{"part":{"type":"string","minLength":1,"maxLength":128}},"not":{"required":["min_wall_m"]},
            "if":{"properties":{"focus":{"const":"visibility"}}},"then":{"required":["part"]}});
        input
    });
    if let ToolQuery::Profile(profile) = query {
        crate::studio::append_schemas(profile, &mut items);
    }
    items
}

pub(crate) fn output_path(root: &Path, name: &str, types: &[&str]) -> Result<PathBuf> {
    let rel = Path::new(name);
    if name.contains(['#', '?', ':', '\\']) || name.chars().any(char::is_control) {
        return Err(err("unsupported characters in an output path"));
    }
    if rel.as_os_str().is_empty()
        || rel.components().any(|c| match c {
            Component::Normal(s) => s.to_string_lossy().starts_with('.'),
            _ => true,
        })
    {
        return Err(err(
            "path must be a non-hidden relative path inside the session output directory",
        ));
    }
    let child = rel
        .file_name()
        .ok_or_else(|| err("output file name required"))?;
    let extension = rel
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if !types.contains(&extension.as_str()) {
        return Err(err(format!(
            "expected output extension {}",
            types.join("/")
        )));
    }
    let parent = root
        .join(rel.parent().unwrap_or_else(|| Path::new("")))
        .canonicalize()?;
    if !parent.starts_with(root) {
        return Err(err(
            "output parent resolves outside the session output directory",
        ));
    }
    let dest = parent.join(child);
    check_destination(&dest)?;
    if extension == "gltf" {
        check_destination(&dest.with_extension("bin"))?;
    } else if extension == "obj" {
        check_destination(&dest.with_extension("mtl"))?;
    }
    Ok(dest)
}
fn check_destination(path: &Path) -> Result<()> {
    match path.symlink_metadata() {
        Ok(m) if m.file_type().is_symlink() || !m.is_file() => {
            Err(err("output path is not a regular file"))
        }
        Ok(m) => {
            #[cfg(unix)]
            {
                use std::os::unix::fs::MetadataExt;
                if m.nlink() > 1 {
                    return Err(err("hard-linked output paths are not permitted"));
                }
            }
            let _ = m;
            Ok(())
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
    }
}
fn opt_dim(v: &Value, k: &str, default: u32) -> Result<u32> {
    if let Some(v) = v.get(k) {
        return v
            .as_u64()
            .and_then(|n| u32::try_from(n).ok())
            .ok_or_else(|| err(format!("{k} must be an integer within u32 range")));
    }
    Ok(default)
}
fn arg_string<'a>(args: &'a Value, k: &str) -> Result<&'a str> {
    args.get(k)
        .and_then(Value::as_str)
        .ok_or_else(|| err(format!("{k} must be a string")))
}
fn skinning_arg(args: &Value) -> Result<Option<SkinningMode>> {
    args.get("skinning")
        .map(|v| {
            serde_json::from_value(v.clone()).map_err(|e| err(format!("invalid skinning: {e}")))
        })
        .transpose()
}
fn resolve_assets(command: &mut Value, root: &Path) -> DiagnosticResult<()> {
    use crate::assets::Image;
    for (path, kind) in [
        ("/decal/image", Image::Mural),
        ("/environment/hdri_path", Image::Sky),
    ] {
        if let Some(value) = command.pointer_mut(path).filter(|v| v.is_string()) {
            *value = kind.resolve(root, value.as_str().unwrap(), path)?.into();
        }
    }
    Ok(())
}

#[cfg(test)]
fn run_tool(
    name: &str,
    args: Value,
    session: &mut Session,
    root: &Path,
) -> DiagnosticResult<Value> {
    run_recording(
        name,
        args,
        session,
        root,
        &mut frame::Recorder::new(Some(root)),
    )
}

fn run_recording(
    name: &str,
    mut args: Value,
    session: &mut Session,
    root: &Path,
    recorder: &mut frame::Recorder<'_>,
) -> DiagnosticResult<Value> {
    if session.live.is_some() && !crate::live::permitted(name) {
        return Err(diagnostic::field(
            "live.unscoped",
            "",
            "unscoped edits disabled in live mode; inspect_spatial then apply_live_delta",
            "Inspect the active revision and human locks, then use a scoped live delta.",
        ));
    }
    if name == "propose_next_action" && args["focus"] == "visibility" {
        return crate::studio::compare_visibility(args, session);
    }
    if name == "propose_next_action" && args["focus"] == "exposure" {
        return crate::studio::compare_exposure(args, session, recorder);
    }
    if name == "inspect_scene" && args != json!({}) {
        return inspect::query(args, session, recorder);
    }
    if name == "plan_scene_edit" {
        return crate::transaction::execute_resolving(args, session, recorder, |command| {
            resolve_assets(command, root)
        });
    }
    if recipe::OPS.contains(&name) {
        let object = args.as_object_mut().ok_or_else(|| {
            diagnostic::field(
                "command.arguments",
                "",
                "tool arguments must be an object",
                "Pass one JSON object, not a recipe or array.",
            )
        })?;
        if object.get("op").is_some_and(|op| op != name) {
            return Err(diagnostic::field(
                "command.operation_mismatch",
                "/op",
                "op conflicts with the selected tool",
                "The MCP tool name selects the operation. Remove op from its arguments.",
            )
            .operation(name));
        }
        object.insert("op".into(), json!(name));
        resolve_assets(&mut args, root).map_err(|e| e.operation(name))?;
        let command = diagnostic::decode(&args)?;
        let simulation = session
            .execute_report_detailed(command)
            .map_err(|e| e.operation(name))?;
        return Ok(match simulation {
            Some(report) => json!({"operation":name,"simulation":report}),
            None => json!({"operation":name}),
        });
    }
    if matches!(name, "render_preview" | "render_closeup") {
        let dest = output_path(root, arg_string(&args, "path")?, &["png"])?;
        crate::validate_preview_destination(session.scene(), &dest)?;
        if let Some(active) = session.active_rig.as_ref() {
            crate::validate_preview_destination(&active.document.scene, &dest)?;
        }
        if name == "render_preview" {
            let scene = if args["posed_rig"] == true {
                &session
                    .active_rig
                    .as_ref()
                    .ok_or_else(|| err("run rig_auto_bind first"))?
                    .posed
            } else {
                session.scene()
            };
            recorder.recheck_inputs(scene)?;
        }
    }
    if name == "export_model" {
        let dest = Path::new(arg_string(&args, "path")?);
        if dest
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("glb") || e.eq_ignore_ascii_case("gltf"))
        {
            let scene = if args["rig"] == true {
                &session
                    .active_rig
                    .as_ref()
                    .ok_or_else(|| err("run rig_auto_bind first"))?
                    .document
                    .scene
            } else {
                session.scene()
            };
            recorder.recheck_inputs(scene)?;
        }
    }
    run_other(name, args, session, root).map_err(Into::into)
}

fn run_other(name: &str, args: Value, session: &mut Session, root: &Path) -> Result<Value> {
    match name {
        "apply_live_delta" => session.apply_mcp_delta(args),
        "inspect_spatial" if session.live.is_some() && args == json!({}) => {
            Ok(json!({"live":session.live_status()}))
        }
        "load_toolset" => {
            #[derive(serde::Deserialize)]
            #[serde(deny_unknown_fields)]
            struct Request {
                profile: McpToolsetProfile,
            }
            let request: Request = serde_json::from_value(args)
                .map_err(|e| err(format!("invalid toolset profile: {e}")))?;
            let previous = session.toolset_profile;
            session.toolset_profile = request.profile;
            Ok(json!({"profile":request.profile, "previous":previous,
                "list_changed":previous != request.profile, "next":"tools/list"}))
        }
        "propose_next_action" => crate::studio::propose(args, session),
        "import_asset"
        | "analyze_imported_mesh"
        | "auto_retopology"
        | "paint_stroke_3d"
        | "set_paint_layer"
        | "render_painted_preview"
        | "export_painted_glb"
        | "set_animation_curves"
        | "render_animation_strip" => crate::studio::run(name, args, session, root),
        "uv_unwrap" => crate::uv::unwrap(args, session, root),
        "bake_pbr_maps" => crate::uv::bake(args, session, root),
        "rig_auto_bind" => {
            if ["document", "source", "skeleton"]
                .iter()
                .filter(|k| args.get(**k).is_some())
                .count()
                != 1
            {
                return Err(err("provide exactly one of document, source, or skeleton"));
            }
            let mut doc: RigDocument =
                if let Some(path) = args.get("source").and_then(Value::as_str) {
                    rig::read_json(&output_path(root, path, &["json"])?)?
                } else if let Some(v) = args.get("document") {
                    serde_json::from_value(v.clone())
                        .map_err(|e| err(format!("invalid rig document: {e}")))?
                } else if let Some(v) = args.get("skeleton") {
                    RigDocument {
                        scene: session.scene().clone(),
                        skeleton: serde_json::from_value(v.clone())
                            .map_err(|e| err(format!("invalid skeleton: {e}")))?,
                        ..Default::default()
                    }
                } else {
                    return Err(err("source must be a JSON filename"));
                };
            if args.get("skeleton").is_none() {
                crate::resolve_scene_assets(&mut doc.scene, root)?;
            }
            let active = rig::ActiveRig::activate(doc)?;
            let result = json!({"bones":active.document.skeleton.bones.iter().map(|b| &b.name).collect::<Vec<_>>(),
                "skinned_parts":active.document.skins.len(),"vertices":active.document.skins.values().map(Vec::len).sum::<usize>(),"pose":active.bone_pose});
            session.active_rig = Some(active);
            if session
                .cached_uv
                .as_ref()
                .is_some_and(crate::uv::CachedAtlas::uses_rig_bind)
            {
                session.cached_uv = None;
            }
            Ok(result)
        }
        "pose_set" => {
            let bone_pose: BonePose = serde_json::from_value(
                args.get("pose")
                    .cloned()
                    .ok_or_else(|| err("expected pose object"))?,
            )
            .map_err(|e| err(format!("invalid pose: {e}")))?;
            let active = session
                .active_rig
                .as_mut()
                .ok_or_else(|| err("run rig_auto_bind first"))?;
            let skinning = skinning_arg(&args)?.unwrap_or(active.mode);
            active.set_pose(bone_pose, skinning)?;
            Ok(
                json!({"pose":active.bone_pose,"skinning":active.mode,"triangles":active.posed.triangle_count(),"bounds_m":active.posed.bounds()?}),
            )
        }
        "pose_clearance_audit" => {
            let active = session
                .active_rig
                .as_ref()
                .ok_or_else(|| err("run rig_auto_bind first"))?;
            let mode = skinning_arg(&args)?.unwrap_or(active.mode);
            let options = rig::AuditOptions {
                intentional_pairs: args
                    .get("intentional_pairs")
                    .map(|v| serde_json::from_value(v.clone()))
                    .transpose()
                    .map_err(|e| err(format!("invalid intentional_pairs: {e}")))?
                    .unwrap_or_default(),
            };
            let pose = args
                .get("pose")
                .map(|v| serde_json::from_value::<BonePose>(v.clone()))
                .transpose()
                .map_err(|e| err(format!("invalid pose: {e}")))?;
            let report = rig::audit_skeletal_pose(
                &active.document,
                pose.as_ref().unwrap_or(&active.bone_pose),
                mode,
                &options,
            )?;
            Ok(
                json!({"pose":pose.as_ref().unwrap_or(&active.bone_pose),"skinning":mode,"clearance":report}),
            )
        }
        "inspect_scene" => {
            let parts: Vec<_> = session
                .scene()
                .parts
                .iter()
                .map(|p| {
                    json!({
                        "id":p.id,"label":p.label,"parent":p.parent,"contact_role":p.contact_role,"surface_attached":p.surface_attached,"transform":p.transform,
                        "triangle_count":p.mesh.triangle_count(),"material":p.material.name,
                        "modifiers":session.modifiers(&p.id),
                        "world_sockets":session.sockets(&p.id).unwrap_or_default(),
                        "sculpt_layers":session.sculpt_state(&p.id).map(|s|s.layers.iter().map(|l|json!({"name":l.name,"weight":l.weight,"muted":l.muted})).collect::<Vec<_>>()).unwrap_or_default(),
                        "regions":session.sculpt_state(&p.id).map(|s|s.regions.iter().map(|(name,r)|json!({"name":name,"vertices":r.vertex_indices.len()})).collect::<Vec<_>>()).unwrap_or_default()
                    })
                })
                .collect();
            let mut metadata = forge_core::Scene {
                environment: session.scene().environment.clone(),
                decals: session.scene().decals.clone(),
                ..Default::default()
            };
            crate::portable_assets(&mut metadata, &root.join("scene.json"))?;
            Ok(
                json!({"name":session.scene().name,"parts":parts,"revision":session.revision(),
                "joints":session.authoring.joints,"rig_active":session.active_rig.is_some(),
                "cameras":session.scene().cameras,"lights":session.scene().lights,
                "environment":metadata.environment,"decals":metadata.decals,
                "shader_bindings":session.scene().shader_bindings}),
            )
        }
        "render_preview" => {
            let path = arg_string(&args, "path")?;
            let dest = output_path(root, path, &["png"])?;
            let mut cfg = RenderOptions::default();
            cfg.width = opt_dim(&args, "width", cfg.width)?;
            cfg.height = opt_dim(&args, "height", cfg.height)?;
            validate_dimensions(cfg.width, cfg.height)?;
            let mut overlays: SculptOverlays = args
                .get("overlays")
                .cloned()
                .map(|v| {
                    serde_json::from_value(v).map_err(|e| err(format!("invalid overlays: {e}")))
                })
                .transpose()?
                .unwrap_or_default();
            if args.get("use_last_section").and_then(Value::as_bool) == Some(true) {
                overlays
                    .cross_sections
                    .extend_from_slice(session.section_polylines());
            }
            if overlays.cross_sections.len() > 256
                || overlays.cross_sections.iter().map(Vec::len).sum::<usize>() > 60000
                || !overlays.symmetry_offset.is_finite()
                || overlays
                    .cross_sections
                    .iter()
                    .flatten()
                    .any(|p| !p.is_finite())
            {
                return Err(err("nonfinite or oversized diagnostic overlays"));
            }
            let posed_rig = args.get("posed_rig").and_then(Value::as_bool) == Some(true);
            let target = if posed_rig {
                &session
                    .active_rig
                    .as_ref()
                    .ok_or_else(|| err("run rig_auto_bind first"))?
                    .posed
            } else {
                session.scene()
            };
            let beauty = match args.get("beauty") {
                None => false,
                Some(v) => v.as_bool().ok_or_else(|| err("beauty must be a boolean"))?,
            };
            let camera = args
                .get("camera")
                .map(|_| arg_string(&args, "camera"))
                .transpose()?;
            let has_overlay = args.get("overlays").is_some() || args["use_last_section"] == true;
            let page = args
                .get("label_page")
                .map(|v| {
                    v.as_u64()
                        .filter(|n| (1..=u64::from(u32::MAX)).contains(n))
                        .map(|n| n as usize)
                        .ok_or_else(|| err("label_page must be a positive integer"))
                })
                .transpose()?;
            let samples = args
                .get("samples")
                .map(|v| {
                    v.as_u64()
                        .filter(|n| matches!(n, 1 | 4))
                        .map(|n| n as u32)
                        .ok_or_else(|| err("samples must be 1 or 4"))
                })
                .transpose()?;
            if has_overlay && (beauty || camera.is_some() || page.is_some()) {
                return Err(err("overlays require the default diagnostic view"));
            }
            if beauty && page.is_some() {
                return Err(err("label_page requires a diagnostic sheet"));
            }
            if !beauty && samples.is_some() {
                return Err(err("samples requires beauty=true"));
            }
            let mut report = json!({"path":path,"beauty":beauty,"camera":camera,"width":cfg.width,"height":cfg.height,"section_overlays":overlays.cross_sections.len()});
            if beauty {
                let (_, used) =
                    forge_render::render_beauty_sampled(target, &dest, &cfg, camera, samples)?;
                report["samples"] = used.into();
            } else if has_overlay {
                forge_render::render_diagnostic_sheet_with_overlays(
                    target, &dest, &cfg, &overlays,
                )?;
            } else {
                let page = page.unwrap_or(1);
                let (_, pages) =
                    forge_render::render_diagnostic_page(target, &dest, &cfg, camera, page)?;
                report["label_page"] = page.into();
                report["label_pages"] = pages.into();
            }
            Ok(report)
        }
        "export_model" => {
            let path = arg_string(&args, "path")?;
            let rig = args.get("rig").and_then(Value::as_bool) == Some(true);
            if rig {
                let active = session
                    .active_rig
                    .as_ref()
                    .ok_or_else(|| err("run rig_auto_bind first"))?;
                let dest = output_path(root, path, &["glb", "json"])?;
                if dest
                    .extension()
                    .and_then(|s| s.to_str())
                    .is_some_and(|s| s.eq_ignore_ascii_case("glb"))
                {
                    forge_io::export_rig(&active.document, &dest)?;
                } else {
                    let mut doc = active.document.clone();
                    crate::portable_assets(&mut doc.scene, &dest)?;
                    let mut out = std::io::BufWriter::new(std::fs::File::create(dest)?);
                    serde_json::to_writer_pretty(&mut out, &doc)
                        .map_err(|e| err(format!("rig JSON export: {e}")))?;
                    out.flush()?;
                }
            } else {
                let dest = output_path(root, path, &["glb", "gltf", "json", "obj", "stl"])?;
                let mut doc = session.document();
                if dest
                    .extension()
                    .is_some_and(|e| e.eq_ignore_ascii_case("json"))
                {
                    crate::portable_assets(&mut doc.scene, &dest)?;
                }
                forge_io::export_document(&doc, &dest)?;
            }
            Ok(json!({"path":path,"rig":rig}))
        }
        "inspect_spatial" => {
            let v = args
                .get("query")
                .cloned()
                .ok_or_else(|| err("query missing"))?;
            let query: SpatialQuery = serde_json::from_value(v)
                .map_err(|e| err(format!("invalid spatial query: {e}")))?;
            session.inspect_spatial(query)
        }
        "get_changes_since" => {
            let rev = args
                .get("revision")
                .and_then(Value::as_u64)
                .ok_or_else(|| err("revision must be a nonnegative integer"))?;
            if rev > session.revision() {
                return Err(err("revision is newer than the current scene"));
            }
            Ok(
                json!({"current_revision":session.revision(),"oldest_retained_revision":session.oldest_retained_revision(),"history_truncated":rev.saturating_add(1)<session.oldest_retained_revision(),"changes":session.changes_since(rev)}),
            )
        }
        "render_closeup" => {
            let path = arg_string(&args, "path")?;
            let dest = output_path(root, path, &["png"])?;
            let target: CloseTarget = serde_json::from_value(
                args.get("target")
                    .cloned()
                    .ok_or_else(|| err("target missing"))?,
            )
            .map_err(|e| err(format!("invalid target: {e}")))?;
            let style: SculptRenderStyle = args
                .get("style")
                .cloned()
                .map(|v| serde_json::from_value(v).map_err(|e| err(format!("invalid style: {e}"))))
                .transpose()?
                .unwrap_or_default();
            let compare = args
                .get("compare_before")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let (aabb, before) = closeup_target(session, target, compare)?;
            let mut cfg = RenderOptions::default();
            cfg.width = opt_dim(&args, "width", cfg.width)?;
            cfg.height = opt_dim(&args, "height", cfg.height)?;
            validate_dimensions(cfg.width, cfg.height)?;
            forge_render::render_closeup(session.scene(), before, aabb, style, &dest, &cfg)?;
            Ok(
                json!({"path":path,"style":style,"aabb_world_m":aabb,"compared":before.is_some(),"width":cfg.width,"height":cfg.height}),
            )
        }
        _ => Err(err(format!(
            "unknown tool {:?}",
            name.chars().take(80).collect::<String>()
        ))),
    }
}

#[derive(serde::Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum CloseTarget {
    Part { id: String },
    Region { part: String, name: String },
    Joint { id: String },
    LastStroke,
}
fn closeup_target(
    session: &Session,
    target: CloseTarget,
    compare: bool,
) -> Result<(Aabb, Option<&forge_core::Scene>)> {
    if matches!(target, CloseTarget::LastStroke) {
        let (before, b) = session
            .last_stroke_comparison()
            .ok_or_else(|| err("no successful sculpt stroke bounds are available"))?;
        return Ok((b, compare.then_some(before)));
    }
    let bounds = |scene: &forge_core::Scene| -> Result<Aabb> {
        match &target {
            CloseTarget::Part { id } => scene
                .part_world_bounds(id)?
                .ok_or_else(|| err("part has no geometric bounds")),
            CloseTarget::Region { part, name } => session.region_bounds(scene, part, name),
            CloseTarget::Joint { id } => {
                let j = session.joint(id).ok_or_else(|| err("unknown joint"))?;
                let child = scene
                    .part_world_bounds(&j.child)?
                    .ok_or_else(|| err("joint child has no geometry"))?;
                let pivot = if std::ptr::eq(scene, session.scene()) {
                    session
                        .sockets(&j.parent)?
                        .get(&j.parent_socket)
                        .map(|s| s.position)
                } else {
                    None
                };
                let center = pivot.unwrap_or_else(|| child.center());
                let r = (child.size().max_element() * 0.30).max(0.002);
                Ok(Aabb {
                    min: center - forge_core::Vec3::splat(r),
                    max: center + forge_core::Vec3::splat(r),
                })
            }
            CloseTarget::LastStroke => Err(err("no last stroke target")),
        }
    };
    let cur = bounds(session.scene())?;
    let before = if compare {
        Some(
            session
                .last_before()
                .ok_or_else(|| err("no pre-edit revision available for comparison"))?,
        )
    } else {
        None
    };
    let all = before
        .and_then(|s| bounds(s).ok())
        .map_or(cur, |b| cur.union(b));
    Ok((all, before))
}

fn success(id: Value, result: Value) -> Value {
    object([("jsonrpc", text("2.0")), ("id", id), ("result", result)])
}
fn failure(id: Value, code: i32, message: &str) -> Value {
    json!({"jsonrpc":"2.0","id":id,"error":{"code":code,"message":message}})
}

pub fn serve(
    reader: impl BufRead,
    writer: impl Write,
    session: &mut Session,
    output_directory: &Path,
) -> Result<()> {
    let root = output_directory.canonicalize()?;
    if !root.is_dir() {
        return Err(err("MCP output directory must exist"));
    }
    serve_with_root(reader, writer, session, Some(&root))
}

fn serve_with_root(
    reader: impl BufRead,
    mut writer: impl Write,
    session: &mut Session,
    root: Option<&Path>,
) -> Result<()> {
    exchange(reader, session, root, |packet| {
        write_json(&mut writer, packet)
    })
}

/// The doctor consumes these same responses before dropping their schema
/// trees. A writer failure must still stop the session before the next edit.
fn exchange(
    mut reader: impl BufRead,
    session: &mut Session,
    root: Option<&Path>,
    mut emit: impl FnMut(&Value) -> Result<()>,
) -> Result<()> {
    let mut line = Vec::new();
    loop {
        line.clear();
        let n = (&mut reader)
            .take((MAX_LINE + 1) as u64)
            .read_until(b'\n', &mut line)?;
        if n == 0 {
            break;
        }
        if n > MAX_LINE {
            emit(&failure(Value::Null, -32600, "message exceeds size limit"))?;
            break;
        }
        if line.iter().all(u8::is_ascii_whitespace) {
            continue;
        }
        let raw: Value = match serde_json::from_slice(&line) {
            Ok(v) => v,
            Err(_) => {
                emit(&failure(Value::Null, -32700, "parse error"))?;
                continue;
            }
        };
        let profile_before = session.toolset_profile;
        if let Some(result) = dispatch(raw, session, root)? {
            emit(&result)?;
            if session.toolset_profile != profile_before {
                emit(&json!({"jsonrpc":"2.0",
                    "method":"notifications/tools/list_changed"}))?;
            }
        }
    }
    Ok(())
}

fn write_json(writer: &mut impl Write, packet: &Value) -> Result<()> {
    serde_json::to_writer(&mut *writer, packet).map_err(|e| ForgeError(e.to_string()))?;
    writer.write_all(b"\n")?;
    writer.flush()?;
    Ok(())
}

/// Inspections have no telemetry side effects. Never build spatial QA for an
/// estimate and never touch a pending commit, even on a malformed request.
fn preflight_result(id: Value, args: &Value, session: &Session) -> Value {
    let result = if !args.as_object().is_some_and(|m| m.len() == 1) {
        Err(forge_core::KernelDiagnostic::new(
            "preflight.exclusive",
            "",
            "preflight must be passed alone",
            "Send plan_scene_edit with just the preflight field.",
        ))
    } else {
        session
            .preflight(&args["preflight"])
            .map_err(|e| e.under("/preflight"))
    }
    .map_err(|e| crate::EditDiagnostic::from(e).with_patch(args));
    let structured = match &result {
        Ok(estimate) => json!({"ok":true,"result":estimate}),
        Err(e) => {
            json!({"ok":false,"error":e.to_string(),"diagnostic":e,"revision":session.revision(),"read_only":true})
        }
    };
    success(
        id,
        json!({"content":[{"type":"text","text":structured.to_string()}],"structuredContent":structured,"isError":result.is_err()}),
    )
}
fn dispatch(raw: Value, session: &mut Session, root: Option<&Path>) -> Result<Option<Value>> {
    let id = raw.get("id");
    let method = raw.get("method").and_then(Value::as_str);
    if raw.get("jsonrpc").and_then(Value::as_str) != Some("2.0")
        || method.is_none()
        || id.is_some_and(|v| !v.is_string() && !v.is_number() && !v.is_null())
    {
        return Ok(Some(failure(Value::Null, -32600, "invalid request")));
    }
    let Some(id) = id.cloned() else {
        return Ok(None);
    };
    let params = raw.get("params").cloned().unwrap_or_else(|| json!({}));
    let response = match method.unwrap_or_default() {
        "initialize" => {
            let offered = params
                .get("protocolVersion")
                .and_then(Value::as_str)
                .unwrap_or(VERSION);
            let version = match offered {
                "2024-11-05" | "2025-03-26" | "2025-06-18" | "2025-11-25" => offered,
                _ => VERSION,
            };
            success(
                id,
                json!({"protocolVersion":version,"capabilities":{"tools":{"listChanged":true},"prompts":{"listChanged":false}},"instructions":crate::workflow::GUIDE,"serverInfo":{"name":"forge3d","version":env!("CARGO_PKG_VERSION")}}),
            )
        }
        "ping" => success(id, json!({})),
        "tools/list" => {
            let mut items = schemas(session.toolset_profile);
            if session.live.is_some() {
                crate::live::filter_schemas(&mut items);
            }
            success(id, object([("tools", items)]))
        }
        "prompts/list" => success(
            id,
            json!({"prompts":[{"name":crate::workflow::NAME,"description":"The canonical Forge3D sculpting and hard-surface workflow"},
                {"name":crate::workflow::ARTISTIC_NAME,"description":"Inspect imported facts, layer surface paint and block then spline animation"},
                {"name":catalog::PROMPT,"description":"List recipe operations or read a standalone example with its prerequisites and MCP call.",
                    "arguments":[{"name":"op","description":"Optional recipe command such as geo_node_graph. Omit for the compact catalog.","required":false}]}]}),
        ),
        "prompts/get" if params.get("name").and_then(Value::as_str) == Some(catalog::PROMPT) => {
            match catalog::prompt(params.get("arguments")) {
                Ok(body) => success(id, body),
                Err(e) => failure(id, -32602, &e.to_string()),
            }
        }
        "prompts/get" => {
            if let Some(body) = crate::workflow::prompt(params.get("name").and_then(Value::as_str))
            {
                success(
                    id,
                    json!({"description":"Forge3D Agent Workflow Skill","messages":[{"role":"user","content":{"type":"text","text":body}}]}),
                )
            } else {
                failure(id, -32602, "unknown Forge3D prompt")
            }
        }
        "tools/call" => match params.get("name").and_then(Value::as_str) {
            None => failure(id, -32602, "expected tool name"),
            Some(name) => {
                let args = params
                    .get("arguments")
                    .cloned()
                    .unwrap_or_else(|| json!({}));
                if root.is_some()
                    && session.live.is_none()
                    && name == "plan_scene_edit"
                    && args.get("preflight").is_some()
                {
                    return Ok(Some(preflight_result(id, &args, session)));
                }
                let revision = session.revision();
                let compact_inspection = (name == "inspect_scene" && args != json!({}))
                    || (name == "propose_next_action"
                        && matches!(args["focus"].as_str(), Some("visibility" | "exposure")));
                // Reviews contain QA of the candidate. Do not build unrelated
                // QA of the current scene or duplicate it in the model context.
                let compact_review = name == "plan_scene_edit"
                    && (args["review_only"] == true
                        || args["if_revision"]
                            .as_u64()
                            .is_some_and(|expected| expected != revision));
                let mut recorder = frame::Recorder::new(root);
                let result = match root {
                    Some(root) => run_recording(name, args, session, root, &mut recorder),
                    // The in-memory doctor has no filesystem capability.
                    None if name == "inspect_scene" => {
                        run_recording(name, args, session, Path::new(""), &mut recorder)
                    }
                    None => Err(diagnostic::failed(
                        "tool is unavailable in the in-memory probe",
                    )),
                }
                .map_err(|e| e.with_patch(&params["arguments"]));
                // Tool discovery has no geometry dependency. On large imported
                // scenes switching profiles cannot allocate QA BVHs or change
                // the geometry-derived prompt context.
                if name == "load_toolset"
                    || session.live.is_some()
                    || compact_inspection
                    || compact_review
                {
                    let mut structured = match &result {
                        Ok(v) => json!({"ok":true,"result":v}),
                        Err(e) => json!({"ok":false,"error":e.to_string(),"diagnostic":e}),
                    };
                    if compact_review && result.is_err() {
                        structured["read_only"] = true.into();
                        structured["revision"] = revision.into();
                    }
                    return Ok(Some(success(
                        id,
                        recorder.packet(structured, result.is_err()),
                    )));
                }
                let t = session.telemetry()?;
                let qa = session.qa(&t);
                let changed = revision != session.revision();
                if changed {
                    session.update_delta_diagnostics(&t);
                }
                let mut structured = match &result {
                    Ok(v) => json!({"ok":true,"result":v,"telemetry":t,"qa_diagnostics":qa}),
                    Err(e) => {
                        json!({"ok":false,"error":e.to_string(),"diagnostic":e,"telemetry":t,"qa_diagnostics":qa})
                    }
                };
                if changed {
                    structured["state_delta"] = json!(session.last_delta());
                    structured["delta_notes"]=json!("Wall minimum is measured by sampled exact inward rays; AABB and volume scope is edited part for sculpt/pose, otherwise entire scene.");
                }
                success(id, recorder.packet(structured, result.is_err()))
            }
        },
        _ => failure(id, -32601, "method not found"),
    };
    Ok(Some(response))
}

/// Exercise the real schema list, parser, dispatcher and structured response without starting a subprocess.
pub fn doctor_schema_probe() -> Result<usize> {
    let mut session = Session::new("Doctor");
    let requests=concat!(
        "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\",\"params\":{\"protocolVersion\":\"2025-11-25\"}}\n",
        "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/list\"}\n",
        "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"inspect_scene\"}}"
    );
    // Reuse one line buffer. Serialize every response with the production
    // framing, but validate nested schemas in the actual dispatcher output.
    // Parsing a second owned copy of every schema doubles peak allocations.
    let mut written = Vec::with_capacity(128 * 1024);
    let mut response = 0u32;
    let mut count = 0usize;
    exchange(
        std::io::Cursor::new(requests),
        &mut session,
        None,
        |packet| {
            response += 1;
            written.clear();
            write_json(&mut written, packet)?;
            if response == 2 {
                count = check_tool_list(packet, &written)?;
            } else {
                let reply: Value =
                    serde_json::from_slice(&written).map_err(|e| err(e.to_string()))?;
                if reply["jsonrpc"] != "2.0" || reply["id"] != response {
                    return Err(err("MCP response envelope mismatch"));
                }
                match response {
                    1 if reply["result"]["protocolVersion"] == VERSION => {}
                    1 => return Err(err("MCP protocol negotiation failed")),
                    3 if reply["result"]["isError"] == false
                        && reply["result"]["structuredContent"]["qa_diagnostics"].is_object() => {}
                    3 => return Err(err("MCP tools/call did not return structured QA")),
                    _ => return Err(err("unexpected MCP probe response")),
                }
            }
            Ok(())
        },
    )?;
    if response != 3 {
        return Err(err("MCP probe response missing"));
    }
    Ok(count)
}

/// Walk the full in-memory tree and cross-check the serialized list by
/// borrowed name and top-level schema type. The deserializer still consumes
/// the entire wire record, rejecting truncated or malformed packets.
fn check_tool_list(packet: &Value, encoded: &[u8]) -> Result<usize> {
    use serde::Deserialize;
    #[derive(Deserialize)]
    struct Envelope<'a> {
        jsonrpc: &'a str,
        id: u32,
        #[serde(borrow)]
        result: List<'a>,
    }
    #[derive(Deserialize)]
    struct List<'a> {
        #[serde(borrow)]
        tools: Vec<Entry<'a>>,
    }
    #[derive(Deserialize)]
    struct Entry<'a> {
        name: &'a str,
        #[serde(borrow, rename = "inputSchema")]
        input: Kind<'a>,
    }
    #[derive(Deserialize)]
    struct Kind<'a> {
        #[serde(rename = "type")]
        kind: &'a str,
    }
    let wire: Envelope<'_> = serde_json::from_slice(encoded).map_err(|e| err(e.to_string()))?;
    let schema = packet["result"]["tools"]
        .as_array()
        .ok_or_else(|| err("MCP tools/list did not return an array"))?;
    if wire.jsonrpc != "2.0"
        || wire.id != 2
        || schema.len() != CORE_TOOLS.len()
        || wire.result.tools.len() != schema.len()
        || !CORE_TOOLS
            .iter()
            .all(|name| wire.result.tools.iter().any(|s| s.name == *name))
    {
        return Err(err(
            "MCP tool schema names do not match the registered dispatcher",
        ));
    }
    for (entry, emitted) in schema.iter().zip(wire.result.tools) {
        if entry["name"] != emitted.name {
            return Err(err("serialized MCP tool name mismatch"));
        }
        check_schema(&entry["inputSchema"])?;
        if entry["inputSchema"]["type"] != "object" || emitted.input.kind != "object" {
            return Err(err("top-level MCP input schema is not an object"));
        }
    }
    Ok(schema.len())
}
fn check_schema(s: &Value) -> Result<()> {
    if let Some(variants) = s.get("oneOf").and_then(Value::as_array) {
        if variants.is_empty() {
            return Err(err("empty oneOf"));
        }
        for variant in variants {
            // XOR selectors on a single closed object can require a field
            // without having to duplicate the full object schema.
            if let (Some(fields), Some(required)) =
                (s["properties"].as_object(), variant["required"].as_array())
            {
                if variant.as_object().is_some_and(|v| v.len() == 1)
                    && !required.is_empty()
                    && required
                        .iter()
                        .all(|k| k.as_str().is_some_and(|key| fields.contains_key(key)))
                {
                    continue;
                }
            }
            check_schema(variant)?;
        }
        if s.get("type").is_none() {
            return Ok(());
        }
    }
    if s.get("const").is_some() {
        return Ok(());
    }
    match s["type"].as_str() {
        Some("object") => {
            let p = s["properties"]
                .as_object()
                .ok_or_else(|| err("invalid object schema properties"))?;
            let required = s["required"]
                .as_array()
                .ok_or_else(|| err("invalid object schema required list"))?;
            if !required
                .iter()
                .all(|k| k.as_str().is_some_and(|name| p.contains_key(name)))
            {
                return Err(err("required schema field missing from properties"));
            }
            for sub in p.values() {
                check_schema(sub)?;
            }
            if let Some(map_value) = s.get("additionalProperties").filter(|v| v.is_object()) {
                check_schema(map_value)?;
            }
        }
        Some("array") => check_schema(&s["items"])?,
        Some("number" | "integer" | "string" | "boolean" | "null") => (),
        _ => return Err(err("unknown schema node")),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;
    #[test]
    fn doctor_checks_both_schema_content_and_emitted_wire() {
        let mut packet = success(
            json!(2),
            object([("tools", schemas(McpToolsetProfile::Core))]),
        );
        let mut wire = Vec::new();
        write_json(&mut wire, &packet).unwrap();
        assert_eq!(check_tool_list(&packet, &wire).unwrap(), CORE_TOOLS.len());
        assert!(check_tool_list(&packet, &wire[..wire.len() / 2]).is_err());
        let mut changed = packet.clone();
        changed["result"]["tools"][0]["name"] = json!("different");
        assert!(check_tool_list(&packet, &serde_json::to_vec(&changed).unwrap()).is_err());
        changed["result"]["tools"][0]["name"] = packet["result"]["tools"][0]["name"].clone();
        changed["result"]["tools"][0]["inputSchema"]["type"] = json!("array");
        assert!(check_tool_list(&packet, &serde_json::to_vec(&changed).unwrap()).is_err());
        packet["result"]["tools"][0]["inputSchema"]["properties"]["broken"] =
            json!({"type":"inexistent"});
        assert!(check_tool_list(&packet, &wire).is_err());
    }

    #[test]
    fn failed_reply_stops_the_reader_before_the_next_request() {
        let mut session = Session::new("no partial follow-up");
        let input = concat!(
            "{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"ping\"}\n",
            "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"ping\"}\n"
        );
        let mut reader = Cursor::new(input);
        let mut called = 0;
        let result = exchange(&mut reader, &mut session, None, |_| {
            called += 1;
            Err(err("test output unavailable"))
        });
        assert!(result.is_err());
        assert_eq!(called, 1);
        assert_eq!(reader.position() as usize, input.find('\n').unwrap() + 1);
    }

    #[test]
    fn schema_probe_accepts_explicit_resets_but_rejects_invalid_variants() {
        assert!(check_schema(&one_of(vec![vecn(2), json!({"type":"null"})])).is_ok());
        assert!(check_schema(&one_of(vec![vecn(2), json!({"type":"nullable"})])).is_err());
        assert!(check_schema(&json!({"type":null})).is_err());
    }
    #[test]
    fn skeletal_mcp_roundtrip_keeps_active_pose_after_bad_request() {
        assert_eq!(doctor_schema_probe().unwrap(), CORE_TOOLS.len());
        let dir = std::env::current_dir().unwrap();
        let mut session = Session::new("rig MCP fixture");
        let requests = [
            (
                "create_part",
                json!({"id":"hinge","primitive":{"type":"box","size":[0.05,0.05,0.05]}}),
            ),
            (
                "rig_auto_bind",
                json!({"skeleton":{"bones":[{"name":"hinge","parent":null}]}}),
            ),
            (
                "pose_set",
                json!({"pose":{"hinge":[0.,0.,0.38268343,0.92387953]},"skinning":"dual_quaternion"}),
            ),
            ("pose_set", json!({"pose":{"unknown":[0.,0.,0.,1.]}})),
            ("pose_clearance_audit", json!({})),
        ];
        let requests: Vec<_> = requests.into_iter().enumerate().map(|(i,(name,arguments))| json!({
            "jsonrpc":"2.0","id":i,"method":"tools/call","params":{"name":name,"arguments":arguments}
        }).to_string()).collect();
        let mut out = Vec::new();
        serve(
            Cursor::new(requests.join("\n")),
            &mut out,
            &mut session,
            &dir,
        )
        .unwrap();
        let responses: Vec<Value> = serde_json::Deserializer::from_slice(&out)
            .into_iter::<Value>()
            .map(|v| v.unwrap())
            .collect();
        for (i, p) in responses.iter().enumerate() {
            assert_eq!(p["result"]["isError"], i == 3, "{p}");
        }
        let result = &responses[4]["result"]["structuredContent"]["result"];
        assert_eq!(
            result["pose"],
            responses[2]["result"]["structuredContent"]["result"]["pose"]
        );
        assert_eq!(result["skinning"], "dual_quaternion");
        assert_eq!(result["clearance"]["passed"], true);
        assert_eq!(session.revision(), 1);
    }
    #[test]
    fn all_profiles_are_stable_scoped_and_the_switch_is_announced() {
        let all = [
            (McpToolsetProfile::Core, "create_part", "sculpt_stamp"),
            (McpToolsetProfile::Sculpt, "sculpt_stamp", "bake_pbr_maps"),
            (
                McpToolsetProfile::Paint,
                "paint_stroke_3d",
                "set_animation_curves",
            ),
            (
                McpToolsetProfile::RigAnim,
                "set_animation_curves",
                "sculpt_stamp",
            ),
            (
                McpToolsetProfile::RenderQa,
                "render_animation_strip",
                "sculpt_stamp",
            ),
        ];
        for (phase, present, absent) in all {
            let first = schemas(phase);
            assert_eq!(first, schemas(phase));
            let list = first.as_array().unwrap();
            assert!(list.iter().any(|v| v["name"] == present));
            assert!(!list.iter().any(|v| v["name"] == absent));
            for entry in list {
                check_schema(&entry["inputSchema"]).unwrap();
            }
        }

        let root = std::env::current_dir().unwrap();
        let mut session = Session::new("lazy toolset");
        let req = [
            json!({"jsonrpc":"2.0","id":1,"method":"initialize"}),
            json!({"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"load_toolset","arguments":{"profile":"paint"}}}),
            json!({"jsonrpc":"2.0","id":3,"method":"tools/list"}),
            json!({"jsonrpc":"2.0","id":4,"method":"prompts/get","params":{"name":"forge3d_artistic_paint_and_animation"}}),
        ].into_iter().map(|v|v.to_string()).collect::<Vec<_>>().join("\n");
        let mut out = Vec::new();
        serve(Cursor::new(req), &mut out, &mut session, &root).unwrap();
        let packets = serde_json::Deserializer::from_slice(&out)
            .into_iter::<Value>()
            .collect::<std::result::Result<Vec<_>, _>>()
            .unwrap();
        assert_eq!(packets.len(), 5);
        assert_eq!(
            packets[0]["result"]["capabilities"]["tools"]["listChanged"],
            true
        );
        assert_eq!(
            packets[1]["result"]["structuredContent"]["result"]["profile"],
            "paint"
        );
        assert!(packets[1]["result"]["structuredContent"]
            .get("telemetry")
            .is_none());
        assert_eq!(packets[2]["method"], "notifications/tools/list_changed");
        assert_eq!(
            packets[3]["result"]["tools"],
            schemas(McpToolsetProfile::Paint)
        );
        assert!(packets[4]["result"]["messages"][0]["content"]["text"]
            .as_str()
            .unwrap()
            .contains("Stepped"));
        assert_eq!(session.revision(), 0);
    }
    #[test]
    fn mcp_round_trip_and_bad_paths() {
        let root = std::env::current_dir().unwrap();
        let mut s = Session::new("MCP test");
        let requests = [
            json!({"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18"}}),
            json!({"jsonrpc":"2.0","method":"notifications/initialized"}),
            json!({"jsonrpc":"2.0","id":2,"method":"tools/list"}),
            json!({"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"create_part","arguments":{"id":"part","primitive":{"type":"box","size":[2,1,1]}}}}),
            json!({"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"export_model","arguments":{"path":"../outside.glb"}}}),
            json!({"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"inspect_scene"}}),
        ];
        let input = requests
            .iter()
            .map(|r| r.to_string())
            .collect::<Vec<_>>()
            .join("\n");
        let mut output = Vec::new();
        serve(Cursor::new(input), &mut output, &mut s, &root).unwrap();
        let out = String::from_utf8(output).unwrap();
        let p = out
            .lines()
            .map(|l| serde_json::from_str::<Value>(l).unwrap())
            .collect::<Vec<_>>();
        assert_eq!(p.len(), 5);
        assert_eq!(p[0]["result"]["protocolVersion"], "2025-06-18");
        assert_eq!(
            p[1]["result"]["tools"].as_array().unwrap().len(),
            CORE_TOOLS.len()
        );
        assert_eq!(
            p[2]["result"]["structuredContent"]["qa_diagnostics"]["bounding_box"]["centimeters"]
                ["size"][0],
            200.0
        );
        assert_eq!(
            p[3]["result"]["structuredContent"]["qa_diagnostics"]["watertight"],
            true
        );
        assert_eq!(
            p[2]["result"]["structuredContent"]["telemetry"]["triangle_count"],
            12
        );
        assert_eq!(p[3]["result"]["isError"], true);
        assert_eq!(
            p[4]["result"]["structuredContent"]["result"]["parts"][0]["id"],
            "part"
        );
    }
}
