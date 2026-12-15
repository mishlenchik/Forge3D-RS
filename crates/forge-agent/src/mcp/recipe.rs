//! One wire vocabulary: CLI recipes reuse MCP's concrete authoring schemas.
//! Semantic constraints such as graph topology remain the validator's job.
use super::*;

pub const YAML_EXAMPLE: &str = include_str!("example.yaml");

fn vector(n: u32, item: Value) -> Value {
    object([
        ("type", text("array")),
        ("items", item),
        ("minItems", n.into()),
        ("maxItems", n.into()),
    ])
}
fn unit() -> Value {
    json!({"type":"number","minimum":0,"maximum":1})
}
fn nonnegative() -> Value {
    json!({"type":"number","minimum":0})
}
fn name() -> Value {
    json!({"type":"string","minLength":1,"maxLength":256,"pattern":"\\S"})
}
pub(crate) const MATERIAL_PRESETS: &[&str] = &[
    "anodized_metal",
    "matte_clay",
    "brushed_steel",
    "frosted_glass",
    "satin_ceramic",
    "emissive_accent",
    "anodized_aluminum",
    "matte_powdercoat",
    "warm_brass",
    "frosted_acrylic",
    "emissive_led",
];

pub(super) fn material() -> Value {
    one_of(vec![
        enum_of(MATERIAL_PRESETS),
        schema(
            json!({"name":string(),"base_color":vector(4,unit()),"metallic":unit(),"roughness":unit(),"emissive":vector(3,nonnegative()),"transmission":unit()}),
            &[],
        ),
    ])
}
pub(super) fn transform() -> Value {
    let mut t = schema(
        json!({"translation":vecn(3),"rotation":vecn(4),"rotation_deg":vecn(3),"scale":vector(3,json!({"type":"number","not":{"const":0}}))}),
        &[],
    );
    t["not"] = json!({"required":["rotation","rotation_deg"]});
    t["description"] = text("Local metres; fixed axes X, Y, Z in degrees or a quaternion [x,y,z,w], not both. Omitted components use identity.");
    t
}
pub(super) fn environment() -> Value {
    let mut e = schema(
        json!({
            "sky_color":vector(3,nonnegative()),"sky_top":vector(3,nonnegative()),
            "hdri_preset":{"type":"string","enum":crate::assets::SKY_PRESETS},
            "hdri_path":{"type":"string","maxLength":256,"pattern":"[.]([hH][dD][rR]|[pP][nN][gG])$",
                "description":"Relative path to a lat-long Radiance HDR or still PNG image."},
            "exposure":scalar_limits(-32.,32.),"fog_density":nonnegative(),
            "fog_height_falloff":nonnegative(),"fog_base_height":number(),
            "fog_color":vector(3,nonnegative()),"world_light_path":{"type":"boolean"}
        }),
        &[],
    );
    e["not"] = json!({"required":["hdri_preset","hdri_path"]});
    e["description"] = text("Linear RGB bottom and optional top; exposure in stops. Fog density and exponential height falloff in inverse metres, base height in world Y metres. Use only one HDRI source.");
    e
}
pub(super) fn light() -> Value {
    let mut l = schema(
        json!({
            "name":name(),"kind":enum_of(&["point","spot","directional"]),
            "direction":vecn(3),"position":vecn(3),"color":vector(3,nonnegative()),
            "intensity":nonnegative(),"range":nonnegative(),"radius":nonnegative(),
            "inner_cone_deg":{"type":"number","minimum":0,"exclusiveMaximum":90},
            "outer_cone_deg":{"type":"number","exclusiveMinimum":0,"maximum":90},
            "soft_shadows":{"type":"boolean"}
        }),
        &[],
    );
    l["description"] = text("Unique name. Light travels along direction. Range 0 is unbounded. Half-cone angles require inner < outer.");
    l
}
pub(super) fn camera() -> Value {
    let mut c = schema(
        json!({
            "name":name(),"position":vecn(3),"target":vecn(3),
            "fov_deg":{"type":"number","exclusiveMinimum":0,"exclusiveMaximum":180},
            "focal_distance":{"type":"number","exclusiveMinimum":0},"aperture":nonnegative()
        }),
        &[],
    );
    c["description"] = text("Perspective camera. position and target must differ; setting an existing name replaces that camera.");
    c
}
pub(super) fn decal() -> Value {
    let mut d = schema(
        json!({
            "target":name(),"face":enum_of(&["pos_x","neg_x","pos_y","neg_y","pos_z","neg_z","uv"]),
            "center":vector(2,unit()),"size":vector(2,json!({"type":"number","exclusiveMinimum":0,"maximum":1})),
            "rotation_deg":number(),"color":vector(4,unit()),
            "pattern":enum_of(&["rings","stripes","snowflakes","stencil"]),
            "image":{"type":"string","pattern":"[.][pP][nN][gG]$"},
            "stencil":{"type":"array","minItems":1,"maxItems":256,"items":{"type":"string","pattern":"^[.#]{1,256}$"}}
        }),
        &["target"],
    );
    d["oneOf"] = json!([{"required":["pattern"]},{"required":["image"]}]);
    d["if"] = json!({"required":["pattern"],"properties":{"pattern":{"const":"stencil"}}});
    d["then"] = json!({"required":["stencil"]});
    d["else"] = json!({"not":{"required":["stencil"]}});
    d["description"] = text("Face coordinates 0..1, origin bottom left. Rectangular stencil: # ink, . clear. Or a local still PNG up to 4096².");
    d
}

fn socket(constant: Value) -> Value {
    one_of(vec![
        schema(object([("constant", constant)]), &["constant"]),
        schema(object([("node", integer_range(0, 255))]), &["node"]),
    ])
}
fn shader_nodes() -> Value {
    let scale = json!({"type":"number","minimum":0.000001,"maximum":1000000});
    let scalar = socket(unit());
    let color = socket(vector(3, unit()));
    let stop = schema(
        json!({"at":unit(),"linear_rgb":vector(3,unit())}),
        &["at", "linear_rgb"],
    );
    one_of(vec![
        tagged(
            "noise",
            [
                ("scale", scale.clone()),
                ("octaves", integer_range(1, 16)),
                ("seed", integer_range(0, u32::MAX)),
            ],
            &["scale", "octaves", "seed"],
        ),
        tagged(
            "voronoi",
            [
                ("scale", scale.clone()),
                ("jitter", unit()),
                ("seed", integer_range(0, u32::MAX)),
            ],
            &["scale", "jitter", "seed"],
        ),
        tagged(
            "brick",
            [
                (
                    "size_m",
                    vector(2, json!({"type":"number","exclusiveMinimum":0})),
                ),
                (
                    "mortar_m",
                    json!({"type":"number","minimum":0,"description":"Joint width in metres, less than half the shorter side."}),
                ),
                ("seed", integer_range(0, u32::MAX)),
            ],
            &["size_m", "mortar_m"],
        ),
        tagged("curvature_pointiness", [("gain", scale)], &["gain"]),
        tagged(
            "color_ramp",
            [
                ("factor", scalar.clone()),
                (
                    "stops",
                    object([
                        ("type", text("array")),
                        ("items", stop),
                        ("minItems", 2.into()),
                        ("maxItems", 64.into()),
                    ]),
                ),
            ],
            &["factor", "stops"],
        ),
        tagged(
            "principled_bsdf",
            [
                ("base_color", color),
                ("roughness", scalar.clone()),
                ("metallic", scalar.clone()),
                (
                    "subsurface",
                    schema(
                        object([
                            ("weight", scalar.clone()),
                            ("radius_m", vector(3, scalar_limits(0., 100.))),
                        ]),
                        &["weight", "radius_m"],
                    ),
                ),
                (
                    "transmission",
                    schema(
                        object([("weight", scalar), ("ior", scalar_limits(1., 4.))]),
                        &["weight", "ior"],
                    ),
                ),
            ],
            &[
                "base_color",
                "roughness",
                "metallic",
                "subsurface",
                "transmission",
            ],
        ),
    ])
}
pub(super) fn binding() -> Value {
    let world = schema(
        object([
            ("hdri_key", name()),
            ("lighting_strength", scalar_limits(0., 1e6)),
            ("camera_backdrop", socket(vector(3, unit()))),
        ]),
        &["hdri_key", "lighting_strength", "camera_backdrop"],
    );
    let graph = schema(
        object([
            (
                "nodes",
                object([
                    ("type", text("array")),
                    ("items", shader_nodes()),
                    ("minItems", 1.into()),
                    ("maxItems", 256.into()),
                ]),
            ),
            ("surface", integer_range(0, 255)),
            ("world", world),
        ]),
        &["nodes", "surface", "world"],
    );
    let mut b = schema(
        object([("part", name()), ("material", name()), ("graph", graph)]),
        &["graph"],
    );
    b["oneOf"] = json!([{"required":["part"]},{"required":["material"]}]);
    b["description"] = text("Part override or material-wide binding. Zero-based inputs must reference earlier nodes of the correct type. Color ramp stops strictly increase. Surface selects a principled_bsdf.");
    b
}

pub(super) const OPS: &[&str] = &[
    "create_part",
    "geo_node_graph",
    "physics_sim",
    "transform_part",
    "apply_modifier",
    "add_modifier",
    "remove_modifier",
    "move_modifier",
    "offset_face_uv",
    "set_socket",
    "attach_part",
    "boolean_op",
    "set_material",
    "set_environment",
    "add_light",
    "set_camera",
    "apply_decal",
    "assign_shader_graph",
    "sculpt_stroke",
    "sculpt_stamp",
    "remesh_isotropic",
    "manage_sculpt_layer",
    "manage_mask_region",
    "pose_joint",
    "checkpoint",
    "rollback",
];

pub(super) const SCHEMA_URI: &str = "https://json-schema.org/draft/2020-12/schema";

pub(super) fn definitions(query: ToolQuery<'_>) -> serde_json::Map<String, Value> {
    let mut defs = serde_json::Map::new();
    for mut item in tool_list(query) {
        let op = item["name"].as_str().unwrap().to_owned();
        let mut shape = item["inputSchema"].take();
        shape["description"] = item["description"].take();
        if !matches!(query, ToolQuery::Catalog) {
            shape["properties"]["op"] = if op == "attach_part" {
                enum_of(&["attach_part", "attach_to"])
            } else {
                json!({"const":op})
            };
            shape["required"].as_array_mut().unwrap().push(text("op"));
            match op.as_str() {
                "transform_part" => {
                    shape["anyOf"] = json!([{"required":["transform"]},{"required":["placement"]}])
                }
                "sculpt_stamp" => {
                    shape["oneOf"] =
                        json!([{"required":["point"]},{"required":["uv"]},{"required":["ray"]}])
                }
                _ => {}
            }
        }
        defs.insert(op, shape);
    }
    defs
}

/// Includes every executable Command, not just the initial MCP profile.
/// Tool wrappers, path-taking exporters, and profile changes are not recipes.
pub fn recipe_schema() -> Value {
    let defs = definitions(ToolQuery::Recipe);
    debug_assert_eq!(OPS.len(), defs.len());
    let variants: Vec<_> = OPS
        .iter()
        .map(|op| json!({"$ref":format!("#/$defs/{op}")}))
        .collect();
    let mut doc = schema(
        json!({"name":string(),"commands":arr(one_of(variants))}),
        &["commands"],
    );
    doc["$schema"] = text(SCHEMA_URI);
    doc["title"] = text(concat!("Forge3D-RS ", env!("CARGO_PKG_VERSION"), " recipe"));
    doc["description"]=text("Apply commands in order. Metres, +Y up, linear color. Validate semantic references, geometry, graph sockets and file access with forge3d validate.");
    doc["$defs"] = Value::Object(defs);
    doc
}

pub(super) fn handshake() -> Vec<Value> {
    vec![
        json!({"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":VERSION,"capabilities":{},"clientInfo":{"name":"forge3d-example","version":env!("CARGO_PKG_VERSION")}}}),
        json!({"jsonrpc":"2.0","method":"notifications/initialized"}),
    ]
}

/// Emit newline-ready MCP calls from the same literal as the YAML example.
/// No external scripting language, copied shader graphs or placeholder IDs.
pub fn example_requests() -> Result<Vec<Value>> {
    let example: Value = serde_yaml::from_str(YAML_EXAMPLE).map_err(|e| err(e.to_string()))?;
    let mut requests = handshake();
    requests.push(json!({"jsonrpc":"2.0","id":2,"method":"tools/list"}));
    let mut call = |op: &str, args: Value| {
        let id = requests.len();
        requests.push(json!({"jsonrpc":"2.0","id":id,"method":"tools/call","params":{"name":op,"arguments":args}}));
    };
    for command in example["commands"]
        .as_array()
        .ok_or_else(|| err("missing example commands"))?
    {
        let mut args = command.clone();
        let op = args
            .as_object_mut()
            .and_then(|obj| obj.remove("op"))
            .ok_or_else(|| err("missing example operation"))?;
        call(
            op.as_str()
                .ok_or_else(|| err("invalid example operation"))?,
            args,
        );
    }
    call("inspect_scene", json!({}));
    call("load_toolset", json!({"profile":"render_qa"}));
    requests.push(json!({"jsonrpc":"2.0","id":requests.len(),"method":"tools/list"}));
    for (tool, args) in [
        (
            "render_preview",
            json!({"path":"dusk-beauty.png","beauty":true,"camera":"street","width":960,"height":640}),
        ),
        (
            "render_preview",
            json!({"path":"dusk-diagnostic.png","width":1280,"height":960}),
        ),
        ("export_model", json!({"path":"dusk.glb"})),
    ] {
        requests.push(json!({"jsonrpc":"2.0","id":requests.len(),"method":"tools/call","params":{"name":tool,"arguments":args}}));
    }
    Ok(requests)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn complete_dusk_recipe_passes_review_without_publishing_or_weakening_qa() {
        let example: Value = serde_yaml::from_str(YAML_EXAMPLE).unwrap();
        let mut session = Session::new("Dusk review");
        let review = crate::transaction::execute(
            json!({"commands":example["commands"],
            "if_revision":0,"review_only":true}),
            &mut session,
        )
        .unwrap();
        assert_eq!(review["candidate"]["part_count"], 3);
        assert_eq!(review["qa"]["self_contact_pairs_by_part"], json!({}));
        assert!(review.get("planHash").is_none());
        assert_eq!(session.revision(), 0);
        assert!(session.scene().parts.is_empty());
    }

    #[test]
    fn schema_matches_command_discovery_and_reference_recipe() {
        let schema = recipe_schema();
        assert_eq!(schema["$defs"].as_object().unwrap().len(), 26);
        let example: Value = serde_yaml::from_str(YAML_EXAMPLE).unwrap();
        let mut s = Session::new("Dusk");
        for item in example["commands"].as_array().unwrap() {
            let name = item["op"].as_str().unwrap();
            assert_eq!(schema["$defs"][name]["properties"]["op"]["const"], name);
            s.execute(serde_json::from_value(item.clone()).unwrap())
                .unwrap();
        }
        assert!(s.scene().shader_for(&s.scene().parts[0]).is_some());
        assert_eq!(s.scene().lights.len(), 3);
        assert_eq!(s.scene().decals.len(), 1);
        assert_eq!(s.scene().cameras[0].name, "street");
        assert_eq!(s.scene().parts[0].transform.rotation_deg, None);
        assert!(s.telemetry().unwrap().overlap_warnings.is_empty());
    }

    #[test]
    fn invalid_advanced_edits_leave_revision_unchanged() {
        let mut s = Session::new("Atomic");
        let root = std::env::current_dir().unwrap();
        let call = |s: &mut Session, name: &str, args: Value| run_tool(name, args, s, &root);
        call(&mut s, "set_camera", json!({"camera":{"name":"side"}})).unwrap();
        call(
            &mut s,
            "set_camera",
            json!({"camera":{"name":"side","fov_deg":60}}),
        )
        .unwrap();
        assert_eq!(s.scene().cameras.len(), 1);
        assert_eq!(s.scene().cameras[0].fov_deg, 60.);
        call(&mut s, "add_light", json!({"light":{"name":"moon"}})).unwrap();
        let initial = s.revision();
        for (op, args) in [
            (
                "render_preview",
                json!({"path":"bad.png","beauty":true,"label_page":1}),
            ),
            ("render_preview", json!({"path":"bad.png","samples":4})),
            (
                "render_preview",
                json!({"path":"bad.png","beauty":true,"samples":2}),
            ),
            ("render_preview", json!({"path":"bad.png","label_page":0})),
            (
                "render_preview",
                json!({"path":"bad.png","label_page":1,"overlays":{}}),
            ),
            (
                "set_environment",
                json!({"environment":{"hdri_path":"../bad.hdr"}}),
            ),
            ("set_camera", json!({"camera":{"fov_deg":180}})),
            ("add_light", json!({"light":{"name":"moon"}})),
            (
                "apply_decal",
                json!({"decal":{"target":"missing","pattern":"rings"}}),
            ),
            (
                "plan_scene_edit",
                json!({"commands":[{"op":"apply_decal","decal":{"target":"x","image":"../outside.png"}}]}),
            ),
            (
                "create_part",
                json!({"id":"bad","primitive":{"type":"box","size":[1,1,1]},"transform":{"rotation":[0,0,0,1],"rotation_deg":[0,0,1]}}),
            ),
        ] {
            assert!(call(&mut s, op, args).is_err(), "{op}");
            assert_eq!(s.revision(), initial);
        }
    }
}
