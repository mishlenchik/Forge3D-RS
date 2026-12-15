//! Bounded, stateless MCP inspection. Empty arguments retain the original
//! detailed response. Opt-in pages do not allocate telemetry or spatial QA.
use super::*;
use crate::diagnostic::field;
use serde::Deserialize;

const PAGE_BYTES: usize = 3072;
const MAX_ROWS: u32 = 32;
const MAX_FILTER: usize = 128;

#[derive(Clone, Copy, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
enum View {
    Summary,
    Parts,
    Frame,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Request {
    view: View,
    if_revision: Option<u64>,
    limit: Option<u32>,
    offset: Option<usize>,
    id_prefix: Option<String>,
    parent: Option<String>,
    material: Option<String>,
    #[serde(default)]
    include_bounds: bool,
    camera: Option<String>,
    aspect_ratio: Option<f32>,
    include_image: Option<bool>,
    focus_part: Option<String>,
}

pub(super) fn input_schema() -> Value {
    let filter = || json!({"type":"string","minLength":1,"maxLength":MAX_FILTER,"description":"Case-sensitive; up to 128 UTF-8 bytes."});
    let mut input = schema(
        json!({
            "view":enum_of(&["summary","parts","frame"]),
            "camera":string(),"aspect_ratio":scalar_limits(0.1,10.),
            "include_image":{"type":"boolean","default":false,"description":"Attach the CPU beauty PNG in MCP content[1], up to 256 pixels on its longest side. Applies to view:frame only."},
            "focus_part":frame::focus_schema(),
            "limit":integer_range(1,MAX_ROWS),
            "offset":integer(),
            "if_revision":integer(),
            "include_bounds":{"type":"boolean","description":"Measure world-space AABBs in metres. Off by default."},
            "id_prefix":filter(),"parent":filter(),"material":filter(),
        }),
        &[],
    );
    input["dependentRequired"] = json!({"offset":["if_revision","view"]});
    input["if"] = json!({"minProperties":1});
    input["then"] = json!({"required":["view"]});
    input["allOf"] = json!([
        {"if":{"properties":{"view":{"enum":["summary","frame"]}},"required":["view"]},
            "then":{"not":{"anyOf":[{"required":["limit"]},{"required":["offset"]},{"required":["id_prefix"]},{"required":["parent"]},{"required":["material"]}]}}},
        {"if":{"properties":{"view":{"const":"frame"}},"required":["view"]},
            "then":{"not":{"required":["include_bounds"]}},
            "else":{"not":{"anyOf":[{"required":["camera"]},{"required":["aspect_ratio"]},{"required":["include_image"]},{"required":["focus_part"]}]}}}
    ]);
    input
}

/// Display-only strings are clipped by UTF-8 bytes, never part IDs.
fn short(s: &str) -> String {
    if s.len() <= 80 {
        return s.into();
    }
    let mut end = 80;
    while !s.is_char_boundary(end) {
        end -= 1;
    }
    format!("{}…", &s[..end])
}

impl Request {
    fn matches(&self, p: &forge_core::Part) -> bool {
        self.id_prefix.as_ref().is_none_or(|v| p.id.starts_with(v))
            && self
                .parent
                .as_ref()
                .is_none_or(|v| p.parent.as_ref() == Some(v))
            && self.material.as_ref().is_none_or(|v| &p.material.name == v)
    }
    fn check(&self, session: &Session) -> DiagnosticResult<()> {
        let revision = session.revision();
        if let Some(base) = self.if_revision {
            if base != revision {
                return Err(field("inspect.stale_revision","/if_revision",format!("requested revision {base}, current revision {revision}"),
                    "The scene changed. Discard older pages and restart without offset or if_revision."));
            }
        }
        if self.view != View::Frame
            && (self.camera.is_some()
                || self.aspect_ratio.is_some()
                || self.focus_part.is_some()
                || self.include_image.is_some())
        {
            return Err(field(
                "inspect.frame_options",
                "/view",
                "camera, aspect_ratio, focus_part and include_image require the frame view",
                "Choose view: frame or omit all frame options.",
            ));
        }
        if self.view != View::Parts
            && (self.limit.is_some()
                || self.offset.is_some()
                || self.id_prefix.is_some()
                || self.parent.is_some()
                || self.material.is_some())
        {
            return Err(field(
                if self.view == View::Frame {
                    "inspect.frame_options"
                } else {
                    "inspect.summary_options"
                },
                "/view",
                "this view does not take page or filter options",
                "Use view: parts to filter or paginate individual parts.",
            ));
        }
        if self.offset.is_some() && self.if_revision.is_none() {
            return Err(field(
                "inspect.revision_required",
                "/if_revision",
                "offset requires if_revision",
                "Use the returned next.arguments unchanged or restart at the first page.",
            ));
        }
        if self
            .offset
            .is_some_and(|offset| offset > session.scene().parts.len())
        {
            return Err(field(
                "inspect.offset",
                "/offset",
                "offset is beyond this scene",
                "Use next.arguments from the preceding page.",
            ));
        }
        if self
            .limit
            .is_some_and(|limit| !(1..=MAX_ROWS).contains(&limit))
        {
            return Err(field(
                "inspect.limit",
                "/limit",
                "limit must be between 1 and 32",
                "Use a small page size, for example 8.",
            ));
        }
        for (path, key) in [
            ("/id_prefix", &self.id_prefix),
            ("/parent", &self.parent),
            ("/material", &self.material),
        ] {
            if key.as_ref().is_some_and(|s| {
                s.is_empty() || s.len() > MAX_FILTER || s.chars().any(char::is_control)
            }) {
                return Err(field(
                    "inspect.filter",
                    path,
                    "invalid filter",
                    "Pass 1–128 UTF-8 bytes without control characters.",
                ));
            }
        }
        Ok(())
    }
}

pub(super) fn query(
    mut args: Value,
    session: &Session,
    recorder: &mut frame::Recorder<'_>,
) -> DiagnosticResult<Value> {
    if args
        .as_object()
        .is_some_and(|v| v.values().any(Value::is_null))
    {
        return Err(field(
            "inspect.request",
            "",
            "null is not an inspection option",
            "Omit unset filters or page options.",
        ));
    }
    let req = Request::deserialize(&args).map_err(|e| {
        field(
            "inspect.request",
            "",
            format!("invalid inspect_scene request: {}", short(&e.to_string())),
            "Use {} for full detail or pass view: summary, parts or frame.",
        )
    })?;
    req.check(session)?;
    let scene = session.scene();
    let revision = session.revision();
    let mut out = json!({"name":short(&scene.name),"revision":revision,"read_only":true,
        "live":session.live.is_some(),"part_count":scene.parts.len()});
    if session.live.is_some() {
        out["before_edit"] =
            json!("Check human overrides via inspect_spatial with {} before sending a delta.");
    }
    if req.view == View::Frame {
        if args.get("include_bounds").is_some() {
            return Err(field(
                "inspect.frame_options",
                "/include_bounds",
                "frame uses front-most pixel bounds",
                "Use view: summary with include_bounds for world-space bounds.",
            ));
        }
        let mode = if req.include_image.unwrap_or(false) {
            frame::Mode::Image
        } else {
            frame::Mode::Metrics
        };
        out["view"] = "frame".into();
        out["frame"] = recorder.capture(
            scene,
            req.camera.as_deref(),
            req.aspect_ratio,
            mode,
            req.focus_part.as_deref(),
        )?;
        return Ok(out);
    }
    if req.view == View::Summary {
        // Preserve exact camera names for replay, under a single byte budget.
        let mut left = 768usize;
        let names: Vec<_> = scene
            .cameras
            .iter()
            .take(8)
            .map(|c| &c.name)
            .take_while(|name| {
                let n = name.len();
                if n > left {
                    return false;
                }
                left -= n;
                true
            })
            .collect();
        out["view"] = json!("summary");
        out["triangle_count"] = json!(scene.triangle_count());
        out["root_parts"] = json!(scene.parts.iter().filter(|p| p.parent.is_none()).count());
        out["lighting"] =
            json!({"lights":scene.lights.len(),"environment":scene.environment.is_some()});
        out["cameras"] = json!({"count":scene.cameras.len(),"names":names,"complete":names.len()==scene.cameras.len()});
        out["decals"] = json!(scene.decals.len());
        out["shader_bindings"] = json!(scene.shader_bindings.len());
        out["rig_active"] = json!(session.active_rig.is_some());
        if req.include_bounds {
            out["world_aabb_m"] = json!(scene.bounds()?);
        }
        if !scene.parts.is_empty() {
            out["next"] =
                json!({"name":"inspect_scene","arguments":{"view":"parts","if_revision":revision}});
        }
        return Ok(out);
    }
    out["view"] = json!("parts");
    let mut entries = Vec::new();
    let mut bytes = 0;
    let max_rows = req.limit.unwrap_or(12) as usize;
    for (index, part) in scene
        .parts
        .iter()
        .enumerate()
        .skip(req.offset.unwrap_or(0))
        .filter(|(_, p)| req.matches(p))
    {
        let row = if entries.len() < max_rows {
            let mut row = json!({"index":index,"id":part.id,"parent":part.parent,
                "triangles":part.mesh.triangle_count(),"material":short(&part.material.name),"contact_role":part.contact_role});
            if !part.label.is_empty() && part.label != part.id {
                row["label"] = json!(short(&part.label));
            }
            if part.surface_attached {
                row["surface_attached"] = true.into();
            }
            if req.include_bounds {
                row["world_aabb_m"] = json!(scene.part_world_bounds(&part.id)?);
            }
            Some(row)
        } else {
            None
        };
        if let Some(row) = row {
            let cost = row.to_string().len() + 1;
            if entries.is_empty() || bytes + cost <= PAGE_BYTES {
                bytes += cost;
                entries.push(row);
                continue;
            }
        }
        args["if_revision"] = revision.into();
        args["offset"] = index.into();
        out["next"] = json!({"name":"inspect_scene","arguments":args});
        break;
    }
    out["parts"] = Value::Array(entries);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_pages_cover_all_winter_parts_without_geometry_or_private_assets() {
        let path =
            Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/winter_city_showcase.yaml");
        let scene = crate::read_scene(&path).unwrap();
        let expected = scene.parts.iter().map(|p| p.id.clone()).collect::<Vec<_>>();
        let session = Session::from_scene(scene).unwrap();
        let mut recorder = frame::Recorder::default();
        let summary = query(json!({"view":"summary"}), &session, &mut recorder).unwrap();
        assert_eq!(summary["part_count"], 99);
        assert_eq!(summary["triangle_count"], 38104);
        assert_eq!(summary["lighting"]["lights"], 10);
        assert_eq!(summary["cameras"]["count"], 4);
        assert!(summary.to_string().len() < 1024);
        let mut next = summary["next"]["arguments"].clone();
        next["include_bounds"] = true.into();
        next["limit"] = MAX_ROWS.into();
        let mut ids = Vec::new();
        let mut pages = 0;
        loop {
            let page = query(next, &session, &mut recorder).unwrap();
            assert!(page.to_string().len() < 4096);
            assert!(page.get("shader_bindings").is_none());
            let rows = page["parts"].as_array().unwrap();
            assert!(!rows.is_empty() && rows.len() <= MAX_ROWS as usize);
            for row in rows {
                assert!(row["world_aabb_m"].is_object());
                ids.push(row["id"].as_str().unwrap().to_owned());
            }
            pages += 1;
            if page.get("next").is_none() {
                break;
            }
            assert!(pages < 100);
            next = page["next"]["arguments"].clone();
            assert_eq!(next["include_bounds"], true);
        }
        assert_eq!(ids, expected);
        assert!(pages > 4);
        assert_eq!(session.revision(), 0);
    }
}
