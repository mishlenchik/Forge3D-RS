//! PNG requests share the same bounds and sample selection as the CLI.
//! Resolve options before decoding scene assets or opening any destination.
use super::*;
use crate::diagnostic::field;
use forge_core::{SculptOverlays, SculptRenderStyle};
use forge_render::RenderOptions;

fn revision_schema() -> Value {
    json!({"type":"integer","minimum":0,"description":"Use the inspect_scene revision. Reject a stale authoring scene before touching PNG files; compact response omits QA."})
}

pub(super) fn preview_schema() -> Value {
    let min = RenderOptions::BEAUTY_MIN_SIDE;
    let max = RenderOptions::PREVIEW_MAX_SIDE;
    let [sheet_w, sheet_h] = RenderOptions::SHEET_MIN_SIZE;
    let mut input = schema(
        json!({
            "path":string(),"if_revision":revision_schema(),"beauty":{"type":"boolean"},
            "camera":{"type":"string","minLength":1},
            "width":integer_range(min,max),"height":integer_range(min,max),
            "label_page":integer_range(1,u32::MAX),"samples":{"type":"integer","enum":[1,4]},
            "label_part":{"type":"string","minLength":1,"maxLength":128},
            "overlays":overlays_schema(),"use_last_section":{"type":"boolean"},"posed_rig":{"type":"boolean"}
        }),
        &["path"],
    );
    input["allOf"] = json!([
        {"if":{"required":["beauty"],"properties":{"beauty":{"const":true}}},
         "then":{"not":{"anyOf":[{"required":["label_page"]},{"required":["label_part"]}]}},
         "else":{"properties":{"width":{"minimum":sheet_w},"height":{"minimum":sheet_h}},
             "not":{"required":["samples"]}}},
        {"not":{"required":["label_page","label_part"]}},
        {"if":{"anyOf":[{"required":["overlays"]},{"required":["use_last_section"],"properties":{"use_last_section":{"const":true}}}]},
         "then":{"properties":{"beauty":{"const":false}},"not":{"anyOf":[{"required":["camera"]},{"required":["label_page"]},{"required":["label_part"]}]}}}
    ]);
    input
}

pub(super) fn closeup_schema() -> Value {
    let [w, h] = RenderOptions::SHEET_MIN_SIZE;
    let max = RenderOptions::PREVIEW_MAX_SIDE;
    schema(
        json!({"path":string(),"if_revision":revision_schema(),"target":target_schema(),"style":style_schema(),
        "compare_before":{"type":"boolean"},"width":integer_range(w,max),"height":integer_range(h,max)}),
        &["path", "target"],
    )
}
pub(super) fn number_option(args: &Value, key: &str) -> DiagnosticResult<Option<u32>> {
    args.get(key)
        .map(|v| {
            v.as_u64()
                .and_then(|n| u32::try_from(n).ok())
                .ok_or_else(|| {
                    field(
                        "render.integer",
                        format!("/{key}"),
                        format!("{key} must be an unsigned integer"),
                        "Use a non-negative integer, not a string, fractional number or null.",
                    )
                })
        })
        .transpose()
}
fn flag(args: &Value, key: &str) -> DiagnosticResult<bool> {
    match args.get(key) {
        None => Ok(false),
        Some(value) => value.as_bool().ok_or_else(|| {
            field(
                "render.flag",
                format!("/{key}"),
                format!("{key} must be a boolean"),
                "Pass true or false, not a string or null.",
            )
        }),
    }
}

fn destination(session: &Session, root: &Path, path: &str) -> DiagnosticResult<PathBuf> {
    let output = output_path(root, path, &["png"]).map_err(|e| {
        field(
            "render.path",
            "/path",
            e.to_string(),
            "Use a session-relative .png under an existing directory.",
        )
    })?;
    crate::validate_preview_destination(session.scene(), &output)?;
    if let Some(active) = session.active_rig.as_ref() {
        crate::validate_preview_destination(&active.document.scene, &output)?;
    }
    Ok(output)
}

pub(super) fn run(
    closeup: bool,
    args: Value,
    session: &Session,
    root: &Path,
    recorder: &frame::Recorder<'_>,
) -> DiagnosticResult<Value> {
    let obj = args.as_object().ok_or_else(|| {
        field(
            "render.arguments",
            "",
            "expected one object",
            "Pass the selected tool's arguments.",
        )
    })?;
    // Do not look up a path or a target from the wrong authoring scene.
    // Session is borrowed throughout the synchronous render. Pose, section
    // and arbitrary changes to external texture files are not scene edits.
    if let Some(value) = obj.get("if_revision") {
        let expected = value.as_u64().ok_or_else(|| {
            field(
                "render.if_revision",
                "/if_revision",
                "expected an unsigned scene revision",
                "Use the number from inspect_scene, not a string or null.",
            )
        })?;
        let revision = session.revision();
        if expected != revision {
            return Err(field("render.stale_revision","/if_revision",
                format!("requested revision {expected}, current revision {revision}"),
                "No output was opened. Reinspect the scene and check the camera or part before retrying."));
        }
    }
    for name in obj.keys() {
        let accepted = matches!(name.as_str(), "path" | "width" | "height" | "if_revision")
            || if closeup {
                matches!(name.as_str(), "target" | "style" | "compare_before")
            } else {
                matches!(
                    name.as_str(),
                    "beauty"
                        | "camera"
                        | "samples"
                        | "label_page"
                        | "label_part"
                        | "overlays"
                        | "use_last_section"
                        | "posed_rig"
                )
            };
        if !accepted {
            // Do not echo arbitrary paths or oversized untrusted input.
            let path = if name.len() <= 64 && !name.chars().any(char::is_control) {
                format!("/{}", name.replace('~', "~0").replace('/', "~1"))
            } else {
                String::new()
            };
            return Err(field(
                "render.unknown_field",
                path,
                "unknown render option",
                "Check the selected tool inputSchema in tools/list.",
            ));
        }
    }
    let path = arg_string(&args, "path").map_err(|_| {
        field(
            "render.path",
            "/path",
            "expected a PNG filename",
            "Pass a relative .png under the session root.",
        )
    })?;
    let default = RenderOptions::default();
    let cfg = RenderOptions {
        width: number_option(&args, "width")?.unwrap_or(default.width),
        height: number_option(&args, "height")?.unwrap_or(default.height),
    };
    let beauty = flag(&args, "beauty")?;
    let samples = cfg.preview_samples(beauty, number_option(&args, "samples")?)?;
    if closeup {
        let target: CloseTarget = serde_json::from_value(args["target"].clone()).map_err(|_| {
            field(
                "render.target",
                "/target",
                "invalid closeup target",
                "Use a part, region, joint or last_stroke target.",
            )
        })?;
        let style: SculptRenderStyle = args
            .get("style")
            .cloned()
            .map(serde_json::from_value)
            .transpose()
            .map_err(|_| {
                field(
                    "render.style",
                    "/style",
                    "invalid closeup style",
                    "Use a supported style or omit it.",
                )
            })?
            .unwrap_or_default();
        let compare = flag(&args, "compare_before")?;
        let (aabb, before) = closeup_target(session, target, compare)?;
        let dest = destination(session, root, path)?;
        let backend = forge_render::render_closeup_with_backend(
            session.scene(),
            before,
            aabb,
            style,
            &dest,
            &cfg,
        )?;
        return Ok(
            json!({"path":path,"style":style,"aabb_world_m":aabb,"compared":before.is_some(),"width":cfg.width,"height":cfg.height,"backend":format!("{backend:?}")}),
        );
    }

    let last = flag(&args, "use_last_section")?;
    let has_overlay = args.get("overlays").is_some() || last;
    let camera = args
        .get("camera")
        .map(|v| {
            v.as_str().filter(|s| !s.trim().is_empty()).ok_or_else(|| {
                field(
                    "render.camera",
                    "/camera",
                    "invalid camera",
                    "Pass a non-empty camera name or omit the field.",
                )
            })
        })
        .transpose()?;
    let page = number_option(&args, "label_page")?;
    let focus = args
        .get("label_part")
        .map(|v| {
            v.as_str()
                .filter(|s| {
                    !s.trim().is_empty() && s.len() <= 128 && !s.chars().any(char::is_control)
                })
                .ok_or_else(|| {
                    field(
                        "render.label_part",
                        "/label_part",
                        "invalid diagnostic part ID",
                        "Choose the exact ID of a visible part, up to 128 UTF-8 bytes.",
                    )
                })
        })
        .transpose()?;
    if focus.is_some() && (beauty || page.is_some() || has_overlay) {
        return Err(field(
            "render.label_part",
            "/label_part",
            "label_part requires an ordinary diagnostic sheet",
            "Omit label_page, beauty, overlays and use_last_section. A camera name is optional.",
        ));
    }
    if page == Some(0) || (beauty && page.is_some()) {
        return Err(field(
            "render.page",
            "/label_page",
            "label_page requires a one-based diagnostic page",
            "Omit label_page for Beauty; use 1 for the first diagnostic page.",
        ));
    }
    if has_overlay && (beauty || camera.is_some() || page.is_some()) {
        return Err(field(
            "render.overlay_mode",
            if last {
                "/use_last_section"
            } else {
                "/overlays"
            },
            "overlays require the default diagnostic view",
            "Remove overlays and use_last_section, or omit beauty, camera and label_page.",
        ));
    }
    let mut overlays: SculptOverlays = args
        .get("overlays")
        .cloned()
        .map(serde_json::from_value)
        .transpose()
        .map_err(|_| {
            field(
                "render.overlays",
                "/overlays",
                "invalid diagnostic overlays",
                "Check cross_sections and symmetry in the render_preview schema.",
            )
        })?
        .unwrap_or_default();
    if last {
        overlays
            .cross_sections
            .extend_from_slice(session.section_polylines());
    }
    if overlays.cross_sections.len() > 256
        || overlays.cross_sections.iter().map(Vec::len).sum::<usize>() > 60_000
        || !overlays.symmetry_offset.is_finite()
        || overlays
            .cross_sections
            .iter()
            .flatten()
            .any(|p| !p.is_finite())
    {
        return Err(field("render.overlays","/overlays","nonfinite or oversized diagnostic overlays",
            "Use finite values and at most 256 sections / 60000 vertices including the active section."));
    }
    let target = if flag(&args, "posed_rig")? {
        &session
            .active_rig
            .as_ref()
            .ok_or_else(|| {
                field(
                    "render.rig",
                    "/posed_rig",
                    "no active rig",
                    "Run rig_auto_bind first or omit posed_rig.",
                )
            })?
            .posed
    } else {
        session.scene()
    };
    if camera.is_some_and(|name| !target.cameras.iter().any(|c| c.name == name)) {
        return Err(field(
            "render.camera",
            "/camera",
            "unknown camera",
            "Inspect the scene cameras or omit camera for the default view.",
        ));
    }
    if focus.is_some_and(|id| target.part(id).is_none()) {
        return Err(field(
            "render.label_part",
            "/label_part",
            "unknown diagnostic part ID",
            "Inspect scene parts, then use a visible part ID or omit label_part.",
        ));
    }
    let dest = destination(session, root, path)?;
    recorder.recheck_inputs(target)?;
    let mut report = json!({"path":path,"beauty":beauty,"camera":camera,"width":cfg.width,
        "height":cfg.height,"section_overlays":overlays.cross_sections.len()});
    let backend = if beauty {
        let (backend, used) =
            forge_render::render_beauty_sampled(target, &dest, &cfg, camera, Some(samples))?;
        report["samples"] = used.into();
        backend
    } else if let Some(id) = focus {
        let (backend, selected) =
            forge_render::render_diagnostic_for_part(target, &dest, &cfg, camera, id)?;
        report["label_page"] = selected.page.into();
        report["label_pages"] = selected.pages.into();
        report["label_focus"] = selected.focus.into();
        backend
    } else {
        let page = page.unwrap_or(1) as usize;
        let (backend, pages) = if has_overlay {
            forge_render::render_overlays_with_backend(target, &dest, &cfg, &overlays)?
        } else {
            forge_render::render_diagnostic_page(target, &dest, &cfg, camera, page)?
        };
        report["label_page"] = page.into();
        report["label_pages"] = pages.into();
        backend
    };
    report["backend"] = format!("{backend:?}").into();
    Ok(report)
}
