//! Reproducible HELIO v2 rig, visual diagnostics and geometric checks.
use forge_agent::rig;
use forge_core::{
    Aabb, Axis3, ForgeError, RenderOverlayMode, Result, SculptOverlays, SculptRenderStyle,
    SkinningMode, Vec3,
};
use forge_render::RenderOptions;
use serde_json::{json, Value};
use std::{fs, path::Path};

pub enum Output {
    Preview,
    Full,
    NoRender,
}

fn save_json(path: &Path, value: &impl serde::Serialize) -> Result<()> {
    fs::write(
        path,
        serde_json::to_vec_pretty(value).map_err(|e| ForgeError(e.to_string()))?,
    )?;
    Ok(())
}

/// The named seating surfaces in the design, independent of audit results.
fn helio_contact_design(scene: &forge_core::Scene) -> rig::AuditOptions {
    let mut pairs = std::collections::BTreeSet::new();
    let mut seat = |a: &str, b: &str| {
        if scene.part(a).is_some() && scene.part(b).is_some() {
            let mut pair = [a.to_owned(), b.to_owned()];
            pair.sort_unstable();
            pairs.insert(pair);
        }
    };
    for (a, b) in [
        ("base", "datum"),
        ("datum", "deck"),
        ("neck", "cervical_ring"),
        ("neck", "cranium"),
        ("torso", "cervical_ring"),
        ("cranium", "beak"),
        ("jaw", "jaw_axle"),
        ("jaw", "beak"),
    ] {
        seat(a, b);
    }
    for side in ["L", "R"] {
        let part = |prefix: &str| format!("{prefix}_{side}");
        for (a, b) in [
            ("ankle", "claw"),
            ("claw", "deck"),
            ("ankle", "leg"),
            ("haunch", "leg"),
            ("haunch", "torso"),
            ("crest", "cranium"),
            ("orbit", "cranium"),
            ("jaw_bracket", "cranium"),
            ("bezel", "orbit"),
            ("bezel", "lens"),
            ("brow", "bezel"),
            ("orbit", "lens"),
            ("iris", "lens"),
            ("pupil", "lens"),
            ("pupil", "iris"),
            ("jaw_bracket", "jaw_axle"),
            ("jaw_bracket", "journal"),
            ("journal", "journal_lock"),
            ("shoulder", "shoulder_pin"),
        ] {
            let a = part(a);
            let b = if matches!(b, "deck" | "torso" | "cranium" | "jaw_axle") {
                b.to_owned()
            } else {
                part(b)
            };
            seat(&a, &b);
        }
        let upper = format!("wing_{side}_upper");
        let lower = format!("wing_{side}_lower");
        let mount = format!("wing_{side}_mount");
        let link = format!("wing_{side}_link");
        let guard = format!("wing_{side}_guard");
        seat("torso", &link);
        seat(&upper, &guard);
        seat("torso", &mount);
        seat(&mount, &upper);
        seat(&part("shoulder"), &upper);
        seat(&upper, &lower);
        seat(&part("elbow"), &lower);
        for ordinal in 1..=3 {
            let digit = format!("digit_{side}_{ordinal}");
            let talon = format!("talon_{side}_{ordinal}");
            seat(&part("claw"), &digit);
            seat(&digit, &talon);
            seat("deck", &talon);
            seat(&format!("remex_{side}_{ordinal}"), &lower);
        }
    }
    for wing_covert in scene.parts.iter().filter(|p| p.id.starts_with("covert_")) {
        seat("torso", &wing_covert.id);
    }
    rig::AuditOptions {
        intentional_pairs: pairs.into_iter().collect(),
    }
}

pub fn run(dir: &Path, output: Output, exceptions: Option<&Path>) -> Result<()> {
    fs::create_dir_all(dir)?;
    let doc = forge_geom::helio_v2()?;
    let demo = forge_geom::helio_pose(25., 24., 35.);
    let max = forge_geom::helio_pose(25., 24., 45.);
    let during = rig::pose(&doc, &demo, SkinningMode::LinearBlend)?;
    if matches!(output, Output::Preview) {
        forge_render::render_presentation(
            &doc.scene,
            &dir.join("helio_v2_preview_neutral.png"),
            &RenderOptions {
                width: 1200,
                height: 860,
            },
        )?;
        forge_render::render_presentation(
            &during,
            &dir.join("helio_v2_preview_dynamic.png"),
            &RenderOptions {
                width: 1200,
                height: 860,
            },
        )?;
        return Ok(());
    }

    let full = forge_geom::full_surface_thickness(&doc.scene, 0.002)?;
    let sample = forge_geom::global_thickness(&doc.scene, 2500, 0.002)?;
    let options = exceptions
        .map(rig::read_json::<rig::AuditOptions>)
        .transpose()?
        .unwrap_or_else(|| helio_contact_design(&doc.scene));
    let diagnostics = [
        ("bind", rig::audit(&doc.scene, &options)?),
        (
            "dynamic_25_24_35",
            rig::audit_skeletal_pose(&doc, &demo, SkinningMode::LinearBlend, &options)?,
        ),
        (
            "max_25_24_45",
            rig::audit_skeletal_pose(&doc, &max, SkinningMode::LinearBlend, &options)?,
        ),
    ];
    let positive_jaw = doc.scene.part_world_bounds("jaw_bracket_L")?;
    let macro_center = positive_jaw
        .map(|b| b.center())
        .unwrap_or(Vec3::new(0.048, 0.35, 0.115));
    let macro_bounds = Aabb {
        min: macro_center - Vec3::new(0.047, 0.043, 0.043),
        max: macro_center + Vec3::new(0.047, 0.043, 0.043),
    };
    let macro_opts = RenderOptions {
        width: 1440,
        height: 1000,
    };
    let matched_macro = json!({
        "target":"positive-X jaw bracket, lower bill and organic socket",
        "scene_pose":"bind",
        "world_bounds_m":macro_bounds,
        "resolution":[macro_opts.width,macro_opts.height],
        "matcap":"hybrid_sculpt_closeup.png",
        "heatmap":"hybrid_sculpt_thickness.png",
        "measures":"matched macro samples visible-ray thickness; use global_thickness for whole mesh"
    });
    let acceptance = |r: &forge_core::GlobalThicknessReport| {
        r.valid_fraction >= 0.98
            && r.sub_threshold_hits == 0
            && r.min_thickness_m.is_some_and(|v| v >= 0.002)
    };
    let clearance_passed = diagnostics.iter().all(|(_, report)| report.passed);
    let mut report = json!({
        "model":"HELIO v2",
        "triangles":doc.scene.triangle_count(),
        "rig_bones":doc.skeleton.bones.iter().map(|b|&b.name).collect::<Vec<_>>(),
        "glb_clips":doc.clips.iter().map(|c|&c.name).collect::<Vec<_>>(),
        "skinning_mode":"linear_blend",
        "pose_degrees":{"dynamic":{"head_yaw":25,"jaw_open":24,"wing_raise":35},"maximum_demo_axes":{"head_yaw":25,"jaw_open":24,"wing_raise":45}},
        "pose_quaternions":{"dynamic":demo,"maximum":max},
        "global_thickness":{"area_stratified":sample,"per_triangle":full,"passed":acceptance(&sample)&&acceptance(&full)},
        "clearance":{"audits":diagnostics.into_iter().collect::<std::collections::BTreeMap<_,_>>(),"passed":clearance_passed,"reviewed_exemptions":options.intentional_pairs},
        "presentation_clean":false,
        "macro":Value::Null
    });
    save_json(&dir.join("hybrid_rig_qa.json"), &report)?;
    // Leave truthful diagnostics even if interchange or rendering later fails.
    save_json(&dir.join("hybrid_rig.json"), &doc)?;
    forge_io::export_rig(&doc, &dir.join("hybrid_hero.glb"))?;
    if matches!(output, Output::Full) {
        let overlays = SculptOverlays {
            symmetry_axis: Some(Axis3::X),
            symmetry_offset: 0.,
            cross_sections: vec![vec![
                Vec3::new(-0.18, 0.28, 0.12),
                Vec3::new(0.18, 0.28, 0.12),
            ]],
        };
        forge_render::render_sheet_with_mode(
            &doc.scene,
            &dir.join("hybrid_diagnostic_4view.png"),
            &RenderOptions {
                width: 1800,
                height: 1280,
            },
            &overlays,
            RenderOverlayMode::CleanPresentation,
        )?;
        forge_render::render_skin_weights(
            &doc,
            &forge_core::BonePose::new(),
            "spine",
            &dir.join("hybrid_skin_weights_rig.png"),
            &RenderOptions {
                width: 1600,
                height: 1120,
            },
        )?;
        forge_render::render_presentation(
            &during,
            &dir.join("hybrid_dynamic_pose.png"),
            &RenderOptions {
                width: 1700,
                height: 1220,
            },
        )?;
        forge_render::render_closeup(
            &doc.scene,
            None,
            macro_bounds,
            SculptRenderStyle::MatcapTerracottaClay,
            &dir.join("hybrid_sculpt_closeup.png"),
            &macro_opts,
        )?;
        forge_render::render_closeup(
            &doc.scene,
            None,
            macro_bounds,
            SculptRenderStyle::CurvatureThicknessHeatmap,
            &dir.join("hybrid_sculpt_thickness.png"),
            &macro_opts,
        )?;
        report["presentation_clean"] = json!(true);
        report["macro"] = matched_macro;
        save_json(&dir.join("hybrid_rig_qa.json"), &report)?;
    }
    println!(
        "{}",
        json!({"artifacts":dir.display().to_string(),"clearance_passed":clearance_passed,"thickness_passed":report["global_thickness"]["passed"]})
    );
    Ok(())
}
