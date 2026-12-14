mod demo;
mod doctor;
mod helio;
mod helio_pbr;
#[cfg(feature = "viewer")]
mod live;
mod sha;
mod stage6;
mod stage7;
mod surface;

use forge_agent::{read_document, read_scene, rig, telemetry, Session};
use forge_core::{BonePose, ForgeError, Result, RigDocument, SkinningMode};
use forge_render::RenderOptions;
use std::{
    env, io,
    path::{Path, PathBuf},
    process::ExitCode,
};

const HELP: &str = "Forge3D-RS — deterministic modeling, diagnostics and MCP\n\nUSAGE\n  forge3d version\n  forge3d doctor [--gpu] [--filesystem]\n  forge3d gpu-smoke <output.png> [--input <helio_v2_textured.glb>]\n  forge3d textured-preview <output.png> --input <helio_v2_textured.glb>\n  forge3d helio-pbr <new-output-directory>\n  forge3d analyze-imported <asset.glb> <new-report.json>\n  forge3d retopo-compare <asset.glb> <new-output-directory> [--part <id>]\n  forge3d stage6-checkpoint <asset.glb> <new-output-directory>\n  forge3d stage6-rtx <asset.glb> <new-output-directory>\n  forge3d surface-study <new-output-directory> <2048|4096> [--preview-only|--raw-mesh-only|--bake-only|--export-approved <pbr-bake-02.png>]\n  forge3d eval autopilot [--seed <u64>] [--trace <new.jsonl>]\n  forge3d stage7-rtx <asset.glb> <output.png>\n  forge3d preview --live|--live-headless|--live-bench <asset.glb>\n  forge3d skill\n  forge3d inspect <scene.json|scene.yaml|model>\n  forge3d validate <scene.json|scene.yaml|model>\n  forge3d run <scene.json|scene.yaml> [output.json]\n  forge3d render <scene> <diagnostic.png> [width height]\n  forge3d export <scene> <output.glb|gltf|obj|stl>\n  forge3d preview <scene.json|model.glb>\n  forge3d render_closeup <scene> <part> <style> <output.png> [before-scene]\n  forge3d demo-owl <output-directory> [--no-render]\n  forge3d helio-v2 <output-dir> [--preview-only|--no-render] [--intentional-pairs <options.json>]\n  forge3d rig_auto_bind <rig.json> <bound.json>\n  forge3d pose_set <bound.json> <pose.json> <scene.json> [linear_blend|dual_quaternion]\n  forge3d pose_clearance_audit <bound.json> <pose.json> [linear_blend|dual_quaternion] [options.json]\n  forge3d mcp [output-directory] [scene-name]\n";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("forge3d: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<()> {
    let args: Vec<String> = env::args().skip(1).collect();
    let arg = |i: usize| -> Result<&str> {
        args.get(i).map(String::as_str).ok_or_else(|| {
            ForgeError(format!(
                "missing argument; run forge3d --help (position {i})"
            ))
        })
    };
    match args.first().map(String::as_str).unwrap_or("help") {
        "-h" | "--help" | "help" if args.len() <= 1 => print!("{HELP}"),
        "-V" | "--version" | "version" if args.len() == 1 => {
            println!("forge3d {}", env!("CARGO_PKG_VERSION"))
        }
        "gpu-smoke" if args.len() == 2 => surface::smoke(Path::new(arg(1)?))?,
        "gpu-smoke" | "textured-preview" if args.len() == 4 && args[2] == "--input" => {
            helio_pbr::textured_frame(
                Path::new(arg(1)?),
                Path::new(arg(3)?),
                args[0] == "gpu-smoke",
            )?;
        }
        "analyze-imported" if args.len() == 3 => {
            stage6::analyze(Path::new(arg(1)?), Path::new(arg(2)?))?
        }
        "retopo-compare" if args.len() == 3 || (args.len() == 5 && args[3] == "--part") => {
            stage6::retopo(
                Path::new(arg(1)?),
                Path::new(arg(2)?),
                args.get(4).map(String::as_str),
            )?
        }
        "stage6-checkpoint" | "stage6-rtx" if args.len() == 3 => stage6::checkpoint(
            Path::new(arg(1)?),
            Path::new(arg(2)?),
            args[0] == "stage6-rtx",
        )?,
        "helio-pbr" if args.len() == 2 => helio_pbr::bake(Path::new(arg(1)?))?,
        "surface-study" if (3..=5).contains(&args.len()) => {
            let resolution = arg(2)?
                .parse()
                .map_err(|_| ForgeError("surface-study resolution: 2048 or 4096".into()))?;
            let mode = match &args[3..] {
                [] => surface::StudyMode::Preview,
                [flag] if flag == "--preview-only" => surface::StudyMode::Preview,
                [flag] if flag == "--raw-mesh-only" => surface::StudyMode::RawMeshes,
                [flag] if flag == "--bake-only" => surface::StudyMode::BakeOnly,
                [flag,path] if flag == "--export-approved" => surface::StudyMode::ExportApproved(Path::new(path)),
                _ => return Err(ForgeError("surface-study accepts one of --preview-only, --raw-mesh-only, --bake-only, or --export-approved <PBR bake 02 PNG>".into())),
            };
            surface::study(Path::new(arg(1)?), resolution, mode)?;
        }
        "doctor" => {
            let mut gpu = false;
            let mut filesystem = false;
            for flag in args.iter().skip(1).map(String::as_str) {
                match flag {
                    "--gpu" if !gpu => gpu = true,
                    "--filesystem" if !filesystem => filesystem = true,
                    _ => {
                        return Err(ForgeError(format!(
                            "invalid or repeated doctor option {flag:?}"
                        )))
                    }
                }
            }
            doctor::run(gpu, filesystem)?
        }
        "eval" if args.get(1).is_some_and(|s| s == "autopilot") => stage7::eval(&args[2..])?,
        "stage7-rtx" if args.len() == 3 => {
            helio_pbr::gauntlet(Path::new(arg(1)?), Path::new(arg(2)?))?
        }
        #[cfg(feature = "viewer")]
        "preview" if args.len() == 3 => live::entry(arg(1)?, Path::new(arg(2)?))?,
        "skill" if args.len() == 1 => println!("{}", forge_agent::workflow::GUIDE),
        "demo-owl" if args.len() == 2 || (args.len() == 3 && args[2] == "--no-render") => {
            demo::run(Path::new(arg(1)?), args.len() == 3)?;
        }
        "helio-v2" if args.len() >= 2 => {
            let mut mode = helio::Output::Full;
            let mut exceptions = None;
            let mut flags = args.iter().skip(2);
            while let Some(flag) = flags.next() {
                match flag.as_str() {
                    "--preview-only" if matches!(mode, helio::Output::Full) => {
                        mode = helio::Output::Preview
                    }
                    "--no-render" if matches!(mode, helio::Output::Full) => {
                        mode = helio::Output::NoRender
                    }
                    "--intentional-pairs" if exceptions.is_none() => {
                        exceptions = Some(Path::new(flags.next().ok_or_else(|| {
                            ForgeError("missing exceptions options JSON path".into())
                        })?));
                    }
                    _ => {
                        return Err(ForgeError(format!(
                            "invalid or repeated helio-v2 option {flag:?}"
                        )))
                    }
                }
            }
            helio::run(Path::new(arg(1)?), mode, exceptions)?;
        }
        "rig_auto_bind" | "rig-auto-bind" if args.len() == 3 => {
            let doc = rig::bind(rig::read_json::<RigDocument>(Path::new(arg(1)?))?)?;
            std::fs::write(
                arg(2)?,
                serde_json::to_vec_pretty(&doc).map_err(|e| ForgeError(e.to_string()))?,
            )?;
        }
        "pose_set" | "pose-set" if (4..=5).contains(&args.len()) => {
            let doc = rig::read_json::<RigDocument>(Path::new(arg(1)?))?;
            let pose = rig::read_json::<BonePose>(Path::new(arg(2)?))?;
            let mode = skinning_mode(args.get(4).map(String::as_str))?;
            let scene = rig::pose(&doc, &pose, mode)?;
            forge_agent::write_scene_json(&scene, Path::new(arg(3)?))?;
        }
        "pose_clearance_audit" | "pose-clearance-audit" if (3..=5).contains(&args.len()) => {
            let doc = rig::read_json::<RigDocument>(Path::new(arg(1)?))?;
            let pose = rig::read_json::<BonePose>(Path::new(arg(2)?))?;
            let mode = skinning_mode(args.get(3).map(String::as_str))?;
            let options = args
                .get(4)
                .map(|p| rig::read_json::<rig::AuditOptions>(Path::new(p)))
                .transpose()?
                .unwrap_or_default();
            let audit = rig::audit_skeletal_pose(&doc, &pose, mode, &options)?;
            println!(
                "{}",
                serde_json::to_string_pretty(&audit).map_err(|e| ForgeError(e.to_string()))?
            );
        }
        "render_closeup" | "render-closeup" if args.len() == 5 || args.len() == 6 => {
            let doc = read_document(Path::new(arg(1)?))?;
            let part = arg(2)?;
            let style = serde_json::from_value(serde_json::Value::String(arg(3)?.into())).map_err(
                |_| {
                    ForgeError(
                        "style: agx_pbr | matcap_terracotta_clay | curvature_thickness_heatmap"
                            .into(),
                    )
                },
            )?;
            let before = args.get(5).map(|s| read_scene(Path::new(s))).transpose()?;
            let now = doc
                .scene
                .part_world_bounds(part)?
                .ok_or_else(|| ForgeError("part has no bounds".into()))?;
            let b = before
                .as_ref()
                .and_then(|s| s.part_world_bounds(part).ok().flatten())
                .map_or(now, |b| b.union(now));
            forge_render::render_closeup(
                &doc.scene,
                before.as_ref(),
                b,
                style,
                Path::new(arg(4)?),
                &RenderOptions::default(),
            )?;
        }
        "inspect" | "validate" if args.len() == 2 => {
            let t = telemetry(&read_scene(Path::new(arg(1)?))?)?;
            println!(
                "{}",
                serde_json::to_string_pretty(&t).map_err(|e| ForgeError(e.to_string()))?
            );
            if args[0] == "validate" && !t.watertight {
                return Err(ForgeError(
                    "scene is not watertight or contains no geometry".into(),
                ));
            }
        }
        "run" if (2..=3).contains(&args.len()) => {
            let doc = read_document(Path::new(arg(1)?))?;
            let s = &doc.scene;
            if args.len() == 3 {
                if doc.sculpt.is_empty() && doc.joints.is_empty() {
                    forge_agent::write_scene_json(s, Path::new(arg(2)?))?;
                } else {
                    forge_io::export_document(&doc, Path::new(arg(2)?))?;
                }
            }
            println!(
                "{}",
                serde_json::to_string_pretty(&telemetry(s)?)
                    .map_err(|e| ForgeError(e.to_string()))?
            );
        }
        "render" if args.len() == 3 || args.len() == 5 => {
            let mut cfg = RenderOptions::default();
            if args.len() == 5 {
                cfg.width = arg(3)?
                    .parse()
                    .map_err(|_| ForgeError("invalid width".into()))?;
                cfg.height = arg(4)?
                    .parse()
                    .map_err(|_| ForgeError("invalid height".into()))?;
                forge_agent::validate_dimensions(cfg.width, cfg.height)?;
            }
            forge_render::render_diagnostic_sheet(
                &read_scene(Path::new(arg(1)?))?,
                Path::new(arg(2)?),
                &cfg,
            )?;
        }
        "export" if args.len() == 3 => {
            forge_io::export_document(&read_document(Path::new(arg(1)?))?, Path::new(arg(2)?))?
        }
        "preview" if args.len() == 2 => preview(Path::new(arg(1)?))?,
        "mcp" if args.len() <= 3 => {
            let root = match args.get(1) {
                Some(path) => PathBuf::from(path),
                None => env::current_dir()?,
            };
            let name = args.get(2).map(String::as_str).unwrap_or("Untitled");
            if name.len() > 128 || name.trim().is_empty() || name.chars().any(char::is_control) {
                return Err(ForgeError(
                    "scene name must be printable and at most 128 bytes".into(),
                ));
            }
            let mut session = Session::new(name);
            forge_agent::mcp::serve(io::stdin().lock(), io::stdout().lock(), &mut session, &root)?;
        }
        cmd => {
            return Err(ForgeError(format!(
                "unknown command or invalid arguments for {cmd:?}; run forge3d --help"
            )))
        }
    }
    Ok(())
}

fn skinning_mode(arg: Option<&str>) -> Result<SkinningMode> {
    match arg {
        None | Some("linear_blend") => Ok(SkinningMode::LinearBlend),
        Some("dual_quaternion") => Ok(SkinningMode::DualQuaternion),
        _ => Err(ForgeError(
            "skinning mode must be linear_blend or dual_quaternion".into(),
        )),
    }
}

#[cfg(feature = "viewer")]
fn preview(path: &Path) -> Result<()> {
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if matches!(ext.as_str(), "json" | "yaml" | "yml") {
        forge_viewer::preview_document(path, read_document(path)?, Some(read_document))
    } else {
        forge_viewer::preview(path)
    }
}

#[cfg(not(feature = "viewer"))]
fn preview(_path: &Path) -> Result<()> {
    Err(ForgeError(
        "this build has no viewer; rebuild with --features viewer".into(),
    ))
}
