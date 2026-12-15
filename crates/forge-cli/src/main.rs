mod bench;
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

const HELP: &str = "Forge3D-RS · declarative 3D authoring (YAML / JSON / MCP)

USAGE
  forge3d validate [--diagnostics] <scene>
  forge3d validate --preflight <command.yaml|json> [--scene <base>]
  forge3d export <scene> <output.glb|gltf|obj|stl>
  forge3d render <scene> <output.png> [width height] [--beauty [--samples 1|4]|--diagnostic [--label-page N|--label-part ID]] [--camera <name>]
  forge3d mcp [--profile NAME] [output-directory] [scene-name]
  forge3d preview <scene>  |  preview --live|--live-headless <asset.glb>
  forge3d preview --snapshot <asset.glb> <out.png> [--mode <pass>] [--camera <name>] [--triangle-budget N]
  forge3d schema [--list | [--op NAME] [--format json|yaml-example|mcp-example]]
  forge3d doctor [--gpu] [--filesystem]
  forge3d skill
  forge3d eval autopilot [--seed <u64>] [--trace <new.jsonl>]
  forge3d bench --help

Default render: four diagnostic panels (min 640×480). Use --beauty for a clean frame (min 64×64).
Version: forge3d --version
";

const BENCH_HELP: &str = "USAGE: forge3d bench <command> [arguments]
  startup [--enforce]
  review-plan
  gpu-smoke <output.png> [--input <helio_v2_textured.glb>]
  textured-preview <output.png> --input <helio_v2_textured.glb>
  helio-pbr <new-output-directory>
  analyze-imported <asset.glb> <new-report.json>
  retopo-compare <asset.glb> <new-output-directory> [--part <id>]
  stage6-checkpoint <asset.glb> <new-output-directory>
  stage6-rtx <asset.glb> <new-output-directory>
  surface-study <new-output-directory> <2048|4096> [--preview-only|--raw-mesh-only|--bake-only|--export-approved <png>]
  stage7-rtx <asset.glb> <output.png>
  demo-owl <output-directory> [--no-render]
  helio-v2 <output-dir> [--preview-only|--no-render] [--intentional-pairs <options.json>]
";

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
    let argv: Vec<String> = env::args().skip(1).collect();
    let bench = argv.first().is_some_and(|s| s == "bench");
    let args = if bench { &argv[1..] } else { &argv[..] };
    let command = args.first().map(String::as_str).unwrap_or("help");
    if bench && matches!(command, "-h" | "--help" | "help") {
        print!("{BENCH_HELP}");
        return Ok(());
    }
    if bench
        != matches!(
            command,
            "startup"
                | "review-plan"
                | "gpu-smoke"
                | "textured-preview"
                | "helio-pbr"
                | "analyze-imported"
                | "retopo-compare"
                | "stage6-checkpoint"
                | "stage6-rtx"
                | "surface-study"
                | "stage7-rtx"
                | "demo-owl"
                | "helio-v2"
        )
    {
        return Err(ForgeError(format!(
            "invalid scope for {command:?}; see forge3d bench --help"
        )));
    }
    let arg = |i: usize| -> Result<&str> {
        args.get(i).map(String::as_str).ok_or_else(|| {
            ForgeError(format!(
                "missing argument; run forge3d --help (position {i})"
            ))
        })
    };
    match command {
        "-h" | "--help" | "help" if args.len() <= 1 => print!("{HELP}"),
        "-V" | "--version" | "version" if args.len() == 1 => {
            println!("forge3d {}", env!("CARGO_PKG_VERSION"))
        }
        "startup" => match &args[1..] {
            [] => bench::startup(false)?,
            [flag] if flag == "--enforce" => bench::startup(true)?,
            _ => {
                return Err(ForgeError(
                    "usage: forge3d bench startup [--enforce]".into(),
                ))
            }
        },
        "review-plan" if args.len() == 1 => bench::review()?,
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
        "preview" if args.get(1).is_some_and(|s| s == "--snapshot") => {
            let (input, output) = (arg(2)?, arg(3)?);
            let (mut pass, mut camera, mut budget) = (None, None, None);
            let mut fields = args[4..].iter().map(String::as_str);
            while let Some(option) = fields.next() {
                let value = fields
                    .next()
                    .filter(|s| !s.trim().is_empty() && !s.starts_with('-'))
                    .ok_or_else(|| ForgeError(format!("{option} needs a value")))?;
                match option {
                    "--mode" if pass.is_none() => pass = Some(value),
                    "--camera" if camera.is_none() => camera = Some(value),
                    "--triangle-budget" if budget.is_none() => {
                        budget = Some(value.parse::<usize>().ok().filter(|n| *n > 0).ok_or_else(
                            || ForgeError("--triangle-budget needs a positive integer".into()),
                        )?);
                    }
                    _ => {
                        return Err(ForgeError(format!(
                            "unexpected or repeated snapshot option {option:?}"
                        )))
                    }
                }
            }
            let mode = pass.unwrap_or("beauty");
            let selection = forge_viewer::snapshot_with_budget(
                Path::new(input),
                Path::new(output),
                mode,
                camera,
                budget,
            )?;
            let mut output = serde_json::json!({"input":input,"output":output,"mode":mode,"camera":camera,"backend":"Studio","headless":true,"width":1280,"height":800});
            if let Some(report) = selection {
                output["lod"] = serde_json::json!(report);
            }
            println!("{output}");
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
        "validate" if args.get(1).is_some_and(|a| a == "--diagnostics") => {
            if args.len() != 3 {
                return Err(ForgeError(
                    "usage: forge3d validate --diagnostics <scene>".into(),
                ));
            }
            let path = Path::new(arg(2)?);
            match forge_agent::read_document_detailed(path)
                .and_then(|d| telemetry(&d.scene).map_err(Into::into))
            {
                Ok(t) if t.watertight => {
                    println!("{}", serde_json::json!({"ok":true,"telemetry":t}))
                }
                Ok(t) => {
                    let error=forge_core::KernelDiagnostic::new("qa.not_watertight","",
                        "scene is not watertight or contains no geometry","Inspect boundary edges. Open cloth can render but is not a closed printable solid.");
                    println!(
                        "{}",
                        serde_json::json!({"ok":false,"diagnostic":error,"telemetry":t})
                    );
                    return Err(error.into());
                }
                Err(error) => {
                    println!("{}", serde_json::json!({"ok":false,"diagnostic":error}));
                    return Err(error.into());
                }
            }
        }
        "validate" if args.get(1).is_some_and(|a| a == "--preflight") => {
            let base =
                match &args[2..] {
                    [_] => None,
                    [_, flag, base] if flag == "--scene" => Some(Path::new(base)),
                    _ => return Err(ForgeError(
                        "usage: forge3d validate --preflight <command.yaml|json> [--scene <base>]"
                            .into(),
                    )),
                };
            match forge_agent::read_preflight_detailed(Path::new(arg(2)?), base) {
                Ok(estimate) => println!("{}", serde_json::json!({"ok":true,"result":estimate})),
                Err(e) => {
                    println!(
                        "{}",
                        serde_json::json!({"ok":false,"diagnostic":e,"read_only":true})
                    );
                    return Err(e.into());
                }
            }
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
                    let mut doc = doc.clone();
                    let path = Path::new(arg(2)?);
                    if path
                        .extension()
                        .is_some_and(|e| e.eq_ignore_ascii_case("json"))
                    {
                        forge_agent::portable_assets(&mut doc.scene, path)?;
                    }
                    forge_io::export_document(&doc, path)?;
                }
            }
            println!(
                "{}",
                serde_json::to_string_pretty(&telemetry(s)?)
                    .map_err(|e| ForgeError(e.to_string()))?
            );
        }
        "render" => render(&args[1..])?,
        "schema" => print_schema(&args[1..])?,
        "export" if args.len() == 3 => {
            let mut doc = read_document(Path::new(arg(1)?))?;
            let dest = Path::new(arg(2)?);
            if dest
                .extension()
                .is_some_and(|e| e.eq_ignore_ascii_case("json"))
            {
                forge_agent::portable_assets(&mut doc.scene, dest)?;
            }
            forge_io::export_document(&doc, dest)?
        }
        "preview" if args.len() == 2 => preview(Path::new(arg(1)?))?,
        "mcp" => serve_mcp(&args[1..])?,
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

fn serve_mcp(args: &[String]) -> Result<()> {
    const USAGE:&str="usage: forge3d mcp [--profile core|compact|sculpt|paint|rig_anim|render_qa] [output-directory] [scene-name]";
    let mut profile = None;
    let mut positional = Vec::new();
    let mut items = args.iter().map(String::as_str);
    while let Some(arg) = items.next() {
        match arg {
            "--" => {
                positional.extend(items);
                break;
            }
            "-h" | "--help" if args.len() == 1 => {
                println!("{USAGE}\nProfiles filter the first tools/list, not permissions. Default: core. Use compact plus load_toolset with op for a single example.");
                return Ok(());
            }
            "--profile" if profile.is_none() => {
                let name = items.next().ok_or_else(|| ForgeError(USAGE.into()))?;
                profile = Some(
                    serde_json::from_value(serde_json::Value::String(name.into()))
                        .map_err(|_| ForgeError(format!("unknown MCP profile; {USAGE}")))?,
                );
            }
            other if other.starts_with("--") => return Err(ForgeError(USAGE.into())),
            other => positional.push(other),
        }
    }
    if positional.len() > 2 {
        return Err(ForgeError(USAGE.into()));
    }
    let root = match positional.first() {
        Some(path) => PathBuf::from(path),
        None => env::current_dir()?,
    };
    let name = positional.get(1).copied().unwrap_or("Untitled");
    if name.len() > 128 || name.trim().is_empty() || name.chars().any(char::is_control) {
        return Err(ForgeError(
            "scene name must be printable and at most 128 bytes".into(),
        ));
    }
    let mut session = Session::new(name).with_toolset_profile(profile.unwrap_or_default());
    forge_agent::mcp::serve(io::stdin().lock(), io::stdout().lock(), &mut session, &root)
}

fn print_schema(args: &[String]) -> Result<()> {
    use forge_agent::mcp;
    const USAGE: &str =
        "usage: forge3d schema [--list | [--op NAME] [--format json|yaml-example|mcp-example]]";
    match args {
        [flag] if matches!(flag.as_str(), "-h" | "--help") => {
            println!("{USAGE}\n--list: compact JSON command catalog and MCP profiles.\n--op NAME: schema of one command. Its YAML and MCP examples include prerequisites and write no files.\nWithout --op: complete recipe schema or Dusk scene (the full MCP example also renders and exports).");
            return Ok(());
        }
        [flag] if flag == "--list" => {
            println!("{}", mcp::command_catalog());
            return Ok(());
        }
        _ => {}
    }
    let (mut op, mut format) = (None, None);
    let mut flags = args.iter().map(String::as_str);
    while let Some(flag) = flags.next() {
        let value = flags
            .next()
            .filter(|v| !v.starts_with('-') && !v.is_empty())
            .ok_or_else(|| ForgeError(USAGE.into()))?;
        match flag {
            "--op" if op.is_none() => op = Some(value),
            "--format" if format.is_none() => format = Some(value),
            _ => return Err(ForgeError(USAGE.into())),
        }
    }
    match (format.unwrap_or("json"), op) {
        ("json", None) => println!(
            "{}",
            serde_json::to_string_pretty(&mcp::recipe_schema())
                .map_err(|e| ForgeError(e.to_string()))?
        ),
        ("json", Some(op)) => println!("{}", mcp::command_schema(op)?),
        ("yaml-example", None) => print!("{}", mcp::YAML_EXAMPLE),
        ("yaml-example", Some(op)) => print!("{}", mcp::command_yaml(op)?),
        ("mcp-example", op) => {
            let requests = match op {
                Some(op) => mcp::command_requests(op)?,
                None => mcp::example_requests()?,
            };
            for message in requests {
                println!("{message}");
            }
        }
        _ => return Err(ForgeError(USAGE.into())),
    }
    Ok(())
}

fn render(args: &[String]) -> Result<()> {
    let mut options = RenderOptions::default();
    let mut mode = None;
    let mut camera = None;
    let mut label_page = None;
    let mut label_part = None;
    let mut samples = None;
    let mut native = false;
    let mut paths = vec![];
    let mut inputs = args.iter().map(String::as_str);
    while let Some(token) = inputs.next() {
        match token {
            "--beauty" | "--diagnostic" if mode.is_none() => mode = Some(token),
            "--samples" if samples.is_none() => {
                samples = Some(match inputs.next() {
                    Some("1") => 1,
                    Some("4") => 4,
                    _ => return Err(ForgeError("--samples needs 1 or 4".into())),
                })
            }
            "--label-part" if label_part.is_none() => {
                label_part = Some(
                    inputs
                        .next()
                        .filter(|s| !s.starts_with("--") && !s.trim().is_empty())
                        .ok_or_else(|| ForgeError("--label-part needs a visible part ID".into()))?,
                );
            }
            "--label-page" if label_page.is_none() => {
                label_page = Some(
                    inputs
                        .next()
                        .and_then(|s| s.parse::<usize>().ok())
                        .filter(|n| *n > 0)
                        .ok_or_else(|| {
                            ForgeError("--label-page needs a positive page number".into())
                        })?,
                );
            }
            "--camera" if camera.is_none() => {
                camera = Some(
                    inputs
                        .next()
                        .filter(|v| !v.starts_with('-') && !v.trim().is_empty())
                        .ok_or_else(|| ForgeError("--camera needs a name".into()))?,
                );
            }
            "--require-rtx4060" if !native => native = true,
            flag if flag.starts_with('-') => {
                return Err(ForgeError(format!(
                    "invalid, conflicting or repeated render flag {flag:?}"
                )))
            }
            value => paths.push(value),
        }
    }
    if let [_, _, width, height] = paths.as_slice() {
        options.width = width
            .parse()
            .map_err(|_| ForgeError("invalid width".into()))?;
        options.height = height
            .parse()
            .map_err(|_| ForgeError("invalid height".into()))?;
    } else if paths.len() != 2 {
        return Err(ForgeError("usage: forge3d render <scene> <output.png> [width height] [--beauty [--samples 1|4]|--diagnostic [--label-page N|--label-part ID]] [--camera <name>]".into()));
    }
    let beauty = mode == Some("--beauty");
    if samples.is_some() && (!beauty || native) {
        return Err(ForgeError(
            "--samples requires --beauty without --require-rtx4060".into(),
        ));
    }
    if label_part.is_some() && (beauty || label_page.is_some()) {
        return Err(ForgeError(
            "--label-part requires a diagnostic sheet without --label-page".into(),
        ));
    }
    if beauty && label_page.is_some() {
        return Err(ForgeError(
            "--label-page only applies to diagnostic sheets".into(),
        ));
    }
    options
        .preview_samples(beauty, samples)
        .map_err(|issue| ForgeError(issue.to_string()))?;
    let input = Path::new(paths[0]);
    let output = Path::new(paths[1]);
    if !surface::path_is_png(output) {
        return Err(ForgeError(
            "render output must have a .png extension".into(),
        ));
    }
    let scene = read_scene(input)?;
    forge_agent::validate_preview_destination(&scene, output)?;
    if let Some(requested) = camera {
        if !scene.cameras.iter().any(|c| c.name == requested) {
            return Err(ForgeError(format!("unknown camera {requested:?}")));
        }
    }
    let mut report = serde_json::json!({
        "input":input, "output":output, "camera":camera, "width":options.width, "height":options.height,
        "mode":if beauty {"beauty"} else {"diagnostic"}, "headless":true
    });
    if native {
        if !beauty || !cfg!(target_os = "windows") || output.try_exists()? {
            return Err(ForgeError(
                "--require-rtx4060 needs Windows, --beauty and a new output file".into(),
            ));
        }
        let digest = sha::sha256(std::fs::File::open(input)?)?;
        let adapter = forge_render::render_native_beauty_on(
            &scene, output, &options, camera, 0x10de, "RTX 4060",
        )?;
        if !surface::is_rtx_4060(&adapter) || !adapter.backend.eq_ignore_ascii_case("vulkan") {
            return Err(ForgeError("native NVIDIA RTX 4060 Vulkan required".into()));
        }
        if digest != sha::sha256(std::fs::File::open(input)?)? {
            return Err(ForgeError("recipe changed during GPU render".into()));
        }
        report["adapter"] = serde_json::json!(adapter);
        report["input_sha256"] = digest.into();
        report["output_sha256"] = sha::sha256(std::fs::File::open(output)?)?.into();
    } else {
        let backend = if beauty {
            let (backend, count) =
                forge_render::render_beauty_sampled(&scene, output, &options, camera, samples)?;
            report["samples"] = count.into();
            backend
        } else if let Some(id) = label_part {
            let (backend, selected) =
                forge_render::render_diagnostic_for_part(&scene, output, &options, camera, id)?;
            report["label_page"] = selected.page.into();
            report["label_pages"] = selected.pages.into();
            report["label_focus"] = selected.focus.into();
            backend
        } else {
            let page = label_page.unwrap_or(1);
            let (backend, pages) =
                forge_render::render_diagnostic_page(&scene, output, &options, camera, page)?;
            report["label_page"] = page.into();
            report["label_pages"] = pages.into();
            backend
        };
        report["backend"] = format!("{backend:?}").into();
    }
    println!("{report}");
    Ok(())
}
