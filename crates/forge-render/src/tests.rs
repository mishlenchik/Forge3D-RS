use super::*;
use forge_core::{Mesh, Part, Vec3};
use std::f32::consts::TAU;

#[test]
fn clean_suppresses_guides_in_every_panel() -> Result<()> {
    let preview = std::env::var_os("FORGE_RIG_PREVIEW");
    let persist = preview.is_some();
    let dir = preview
        .map(std::path::PathBuf::from)
        .unwrap_or_else(std::env::temp_dir);
    let path = |tag: &str| dir.join(format!("forge-{tag}-{}.png", std::process::id()));
    let model = fixture();
    let guides = SculptOverlays {
        symmetry_axis: Some(forge_core::Axis3::X),
        symmetry_offset: 0.,
        cross_sections: vec![vec![
            Vec3::new(-0.31, 0.13, -0.27),
            Vec3::new(0.31, 0.55, 0.27),
        ]],
    };
    let opts = if persist {
        RenderOptions {
            width: 1200,
            height: 912,
        }
    } else {
        RenderOptions {
            width: 640,
            height: 480,
        }
    };
    let clean = RenderOverlayMode::CleanPresentation;
    render_sheet_with_mode(&model, &path("clean"), &opts, &guides, clean)?;
    render_sheet_with_mode(
        &model,
        &path("empty"),
        &opts,
        &SculptOverlays::default(),
        clean,
    )?;
    assert!(std::fs::read(path("clean"))? == std::fs::read(path("empty"))?);
    std::fs::remove_file(path("empty"))?;
    // Legacy mode must still emit the actual guides even if a clean frame
    // was requested just before it.
    render_diagnostic_sheet_with_overlays(&model, &path("guides"), &opts, &guides)?;
    let mut reader = png::Decoder::new(std::io::BufReader::new(File::open(path("guides"))?))
        .read_info()
        .unwrap();
    let mut pixels = vec![0; reader.output_buffer_size().unwrap()];
    reader.next_frame(&mut pixels).unwrap();
    drop(reader);
    let mut blue = [0; 4];
    for (i, p) in pixels.as_chunks::<3>().0.iter().enumerate() {
        let x = i % opts.width as usize;
        let y = i / opts.width as usize;
        if p[0].abs_diff(104) < 8 && p[1].abs_diff(177) < 8 && p[2].abs_diff(249) < 8 {
            blue[2 * usize::from(y >= opts.height as usize / 2)
                + usize::from(x >= opts.width as usize / 2)] += 1;
        }
    }
    assert!(
        blue.iter().all(|&count| count > 1),
        "symmetry in panels {blue:?}"
    );
    if persist {
        render_presentation(&model, &path("presentation"), &opts)?;
    } else {
        std::fs::remove_file(path("clean"))?;
        std::fs::remove_file(path("guides"))?;
    }
    Ok(())
}

#[test]
fn posed_skin_heat_and_joint_overlay() -> Result<()> {
    use forge_core::{Bone, BoneTransform, Quat, VertexSkinWeights};
    let mut rig = RigDocument {
        scene: fixture(),
        ..RigDocument::default()
    };
    for (name, parent, x, y) in [
        ("root", None, 0., 0.03),
        ("pivot", Some(0), 0., 0.24),
        ("axial", Some(1), 0., 0.34),
        ("strut_L", Some(1), 0.22, 0.14),
        ("strut_R", Some(1), -0.22, 0.14),
    ] {
        rig.skeleton.bones.push(Bone {
            name: name.into(),
            parent,
            limits: None,
            bind: BoneTransform {
                translation: Vec3::new(x, y, 0.),
                ..BoneTransform::default()
            },
        });
    }
    for part in &rig.scene.parts {
        let values = part
            .mesh
            .positions
            .iter()
            .map(|v| {
                let f = (v.y / 0.56).clamp(0., 1.);
                VertexSkinWeights::normalized([(0, 1. - f), (1, f)])
            })
            .collect::<Result<Vec<_>>>()?;
        rig.skins.insert(part.id.clone(), values);
    }
    let preview = std::env::var_os("FORGE_RIG_PREVIEW");
    let persist = preview.is_some();
    let dir = preview
        .map(std::path::PathBuf::from)
        .unwrap_or_else(std::env::temp_dir);
    let path = dir.join(format!("forge-skin-{}.png", std::process::id()));
    let pose = BonePose::from([("pivot".into(), Quat::from_rotation_z(0.23))]);
    let opts = if persist {
        RenderOptions {
            width: 1260,
            height: 880,
        }
    } else {
        RenderOptions {
            width: 640,
            height: 480,
        }
    };
    assert!(render_skin_weights(&rig, &pose, "unknown", &path, &opts).is_err());
    render_skin_weights(&rig, &pose, "pivot", &path, &opts)?;
    let mut reader = png::Decoder::new(std::io::BufReader::new(File::open(&path)?))
        .read_info()
        .unwrap();
    let mut pixels = vec![0; reader.output_buffer_size().unwrap()];
    reader.next_frame(&mut pixels).unwrap();
    drop(reader);
    // Count pixels inside the mesh panel, excluding the legend and text.
    let mut counts = [0; 4];
    for (i, &p) in pixels.as_chunks::<3>().0.iter().enumerate() {
        let x = (i % opts.width as usize) as f32 / opts.width as f32;
        let y = (i / opts.width as usize) as f32 / opts.height as f32;
        if x > 0.71 || !(0.1..0.88).contains(&y) {
            continue;
        }
        counts[0] += usize::from(p[0] > 180 && p[2] < 105);
        counts[1] += usize::from(p[0] < 100 && p[2] > 155);
        counts[2] += usize::from(p == [222, 243, 255]);
        counts[3] += usize::from(p == [255, 172, 49]);
    }
    assert!(
        counts.iter().all(|&n| n > 2),
        "high, low, joints, active: {counts:?}"
    );
    if !persist {
        std::fs::remove_file(&path)?;
    }
    Ok(())
}

#[test]
fn valid_wgsl_pipeline() {
    let module = naga::front::wgsl::parse_str(include_str!("studio.wgsl")).unwrap();
    naga::valid::Validator::new(
        naga::valid::ValidationFlags::all(),
        naga::valid::Capabilities::empty(),
    )
    .validate(&module)
    .unwrap();
}

#[test]
fn materials_and_malformed_input() {
    for preset in [
        "anodized_aluminum",
        "matte_powdercoat",
        "warm_brass",
        "frosted_acrylic",
        "emissive_led",
        "anodized_metal",
        "matte_clay",
        "brushed_steel",
        "frosted_glass",
        "satin_ceramic",
        "emissive_accent",
    ] {
        assert_eq!(material_preset(preset).unwrap().name, preset);
    }
    assert!(material_preset("unknown").is_none());
    assert!(mesh::Model::new(&Scene::default()).is_err());
    let mut scene = fixture();
    scene.parts[0].mesh.faces[0][0] = u32::MAX;
    assert!(mesh::Model::new(&scene).is_err());
}

pub(crate) fn fixture() -> Scene {
    // A small optical assembly with stepped profiles and a recessed glass lens.
    let mut parts = Vec::new();
    let mut ring = |id: &str, mat: &str, profile: &[(f32, f32)]| {
        let mut mesh = Mesh::default();
        let segments = 48;
        for pair in profile.windows(2) {
            let offset = mesh.positions.len() as u32;
            let dr = pair[1].0 - pair[0].0;
            let dy = pair[1].1 - pair[0].1;
            for i in 0..segments {
                let (s, c) = (TAU * i as f32 / segments as f32).sin_cos();
                for &(r, y) in pair {
                    mesh.positions.push(Vec3::new(r * c, y, r * s));
                    mesh.normals
                        .push(Vec3::new(dy * c, -dr, dy * s).normalize());
                }
                let a = offset + 2 * i;
                let b = offset + 2 * ((i + 1) % segments);
                mesh.faces.push(vec![a, a + 1, b + 1, b]);
            }
        }
        parts.push(Part {
            id: id.into(),
            material: material_preset(mat).unwrap(),
            mesh,
            ..Default::default()
        });
    };
    ring(
        "Foot",
        "brushed_steel",
        &[
            (0., 0.),
            (0.34, 0.),
            (0.36, 0.02),
            (0.36, 0.07),
            (0.34, 0.09),
            (0., 0.09),
        ],
    );
    ring(
        "Base",
        "anodized_metal",
        &[
            (0.32, 0.09),
            (0.34, 0.11),
            (0.34, 0.21),
            (0.31, 0.24),
            (0.285, 0.24),
            (0.285, 0.29),
        ],
    );
    ring(
        "Indicator",
        "emissive_accent",
        &[(0.29, 0.29), (0.29, 0.306)],
    );
    ring(
        "Barrel",
        "anodized_metal",
        &[
            (0.285, 0.306),
            (0.285, 0.36),
            (0.325, 0.39),
            (0.325, 0.59),
            (0.31, 0.604),
            (0.28, 0.604),
        ],
    );
    ring(
        "Rim",
        "brushed_steel",
        &[
            (0.28, 0.604),
            (0.28, 0.66),
            (0.27, 0.67),
            (0.23, 0.67),
            (0.23, 0.615),
        ],
    );
    ring(
        "Lens",
        "frosted_glass",
        &[(0.23, 0.615), (0.19, 0.635), (0.11, 0.65), (0., 0.657)],
    );
    Scene {
        name: "Optical module / 48".into(),
        parts,
        ..Default::default()
    }
}

#[test]
fn headless_quad_render() -> Result<()> {
    let preview = std::env::var_os("FORGE_TEST_PREVIEW");
    let path = preview
        .as_ref()
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| {
            std::env::temp_dir().join(format!("forge-studio-{}.png", std::process::id()))
        });
    let options = if preview.is_some() {
        RenderOptions {
            width: 1440,
            height: 1080,
        }
    } else {
        RenderOptions {
            width: 640,
            height: 480,
        }
    };
    let backend = render_with_backend(&fixture(), &path, &options)?;
    eprintln!("Rendered {} on {backend:?}", path.display());
    let mut reader = png::Decoder::new(std::io::BufReader::new(File::open(&path)?))
        .read_info()
        .unwrap();
    let mut out = vec![0; reader.output_buffer_size().unwrap()];
    let info = reader.next_frame(&mut out).unwrap();
    assert_eq!((info.width, info.height), (options.width, options.height));
    let stride = info.width as usize * 3;
    for y in [info.height as usize * 3 / 10, info.height as usize * 4 / 5] {
        for x in [0, stride / 2] {
            let start = y * stride + x;
            let row = &out[start..start + stride / 2];
            let contrast = row.iter().max().unwrap() - row.iter().min().unwrap();
            assert!(contrast > 60, "missing image detail in panel");
        }
    }
    drop(reader);
    if preview.is_none() {
        std::fs::remove_file(path)?;
    }
    Ok(())
}

#[test]
fn doctor_dispatch_probes() -> Result<()> {
    probe_cpu()?;
    let backend = probe_backend()?;
    eprintln!("probe {backend:?}");
    Ok(())
}

/// Analytic relief coupon with two high ridges, a pinched groove and a
/// known thin area. It exercises real before/after geometry without a
/// dependency from renderer unit tests on the sculpting kernel.
pub(crate) fn relief(edited: bool) -> Scene {
    const N: u32 = 74;
    let size = N + 1;
    let mut mesh = Mesh::default();
    let height = |x: f32, y: f32| {
        let dome = 0.011 * (-1.45 * (x * x + y * y)).exp();
        if !edited {
            return dome;
        }
        let arch = 0.39 - 1.2 * (x.abs() - 0.39).powi(2);
        let ridge = 0.012 * (-((y - arch) / 0.13).powi(2) - 1.4 * x * x).exp();
        let crease = 0.005 * (-((y - arch + 0.19) / 0.068).powi(2) - 2.4 * x * x).exp();
        let node = 0.014 * (-(x / 0.16).powi(2) - ((y + 0.07) / 0.37).powi(2)).exp();
        let dimple = 0.008 * (-((x - 0.35) / 0.11).powi(2) - ((y + 0.49) / 0.11).powi(2)).exp();
        dome + ridge - crease + node - dimple
    };
    for row in 0..=N {
        for col in 0..=N {
            let x = 2. * col as f32 / N as f32 - 1.;
            let y = 2. * row as f32 / N as f32 - 1.;
            let z = height(x, y);
            let dx = height(x + 0.001, y) - height(x - 0.001, y);
            let dy = height(x, y + 0.001) - height(x, y - 0.001);
            mesh.positions.push(Vec3::new(0.06 * x, 0.06 * y, z));
            mesh.normals.push(Vec3::new(-dx, -dy, 0.00012).normalize());
            if row < N && col < N {
                let i = row * size + col;
                mesh.faces.push(vec![i, i + 1, i + size + 1, i + size]);
            }
        }
    }
    let k = mesh.positions.len() as u32;
    for x in [0, N] {
        for y in [0, N] {
            mesh.positions.push(Vec3::new(
                0.12 * x as f32 / N as f32 - 0.06,
                0.12 * y as f32 / N as f32 - 0.06,
                -0.0028,
            ));
            mesh.normals.push(-Vec3::Z);
        }
    }
    mesh.faces.push(vec![k, k + 1, k + 3, k + 2]);
    Scene {
        name: "Relief study  /  07".into(),
        parts: vec![Part {
            id: "Brow".into(),
            mesh,
            material: material_preset("anodized_aluminum").unwrap(),
            ..Default::default()
        }],
        ..Default::default()
    }
}

#[test]
fn closeup_and_overlays() -> Result<()> {
    let dir = std::env::var_os("FORGE_MACRO_PREVIEW");
    let persist = dir.is_some();
    let dir = dir
        .map(std::path::PathBuf::from)
        .unwrap_or_else(std::env::temp_dir);
    let path = |tag: &str| dir.join(format!("macro-{tag}-{}.png", std::process::id()));
    let before = relief(false);
    let after = relief(true);
    let opts = if persist {
        RenderOptions {
            width: 1240,
            height: 680,
        }
    } else {
        RenderOptions {
            width: 640,
            height: 480,
        }
    };
    let target = Aabb {
        min: Vec3::new(-0.041, -0.034, -0.003),
        max: Vec3::new(0.041, 0.034, 0.026),
    };
    for (tag, style) in [
        ("clay", SculptRenderStyle::MatcapTerracottaClay),
        ("heat", SculptRenderStyle::CurvatureThicknessHeatmap),
        ("pbr", SculptRenderStyle::AgxPbr),
    ] {
        if !persist && tag != "clay" {
            continue;
        }
        let out = path(tag);
        let backend =
            render_closeup_with_backend(&after, Some(&before), target, style, &out, &opts)?;
        eprintln!("{}: {backend:?}", out.display());
        let mut reader = png::Decoder::new(std::io::BufReader::new(File::open(&out)?))
            .read_info()
            .unwrap();
        let mut pixels = vec![0; reader.output_buffer_size().unwrap()];
        let info = reader.next_frame(&mut pixels).unwrap();
        assert_eq!((info.width, info.height), (opts.width, opts.height));
        let row = opts.width as usize * 3;
        let line = &pixels[row * opts.height as usize / 2..][..row];
        assert_ne!(
            &line[..row / 2],
            &line[row / 2..],
            "comparison must include the edit"
        );
        drop(reader);
        if !persist {
            std::fs::remove_file(out)?;
        }
    }
    if persist {
        let contour = after.parts[0]
            .mesh
            .positions
            .iter()
            .skip(37)
            .step_by(75)
            .take(75)
            .copied()
            .collect();
        let overlays = SculptOverlays {
            symmetry_axis: Some(forge_core::Axis3::Y),
            symmetry_offset: 0.,
            cross_sections: vec![contour],
        };
        render_diagnostic_sheet_with_overlays(&after, &path("overlay"), &opts, &overlays)?;
    }
    Ok(())
}
