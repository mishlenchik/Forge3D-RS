use super::*;
#[test]
fn bake_wgsl_validation() {
    for src in [SURFACE, MAPS, DENOISE] {
        let parsed = naga::front::wgsl::parse_str(src)
            .unwrap_or_else(|e| panic!("{}", e.emit_to_string(src)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        )
        .validate(&parsed)
        .unwrap();
    }
}
use forge_core::{Mesh, Vec2, Vec3};

fn plates() -> UvAtlas {
    let mut mesh = Mesh::default();
    for (offset, min, max, z) in [(0., 0., 1., 0.), (0.5, 0.24, 0.76, 0.03)] {
        let start = mesh.positions.len() as u32;
        for (u, v) in [(0., 0.), (1., 0.), (1., 1.), (0., 1.)] {
            mesh.positions
                .push(Vec3::new(min + u * (max - min), min + v * (max - min), z));
            mesh.uvs
                .push(Vec2::new(offset + 0.025 + 0.45 * u, 0.05 + 0.9 * v));
        }
        mesh.faces.push(vec![start, start + 1, start + 2]);
        mesh.faces.push(vec![start, start + 2, start + 3]);
    }
    UvAtlas {
        mesh,
        width: 128,
        height: 128,
        padding: 2,
        ..Default::default()
    }
}

#[test]
fn coverage_and_invalid_geometry() {
    let mut atlas = plates();
    let config = BakeConfig {
        resolution: 128,
        ..Default::default()
    };
    let data = geometry::prepare(&atlas, &config).unwrap();
    assert_ne!(
        data.coverage[128 * 64 + 2][0],
        0,
        "padding did not extrude the edge"
    );
    assert_eq!(data.coverage[128 * 64][0], 0, "padding bled too far");
    atlas.mesh.faces.push(atlas.mesh.faces[0].clone());
    assert!(geometry::prepare(&atlas, &config).is_err());
    atlas.mesh.uvs[0] = Vec2::NAN;
    assert!(geometry::prepare(&atlas, &config).is_err());
}

#[test]
fn subpixel_slivers_keep_an_interpolable_edge_in_padding() {
    let mut atlas = plates();
    let start = atlas.mesh.positions.len() as u32;
    for (x, y) in [(67.10, 2.10), (121.90, 2.14), (94.15, 2.25)] {
        let p = Vec2::new(x, y) / 128.;
        atlas.mesh.positions.push(p.extend(0.45));
        atlas.mesh.uvs.push(p);
    }
    atlas.mesh.faces.push(vec![start, start + 1, start + 2]);
    let data = geometry::prepare(
        &atlas,
        &BakeConfig {
            resolution: 128,
            ..Default::default()
        },
    )
    .unwrap();
    for y in 1..=2 {
        for x in 66..=122 {
            assert_eq!(
                data.coverage[y * 128 + x][0],
                5,
                "empty sliver sample ({x},{y})"
            );
        }
    }
}

// Two closed boxes share a flat interface, as on HELIO's stepped base.
// A ray entering the coincident cap starts INSIDE the neighbour. Counting
// its exit as a blocker incorrectly paints both touching charts black.
fn stacked_boxes(gap: f32, reversed: bool) -> UvAtlas {
    let mut mesh = Mesh::default();
    for z in [0., 0.04 + gap] {
        let first = mesh.positions.len() as u32;
        for p in [
            [0., 0., z],
            [1., 0., z],
            [1., 1., z],
            [0., 1., z],
            [0., 0., z + 0.04],
            [1., 0., z + 0.04],
            [1., 1., z + 0.04],
            [0., 1., z + 0.04],
        ] {
            mesh.positions.push(p.into());
        }
        for [a, b, c, d] in [
            [4, 5, 6, 7],
            [3, 2, 1, 0],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ] {
            for [i, j, k] in [[a, b, c], [a, c, d]] {
                let mut f = vec![first + i, first + j, first + k];
                if reversed {
                    f.reverse();
                }
                mesh.faces.push(f);
            }
        }
    }
    // Unique UV corners: deliberately split *every* seam, so finding
    // closed components from UV topology rather than positions must fail.
    let mut atlas = UvAtlas {
        width: 128,
        height: 128,
        padding: 1,
        ..Default::default()
    };
    for (i, f) in mesh.faces.iter().enumerate() {
        let base = atlas.mesh.positions.len() as u32;
        for (k, (u, v)) in [(0., 0.), (16., 0.), (0., 16.)].into_iter().enumerate() {
            atlas.mesh.positions.push(mesh.positions[f[k] as usize]);
            atlas.mesh.uvs.push(
                Vec2::new(2. + 20. * (i % 6) as f32 + u, 2. + 24. * (i / 6) as f32 + v) / 128.,
            );
        }
        atlas.mesh.faces.push(vec![base, base + 1, base + 2]);
    }
    atlas
}

#[test]
fn gpu_contact_self_hit_and_real_air_gap() -> Result<()> {
    let m = crate::material_preset("anodized_aluminum").unwrap();
    let config = BakeConfig {
        resolution: 128,
        maps: vec![BakeMap::Ao],
        ao_samples: 64,
        ao_distance: 0.25,
        ..Default::default()
    };
    let sample = |map: &BakedPbr, i: usize| map.ao[((6 + i / 6 * 24) * 128 + 6 + i % 6 * 20) * 4];
    for reversed in [false, true] {
        let touches = match run(&stacked_boxes(0., reversed), &m, &config) {
            Err(e)
                if e.0.contains("needs a wgpu compute adapter")
                    && std::env::var("FORGE_RENDER_BACKEND").as_deref() != Ok("wgpu") =>
            {
                return Ok(())
            }
            other => other?,
        };
        let separates = run(&stacked_boxes(0.03, reversed), &m, &config)?;
        eprintln!(
            "64-ray contact: reversed={reversed}, coplanar={}, air gap={}, exterior={}",
            sample(&touches, 0),
            sample(&separates, 0),
            sample(&touches, 12)
        );
        assert_eq!(sample(&touches, 0), 255);
        assert_eq!(sample(&touches, 14), 255);
        assert_eq!(sample(&touches, 12), 255);
        assert_eq!(sample(&touches, 2), 255);
        assert!(sample(&separates, 0) < 60);
        assert!(sample(&separates, 14) < 60);
    }
    Ok(())
}

#[test]
fn gpu_multi_finish_and_embedded_material_response() -> Result<()> {
    let atlas = plates();
    let mut first = crate::material_preset("matte_powdercoat").unwrap();
    first.base_color = [0.6, 0.13, 0.04, 1.];
    let palette = [first, crate::material_preset("anodized_aluminum").unwrap()];
    let config = BakeConfig {
        resolution: 128,
        ..Default::default()
    };
    assert!(crate::bake_pbr_materials(&atlas, &palette, &[0, 1], &config).is_err());
    assert!(crate::bake_pbr_materials(&atlas, &palette, &[0, 1, 2, 1], &config).is_err());
    let maps = match crate::bake_pbr_materials(&atlas, &palette, &[0, 0, 1, 1], &config) {
        Err(e)
            if e.0.contains("needs a wgpu compute adapter")
                && std::env::var("FORGE_RENDER_BACKEND").as_deref() != Ok("wgpu") =>
        {
            return Ok(())
        }
        other => other?,
    };
    let a = 4 * (128 * 64 + 32);
    let b = 4 * (128 * 64 + 96);
    assert!(maps.base_color[a] > maps.base_color[b]);
    assert!(maps.metallic_roughness[a + 1] > maps.metallic_roughness[b + 1]);
    assert!(maps.metallic_roughness[a + 2] < maps.metallic_roughness[b + 2]);
    let mut mesh = atlas.mesh;
    mesh.normals = vec![Vec3::Z; mesh.positions.len()];
    let tangent = vec![vec![[1., 0., 0., 1.]; mesh.positions.len()]];
    let mut material = palette[0].clone();
    material.base_color = [1.; 4];
    material.roughness = 1.;
    material.metallic = 1.;
    let scene = forge_core::Scene {
        parts: vec![forge_core::Part {
            id: "plate".into(),
            mesh,
            material,
            ..Default::default()
        }],
        ..Default::default()
    };
    let path = std::env::temp_dir().join(format!("forge-real-shader-{}.png", std::process::id()));
    let opts = crate::RenderOptions {
        width: 641,
        height: 481,
    };
    let frame = |m: &BakedPbr| -> Result<_> {
        crate::render_textured_frame_on(&scene, &tangent, m, &path, &opts, None)?;
        Ok(std::fs::read(&path)?)
    };
    let reference = frame(&maps)?;
    for channel in 0..5 {
        let mut m = maps.clone();
        match channel {
            0 => m.base_color.fill(255),
            1 => m
                .normal
                .as_chunks_mut::<4>()
                .0
                .iter_mut()
                .for_each(|p| p.copy_from_slice(&[40, 145, 216, 255])),
            2 => m
                .metallic_roughness
                .as_chunks_mut::<4>()
                .0
                .iter_mut()
                .for_each(|p| p[1] = 255),
            3 => m
                .metallic_roughness
                .as_chunks_mut::<4>()
                .0
                .iter_mut()
                .for_each(|p| p[2] = 0),
            _ => m.ao.fill(0),
        }
        assert!(
            frame(&m)? != reference,
            "PBR channel {channel} has no effect on actual pixels"
        );
    }
    std::fs::remove_file(&path)?;
    assert!(crate::render_textured_frame_on(
        &scene,
        &tangent,
        &maps,
        &path,
        &opts,
        Some((0xffff, "NO-SUCH-GPU"))
    )
    .is_err());
    assert!(!path.exists());
    Ok(())
}

#[test]
fn gpu_geometry_visibility_and_packing() -> Result<()> {
    let atlas = plates();
    let m = crate::material_preset("anodized_aluminum").unwrap();
    let mut cfg = BakeConfig {
        resolution: 128,
        ao_samples: 24,
        ao_distance: 0.2,
        ..Default::default()
    };
    let result = match run(&atlas, &m, &cfg) {
        Err(e)
            if e.0.contains("needs a wgpu compute adapter")
                && std::env::var("FORGE_RENDER_BACKEND").as_deref() != Ok("wgpu") =>
        {
            eprintln!("skipping hardware-specific assertions: {e}");
            return Ok(());
        }
        other => other?,
    };
    eprintln!("GPU bake {:?}", result.adapter);
    let blocked = 4 * (128 * 64 + 32);
    let open = 4 * (128 * 64 + 96);
    assert!(
        result.ao[blocked] < 60 && result.ao[open] > 250,
        "blocked {} / open {}",
        result.ao[blocked],
        result.ao[open]
    );
    assert_eq!(result.ao[blocked], result.metallic_roughness[blocked]);
    assert!(result.metallic_roughness[open + 1] < result.metallic_roughness[open + 2]);
    assert!(result
        .curvature
        .iter()
        .step_by(4)
        .all(|&v| v.abs_diff(128) <= 1));
    assert!(result
        .normal
        .iter()
        .step_by(4)
        .any(|&v| v.abs_diff(128) > 6));
    for normal in result.normal.as_chunks::<4>().0 {
        let v = Vec3::new(normal[0] as f32, normal[1] as f32, normal[2] as f32) / 127.5 - 1.;
        assert!((v.length() - 1.).abs() < 0.009 && v.z > 0.);
    }
    cfg.ao_distance = 0.01;
    cfg.normal_strength = 0.;
    cfg.maps = vec![BakeMap::Normal, BakeMap::Ao];
    let short = run(&atlas, &m, &cfg)?;
    assert!(
        short.base_color.is_empty()
            && short.metallic_roughness.is_empty()
            && short.curvature.is_empty()
    );
    assert_eq!(short.ao[blocked], 255);
    assert_eq!(&short.normal[blocked..blocked + 4], &[128, 128, 255, 255]);
    for (kind, channel, expected) in [
        (BakeMap::Roughness, 2, m.metallic),
        (BakeMap::Metallic, 1, m.roughness),
    ] {
        cfg.maps = vec![kind];
        let partial = run(&atlas, &m, &cfg)?;
        assert!(partial
            .metallic_roughness
            .iter()
            .skip(channel)
            .step_by(4)
            .all(|v| v.abs_diff((expected * 255.).round() as u8) <= 1));
    }
    Ok(())
}

#[test]
fn native_smoke_never_substitutes_a_software_painter() -> Result<()> {
    let path = std::env::temp_dir().join(format!("forge-native-{}.png", std::process::id()));
    let opts = crate::RenderOptions {
        width: 640,
        height: 480,
    };
    match crate::render_native_frame(&crate::tests::fixture(), &path, &opts) {
        Ok(adapter) => {
            assert!(matches!(
                adapter.device_type.as_str(),
                "DiscreteGpu" | "IntegratedGpu"
            ));
            assert!(std::fs::metadata(&path)?.len() > 0);
            std::fs::remove_file(path)?;
        }
        Err(e) => {
            eprintln!("strict smoke: {e}");
            assert!(e.0.contains("no physical") && !path.exists());
        }
    }
    Ok(())
}

/// Explicit full-asset QA only: set FORGE_BAKE_PREVIEW to a writable folder
/// for both sizes. Ordinary unit tests do not allocate a 4K atlas.
#[test]
fn helio_atlas_preview() -> Result<()> {
    let Some(folder) = std::env::var_os("FORGE_BAKE_PREVIEW") else {
        return Ok(());
    };
    let dir = std::path::Path::new(&folder);
    let doc = forge_geom::helio_v2()?;
    let mut mesh = Mesh::default();
    let mut parts = String::new();
    for part in &doc.scene.parts {
        let matrix = doc.scene.world_matrix(&part.id)?;
        let normals = matrix.inverse().transpose();
        let offset = mesh.positions.len() as u32;
        mesh.positions.extend(
            part.mesh
                .positions
                .iter()
                .map(|&p| matrix.transform_point3(p)),
        );
        mesh.normals.extend(
            part.mesh
                .normals
                .iter()
                .map(|&n| normals.transform_vector3(n).normalize()),
        );
        mesh.faces.extend(
            part.mesh
                .triangles()
                .map(|tri| tri.map(|id| offset + id).to_vec()),
        );
        parts.push_str(&format!("{}\t{}\n", part.id, mesh.faces.len()));
    }
    std::fs::write(dir.join("parts.tsv"), parts)?;
    let m = crate::material_preset("anodized_aluminum").unwrap();
    for resolution in [2048, 4096] {
        if resolution == 4096 && std::env::var_os("FORGE_BAKE_PREVIEW_2K_ONLY").is_some() {
            break;
        }
        let atlas = forge_geom::uv_unwrap(
            &mesh,
            &forge_core::UvUnwrapParams {
                width: resolution,
                height: resolution,
                padding: 4,
                texels_per_unit: None,
            },
        )?;
        eprintln!(
            "HELIO {resolution} px, {} triangles, {} islands",
            atlas.mesh.faces.len(),
            atlas.islands.len()
        );
        {
            use std::io::Write;
            let mut uv = std::io::BufWriter::new(std::fs::File::create(
                dir.join(format!("uv-{resolution}.bin")),
            )?);
            let mut owners = vec![u32::MAX; atlas.mesh.faces.len()];
            for (i, island) in atlas.islands.iter().enumerate() {
                for &f in &island.triangles {
                    owners[f as usize] = i as u32;
                }
            }
            let mut ids = std::io::BufWriter::new(std::fs::File::create(
                dir.join(format!("islands-{resolution}.bin")),
            )?);
            for (f, id) in atlas.mesh.faces.iter().zip(owners) {
                ids.write_all(&id.to_le_bytes())?;
                for &k in f {
                    for value in atlas.mesh.uvs[k as usize].to_array() {
                        uv.write_all(&value.to_le_bytes())?;
                    }
                }
            }
            uv.flush()?;
            ids.flush()?;
        }
        eprintln!(
            "AO {} rays/site; reach {} m",
            BakeConfig::default().ao_samples,
            BakeConfig::default().ao_distance
        );
        let start = std::time::Instant::now();
        let maps = crate::bake_pbr_maps(
            &atlas,
            &m,
            &BakeConfig {
                resolution,
                ..Default::default()
            },
        )?;
        eprintln!(
            "{resolution} bake {:?} on {:?}",
            start.elapsed(),
            maps.adapter
        );
        for (name, bytes) in [
            ("albedo", maps.base_color),
            ("orm", maps.metallic_roughness),
            ("normal", maps.normal),
            ("ao", maps.ao),
            ("curvature", maps.curvature),
        ] {
            assert_eq!(bytes.len(), 4 * resolution as usize * resolution as usize);
            let (mut low, mut high) = (255, 0);
            let mut sum = 0u64;
            for p in bytes.as_chunks::<4>().0 {
                low = low.min(p[0]);
                high = high.max(p[0]);
                sum += u64::from(p[0]);
            }
            eprintln!(
                "{resolution} {name} [{low},{high}] avgR {:.3}",
                sum as f64 / (resolution * resolution) as f64
            );
            assert!(low < high);
            let output = std::io::BufWriter::new(std::fs::File::create(
                dir.join(format!("{name}-{resolution}.png")),
            )?);
            let mut encoder = png::Encoder::new(output, resolution, resolution);
            encoder.set_color(png::ColorType::Rgba);
            encoder.set_depth(png::BitDepth::Eight);
            encoder.set_compression(png::Compression::Fast);
            let mut writer = encoder.write_header().unwrap();
            writer.write_image_data(&bytes).unwrap();
            writer.finish().unwrap();
        }
    }
    Ok(())
}
