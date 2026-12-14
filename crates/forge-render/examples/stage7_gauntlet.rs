//! Reproducible checkpoint for QA/stage7/geom (one fixed, hash-checked fixture).
use forge_core::*;
use forge_render::stage7::*;
use std::{fs, io::Cursor, path::Path};
type Fallible<T> = std::result::Result<T, Box<dyn std::error::Error>>;
fn png_donor(data: &[u8]) -> Fallible<(Vec<u8>, u32, u32)> {
    let n = u32::from_le_bytes(data.get(12..16).ok_or("header")?.try_into()?) as usize;
    let json: serde_json::Value = serde_json::from_slice(data.get(20..20 + n).ok_or("json")?)?;
    let img = json["images"][0]["bufferView"].as_u64().ok_or("image")? as usize;
    let view = &json["bufferViews"][img];
    let base = 28 + n + view["byteOffset"].as_u64().ok_or("offset")? as usize;
    let len = view["byteLength"].as_u64().ok_or("size")? as usize;
    let mut decoder = png::Decoder::new(Cursor::new(data.get(base..base + len).ok_or("chunk")?));
    decoder.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = decoder.read_info()?;
    let mut rgb = vec![0; reader.output_buffer_size().ok_or("oversized PNG")?];
    let frame = reader.next_frame(&mut rgb)?;
    let out = match frame.color_type {
        png::ColorType::Rgb => rgb
            .as_chunks::<3>()
            .0
            .iter()
            .flat_map(|p| [p[0], p[1], p[2], 255])
            .collect(),
        png::ColorType::Rgba => rgb,
        _ => return Err("RGB donor required".into()),
    };
    Ok((out, frame.width, frame.height))
}
fn load(dir: &Path, name: &str) -> Fallible<Scene> {
    let bytes = fs::read(dir.join(name))?;
    if bytes.len() > 8 * 1024 * 1024 {
        return Err("scene exceeds fixture limit".into());
    }
    Ok(serde_json::from_slice(&bytes)?)
}
fn art(scene: &Scene, maps: &mut BakedPbr, out: &Path) -> Fallible<()> {
    use PaintLayerBlend::*;
    let layers = ["deep", "scales", "bands", "copper", "smudge", "accent"]
        .into_iter()
        .zip([Multiply, Overlay, Normal, Normal, Normal, Normal])
        .map(|(name, blend)| PaintLayer3D {
            id: name.into(),
            blend,
            ..Default::default()
        })
        .collect::<Vec<_>>();
    let mut fx = vec![LayerFx::default(); layers.len()];
    fx[1] = LayerFx {
        u: Vec3::Z * 93.,
        v: Vec3::Y * 113.,
        stencil: Some(Stencil::Crescents),
        soft_light: false,
    };
    let pattern = (0..64 * 64)
        .map(|i| {
            let x = i % 64;
            let y = i / 64;
            let wave = x as f32 - 5. * (y as f32 * 0.095).sin();
            if (12.0..26.0).contains(&wave) || (33.0..37.0).contains(&wave) {
                255
            } else {
                0
            }
        })
        .collect::<Vec<u8>>();
    fx[2] = LayerFx {
        u: Vec3::new(0., -5., 16.),
        v: Vec3::Y * 13.,
        stencil: Some(Stencil::Image {
            pixels: pattern,
            width: 64,
            height: 64,
        }),
        soft_light: true,
    };
    let mut strokes = vec![];
    let solid = |rgb| PaintBrushMode::ColorRamp { end_color: rgb };
    let navy = [0.016, 0.055, 0.12, 1.];
    let orange = [1., 0.14, 0.018, 1.];
    let white = [0.77, 0.9, 1., 1.];
    let brass = [1., 0.48, 0.05, 1.];
    for side in [-1., 1.] {
        let mut add = |layer: &str,
                       points: &[[f32; 3]],
                       radius_m: f32,
                       opacity: f32,
                       hardness: f32,
                       color: [f32; 4],
                       mode| {
            let seed = strokes.len() as u64;
            strokes.push(PaintStroke3D {
                layer: layer.into(),
                brush: PaintBrush3D {
                    radius_m,
                    opacity,
                    hardness,
                    color,
                    mode,
                    seed,
                    variation: 0.18,
                },
                samples: points
                    .iter()
                    .map(|&[x, y, z]| PaintSample3D {
                        position_m: Vec3::new(side * x, y, z),
                        normal: Some(Vec3::X * side),
                        pressure: 1.,
                    })
                    .collect(),
            })
        };
        add(
            "deep",
            &[
                [0.03, 0.17, 0.23],
                [0.028, 0.204, 0.09],
                [0.022, 0.21, -0.1],
                [0.014, 0.17, -0.23],
            ],
            0.079,
            0.85,
            0.26,
            navy,
            solid(navy),
        );
        add(
            "scales",
            &[
                [0.057, 0.125, 0.19],
                [0.06, 0.128, 0.03],
                [0.037, 0.135, -0.13],
                [0.012, 0.128, -0.24],
            ],
            0.089,
            0.91,
            0.58,
            white,
            solid(white),
        );
        add(
            "bands",
            &[
                [0.043, 0.14, 0.15],
                [0.048, 0.137, 0.01],
                [0.026, 0.145, -0.17],
            ],
            0.081,
            0.88,
            0.63,
            navy,
            solid(navy),
        );
        add(
            "copper",
            &[
                [0.03, 0.245, -0.057],
                [0.009, 0.244, 0.051],
                [0.01, 0.221, 0.11],
            ],
            0.031,
            0.96,
            0.54,
            orange,
            solid(orange),
        );
        add(
            "copper",
            &[
                [0.006, 0.06, -0.32],
                [0.007, 0.165, -318.0 / 1000.0],
                [0.005, 0.192, -0.296],
            ],
            0.045,
            0.95,
            0.21,
            orange,
            solid(orange),
        );
        add(
            "copper",
            &[
                [0.07, 0.076, 0.083],
                [0.067, 0.093, 0.123],
                [0.06, 0.105, 0.152],
            ],
            0.021,
            0.98,
            0.61,
            orange,
            PaintBrushMode::Bristle { density: 0.91 },
        );
        add(
            "copper",
            &[
                [0.045, 0.133, 0.187],
                [0.055, 0.13, 0.144],
                [0.06, 0.131, 0.076],
                [0.053, 0.137, 0.014],
                [0.045, 0.146, -0.054],
                [0.03, 0.146, -0.135],
                [0.015, 0.133, -0.215],
            ],
            0.018,
            0.97,
            0.37,
            orange,
            PaintBrushMode::Bristle { density: 0.77 },
        );
        add(
            "smudge",
            &[
                [0.06, 0.135, 0.089],
                [0.058, 0.14, 0.025],
                [0.048, 0.15, -0.036],
            ],
            0.033,
            0.89,
            0.21,
            white,
            PaintBrushMode::Smudge { pickup: 0.91 },
        );
        add(
            "accent",
            &[[0.045, 0.125, 0.249]],
            0.015,
            1.,
            0.87,
            navy,
            solid(navy),
        );
        add(
            "accent",
            &[[0.045, 0.125, 0.249]],
            0.012,
            1.,
            0.85,
            brass,
            solid(brass),
        );
        let pupil = [0.001, 0.002, 0.004, 1.];
        add(
            "accent",
            &[[0.044, 0.125, 0.25]],
            0.008,
            1.,
            0.88,
            pupil,
            solid(pupil),
        );
        add(
            "accent",
            &[[0.043, 0.13, 0.253]],
            0.0035,
            1.,
            0.75,
            white,
            solid(white),
        );
    }
    let report = paint_studio(scene, maps, &layers, &strokes, &fx, false)?;
    println!(
        "paint_studio: adapter={:?} strokes={} footprint={:?}",
        report.adapter,
        strokes.len(),
        report.touched
    );
    fs::write(
        out.join("paint_strokes.json"),
        serde_json::to_vec_pretty(&PaintLayerStack { layers, strokes })?,
    )?;
    // Strap occupies the last reserved UV band; weave normal and red satin pigment.
    let size = maps.width as usize;
    for i in 1900 * size * size / 2048..size * size {
        let thread = (((i % size) / 3 + i / size) % 6) as u8;
        maps.base_color[i * 4..i * 4 + 4].copy_from_slice(&[250, 34 + thread * 5, 14, 255]);
        maps.normal[i * 4..i * 4 + 4].copy_from_slice(&[111 + thread * 6, 130, 254, 255]);
        maps.metallic_roughness[i * 4..i * 4 + 4].copy_from_slice(&[255, 185, 6, 255]);
    }
    Ok(())
}
fn flatten(scene: &Scene) -> UvAtlas {
    let mut mesh = Mesh::default();
    for p in &scene.parts {
        let offset = mesh.positions.len() as u32;
        mesh.positions.extend_from_slice(&p.mesh.positions);
        mesh.normals.extend_from_slice(&p.mesh.normals);
        mesh.uvs.extend_from_slice(&p.mesh.uvs);
        mesh.faces.extend(
            p.mesh
                .triangles()
                .map(|tri| tri.map(|i| i + offset).to_vec()),
        );
    }
    UvAtlas {
        mesh,
        width: 1024,
        height: 1024,
        ..Default::default()
    }
}
fn main() -> Fallible<()> {
    let dir = Path::new("QA/stage7/geom");
    let out = Path::new("QA/stage7/render");
    fs::create_dir_all(out)?;
    let mode = std::env::args().nth(1).unwrap_or("all".into());
    let metrics: serde_json::Value = serde_json::from_slice(&fs::read(dir.join("metrics.json"))?)?;
    let hash = metrics["dirty_sha256"].as_str().ok_or("hash")?;
    let loops: Vec<f32> = serde_json::from_value(metrics["joint_z_m"].clone())?;
    let raw = load(dir, "guides.json")?;
    let cage = load(dir, "retopo_cage.json")?;
    let mut rest = load(dir, "retopo.json")?;
    let contact = load(dir, "contact.json")?;
    rest.parts.retain(|p| p.id == "body");
    let path = out.join("gauntlet.glb");
    if mode != "video" && mode != "sheet" {
        let (source, w, h) = png_donor(&fs::read(dir.join("dirty.glb"))?)?;
        println!("input={hash} source albedo={w}x{h} donor={} vertices; +X/-X projection, controlled faults per metrics.json",raw.parts[0].mesh.positions.len());
        let mut maps = project_seed(&raw.parts[0].mesh, &rest.parts[0].mesh, &source, w, h, 1024)?;
        art(&rest, &mut maps, out)?;
        forge_io::write_baked_png(
            out.join("paint.png"),
            maps.width,
            maps.height,
            &maps.base_color,
            true,
        )?;
        let atlas = flatten(&contact);
        forge_io::export_baked_pbr_glb(
            &atlas,
            &Material {
                name: "Barramundi • stage 7 • contact pose".into(),
                ..Default::default()
            },
            &maps,
            &path,
        )?;
    }
    let decoded = forge_io::decode_textured_glb(&fs::read(path)?)?;
    println!(
        "roundtrip: body + strap pose, vertices={} map={}x{} floor={:?}",
        decoded.scene.parts[0].mesh.positions.len(),
        decoded.baked.width,
        decoded.baked.height,
        decoded.scene.bounds()?.unwrap().min.y
    );
    let g = gauntlet_graph();
    fs::write(out.join("gauntlet.wgsl"), compile_wgsl(&g)?)?;
    fs::write(out.join("graph.json"), serde_json::to_vec_pretty(&g)?)?;
    let program = GraphProgram::new(g, Hdri::studio(), DevicePolicy::RequireWgpu)?;
    println!("deferred graph {:?}", program.adapter());
    let maps = &decoded.baked;
    if mode != "video" {
        gauntlet_sheet(
            &out.join("stage7_dirty_glb_gauntlet.png"),
            &program,
            [&raw, &cage, &rest, &decoded.scene],
            maps,
            &loops,
            hash,
        )?;
        println!("sheet: raw + snapped guides, cage, painted, contact frame 030 (GLB roundtrip)");
    }
    if mode == "all" || mode == "video" {
        let mut frames = vec![];
        let mut bounds = contact.bounds()?.unwrap();
        for i in 0..48 {
            let b = load(dir, &format!("frames/{i:03}.json"))?
                .bounds()?
                .unwrap();
            bounds.min = bounds.min.min(b.min);
            bounds.max = bounds.max.max(b.max);
        }
        let camera = Some((bounds.center(), bounds.size().max_element()));
        for i in 0..48 {
            let sc = load(dir, &format!("frames/{i:03}.json"))?;
            let z = sc.bounds()?.unwrap().min.y;
            let pixels = gauntlet_rgb(&sc, Shot::Paint(maps), &program, 768, 432, camera)?;
            println!("source_frame={i:03} min_z_m={z:.8}");
            frames.push(pixels);
        }
        drop(program);
        export_video(
            &frames,
            768,
            432,
            24,
            &out.join("motion.mp4"),
            &out.join("motion.webm"),
        )?;
        println!(
            "AV1 via rav1e (no default features), direct MP4 + WebM: 48 frames, 768x432, 24fps"
        );
    }
    Ok(())
}
