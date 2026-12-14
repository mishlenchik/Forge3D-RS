use super::*;
use crate::{mesh::Model, paint, raster, studio, RenderOptions};
use std::path::Path;
pub enum Shot<'a> {
    Guides,
    Wire(&'a [f32]),
    Paint(&'a BakedPbr),
}
/// +X elevation, orthographic framing can be locked across animation frames.
/// Return tightly packed top-down sRGB bytes.
pub fn gauntlet_rgb(
    scene: &Scene,
    shot: Shot<'_>,
    program: &GraphProgram,
    w: usize,
    h: usize,
    locked: Option<(Vec3, f32)>,
) -> Result<Vec<u8>> {
    if !(16..=8192).contains(&w) || !(16..=8192).contains(&h) || w * h > 4_000_000 {
        return Err(ForgeError("unsupported gauntlet frame size".into()));
    }
    let model = Model::new(scene)?;
    let (center, span) = locked.unwrap_or((model.origin, model.scale));
    if !center.is_finite() || !(1e-6..=1e6).contains(&span) {
        return Err(ForgeError("camera bounds".into()));
    }
    let zoom = (w as f32 * 0.91 / span).min(h as f32 * 0.82 / (span * 0.43));
    let basis = |v: Vec3| Vec3::new(-v.z, v.y, v.x);
    let project = |v: Vec3| {
        let p = basis(v * model.scale + model.origin - center);
        Vec3::new(
            w as f32 * 0.5 + p.x * zoom,
            h as f32 * 0.48 - p.y * zoom,
            p.z * zoom,
        )
    };
    let mut z = vec![f32::NEG_INFINITY; w * h];
    let mut q = vec![[[0.; 4]; 6]; w * h];
    let mut lines = vec![];
    let mut guide = vec![false; w * h];
    let mut anchor = vec![f32::NEG_INFINITY; w];
    if let Shot::Paint(b) = shot {
        let size = (b.width as usize)
            .checked_mul(b.height as usize)
            .and_then(|n| n.checked_mul(4))
            .ok_or_else(|| ForgeError("atlas overflow".into()))?;
        if !(1..=4096).contains(&b.width)
            || !(1..=4096).contains(&b.height)
            || [&b.base_color, &b.metallic_roughness, &b.ao, &b.normal]
                .iter()
                .any(|map| map.len() != size)
        {
            return Err(ForgeError("invalid material maps".into()));
        }
    }
    for part in &model.parts {
        let mesh = &scene.part(part.id).unwrap().mesh;
        let ink = part.id.starts_with("guide_");
        let ss: Vec<_> = part.pos.iter().copied().map(project).collect();
        if let Shot::Wire(joints) = shot {
            for face in &mesh.faces {
                for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) {
                    let (a, b) = (a as usize, b as usize);
                    let is_loop = joints.iter().any(|z| {
                        (mesh.positions[a].z - z).abs() < 1e-6
                            && (mesh.positions[b].z - z).abs() < 1e-6
                    });
                    lines.push((is_loop, ss[a], ss[b]));
                }
            }
        }
        if matches!(shot, Shot::Paint(_))
            && (mesh.uvs.len() != ss.len()
                || mesh.uvs.iter().any(|v| {
                    !v.is_finite() || v.min_element() < -1e-6 || v.max_element() > 1.000001
                }))
        {
            return Err(ForgeError("malformed UV atlas".into()));
        }
        for &face in &part.faces {
            let tri = face.map(|i| ss[i]);
            let depth = Vec3::from_array(tri.map(|p| p.z));
            let normal = face.map(|i| {
                basis(if part.normal[i].length_squared() > 0.1 {
                    part.normal[i]
                } else {
                    part.weighted[i]
                })
            });
            let curvature = Vec3::from_array(face.map(|i| part.curvature[i]));
            let tangent = if matches!(shot, Shot::Paint(_)) {
                let [a, b, c] = face.map(|i| mesh.uvs[i]);
                let [p, r, s] = face.map(|i| basis(part.pos[i]));
                let u = b - a;
                let v = c - a;
                let det = u.perp_dot(v).signum();
                (
                    ((r - p) * v.y - (s - p) * u.y) * det,
                    ((s - p) * u.x - (r - p) * v.x) * det,
                )
            } else {
                (Vec3::ZERO, Vec3::ZERO)
            };
            raster::triangle(tri, w, h, |idx, weights, _| {
                let depth = depth.dot(weights);
                if depth <= z[idx] {
                    return;
                }
                z[idx] = depth;
                guide[idx] = ink;
                let pixel_x = idx % w;
                anchor[pixel_x] = anchor[pixel_x].max((idx / w) as f32);
                let mix = |v: [Vec3; 3]| v[0] * weights.x + v[1] * weights.y + v[2] * weights.z;
                let pos = basis(mix(face.map(|i| part.pos[i])));
                let mut n = mix(normal).normalize_or_zero();
                if n.z < 0. {
                    n = -n
                };
                if n.length_squared() < 0.5 {
                    n = Vec3::Z
                }
                let mut rgb = Vec3::new(0.23, 0.3, 0.39);
                let mut rough = 0.86;
                let mut ao = 1.;
                if let Shot::Paint(b) = shot {
                    let uv = mix(face.map(|i| mesh.uvs[i].extend(0.))).truncate()
                        * Vec2::new(b.width as f32, b.height as f32);
                    let i = ((uv.x as u32).min(b.width - 1)
                        + b.width * (uv.y as u32).min(b.height - 1))
                        as usize
                        * 4;
                    rgb = paint::linear(&b.base_color[i..]).truncate();
                    rough = (b.metallic_roughness[i + 1] as f32 / 127.5).clamp(0.35, 1.8);
                    ao = (b.ao[i] as f32 / 255.).clamp(0.25, 1.);
                    let t = (tangent.0 - n * n.dot(tangent.0)).normalize_or_zero();
                    let bit = n.cross(t) * n.cross(t).dot(tangent.1).signum();
                    let r = |offset: usize| b.normal[i + offset] as f32 / 127.5 - 1.;
                    let bumped = (n * r(2).max(0.1) + t * r(0) + bit * r(1)).normalize_or_zero();
                    if bumped.length_squared() > 0.5 {
                        n = bumped
                    }
                }
                q[idx] = [
                    pos.extend(rough).to_array(),
                    n.extend(0.).to_array(),
                    Vec3::Z
                        .extend((curvature.dot(weights) * 2.).clamp(-0.27, 0.27))
                        .to_array(),
                    rgb.extend(1.).to_array(),
                    [0.; 4],
                    [
                        ao,
                        0.,
                        if matches!(shot, Shot::Guides) { 1. } else { 0. },
                        0.,
                    ],
                ];
            });
        }
    }
    let mut background =
        studio::surface(&Material::default(), Vec3::ZERO, Vec3::Z, Vec3::Z, 0., 1.);
    background[5][2] = 7.;
    let bg = program.shade(&[background])?[0].to_le_bytes();
    let mut rgb = vec![0u8; 3 * w * h];
    let floor = h as f32 * 0.48 + center.y * zoom;
    for (i, pixel) in rgb.as_chunks_mut::<3>().0.iter_mut().enumerate() {
        let x = (i % w) as f32;
        let y = (i / w) as f32;
        let dx = (x / w as f32 - 0.48) * 1.95;
        let dy = y / h as f32 - 0.41;
        let vignette = (1. - dx * dx * 0.76 - dy * dy * 1.52).max(0.);
        let shadow = if matches!(shot, Shot::Paint(_)) {
            let falloff = ((floor - anchor[i % w]) / zoom / span).max(0.);
            (-((y - floor) / (3. + falloff * 70.)).powi(2) - falloff * 8.).exp() * 0.77
        } else {
            0.
        };
        for k in 0..3 {
            pixel[k] = ((bg[k] as f32 + [12., 17., 22.][k] * vignette) * (1. - shadow)) as u8;
        }
    }
    let ids: Vec<usize> = z
        .iter()
        .enumerate()
        .filter_map(|(i, x)| x.is_finite().then_some(i))
        .collect();
    if ids.is_empty() {
        return Err(ForgeError("no visible geometry".into()));
    }
    for group in ids.chunks(65536) {
        let packets = group.iter().map(|&i| q[i]).collect::<Vec<_>>();
        let colors = program.shade(&packets)?;
        for (&i, c) in group.iter().zip(colors) {
            let color = c.to_le_bytes();
            rgb[3 * i..3 * i + 3].copy_from_slice(if guide[i] {
                &[255, 195, 72]
            } else {
                &color[..3]
            })
        }
    }
    lines.sort_by_key(|l| l.0);
    for (joint, a, b) in lines {
        let d = b - a;
        let steps = (d.truncate().length() * 1.4)
            .ceil()
            .clamp(1., (w + h) as f32 * 2.) as usize;
        let thickness = if joint { 1.84 } else { 0.76 };
        for i in 0..=steps {
            let pt = a + d * (i as f32 / steps as f32);
            if pt.x < 0. || pt.x >= w as f32 || pt.y < 0. || pt.y >= h as f32 {
                continue;
            }
            for y in (pt.y as i32 - 2).max(0)..=(pt.y as i32 + 2).min(h as i32 - 1) {
                for x in (pt.x as i32 - 2).max(0)..=(pt.x as i32 + 2).min(w as i32 - 1) {
                    let j = x as usize + w * y as usize;
                    let dist = (pt.truncate() - Vec2::new(x as f32 + 0.5, y as f32 + 0.5)).length();
                    if !z[j].is_finite() || z[j] - pt.z > 2.6 + dist || dist > thickness {
                        continue;
                    }
                    let a = (thickness - dist).clamp(0., 1.);
                    for k in 0..3 {
                        let c = &mut rgb[j * 3 + k];
                        *c = (*c as f32 * (1. - a)
                            + a * if joint {
                                [255., 128., 48.][k]
                            } else {
                                [4., 9., 18.][k]
                            }) as u8
                    }
                }
            }
        }
    }
    Ok(rgb)
}
pub fn render_gauntlet_textured_frame(
    scene: &Scene,
    maps: &BakedPbr,
    path: &Path,
    options: &RenderOptions,
    strict_rtx: bool,
) -> Result<GpuAdapterInfo> {
    crate::validate_single(options)?;
    let program = GraphProgram::new(
        gauntlet_graph(),
        Hdri::studio(),
        if strict_rtx {
            DevicePolicy::RequireRtx4060Vulkan
        } else {
            DevicePolicy::Auto
        },
    )?;
    let rgb = gauntlet_rgb(
        scene,
        Shot::Paint(maps),
        &program,
        options.width as usize,
        options.height as usize,
        None,
    )?;
    crate::save_png(path, options, &rgb)?;
    Ok(program.adapter())
}
/// World-space strokes are swept into real tubes and depth tested with clay.
pub fn render_sketch3d(
    scene: &Scene,
    strokes: &[Sketch3DStroke],
    path: &Path,
    options: &RenderOptions,
) -> Result<GpuAdapterInfo> {
    crate::validate_single(options)?;
    let mut scene = scene.clone();
    for (i, s) in strokes.iter().enumerate() {
        s.validate()?;
        scene.parts.push(Part {
            id: format!("guide_{i}"),
            mesh: forge_geom::sketch_to_mesh(s)?,
            ..Default::default()
        })
    }
    let program = GraphProgram::new(gauntlet_graph(), Hdri::studio(), DevicePolicy::Auto)?;
    let rgb = gauntlet_rgb(
        &scene,
        Shot::Guides,
        &program,
        options.width as usize,
        options.height as usize,
        None,
    )?;
    crate::save_png(path, options, &rgb)?;
    Ok(program.adapter())
}
