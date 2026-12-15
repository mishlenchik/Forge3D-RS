//! Camera-space visibility on the host, deferred PBR on the selected device.
//! All scene distances are in metres; only the depth and cavity buffers use
//! the shared normalised model frame. This path never draws browser overlays.
use super::*;
use crate::stage7::{GraphProgram, Hdri, SceneGraphs};
use crate::ScenePngCache;
use forge_core::{
    DecalImage, ForgeError, LightKind, Part, Result, Scene, SceneCamera, SceneEnvironment,
    SceneLight, SurfaceDecal, Vec4,
};
use std::sync::Arc;
mod atmosphere;
mod glare;
mod ibl;
pub(crate) mod probe;
mod shadow;
mod transport;
use shadow::{clip_triangle, Light};

pub(crate) fn authored(scene: &Scene) -> bool {
    scene.environment.is_some()
        || !scene.lights.is_empty()
        || !scene.cameras.is_empty()
        || !scene.decals.is_empty()
        || !scene.shader_bindings.is_empty()
}

fn camera(model: &Model, lens: Option<&SceneCamera>, size: Vec2) -> Camera {
    let Some(lens) = lens else {
        return Camera::fit_points(
            model.parts.iter().flat_map(|p| p.pos.iter().copied()),
            View::Hero.direction(),
            0.26,
            size,
            0.87,
            0.49,
        )
        .0;
    };
    let eye = (lens.position - lens.target).normalize();
    let reference = if eye.y.abs() > 0.999 {
        Vec3::Z
    } else {
        Vec3::Y
    };
    let right = reference.cross(eye).normalize();
    let perspective = model.scale / lens.position.distance(lens.target);
    Camera {
        offset: model.normalize(lens.target),
        eye,
        right,
        up: eye.cross(right),
        scale: size.y * 0.5 * perspective / (lens.fov_deg.to_radians() * 0.5).tan(),
        center: size * 0.5,
        perspective,
    }
}

fn environment(env: &SceneEnvironment, pngs: &mut ScenePngCache) -> Result<Option<Hdri>> {
    if let Some(path) = &env.hdri_path {
        if std::path::Path::new(path)
            .extension()
            .and_then(|s| s.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("hdr"))
        {
            use image::{codecs::hdr::HdrDecoder, ImageDecoder};
            let err = |e| ForgeError(format!("Radiance HDR: {e}"));
            let file = std::fs::File::open(path)?;
            if !file.metadata()?.is_file() || file.metadata()?.len() > 64 * 1024 * 1024 {
                return Err(ForgeError("expected Radiance HDR file up to 64 MiB".into()));
            }
            let dec = HdrDecoder::new(std::io::BufReader::new(file)).map_err(err)?;
            let (w, h) = dec.dimensions();
            if !(1..=4096).contains(&w) || !(1..=4096).contains(&h) {
                return Err(ForgeError("expected HDR up to 4096x4096".into()));
            }
            let im = image::DynamicImage::from_decoder(dec)
                .map_err(err)?
                .into_rgb32f();
            return Ok(Some(Hdri::from_latlong(w, h, |x, y| {
                Vec3::from_array(im.get_pixel(x, y).0).clamp(Vec3::ZERO, Vec3::splat(1e8))
            })));
        }
        let im = pngs.load(path)?;
        // Convert sRGB before averaging. Only 256 distinct channel values
        // exist; don't run a transfer-function powf per source channel.
        let lut: [f32; 256] = std::array::from_fn(|i| crate::paint::linear(&[i as u8; 4]).x);
        return Ok(Some(Hdri::from_latlong(im.width, im.height, |x, y| {
            let at = 4 * (x as usize + y as usize * im.width as usize);
            let channel = |k: usize| lut[im.rgba[at + k] as usize];
            Vec3::new(channel(0), channel(1), channel(2))
        })));
    }
    match env.hdri_preset.as_deref() {
        None => Ok(None),
        Some("studio" | "studio7") => Ok(Some(Hdri::studio())),
        Some(v) => Err(ForgeError(format!(
            "unknown HDRI preset {v:?}; use studio7 or hdri_path (lat-long HDR/PNG)"
        ))),
    }
}
struct Surface<'a> {
    part: &'a Part,
    bounds: Aabb,
    decals: Vec<(&'a SurfaceDecal, Option<Arc<DecalImage>>)>,
    graph: Option<usize>,
}
impl Surface<'_> {
    fn pigment(&self, local: Vec3, normal: Vec3, uv: Option<Vec2>, base: Vec3) -> Vec3 {
        self.decals.iter().fold(base, |c, (decal, image)| {
            if let Some(st) = forge_geom::decal_uv(decal, self.bounds, local, normal, uv) {
                let ink = Vec4::from_array(forge_geom::decal_sample(decal, st, image.as_deref()));
                c.lerp(ink.truncate(), ink.w)
            } else {
                c
            }
        })
    }
}
fn surfaces<'a>(model: &Model<'a>, pngs: &mut ScenePngCache) -> Result<Vec<Surface<'a>>> {
    let scene = model.scene;
    model
        .parts
        .iter()
        .map(|p| {
            let part = scene.part(p.id).unwrap();
            let graph = scene.shader_for(part).and_then(|g| {
                scene
                    .shader_bindings
                    .iter()
                    .position(|b| std::ptr::eq(&b.graph, g))
            });
            let decals = scene
                .decals
                .iter()
                .filter(|d| d.target == p.id)
                .map(|d| {
                    if d.face == forge_core::DecalFace::Uv
                        && part.mesh.uvs.len() != part.mesh.positions.len()
                    {
                        return Err(ForgeError(format!(
                            "{} has no UVs for decal projection",
                            p.id
                        )));
                    }
                    Ok((
                        d,
                        d.image.as_deref().map(|path| pngs.load(path)).transpose()?,
                    ))
                })
                .collect::<Result<Vec<_>>>()?;
            Ok(Surface {
                part,
                bounds: part
                    .mesh
                    .bounds()
                    .ok_or_else(|| ForgeError("missing local bounds".into()))?,
                decals,
                graph,
            })
        })
        .collect()
}

#[derive(Default, Clone, Copy)]
struct Hit {
    tri: u32,
    wt: Vec3,
}
fn visibility(model: &Model, cam: &Camera, w: usize, h: usize) -> (Vec<Sample>, Vec<Hit>) {
    let mut g = vec![CLEAR; w * h];
    let mut hits = vec![Hit::default(); w * h];
    for (idx, part) in model.parts.iter().enumerate() {
        for (t, f) in part.faces.iter().enumerate() {
            let [a, b, c] = f.map(|v| part.pos[v]);
            let face =
                (b - a).cross(c - a).normalize_or_zero() * if part.mirrored { -1. } else { 1. };
            let [na, nb, nc] = f.map(|v| part.normal[v]);
            let cv = Vec3::from_array(f.map(|v| part.curvature[v]));
            clip_triangle(cam, [a, b, c], w, h, |i, q, z| {
                if z <= g[i].z {
                    return;
                }
                let pos = a * q.x + b * q.y + c * q.z;
                let mut normal = (na * q.x + nb * q.y + nc * q.z)
                    .try_normalize()
                    .unwrap_or(face);
                if normal.dot(cam.eye - (pos - cam.offset) * cam.perspective) < 0. {
                    normal = -normal;
                }
                g[i] = Sample {
                    part: idx as u32,
                    z,
                    pos,
                    normal,
                    curvature: cv.dot(q),
                    edge: 0.,
                };
                hits[i] = Hit {
                    tri: t as u32,
                    wt: q,
                };
            });
        }
    }
    (g, hits)
}

struct Lighting<'a> {
    env: SceneEnvironment,
    maps: Vec<Light<'a>>,
    graphs: Vec<GraphProgram>,
    sky: Option<&'a ibl::Dome>,
    scale: f32,
    origin: Vec3,
    cam: Camera,
    exposure: f32,
}
fn rgb(v: [f32; 4]) -> Vec3 {
    Vec4::from_array(v).truncate()
}
impl Lighting<'_> {
    fn background(&self, ray: Vec3, vertical: f32) -> studio::Packet {
        let mut q = [[0.; 4]; 6];
        if self.env.world_light_path && !self.graphs.is_empty() {
            q[0] = ray.extend(1.).to_array();
            q[1] = Vec3::Y.extend(0.).to_array();
            q[2] = (-ray).extend(0.).to_array();
            q[5] = [0., self.exposure, 7., 0.];
        } else {
            let sky = if let Some(map) = &self.sky {
                map.radiance.sample(ray)
            } else {
                let bottom = Vec3::from_array(self.env.sky_color);
                let top = Vec3::from_array(self.env.sky_top.unwrap_or(self.env.sky_color));
                top.lerp(bottom, vertical.clamp(0., 1.))
            };
            q[4] = sky.extend(0.).to_array();
            q[5] = [0., self.exposure, 8., 0.];
        }
        q
    }
    fn raw_surface(&self, s: &Sample, part: &Surface, curvature: f32, ao: f32) -> studio::Packet {
        let p = s.pos * self.scale + self.origin;
        let v =
            (self.cam.eye - (s.pos - self.cam.offset) * self.cam.perspective).normalize_or_zero();
        studio::surface(&part.part.material, p, s.normal, v, curvature, ao)
    }
    fn light_surface(
        &self,
        s: &Sample,
        part: &Surface,
        face: [usize; 3],
        wt: Vec3,
        mut q: studio::Packet,
    ) -> studio::Packet {
        let p = rgb(q[0]);
        let n = rgb(q[1]);
        let v = rgb(q[2]);
        let ao = q[5][0];
        let mat = &part.part.material;
        if part.graph.is_some() {
            q[4] = (rgb(q[4]) + Vec3::from_array(mat.emissive))
                .extend(0.)
                .to_array();
        }
        let mut base = rgb(q[3]);
        if !part.decals.is_empty() {
            let mesh = &part.part.mesh;
            let [a, b, c] = face.map(|i| mesh.positions[i]);
            let uv = (mesh.uvs.len() == mesh.positions.len()).then(|| {
                let [a, b, c] = face.map(|i| mesh.uvs[i]);
                a * wt.x + b * wt.y + c * wt.z
            });
            base = part.pigment(
                a * wt.x + b * wt.y + c * wt.z,
                (b - a).cross(c - a).normalize_or_zero(),
                uv,
                base,
            );
        }
        let grain = studio::noise(p * 130.);
        let wear = studio::wear(p * 2.5);
        let n = (n + Vec3::new(grain, wear, studio::noise(p * 64.)) * 0.018).normalize_or_zero();
        base *= 1. + 0.045 * grain + 0.064 * wear;
        let rough = (q[0][3] + 0.068 * wear + 0.038 * grain).clamp(0.10, 1.);
        let nv = n.dot(v).clamp(0.01, 1.);
        let dome = Vec3::from_array(self.env.sky_color);
        let reflected = (-v).reflect(n);
        let (mut diffuse, reflection) = if let Some(sky) = self.sky {
            (sky.diffuse(n), sky.reflection(reflected, rough))
        } else {
            (dome * (0.36 + 0.32 * n.y), dome)
        };
        let mut specular = reflection * (1. - rough * 0.7);
        // A deliberately dark environment must stay dark: add a studio
        // fallback only when neither an HDRI nor explicit lights exist.
        if self.maps.is_empty() && self.sky.is_none() {
            diffuse += Vec3::new(1., 0.94, 0.87) * n.dot(Vec3::new(-0.4, 0.8, 0.45)).max(0.);
        }
        for light in &self.maps {
            let Some((dir, incident)) = light.incident(p) else {
                continue;
            };
            let nl = n.dot(dir);
            if nl <= 0. {
                continue;
            }
            let visibility = light.visibility(s.pos, s.normal, dir);
            let energy = incident * (nl * visibility);
            diffuse += energy * std::f32::consts::FRAC_1_PI;
            let nh = n.dot((dir + v).normalize_or_zero()).max(0.);
            let a = rough.powi(4);
            let g = (rough + 1.).powi(2) * 0.125;
            let distribution =
                a / (std::f32::consts::PI * (nh * nh * (a - 1.) + 1.).powi(2)).max(1e-6);
            specular +=
                energy * (distribution * 0.25 / ((nv * (1. - g) + g) * (nl * (1. - g) + g)));
        }
        // The veil is reconstructed from the frontmost surface later.
        // Redistribute excess emission through the energy-normalized lens PSF.
        let emission = rgb(q[4]) - glare::excess(mat.emissive) * 0.25;
        [
            diffuse.extend(rough).to_array(),
            specular.extend(q[1][3]).to_array(),
            reflection.extend(nv).to_array(),
            base.extend((1. - q[3][3]).max(q[4][3])).to_array(),
            emission.extend(0.).to_array(),
            [ao, self.exposure, 8., 0.],
        ]
    }
}

fn focus(
    rgb: &mut [u32],
    g: &[Sample],
    w: usize,
    h: usize,
    model: &Model,
    cam: Camera,
    lens: &SceneCamera,
) {
    let Some(aperture) = lens.aperture.filter(|a| *a > 0.) else {
        return;
    };
    let focus = lens
        .focal_distance
        .unwrap_or_else(|| lens.position.distance(lens.target));
    let original = rgb.to_vec();
    for (i, pixel) in rgb.iter_mut().enumerate() {
        let z = (1. / cam.perspective - g[i].z) * model.scale;
        let radius =
            (cam.scale / cam.perspective * aperture * 0.5 * (z.recip() - focus.recip()).abs())
                .min(18.);
        if radius < 0.6 {
            continue;
        }
        let mut color = Vec3::ZERO;
        for j in 0..16 {
            let offset =
                Vec2::from_angle(j as f32 * 2.3999631) * (radius * ((j as f32 + 0.5) / 16.).sqrt());
            let x = (i % w)
                .saturating_add_signed(offset.x.round() as isize)
                .min(w - 1);
            let y = (i / w)
                .saturating_add_signed(offset.y.round() as isize)
                .min(h - 1);
            color += Vec3::from_array(
                original[x + y * w].to_le_bytes()[..3]
                    .try_into()
                    .map(|p: [u8; 3]| p.map(f32::from))
                    .unwrap(),
            );
        }
        *pixel = pack(color / 16.);
    }
}

pub(crate) fn draw(
    model: &Model,
    width: usize,
    height: usize,
    studio: &mut Studio,
    name: Option<&str>,
    viewport: bool,
) -> Result<Frame> {
    draw_sampled(model, width, height, studio, name, viewport, None)
}
pub(crate) fn draw_sampled(
    model: &Model,
    width: usize,
    height: usize,
    studio: &mut Studio,
    name: Option<&str>,
    viewport: bool,
    samples: Option<u32>,
) -> Result<Frame> {
    #[cfg(feature = "gpu")]
    let accelerated = studio.graph_kernel().is_some();
    let result = draw_internal(
        model,
        [width, height],
        studio,
        name,
        viewport,
        samples,
        None,
    );
    // A failed adapter cannot leave a mixed CPU/GPU frame or be reported
    // as hardware success. Strict hardware probes never take this branch.
    #[cfg(feature = "gpu")]
    if accelerated && studio.may_retry_on_cpu() {
        drop(result);
        return draw_internal(
            model,
            [width, height],
            studio,
            name,
            viewport,
            samples,
            None,
        );
    }
    result
}

// Only the dedicated 1× full-frame CPU observation path asks for evidence.
// Existing render passes never allocate the extra histogram or part counters.
fn draw_internal(
    model: &Model,
    [width, height]: [usize; 2],
    studio: &mut Studio,
    name: Option<&str>,
    viewport: bool,
    samples: Option<u32>,
    evidence: Option<probe::Evidence<'_>>,
) -> Result<Frame> {
    let scene = model.scene;
    scene.validate_declarative()?;
    let lens = match name {
        Some(n) => Some(
            scene
                .cameras
                .iter()
                .find(|c| c.name == n)
                .ok_or_else(|| ForgeError(format!("unknown camera {n:?}")))?,
        ),
        None => scene.cameras.first(),
    };
    let fw = if viewport { width * 72 / 100 } else { width };
    let fh = if viewport {
        (height * 78 / 100).min(fw * 3 / 4)
    } else {
        height
    };
    let y0 = (height - fh) / 2;
    let ss = match samples {
        Some(4) if (fw * fh) as u64 > crate::limits::FOUR_SAMPLE_PIXELS => {
            return Err(ForgeError(
                "four-sample beauty limited to 3 MP output".into(),
            ))
        }
        Some(4) => 2,
        Some(1) => 1,
        Some(_) => return Err(ForgeError("beauty samples must be 1 or 4".into())),
        None if (fw * fh) as u64 <= crate::limits::AUTO_FOUR_SAMPLE_PIXELS => 2,
        None => 1,
    };
    let (w, h) = (fw * ss, fh * ss);
    let cam = camera(model, lens, Vec2::new(w as f32, h as f32));
    let env = scene.environment.clone().unwrap_or_default();
    let mut pngs = ScenePngCache::default();
    let sky = environment(&env, &mut pngs)?.map(ibl::Dome::new);
    let surfaces = surfaces(model, &mut pngs)?;
    drop(pngs); // Release environment-only source pixels before frame buffers.
    let graphs = scene
        .shader_bindings
        .iter()
        .map(|b| {
            let mut hdr = Hdri::studio();
            if let Some(map) = &sky {
                hdr.linear_rgb.clone_from(&map.radiance.linear_rgb);
            }
            hdr.key = b.graph.world.hdri_key.clone();
            GraphProgram::for_scene(b.graph.clone(), hdr)
        })
        .collect::<Result<Vec<_>>>()?;
    let key = sky.as_ref().and_then(|dome| dome.key.as_ref());
    let area = (scene.lights.len() + usize::from(key.is_some())).max(1) as f32;
    let maps = scene
        .lights
        .iter()
        .chain(key)
        .map(|l| {
            let side = if l.kind == LightKind::Directional {
                1536
            } else {
                384
            };
            Light::new(
                model,
                l,
                side.min((4200. / (area * 6.).sqrt()).max(64.) as usize),
            )
        })
        .collect();
    let lighting = Lighting {
        graphs,
        maps,
        sky: sky.as_ref(),
        scale: model.scale,
        origin: model.origin,
        cam,
        exposure: env.exposure.exp2(),
        env,
    };
    let (g, hits) = visibility(model, &cam, w, h);
    let atmosphere = atmosphere::Atmosphere::new(&lighting, model, w, h);
    let glare = glare::Glare::new(model, &g, w, h, &lighting);
    let mut graphs = SceneGraphs::new(&lighting.graphs, studio);
    let transport =
        transport::Transport::new(&lighting, model, &surfaces, &g, &hits, [w, h], &mut graphs)?;
    let mut colors = Vec::with_capacity(g.len());
    let mut anchors = vec![(Vec2::ZERO, 0usize); model.parts.len()];
    const TILE: usize = 65536;
    let mut batch = Vec::with_capacity(g.len().min(TILE));
    let mut capture = evidence
        .as_ref()
        .is_some_and(|v| v.meter != probe::Meter::Off)
        .then(|| Vec::with_capacity(g.len()));
    for (tile, chunk) in g.chunks(TILE).enumerate() {
        let offset = tile * TILE;
        let center = |i: usize| Vec2::new((i % w) as f32 + 0.5, (i / w) as f32 + 0.5);
        for (slot, s) in chunk.iter().enumerate() {
            let i = offset + slot;
            let xy = center(i);
            let packet = if s.part != u32::MAX {
                let part = s.part as usize;
                anchors[part].0 += xy;
                anchors[part].1 += 1;
                let (curv, ao) = cavity(&g, i, w, h, cam.scale);
                graphs.assign(slot, surfaces[part].graph);
                lighting.raw_surface(s, &surfaces[part], curv, ao)
            } else {
                let q = lighting.background(lighting.ray(xy), xy.y / h as f32);
                if q[5][2] == 7. {
                    graphs.assign(slot, Some(0));
                }
                q
            };
            batch.push(packet);
        }
        graphs.resolve(&mut batch)?;
        for (slot, (q, s)) in batch.iter_mut().zip(chunk).enumerate() {
            let i = offset + slot;
            let xy = center(i);
            if s.part != u32::MAX {
                let part = s.part as usize;
                let hit = hits[i];
                let face = model.parts[part].faces[hit.tri as usize];
                *q = lighting.light_surface(s, &surfaces[part], face, hit.wt, *q);
                transport.apply(s, xy, q);
            }
            if let Some(fog) = &atmosphere {
                fog.apply(&lighting, s, xy, q);
            }
            if let Some(glow) = &glare {
                q[4] = (rgb(q[4]) + glow.sample(i % w, i / w))
                    .extend(0.)
                    .to_array();
            }
        }
        if let Some(linear) = &mut capture {
            linear.extend(batch.iter().map(studio::scene_radiance));
        }
        let pixels = graphs.studio.shade(&batch);
        if pixels.len() != batch.len() {
            return Err(ForgeError("incomplete beauty shading dispatch".into()));
        }
        colors.extend(pixels);
        batch.clear();
    }
    if let Some(lens) = lens {
        focus(&mut colors, &g, w, h, model, cam, lens);
    }
    let mut nearest = vec![(Vec2::ZERO, f32::INFINITY); anchors.len()];
    if viewport {
        for (i, s) in g.iter().enumerate().filter(|(_, s)| s.part != u32::MAX) {
            let id = s.part as usize;
            let (sum, count) = anchors[id];
            let point = Vec2::new((i % w) as f32, (i / w) as f32);
            let d = point.distance_squared(sum / count as f32);
            if d < nearest[id].1 {
                nearest[id] = (point, d)
            }
        }
    }
    let shift = Vec2::new(0., y0 as f32);
    let anchors = nearest
        .into_iter()
        .enumerate()
        .filter(|(_, (_, d))| d.is_finite())
        .map(|(id, (p, _))| (id, p / ss as f32 + shift))
        .collect();
    let mut rgb = [22, 30, 42].repeat(width * height);
    for y in 0..fh {
        for x in 0..fw {
            let i = y * ss * w + x * ss;
            let o = ((y + y0) * width + x) * 3;
            let mut p = colors[i].to_le_bytes();
            if ss == 2 {
                for (k, c) in p.iter_mut().enumerate().take(3) {
                    let sum = [i, i + 1, i + w, i + w + 1]
                        .iter()
                        .map(|j| colors[*j].to_le_bytes()[k] as u16)
                        .sum::<u16>();
                    *c = ((sum + 2) / 4) as u8;
                }
            }
            rgb[o..o + 3].copy_from_slice(&p[..3]);
        }
    }
    if let Some(out) = evidence {
        debug_assert!(!viewport && ss == 1);
        let bracket = capture.map(|linear| {
            let preview = (out.meter == probe::Meter::Selected).then_some(rgb.as_mut_slice());
            probe::bracket(
                &g,
                out.focus,
                &linear,
                &colors,
                lighting.env.exposure,
                preview,
                |pixels| {
                    if let Some(lens) = lens {
                        focus(pixels, &g, w, h, model, cam, lens);
                    }
                },
            )
        });
        *out.result = probe::observe(model, lens, [width, height], &g, &rgb, &cam, out.focus);
        if let Some(value) = bracket {
            out.result["exposure_bracket"] = value;
        }
    }
    Ok(Frame {
        rgb,
        low: shift,
        high: shift + Vec2::new(fw as f32, fh as f32),
        anchors,
        camera: Camera {
            scale: cam.scale / ss as f32,
            center: cam.center / ss as f32 + shift,
            ..cam
        },
        viewport,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_core::{DecalPattern, Mesh, ShaderGraphBinding};

    fn plaque() -> Scene {
        Scene {
            parts: vec![Part {
                id: "panel".into(),
                mesh: Mesh {
                    positions: vec![
                        Vec3::new(-1., -1., 0.),
                        Vec3::new(1., -1., 0.),
                        Vec3::new(1., 1., 0.),
                        Vec3::new(-1., 1., 0.),
                    ],
                    faces: vec![vec![0, 1, 2, 3]],
                    ..Default::default()
                },
                ..Default::default()
            }],
            cameras: vec![
                SceneCamera {
                    name: "front".into(),
                    position: Vec3::Z * 4.,
                    ..Default::default()
                },
                SceneCamera {
                    name: "roof".into(),
                    position: Vec3::Y * 4.,
                    ..Default::default()
                },
            ],
            environment: Some(SceneEnvironment {
                sky_color: [0.21, 0.22, 0.34],
                sky_top: Some([0.002, 0.004, 0.014]),
                ..Default::default()
            }),
            ..Default::default()
        }
    }
    fn still(s: &Scene, name: &str) -> Result<Vec<u8>> {
        let m = Model::new(s)?;
        Ok(draw(&m, 96, 64, &mut Studio::new(), Some(name), false)?.rgb)
    }
    #[test]
    fn exposure_bracket_predicts_exact_focused_luma_after_lens_blur() -> Result<()> {
        let mut s = plaque();
        s.cameras[0].aperture = Some(0.075);
        s.cameras[0].focal_distance = Some(2.);
        for ev in [-7., 8.] {
            s.environment.as_mut().unwrap().exposure = ev;
            let reference = crate::probe_beauty_focused(&s, Some("front"), 2., Some("panel"))?;
            let probe = crate::probe_exposure(&s, Some("front"), 2., Some("panel"))?;
            assert_eq!(probe.rgb, reference.rgb);
            let selection = &probe.measurements["exposure_bracket"];
            assert_eq!(selection["state"], "review", "{selection}");
            assert_eq!(
                selection["baseline"]["luma8"],
                reference.measurements["focus_luma8"]
            );
            let preview = crate::probe_exposure_preview(&s, Some("front"), 2., Some("panel"))?;
            assert_eq!(preview.measurements["exposure_bracket"], *selection);
            let next = selection["selected"]["exposure"].as_f64().unwrap() as f32;
            assert!(next.abs() < ev.abs() && (next - ev).abs() <= 4.);
            s.environment.as_mut().unwrap().exposure = next;
            let approved = crate::probe_beauty_focused(&s, Some("front"), 2., Some("panel"))?;
            assert_eq!(approved.rgb, preview.rgb);
            assert_eq!(
                preview.measurements["focus_luma8"],
                selection["selected"]["luma8"]
            );
            assert_eq!(
                approved.measurements["focus_luma8"],
                selection["selected"]["luma8"]
            );
            assert!(approved.measurements.get("exposure_bracket").is_none());
        }
        Ok(())
    }
    #[test]
    fn focus_distinguishes_occlusion_crop_direction_and_exact_ties_without_altering_rgb(
    ) -> Result<()> {
        let mut scene = plaque();
        let mut cover = scene.parts[0].clone();
        cover.id = "cover".into();
        cover.transform.translation = Vec3::new(0., 0., 0.5);
        scene.parts.push(cover);
        let observe = |scene: &Scene, id: &str| {
            crate::probe_beauty_focused(scene, Some("front"), 2.0, Some(id))
        };
        let first = observe(&scene, "panel")?;
        let ordinary = crate::probe_beauty(&scene, Some("front"), 2.0)?;
        assert_eq!(first.rgb, ordinary.rgb);
        assert!(ordinary.measurements.get("focus").is_none());
        let hidden = &first.measurements["focus"];
        assert_eq!(hidden["state"], "occluded", "{hidden}");
        assert_eq!(hidden["visible_pixels"], 0);
        assert!(hidden["projected_pixels"].as_u64().unwrap() > 100);
        assert_eq!(hidden["blockers"][0]["id"], "cover");
        assert_eq!(hidden["blockers"][0]["pixels"], hidden["projected_pixels"]);
        assert!(hidden["visible_xywh_px"].is_null());
        let front = &observe(&scene, "cover")?.measurements["focus"];
        assert_eq!(front["state"], "visible");
        assert_eq!(front["visible_fraction_in_frame"], 1.0);
        scene.parts[1].transform.translation.x = 1.;
        let partial = &observe(&scene, "panel")?.measurements["focus"];
        assert_eq!(partial["state"], "partially_visible", "{partial}");
        let fraction = partial["visible_fraction_in_frame"].as_f64().unwrap();
        assert!(fraction > 0.2 && fraction < 0.8);
        assert_eq!(
            partial["hidden_pixels"].as_u64().unwrap()
                + partial["visible_pixels"].as_u64().unwrap(),
            partial["projected_pixels"].as_u64().unwrap()
        );
        scene.parts[1].transform.translation = Vec3::ZERO;
        let tie = &observe(&scene, "cover")?.measurements["focus"];
        assert_eq!(tie["state"], "depth_tie", "{tie}");
        assert_eq!(tie["depth_ties"], tie["hidden_pixels"]);
        scene.parts[1].transform.translation = Vec3::X * 12.;
        let outside = &observe(&scene, "cover")?.measurements["focus"];
        assert_eq!(outside["state"], "outside_frame");
        assert!(outside["visible_fraction_in_frame"].is_null());
        scene.parts[1].transform.translation = Vec3::Z * 8.;
        let behind = &observe(&scene, "cover")?.measurements["focus"];
        assert_eq!(behind["state"], "behind_camera");
        assert!(observe(&scene, "unknown").is_err());
        Ok(())
    }

    #[test]
    fn compare_authored_cameras_matches_exact_frame_without_reading_textures() -> Result<()> {
        let mut scene = plaque();
        let mut cover = scene.parts[0].clone();
        cover.id = "screen".into();
        cover.transform.translation = Vec3::new(0., 0., 1.);
        scene.parts.push(cover);
        scene.cameras.push(SceneCamera {
            name: "behind".into(),
            position: Vec3::NEG_Z * 4.,
            ..Default::default()
        });
        for aspect in [0.7, 1.6] {
            let measures = crate::probe_part_cameras(&scene, Some("behind"), aspect, "panel")?;
            assert_eq!(measures.len(), 3);
            assert_eq!(measures[0].camera.as_deref(), Some("behind"));
            assert_eq!(measures[0].focus["state"], "visible");
            assert_eq!(measures[1].focus["state"], "occluded");
            for m in &measures {
                let evidence = crate::probe_beauty_focused(
                    &scene,
                    m.camera.as_deref(),
                    aspect,
                    Some("panel"),
                )?;
                assert_eq!(m.focus, evidence.measurements["focus"]);
            }
        }
        let mut env = scene.environment.clone().unwrap();
        env.hdri_path = Some("never-read-during-selection.hdr".into());
        scene.environment = Some(env);
        for i in 0..12 {
            scene.cameras.push(SceneCamera {
                name: format!("other-{i}"),
                position: Vec3::X * 4.,
                ..Default::default()
            });
        }
        let bounded = crate::probe_part_cameras(&scene, Some("other-11"), 1., "panel")?;
        assert_eq!(bounded.len(), 8);
        assert_eq!(bounded[0].camera.as_deref(), Some("other-11"));
        assert!(crate::probe_part_cameras(&scene, Some("missing"), 1., "panel").is_err());
        assert!(crate::probe_part_cameras(&scene, None, 1., "missing").is_err());
        scene.cameras.clear();
        let auto = crate::probe_part_cameras(&scene, None, 1., "panel")?;
        assert_eq!(auto.len(), 1);
        assert!(auto[0].camera.is_none());
        Ok(())
    }

    #[test]
    fn probe_matches_beauty_pixels_and_reports_missing_subjects() -> Result<()> {
        let mut scene = plaque();
        let probe = crate::probe_beauty(&scene, Some("front"), 2.)?;
        assert_eq!((probe.width, probe.height), (256, 128));
        let expected = draw_sampled(
            &Model::new(&scene)?,
            256,
            128,
            &mut Studio::cpu(),
            Some("front"),
            false,
            Some(1),
        )?;
        assert_eq!(probe.rgb, expected.rgb);
        assert_eq!(probe.measurements["camera"], "front");
        assert_eq!(probe.measurements["visible_parts"], 1);
        assert_eq!(probe.measurements["largest_visible"][0]["id"], "panel");
        assert!(probe.measurements["geometry_pixels"].as_u64().unwrap() > 100);
        scene.cameras[0].target = Vec3::Z * 8.;
        let empty = crate::probe_beauty(&scene, None, 0.5)?;
        assert_eq!((empty.width, empty.height), (128, 256));
        assert_eq!(
            empty.measurements["flags"],
            serde_json::json!(["no_visible_geometry"])
        );
        assert!(crate::probe_beauty(&scene, None, f32::NAN).is_err());
        assert!(crate::probe_beauty(&scene, Some("wrong"), 1.).is_err());
        Ok(())
    }
    #[test]
    fn beauty_camera_and_surface_decal() -> Result<()> {
        let mut scene = plaque();
        let clean = still(&scene, "front")?;
        assert!(still(&scene, "absent").is_err());
        assert_ne!(still(&scene, "roof")?, clean);
        assert!(clean[2] < clean[96 * 63 * 3 + 2]);
        scene.decals.push(SurfaceDecal {
            target: "panel".into(),
            pattern: Some(DecalPattern::Stencil),
            stencil: vec!["#".into()],
            size: [0.6, 0.6],
            color: [0., 0.15, 0.95, 1.],
            ..Default::default()
        });
        let ink = still(&scene, "front")?;
        let center = (32 * 96 + 48) * 3;
        assert!(ink[center + 2] > clean[center + 2] && ink[center] < clean[center]);
        assert_eq!(ink[..3], clean[..3]);
        Ok(())
    }
    #[test]
    fn height_fog_attenuates_low_surfaces_and_spotlights_cross_empty_space() -> Result<()> {
        let mut scene = plaque();
        scene.environment = Some(SceneEnvironment {
            sky_color: [0.; 3],
            fog_color: Some([0.; 3]),
            fog_density: 0.36,
            fog_height_falloff: 2.5,
            ..Default::default()
        });
        scene.parts[0].material.emissive = [0.6, 0.0, 0.0];
        let dark = still(&scene, "front")?;
        let pixel = |x: usize, y: usize| 3 * (y * 96 + x);
        assert!(dark[pixel(48usize, 22usize)] > dark[pixel(48, 42)]);
        scene.lights.push(SceneLight {
            name: "beam".into(),
            kind: LightKind::Spot,
            position: Vec3::new(-2.2, 0., 2.),
            direction: Vec3::X,
            inner_cone_deg: 6.,
            outer_cone_deg: 24.,
            intensity: 25.,
            color: [0., 1., 0.],
            ..Default::default()
        });
        let shaft = still(&scene, "front")?;
        assert!(shaft[pixel(74, 32) + 1] > dark[pixel(74, 32) + 1]);
        Ok(())
    }
    #[test]
    fn glow_uses_hdr_emission_not_albedo() -> Result<()> {
        let mut s = plaque();
        let baseline = still(&s, "front")?;
        s.parts[0].material.emissive = [1., 0., 0.];
        let no_glare = still(&s, "front")?;
        s.parts[0].material.emissive = [12., 0., 0.];
        let bright = still(&s, "front")?;
        let outside = (32 * 96 + 27) * 3;
        assert_eq!(baseline[outside], no_glare[outside]);
        assert!(bright[outside] > no_glare[outside]);
        Ok(())
    }
    #[test]
    fn shader_binding_and_world_path_are_independent() -> Result<()> {
        let mut s = plaque();
        let raw = still(&s, "front")?;
        s.shader_bindings.push(ShaderGraphBinding {
            part: Some("panel".into()),
            material: None,
            graph: crate::stage7::gauntlet_graph(),
        });
        let bound = still(&s, "front")?;
        assert_ne!(raw, bound);
        assert_eq!(raw[..3], bound[..3]);
        s.environment.as_mut().unwrap().world_light_path = true;
        let backdrop = still(&s, "front")?;
        assert_ne!(bound[..3], backdrop[..3]);
        let center = (32 * 96 + 48) * 3;
        assert_eq!(bound[center..center + 3], backdrop[center..center + 3]);
        Ok(())
    }
    #[test]
    fn perspective_clips_the_near_plane() {
        let s = plaque();
        let model = Model::new(&s).unwrap();
        let cam = camera(&model, s.cameras.first(), Vec2::splat(40.));
        let mut hits = 0;
        clip_triangle(
            &cam,
            [
                Vec3::new(-0.8, -0.7, 0.),
                Vec3::new(0.8, -0.7, 0.),
                Vec3::new(0., 1., 3.),
            ],
            40,
            40,
            |_, q, z| {
                hits += 1;
                assert!(q.is_finite() && (q.element_sum() - 1.).abs() < 0.001);
                assert!(z < 2.);
            },
        );
        assert!(hits > 40);
    }
}
