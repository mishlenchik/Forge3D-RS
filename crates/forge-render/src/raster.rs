//! Deterministic triangle z-buffer, geometry terms and a shadow catcher.
//! Positions are normalized to one studio unit but annotations use world units.
use crate::{
    mesh::{studio_basis, world_basis, Model},
    studio::{self, Studio, KEY},
};
use forge_core::{Aabb, SculptRenderStyle, Vec2, Vec3};
mod key;
pub(crate) mod scene;
pub(crate) mod skin;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum View {
    Hero,
    Front,
    Side,
    Normals,
}
impl View {
    pub fn ortho(self) -> bool {
        matches!(self, View::Front | View::Side)
    }
    pub fn direction(self) -> Vec3 {
        match self {
            View::Front => Vec3::Z,
            View::Side => Vec3::X,
            _ => Vec3::new(0.73, 0.51, 1.0).normalize(),
        }
    }
    pub fn axes(self) -> [Vec2; 3] {
        let right = Vec3::Y.cross(self.direction()).normalize();
        let up = self.direction().cross(right);
        [Vec3::X, Vec3::Y, Vec3::Z].map(|a| Vec2::new(right.dot(a), -up.dot(a)))
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Camera {
    offset: Vec3,
    right: Vec3,
    up: Vec3,
    eye: Vec3,
    pub(crate) scale: f32,
    center: Vec2,
    perspective: f32,
}
impl Camera {
    pub(crate) fn project(&self, p: Vec3) -> Vec3 {
        let p = p - self.offset;
        let z = self.eye.dot(p);
        let d = self.scale / (1.0 - self.perspective * z);
        (self.center + Vec2::new(self.right.dot(p), -self.up.dot(p)) * d).extend(z)
    }
    /// A clean frame has no leader lines. Fit the projected silhouette,
    /// rather than the empty corners of a world-aligned bounding box.
    pub(crate) fn fit_points(
        points: impl Iterator<Item = Vec3>,
        eye: Vec3,
        perspective: f32,
        size: Vec2,
        fill: f32,
        vertical_center: f32,
    ) -> (Self, Vec2, Vec2) {
        let eye = eye.normalize();
        let right = Vec3::Y.cross(eye).normalize();
        let mut cam = Self {
            offset: Vec3::ZERO,
            eye,
            right,
            up: eye.cross(right),
            perspective,
            scale: 1.0,
            center: Vec2::ZERO,
        };
        let mut min = Vec2::splat(f32::INFINITY);
        let mut max = -min;
        for p in points {
            let xy = cam.project(p).truncate();
            min = min.min(xy);
            max = max.max(xy);
        }
        let extent = (max - min).max(Vec2::splat(1e-7));
        cam.scale = (size * fill / extent).min_element();
        let center = size * Vec2::new(0.5, vertical_center);
        cam.center = center - (min + max) * 0.5 * cam.scale;
        (
            cam,
            cam.center + min * cam.scale,
            cam.center + max * cam.scale,
        )
    }
    /// Keep a stable, near eye-level 3/4 view of the +Z front. The
    /// target centroid controls translation only: a high brow or crown
    /// must not pitch the camera down towards the floor.
    fn macro_camera(target: Aabb, w: f32, h: f32) -> (Self, Vec2, Vec2) {
        let offset = target.center();
        let eye = Vec3::new(0.36, 0.15, 0.92).normalize();
        let right = Vec3::Y.cross(eye).normalize();
        let up = eye.cross(right);
        let mut cam = Self {
            offset: Vec3::ZERO,
            right,
            up,
            eye,
            scale: 1.0,
            center: Vec2::ZERO,
            perspective: 0.,
        };
        let mut extent = Vec2::ZERO;
        for p in target.corners() {
            extent = extent.max(cam.project(p - offset).truncate().abs());
        }
        if extent.max_element() < 1e-7 {
            extent = Vec2::splat(0.005);
        }
        let screen = Vec2::new(w, h);
        cam.scale = (screen * 0.30 / extent.max(Vec2::splat(1e-8))).min_element();
        let half = screen * 0.5;
        cam.center = half - cam.project(offset).truncate();
        (cam, half - extent * cam.scale, half + extent * cam.scale)
    }

    /// Project all eight transformed world-AABB corners through the same
    /// lens as the mesh. Each side reserves at least 15% of the panel;
    /// one axis is tight, and free width can accommodate hero leader lines.
    fn auto_frame_camera(model: &Model, view: View, w: f32, h: f32) -> (Self, Vec2, Vec2) {
        let eye = view.direction();
        let right = Vec3::Y.cross(eye).normalize();
        let mut cam = Self {
            offset: Vec3::ZERO,
            right,
            up: eye.cross(right),
            eye,
            scale: 1.0,
            center: Vec2::ZERO,
            perspective: if view.ortho() { 0.0 } else { 0.245 },
        };
        let mut min = Vec2::splat(f32::INFINITY);
        let mut max = -min;
        for p in model.bounds.corners() {
            let xy = cam.project(p).truncate();
            min = min.min(xy);
            max = max.max(xy);
        }
        let dim = (max - min).max(Vec2::splat(1e-7));
        const MARGIN: f32 = 0.15;
        let size = Vec2::new(w, h);
        cam.scale = (size * (1. - 2. * MARGIN) / dim).min_element();
        let mut center = 0.5 * size;
        if view == View::Hero {
            center.x = (w * 0.405).max(w * MARGIN + 0.5 * dim.x * cam.scale);
        }
        cam.center = center - (min + max) * 0.5 * cam.scale;
        let low = cam.center + min * cam.scale;
        let high = cam.center + max * cam.scale;
        (cam, low, high)
    }
}

#[derive(Clone, Copy)]
struct Sample {
    z: f32,
    pos: Vec3,
    normal: Vec3,
    curvature: f32,
    edge: f32,
    part: u32,
}
const CLEAR: Sample = Sample {
    z: f32::NEG_INFINITY,
    pos: Vec3::ZERO,
    normal: Vec3::ZERO,
    curvature: 0.0,
    edge: 0.0,
    part: u32::MAX,
};

/// Incremental barycentric edge functions evaluated at pixel centers.
pub(crate) fn triangle(
    points: [Vec3; 3],
    w: usize,
    h: usize,
    mut pixel: impl FnMut(usize, Vec3, f32),
) {
    let [a, b, c] = points.map(|p| p.truncate());
    let area = (b - a).perp_dot(c - a);
    if area.abs() < 1e-8 {
        return;
    }
    let low = a.min(b).min(c).floor().max(Vec2::ZERO).as_uvec2();
    let high = a
        .max(b)
        .max(c)
        .ceil()
        .min(Vec2::new(w as f32, h as f32))
        .as_uvec2();
    let dx = Vec3::new(b.y - c.y, c.y - a.y, a.y - b.y) / area;
    let dy = Vec3::new(c.x - b.x, a.x - c.x, b.x - a.x) / area;
    let scale =
        Vec3::splat(area.abs()) / Vec3::new((b - c).length(), (c - a).length(), (a - b).length());
    for y in low.y..high.y {
        let row = Vec3::X + dy * (y as f32 + 0.5 - a.y);
        for x in low.x..high.x {
            let weights = row + dx * (x as f32 + 0.5 - a.x);
            if weights.min_element() >= -1e-6 {
                pixel(
                    y as usize * w + x as usize,
                    weights,
                    (weights * scale).min_element(),
                );
            }
        }
    }
}

fn blur(img: &mut [f32], w: usize, h: usize, r: usize) {
    let mut tmp = vec![0.0; w * h];
    for _ in 0..3 {
        for (src, dst) in img.chunks_exact(w).zip(tmp.chunks_exact_mut(w)) {
            let mut sum: f32 = src[..r].iter().sum();
            for x in 0..w {
                if x + r < w {
                    sum += src[x + r];
                }
                if x > r {
                    sum -= src[x - r - 1];
                }
                dst[x] = sum / (2 * r + 1) as f32;
            }
        }
        for x in 0..w {
            let mut sum: f32 = (0..r).map(|y| tmp[x + y * w]).sum();
            for y in 0..h {
                if y + r < h {
                    sum += tmp[(y + r) * w + x];
                }
                if y > r {
                    sum -= tmp[(y - r - 1) * w + x];
                }
                img[y * w + x] = sum / (2 * r + 1) as f32;
            }
        }
    }
}

/// Separate near-ground contact mask and key-cast penumbra. Projection uses
/// the lowest point of the transformed scene, not a guessed ellipse.
pub(crate) fn shadows(model: &Model, cam: &Camera, w: usize, h: usize) -> Vec<f32> {
    let mut broad = vec![0.0f32; w * h];
    let mut tight = broad.clone();
    for part in &model.parts {
        let projected: Vec<_> = part
            .pos
            .iter()
            .map(|&p| {
                let p = studio_basis(p);
                let key = studio_basis(KEY);
                let height = (p.z - model.min_z).max(0.);
                let cast = p - (key - p) * (height / (key.z - p.z));
                let reach = p.lerp(cast, 0.43);
                let ground = Vec3::new(reach.x, reach.y, model.min_z);
                let screen = cam.project(world_basis(ground));
                Vec3::new(screen.x, screen.y, 1.0 / (1.0 + height * 17.0))
            })
            .collect();
        for f in &part.faces {
            let tri = f.map(|i| projected[i]);
            let weight = Vec3::from_array(tri.map(|p| p.z));
            triangle(tri, w, h, |i, q, _| {
                let near = weight.dot(q);
                broad[i] = broad[i].max(0.14 + 0.39 * near);
                tight[i] = tight[i].max(near * near * 0.61);
            });
        }
    }
    let radius = w.min(h) as f32;
    blur(&mut broad, w, h, ((radius * 0.036) as usize).max(1));
    blur(&mut tight, w, h, ((radius * 0.009) as usize).max(1));
    for (b, t) in broad.iter_mut().zip(tight) {
        *b = (*b + t).clamp(0.0, 0.84);
    }
    broad
}

const OUTER_CAVITY_RADIUS: f32 = 0.028;
fn sample_radius(scale: f32, radius: f32) -> usize {
    ((scale * radius) as usize).clamp(1, 64)
}

/// Short-range horizon occlusion and signed curvature sampled from the
/// visible geometry. Reject depth discontinuities outside the object-space
/// radius, so remote parts do not contaminate one another.
fn cavity(g: &[Sample], i: usize, w: usize, h: usize, scale: f32) -> (f32, f32) {
    let x = i % w;
    let y = i / w;
    let a = g[i];
    let mut shade = 0.0;
    let mut ridge = 0.0;
    for (radius, range) in [(0.006, 0.032), (OUTER_CAVITY_RADIUS, 0.103)] {
        let r = sample_radius(scale, radius);
        if x < r || y < r || x + r >= w || y + r >= h {
            continue;
        }
        for j in [
            i - r,
            i + r,
            i - r * w,
            i + r * w,
            i - r * w - r,
            i - r * w + r,
            i + r * w - r,
            i + r * w + r,
        ] {
            let b = g[j];
            if b.part == u32::MAX {
                continue;
            }
            let d = b.pos - a.pos;
            let l = d.length();
            if l <= 0.000001 || l > range {
                continue;
            }
            let tilt = d.dot(a.normal) / l;
            let weight = 1.0 - l / range;
            shade += (tilt - 0.025).max(0.0) * weight;
            if a.part == b.part {
                ridge += (1.0 - a.normal.dot(b.normal)) * weight * (-tilt).signum();
            }
        }
    }
    (
        (a.curvature * 0.5 + ridge * 0.16).clamp(-1., 1.),
        (1.0 - shade * 0.123).max(0.30),
    )
}

pub struct Frame {
    pub rgb: Vec<u8>,
    pub low: Vec2,
    pub high: Vec2,
    pub anchors: Vec<(usize, Vec2)>,
    pub camera: Camera,
    pub viewport: bool,
}

/// Smooth wall-to-floor radiance across an infinite sweep. It depends
/// only on screen height, with no lens vignette or hard horizon seam.
fn backdrop(view: View, y: f32) -> Vec3 {
    let t = ((y - 0.05) / 0.87).clamp(0., 1.);
    let sweep = t * t * (3. - 2. * t);
    match view {
        View::Hero => Vec3::new(51., 61., 74.).lerp(Vec3::new(118., 129., 141.), sweep),
        View::Normals => Vec3::new(28., 32., 39.).lerp(Vec3::new(47., 54., 63.), sweep),
        _ => Vec3::new(205., 212., 220.).lerp(Vec3::new(223., 228., 233.), sweep),
    }
}

/// Preserve wire width and antialiasing. On the dark (-Y) side of the
/// normal map switch polarity, keeping a local luminance difference
/// rather than drawing full-white lines through deep cavities.
fn topology_wire(color: Vec3, coverage: f32) -> Vec3 {
    let luma = color.dot(Vec3::new(0.2126, 0.7152, 0.0722));
    let ink = if luma < 95.0 {
        Vec3::new(94.0, 102.0, 110.0) + Vec3::splat(luma)
    } else {
        Vec3::new(10., 16., 21.)
    };
    color.lerp(ink, coverage * 0.78)
}

/// Thickness diagnostic: cast parallel rays from visible samples through
/// the same mesh. Use only the first opposing backface, reject grazing and
/// adjacent side walls. The physical ray length is a conservative signal
/// of thin material, not a normal-distance estimate or a watertight proof.
fn thin_samples(model: &Model, cam: &Camera, g: &[Sample], w: usize, h: usize) -> Vec<f32> {
    let mut values = vec![0.0f32; g.len()];
    let threshold = 0.002 / model.scale;
    for (index, part) in model.parts.iter().enumerate() {
        let projected: Vec<_> = part.pos.iter().map(|&p| cam.project(p)).collect();
        for &f in &part.faces {
            let [a, b, c] = f.map(|i| part.pos[i]);
            let exit =
                (b - a).cross(c - a).normalize_or_zero() * if part.mirrored { -1.0 } else { 1.0 };
            if exit.dot(cam.eye) > -0.35 {
                continue;
            }
            let pts = f.map(|i| projected[i]);
            let z = Vec3::from_array(pts.map(|p| p.z));
            triangle(pts, w, h, |i, q, _| {
                let entry = g[i];
                if entry.part != index as u32
                    || entry.normal.dot(cam.eye) < 0.35
                    || entry.normal.dot(exit) > -0.70
                {
                    return;
                }
                let d = entry.z - q.dot(z);
                if d > 1e-7 && d <= threshold {
                    values[i] = values[i].max(1.0 - 0.32 * d / threshold);
                }
            });
        }
    }
    values
}

pub fn frame(
    model: &Model,
    view: View,
    width: usize,
    height: usize,
    studio: &mut Studio,
    viewport: bool,
) -> Frame {
    let shot = if viewport {
        Shot::Viewport
    } else {
        Shot::Sheet
    };
    render(model, view, width, height, studio, shot)
}
pub fn presentation(model: &Model, width: usize, height: usize, studio: &mut Studio) -> Frame {
    render(model, View::Hero, width, height, studio, Shot::Full)
}
pub fn macro_frame(
    model: &Model,
    target: Aabb,
    style: SculptRenderStyle,
    width: usize,
    height: usize,
    studio: &mut Studio,
) -> Frame {
    render(
        model,
        View::Hero,
        width,
        height,
        studio,
        Shot::Detail(target, style),
    )
}
pub(crate) fn fixed_frame(
    model: &Model,
    cam: Camera,
    width: usize,
    height: usize,
    studio: &mut Studio,
    maps: Option<&forge_core::BakedPbr>,
) -> Frame {
    render(
        model,
        View::Hero,
        width,
        height,
        studio,
        Shot::Fixed(cam, maps),
    )
}
enum Shot<'a> {
    Fixed(Camera, Option<&'a forge_core::BakedPbr>),
    Viewport,
    Sheet,
    Full,
    Detail(Aabb, SculptRenderStyle),
}
fn render(
    model: &Model,
    view: View,
    width: usize,
    height: usize,
    studio: &mut Studio,
    shot: Shot<'_>,
) -> Frame {
    // A full studio still has only one panel. Keep 2x2 coverage through
    // 1080p so its polished edges are no rougher than the small preview.
    let pixel_budget = if matches!(shot, Shot::Full) {
        2_100_000
    } else {
        1_450_000
    };
    let ss = if !matches!(shot, Shot::Fixed(..)) && width * height <= pixel_budget {
        2
    } else {
        1
    };
    let (w, h) = (width * ss, height * ss);
    let viewport = matches!(shot, Shot::Viewport);
    let (mut cam, low, high) = match shot {
        Shot::Fixed(camera, _) => (camera, Vec2::ZERO, Vec2::new(w as f32, h as f32)),
        Shot::Detail(target, _) => Camera::macro_camera(target, w as f32, h as f32),
        Shot::Full => Camera::fit_points(
            model.parts.iter().flat_map(|p| p.pos.iter().copied()),
            Vec3::new(-0.26, 0.16, 1.0),
            0.16,
            Vec2::new(w as f32, h as f32),
            0.83,
            0.48,
        ),
        Shot::Sheet if !view.ortho() => Camera::fit_points(
            model.parts.iter().flat_map(|p| p.pos.iter().copied()),
            Vec3::new(0.565, 0.25, 1.0),
            0.195,
            Vec2::new(w as f32, h as f32),
            0.785,
            0.53,
        ),
        _ => Camera::auto_frame_camera(model, view, w as f32, h as f32),
    };
    let style = match shot {
        Shot::Detail(_, s) => s,
        _ => SculptRenderStyle::default(),
    };
    let macro_view = matches!(shot, Shot::Detail(..));
    // Macro geometry can extend beyond all four crop edges. Rasterize a
    // guard band as wide as the largest cavity kernel, but shade only the
    // original ROI. The camera scale and the projected target are unchanged.
    let pad = if macro_view {
        sample_radius(cam.scale, OUTER_CAVITY_RADIUS)
    } else {
        0
    };
    let (roi_w, roi_h) = (w, h);
    let (w, h) = (w + 2 * pad, h + 2 * pad);
    let unpadded_center = cam.center;
    cam.center += Vec2::splat(pad as f32);
    let mut g = vec![CLEAR; w * h];
    let wire = view == View::Normals;
    let maps = if let Shot::Fixed(_, Some(maps)) = shot {
        Some(maps)
    } else {
        None
    };
    let mut texels = maps.map(|_| vec![0usize; w * h]);
    let shadow = if view == View::Hero && !macro_view {
        shadows(model, &cam, w, h)
    } else {
        Vec::new()
    };
    // The shadow catcher lives at ground level. A second pass from the actual
    // key light is needed for internal contacts such as feet on the pedestal.
    let keymap = (matches!(shot, Shot::Sheet | Shot::Full | Shot::Fixed(..)) && !wire)
        .then(|| key::Depth::new(model, w.min(h).clamp(768, 2048)));
    for (index, part) in model.parts.iter().enumerate() {
        let projected: Vec<_> = part.pos.iter().map(|&p| cam.project(p)).collect();
        for &f in &part.faces {
            let pts = f.map(|i| projected[i]);
            let [a, b, c] = f.map(|i| part.pos[i]);
            let face =
                (b - a).cross(c - a).normalize_or_zero() * if part.mirrored { -1.0 } else { 1.0 };
            let [na, nb, nc] = f.map(|i| {
                if wire
                    || (style != SculptRenderStyle::AgxPbr
                        && part.normal[i] == Vec3::ZERO
                        && part.weighted[i].dot(face) > 0.66)
                {
                    part.weighted[i]
                } else {
                    part.normal[i]
                }
            });
            let depths = Vec3::from_array(pts.map(|p| p.z));
            let inv = Vec3::ONE / (Vec3::ONE - cam.perspective * depths);
            let curv = Vec3::from_array(f.map(|i| part.curvature[i]));
            triangle(pts, w, h, |i, wt, edge| {
                let q = wt * inv / wt.dot(inv);
                let z = q.dot(depths);
                if z <= g[i].z {
                    return;
                }
                let pos = a * q.x + b * q.y + c * q.z;
                let smooth = (na * q.x + nb * q.y + nc * q.z).normalize_or_zero();
                let mut normal = if smooth == Vec3::ZERO { face } else { smooth };
                if wire {
                    // Preserve face orientation, including inverted faces, but
                    // allow the angle-weighted one-ring to describe fair surfaces.
                    normal = if normal.dot(face) > 0.0 {
                        face.lerp(normal, 0.72).normalize_or_zero()
                    } else {
                        face
                    };
                } else if style != SculptRenderStyle::CurvatureThicknessHeatmap
                    && normal.dot(cam.eye - pos * cam.perspective) < 0.0
                {
                    normal = -normal;
                }
                if let (Some(out), Some(m)) = (&mut texels, maps) {
                    let uv = &model.scene.parts[index].mesh.uvs;
                    let [u, v, r] = f.map(|j| uv[j]);
                    let st = (u * q.x + v * q.y + r * q.z).clamp(Vec2::ZERO, Vec2::ONE);
                    let x = ((st.x * m.width as f32) as u32).min(m.width - 1);
                    let y = ((st.y * m.height as f32) as u32).min(m.height - 1);
                    out[i] = 4 * (y * m.width + x) as usize;
                }
                g[i] = Sample {
                    pos,
                    z,
                    normal,
                    curvature: curv.dot(q),
                    edge: edge / ss as f32,
                    part: index as u32,
                };
            });
        }
    }
    let thin = if style == SculptRenderStyle::CurvatureThicknessHeatmap {
        thin_samples(model, &cam, &g, w, h)
    } else {
        Vec::new()
    };
    let mut anchors = vec![(Vec2::ZERO, 0usize); model.parts.len()];
    let mut colors = vec![0u32; g.len()];
    let mut packets = Vec::with_capacity(65536);
    let mut indices = Vec::with_capacity(65536);
    for offset in 0..roi_w * roi_h {
        let (sx, sy) = (offset % roi_w, offset / roi_w);
        let i = (sy + pad) * w + sx + pad;
        let sample = &g[i];
        let (x, y) = (sx as f32, sy as f32);
        if sample.part == u32::MAX {
            let shade = shadow.get(i).copied().unwrap_or(0.);
            let mut rgb = backdrop(view, y / roi_h as f32);
            if view == View::Hero && keymap.is_some() {
                // An unlit charcoal sweep separates the edges of polished
                // metal from the floor, without changing its reflected light.
                rgb = rgb * 0.78 - Vec3::new(14., 14., 14.);
            }
            let rgb = rgb * (1.0 - shade);
            colors[i] = pack(rgb);
        } else if wire {
            let n = sample.normal;
            // Face direction remains unflipped to expose inverted winding.
            let (curvature, ao) = cavity(&g, i, w, h, cam.scale);
            let color = (Vec3::splat(123.0) + 111.0 * n) * ao * (1.0 + 0.37 * curvature);
            let edge = (1.0 - sample.edge * 1.65).clamp(0.0, 1.0);
            colors[i] = pack(topology_wire(color, edge));
        } else {
            let part = sample.part as usize;
            let (sum, count) = &mut anchors[part];
            *sum += Vec2::new(x, y);
            *count += 1;
            let eye = (cam.eye - sample.pos * cam.perspective).normalize();
            let (curvature, ao) = cavity(&g, i, w, h, cam.scale);
            let mut packet = studio::surface(
                model.parts[part].material,
                sample.pos,
                sample.normal,
                eye,
                curvature,
                ao,
            );
            if let (Some(tex), Some(m)) = (&texels, maps) {
                let off = tex[i];
                let c = crate::paint::linear(&m.base_color[off..]);
                for k in 0..3 {
                    packet[3][k] *= c[k];
                }
                if let Some(mr) = m.metallic_roughness.get(off..off + 4) {
                    packet[0][3] *= mr[1] as f32 / 255.;
                    packet[1][3] *= mr[2] as f32 / 255.;
                }
                if let Some(&a) = m.ao.get(off) {
                    packet[5][0] *= a as f32 / 255.;
                }
            }
            if let Some(map) = &keymap {
                let shadow = map.shadow(sample.pos, sample.normal);
                packet[5][3] = shadow;
                packet[5][0] *= 1.0 - 0.15 * shadow;
            }
            if style != SculptRenderStyle::AgxPbr {
                // MatCap and diagnostic lobes live in camera space.
                packet[1][0] = sample.normal.dot(cam.right);
                packet[1][1] = sample.normal.dot(cam.up);
                packet[1][2] = sample.normal.dot(cam.eye);
                packet[5][2] = if style == SculptRenderStyle::MatcapTerracottaClay {
                    1.0
                } else {
                    2.0
                };
                packet[5][3] = thin.get(i).copied().unwrap_or_default();
            }
            packets.push(packet);
            indices.push(i);
        }
        if packets.len() == 65536 || offset + 1 == roi_w * roi_h {
            let result = studio.shade(&packets);
            for (idx, rgb) in indices.drain(..).zip(result) {
                colors[idx] = rgb;
            }
            packets.clear();
        }
    }
    // Snap centroid targets to real visible pixels, including rings and forks.
    let mut best = vec![(0usize, f32::INFINITY); model.parts.len()];
    if viewport && view == View::Hero {
        for (i, s) in g.iter().enumerate().filter(|(_, s)| s.part != u32::MAX) {
            let part = s.part as usize;
            let (sum, count) = anchors[part];
            let d = Vec2::new((i % w) as f32, (i / w) as f32).distance_squared(sum / count as f32);
            if d < best[part].1 {
                best[part] = (i, d);
            }
        }
    }
    let anchors = best
        .into_iter()
        .enumerate()
        .filter(|(_, (_, d))| d.is_finite())
        .map(|(id, (i, _))| (id, Vec2::new((i % w) as f32, (i / w) as f32) / ss as f32))
        .collect();
    let mut rgb = Vec::with_capacity(width * height * 3);
    for y in 0..height {
        for x in 0..width {
            let i = (y * ss + pad) * w + x * ss + pad;
            let mut pixel = colors[i].to_le_bytes();
            if ss == 2 {
                for (j, channel) in pixel[..3].iter_mut().enumerate() {
                    let sum: u16 = [i, i + 1, i + w, i + w + 1]
                        .iter()
                        .map(|&p| colors[p].to_le_bytes()[j] as u16)
                        .sum();
                    *channel = ((sum + 2) / 4) as u8;
                }
            }
            rgb.extend_from_slice(&pixel[..3]);
        }
    }
    Frame {
        viewport,
        rgb,
        low: low / ss as f32,
        high: high / ss as f32,
        anchors,
        camera: Camera {
            scale: cam.scale / ss as f32,
            center: unpadded_center / ss as f32,
            ..cam
        },
    }
}

fn pack(v: Vec3) -> u32 {
    u32::from_le_bytes([v.x as u8, v.y as u8, v.z as u8, 255])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::fixture;
    use forge_core::{Part, Quat, Transform};
    #[test]
    fn fit_transformed_world_bounds_and_floor_from_5cm_to_50m() {
        for scale in [0.05, 0.6, 1.0, 50.0] {
            let mut scene = fixture();
            let ratio = scale / scene.bounds().unwrap().unwrap().size().max_element();
            for part in &mut scene.parts {
                part.parent = Some("root".into());
            }
            scene.parts.push(Part {
                id: "root".into(),
                transform: Transform {
                    translation: Vec3::new(1.25, -3.0, 1.4),
                    rotation: Quat::from_rotation_y(0.53),
                    scale: Vec3::splat(ratio),
                    rotation_deg: None,
                },
                ..Default::default()
            });
            let model = Model::new(&scene).unwrap();
            assert!((model.size.max_element() - scale).abs() < scale * 0.01);
            let min_z = model
                .parts
                .iter()
                .flat_map(|p| p.pos.iter())
                .map(|p| studio_basis(*p).z)
                .fold(f32::INFINITY, f32::min);
            assert!((model.min_z - min_z).abs() < 1e-6);
            for (w, h) in [(1280., 800.), (350., 470.), (900., 460.)] {
                for view in [View::Hero, View::Front, View::Side, View::Normals] {
                    let (cam, lo, hi) = Camera::auto_frame_camera(&model, view, w, h);
                    let size = Vec2::new(w, h);
                    let margins = (lo / size).min(Vec2::ONE - hi / size);
                    assert!(margins.min_element() >= 0.14999);
                    assert!((margins.min_element() - 0.15).abs() < 1e-5);
                    for p in model.parts.iter().flat_map(|p| p.pos.iter()) {
                        let uv = cam.project(*p).truncate() / size;
                        assert!(uv.min_element() >= 0.14999 && uv.max_element() <= 0.85001);
                    }
                }
            }
        }
    }

    #[test]
    fn shadow_catcher_has_a_soft_penumbra_and_contact_core() {
        let scene = fixture();
        let model = Model::new(&scene).unwrap();
        let (cam, _, _) = Camera::auto_frame_camera(&model, View::Hero, 320., 240.);
        let mask = shadows(&model, &cam, 320, 240);
        let base = cam.project(Vec3::new(0.0, model.min_z, 0.0));
        assert!(mask[base.y as usize * 320 + base.x as usize] > 0.64);
        assert!(mask.iter().any(|&v| v > 0.04 && v < 0.2));
        assert_eq!(mask[0], 0.);
    }

    #[test]
    fn minus_y_wires_gain_luminance_without_thickening() {
        let luma = |c: Vec3| c.dot(Vec3::new(0.2126, 0.7152, 0.0722));
        for ao in [1., 0.55, 0.3] {
            let dark = Vec3::new(123., 12., 123.) * ao;
            assert_eq!(topology_wire(dark, 0.), dark);
            let delta = luma(topology_wire(dark, 1.)) - luma(dark);
            assert!((76.0..81.0).contains(&delta));
            assert!((luma(topology_wire(dark, 0.5)) - luma(dark) - 0.5 * delta).abs() < 0.001);
        }
        let bright = Vec3::new(123., 234., 123.);
        assert_eq!(
            topology_wire(bright, 1.),
            bright.lerp(Vec3::new(10., 16., 21.), 0.78)
        );
    }

    #[test]
    fn macro_fits_locked_target_and_20_percent_margin() {
        for center in [
            Vec3::ZERO,
            Vec3::new(0.12, -0.3, 0.21),
            Vec3::new(-0.2, 0., -0.1),
        ] {
            for radius in [0.042, 0.24] {
                let half = Vec3::new(1., 0.4, 0.67) * radius;
                let target = Aabb {
                    min: center - half,
                    max: center + half,
                };
                let span = Vec2::new(546., 780.);
                let (cam, lo, hi) = Camera::macro_camera(target, span.x, span.y);
                assert!(cam.eye.z > 0.90 && cam.eye.y.abs() < 0.20);
                let higher = Aabb {
                    min: target.min + Vec3::Y * 0.43,
                    max: target.max + Vec3::Y * 0.43,
                };
                let (moved, _, _) = Camera::macro_camera(higher, span.x, span.y);
                assert_eq!(moved.eye, cam.eye);
                assert!((moved.scale / cam.scale - 1.).abs() < 1e-5);
                assert!(((lo / span).min_element() - 0.20).abs() < 1e-5);
                assert!((hi + lo - span).length() < 1e-3);
                assert!((cam.project(center).truncate() - span * 0.5).length() < 1e-3);
                for p in target.corners() {
                    let q = cam.project(p).truncate() / span;
                    assert!(q.min_element() > 0.1999 && q.max_element() < 0.8001);
                }
            }
        }
    }
    #[test]
    fn thickness_warns_for_a_real_wall_not_a_second_part() {
        use forge_core::{Mesh, Scene};
        for (thick, separate, expected) in [
            (0.001, false, true),
            (0.005, false, false),
            (0.001, true, false),
        ] {
            let front = vec![
                Vec3::new(-0.05, -0.05, 0.),
                Vec3::new(0.05, -0.05, 0.),
                Vec3::new(0.05, 0.05, 0.),
                Vec3::new(-0.05, 0.05, 0.),
            ];
            let back: Vec<_> = front.iter().map(|&p| p - Vec3::Z * thick).collect();
            let mut mesh = Mesh {
                positions: front,
                faces: vec![vec![0, 1, 2, 3]],
                ..Default::default()
            };
            let mut parts = Vec::new();
            if separate {
                parts.push(Part {
                    id: "back".into(),
                    mesh: Mesh {
                        positions: back,
                        faces: vec![vec![3, 2, 1, 0]],
                        ..Default::default()
                    },
                    ..Default::default()
                });
            } else {
                mesh.positions.extend(back);
                mesh.faces.extend([
                    vec![7, 6, 5, 4],
                    vec![0, 4, 5, 1],
                    vec![1, 5, 6, 2],
                    vec![2, 6, 7, 3],
                    vec![3, 7, 4, 0],
                ]);
            }
            parts.insert(
                0,
                Part {
                    id: "panel".into(),
                    mesh,
                    ..Default::default()
                },
            );
            let scene = Scene {
                name: "thickness".into(),
                parts,
                ..Default::default()
            };
            let model = Model::new(&scene).unwrap();
            let (cam, _, _) = Camera::macro_camera(model.bounds, 32., 32.);
            let mut g = vec![CLEAR; 32 * 32];
            let i = 16 * 32 + 16;
            let entry_z = model.bounds.max.z / cam.eye.z;
            g[i] = Sample {
                normal: Vec3::Z,
                part: 0,
                z: entry_z,
                ..CLEAR
            };
            let thin = thin_samples(&model, &cam, &g, 32, 32);
            assert_eq!(thin[i] > 0., expected);
        }
    }
    #[test]
    fn macro_cavity_matches_larger_raster_at_crop_edges() {
        let scene = crate::tests::relief(true);
        let model = Model::new(&scene).unwrap();
        let mut studio = Studio::new();
        let crop = |half: f32| Aabb {
            min: Vec3::splat(-half),
            max: Vec3::splat(half),
        };
        for style in [
            SculptRenderStyle::MatcapTerracottaClay,
            SculptRenderStyle::CurvatureThicknessHeatmap,
        ] {
            // Same pixel scale, but the outer render has 32 extra pixels on
            // every side, so its central square is an independent reference.
            let small = macro_frame(&model, crop(0.125), style, 128, 128, &mut studio);
            let big = macro_frame(&model, crop(0.1875), style, 192, 192, &mut studio);
            let mut error = 0usize;
            let mut count = 0;
            for y in 0..128 {
                for x in 0..128 {
                    if (10..118).contains(&x) && (10..118).contains(&y) {
                        continue;
                    }
                    let a = (y * 128 + x) * 3;
                    let b = ((y + 32) * 192 + x + 32) * 3;
                    for c in 0..3 {
                        error += small.rgb[a + c].abs_diff(big.rgb[b + c]) as usize;
                        count += 1;
                    }
                }
            }
            assert!(
                error * 5 < count,
                "{style:?}: crop edge error {error} on {count} channels"
            );
        }
    }
}
