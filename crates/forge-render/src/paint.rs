//! Layered, world-projected painting. The UV prepass caches positions and normals
//! by 3D cell. All UV copies inside a dab see the same sampled stroke segment.
use crate::{mesh::Model, raster};
use forge_core::{
    Aabb, BakedPbr, ForgeError, GpuAdapterInfo, PaintBrushMode, PaintLayer3D, PaintLayerBlend,
    PaintStroke3D, Result, Scene, Vec2, Vec3, Vec4,
};
use std::time::Instant;
mod demo;
pub use demo::{checkpoint_paint, stage6_demo_strokes};
mod reference;
mod stencil;
pub use stencil::{soft_light, LayerFx, Stencil};

pub struct PaintReport {
    pub adapter: GpuAdapterInfo,
    /// Each entry includes candidate selection, dispatch, blocking readback and
    /// layer writes. Atlas construction, pipeline and final dilation are in total_ms.
    pub stroke_ms: Vec<f64>,
    pub touched: Vec<usize>,
    pub total_ms: f64,
    /// Unassociated sRGB RGBA8 per input layer, linear alpha; includes gutter.
    pub layer_pixels: Vec<Vec<u8>>,
}
pub(crate) fn cpu_info() -> GpuAdapterInfo {
    GpuAdapterInfo {
        name: "Rust deterministic reference".into(),
        backend: "CPU".into(),
        device_type: "Cpu".into(),
        ..Default::default()
    }
}
#[derive(Clone, Copy)]
struct Sample {
    pos: Vec3,
    normal: Vec3,
    index: usize,
    curve: f32,
    ao: f32,
}
struct Cell {
    bounds: Aabb,
    points: Vec<Sample>,
}
struct Surface {
    cells: Vec<Cell>,
    occupied: Vec<bool>,
}
fn surface(scene: &Scene, maps: &BakedPbr) -> Result<Surface> {
    let model = Model::new(scene)?;
    let (w, h) = (maps.width as usize, maps.height as usize);
    let mut occupied = vec![false; w * h];
    let mut bins = vec![Vec::new(); 32 * 32 * 32];
    let mut budget = w * h * 100;
    for part in &model.parts {
        let uv = &scene.part(part.id).unwrap().mesh.uvs;
        if uv.len() != part.pos.len()
            || uv
                .iter()
                .any(|v| !v.is_finite() || v.min_element() < -1e-5 || v.max_element() > 1.00001)
        {
            return Err(ForgeError(
                "paint requires a non-overlapping single-tile UV atlas".into(),
            ));
        }
        for &face in &part.faces {
            let t = face.map(|i| (uv[i] * Vec2::new(w as f32, h as f32)).extend(0.));
            let b = Aabb::from_points(t).unwrap().size();
            budget = budget
                .checked_sub((b.x.ceil() as usize + 1) * (b.y.ceil() as usize + 1))
                .ok_or_else(|| ForgeError("paint UV raster budget exceeded".into()))?;
            let [a, b, c] = face.map(|i| part.pos[i]);
            let normal = face.map(|i| {
                if part.normal[i].length_squared() > 0.25 {
                    part.normal[i]
                } else {
                    part.weighted[i]
                }
            });
            let curv = Vec3::from_array(face.map(|i| part.curvature[i]));
            raster::triangle(t, w, h, |index, q, _| {
                if occupied[index] {
                    return;
                }
                occupied[index] = true;
                let p = a * q.x + b * q.y + c * q.z;
                let n = (normal[0] * q.x + normal[1] * q.y + normal[2] * q.z).normalize_or_zero();
                let [x, y, z] = ((p + Vec3::splat(0.5)) * 32.)
                    .clamp(Vec3::ZERO, Vec3::splat(31.))
                    .as_uvec3()
                    .to_array();
                let curve = maps
                    .curvature
                    .get(index * 4)
                    .map_or(curv.dot(q) * 6., |v| *v as f32 / 127.5 - 1.);
                let ao = maps.ao.get(index * 4).map_or(1., |v| *v as f32 / 255.);
                bins[(x + 32 * y + 1024 * z) as usize].push(Sample {
                    pos: p * model.scale + model.origin,
                    normal: n,
                    index,
                    curve: curve.clamp(-1., 1.),
                    ao,
                });
            });
        }
    }
    let cells = bins
        .into_iter()
        .filter_map(|points| {
            Some(Cell {
                bounds: Aabb::from_points(points.iter().map(|s| s.pos))?,
                points,
            })
        })
        .collect::<Vec<_>>();
    if cells.is_empty() {
        return Err(ForgeError("no covered UV texels".into()));
    }
    Ok(Surface { cells, occupied })
}
pub(crate) fn linear(p: &[u8]) -> Vec4 {
    let f = |v: u8| {
        let x = v as f32 / 255.;
        if x <= 0.04045 {
            x / 12.92
        } else {
            ((x + 0.055) / 1.055).powf(2.4)
        }
    };
    Vec4::new(f(p[0]), f(p[1]), f(p[2]), p[3] as f32 / 255.)
}
pub(crate) fn encode(c: Vec4) -> [u8; 4] {
    let f = |x: f32| {
        (255.
            * if x <= 0.0031308 {
                x * 12.92
            } else {
                1.055 * x.powf(1. / 2.4) - 0.055
            })
        .round() as u8
    };
    [f(c.x), f(c.y), f(c.z), (c.w * 255.).round() as u8]
}
fn flatten(
    index: usize,
    base: &[u8],
    layers: &[PaintLayer3D],
    pixels: &[Vec<u8>],
    effects: &[LayerFx],
) -> Vec4 {
    let p = index * 4;
    let src = linear(&base[p..]);
    let mut c = src.truncate();
    let mut a = src.w;
    for (li, (layer, image)) in layers.iter().zip(pixels).enumerate() {
        if !layer.visible || image[p + 3] == 0 {
            continue;
        }
        let v = linear(&image[p..]);
        let ink = v.truncate();
        let blended = if effects.get(li).is_some_and(|e| e.soft_light) {
            soft_light(c, ink)
        } else {
            match layer.blend {
                PaintLayerBlend::Normal => ink,
                PaintLayerBlend::Multiply => c * ink,
                PaintLayerBlend::Screen => Vec3::ONE - (Vec3::ONE - c) * (Vec3::ONE - ink),
                PaintLayerBlend::Overlay => Vec3::select(
                    c.cmplt(Vec3::splat(0.5)),
                    2. * c * ink,
                    Vec3::ONE - 2. * (Vec3::ONE - c) * (Vec3::ONE - ink),
                ),
                PaintLayerBlend::Add => (c + ink).min(Vec3::ONE),
            }
        };
        let w = v.w * layer.opacity;
        let alpha = w + a * (1. - w);
        if alpha > 0. {
            c = (w * ((1. - a) * ink + a * blended) + (1. - w) * a * c) / alpha;
            a = alpha;
        }
    }
    c.extend(a)
}
fn header(stroke: &PaintStroke3D) -> Vec<[f32; 4]> {
    let b = stroke.brush;
    let (kind, y, z, end) = match b.mode {
        PaintBrushMode::Bristle { density } => (0., density, 0., b.color),
        PaintBrushMode::Smudge { pickup } => (1., pickup, 0., b.color),
        PaintBrushMode::Soften { strength } => (2., strength, 0., b.color),
        PaintBrushMode::CavityWear { cavity, curvature } => (3., cavity, curvature, b.color),
        PaintBrushMode::ColorRamp { end_color } => (4., 0., 0., end_color),
    };
    let mut h = vec![
        [b.radius_m, b.opacity, b.hardness, b.variation],
        b.color,
        end,
        [kind, y, z, stroke.samples.len() as f32],
        [
            (b.seed ^ (b.seed >> 32)) as u32 as f32 % 16777216.,
            0.,
            0.,
            0.,
        ],
    ];
    for s in &stroke.samples {
        h.push(s.position_m.extend(s.pressure).to_array());
        h.push(
            s.normal
                .unwrap_or_default()
                .normalize_or_zero()
                .extend(0.)
                .to_array(),
        );
    }
    h
}
struct Engine {
    #[cfg(feature = "gpu")]
    pipeline: Option<(wgpu::ComputePipeline, crate::gpu::Kernel)>,
    strict: bool,
    dispatched: bool,
}
impl Engine {
    fn new(strict: bool) -> Result<Self> {
        #[cfg(feature = "gpu")]
        let pipeline = {
            let k = if strict {
                crate::gpu::Kernel::hardware(Some((0x10de, "RTX 4060")))
            } else {
                crate::gpu::Kernel::new()
            };
            k.and_then(|k| {
                let d = &k.device;
                d.push_error_scope(wgpu::ErrorFilter::Validation);
                let m = d.create_shader_module(wgpu::include_wgsl!("paint/project.wgsl"));
                let p = d.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                    label: Some("brush / project to atlas"),
                    layout: None,
                    module: &m,
                    entry_point: "main",
                });
                if let Some(e) = pollster::block_on(d.pop_error_scope()) {
                    eprintln!("paint pipeline: {e}");
                    None
                } else {
                    Some((p, k))
                }
            })
        };
        let engine = Self {
            #[cfg(feature = "gpu")]
            pipeline,
            strict,
            dispatched: false,
        };
        if strict && engine.adapter().backend == "CPU" {
            return Err(ForgeError(
                "native discrete NVIDIA RTX 4060 Vulkan/DX12 painting required".into(),
            ));
        }
        Ok(engine)
    }
    fn adapter(&self) -> GpuAdapterInfo {
        #[cfg(feature = "gpu")]
        if let Some((_, k)) = &self.pipeline {
            return k.info.clone();
        }
        cpu_info()
    }
    fn shade(&mut self, packet: &[[f32; 4]], count: usize) -> Result<Vec<u32>> {
        #[cfg(feature = "gpu")]
        if let Some((p, k)) = &self.pipeline {
            if let Some(pixels) = k.dispatch(p, bytemuck::cast_slice(packet), count) {
                self.dispatched = true;
                return Ok(pixels);
            }
            self.pipeline = None;
        }
        if self.strict {
            return Err(ForgeError("paint dispatch/readback failed".into()));
        }
        self.dispatched = true;
        Ok((0..count).map(|i| reference::shade(packet, i)).collect())
    }
}
/// Project a batch in a shared scene-space (metres) onto the existing glTF UV
/// atlas. Caller supplies one layer stack; its RGBA images are returned as well
/// as the flattened base map. Normal, AO and material maps remain untouched.
pub fn paint_stroke_3d(
    scene: &Scene,
    maps: &mut BakedPbr,
    layers: &[PaintLayer3D],
    strokes: &[PaintStroke3D],
    strict_rtx: bool,
) -> Result<PaintReport> {
    paint_studio(scene, maps, layers, strokes, &[], strict_rtx)
}
/// Per-layer stencil sampled at world-space positions. Applied to alpha before
/// compositing, including in the GPU path, so filtered donors see the same masks.
pub fn paint_studio(
    scene: &Scene,
    maps: &mut BakedPbr,
    layers: &[PaintLayer3D],
    strokes: &[PaintStroke3D],
    effects: &[LayerFx],
    strict_rtx: bool,
) -> Result<PaintReport> {
    if !effects.is_empty() && effects.len() != layers.len() {
        return Err(ForgeError("one effect per layer required".into()));
    }
    for fx in effects {
        fx.validate()?
    }
    let start = Instant::now();
    let (w, h) = (maps.width as usize, maps.height as usize);
    if !(1..=4096).contains(&w)
        || !(1..=4096).contains(&h)
        || maps.base_color.len() != w * h * 4
        || layers.is_empty()
        || layers.len() > 64
        || w * h * layers.len() > 64 * 1024 * 1024
        || strokes.is_empty()
        || strokes.len() > 4096
    {
        return Err(ForgeError(
            "invalid RGBA8 atlas, empty or oversized paint job".into(),
        ));
    }
    for (i, l) in layers.iter().enumerate() {
        l.validate()?;
        if layers[..i].iter().any(|o| o.id == l.id) {
            return Err(ForgeError("duplicate paint layer".into()));
        }
    }
    for s in strokes {
        s.validate()?;
        if s.samples.len() > 4096 || !layers.iter().any(|l| l.id == s.layer) {
            return Err(ForgeError(
                "unknown paint layer or too many stroke knots".into(),
            ));
        }
    }
    let mut engine = Engine::new(strict_rtx)?;
    let surface = surface(scene, maps)?;
    let mut pixels = vec![vec![0; w * h * 4]; layers.len()];
    let mut touched = Vec::new();
    let mut elapsed = Vec::new();
    let mut dirty = vec![false; w * h];
    for stroke in strokes {
        let t = Instant::now();
        let li = layers.iter().position(|l| l.id == stroke.layer).unwrap();
        let b = stroke.brush;
        let r = Vec3::splat(b.radius_m);
        let mut box3 = Aabb::from_points(stroke.samples.iter().map(|s| s.position_m)).unwrap();
        box3.min -= r;
        box3.max += r;
        let mut packet = header(stroke);
        let head = packet.len();
        let filter = matches!(
            b.mode,
            PaintBrushMode::Smudge { .. } | PaintBrushMode::Soften { .. }
        );
        let mut ids = vec![];
        let mut pending = vec![];
        let sample = |i| flatten(i, &maps.base_color, layers, &pixels, effects);
        let flush = |engine: &mut Engine,
                     packet: &mut Vec<[f32; 4]>,
                     ids: &mut Vec<usize>,
                     pending: &mut Vec<(usize, u32)>|
         -> Result<()> {
            if !ids.is_empty() {
                let result = engine.shade(packet, ids.len())?;
                pending.extend(ids.drain(..).zip(result).filter(|&(_, v)| v >> 24 != 0));
                packet.truncate(head);
            }
            Ok(())
        };
        let donors = if filter {
            Some(reference::Donors::new(&surface, box3, b.radius_m, &sample))
        } else {
            None
        };
        for cell in &surface.cells {
            if cell.bounds.max.cmplt(box3.min).any() || cell.bounds.min.cmpgt(box3.max).any() {
                continue;
            }
            for s in &cell.points {
                if s.pos.cmplt(box3.min).any() || s.pos.cmpgt(box3.max).any() {
                    continue;
                }
                let old = linear(&pixels[li][s.index * 4..]);
                let (src, donor) = if let Some(grid) = &donors {
                    let src = sample(s.index);
                    (src, grid.pick(s, stroke, src))
                } else {
                    (Vec4::ZERO, Vec4::ZERO)
                };
                let stencil = effects.get(li).map_or(1., |fx| fx.sample(s.pos));
                if stencil <= 0. {
                    continue;
                }
                packet.extend([
                    s.pos.extend(s.curve).to_array(),
                    s.normal.extend(s.ao).to_array(),
                    old.to_array(),
                    src.truncate().extend(stencil).to_array(),
                    donor.to_array(),
                ]);
                ids.push(s.index);
                if ids.len() == 131072 {
                    flush(&mut engine, &mut packet, &mut ids, &mut pending)?;
                }
            }
        }
        flush(&mut engine, &mut packet, &mut ids, &mut pending)?;
        touched.push(pending.len());
        for (i, p) in pending {
            dirty[i] = true;
            pixels[li][i * 4..i * 4 + 4].copy_from_slice(&p.to_le_bytes())
        }
        elapsed.push(t.elapsed().as_secs_f64() * 1000.);
    }
    if strict_rtx && (!engine.dispatched || touched.contains(&0)) {
        return Err(ForgeError("strict projected stroke missed the mesh".into()));
    }
    // Expand each chart into its own nearest two-pixel gutter. Never overwrite
    // covered texels (including other shells); bilinear filtering stays opaque.
    let mut occupied = surface.occupied;
    for _ in 0..2 {
        let mut next = vec![];
        for i in 0..w * h {
            if occupied[i] {
                continue;
            }
            let x = i % w;
            let y = i / w;
            for (dx, dy) in [
                (0, -1),
                (-1, 0),
                (1, 0),
                (0, 1),
                (-1, -1),
                (-1, 1),
                (1, -1),
                (1, 1),
            ] {
                let (a, b) = (x.wrapping_add_signed(dx), y.wrapping_add_signed(dy));
                if a < w && b < h && occupied[b * w + a] {
                    next.push((i, b * w + a));
                    break;
                }
            }
        }
        for (i, j) in next {
            occupied[i] = true;
            if dirty[j] {
                dirty[i] = true;
                for p in &mut pixels {
                    p.copy_within(j * 4..j * 4 + 4, i * 4)
                }
            }
        }
    }
    for (i, &d) in dirty.iter().enumerate() {
        if d {
            let c = encode(flatten(i, &maps.base_color, layers, &pixels, effects));
            maps.base_color[i * 4..i * 4 + 4].copy_from_slice(&c);
        }
    }
    Ok(PaintReport {
        adapter: engine.adapter(),
        stroke_ms: elapsed,
        touched,
        total_ms: start.elapsed().as_secs_f64() * 1000.,
        layer_pixels: pixels,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_core::{Mesh, PaintBrush3D, PaintSample3D, Part};
    #[test]
    fn projected_shader_is_valid() {
        let src = include_str!("paint/project.wgsl");
        let m = naga::front::wgsl::parse_str(src)
            .unwrap_or_else(|e| panic!("{}", e.emit_to_string(src)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        )
        .validate(&m)
        .unwrap();
    }
    fn surface_fixture() -> (Scene, BakedPbr, PaintStroke3D) {
        let mut mesh = Mesh::default();
        for (x, u) in [(-1., 0.), (0., 0.625)] {
            let i = mesh.positions.len() as u32;
            for (dx, dy) in [(0., 0.), (1., 0.), (1., 1.), (0., 1.)] {
                mesh.positions.push(Vec3::new(x + dx, dy, 0.));
                mesh.normals.push(Vec3::Z);
                mesh.uvs.push(Vec2::new(u + dx * 0.375, dy));
            }
            mesh.faces.push(vec![i, i + 1, i + 2, i + 3]);
        }
        let scene = Scene {
            name: "split UV".into(),
            parts: vec![Part {
                mesh,
                id: "seam".into(),
                ..Default::default()
            }],
            ..Default::default()
        };
        let p = BakedPbr {
            width: 64,
            height: 24,
            base_color: [0, 0, 0, 255].repeat(64 * 24),
            ..Default::default()
        };
        let color = [1., 0., 0., 1.];
        let stroke = PaintStroke3D {
            layer: "base".into(),
            brush: PaintBrush3D {
                radius_m: 0.22,
                color,
                mode: PaintBrushMode::ColorRamp { end_color: color },
                hardness: 1.,
                opacity: 1.,
                variation: 0.,
                ..Default::default()
            },
            samples: [-0.3, 0.3]
                .map(|x| PaintSample3D {
                    position_m: Vec3::new(x, 0.5, 0.),
                    normal: Some(Vec3::Z),
                    pressure: 1.,
                })
                .to_vec(),
        };
        (scene, p, stroke)
    }
    #[test]
    fn stroke_crosses_split_uv_with_gutter_and_ignores_backface() -> Result<()> {
        let (s, mut p, stroke) = surface_fixture();
        let mut back = stroke.clone();
        for sample in &mut back.samples {
            sample.normal = Some(-Vec3::Z)
        }
        let result = paint_stroke_3d(
            &s,
            &mut p,
            &[PaintLayer3D::default()],
            &[stroke, back],
            false,
        )?;
        println!(
            "{} / {}: {:?}",
            result.adapter.name, result.adapter.backend, result.touched
        );
        assert!(result.touched[0] > 100);
        assert_eq!(result.touched[1], 0);
        let at = |x: usize| p.base_color[4 * (12 * 64 + x)];
        for x in [22, 23, 24, 25, 38, 39, 40, 41] {
            assert_eq!(at(x), 255)
        }
        for x in [0, 28, 32, 34, 63] {
            assert_eq!(at(x), 0)
        }
        Ok(())
    }
    #[test]
    fn filter_pull_and_softening_are_reproducible() -> Result<()> {
        let (s, mut a, stroke) = surface_fixture();
        let mut b = a.clone();
        let mut blur = stroke.clone();
        blur.brush.radius_m = 0.55;
        blur.brush.mode = PaintBrushMode::Soften { strength: 0.9 };
        let mut smear = blur.clone();
        smear.brush.mode = PaintBrushMode::Smudge { pickup: 0.95 };
        let job = [stroke, blur, smear];
        for p in [&mut a, &mut b] {
            let r = paint_stroke_3d(&s, p, &[PaintLayer3D::default()], &job, false)?;
            assert!(r.touched[1] > r.touched[0]);
            assert!(p
                .base_color
                .as_chunks::<4>()
                .0
                .iter()
                .any(|c| c[0] > 10 && c[0] < 245));
        }
        assert_eq!(a, b);
        Ok(())
    }
    #[test]
    fn hidden_layer_preserves_artwork_not_composite() -> Result<()> {
        let (s, mut p, stroke) = surface_fixture();
        let base = p.clone();
        let layer = PaintLayer3D {
            visible: false,
            ..Default::default()
        };
        let r = paint_stroke_3d(&s, &mut p, &[layer], &[stroke], false)?;
        assert_eq!(p, base);
        assert!(r.layer_pixels[0].iter().any(|&v| v != 0));
        Ok(())
    }
}
