//! Typed graph to deferred surface shader. Neither node names nor HDR keys
//! are interpolated into source. Reachability is a bounded reverse pass.
use crate::{
    paint::cpu_info,
    studio::{self, Packet},
};
use forge_core::*;
use std::fmt::Write;
mod batch;
pub(crate) use batch::SceneGraphs;
pub struct Hdri {
    pub key: String,
    pub linear_rgb: Vec<Vec3>,
}
impl Hdri {
    /// Retain HDR values >1; prefilter external assets to 128x64 lat-long.
    pub fn studio() -> Self {
        let mut map = vec![];
        for i in 0..8192 {
            let u = (i % 128) as f32 / 128.;
            let v = (i / 128) as f32 / 64.;
            let strip = if (0.1..0.19).contains(&u) && (0.13..0.43).contains(&v) {
                8.
            } else {
                0.
            };
            let dome = if (0.68..0.84).contains(&u) && (0.25..0.55).contains(&v) {
                2.4
            } else {
                0.
            };
            map.push(
                Vec3::new(0.54, 0.77, 1.) * (0.08 + (1. - v).powi(3) + dome) + Vec3::splat(strip),
            );
        }
        Self {
            key: "studio7".into(),
            linear_rgb: map,
        }
    }
    pub(crate) fn sample(&self, d: Vec3) -> Vec3 {
        let u = (0.5 + d.z.atan2(d.x) / std::f32::consts::TAU).fract();
        let v = d.y.clamp(-1., 1.).acos() / std::f32::consts::PI;
        self.linear_rgb[((u * 128.) as usize).min(127) + 128 * ((v * 64.) as usize).min(63)]
    }
}
fn vec(v: [f32; 3]) -> String {
    format!("vec3f({:?},{:?},{:?})", v[0], v[1], v[2])
}
fn scalar(s: ScalarSocket) -> String {
    match s {
        ScalarSocket::Constant(x) => format!("{x:?}"),
        ScalarSocket::Node(i) => format!("out{}", i.0),
    }
}
fn color(c: ColorSocket) -> String {
    match c {
        ColorSocket::Constant(v) => vec(v),
        ColorSocket::Node(i) => format!("out{}", i.0),
    }
}
fn mask(g: &ShaderNodeGraph) -> [bool; 256] {
    let mut used = [false; 256];
    used[g.surface.0 as usize] = true;
    if let ColorSocket::Node(id) = g.world.camera_backdrop {
        used[id.0 as usize] = true
    }
    for (i, n) in g.nodes.iter().enumerate().rev() {
        if !used[i] {
            continue;
        }
        let mut mark = |s| {
            if let ScalarSocket::Node(x) = s {
                used[x.0 as usize] = true
            }
        };
        match n {
            ShaderNode::PrincipledBSDF {
                base_color,
                roughness,
                metallic,
                subsurface,
                transmission,
            } => {
                for s in [
                    *roughness,
                    *metallic,
                    subsurface.weight,
                    transmission.weight,
                ] {
                    mark(s)
                }
                if let ColorSocket::Node(id) = base_color {
                    used[id.0 as usize] = true
                }
            }
            ShaderNode::ColorRamp { factor, .. } => mark(*factor),
            _ => {}
        }
    }
    used
}
fn seed_offset(seed: u32) -> [f32; 3] {
    [
        (seed & 1023) as f32,
        ((seed >> 10) & 1023) as f32,
        (seed >> 20) as f32,
    ]
}
fn expressions(g: &ShaderNodeGraph) -> Result<String> {
    use ShaderNode::*;
    g.validate()?;
    let active = mask(g);
    let mut src = String::new();
    for (i, n) in g.nodes.iter().enumerate() {
        if !active[i] {
            continue;
        }
        let e = match n {
            Noise {
                scale,
                octaves,
                seed,
            } => format!(
                "fbm(xyz*{scale:?}+{},{}u)",
                vec(seed_offset(*seed)),
                octaves
            ),
            Voronoi {
                scale,
                jitter,
                seed,
            } => format!("cell(xyz*{scale:?}+{},{jitter:?})", vec(seed_offset(*seed))),
            Brick {
                size_m,
                mortar_m,
                seed,
            } => format!(
                "brick(xyz,raw.normal.xyz,vec2f({:?},{:?}),{mortar_m:?},{seed}u)",
                size_m[0], size_m[1]
            ),
            CurvaturePointiness { gain } => format!("clamp(0.5+raw.eye.w*{gain:?},0.,1.)"),
            ColorRamp { factor, stops } => {
                writeln!(src, "var ramp{i}={};", vec(stops[0].linear_rgb)).unwrap();
                for pair in stops.windows(2) {
                    let a = pair[0];
                    let b = pair[1];
                    writeln!(
                        src,
                        "ramp{i}=mix(ramp{i},{},clamp(({}-{:?})/{:?},0.,1.));",
                        vec(b.linear_rgb),
                        scalar(*factor),
                        a.at,
                        b.at - a.at
                    )
                    .unwrap();
                }
                format!("ramp{i}")
            }
            PrincipledBSDF {
                base_color,
                roughness,
                metallic,
                subsurface,
                transmission,
            } => format!(
                "material(raw,{},{},{},{},{},{},{:?},{:?})",
                color(*base_color),
                scalar(*roughness),
                scalar(*metallic),
                scalar(subsurface.weight),
                vec(subsurface.radius_m),
                scalar(transmission.weight),
                transmission.ior,
                g.world.lighting_strength
            ),
        };
        writeln!(src, "let out{i}={e};").unwrap();
    }
    Ok(src)
}

/// Both entry points share the typed expressions and the linear HDR stream.
fn header() -> (String, &'static str) {
    let kernel = include_str!("../studio.wgsl");
    let (pre, main) = kernel.split_once("@compute").unwrap();
    let pre=pre.replace("@group(0) @binding(0) var<storage,read> surfaces: array<Surface>;","struct Stream { map:array<vec4f,8192>, surfaces:array<Surface>, }\n@group(0) @binding(0) var<storage,read> input7: Stream;");
    (pre, main)
}

pub fn compile_wgsl(g: &ShaderNodeGraph) -> Result<String> {
    let src = expressions(g)?;
    let (pre, main) = header();
    let body=main.replace("&surfaces","&input7.surfaces").replace("let s=surfaces[id.x];",&format!("let raw=input7.surfaces[id.x]; let xyz=raw.position.xyz;\n{src}if raw.detail.z==7. {{colors[id.x]=encode({});return;}} let s=out{};",color(g.world.camera_backdrop),g.surface.0));
    Ok(format!(
        "{pre}\n{}\n@compute{body}",
        include_str!("nodes.wgsl")
    ))
}

/// Return *linear* material parameters for a later scene-lighting pass.
/// Using the standalone studio entry point here would tone-map twice and
/// lose roughness, transmission and the HDR energy that drives bloom.
#[cfg(any(feature = "gpu", test))]
fn linear_wgsl(g: &ShaderNodeGraph) -> Result<String> {
    let src = expressions(g)?;
    let (pre, _) = header();
    let pre=pre.replace("@group(0) @binding(1) var<storage,read_write> colors: array<u32>;",
        "struct Linear7{base:vec4f, emission:vec4f, parameters:vec4f,}\n@group(0) @binding(1) var<storage,read_write> linear7:array<Linear7>;");
    let nodes = include_str!("nodes.wgsl");
    let backdrop = color(g.world.camera_backdrop);
    let surface = g.surface.0;
    Ok(format!(
        r#"{pre}
{nodes}
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id:vec3<u32>){{
    if id.x>=arrayLength(&input7.surfaces){{return;}}
    let raw=input7.surfaces[id.x];
    let xyz=raw.position.xyz;
    {src}
    if raw.detail.z==7. {{
        linear7[id.x]=Linear7(vec4f(0.),vec4f({backdrop},0.),vec4f(0.));
        return;
    }}
    let s=out{surface};
    linear7[id.x]=Linear7(s.base,s.emission,vec4f(s.position.w,s.normal.w,0.,0.));
}}"#
    ))
}
fn fbm(mut p: Vec3, count: u8) -> f32 {
    let (mut sum, mut norm, mut weight) = (0., 0., 1.);
    for _ in 0..count {
        sum += weight * studio::wear(p);
        norm += weight;
        weight *= 0.5;
        p = (p * 2.).clamp(Vec3::splat(-1e8), Vec3::splat(1e8));
    }
    (0.5 + sum / norm).clamp(0., 1.)
}
// Keep the dominant-axis projection, signed row parity and integer hash in
// lockstep with nodes.wgsl. fract_gl matches WGSL fract for negative inputs.
fn brick(p: Vec3, normal: Vec3, size: [f32; 2], mortar: f32, seed: u32) -> f32 {
    let n = normal.abs();
    let plane = if n.z >= n.x.max(n.y) {
        Vec2::new(p.x, p.y)
    } else if n.x >= n.y {
        Vec2::new(p.z, p.y)
    } else {
        Vec2::new(p.x, p.z)
    };
    let size = Vec2::from_array(size);
    let mut q = (plane / size).clamp(Vec2::splat(-1e7), Vec2::splat(1e7));
    let row = q.y.floor() as i32 as u32;
    q.x += 0.5 * (row & 1) as f32;
    let col = q.x.floor() as i32 as u32;
    let grout = if mortar > 0. {
        let edge = (Vec2::splat(0.5) - (q - q.floor() - Vec2::splat(0.5)).abs()) * size;
        let t = ((edge.min_element() / mortar - 0.25) * 2.).clamp(0., 1.);
        t * t * (3. - 2. * t)
    } else {
        1.
    };
    let mut h = seed ^ col.wrapping_mul(0x9e3779b1) ^ row.wrapping_mul(0x85ebca77);
    h = (h ^ (h >> 16)).wrapping_mul(0x7feb352d);
    h ^= h >> 15;
    grout * (0.72 + 0.28 * (h & 65535) as f32 / 65535.)
}
fn cell(p: Vec3, j: f32) -> f32 {
    let mut best = 1f32;
    for i in 0..27 {
        let q = p.floor() + Vec3::new((i % 3) as f32, ((i / 3) % 3) as f32, (i / 9) as f32) - 1.;
        let delta = q
            + 0.5
            + j * Vec3::new(
                studio::noise(q),
                studio::noise(q + 17.),
                studio::noise(q + 71.),
            )
            - p;
        best = best.min(delta.length_squared())
    }
    best.sqrt()
}
pub struct GraphProgram {
    g: ShaderNodeGraph,
    active: [bool; 256],
    hdr: Hdri,
    #[cfg(feature = "gpu")]
    pipeline: Option<(wgpu::ComputePipeline, crate::gpu::Kernel)>,
}
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum DevicePolicy {
    Cpu,
    Auto,
    RequireWgpu,
    RequireRtx4060Vulkan,
}
impl GraphProgram {
    /// The scene batches every visible graph on a single borrowed Studio
    /// device. This constructor must not open a second adapter (or EGL lock).
    pub(crate) fn for_scene(g: ShaderNodeGraph, hdr: Hdri) -> Result<Self> {
        g.validate()?;
        if hdr.key != g.world.hdri_key
            || hdr.linear_rgb.len() != 8192
            || hdr
                .linear_rgb
                .iter()
                .any(|p| !p.is_finite() || p.min_element() < 0. || p.max_element() > 1e8)
        {
            return Err(ForgeError("unresolved or invalid HDRI".into()));
        }
        Ok(Self {
            active: mask(&g),
            g,
            hdr,
            #[cfg(feature = "gpu")]
            pipeline: None,
        })
    }
    pub fn new(g: ShaderNodeGraph, hdr: Hdri, policy: DevicePolicy) -> Result<Self> {
        let prepared = Self::for_scene(g, hdr)?;
        #[cfg(feature = "gpu")]
        let result = {
            let kernel = match policy {
                DevicePolicy::Cpu => None,
                DevicePolicy::RequireRtx4060Vulkan => crate::gpu::Kernel::rtx_vulkan(),
                DevicePolicy::Auto => crate::gpu::Kernel::new(),
                DevicePolicy::RequireWgpu => crate::gpu::Kernel::baker(),
            };
            if let Some(k) = kernel {
                let source = compile_wgsl(&prepared.g)?;
                let p = k.graph_pipeline(&source)?;
                Self {
                    pipeline: Some((p, k)),
                    ..prepared
                }
            } else {
                prepared
            }
        };
        #[cfg(not(feature = "gpu"))]
        let result = prepared;
        if matches!(
            policy,
            DevicePolicy::RequireWgpu | DevicePolicy::RequireRtx4060Vulkan
        ) && result.adapter().backend == "CPU"
        {
            return Err(ForgeError("required graphics adapter unavailable".into()));
        }
        Ok(result)
    }
    pub fn adapter(&self) -> GpuAdapterInfo {
        #[cfg(feature = "gpu")]
        if let Some((_, k)) = &self.pipeline {
            return k.info.clone();
        }
        cpu_info()
    }
    pub fn shade(&self, data: &[Packet]) -> Result<Vec<u32>> {
        if data
            .iter()
            .any(|q| q.iter().flatten().any(|x| !x.is_finite() || x.abs() > 1e6))
        {
            return Err(ForgeError("invalid surface packet".into()));
        }
        #[cfg(feature = "gpu")]
        if let Some((p, k)) = &self.pipeline {
            let mut out = Vec::with_capacity(data.len());
            for chunk in data.chunks(65536) {
                let mut stream: Vec<[f32; 4]> = self
                    .hdr
                    .linear_rgb
                    .iter()
                    .map(|v| v.extend(0.).to_array())
                    .collect();
                stream.extend(chunk.iter().flatten().copied());
                out.extend(
                    k.dispatch(p, bytemuck::cast_slice(&stream), chunk.len())
                        .ok_or_else(|| ForgeError("graph dispatch failed".into()))?,
                );
            }
            return Ok(out);
        }
        Ok(data.iter().map(|s| self.cpu(s)).collect())
    }
    fn cpu(&self, s: &Packet) -> u32 {
        let (out, backdrop) = self.evaluate_packet(s);
        if s[5][2] == 7. {
            studio::encode(backdrop)
        } else {
            studio::shade(&out)
        }
    }
    /// Shared linear surface parameters for texture baking. Backdrop, transmitted
    /// lighting and view-dependent reflection do not belong in baseColor.
    pub fn evaluate_material(
        &self,
        material: &Material,
        world: Vec3,
        normal: Vec3,
        curvature: f32,
    ) -> Material {
        let packet = studio::surface(material, world, normal, normal, curvature, 1.);
        let (out, _) = self.evaluate_packet(&packet);
        Material {
            base_color: out[3],
            metallic: out[1][3],
            roughness: out[0][3],
            ..material.clone()
        }
    }
    pub(crate) fn evaluate_packet(&self, s: &Packet) -> (Packet, Vec3) {
        use ShaderNode::*;
        let vec3 = |q: [f32; 4]| Vec4::from_array(q).truncate();
        let p = vec3(s[0]);
        let n = vec3(s[1]);
        let v = vec3(s[2]);
        let mut out = *s;
        let mut values = [Vec3::ZERO; 256];
        for (i, node) in self.g.nodes.iter().enumerate() {
            if !self.active[i] {
                continue;
            }
            let sc = |x| match x {
                ScalarSocket::Constant(a) => a,
                ScalarSocket::Node(id) => values[id.0 as usize].x,
            };
            let col = |x| match x {
                ColorSocket::Constant(a) => Vec3::from_array(a),
                ColorSocket::Node(id) => values[id.0 as usize],
            };
            values[i] = match node {
                Noise {
                    scale,
                    octaves,
                    seed,
                } => Vec3::splat(fbm(
                    p * *scale + Vec3::from_array(seed_offset(*seed)),
                    *octaves,
                )),
                Voronoi {
                    scale,
                    jitter,
                    seed,
                } => Vec3::splat(cell(
                    p * *scale + Vec3::from_array(seed_offset(*seed)),
                    *jitter,
                )),
                Brick {
                    size_m,
                    mortar_m,
                    seed,
                } => Vec3::splat(brick(p, n, *size_m, *mortar_m, *seed)),
                CurvaturePointiness { gain } => Vec3::splat((0.5 + s[2][3] * *gain).clamp(0., 1.)),
                ColorRamp { factor, stops } => {
                    let f = sc(*factor);
                    let mut rgb = Vec3::from_array(stops[0].linear_rgb);
                    for a in stops.windows(2) {
                        rgb = rgb.lerp(
                            Vec3::from_array(a[1].linear_rgb),
                            ((f - a[0].at) / (a[1].at - a[0].at)).clamp(0., 1.),
                        );
                    }
                    rgb
                }
                PrincipledBSDF {
                    base_color,
                    roughness,
                    metallic,
                    subsurface,
                    transmission,
                } => {
                    let base = vec3(s[3]) * col(*base_color);
                    let radii = Vec3::from_array(subsurface.radius_m);
                    let trans = sc(transmission.weight);
                    let ior = transmission.ior;
                    let wrap =
                        (0.48 - n.dot((studio::KEY - p).normalize_or_zero()) * 0.55).clamp(0., 1.);
                    let sss = sc(subsurface.weight) * wrap * radii / (radii + 0.0015);
                    let f = ((ior - 1.) / (ior + 1.)).powi(2);
                    let fr = f + (1. - f) * (1. - n.dot(v).clamp(0., 1.)).powi(5);
                    let glass = (self.hdr.sample((-v).refract(n, 1. / ior)) * base.powf(0.5))
                        .lerp(self.hdr.sample((-v).reflect(n)), fr);
                    out[3] = (base * (1. - trans)).extend(1.).to_array();
                    out[1][3] = sc(*metallic);
                    out[0][3] = (sc(*roughness) * s[0][3]).clamp(0.1, 1.);
                    out[4] = (sss * base
                        + self.g.world.lighting_strength
                            * (glass * trans + self.hdr.sample(n) * base * (1. - trans) * 0.23))
                        .extend(0.)
                        .to_array();
                    Vec3::ZERO
                }
            };
        }
        (
            out,
            match self.g.world.camera_backdrop {
                ColorSocket::Constant(c) => Vec3::from_array(c),
                ColorSocket::Node(i) => values[i.0 as usize],
            },
        )
    }
}
