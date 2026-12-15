//! Shared surface packet layout: vec4-aligned storage buffers in studio.wgsl.
//! The renderer normalizes the longest bound to one studio unit. Point light
//! positions are in studio units, intensities in scene-referred RGB candela.
use crate::Backend;
use forge_core::{Material, Vec3};

pub type Packet = [[f32; 4]; 6];
pub const KEY: Vec3 = Vec3::new(-1.1, 1.8, 1.35);
const LIGHTS: [(Vec3, Vec3); 3] = [
    (KEY, Vec3::new(31.0, 26.7, 23.2)),
    (Vec3::new(1.92, 0.44, 1.0), Vec3::new(7.4, 9.6, 13.8)),
    (Vec3::new(0.48, 1.26, -1.8), Vec3::new(28.0, 32.0, 36.0)),
];

pub fn surface(
    m: &Material,
    pos: Vec3,
    n: Vec3,
    eye: Vec3,
    curvature: f32,
    occlusion: f32,
) -> Packet {
    let grain = if m.name == "brushed_steel" { 1.0 } else { 0.0 };
    [
        pos.extend(m.roughness).to_array(),
        n.extend(m.metallic).to_array(),
        eye.extend(curvature).to_array(),
        m.base_color,
        [m.emissive[0], m.emissive[1], m.emissive[2], m.transmission],
        [occlusion, grain, 0., 0.],
    ]
}

pub struct Studio {
    #[cfg(feature = "gpu")]
    gpu: Option<crate::gpu::Kernel>,
    #[cfg(feature = "gpu")]
    strict_dispatches: Option<usize>,
}
impl Studio {
    /// A deterministic scene probe must not initialize or dispatch a GPU.
    pub(crate) fn cpu() -> Self {
        Self {
            #[cfg(feature = "gpu")]
            gpu: None,
            #[cfg(feature = "gpu")]
            strict_dispatches: None,
        }
    }
    pub fn new() -> Self {
        Self {
            #[cfg(feature = "gpu")]
            gpu: crate::gpu::Kernel::new(),
            #[cfg(feature = "gpu")]
            strict_dispatches: None,
        }
    }
    #[cfg(feature = "gpu")]
    pub fn hardware(selector: Option<(u32, &str)>) -> forge_core::Result<Self> {
        let kernel = match selector {
            Some((0x10de, "RTX 4060")) => crate::gpu::Kernel::rtx_vulkan(),
            _ => crate::gpu::Kernel::hardware(selector),
        }.ok_or_else(|| {
            forge_core::ForgeError(match selector {
                Some((vendor, name)) => format!("no physical discrete GPU matching {vendor:#06x} / {name} with DX12 or Vulkan compute"),
                None => "no physical integrated or discrete wgpu compute adapter on a primary backend".into(),
            })
        })?;
        Ok(Self {
            gpu: Some(kernel),
            strict_dispatches: Some(0),
        })
    }
    #[cfg(feature = "gpu")]
    pub fn verified_hardware(&self) -> forge_core::Result<forge_core::GpuAdapterInfo> {
        match (&self.gpu, self.strict_dispatches) {
            (Some(kernel), Some(n)) if n > 0 => Ok(kernel.info.clone()),
            _ => Err(forge_core::ForgeError(
                "no complete hardware shading/readback; frame was not written".into(),
            )),
        }
    }
    pub(crate) fn adapter(&self) -> forge_core::GpuAdapterInfo {
        #[cfg(feature = "gpu")]
        if let Some(g) = &self.gpu {
            return g.info.clone();
        }
        crate::paint::cpu_info()
    }
    #[cfg(feature = "gpu")]
    pub(crate) fn graph_kernel(&mut self) -> Option<&mut crate::gpu::Kernel> {
        self.gpu.as_mut()
    }
    #[cfg(feature = "gpu")]
    pub(crate) fn discard_failed_device(&mut self) {
        self.gpu = None;
    }
    #[cfg(feature = "gpu")]
    pub(crate) fn may_retry_on_cpu(&self) -> bool {
        self.gpu.is_none() && self.strict_dispatches.is_none()
    }
    pub fn backend(&self) -> Backend {
        #[cfg(feature = "gpu")]
        if let Some(g) = &self.gpu {
            return Backend::Wgpu(g.name.clone());
        }
        Backend::Cpu
    }
    #[cfg(feature = "gpu")]
    pub(crate) fn indirect(
        &mut self,
        pack: impl FnOnce() -> Vec<[f32; 4]>,
        count: usize,
    ) -> forge_core::Result<Option<Vec<[[f32; 4]; 2]>>> {
        if let Some(kernel) = &self.gpu {
            if let Some(data) = kernel.transport(&pack(), count) {
                return Ok(Some(data));
            }
            self.gpu = None;
        }
        if self.strict_dispatches.is_some() {
            return Err(forge_core::ForgeError(
                "required indirect lighting dispatch failed".into(),
            ));
        }
        Ok(None)
    }
    pub fn shade(&mut self, packets: &[Packet]) -> Vec<u32> {
        if packets.is_empty() {
            return Vec::new();
        }
        #[cfg(feature = "gpu")]
        if let Some(ref kernel) = self.gpu {
            if let Some(rgb) = kernel.shade(packets) {
                if let Some(n) = &mut self.strict_dispatches {
                    *n += 1;
                }
                return rgb;
            }
            self.gpu = None;
        }
        #[cfg(feature = "gpu")]
        if self.strict_dispatches.is_some() {
            // Never substitute CPU shading for the native-adapter smoke test.
            return Vec::new();
        }
        packets.iter().map(shade).collect()
    }
}

pub(crate) fn noise(p: Vec3) -> f32 {
    let [x, y, z] = (p.floor().as_ivec3().as_uvec3()).to_array();
    let mut a = x.wrapping_mul(1973) ^ y.wrapping_mul(9277) ^ z.wrapping_mul(26699);
    a = (a ^ (a >> 16)).wrapping_mul(0x7feb352d);
    a = (a ^ (a >> 15)).wrapping_mul(0x846ca68b);
    ((a ^ (a >> 16)) & 65535) as f32 / 65535.0 - 0.5
}

fn rgb(p: [f32; 4]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}
/// AgX Base (sRGB). Combined Rec.709 -> Rec.2020 -> inset matrix and
/// inverse outset -> Rec.709. Analytic 16.5-stop hyperbolic S-curve,
/// pivot 18% grey, slope 2.4, toe/shoulder powers 1.5. The constants
/// follow the published AgX primaries and Base transform parameters:
/// https://github.com/EaryChow/AgX_LUT_Gen/blob/main/AgXBaseRec2020.py
/// Our studio grade adds 12% log contrast and 10% display saturation.
/// Not an OCIO LUT, and not intended to be bit-identical with Blender.
fn agx(linear: Vec3) -> Vec3 {
    let inset = Vec3::new(
        linear.dot(Vec3::new(0.54481477, 0.37378737, 0.08139788)),
        linear.dot(Vec3::new(0.14041695, 0.7541376, 0.10544549)),
        linear.dot(Vec3::new(0.08881039, 0.17887175, 0.73231786)),
    );
    let mapped = Vec3::from_array(inset.to_array().map(|x| {
        let ev = ((x.max(1e-8) / 0.18).log2() * 1.12).clamp(-10.0, 6.5);
        let d = ev * (2.4 / 16.5);
        let k = if d < 0.0 { 2.350438 } else { 1.6533328 };
        (0.4894371 + d / (1.0 + k * d.abs().powf(1.5)).powf(2.0 / 3.0))
            .max(0.0)
            .powf(2.4)
    }));
    let out = Vec3::new(
        mapped.dot(Vec3::new(1.9648863, -0.8559882, -0.10889895)),
        mapped.dot(Vec3::new(-0.29931286, 1.326398, -0.02708461)),
        mapped.dot(Vec3::new(-0.16435191, -0.23818421, 1.4025371)),
    );
    let luma = out.dot(Vec3::new(0.2126, 0.7152, 0.0722));
    Vec3::splat(luma)
        .lerp(out, 1.10)
        .clamp(Vec3::ZERO, Vec3::ONE)
}

/// Trilinearly interpolated value noise for smoothly correlated wear.
pub(crate) fn wear(p: Vec3) -> f32 {
    let t = p - p.floor();
    let w = t * t * (3.0 - 2.0 * t);
    let column = |o: Vec3| noise(o) * (1.0 - w.x) + noise(o + Vec3::X) * w.x;
    let plane = |o: Vec3| column(o) * (1.0 - w.y) + column(o + Vec3::Y) * w.y;
    plane(p) * (1.0 - w.z) + plane(p + Vec3::Z) * w.z
}

/// Analytic MatCap: the lobes are evaluated on the unit normal sphere
/// in view coordinates, so the reference studio follows the camera.
fn clay(n: Vec3, curvature: f32, ao: f32, p: Vec3) -> Vec3 {
    let key = (n.dot(Vec3::new(-0.52, 0.73, 0.445)) + 0.18).max(0.);
    let fill = n.dot(Vec3::new(0.8, 0.2, 0.56)).max(0.);
    let spec = n
        .dot(Vec3::new(-0.304, 0.426, 0.852))
        .clamp(0., 1.)
        .powi(20);
    let rim = (1. - n.z.clamp(0., 1.)).powi(3) * (0.54 + 0.46 * n.y);
    let relief = (1. + 0.95 * curvature).clamp(0.22, 1.75) * ao * ao.sqrt();
    let mineral = 1. + 0.045 * noise(p * 1240.) + 0.023 * wear(p * 38.);
    let diffuse = Vec3::new(0.53, 0.132, 0.064) * (0.105 + key * 1.37 + fill * 0.185);
    let gloss = Vec3::new(0.18, 0.125, 0.094) * spec + Vec3::new(0.83, 0.55, 0.39) * rim;
    agx((diffuse * mineral + gloss) * relief)
}
fn heat(n: Vec3, curvature: f32, ao: f32, thin: f32) -> Vec3 {
    let c = (curvature * 3.8 - (1.0 - ao) * 2.3).clamp(-1., 1.);
    let mid = Vec3::new(0.245, 0.287, 0.338);
    let sign_color = if c < 0. {
        Vec3::new(0.014, 0.155, 0.79)
    } else {
        Vec3::new(1., 0.47, 0.014)
    };
    let angle = 0.68 + 0.32 * n.dot(Vec3::new(-0.42, 0.61, 0.67));
    let ramp = mid.lerp(sign_color, c.abs().sqrt()) * angle;
    ramp.lerp(Vec3::new(1., 0.019, 0.041), thin.clamp(0., 1.))
}

// A linear-light color scale shared by the legend and both shader backends.
// Keep the zero end visible: zero influence is distinct from empty space.
fn weight_ramp(weight: f32) -> Vec3 {
    let ramp = [
        Vec3::new(0.054, 0.129, 0.265),
        Vec3::new(0.014, 0.245, 1.000),
        Vec3::new(0.424, 0.068, 0.960),
        Vec3::new(0.985, 0.025, 0.139),
        Vec3::new(1.000, 0.476, 0.017),
    ];
    let x = weight.clamp(0., 1.) * 4.;
    let i = (x as usize).min(3);
    ramp[i].lerp(ramp[i + 1], x - i as f32)
}
pub fn weight_ink(weight: f32) -> [u8; 3] {
    let [r, g, b, _] = encode(weight_ramp(weight)).to_le_bytes();
    [r, g, b]
}
/// Two real depth layers, back to front in linear light. Use the facing
/// angle of each layer to keep socket boundaries readable through the skin.
fn skin(f: [f32; 4], b: [f32; 4], background: Vec3) -> Vec3 {
    let mut film = background;
    if b[3] >= 0. {
        film = film.lerp(weight_ramp(b[3]), 0.12 + 0.23 * (1. - b[2].abs()));
    }
    let n = rgb(f);
    let rim = (1. - n.z.abs()).max(0.).powi(3);
    let k = n.dot(Vec3::new(-0.42, 0.735, 0.53));
    let light = (0.52 + 0.56 * k).max(0.13);
    let front = weight_ramp(f[3]) * light + Vec3::new(0.45, 0.6, 0.9) * (0.47 * rim);
    let alpha = 0.61 + 0.23 * f[3] + 0.14 * rim;
    film.lerp(front, alpha)
}

/// Linear scene radiance, before camera exposure or AgX. Never feed
/// tone-mapped display pixels back through the indirect-light integrator.
pub(crate) fn scene_radiance(s: &Packet) -> Vec3 {
    let base = rgb(s[3]);
    let metal = s[1][3];
    let fres = Vec3::splat(0.04).lerp(base, metal);
    let edge = (1. - s[2][3]).powi(5);
    let f = fres + (Vec3::ONE - fres) * edge;
    let transmitted = s[3][3];
    let lit = (Vec3::ONE - f) * base * rgb(s[0]) * (1. - metal) * (1. - transmitted)
        + f * rgb(s[1])
        + rgb(s[2]) * transmitted * base.powf(0.5);
    lit * s[5][0] + rgb(s[4])
}

pub(crate) fn display_radiance(linear: Vec3, exposure: f32) -> u32 {
    encode(agx(linear * exposure))
}

pub(crate) fn shade(s: &Packet) -> u32 {
    if s[5][2] == 8. {
        return display_radiance(scene_radiance(s), s[5][1]);
    }
    if s[5][2] == 3. {
        return encode(skin(s[0], s[1], rgb(s[3])));
    }
    let p = rgb(s[0]);
    let geometric = rgb(s[1]);
    let v = rgb(s[2]);
    let c = s[2][3];
    if s[5][2] == 1. {
        return encode(clay(geometric, c, s[5][0], p));
    }
    if s[5][2] == 2. {
        return encode(heat(geometric, c, s[5][0], s[5][3]));
    }
    let base = rgb(s[3]);
    let metal = s[1][3];
    let grain = s[5][1];
    let coarse = wear(p * 21.0);
    let flakes = noise(p * 258.0);
    let pores = noise(p * 830.0);
    let detail = coarse * 0.11
        + flakes * 0.059
        + pores * 0.083
        + grain * noise(p * Vec3::new(49., 910., 57.)) * 0.174;
    let n = (geometric + Vec3::new(flakes, pores, coarse) * (0.010 + 0.012 * s[0][3]))
        .normalize_or_zero();
    let r = (s[0][3] + detail - 0.085 * c).clamp(0.105, 0.98);
    let nv = n.dot(v).max(0.001);
    let f0 = Vec3::splat(0.04).lerp(base, metal);
    let k = (r + 1.0).powi(2) * 0.125;
    let rough4 = r.powi(4);
    let mut lit = Vec3::ZERO;
    for (pos, intensity) in LIGHTS {
        let to = pos - p;
        let l = to.normalize();
        let nl = n.dot(l).max(0.0);
        let h = (l + v).normalize_or_zero();
        let nh = n.dot(h).max(0.0);
        let vh = v.dot(h).clamp(0.0, 1.0);
        let f = f0 + (1.0 - f0) * (1.0 - vh).powi(5);
        let d =
            rough4 / (std::f32::consts::PI * (nh * nh * (rough4 - 1.0) + 1.0).powi(2)).max(1e-7);
        let g = 0.25 / ((nv * (1.0 - k) + k) * (nl * (1.0 - k) + k));
        let diffuse = (1.0 - f) * (1.0 - metal) * base / std::f32::consts::PI;
        let visibility = if pos == KEY { 1. - 0.92 * s[5][3] } else { 1. };
        lit += (diffuse + f * d * g) * (nl * visibility) * intensity / to.length_squared();
    }
    // Analytic pre-filtered studio: dark floor, broad overhead and a
    // strip box. Fresnel raises grazing reflection on dielectric edges.
    let refl = 2.0 * nv * n - v;
    let fres = f0 + (1.0 - f0) * (1.0 - nv).powi(5);
    let strip = (1.0 - ((refl.x + 0.47).abs() / (0.115 + r * 0.59))).max(0.0);
    let top = (0.5 + 0.5 * refl.y).clamp(0.0, 1.0);
    let env =
        Vec3::new(0.81, 0.9, 1.0) * (0.052 + top * top * 0.77 + strip * strip * (1.0 - r) * 2.65);
    lit += base * (1.0 - metal) * (0.095 + 0.08 * n.y) + env * fres;
    let transmitted = (1.0 - s[3][3]).max(s[4][3]);
    let haze = base * (0.34 + 0.36 * top) + env * fres + lit * 0.18;
    lit = lit.lerp(haze, transmitted.clamp(0., 1.));
    lit = lit * (1.0 + 0.53 * c.max(0.0) + 0.66 * c.min(0.0)) * s[5][0] + rgb(s[4]);
    let film = agx(lit.max(Vec3::ZERO) * 1.27);
    encode(film)
}
pub(crate) fn encode(film: Vec3) -> u32 {
    let [r, g, b] = film.to_array().map(|f| {
        let srgb = if f <= 0.0031308 {
            12.92 * f
        } else {
            1.055 * f.powf(1.0 / 2.4) - 0.055
        };
        (srgb * 255.0 + 0.5) as u8
    });
    u32::from_le_bytes([r, g, b, 255])
}

pub fn probe(cpu_only: bool) -> forge_core::Result<Backend> {
    let m = Material::default();
    let packets = [0.12, 0.8, 1.0].map(|ao| surface(&m, Vec3::ZERO, Vec3::Z, Vec3::Z, 0., ao));
    let reference = packets.map(|s| shade(&s));
    let red = |c: u32| c.to_le_bytes()[0];
    if !(red(reference[0]) < red(reference[1]) && red(reference[1]) < red(reference[2])) {
        return Err(forge_core::ForgeError(
            "failed studio luminance probe".into(),
        ));
    }
    if cpu_only {
        return Ok(Backend::Cpu);
    }
    let mut renderer = Studio::new();
    let result = renderer.shade(&packets);
    if result.len() != reference.len()
        || result.iter().zip(reference).any(|(a, b)| {
            a.to_le_bytes()
                .into_iter()
                .zip(b.to_le_bytes())
                .any(|(x, y)| x.abs_diff(y) > 3)
        })
    {
        return Err(forge_core::ForgeError(
            "studio shader readback differs from CPU".into(),
        ));
    }
    Ok(renderer.backend())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn skin_shader_matches_reference_and_reveals_second_layer() {
        let packets = [0., 0.25, 0.5, 0.75, 1.].map(|w| {
            let mut s = [[0.; 4]; 6];
            s[0] = [0., 0.8, 0.6, w];
            s[1] = [0., -0.8, 0.6, 1. - w];
            s[3] = [0.01, 0.02, 0.03, 1.];
            s[5][2] = 3.;
            s
        });
        let mut studio = Studio::new();
        let gpu = studio.shade(&packets);
        eprintln!("Skin shader: {:?}", studio.backend());
        for (s, pixel) in packets.iter().zip(gpu) {
            let reference = shade(s);
            assert!(pixel
                .to_le_bytes()
                .into_iter()
                .zip(reference.to_le_bytes())
                .all(|(a, b)| a.abs_diff(b) <= 2));
            let mut single = *s;
            single[1][3] = -1.;
            assert_ne!(reference, shade(&single));
        }
    }
    #[test]
    fn agx_is_monotone_neutral_and_preserves_middle_grey() {
        let mut last = -1.;
        for step in -40..=26 {
            let grey = 0.18 * 2f32.powf(step as f32 * 0.25);
            let color = agx(Vec3::splat(grey));
            assert!(color.is_finite() && color.min_element() >= 0. && color.max_element() <= 1.);
            assert!(color.max_element() - color.min_element() < 0.0001);
            assert!(color.x >= last);
            last = color.x;
        }
        assert!((agx(Vec3::splat(0.18)).x - 0.18).abs() < 1e-5);
        assert!(agx(Vec3::splat(2.)).x < 0.99);
    }
}
