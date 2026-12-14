use super::*;
use std::collections::HashMap;

/// Source snapshots are made before a stroke to avoid order-dependent smearing.
/// World-space cells deliberately span UV boundaries; tangential drag avoids
/// sampling a chart's rectangular neighbors.
pub(super) struct Donors {
    cells: HashMap<[i32; 3], (Vec4, Vec3, f32)>,
    step: f32,
}
impl Donors {
    pub(super) fn new(surface: &Surface, b: Aabb, r: f32, color: &impl Fn(usize) -> Vec4) -> Self {
        let step = (r * 0.18).max(1e-6);
        let mut cells = HashMap::new();
        for cell in &surface.cells {
            if cell.bounds.max.cmplt(b.min - Vec3::splat(r)).any()
                || cell.bounds.min.cmpgt(b.max + Vec3::splat(r)).any()
            {
                continue;
            }
            for s in &cell.points {
                let e = cells
                    .entry((s.pos / step).floor().as_ivec3().to_array())
                    .or_insert((Vec4::ZERO, Vec3::ZERO, 0.));
                e.0 += color(s.index);
                e.1 += s.normal;
                e.2 += 1.;
            }
        }
        Self { cells, step }
    }
    pub(super) fn pick(&self, s: &Sample, stroke: &PaintStroke3D, src: Vec4) -> Vec4 {
        let drag = matches!(stroke.brush.mode, PaintBrushMode::Smudge { .. });
        let mut p = s.pos;
        if drag {
            if let Some(win) = stroke.samples.windows(2).min_by(|l, r| {
                l[1].position_m
                    .distance_squared(p)
                    .total_cmp(&r[1].position_m.distance_squared(p))
            }) {
                let d = win[1].position_m - win[0].position_m;
                p -= (d - s.normal * d.dot(s.normal)).normalize_or_zero() * self.step * 2.;
            }
        }
        let mut sum = Vec4::ZERO;
        let mut n = 0.;
        let key = (p / self.step).floor();
        for x in -1..=1 {
            for y in -1..=1 {
                for z in -1..=1 {
                    let k = (key + Vec3::new(x as f32, y as f32, z as f32))
                        .as_ivec3()
                        .to_array();
                    if let Some(&(v, normal, count)) = self.cells.get(&k) {
                        if normal.dot(s.normal) > 0. {
                            sum += v;
                            n += count;
                        }
                    }
                }
            }
        }
        if n > 0. {
            sum / n
        } else {
            src
        }
    }
}
fn hash(p: Vec3, seed: u32) -> f32 {
    let [x, y, z] = p.floor().as_ivec3().as_uvec3().to_array();
    let mut h = x.wrapping_mul(1973) ^ y.wrapping_mul(9277) ^ z.wrapping_mul(26699) ^ seed;
    h = (h ^ (h >> 16)).wrapping_mul(0x7feb352d);
    h = (h ^ (h >> 15)).wrapping_mul(0x846ca68b);
    (h & 65535) as f32 / 32767.5 - 1.
}
pub(super) fn shade(data: &[[f32; 4]], i: usize) -> u32 {
    let v = |ix| Vec4::from_array(data[ix]);
    let params = v(0);
    let brush = v(1);
    let end = v(2);
    let mode = v(3);
    let count = mode.w as usize;
    let seed = v(4).x as u32;
    let j = 5 + 2 * count + 5 * i;
    let point = v(j);
    let normal = v(j + 1);
    let old = v(j + 2);
    let mut dist = 1.;
    let mut fraction = 0.;
    let mut weight = 0.;
    let mut fiber = 0.;
    for k in 0..(count - 1).max(1) {
        let a = v(5 + 2 * k);
        let b = v(5 + 2 * (k + 1).min(count - 1));
        let ab = (b - a).truncate();
        let u = ((point - a).truncate().dot(ab) / ab.length_squared().max(1e-15)).clamp(0., 1.);
        let n = v(6 + 2 * k)
            .lerp(v(6 + 2 * (k + 1).min(count - 1)), u)
            .truncate();
        if n.dot(normal.truncate()) < -0.001 {
            continue;
        }
        let m = a.lerp(b, u);
        let d = (point - m).truncate() / params.x;
        let r = d.length() / m.w.sqrt().max(0.01);
        if r < dist {
            dist = r;
            weight = m.w;
            fraction = (k as f32 + u) / (count - 1).max(1) as f32;
            let dir = ab.cross(normal.truncate());
            fiber = d.dot(dir) / dir.length().max(1e-8);
        }
    }
    if dist >= 1. || weight <= 0. {
        return 0;
    }
    let grain = hash(point.truncate() / params.x * 35., seed);
    let coarse = hash(point.truncate() / params.x * 6., seed);
    let mut ink = brush;
    let hard = params.z.min(0.999);
    let t = ((dist - hard) / (1. - hard)).clamp(0., 1.);
    let mut alpha = (1. - t * t * (3. - 2. * t)) * weight * params.y;
    match mode.x as u32 {
        0 => {
            let strand = filament(fiber * params.x, params.x, fraction, seed).0;
            alpha *= (0.14 + mode.y + strand * 0.68 + grain * 0.06).clamp(0.03, 1.);
            ink = (ink.truncate() * (1. + 0.51 * strand)).extend(ink.w);
        }
        1 | 2 => ink = v(j + 3).lerp(v(j + 4), mode.y).truncate().extend(ink.w),
        3 => {
            let edge = (point.w * mode.z).clamp(0., 1.);
            let cavity = (((-point.w).max(0.) + 1. - normal.w) * mode.y).clamp(0., 1.);
            alpha *= edge.max(cavity);
            ink = ((ink.truncate() * 0.07)
                .lerp(ink.truncate(), edge / (edge + cavity).max(0.00001)))
            .extend(ink.w);
        }
        _ => ink = brush.lerp(end, fraction),
    }
    let tooth = if mode.x == 0. {
        grain * 0.11 + coarse * 0.27
    } else {
        grain * 0.46 + coarse * 0.55
    };
    let pigment = ink.truncate() * (1. + params.w * tooth);
    alpha = (alpha * ink.w * v(j + 3).w).clamp(0., 1.);
    let a = alpha + old.w * (1. - alpha);
    let c = (pigment * alpha + old.truncate() * old.w * (1. - alpha)) / a.max(1e-8);
    u32::from_le_bytes(encode(c.extend(a)))
}

// Directional filament height and normalized transverse derivative. Keep the
// world-space pitch resolvable on a 2K atlas; a fixed count aliases small tips.
pub(super) fn filament(across: f32, radius: f32, along: f32, seed: u32) -> (f32, f32) {
    let shift = (seed % 16381) as f32 * 0.036;
    let phase =
        std::f32::consts::TAU * across / (0.0017 + radius * 0.083).clamp(0.0017, 0.0033) + shift;
    let a = phase + 0.43 * (along * 6.7 + shift).sin();
    let b = phase * 0.61 - 0.53 * (along * 5.3 + shift).cos();
    let c = phase * 1.29 + 0.24 * (along * 9.6 + shift).sin();
    (
        0.58 * a.sin() + 0.27 * b.sin() + 0.15 * c.sin(),
        0.58 * a.cos() + 0.1647 * b.cos() + 0.1935 * c.cos(),
    )
}
