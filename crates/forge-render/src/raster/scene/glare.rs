//! Half-resolution, scene-linear glare. The three Gaussian-like lobes and
//! two anamorphic tails redistribute 25% of energy above white. Removing
//! this same amount from the source avoids artificially brightening lights.
//! No sky, bright paint, graph IBL or baked reflections enter the emitter mask.
use super::*;

const LOBES: [(f32, f32); 3] = [(0.004, 0.11), (0.015, 0.062), (0.047, 0.045)];
const HORIZONTAL: f32 = 0.022;
const VERTICAL: f32 = 0.011;

pub(super) fn excess(emission: [f32; 3]) -> Vec3 {
    let e = Vec3::from_array(emission);
    let peak = e.max_element();
    if peak <= 1. {
        Vec3::ZERO
    } else {
        e * (1. - 1. / peak)
    }
}

/// Normalized two-sided exponential point spread function. Two recurrences
/// per scanline keep work independent of the size of the lens halo.
fn streak(input: &[Vec3], out: &mut [Vec3], stride: usize, count: usize, gain: f32, width: f32) {
    let decay = (-1. / width.max(1.)).exp();
    let norm = gain * (1. - decay) / (1. + decay);
    for line in 0..input.len() / count {
        let base = if stride == 1 { line * count } else { line };
        let mut sum = Vec3::ZERO;
        for x in 0..count {
            let i = base + x * stride;
            sum = input[i] + sum * decay;
            out[i] += sum * norm;
        }
        sum = Vec3::ZERO;
        for x in (0..count).rev() {
            let i = base + x * stride;
            out[i] += sum * norm;
            sum = (sum + input[i]) * decay;
        }
    }
}

pub(super) struct Glare {
    width: usize,
    light: Vec<Vec3>,
}
impl Glare {
    pub(super) fn new(
        model: &Model,
        g: &[Sample],
        w: usize,
        h: usize,
        lighting: &Lighting,
    ) -> Option<Self> {
        let emission = model
            .parts
            .iter()
            .map(|p| excess(p.material.emissive))
            .collect::<Vec<_>>();
        if emission.iter().all(|e| *e == Vec3::ZERO) {
            return None;
        }
        let bw = w.div_ceil(2);
        let bh = h.div_ceil(2);
        let mut energy = vec![Vec3::ZERO; bw * bh];
        for (i, s) in g.iter().enumerate().filter(|(_, s)| s.part != u32::MAX) {
            let e = emission[s.part as usize];
            if e != Vec3::ZERO {
                let world = s.pos * model.scale + model.origin;
                energy[(i / w / 2) * bw + (i % w / 2)] +=
                    e * (0.25 * lighting.transmittance(lighting.eye(), world));
            }
        }
        if energy.iter().all(|e| *e == Vec3::ZERO) {
            return None;
        }
        let mut light = vec![Vec3::ZERO; bw * bh];
        for (factor, strength) in LOBES {
            let radius = ((bh as f32 * factor) as usize).clamp(1, bh.min(bw));
            for c in 0..3 {
                let mut layer = energy.iter().map(|v| v[c]).collect::<Vec<_>>();
                blur(&mut layer, bw, bh, radius);
                for (o, v) in light.iter_mut().zip(&layer) {
                    o[c] += strength * v.max(0.);
                }
            }
        }
        streak(&energy, &mut light, 1, bw, HORIZONTAL, bh as f32 * 0.038);
        streak(&energy, &mut light, bw, bh, VERTICAL, bh as f32 * 0.019);
        Some(Self { width: bw, light })
    }

    pub(super) fn sample(&self, x: usize, y: usize) -> Vec3 {
        let rows = self.light.len() / self.width;
        let row = |j: usize| {
            let first = j * self.width;
            let a = x / 2;
            let b = if x.is_multiple_of(2) {
                a.saturating_sub(1)
            } else {
                (a + 1).min(self.width - 1)
            };
            self.light[first + a].lerp(self.light[first + b], 0.25)
        };
        let b = if y.is_multiple_of(2) {
            (y / 2).saturating_sub(1)
        } else {
            (y / 2 + 1).min(rows - 1)
        };
        row(y / 2).lerp(row(b), 0.25)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn optical_tails_conserve_light_and_do_not_bleed_across_scanlines() {
        assert!(
            (LOBES.iter().map(|x| x.1).sum::<f32>() + HORIZONTAL + VERTICAL - 0.25).abs() < 1e-6
        );
        assert_eq!(excess([0.3, 0.9, 1.]), Vec3::ZERO);
        assert_eq!(excess([4., 2., 1.]), Vec3::new(3., 1.5, 0.75));
        let mut input = vec![Vec3::ZERO; 3 * 101];
        let mut out = input.clone();
        input[151] = Vec3::X;
        streak(&input, &mut out, 1, 101, HORIZONTAL, 3.);
        assert!((out.iter().map(|c| c.x).sum::<f32>() - HORIZONTAL).abs() < 1e-6);
        assert!(out[..101]
            .iter()
            .chain(out[202..].iter())
            .all(|c| *c == Vec3::ZERO));
        assert!(out[151].x > out[153].x && out[153].x > out[157].x);
        assert_eq!(out[150], out[152]);
    }
}
