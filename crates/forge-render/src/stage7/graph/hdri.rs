//! Shared 128×64 lat-long light map. Input texels are linear radiance, not
//! display colors. Reducing a dome must integrate all covered texels: nearest
//! sampling can miss a small but very bright window or sun completely.
use super::Hdri;
use forge_core::Vec3;

const W: u32 = 128;
const H: u32 = 64;
type Taps = Vec<(u32, f32)>;

fn index(i: i32, count: u32, latitude: bool) -> u32 {
    if latitude {
        i.clamp(0, count as i32 - 1) as u32
    } else {
        i.rem_euclid(count as i32) as u32
    }
}

/// Overlapping angular intervals in one dimension. Latitude bands cover
/// solid angle proportional to cos(theta0) - cos(theta1); integrating those
/// weights in f64 avoids cancellation near the poles. Tiny source maps
/// instead reconstruct around texel centers, with periodic longitude.
fn filter(source: u32, target: u32, latitude: bool) -> Vec<Taps> {
    let angular = |a: u32, b: u32| {
        let u = a as f64 / b as f64;
        if latitude {
            -(std::f64::consts::PI * u).cos()
        } else {
            u
        }
    };
    (0..target)
        .map(|i| {
            if source == target {
                return vec![(i, 1.)];
            }
            if source < target {
                let p = (i as f64 + 0.5) * source as f64 / target as f64 - 0.5;
                let left = p.floor() as i32;
                let f = (p - left as f64) as f32;
                let a = index(left, source, latitude);
                let b = index(left + 1, source, latitude);
                return if a == b || f == 0. {
                    vec![(a, 1.)]
                } else {
                    vec![(a, 1. - f), (b, f)]
                };
            }
            // Determine the support in integer space, including non-integer
            // downsampling ratios. Source dimensions are bounded by the decoders.
            let first = i * source / target;
            let end = ((i + 1) * source).div_ceil(target);
            let lo = angular(i, target);
            let hi = angular(i + 1, target);
            (first..end)
                .map(|j| {
                    let w = angular(j + 1, source).min(hi) - angular(j, source).max(lo);
                    (j, (w / (hi - lo)) as f32)
                })
                .collect()
        })
        .collect()
}

impl Hdri {
    pub(crate) fn from_latlong(width: u32, height: u32, texel: impl Fn(u32, u32) -> Vec3) -> Self {
        let columns = filter(width, W, false);
        let rows = filter(height, H, true);
        let mut linear_rgb = Vec::with_capacity((W * H) as usize);
        for ys in rows {
            for xs in &columns {
                let mut pixel = Vec3::ZERO;
                for &(y, wy) in &ys {
                    let mut row = Vec3::ZERO;
                    for &(x, wx) in xs {
                        row += texel(x, y) * wx;
                    }
                    pixel += row * wy;
                }
                linear_rgb.push(pixel.clamp(Vec3::ZERO, Vec3::splat(1e8)));
            }
        }
        Self {
            key: "studio7".into(),
            linear_rgb,
        }
    }

    /// Same texel-center convention and pole treatment as nodes.wgsl.
    pub(crate) fn sample(&self, d: Vec3) -> Vec3 {
        let longitude = if d.x.abs().max(d.z.abs()) <= 1e-7 {
            0.
        } else {
            d.z.atan2(d.x)
        };
        let u = 0.5 + longitude / std::f32::consts::TAU;
        let v = d.y.clamp(-1., 1.).acos() / std::f32::consts::PI;
        let x = u * W as f32 - 0.5;
        let y = v * H as f32 - 0.5;
        let x0 = x.floor() as i32;
        let y0 = y.floor() as i32;
        let left = index(x0, W, false);
        let right = index(x0 + 1, W, false);
        let row = |j| {
            let at = W * index(j, H, true);
            self.linear_rgb[(at + left) as usize]
                .lerp(self.linear_rgb[(at + right) as usize], x - x0 as f32)
        };
        row(y0).lerp(row(y0 + 1), y - y0 as f32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angular_filter_preserves_off_grid_emitters_and_total_power() {
        for (w, h, hot_x, hot_y) in [
            (512, 256, 503, 101),
            (353, 173, 120, 1),
            (141, 131, 140, 130),
        ] {
            let value = 8192.;
            let map = Hdri::from_latlong(w, h, |x, y| {
                if x == hot_x && y == hot_y {
                    Vec3::X * value
                } else {
                    Vec3::ZERO
                }
            });
            let cos = |y: u32, height: u32| (std::f64::consts::PI * y as f64 / height as f64).cos();
            let wanted = (cos(hot_y, h) - cos(hot_y + 1, h)) * value as f64 / w as f64;
            let mut power = 0.;
            for (y, row) in map
                .linear_rgb
                .as_chunks::<{ W as usize }>()
                .0
                .iter()
                .enumerate()
            {
                let band = cos(y as u32, H) - cos(y as u32 + 1, H);
                power += row.iter().map(|v| v.x as f64).sum::<f64>() * band / W as f64;
            }
            assert!(
                (power / wanted - 1.).abs() < 2e-6,
                "{w}x{h}: {power} vs {wanted}"
            );
            assert!(map.linear_rgb.iter().any(|p| p.x > 1.));
        }
    }

    #[test]
    fn latlong_wraps_longitude_and_does_not_blend_opposite_poles() {
        let map = Hdri::from_latlong(
            2,
            1,
            |x, _| if x == 0 { Vec3::X * 2. } else { Vec3::Z * 2. },
        );
        let purple = Vec3::new(1., 0., 1.);
        for d in [
            Vec3::X,
            -Vec3::X,
            Vec3::new(-1., 0., 1e-5),
            Vec3::new(-1., 0., -1e-5),
        ] {
            assert!(map.sample(d).abs_diff_eq(purple, 2e-5), "{d:?}");
        }
        assert!(map.sample(Vec3::Z).z > 1.98);
        assert!(map.sample(-Vec3::Z).x > 1.98);
        let poles = Hdri::from_latlong(1, 2, |_, y| if y == 0 { Vec3::Y } else { Vec3::X });
        assert_eq!(poles.sample(Vec3::Y), Vec3::Y);
        assert_eq!(poles.sample(-Vec3::Y), Vec3::X);
        for (w, h) in [(1, 1), (127, 66), (200, 19), (128, 64), (4096, 37)] {
            let flat = Hdri::from_latlong(w, h, |_, _| Vec3::new(0.082, 3., 135.));
            assert!(flat
                .linear_rgb
                .iter()
                .all(|v| v.abs_diff_eq(Vec3::new(0.082, 3., 135.), 0.0002)));
        }
    }
}
