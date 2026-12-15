//! Deterministic image-based lighting in engine (+Y up) world space.
//! Split a compact high-energy source out of the environment before fitting
//! its low-frequency irradiance, so the direct PCF pass does not count it
//! twice. Keep the original map for camera and transmission rays.
use super::{Hdri, LightKind, SceneLight, Vec3};

const W: usize = 128;
const H: usize = 64;
const BINS: usize = W * H;

pub(super) struct Dome {
    pub radiance: Hdri,
    pub key: Option<SceneLight>,
    residual: Hdri,
    coefficients: [Vec3; 10],
}

fn luminance(rgb: Vec3) -> f32 {
    rgb.dot(Vec3::new(0.2126, 0.7152, 0.0722))
}
fn samples() -> impl Iterator<Item = (Vec3, f64)> {
    use std::f64::consts::{PI, TAU};
    let dphi = TAU / W as f64;
    (0..H).flat_map(move |y| {
        let theta = PI * y as f64 / H as f64;
        let step = PI / H as f64;
        let weight = dphi * (theta.cos() - (theta + step).cos());
        let (r, h) = (theta + 0.5 * step).sin_cos();
        (0..W).map(move |x| {
            let (s, c) = ((x as f64 + 0.5) * dphi - PI).sin_cos();
            (Vec3::new((r * c) as f32, h as f32, (r * s) as f32), weight)
        })
    })
}

fn basis(v: Vec3) -> [f32; 10] {
    let [x, y, z] = v.to_array();
    [1., x, y, z, x * x, y * y, z * z, x * y, x * z, y * z]
}

impl Dome {
    pub fn new(radiance: Hdri) -> Self {
        debug_assert_eq!(radiance.linear_rgb.len(), BINS);
        let solid_angle = 4. * std::f64::consts::PI;
        let mut mean = 0.;
        let (mut peak, mut center) = (0_f32, Vec3::Y);
        for (&pixel, (ray, area)) in radiance.linear_rgb.iter().zip(samples()) {
            let l = luminance(pixel);
            mean += l as f64 * area;
            if l > peak {
                (peak, center) = (l, ray);
            }
        }
        let average = (mean / solid_angle) as f32;
        let mut residual = Hdri {
            key: radiance.key.clone(),
            linear_rgb: Vec::with_capacity(BINS),
        };
        let mut flux = Vec3::ZERO.as_dvec3();
        let mut moment = Vec3::ZERO.as_dvec3();
        let mut moments = [Vec3::ZERO.as_dvec3(); 10];
        for (&pixel, (ray, area)) in radiance.linear_rgb.iter().zip(samples()) {
            let l = luminance(pixel);
            // At most one sun-sized lobe. The angular cap crosses the map
            // seam naturally. Broad windows remain part of the dome.
            let low = if peak > 16. * average && l > 4. * average && ray.dot(center) > 0.992 {
                let ambient = pixel * (average / l);
                let excess = pixel - ambient;
                flux += excess.as_dvec3() * area;
                moment += ray.as_dvec3() * (area * luminance(excess) as f64);
                ambient
            } else {
                pixel
            };
            residual.linear_rgb.push(low);
            let w = low.as_dvec3() * (area / solid_angle);
            for (m, a) in moments.iter_mut().zip(basis(ray)) {
                *m += w * f64::from(a);
            }
        }
        let flux = flux.as_vec3();
        let intensity = flux.max_element();
        let key = (intensity > 0.).then(|| SceneLight {
            name: "HDRI key".into(),
            kind: LightKind::Directional,
            direction: -moment.normalize().as_vec3(),
            color: (flux / intensity).to_array(),
            intensity,
            radius: 0.3,
            ..SceneLight::default()
        });
        // Lambert's clamped cosine / pi projected through degree two:
        // E(n) = mean[L(w) (3/8 + 2 t + 15/8 t²)], t=n·w.
        // Fold the coefficients and symmetric cross terms once per dome.
        let factors = [0.375, 2., 2., 2., 1.875, 1.875, 1.875, 3.75, 3.75, 3.75];
        let coefficients = std::array::from_fn(|i| (moments[i] * factors[i]).as_vec3());
        Self {
            radiance,
            key,
            residual,
            coefficients,
        }
    }

    pub fn diffuse(&self, n: Vec3) -> Vec3 {
        self.coefficients
            .iter()
            .zip(basis(n))
            .fold(Vec3::ZERO, |a, (&c, b)| a + c * b)
            .max(Vec3::ZERO)
    }

    /// A bounded two-lobe roughness approximation, not a full GGX integral.
    pub fn reflection(&self, dir: Vec3, roughness: f32) -> Vec3 {
        self.residual
            .sample(dir)
            .lerp(self.diffuse(dir), roughness * roughness)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn lambertian_dome_is_normalized_for_flat_and_hemisphere_lights() {
        let white = Vec3::new(0.04, 0.8, 4.);
        let flat = Dome::new(Hdri::from_latlong(1, 1, |_, _| white));
        assert!(flat.key.is_none());
        for n in [Vec3::X, Vec3::Y, Vec3::Z, -Vec3::Y, Vec3::ONE.normalize()] {
            assert!(flat.diffuse(n).abs_diff_eq(white, 0.001));
            for rough in [0., 0.6, 1.] {
                assert!(flat.reflection(n, rough).abs_diff_eq(white, 0.001));
            }
        }
        let map = Hdri::from_latlong(128, 64, |_, y| if y < 32 { Vec3::Y } else { Vec3::ZERO });
        let dome = Dome::new(map);
        assert!(dome.key.is_none());
        for (n, v) in [
            (Vec3::Y, 1.),
            (-Vec3::Y, 0.),
            (Vec3::X, 0.5),
            (Vec3::Z, 0.5),
        ] {
            assert!(dome.diffuse(n).abs_diff_eq(Vec3::Y * v, 0.001));
        }
        let oblique = Vec3::new(1., 0.08, 0.).normalize();
        assert!(dome.reflection(oblique, 0.).y > 0.99);
        assert!(dome.reflection(oblique, 1.).y < 0.57);
    }

    #[test]
    fn irradiance_extracts_a_single_seam_crossing_source_without_duplicating_power() {
        let sun = Vec3::new(700., 300., 70.);
        let map = Hdri::from_latlong(128, 64, |x, y| {
            if (x == 0 || x == 127) && (y == 31 || y == 32) {
                sun
            } else {
                Vec3::splat(0.2)
            }
        });
        let dome = Dome::new(map);
        let light = dome.key.as_ref().unwrap();
        light.validate().unwrap();
        assert!(light.direction.abs_diff_eq(Vec3::X, 1e-6));
        assert!(light.soft_shadows);
        let total = |map: &Hdri| {
            map.linear_rgb
                .iter()
                .zip(samples())
                .fold(Vec3::ZERO.as_dvec3(), |sum, (&c, (_, area))| {
                    sum + c.as_dvec3() * area
                })
                .as_vec3()
        };
        let observed = total(&dome.residual) + Vec3::from_array(light.color) * light.intensity;
        assert!(observed.abs_diff_eq(total(&dome.radiance), 2e-5));
        assert!(dome.radiance.sample(-Vec3::X).abs_diff_eq(sun, 1e-4));
        assert!(dome.reflection(-Vec3::X, 0.).x < 2.);
    }
}
