//! Single scattering in camera-aligned volume cells (froxels). Store the
//! cumulative in-scattering at slice boundaries, not an image blurred across
//! silhouettes. Each fragment samples the grid at its *own* distance. Beer
//! extinction is integrated exactly even for thin surfaces between slices.
use super::*;

const SLICES: usize = 32;
const MAX_RAYS: usize = 36_864;

pub(super) struct Atmosphere {
    eye: Vec3,
    far: f32,
    color: Vec3,
    grid: Vec<[Vec3; SLICES + 1]>,
    width: usize,
    height: usize,
    stride: f32,
}

impl<'a> Lighting<'a> {
    pub(super) fn eye(&self) -> Vec3 {
        (self.cam.eye / self.cam.perspective + self.cam.offset) * self.scale + self.origin
    }
    pub(super) fn ray(&self, xy: Vec2) -> Vec3 {
        let cam = self.cam;
        let delta = (xy - cam.center) * (cam.perspective / cam.scale);
        (-cam.eye + delta.x * cam.right - delta.y * cam.up).normalize_or_zero()
    }
    pub(super) fn transmittance(&self, a: Vec3, b: Vec3) -> f32 {
        (-self.env.fog_optical_depth(a, b)).exp()
    }

    /// Incident radiance from visible emitters at a point in the medium.
    /// Henyey-Greenstein, g = 0.32 (moderate forward scatter); the light's
    /// stored direction is the direction of travel, *not* the vector to it.
    fn scatter(&self, p: Vec3, ray: Vec3) -> Vec3 {
        const G: f32 = 0.32;
        const PHASE: f32 = (1. - G * G) / (4. * std::f32::consts::PI);
        let pos = (p - self.origin) / self.scale;
        let mut incoming = Vec3::ZERO;
        for light in &self.maps {
            let Some((dir, energy)) = light.incident(p) else {
                continue;
            };
            let visible = light.visibility(pos, Vec3::ZERO, dir);
            if visible == 0. {
                continue;
            }
            let path = if light.spec.kind == LightKind::Directional {
                1.
            } else {
                self.transmittance(light.spec.position, p)
            };
            let d = 1. + G * G - 2. * G * ray.dot(dir).clamp(-1., 1.);
            incoming += energy * (path * visible * PHASE / (d * d.sqrt()));
        }
        incoming
    }
}

impl Atmosphere {
    pub(super) fn new(lighting: &Lighting, model: &Model, w: usize, h: usize) -> Option<Self> {
        if lighting.env.fog_density == 0. {
            return None;
        }
        let eye = lighting.eye();
        let far = model
            .bounds
            .corners()
            .iter()
            .map(|p| eye.distance(*p * model.scale + model.origin))
            .fold(0.0001_f32, f32::max);
        let stride = ((w * h) as f32 / MAX_RAYS as f32).sqrt().ceil().max(1.) as usize;
        let width = w.div_ceil(stride);
        let height = h.div_ceil(stride);
        let stride = stride as f32;
        let mut grid = Vec::new();
        if !lighting.maps.is_empty() {
            grid.reserve(width * height);
            for i in 0..width * height {
                let xy = Vec2::new((i % width) as f32 + 0.5, (i / width) as f32 + 0.5) * stride;
                let ray = lighting.ray(xy);
                let step = ray * (far / SLICES as f32);
                let mut accum = Vec3::ZERO;
                let mut previous = 1.;
                let mut column = [Vec3::ZERO; SLICES + 1];
                for (s, value) in column.iter_mut().enumerate().skip(1) {
                    if previous > 1e-5 {
                        let end = eye + step * s as f32;
                        let next = lighting.transmittance(eye, end);
                        // Segment weight already includes camera-side extinction.
                        accum +=
                            lighting.scatter(end - step * 0.5, ray) * (previous - next).max(0.);
                        previous = next;
                    }
                    *value = accum;
                }
                grid.push(column);
            }
        }
        Some(Self {
            eye,
            far,
            grid,
            width,
            height,
            stride,
            color: Vec3::from_array(lighting.env.fog_color.unwrap_or(lighting.env.sky_color)),
        })
    }

    fn lookup(&self, xy: Vec2, distance: f32) -> Vec3 {
        if self.grid.is_empty() {
            return Vec3::ZERO;
        }
        let cell = (xy / self.stride - Vec2::splat(0.5)).max(Vec2::ZERO);
        let (x, y) = (cell.x as usize, cell.y as usize);
        let z = (distance / self.far).clamp(0., 1.) * SLICES as f32;
        let s = (z as usize).min(SLICES - 1);
        let fetch = |x: usize, y: usize| {
            let col = &self.grid[y.min(self.height - 1) * self.width + x.min(self.width - 1)];
            col[s].lerp(col[s + 1], z - s as f32)
        };
        let row = |y| fetch(x, y).lerp(fetch(x + 1, y), cell.x.fract());
        row(y).lerp(row(y + 1), cell.y.fract())
    }

    pub(super) fn apply(&self, light: &Lighting, s: &Sample, xy: Vec2, q: &mut studio::Packet) {
        let world = if s.part == u32::MAX {
            self.eye + light.ray(xy) * self.far
        } else {
            s.pos * light.scale + light.origin
        };
        let visibility = light.transmittance(self.eye, world);
        let shafts = self.lookup(xy, world.distance(self.eye));
        q[4] = (self.color.lerp(rgb(q[4]), visibility) + shafts)
            .extend(0.)
            .to_array();
        q[5][0] *= visibility;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn volume_lookup_stops_at_the_reconstructed_surface() {
        let mut column = [Vec3::ZERO; SLICES + 1];
        for (i, value) in column.iter_mut().enumerate() {
            *value = Vec3::splat(i as f32);
        }
        let atmosphere = Atmosphere {
            eye: Vec3::ZERO,
            far: SLICES as f32,
            color: Vec3::ZERO,
            grid: vec![column, [Vec3::ZERO; SLICES + 1]],
            width: 2,
            height: 1,
            stride: 4.,
        };
        assert_eq!(atmosphere.lookup(Vec2::ZERO, 0.), Vec3::ZERO);
        assert_eq!(atmosphere.lookup(Vec2::ZERO, 8.5), Vec3::splat(8.5));
        assert_eq!(atmosphere.lookup(Vec2::splat(4.), 8.5), Vec3::splat(4.25));
        assert_eq!(
            atmosphere.lookup(Vec2::ZERO, 1e6),
            Vec3::splat(SLICES as f32)
        );
    }
}
