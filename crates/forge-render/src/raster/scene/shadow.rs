//! Y-up shadow atlases in the normalised model frame. Point and spot lights
//! use six 90-degree views. Clip *before* division, including lights inside
//! the scene bounds. Directional lights instead have one orthographic map.
use super::*;
pub(super) struct Map {
    camera: Camera,
    side: usize,
    z: Vec<f32>,
}
impl Map {
    fn new(model: &Model, camera: Camera, side: usize) -> Self {
        let mut z = vec![f32::NEG_INFINITY; side * side];
        for part in &model.parts {
            // A bulb is not an opaque blocker of the light inside it.
            if Vec3::from_array(part.material.emissive).max_element() > 1.
                || part.material.transmission > 0.75
            {
                continue;
            }
            for f in &part.faces {
                let points = f.map(|j| part.pos[j]);
                clip_triangle(&camera, points, side, side, |i, _, d| z[i] = z[i].max(d));
            }
        }
        Self { camera, side, z }
    }
    fn visibility(&self, p: Vec3, normal: Vec3, soft: bool, penumbra: f32) -> f32 {
        let projection = self.camera.project(p);
        let pixel = (1. - projection.z * self.camera.perspective) / self.camera.scale;
        let projection = self.camera.project(p + normal * pixel * 1.25);
        let sample = |dx: f32, dy: f32| {
            let x = projection.x + dx;
            let y = projection.y + dy;
            if x < 0. || y < 0. || x >= self.side as f32 || y >= self.side as f32 {
                return 1.;
            }
            if self.z[y as usize * self.side + x as usize] > projection.z + pixel * 0.85 {
                0.
            } else {
                1.
            }
        };
        if !soft {
            return sample(0., 0.);
        }
        let r = penumbra.clamp(0.6, 2.0);
        (sample(0., 0.) * 2. + sample(-r, 0.) + sample(r, 0.) + sample(0., -r) + sample(0., r)) / 6.
    }
}
pub(super) struct Light<'a> {
    pub spec: &'a SceneLight,
    pub direction: Vec3,
    maps: Vec<Map>,
}
fn axes(eye: Vec3) -> (Vec3, Vec3) {
    let y = if eye.y.abs() > 0.999 {
        Vec3::Z
    } else {
        Vec3::Y
    };
    let right = y.cross(eye).normalize();
    (right, eye.cross(right))
}
impl<'a> Light<'a> {
    pub fn new(model: &Model, spec: &'a SceneLight, side: usize) -> Self {
        let direction = spec.direction.normalize_or_zero();
        let maps = if spec.kind == LightKind::Directional {
            let eye = -direction;
            let (right, up) = axes(eye);
            let mut camera = Camera {
                right,
                up,
                eye,
                perspective: 0.,
                center: Vec2::splat(side as f32 * 0.5),
                scale: 1.,
                offset: Vec3::ZERO,
            };
            let extent = model
                .bounds
                .corners()
                .iter()
                .map(|p| {
                    (camera.project(*p).truncate() - camera.center)
                        .abs()
                        .max_element()
                })
                .fold(0.001, f32::max);
            camera.scale = side as f32 * 0.49 / extent;
            vec![Map::new(model, camera, side)]
        } else {
            [
                Vec3::X,
                Vec3::NEG_X,
                Vec3::Y,
                Vec3::NEG_Y,
                Vec3::Z,
                Vec3::NEG_Z,
            ]
            .into_iter()
            .map(|axis| {
                let eye = -axis;
                let (right, up) = axes(eye);
                let camera = Camera {
                    offset: model.normalize(spec.position) + axis,
                    eye,
                    right,
                    up,
                    perspective: 1.,
                    center: Vec2::splat(side as f32 * 0.5),
                    scale: side as f32 * 0.5,
                };
                Map::new(model, camera, side)
            })
            .collect()
        };
        Self {
            spec,
            direction,
            maps,
        }
    }
    /// Shared by visible surfaces, the world volume and fog froxels.
    /// Return the direction *toward* the lamp and incident linear RGB, before
    /// applying surface cosine, visibility or medium transmittance.
    pub fn incident(&self, p: Vec3) -> Option<(Vec3, Vec3)> {
        let l = self.spec;
        let to = if l.kind == LightKind::Directional {
            -self.direction
        } else {
            l.position - p
        };
        let d2 = to.length_squared().max(1e-8);
        let dir = to / d2.sqrt();
        let mut k = l.intensity;
        if l.kind != LightKind::Directional {
            k /= d2 + l.radius * l.radius;
            if l.range > 0. {
                if d2 >= l.range * l.range {
                    return None;
                }
                k *= (1. - (d2 / (l.range * l.range)).powi(2)).powi(2);
            }
            if l.kind == LightKind::Spot {
                let outer = l.outer_cone_deg.to_radians().cos();
                let inner = l.inner_cone_deg.to_radians().cos();
                let cone =
                    ((-dir.dot(self.direction) - outer) / (inner - outer).max(1e-7)).clamp(0., 1.);
                k *= cone * cone * (3. - 2. * cone);
            }
        }
        (k > 0.).then(|| (dir, Vec3::from_array(l.color) * k))
    }

    pub fn visibility(&self, p: Vec3, n: Vec3, to: Vec3) -> f32 {
        let k = if self.maps.len() == 1 {
            0
        } else {
            let a = to.abs();
            let i = if a.x >= a.y && a.x >= a.z {
                0
            } else if a.y >= a.z {
                1
            } else {
                2
            };
            2 * i + usize::from(to[i] > 0.)
        };
        self.maps[k].visibility(p, n, self.spec.soft_shadows, 0.85 + self.spec.radius * 1.8)
    }
}

pub(super) const NEAR: f32 = 0.0001;

/// Clip against the near plane with original barycentrics. These interpolate
/// local coordinates, normals and UVs even when clipping creates a quad.
pub(super) fn clip_triangle(
    camera: &Camera,
    points: [Vec3; 3],
    w: usize,
    h: usize,
    mut visit: impl FnMut(usize, Vec3, f32),
) {
    let d = points.map(|p| 1. - camera.perspective * camera.eye.dot(p - camera.offset));
    let near = NEAR;
    let ref_basis = [Vec3::X, Vec3::Y, Vec3::Z];
    let mut poly = [Vec3::ZERO; 4];
    let mut count = 0;
    for i in 0..3 {
        let j = (i + 1) % 3;
        if d[i] >= near {
            poly[count] = ref_basis[i];
            count += 1;
        }
        if (d[i] >= near) != (d[j] >= near) {
            poly[count] = ref_basis[i].lerp(ref_basis[j], (near - d[i]) / (d[j] - d[i]));
            count += 1;
        }
    }
    for i in 2..count {
        let b = [poly[0], poly[i - 1], poly[i]];
        let pp = b.map(|v| camera.project(points[0] * v.x + points[1] * v.y + points[2] * v.z));
        let z = Vec3::from_array(pp.map(|p| p.z));
        let inv = Vec3::ONE / (Vec3::ONE - camera.perspective * z);
        triangle(pp, w, h, |index, weights, _| {
            let q = weights * inv / weights.dot(inv);
            visit(index, b[0] * q.x + b[1] * q.y + b[2] * q.z, q.dot(z));
        });
    }
}
