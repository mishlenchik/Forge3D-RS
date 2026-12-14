//! Perspective shadow atlas for the key light on presentation shots.
use super::{triangle, Camera, Model, Vec2, Vec3, KEY};

pub(super) struct Depth {
    camera: Camera,
    side: usize,
    depth: Vec<f32>,
}

impl Depth {
    pub(super) fn new(model: &Model, side: usize) -> Self {
        let (camera, _, _) = Camera::fit_points(
            model.parts.iter().flat_map(|p| p.pos.iter().copied()),
            KEY,
            1. / KEY.length(),
            Vec2::splat(side as f32),
            0.96,
            0.5,
        );
        let mut depth = vec![f32::NEG_INFINITY; side * side];
        for part in &model.parts {
            let points: Vec<_> = part.pos.iter().map(|&p| camera.project(p)).collect();
            for f in &part.faces {
                let tri = f.map(|i| points[i]);
                let z = Vec3::from_array(tri.map(|p| p.z));
                let inv = Vec3::ONE / (Vec3::ONE - camera.perspective * z);
                triangle(tri, side, side, |i, wt, _| {
                    let q = wt * inv / wt.dot(inv);
                    depth[i] = depth[i].max(z.dot(q));
                });
            }
        }
        Self {
            camera,
            side,
            depth,
        }
    }

    pub(super) fn shadow(&self, p: Vec3, n: Vec3) -> f32 {
        let toward = KEY - p;
        let light = n.dot(toward);
        if light <= 0. {
            return 0.;
        }
        let cam = self.camera;
        let sample = cam.project(p);
        let px = (1. - cam.perspective * sample.z) / cam.scale;
        // Receiver-plane depth bias: shift each tap along the local tangent
        // plane. A fixed bias creates stripes on a curved or tilted panel.
        let slope =
            Vec2::new(-n.dot(cam.right), n.dot(cam.up)) * (toward.dot(cam.eye) / light.max(0.001));
        let uv = sample.truncate() - Vec2::splat(0.5);
        let x = uv.x.floor() as i32;
        let y = uv.y.floor() as i32;
        let mut blocked = 0.;
        let mut total = 0.;
        for j in y - 1..=y + 2 {
            for i in x - 1..=x + 2 {
                if i < 0 || j < 0 || i >= self.side as i32 || j >= self.side as i32 {
                    continue;
                }
                let delta = Vec2::new(i as f32, j as f32) - uv;
                let tent = Vec2::splat(2.) - delta.abs();
                let weight = tent.x * tent.y;
                let bias = (0.90 + delta.dot(slope).clamp(-3., 3.)) * px;
                if self.depth[j as usize * self.side + i as usize] > sample.z + bias {
                    blocked += weight;
                }
                total += weight;
            }
        }
        blocked / total.max(1e-6)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn actual_blocker_shadows_receiver_but_not_exposed_surface() {
        let scene = crate::tests::fixture();
        let model = Model::new(&scene).unwrap();
        let depth = Depth::new(&model, 384);
        let ray = KEY.normalize();
        assert!(depth.shadow(-ray * 0.70, ray) > 0.97);
        assert!(depth.shadow(ray * 0.70, ray) < 0.01);
        assert_eq!(depth.shadow(-ray * 0.70, -ray), 0.);
    }
}
