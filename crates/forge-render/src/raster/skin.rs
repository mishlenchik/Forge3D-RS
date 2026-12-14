//! Orthographic, two-fragment depth peel for the skin diagnostic.
//! Opaque z-buffering would lose the second surface; blending every triangle
//! would make the result depend on mesh order and topology density.
use super::{studio, triangle, Camera, Model, Studio, Vec2, Vec3};
use forge_core::{ForgeError, Result, RigDocument};

pub(crate) struct Influence {
    pub active: usize,
    pub count: usize,
    pub total: usize,
    values: Vec<Vec<f32>>,
}
impl Influence {
    // skin_pose already checked the vertex counts, indices and normalization.
    // Unskinned static geometry is zero influence, not an implicit root bind.
    pub fn new(model: &Model, rig: &RigDocument, active: usize) -> Result<Self> {
        let mut count = 0;
        let mut total = 0;
        let mut bound = false;
        let mut values = Vec::with_capacity(model.parts.len());
        for part in &model.parts {
            total += part.pos.len();
            let mut weights = vec![0.; part.pos.len()];
            if let Some(binding) = rig.skins.get(part.id) {
                bound = true;
                for (w, v) in weights.iter_mut().zip(binding) {
                    *w = v
                        .joints
                        .iter()
                        .zip(v.weights)
                        .filter(|(&j, _)| usize::from(j) == active)
                        .map(|(_, value)| value)
                        .sum::<f32>()
                        .clamp(0., 1.);
                    count += usize::from(*w > 0.);
                }
            }
            values.push(weights);
        }
        if !bound {
            return Err(ForgeError("no visible skin bindings".into()));
        }
        Ok(Self {
            active,
            count,
            total,
            values,
        })
    }
}

#[derive(Clone, Copy)]
struct Layer {
    z: f32,
    nw: [f32; 4],
}
const EMPTY: Layer = Layer {
    z: f32::NEG_INFINITY,
    nw: [0., 0., 0., -1.],
};
fn insert(pair: &mut [Layer; 2], sample: Layer) {
    // Two faces sharing a projected edge must not take both slots.
    const EPS: f32 = 1e-6;
    if sample.z > pair[0].z + EPS {
        pair[1] = pair[0];
        pair[0] = sample;
    } else if sample.z < pair[0].z - EPS && sample.z > pair[1].z {
        pair[1] = sample;
    }
}

pub(crate) fn render(
    model: &Model,
    joints: &[Vec3],
    influence: &Influence,
    width: usize,
    height: usize,
    studio: &mut Studio,
) -> (Vec<u8>, Camera) {
    let ss = if width * height <= 1_500_000 { 2 } else { 1 };
    let (w, h) = (width * ss, height * ss);
    let (cam, _, _) = Camera::fit_points(
        model
            .parts
            .iter()
            .flat_map(|p| p.pos.iter().copied())
            .chain(joints.iter().copied()),
        Vec3::new(-0.17, 0.10, 1.),
        0.,
        Vec2::new(w as f32, h as f32),
        0.88,
        0.50,
    );
    let mut layers = vec![[EMPTY; 2]; w * h];
    for (part, weights) in model.parts.iter().zip(&influence.values) {
        let points: Vec<_> = part.pos.iter().map(|&p| cam.project(p)).collect();
        for &f in &part.faces {
            let [a, b, c] = f.map(|i| part.pos[i]);
            let face = (b - a).cross(c - a).normalize_or_zero();
            let [na, nb, nc] = f.map(|i| {
                if part.normal[i] != Vec3::ZERO {
                    part.normal[i]
                } else if part.weighted[i].dot(face).abs() > 0.7 {
                    part.weighted[i]
                } else {
                    face
                }
            });
            let tri = f.map(|i| points[i]);
            let depth = Vec3::from_array(tri.map(|p| p.z));
            let influence = Vec3::from_array(f.map(|i| weights[i]));
            triangle(tri, w, h, |i, bary, _| {
                let z = depth.dot(bary);
                if z <= layers[i][1].z {
                    return;
                }
                let n = (na * bary.x + nb * bary.y + nc * bary.z)
                    .try_normalize()
                    .unwrap_or(face);
                let n = if n.dot(cam.eye) < 0. { -n } else { n };
                let nw = [
                    n.dot(cam.right),
                    n.dot(cam.up),
                    n.dot(cam.eye),
                    influence.dot(bary).clamp(0., 1.),
                ];
                insert(&mut layers[i], Layer { z, nw });
            });
        }
    }

    let mut colors = vec![0u32; w * h];
    let mut packets = Vec::with_capacity(65536);
    let mut offsets = Vec::with_capacity(65536);
    for y in 0..h {
        let t = y as f32 / h as f32;
        let bg = Vec3::new(0.005, 0.009, 0.019).lerp(Vec3::new(0.018, 0.029, 0.049), t);
        let clear = studio::encode(bg);
        for i in y * w..(y + 1) * w {
            let [front, back] = layers[i];
            if front.nw[3] < 0. {
                colors[i] = clear;
            } else {
                let mut s = [[0.; 4]; 6];
                s[0] = front.nw;
                s[1] = back.nw;
                s[3] = bg.extend(1.).to_array();
                s[5][2] = 3.;
                packets.push(s);
                offsets.push(i);
            }
            if packets.len() == 65536 || i + 1 == w * h {
                for (index, c) in offsets.drain(..).zip(studio.shade(&packets)) {
                    colors[index] = c;
                }
                packets.clear();
            }
        }
    }
    let mut rgb = Vec::with_capacity(width * height * 3);
    for y in 0..height {
        for x in 0..width {
            let i = ss * (y * w + x);
            if ss == 1 {
                rgb.extend_from_slice(&colors[i].to_le_bytes()[..3]);
            } else {
                for channel in 0..3 {
                    let sum: u16 = [i, i + 1, i + w, i + w + 1]
                        .iter()
                        .map(|&j| u16::from(colors[j].to_le_bytes()[channel]))
                        .sum();
                    rgb.push(((sum + 2) / 4) as u8);
                }
            }
        }
    }
    (
        rgb,
        Camera {
            center: cam.center / ss as f32,
            scale: cam.scale / ss as f32,
            ..cam
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn two_distinct_layers_regardless_of_face_order() {
        for list in [[1., 2., 3., 3.], [2., 3., 3., 1.], [3., 3., 2., 1.]] {
            let mut pair = [EMPTY; 2];
            for z in list {
                insert(&mut pair, Layer { z, ..EMPTY });
            }
            assert_eq!(pair.map(|s| s.z), [3., 2.]);
        }
    }
}
