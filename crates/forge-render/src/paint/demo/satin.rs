//! Material finish for the selected metal shell. The GPU brush authored the
//! colors and coverage; convert that coverage into a physically distinct coat.
//! The direction of each groove lives on the surface, not in packed UV space.
use super::*;
use forge_core::Part;

fn relief(stroke: &PaintStroke3D, p: Vec3, n: Vec3) -> Option<(Vec3, f32, f32)> {
    let brush = stroke.brush;
    let mut distance = 1.;
    let mut nearest = None;
    for (k, pair) in stroke.samples.windows(2).enumerate() {
        let (a, b) = (pair[0], pair[1]);
        let delta = b.position_m - a.position_m;
        let u = ((p - a.position_m).dot(delta) / delta.length_squared().max(1e-15)).clamp(0., 1.);
        let pressure = a.pressure + (b.pressure - a.pressure) * u;
        let offset = p - a.position_m.lerp(b.position_m, u);
        let r = offset.length() / (brush.radius_m * pressure.sqrt().max(0.01));
        if r >= distance {
            continue;
        }
        let cross = delta.cross(n).normalize_or_zero();
        let along = (k as f32 + u) / (stroke.samples.len() - 1) as f32;
        let seed = ((brush.seed ^ (brush.seed >> 32)) & 0xffffff) as u32;
        let (height, grad) = reference::filament(offset.dot(cross), brush.radius_m, along, seed);
        let falloff = ((1. - r) / (1. - brush.hardness).max(0.001)).clamp(0., 1.);
        let weight = falloff * falloff * (3. - 2. * falloff) * pressure * brush.opacity;
        nearest = Some((-cross * grad, height, weight));
        distance = r;
    }
    nearest
}

pub(super) fn coat(
    shell: &Part,
    scene: &Scene,
    tangents: &[Vec<[f32; 4]>],
    m: &mut BakedPbr,
    strokes: &[PaintStroke3D],
    layers: &[Vec<u8>],
) -> Result<()> {
    let (w, h) = (m.width as usize, m.height as usize);
    let mesh = &shell.mesh;
    let tangents = scene
        .parts
        .iter()
        .position(|p| p.id == shell.id)
        .and_then(|i| tangents.get(i))
        .ok_or_else(|| ForgeError("missing shell tangents".into()))?;
    if tangents.len() != mesh.positions.len()
        || mesh.normals.len() != mesh.positions.len()
        || m.normal.len() != w * h * 4
        || m.metallic_roughness.len() != w * h * 4
        || layers.len() != 4
    {
        return Err(ForgeError(
            "HELIO coating needs normals, tangents, ORM and four paint layers".into(),
        ));
    }
    let world = scene.world_matrix(&shell.id)?;
    let normal_matrix = world.inverse().transpose();
    let tips = strokes
        .iter()
        .filter(|s| matches!(s.brush.mode, PaintBrushMode::Bristle { .. }))
        .map(|s| {
            let b = Aabb::from_points(s.samples.iter().map(|p| p.position_m)).unwrap();
            let r = Vec3::splat(s.brush.radius_m);
            (b.min - r, b.max + r, s)
        })
        .collect::<Vec<_>>();
    let mut occupied = vec![false; w * h];
    let mut border = vec![];
    let byte = |x: f32| (x.clamp(0., 1.) * 255.).round() as u8;
    let face_uv = |mesh: &forge_core::Mesh, face: [u32; 3]| {
        face.map(|i| (mesh.uvs[i as usize] * Vec2::new(w as f32, h as f32)).extend(0.))
    };
    for other in &scene.parts {
        if other.id != shell.id {
            for f in other.mesh.triangles() {
                raster::triangle(face_uv(&other.mesh, f), w, h, |px, _, _| {
                    occupied[px] = true
                })
            }
        }
    }
    for face in mesh.triangles() {
        let verts = face.map(|i| i as usize);
        let pos = verts.map(|i| world.transform_point3(mesh.positions[i]));
        let normals = verts.map(|i| {
            normal_matrix
                .transform_vector3(mesh.normals[i])
                .normalize_or_zero()
        });
        let tan = verts.map(|i| Vec4::from_array(tangents[i]));
        raster::triangle(face_uv(mesh, face), w, h, |px, q, _| {
            if occupied[px] {
                return;
            }
            occupied[px] = true;
            border.push(px);
            let j = px * 4;
            let blend = |v: [Vec3; 3]| v[0] * q.x + v[1] * q.y + v[2] * q.z;
            let p = blend(pos);
            let n = blend(normals).normalize_or_zero();
            let tangent = tan[0] * q.x + tan[1] * q.y + tan[2] * q.z;
            let t = world.transform_vector3(tangent.truncate());
            let t = (t - n * t.dot(n)).normalize_or_zero();
            let b = n.cross(t) * tangent.w.signum();
            // The last cavity pass is a glaze, not a coat of opaque binder.
            let cover = 1.
                - layers[..3]
                    .iter()
                    .map(|im| 1. - im[j + 3] as f32 / 255.)
                    .product::<f32>();
            let mut gradient = Vec3::ZERO;
            let mut ridge = 0.;
            if cover > 0. {
                for &(lo, hi, s) in &tips {
                    if p.cmplt(lo).any() || p.cmpgt(hi).any() {
                        continue;
                    }
                    if let Some((g, f, w)) = relief(s, p, n) {
                        gradient = gradient.lerp(g, w);
                        ridge += (f - ridge) * w;
                    }
                }
            }
            // Retain a faint trace of the original casting. Transverse
            // displacement is projected into each chart's own tangent basis.
            let old = Vec3::new(
                m.normal[j] as f32,
                m.normal[j + 1] as f32,
                m.normal[j + 2] as f32,
            ) / 127.5
                - Vec3::ONE;
            let slope = old.truncate() / old.z.max(0.25) * 0.15
                + Vec2::new(gradient.dot(t), gradient.dot(b)) * (0.145 * cover);
            let result = slope.extend(1.).normalize() * 0.5 + Vec3::splat(0.5);
            m.normal[j..j + 3].copy_from_slice(&result.to_array().map(byte));
            let rough = m.metallic_roughness[j + 1] as f32 / 255.;
            let satin = 0.355 + (rough - 0.38) * 0.19;
            let pigment = 0.735 - 0.088 * ridge;
            m.metallic_roughness[j + 1] = byte(satin + (pigment - satin) * cover);
            m.metallic_roughness[j + 2] = byte(0.82 - 0.79 * cover);
        });
    }
    // Two texels of chart guard band for bilinear filtering; never overwrite
    // a neighboring part, AO, or alpha, even when packed tightly.
    for _ in 0..2 {
        let mut next = vec![];
        for i in border {
            for (dx, dy) in [
                (0, -1),
                (-1, 0),
                (1, 0),
                (0, 1),
                (-1, -1),
                (-1, 1),
                (1, -1),
                (1, 1),
            ] {
                let (x, y) = (
                    (i % w).wrapping_add_signed(dx),
                    (i / w).wrapping_add_signed(dy),
                );
                if x >= w || y >= h {
                    continue;
                }
                let j = y * w + x;
                if !occupied[j] {
                    occupied[j] = true;
                    m.normal.copy_within(i * 4..i * 4 + 3, j * 4);
                    m.metallic_roughness
                        .copy_within(i * 4 + 1..i * 4 + 3, j * 4 + 1);
                    next.push(j);
                }
            }
        }
        border = next;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn filament_stays_longitudinal_and_rotates_with_the_brush() {
        let mut stroke = PaintStroke3D {
            layer: "dry".into(),
            brush: PaintBrush3D {
                radius_m: 0.005,
                opacity: 1.,
                hardness: 0.9,
                seed: 991,
                ..Default::default()
            },
            samples: [-0.02, 0.02]
                .map(|x| PaintSample3D {
                    position_m: Vec3::X * x,
                    normal: Some(Vec3::Z),
                    pressure: 1.,
                })
                .to_vec(),
        };
        let mut across = 0.;
        let mut along = 0.;
        for k in -15..15 {
            let p = Vec3::Y * (k as f32 * 0.0002);
            let sample = |point| relief(&stroke, point, Vec3::Z).unwrap().1;
            let base = sample(p);
            across += (sample(p + Vec3::Y * 0.0005) - base).powi(2);
            along += (sample(p + Vec3::X * 0.0005) - base).powi(2);
        }
        println!("directional taps: transverse={across:.6}, longitudinal={along:.6}");
        assert!(across > along * 25.);
        let p = Vec3::Y * 0.001;
        let (g0, h0, _) = relief(&stroke, p, Vec3::Z).unwrap();
        let rot = forge_core::Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
        for knot in &mut stroke.samples {
            knot.position_m = rot * knot.position_m;
        }
        let (g1, h1, _) = relief(&stroke, rot * p, Vec3::Z).unwrap();
        assert!((h0 - h1).abs() < 1e-5 && (g1 - rot * g0).length() < 1e-5);
    }
}
