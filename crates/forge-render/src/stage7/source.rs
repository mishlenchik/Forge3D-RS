//! Two-sided ±X spatial rebake of the original diagnostic fixture's albedo
//! onto the new UVs. Preserve the donor eye/fins; no UV index correspondence.
//! This is a side-projection transfer, not an all-angle correspondence solver.
use super::*;
use crate::{paint, raster};
pub fn project_seed(
    raw: &Mesh,
    rest: &Mesh,
    src: &[u8],
    w: u32,
    h: u32,
    size: u32,
) -> Result<BakedPbr> {
    let valid = |m: &Mesh| {
        !m.positions.is_empty()
            && m.positions.len() == m.uvs.len()
            && m.positions.iter().all(|p| p.is_finite())
            && m.uvs
                .iter()
                .all(|uv| uv.is_finite() && uv.min_element() >= 0. && uv.max_element() <= 1.)
            && m.faces
                .iter()
                .flatten()
                .all(|&n| (n as usize) < m.positions.len())
    };
    if !valid(raw)
        || !valid(rest)
        || ![w, h, size].into_iter().all(|v| (16..=4096).contains(&v))
        || src.len() != w as usize * h as usize * 4
    {
        return Err(ForgeError("source transfer dimensions or mesh".into()));
    }
    let bounds = raw.bounds().unwrap();
    if bounds.size().min_element() < 1e-6 {
        return Err(ForgeError("empty relief".into()));
    }
    let side = |p: Vec3| {
        let uv = (p - bounds.min) / bounds.size();
        Vec3::new(uv.z * 2047., uv.y * 1023., p.x - bounds.center().x)
    };
    let mut depth = vec![f32::NEG_INFINITY; 2048 * 1024 * 2];
    let mut donor = vec![[0u8; 4]; depth.len()];
    for tri in raw.triangles() {
        let t = tri.map(|i| side(raw.positions[i as usize]));
        let u = tri.map(|i| raw.uvs[i as usize]);
        let z = Vec3::from_array(t.map(|p| p.z));
        raster::triangle(t, 2048, 1024, |i, q, _| {
            let d = z.dot(q);
            let j = i + if d < 0. { 2048 * 1024 } else { 0 };
            if depth[j] >= d.abs() {
                return;
            }
            depth[j] = d.abs();
            let uv = u[0] * q.x + u[1] * q.y + u[2] * q.z;
            let ix = ((uv.x * w as f32) as u32).min(w - 1);
            let iy = ((uv.y * h as f32) as u32).min(h - 1);
            let k = (ix + w * iy) as usize * 4;
            donor[j].copy_from_slice(&src[k..k + 4]);
        });
    }
    let s = size as usize;
    let pixels = s * s;
    let mut maps = BakedPbr {
        width: size,
        height: size,
        base_color: [36, 64, 87, 255].repeat(pixels),
        metallic_roughness: [255, 117, 79, 255].repeat(pixels),
        ao: [255; 4].repeat(pixels),
        normal: [128, 128, 255, 255].repeat(pixels),
        ..Default::default()
    };
    let mut coverage = vec![false; pixels];
    for tri in rest.triangles() {
        let t = tri.map(|i| (rest.uvs[i as usize] * size as f32).extend(0.));
        let v = tri.map(|i| rest.positions[i as usize]);
        raster::triangle(t, s, s, |i, q, _| {
            let pos = v[0] * q.x + v[1] * q.y + v[2] * q.z;
            let p = side(pos);
            let x = p.x.clamp(1., 2046.) as usize;
            let y = p.y.clamp(1., 1022.) as usize;
            let j = x + y * 2048 + if p.z < 0. { 2048 * 1024 } else { 0 };
            let sample = donor[j];
            let l = if !depth[j].is_finite() {
                0.32
            } else {
                paint::linear(&sample)
                    .truncate()
                    .dot(Vec3::new(0.21, 0.72, 0.07))
            };
            let v = ((pos.y - 0.03) / 0.18).clamp(0., 1.);
            let pigment = Vec3::new(0.55, 0.71, 0.88).lerp(Vec3::new(0.035, 0.15, 0.31), v)
                * l.powf(0.76)
                * 1.25;
            let color = paint::encode(pigment.extend(1.));
            let offset = i * 4;
            coverage[i] = true;
            maps.base_color[offset..offset + 4].copy_from_slice(&color);
            maps.metallic_roughness[offset + 1] = (103. + l * 39.) as u8;
            maps.ao[offset..offset + 3].fill((208. + 47. * l.min(1.)) as u8);
        });
    }
    // Tangent-space micro-normal from finite differences of transferred scale relief.
    for i in s..pixels - s {
        if !coverage[i] || i % s == 0 || i % s == s - 1 {
            continue;
        }
        let height =
            |j: usize| maps.base_color[4 * if coverage[j] { j } else { i } + 1] as f32 / 255.;
        let normal = Vec3::new(
            (height(i - 1) - height(i + 1)) * 0.67,
            (height(i - s) - height(i + s)) * 0.67,
            1.,
        )
        .normalize();
        maps.normal[i * 4..i * 4 + 3]
            .copy_from_slice(&normal.to_array().map(|x| (127.5 + 127.5 * x).round() as u8));
    }
    for _ in 0..2 {
        let prev = coverage.clone();
        for i in s..pixels - s {
            if !prev[i] && i % s != 0 && i % s != s - 1 {
                if let Some(j) = [i - 1, i + 1, i + s, i - s].into_iter().find(|&j| prev[j]) {
                    coverage[i] = true;
                    for map in [
                        &mut maps.base_color,
                        &mut maps.normal,
                        &mut maps.ao,
                        &mut maps.metallic_roughness,
                    ] {
                        map.copy_within(j * 4..j * 4 + 4, i * 4)
                    }
                }
            }
        }
    }
    Ok(maps)
}
