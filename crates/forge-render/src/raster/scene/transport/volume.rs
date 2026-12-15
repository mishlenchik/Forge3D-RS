//! A bounded world-space radiance volume supplies a one-bounce estimate
//! outside the camera frustum. The normalized longest scene dimension is 1.
//! Triangles deposit their projected area, not one unit per face, so
//! retessellating a planar wall does not make it brighter.
use super::*;

pub(super) const SIDE: usize = 48;
const CELLS: usize = SIDE * SIDE * SIDE;
const SAMPLE_BUDGET: usize = 8_000_000;

#[derive(Clone, Copy, Default)]
struct SurfaceSum {
    albedo: Vec3,
    emission: Vec3,
    normal: Vec3,
    weight: f32,
    opacity: f32,
}

pub(super) fn index(p: Vec3) -> Option<usize> {
    let coord = (p + Vec3::splat(0.5)) * SIDE as f32;
    if coord.min_element() < 0. || coord.max_element() >= SIDE as f32 {
        return None;
    }
    let [x, y, z] = coord.as_uvec3().to_array();
    Some(x as usize + SIDE * (y as usize + SIDE * z as usize))
}

fn midpoint(i: usize) -> Vec3 {
    let [x, y, z] = [i % SIDE, (i / SIDE) % SIDE, i / (SIDE * SIDE)];
    (Vec3::new(x as f32, y as f32, z as f32) + Vec3::splat(0.5)) / SIDE as f32 - Vec3::splat(0.5)
}

fn inject(s: &SurfaceSum, pos: Vec3, lighting: &Lighting) -> Vec4 {
    if s.weight <= 0. {
        return Vec4::ZERO;
    }
    let normal = s.normal.normalize_or_zero();
    let p = pos * lighting.scale + lighting.origin;
    let mut irradiance = Vec3::from_array(lighting.env.sky_color) * (0.36 + 0.32 * normal.y);
    if lighting.maps.is_empty() {
        irradiance += Vec3::new(1., 0.94, 0.87) * normal.dot(Vec3::new(-0.4, 0.8, 0.45)).max(0.);
    }
    for light in &lighting.maps {
        if let Some((to, energy)) = light.incident(p) {
            let cosine = normal.dot(to).max(0.);
            if cosine > 0. {
                let visibility = light.visibility(pos + normal * (0.5 / SIDE as f32), normal, to);
                irradiance += energy * (visibility * cosine * std::f32::consts::FRAC_1_PI);
            }
        }
    }
    // Sub-voxel emitters keep their covered area. White walls and dense
    // clumps fill a cell at most once, even where many parts intersect.
    let opacity = s.opacity.clamp(0., 1.);
    ((s.emission + s.albedo * irradiance) / s.weight)
        .clamp(Vec3::ZERO, Vec3::splat(64.))
        .extend(opacity)
}

pub(super) fn voxelize(model: &Model, lighting: &Lighting) -> Vec<Vec4> {
    let mut cells = vec![SurfaceSum::default(); CELLS];
    let faces = model
        .parts
        .iter()
        .map(|p| p.faces.len())
        .sum::<usize>()
        .max(1);
    // Every triangle is visited; only the subdivision rate is budgeted.
    let max_divs = ((SAMPLE_BUDGET as f32 / faces as f32).sqrt() as usize).clamp(1, SIDE * 2);
    for part in &model.parts {
        let m = part.material;
        let albedo = rgb(m.base_color) * (1. - m.metallic);
        let emission = Vec3::from_array(m.emissive);
        let opacity = (1. - m.transmission) * m.base_color[3];
        for face in &part.faces {
            let [a, b, c] = face.map(|i| part.pos[i]);
            let e = (b - a).cross(c - a);
            let area = e.length() * 0.5 * (SIDE * SIDE) as f32;
            if area <= 1e-9 {
                continue;
            }
            let normal = e.normalize_or_zero() * if part.mirrored { -1. } else { 1. };
            let longest = (a - b)
                .abs()
                .max((a - c).abs())
                .max((c - b).abs())
                .max_element();
            let divs = ((longest * SIDE as f32 * 1.5).ceil() as usize).clamp(1, max_divs);
            let weight = area / (divs * divs) as f32;
            let mut deposit = |p: Vec3| {
                // Include the positive boundary of the model AABB in its final cell.
                let Some(i) = index(p.clamp(Vec3::splat(-0.5), Vec3::splat(0.49999994))) else {
                    return;
                };
                let cell = &mut cells[i];
                cell.albedo += albedo * weight;
                cell.emission += emission * weight;
                cell.opacity += opacity * weight;
                cell.normal += normal * weight;
                cell.weight += weight;
            };
            if divs == 1 {
                deposit((a + b + c) / 3.);
            } else {
                let u = (b - a) / divs as f32;
                let v = (c - a) / divs as f32;
                let third = (u + v) / 3.;
                // Centroids of a uniform triangular lattice (including inverted cells).
                for y in 0..divs {
                    for x in 0..divs - y {
                        let q = a + u * x as f32 + v * y as f32;
                        deposit(q + third);
                        if x + y + 1 < divs {
                            deposit(q + third * 2.);
                        }
                    }
                }
            }
        }
    }
    cells
        .iter()
        .enumerate()
        .map(|(i, s)| inject(s, midpoint(i), lighting))
        .collect()
}

/// Front-to-back transmittance along a short cone centreline. The first
/// voxel is skipped for self-occlusion; small partial cells transmit light.
pub(super) fn trace(volume: &[Vec4], pos: Vec3, direction: Vec3) -> Vec4 {
    let mut light = Vec3::ZERO;
    let mut transmittance = 1.;
    for step in 0..18 {
        let distance = (step as f32 + 1.5) / SIDE as f32;
        let Some(i) = index(pos + direction * distance) else {
            break;
        };
        let cell = volume[i];
        let weight = cell.w * transmittance;
        light += cell.truncate() * weight;
        transmittance -= weight;
        if transmittance < 0.01 {
            break;
        }
    }
    light.extend(1. - transmittance)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn first_opaque_cell_blocks_far_emitters_but_thin_cells_transmit() {
        let mut field = vec![Vec4::ZERO; CELLS];
        let near = index(Vec3::X * (2.5 / SIDE as f32)).unwrap();
        let far = index(Vec3::X * (6.5 / SIDE as f32)).unwrap();
        field[far] = Vec3::X.extend(1.);
        assert_eq!(trace(&field, Vec3::ZERO, Vec3::X), Vec3::X.extend(1.));
        field[near] = Vec3::Y.extend(0.25);
        assert_eq!(
            trace(&field, Vec3::ZERO, Vec3::X),
            Vec4::new(0.75, 0.25, 0., 1.)
        );
        field[near].w = 1.;
        assert_eq!(trace(&field, Vec3::ZERO, Vec3::X), Vec3::Y.extend(1.));
        assert_eq!(trace(&field, Vec3::ZERO, Vec3::NEG_X), Vec4::ZERO);
    }
}
