//! Part-local decal projection for both fragment shading and texture baking.
//! Sample the original surface; never emit an offset or coplanar polygon.

use forge_core::{Aabb, DecalFace, DecalImage, DecalPattern, SurfaceDecal, Vec2, Vec3, Vec4};

fn unit_square(p: Vec2) -> bool {
    p.cmpge(Vec2::ZERO).all() && p.cmple(Vec2::ONE).all()
}

/// Returns normalized, bottom-left decal coordinates for an existing surface hit.
/// Pass *local* bounds, position and geometric normal of the target, even when
/// the part is parented. +Z is front with +X right and +Y up. UV projection
/// requires a mesh UV; planar projection rejects back/side faces and bevels.
/// Paint is clipped to the face AND the rotated footprint (no wraparound).
pub fn decal_uv(
    decal: &SurfaceDecal,
    bounds: Aabb,
    local_pos: Vec3,
    local_normal: Vec3,
    uv: Option<Vec2>,
) -> Option<Vec2> {
    use DecalFace::*;
    let face_uv = if decal.face == Uv {
        uv?
    } else {
        let (right, up) = match decal.face {
            PosX => (-Vec3::Z, Vec3::Y),
            NegX => (Vec3::Z, Vec3::Y),
            PosY => (Vec3::X, -Vec3::Z),
            NegY => (Vec3::X, Vec3::Z),
            PosZ => (Vec3::X, Vec3::Y),
            NegZ => (-Vec3::X, Vec3::Y),
            Uv => unreachable!(),
        };
        let dim = bounds.size();
        // The projection plane can have zero thickness and a non-zero
        // origin. Allow the error of interpolating three f32 positions.
        let margin = bounds.max.abs().max(bounds.min.abs()) * (8. * f32::EPSILON);
        if !local_pos.cmpge(bounds.min - margin).all()
            || !local_pos.cmple(bounds.max + margin).all()
        {
            return None;
        }
        let normal = local_normal.try_normalize()?;
        let facing = normal.dot(right.cross(up));
        // Exclude 45-degree chamfers even under small interpolation error.
        if facing <= std::f32::consts::FRAC_1_SQRT_2 + 1e-5 {
            return None;
        }
        let p = local_pos - bounds.center();
        let axis_uv = |axis: Vec3| p.dot(axis) / dim.dot(axis.abs()) + 0.5;
        Vec2::new(axis_uv(right), axis_uv(up))
    };
    let size = Vec2::from_array(decal.size);
    if !unit_square(face_uv) || !size.is_finite() || size.min_element() <= 0. {
        return None;
    }
    let delta = face_uv - Vec2::from_array(decal.center);
    let rotated = Vec2::from_angle(-decal.rotation_deg.to_radians()).rotate(delta);
    let local = rotated / size + Vec2::splat(0.5);
    unit_square(local).then_some(local)
}

fn line_distance(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let v = b - a;
    let t = ((p - a).dot(v) / v.length_squared()).clamp(0., 1.);
    (p - a - v * t).length()
}

/// Six branches; reflect into one half-sector to keep bilateral symmetry.
fn flake(p: Vec2) -> f32 {
    let sector = std::f32::consts::TAU / 6.;
    let angle = p.y.atan2(p.x);
    let mut q = Vec2::from_angle(angle - (angle / sector).round() * sector) * p.length();
    q.y = q.y.abs();
    let mut d = line_distance(q, Vec2::ZERO, Vec2::new(0.45, 0.));
    for base in [0.16, 0.29] {
        let a = Vec2::new(base, 0.);
        d = d.min(line_distance(q, a, a + Vec2::new(0.085, 0.11)));
    }
    (0.021 - d).mul_add(200., 0.5).clamp(0., 1.)
}

/// Inputs are bottom-left; stored PNG and stencil rows start at the top.
fn pixel(uv: Vec2, width: usize, height: usize) -> (usize, usize) {
    let x = (uv.x * width as f32) as usize;
    let y = ((1. - uv.y) * height as f32) as usize;
    (x.min(width - 1), y.min(height - 1))
}

fn from_srgb(v: u8) -> f32 {
    let x = v as f32 / 255.;
    if x <= 0.04045 {
        x / 12.92
    } else {
        ((x + 0.055) / 1.055).powf(2.4)
    }
}

// Interpolate linear premultiplied texels so hidden colors never bleed out.
fn texture(image: &DecalImage, uv: Vec2) -> Option<Vec4> {
    let w = image.width as usize;
    let h = image.height as usize;
    if w == 0 || h == 0 || w.checked_mul(h)?.checked_mul(4)? != image.rgba.len() {
        return None;
    }
    let dim = Vec2::new(w as f32, h as f32);
    let p =
        (Vec2::new(uv.x, 1. - uv.y) * dim - Vec2::splat(0.5)).clamp(Vec2::ZERO, dim - Vec2::ONE);
    let x = p.x as usize;
    let y = p.y as usize;
    let f = p - p.floor();
    let texel = |x: usize, y: usize| {
        let i = 4 * (y.min(h - 1) * w + x.min(w - 1));
        let c = &image.rgba[i..i + 4];
        let rgb = Vec3::new(from_srgb(c[0]), from_srgb(c[1]), from_srgb(c[2]));
        rgb.extend(1.) * (c[3] as f32 / 255.)
    };
    let row = |y| texel(x, y).lerp(texel(x + 1, y), f.x);
    let rgba = row(y).lerp(row(y + 1), f.y);
    (rgba.w > 0.).then(|| (rgba.truncate() / rgba.w).extend(rgba.w))
}

/// Straight-alpha linear RGBA at a point returned by [decal_uv]. Images must
/// be predecoded by the caller. Unavailable images and invalid samples are clear.
pub fn decal_sample(decal: &SurfaceDecal, uv: Vec2, image: Option<&DecalImage>) -> [f32; 4] {
    if !unit_square(uv) {
        return [0.; 4];
    }
    let p = uv - Vec2::splat(0.5);
    let mut color = Vec4::from_array(decal.color);
    let alpha = match decal.pattern {
        None => {
            return image
                .and_then(|im| texture(im, uv))
                .map_or([0.; 4], |v| (color * v).to_array());
        }
        Some(DecalPattern::Stripes) => ((uv.x * 7.).fract() < 0.5) as u8 as f32,
        Some(DecalPattern::Rings) => {
            let r = p.length();
            ((r * 10.).fract() >= 0.5 && r < 0.5) as u8 as f32
        }
        Some(DecalPattern::Snowflakes) => flake(p),
        Some(DecalPattern::Stencil) => {
            let h = decal.stencil.len();
            let w = decal.stencil.first().map_or(0, String::len);
            if w == 0 {
                return [0.; 4];
            }
            let (x, y) = pixel(uv, w, h);
            (decal.stencil[y].as_bytes().get(x) == Some(&b'#')) as u8 as f32
        }
    };
    color.w *= alpha;
    color.to_array()
}
