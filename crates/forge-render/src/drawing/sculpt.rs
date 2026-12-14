//! Macro comparison layout and overlays; no viewport or GUI required.
use super::*;
use crate::RenderOptions;
use forge_core::{Aabb, Axis3, SculptOverlays, SculptRenderStyle};

impl Canvas {
    /// Project measured world-space geometry through the exact camera used
    /// for this panel, not a second best-fit transform. Hidden contours are
    /// intentionally visible (X-ray inspection).
    pub(super) fn overlay(
        &mut self,
        model: &Model,
        frame: &Frame,
        overlay: &SculptOverlays,
        origin: Vec2,
        u: f32,
    ) {
        let project = |p| origin + frame.camera.project(p).truncate();
        if let Some(axis) = overlay.symmetry_axis {
            let i = match axis {
                Axis3::X => 0,
                Axis3::Y => 1,
                Axis3::Z => 2,
            };
            let b = model.bounds;
            let slice = (overlay.symmetry_offset - model.origin[i]) / model.scale;
            if slice >= b.min[i] - 1e-6 && slice <= b.max[i] + 1e-6 {
                let mut points = [Vec2::ZERO; 4];
                for (j, (x, y)) in [(false, false), (true, false), (true, true), (false, true)]
                    .into_iter()
                    .enumerate()
                {
                    let mut p = b.min;
                    p[i] = slice;
                    if x {
                        p[(i + 1) % 3] = b.max[(i + 1) % 3];
                    }
                    if y {
                        p[(i + 2) % 3] = b.max[(i + 2) % 3];
                    }
                    points[j] = project(p);
                }
                let ink = [104, 177, 249];
                // A translucent plane, bounded by four dashed projected edges.
                let lo = points.iter().copied().reduce(Vec2::min).unwrap_or_default();
                let hi = points.iter().copied().reduce(Vec2::max).unwrap_or_default();
                let area = (points[1] - points[0]).perp_dot(points[3] - points[0]);
                if area.abs() > 1.0 {
                    for y in lo.y.floor() as i32..hi.y.ceil() as i32 {
                        for x in lo.x.floor() as i32..hi.x.ceil() as i32 {
                            let test = Vec2::new(x as f32, y as f32);
                            if (0..4).all(|i| {
                                (points[(i + 1) % 4] - points[i]).perp_dot(test - points[i]) * area
                                    >= 0.
                            }) {
                                self.mix(x, y, ink, 0.066);
                            }
                        }
                    }
                }
                for i in 0..4 {
                    let a = points[i];
                    let b = points[(i + 1) % 4];
                    let n = (a.distance(b) / (u * 0.83)).ceil() as usize;
                    for j in 0..n {
                        self.line(
                            a.lerp(b, j as f32 / n as f32),
                            a.lerp(b, (j as f32 + 0.62) / n as f32),
                            (u * 0.114).max(1.1),
                            ink,
                        );
                    }
                }
            }
        }
        for path in &overlay.cross_sections {
            for pair in path.windows(2) {
                let a = model.normalize(pair[0]);
                let b = model.normalize(pair[1]);
                // Sections are intersections with this model. Skip invalid
                // external segments rather than projecting across the eye.
                let inside = |p: Vec3| {
                    p.cmpge(model.bounds.min - Vec3::splat(1e-4)).all()
                        && p.cmple(model.bounds.max + Vec3::splat(1e-4)).all()
                };
                if !inside(a) || !inside(b) {
                    continue;
                }
                self.line(project(a), project(b), (u * 0.18).max(1.3), BLACK);
                self.line(project(a), project(b), (u * 0.095).max(0.9), [255, 155, 60]);
            }
        }
    }

    fn focus_ticks(&mut self, origin: Vec2, frame: &Frame, u: f32) {
        for x in [-1., 1.] {
            for y in [-1., 1.] {
                let p = origin
                    + Vec2::new(
                        if x < 0. { frame.low.x } else { frame.high.x },
                        if y < 0. { frame.low.y } else { frame.high.y },
                    );
                let width = (0.09 * u).max(1.);
                self.line(p, p - Vec2::X * (x * u * 0.72), width, WHITE);
                self.line(p, p - Vec2::Y * (y * u * 0.72), width, WHITE);
            }
        }
    }
}

pub(crate) fn macro_sheet(
    after: &Model,
    before: Option<&Model>,
    target: Aabb,
    style: SculptRenderStyle,
    options: &RenderOptions,
    studio: &mut Studio,
) -> Result<Vec<u8>> {
    let width = options.width as usize;
    let height = options.height as usize;
    let font = FontRef::try_from_slice(include_bytes!("../../assets/LiberationSans-Bold.ttf"))
        .map_err(|e| ForgeError(e.to_string()))?;
    let mut canvas = Canvas {
        pixels: vec![0; width * height * 3],
        width,
        height,
        font,
    };
    let w = width as f32;
    let h = height as f32;
    let u = (w / 80.).min(h / 43.).max(9.);
    canvas.rect(Vec2::ZERO, Vec2::new(w, h), BLACK);
    let pad = 1.28 * u;
    let top = (3.65 * u).round() as usize;
    let bottom = (3.1 * u).round() as usize;
    let fh = height - top - bottom;
    let gap = (u * 0.165).ceil() as usize;
    let fw = if before.is_some() {
        (width - gap) / 2
    } else {
        width
    };
    let title = match style {
        SculptRenderStyle::AgxPbr => "AgX PBR",
        SculptRenderStyle::MatcapTerracottaClay => "MatCap Terracotta Clay",
        SculptRenderStyle::CurvatureThicknessHeatmap => "Curvature & Thickness",
    };
    let head = Vec2::new(pad, top as f32 * 0.64);
    canvas.label(head, "FORGE", u * 1.42, WHITE);
    let brand = canvas.measure("FORGE", u * 1.42);
    canvas.label(head + Vec2::X * (brand + u * 0.15), "3D", u * 1.42, ACCENT);
    let right = w - pad - canvas.measure(title, u * 1.22);
    canvas.label(Vec2::new(right, head.y), title, u * 1.22, WHITE);
    let name = canvas.fit(&after.scene.name, u * 1.08, right - pad - brand - u * 4.);
    canvas.label(head + Vec2::X * (brand + u * 3.1), &name, u * 1.08, GREY);
    let mut scale = 0.;
    for (model, x, caption) in [
        (before, 0, "BEFORE"),
        (
            Some(after),
            width - fw,
            if before.is_some() {
                "AFTER"
            } else {
                "CLOSE-UP"
            },
        ),
    ] {
        let Some(model) = model else {
            continue;
        };
        let frame = raster::macro_frame(model, target, style, fw, fh, studio);
        for (row, src) in frame.rgb.chunks_exact(fw * 3).enumerate() {
            let start = ((top + row) * width + x) * 3;
            canvas.pixels[start..start + fw * 3].copy_from_slice(src);
        }
        let origin = Vec2::new(x as f32, top as f32);
        canvas.focus_ticks(origin, &frame, u);
        let start = origin + Vec2::new(pad, u * 2.);
        // A close crop can extend underneath the legend.
        canvas.rect(
            start - Vec2::new(0.48, 1.15) * u,
            Vec2::new(canvas.measure(caption, 1.09 * u) + 1.78 * u, 1.61 * u),
            BLACK,
        );
        canvas.rect(
            start - Vec2::new(0., 0.72 * u),
            Vec2::new(0.24 * u, 0.75 * u),
            if caption == "BEFORE" { GREY } else { ACCENT },
        );
        canvas.label(start + Vec2::X * (0.78 * u), caption, u * 1.09, WHITE);
        scale = frame.camera.scale / after.scale;
    }
    // An orthographic world-space scale bar, identical for both panels.
    let bar = fw as f32 * 0.16;
    let unit = 10f32.powf((bar / scale).log10().floor());
    let length = [5., 2., 1.]
        .into_iter()
        .map(|v| v * unit)
        .find(|&m| m * scale <= bar)
        .unwrap_or(unit);
    let p = Vec2::new(pad, h - bottom as f32 * 0.52);
    let q = p + Vec2::X * scale * length;
    canvas.line(p, q, (u * 0.084).max(1.), WHITE);
    for a in [p, q] {
        canvas.line(
            a - Vec2::Y * u * 0.25,
            a + Vec2::Y * u * 0.25,
            (u * 0.084).max(1.),
            WHITE,
        );
    }
    canvas.label(q + Vec2::new(0.67, 0.32) * u, &metric(length), u, WHITE);
    if style == SculptRenderStyle::CurvatureThicknessHeatmap {
        let mut x = w - pad;
        for (text, ink) in [
            ("Thin ≤ 2 mm · view rays", [255, 68, 70]),
            ("Ridge", [255, 177, 45]),
            ("Crease", [70, 132, 255]),
        ] {
            x -= canvas.measure(text, u * 0.93);
            canvas.label(Vec2::new(x, p.y + 0.31 * u), text, u * 0.93, WHITE);
            canvas.dot(Vec2::new(x - 0.68 * u, p.y), u * 0.28, ink);
            x -= 2.2 * u;
        }
    } else {
        let extent = target.size() * after.scale;
        let text = format!(
            "XYZ    {}    ×    {}    ×    {}",
            metric(extent.x),
            metric(extent.y),
            metric(extent.z)
        );
        let text = canvas.fit(&text, u * 0.94, w * 0.60);
        canvas.label(
            Vec2::new(w - pad - canvas.measure(&text, u * 0.94), p.y + 0.3 * u),
            &text,
            u * 0.94,
            GREY,
        );
    }
    Ok(canvas.pixels)
}
