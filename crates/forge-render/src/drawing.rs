pub(crate) mod motion;
mod sculpt;
mod skin;
use crate::{
    mesh::Model,
    raster::{self, Frame, View},
    studio::Studio,
};
use ab_glyph::{point, Font, FontRef, PxScale, ScaleFont};
use forge_core::{ForgeError, Result, Vec2, Vec3};
pub(crate) use sculpt::macro_sheet;
pub(crate) use skin::skin_sheet;

type Ink = [u8; 3];
const WHITE: Ink = [242, 246, 250];
const GREY: Ink = [162, 176, 191];
const BLACK: Ink = [21, 25, 31];
const DIM: Ink = [67, 82, 98];
const ACCENT: Ink = [255, 115, 65];

/// Top-left origin, RGB, sRGB; text baselines pass through y.
struct Canvas {
    pixels: Vec<u8>,
    width: usize,
    height: usize,
    font: FontRef<'static>,
}

impl Canvas {
    fn mix(&mut self, x: i32, y: i32, c: Ink, a: f32) {
        if x < 0 || x >= self.width as i32 || y < 0 || y >= self.height as i32 {
            return;
        }
        let i = (y as usize * self.width + x as usize) * 3;
        for (p, v) in self.pixels[i..i + 3].iter_mut().zip(c) {
            *p = (*p as f32 + (v as f32 - *p as f32) * a + 0.5) as u8;
        }
    }
    fn rect(&mut self, p: Vec2, size: Vec2, c: Ink) {
        for y in p.y.round() as i32..(p.y + size.y).round() as i32 {
            for x in p.x.round() as i32..(p.x + size.x).round() as i32 {
                self.mix(x, y, c, 1.);
            }
        }
    }
    fn line(&mut self, a: Vec2, b: Vec2, w: f32, ink: Ink) {
        let d = b - a;
        let steps = d.abs().max_element().ceil().max(1.) as i32;
        let r = w * 0.5;
        let offset = r.ceil() as i32 + 1;
        // Scan a narrow band along the major axis, not the full bounding box.
        let vertical = d.y.abs() > d.x.abs();
        for i in -offset..=steps + offset {
            let q = a + d * (i as f32 / steps as f32);
            for j in -offset * 2..=offset * 2 {
                let p = (q + if vertical { Vec2::X } else { Vec2::Y } * j as f32).round();
                let t = ((p - a).dot(d) / d.length_squared().max(1e-9)).clamp(0., 1.);
                let alpha = (r + 0.5 - p.distance(a + d * t)).clamp(0., 1.);
                if alpha > 0.0 {
                    self.mix(p.x as i32, p.y as i32, ink, alpha);
                }
            }
        }
    }
    fn dot(&mut self, p: Vec2, r: f32, ink: Ink) {
        let pad = r.ceil() as i32 + 1;
        for y in p.y as i32 - pad..=p.y as i32 + pad {
            for x in p.x as i32 - pad..=p.x as i32 + pad {
                let a = (r + 0.5 - p.distance(Vec2::new(x as f32, y as f32))).clamp(0., 1.);
                self.mix(x, y, ink, a);
            }
        }
    }
    fn measure(&self, s: &str, size: f32) -> f32 {
        let f = self.font.as_scaled(PxScale::from(size));
        s.chars().map(|c| f.h_advance(f.glyph_id(c))).sum()
    }
    fn fit(&self, s: &str, size: f32, max: f32) -> String {
        let f = self.font.as_scaled(PxScale::from(size));
        let mut out = String::new();
        let mut used = 0.;
        for c in s.chars().filter(|c| !c.is_control()) {
            used += f.h_advance(f.glyph_id(c));
            if used > max {
                while !out.is_empty() && self.measure(&out, size) + self.measure("…", size) > max
                {
                    out.pop();
                }
                out.push('…');
                break;
            }
            out.push(c);
        }
        out
    }
    fn label(&mut self, p: Vec2, s: &str, size: f32, ink: Ink) {
        let mut x = p.x;
        for c in s.chars() {
            let font = self.font.as_scaled(PxScale::from(size));
            let mut glyph = font.scaled_glyph(c);
            glyph.position = point(x, p.y);
            x += font.h_advance(glyph.id);
            if let Some(outline) = self.font.outline_glyph(glyph) {
                let min = outline.px_bounds().min;
                outline.draw(|x, y, a| {
                    self.mix(min.x as i32 + x as i32, min.y as i32 + y as i32, ink, a)
                });
            }
        }
    }

    fn axes(&mut self, p: Vec2, view: View, u: f32) {
        let rays = view.axes();
        let cols = if view.ortho() {
            [[182, 44, 42], [25, 121, 77], [32, 91, 203]]
        } else {
            [[255, 113, 96], [80, 208, 140], [110, 172, 255]]
        };
        for i in 0..3 {
            let ray = rays[i];
            let end = p + ray * (2.1 * u);
            let tip = if ray == Vec2::ZERO {
                self.dot(p, u * 0.36, cols[i]);
                self.dot(p, u * 0.21, WHITE);
                p + Vec2::new(if i == 2 { -0.8 } else { 0.8 }, 0.64) * u
            } else {
                self.line(p, end, (u * 0.145).max(1.), cols[i]);
                self.dot(end, u * 0.19, cols[i]);
                end + ray.normalize() * u * 0.72
            };
            self.label(
                tip + Vec2::new(-0.32, 0.34) * u,
                ["X", "Y", "Z"][i],
                u * 1.06,
                cols[i],
            );
        }
        self.dot(p, u * 0.16, if view.ortho() { BLACK } else { WHITE });
    }

    fn dimensions(
        &mut self,
        frame: &Frame,
        origin: Vec2,
        span: Vec2,
        size: Vec3,
        view: View,
        u: f32,
    ) {
        let a = origin + frame.low;
        let b = origin + frame.high;
        let x = b.x + span.x * 0.024;
        let y = b.y + span.y * 0.054;
        let thin = (u * 0.055).max(0.9);
        let tick = u * 0.31;
        for q in [a.x, b.x] {
            self.line(
                Vec2::new(q, b.y + u * 0.24),
                Vec2::new(q, y + tick),
                thin,
                GREY,
            );
            self.line(
                Vec2::new(q - tick, y + tick),
                Vec2::new(q + tick, y - tick),
                thin * 1.4,
                BLACK,
            );
        }
        for q in [a.y, b.y] {
            self.line(
                Vec2::new(b.x + u * 0.24, q),
                Vec2::new(x + tick, q),
                thin,
                GREY,
            );
            self.line(
                Vec2::new(x + tick, q - tick),
                Vec2::new(x - tick, q + tick),
                thin * 1.4,
                BLACK,
            );
        }
        self.line(Vec2::new(a.x, y), Vec2::new(b.x, y), thin, DIM);
        self.line(Vec2::new(x, a.y), Vec2::new(x, b.y), thin, DIM);
        let unit = if view == View::Front { size.x } else { size.z };
        let bottom = metric(unit);
        let right = metric(size.y);
        self.label(
            Vec2::new((a.x + b.x - self.measure(&bottom, u)) * 0.5, y + u * 1.14),
            &bottom,
            u,
            DIM,
        );
        let font = u.min((origin.x + span.x - x - 0.8 * u) / self.measure(&right, 1.0));
        self.label(
            Vec2::new(x + 0.48 * u, (a.y + b.y) * 0.5 + 0.3 * font),
            &right,
            font,
            DIM,
        );
    }

    fn callouts(&mut self, frame: &Frame, model: &Model, origin: Vec2, span: Vec2, u: f32) {
        // Normalise and deduplicate before spacing the leader rows.
        let mut seen = std::collections::HashSet::new();
        let candidates: Vec<_> = frame
            .anchors
            .iter()
            .copied()
            .filter(|(i, p)| {
                p.y > span.y * 0.13
                    && p.y < span.y * 0.90
                    && p.x < span.x * 0.73
                    && seen.insert(
                        model.parts[*i]
                            .label
                            .split_whitespace()
                            .collect::<Vec<_>>()
                            .join(" ")
                            .to_lowercase(),
                    )
            })
            .collect();
        let x = origin.x + span.x * 0.748;
        let available = span.x * 0.232;
        for (index, point) in leader_rows(&candidates, u * 1.31) {
            let tail = Vec2::new(x - 0.39 * u, origin.y + point.y);
            let anchor = origin + point;
            let text = model.parts[index].label.trim();
            let font = (available / self.measure(text, 1.).max(0.01)).min(u * 1.03);
            let mut lines = vec![text];
            let mut size = font;
            if font < u * 0.88 {
                let split = text
                    .match_indices(char::is_whitespace)
                    .map(|(i, _)| i)
                    .min_by_key(|i| i.abs_diff(text.len() / 2));
                if let Some(idx) = split {
                    lines = vec![text[..idx].trim_end(), text[idx..].trim_start()];
                    let longest = lines
                        .iter()
                        .map(|s| self.measure(s, 1.))
                        .fold(0.01, f32::max);
                    size = (available / longest).min(u * 0.97);
                }
            }
            if size < u * 0.65 {
                continue;
            }
            self.line(anchor, tail, (u * 0.065).max(0.86), GREY);
            self.dot(anchor, (u * 0.25).max(2.), BLACK);
            self.dot(anchor, (u * 0.162).max(1.3), ACCENT);
            let first = tail.y + size * (0.33 - 0.52 * (lines.len() - 1) as f32);
            for (row, line) in lines.iter().enumerate() {
                let pos = Vec2::new(x, first + size * row as f32 * 1.04);
                self.label(pos + Vec2::splat(0.9), line, size, BLACK);
                self.label(pos, line, size, WHITE);
            }
        }
    }

    fn annotate(
        &mut self,
        frame: &Frame,
        model: &Model,
        origin: Vec2,
        span: Vec2,
        view: View,
        u: f32,
    ) {
        let (number, title, caption) = match view {
            View::Hero => ("01", "Studio", "PBR   /   AgX"),
            View::Front => ("02", "Front", "ORTHO   /   +Z"),
            View::Side => ("03", "Side", "ORTHO   /   +X"),
            View::Normals => ("04", "Topology", "WIRE   /   WEIGHTED NORMALS   /   CAVITY"),
        };
        let fg = if view.ortho() { BLACK } else { WHITE };
        let sub = if view.ortho() { DIM } else { WHITE };
        let accent = if view.ortho() { [188, 57, 22] } else { ACCENT };
        let base = origin + Vec2::new(span.x * 0.031, span.y * 0.080);
        self.label(base, number, u * 1.13, accent);
        self.label(base + Vec2::X * (1.92 * u), title, u * 1.58, fg);
        self.label(
            Vec2::new(
                origin.x + span.x * 0.969 - self.measure(caption, u * 0.86),
                base.y,
            ),
            caption,
            u * 0.86,
            sub,
        );
        if frame.viewport {
            let axes = origin + Vec2::new((span.x * 0.073).max(u * 3.8), span.y - u * 2.31);
            self.axes(axes, view, u);
        }
        if view.ortho() {
            self.dimensions(frame, origin, span, model.size, view, u);
        }
        if view == View::Hero && frame.viewport {
            self.callouts(frame, model, origin, span, u);
        }
        if view == View::Normals {
            let legend = "RGB   =   XYZ";
            self.label(
                origin + span
                    - Vec2::new(span.x * 0.031 + self.measure(legend, u * 0.83), u * 1.14),
                legend,
                u * 0.83,
                GREY,
            );
        }
    }
}

/// Keep leaders horizontal and at their real surface height. Thin out
/// crowded rows before sampling, so small fasteners cannot swamp the view.
fn leader_rows(anchors: &[(usize, Vec2)], u: f32) -> Vec<(usize, Vec2)> {
    let mut rows = anchors.to_vec();
    rows.sort_by(|a, b| {
        a.1.y
            .total_cmp(&b.1.y)
            .then_with(|| b.1.x.total_cmp(&a.1.x))
    });
    let mut next = f32::NEG_INFINITY;
    rows.retain(|(_, p)| {
        if p.y < next {
            return false;
        }
        next = p.y + 1.65 * u;
        true
    });
    if rows.len() <= 9 {
        return rows;
    }
    (0..9).map(|i| rows[i * (rows.len() - 1) / 8]).collect()
}

#[cfg(test)]
#[test]
fn leaders_remain_separated_at_real_anchor_heights() {
    let anchors: Vec<_> = (0..60)
        .rev()
        .map(|i| (i, Vec2::new(i as f32, (i / 2) as f32 * 9.)))
        .collect();
    let rows = leader_rows(&anchors, 10.);
    assert_eq!(rows.len(), 9);
    assert!(rows
        .windows(2)
        .all(|pair| pair[1].1.y - pair[0].1.y >= 16.5));
    assert!(rows.iter().all(|row| anchors.contains(row)));
}

fn metric(value: f32) -> String {
    if value >= 1.0 {
        format!("{value:.3} m")
    } else if value > 0.0 && value < 0.001 {
        format!("{:.1} µm", value * 1e6)
    } else {
        let mm = value * 1000.0;
        if (mm - mm.round()).abs() < 0.0008 {
            format!("{mm:.0} mm")
        } else {
            format!("{mm:.2} mm")
        }
    }
}

pub fn sheet(
    model: &Model,
    width: usize,
    height: usize,
    studio: &mut Studio,
    overlays: Option<&forge_core::SculptOverlays>,
) -> Result<Vec<u8>> {
    let font = FontRef::try_from_slice(include_bytes!("../assets/LiberationSans-Bold.ttf"))
        .map_err(|e| ForgeError(e.to_string()))?;
    let mut canvas = Canvas {
        pixels: vec![0; width * height * 3],
        width,
        height,
        font,
    };
    let screen = Vec2::new(width as f32, height as f32);
    canvas.rect(Vec2::ZERO, screen, BLACK);
    let u = (screen.x / 105.0).min(screen.y / 76.0).max(8.5);
    let gap = (u * 0.155).round() as usize;
    let top = (u * 4.6).round() as usize;
    let base = Vec2::new(1.48 * u, top as f32 * 0.635);
    canvas.label(base, "FORGE", u * 1.5, WHITE);
    let brand = canvas.measure("FORGE", u * 1.5);
    canvas.label(base + Vec2::X * (brand + u * 0.15), "3D", u * 1.5, ACCENT);
    let scene_start = base + Vec2::X * (brand + 3.75 * u);
    canvas.line(
        scene_start - Vec2::new(1.12, 1.2) * u,
        scene_start + Vec2::new(-1.12, 0.23) * u,
        (u * 0.05).max(1.),
        DIM,
    );
    let counts = format!(
        "{} {}     /     {} TRIANGLES",
        model.parts.len(),
        if model.parts.len() == 1 {
            "PART"
        } else {
            "PARTS"
        },
        model.scene.triangle_count()
    );
    let stats = screen.x - 1.48 * u - canvas.measure(&counts, u * 0.98);
    let name = if model.scene.name.is_empty() {
        "Untitled assembly"
    } else {
        &model.scene.name
    };
    let name = canvas.fit(name, 1.34 * u, stats - scene_start.x - u);
    canvas.label(scene_start, &name, u * 1.34, WHITE);
    canvas.label(Vec2::new(stats, base.y), &counts, u * 0.98, GREY);
    let w = (width - gap) / 2;
    let h = (height - top - gap) / 2;
    for (view, x, y) in [
        (View::Hero, 0, top),
        (View::Front, w + gap, top),
        (View::Side, 0, top + h + gap),
        (View::Normals, w + gap, top + h + gap),
    ] {
        let fw = if x == 0 { w } else { width - x };
        let fh = if y == top { h } else { height - y };
        let frame = if view == View::Hero && raster::scene::authored(model.scene) {
            raster::scene::draw(model, fw, fh, studio, None, overlays.is_some())?
        } else {
            raster::frame(model, view, fw, fh, studio, overlays.is_some())
        };
        for (j, row) in frame.rgb.chunks_exact(fw * 3).enumerate() {
            let p = ((j + y) * width + x) * 3;
            canvas.pixels[p..p + row.len()].copy_from_slice(row);
        }
        if let Some(guides) = overlays {
            canvas.overlay(model, &frame, guides, Vec2::new(x as f32, y as f32), u);
        }
        canvas.annotate(
            &frame,
            model,
            Vec2::new(x as f32, y as f32),
            Vec2::new(fw as f32, fh as f32),
            view,
            u,
        );
    }
    Ok(canvas.pixels)
}
pub(crate) mod gauntlet;
