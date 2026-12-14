//! The heatmap and the bones are projected through the same camera.
use super::*;
use crate::{
    raster::skin::{self, Influence},
    studio::weight_ink,
    RenderOptions,
};
use forge_core::Skeleton;

const ACTIVE: Ink = [255, 172, 49];
const JOINT: Ink = [222, 243, 255];
const OUTLINE: Ink = [11, 18, 32];

impl Canvas {
    fn skeleton(&mut self, skeleton: &Skeleton, points: &[Vec3], active: usize, u: f32) {
        let mut order = (0..points.len()).collect::<Vec<_>>();
        order.sort_by(|&a, &b| points[a].z.total_cmp(&points[b].z));
        // Project every bone as a tapered, open spindle. Keep the center
        // transparent so small links cannot mask the actual skin transition.
        for &i in &order {
            let Some(j) = skeleton.bones[i].parent else {
                continue;
            };
            let a = points[j].truncate();
            let b = points[i].truncate();
            let d = b - a;
            let offset = d.perp().normalize_or_zero() * (d.length() * 0.095).min(u * 0.32);
            let shoulder = a.lerp(b, 0.27);
            let ink = if i == active { ACTIVE } else { JOINT };
            for (color, thickness) in [(OUTLINE, 0.206), (ink, 0.106)] {
                for corner in [shoulder - offset, shoulder + offset] {
                    self.line(a, corner, (u * thickness).max(1.), color);
                    self.line(corner, b, (u * thickness).max(1.), color);
                }
            }
        }
        for i in order.into_iter().filter(|&i| i != active).chain([active]) {
            let p = points[i].truncate();
            let ink = if i == active { ACTIVE } else { JOINT };
            let r = if i == active { 0.66 } else { 0.39 };
            self.dot(p, u * (r + 0.095), OUTLINE);
            self.dot(p, u * r, ink);
            self.dot(p, u * (r - 0.144), OUTLINE);
            if i == active {
                self.dot(p, u * 0.255, ink);
            }
        }
    }

    fn weight_legend(&mut self, w: f32, h: f32, u: f32) {
        let x0 = 7.3 * u;
        let x1 = w - 2. * u;
        let y = h - 2.76 * u;
        self.label(Vec2::new(1.55 * u, y + 0.62 * u), "Weight", 1.2 * u, WHITE);
        for x in x0.round() as i32..=x1.round() as i32 {
            let ink = weight_ink((x as f32 - x0) / (x1 - x0));
            self.rect(Vec2::new(x as f32, y), Vec2::new(1., u * 0.52), ink);
        }
        for i in 0..=4 {
            let t = i as f32 / 4.;
            let x = x0 + (x1 - x0) * t;
            let text = format!("{t:.2}");
            self.label(
                Vec2::new(x - self.measure(&text, u) * 0.5, y + 1.83 * u),
                &text,
                u,
                GREY,
            );
        }
    }

    fn bone_tree(&mut self, skeleton: &Skeleton, weights: &Influence, origin: Vec2, u: f32) {
        let bones = &skeleton.bones;
        let count = bones.len();
        let x = origin.x + 1.48 * u;
        let right = self.width as f32 - 1.48 * u;
        let p = Vec2::new(x, origin.y + 2.55 * u);
        self.label(p, "ACTIVE  BONE", 0.96 * u, GREY);
        let name = self.fit(&bones[weights.active].name, 2.2 * u, right - x);
        self.label(p + Vec2::Y * 2.48 * u, &name, 2.2 * u, ACTIVE);
        let stats = format!("{} / {} vertices", weights.count, weights.total);
        self.label(
            p + Vec2::Y * 4.32 * u,
            &self.fit(&stats, 1.08 * u, right - x),
            1.08 * u,
            WHITE,
        );
        self.line(
            p + Vec2::Y * 5.75 * u,
            Vec2::new(right, p.y + 5.75 * u),
            1.,
            DIM,
        );

        // Convert parent-before-child storage to an actual depth-first tree
        // even when the source stores siblings in breadth-first order.
        let mut children = vec![vec![]; count + 1];
        for (i, b) in bones.iter().enumerate() {
            children[b.parent.unwrap_or(count)].push(i);
        }
        let mut rows = Vec::new();
        let mut pending = vec![(count, 0usize)];
        while let Some((i, depth)) = pending.pop() {
            if i != count {
                rows.push((i, depth - 1));
            }
            for &child in children[i].iter().rev() {
                pending.push((child, depth + 1));
            }
        }
        let mut row_of = vec![0; count];
        for (r, &(i, _)) in rows.iter().enumerate() {
            row_of[i] = r;
        }
        let y = p.y + 9.86 * u;
        let space = self.height as f32 - y - 1.65 * u;
        let visible = count.min(1 + (space / (1.57 * u)) as usize);
        let start = (row_of[weights.active].saturating_sub(visible / 2)).min(count - visible);
        let end = start + visible;
        let caption = if count > visible {
            format!("JOINTS    {}–{} / {count}", start + 1, end)
        } else {
            format!("SKELETON    /    {count} JOINTS")
        };
        self.label(p + Vec2::Y * 7.83 * u, &caption, 0.97 * u, GREY);
        let step = (space / (visible.saturating_sub(1).max(1) as f32)).min(u * 2.45);
        let marker = |row: usize| {
            Vec2::new(
                x + (0.28 + rows[row].1.min(8) as f32 * 0.95) * u,
                y + (row.saturating_sub(start) as f32) * step,
            )
        };
        for (r, &(i, _)) in rows.iter().enumerate().take(end).skip(start) {
            if let Some(parent) = bones[i].parent {
                let from = marker(row_of[parent]);
                let to = marker(r);
                let elbow = Vec2::new(from.x, to.y);
                self.line(from, elbow, (u * 0.051).max(1.), DIM);
                self.line(elbow, to, (u * 0.051).max(1.), DIM);
            }
        }
        for (r, &(i, _)) in rows.iter().enumerate().take(end).skip(start) {
            let q = marker(r);
            let ink = if i == weights.active { ACTIVE } else { WHITE };
            self.dot(q, u * 0.32, BLACK);
            self.dot(q, u * 0.227, ink);
            if i != weights.active {
                self.dot(q, u * 0.118, BLACK);
            }
            let name = self.fit(&bones[i].name, 1.22 * u, right - q.x - u * 0.75);
            self.label(q + Vec2::new(0.75, 0.37) * u, &name, 1.22 * u, ink);
        }
    }
}

pub(crate) fn skin_sheet(
    model: &Model,
    skeleton: &Skeleton,
    joints: &[Vec3],
    weights: &Influence,
    options: &RenderOptions,
    studio: &mut Studio,
) -> Result<Vec<u8>> {
    let width = options.width as usize;
    let height = options.height as usize;
    let font = FontRef::try_from_slice(include_bytes!("../../assets/LiberationSans-Bold.ttf"))
        .map_err(|e| ForgeError(e.to_string()))?;
    let mut canvas = Canvas {
        width,
        height,
        font,
        pixels: vec![0; width * height * 3],
    };
    let w = width as f32;
    let h = height as f32;
    let u = (w / 80.).min(h / 54.);
    canvas.rect(Vec2::ZERO, Vec2::new(w, h), BLACK);
    let top = (4. * u).round() as usize;
    let fw = width - (21. * u).round() as usize;
    let fh = height - top - (3.98 * u).round() as usize;
    let (rgb, camera) = skin::render(model, joints, weights, fw, fh, studio);
    for (row, src) in rgb.chunks_exact(fw * 3).enumerate() {
        let offset = (row + top) * width * 3;
        canvas.pixels[offset..offset + src.len()].copy_from_slice(src);
    }
    let points = joints
        .iter()
        .map(|&j| camera.project(j) + Vec3::Y * top as f32)
        .collect::<Vec<_>>();
    canvas.skeleton(skeleton, &points, weights.active, u);
    let head = Vec2::new(1.48, 2.6) * u;
    canvas.label(head, "FORGE", u * 1.5, WHITE);
    let brand = canvas.measure("FORGE", u * 1.5);
    canvas.label(head + Vec2::X * (brand + u * 0.15), "3D", u * 1.5, ACCENT);
    let title = "Skin Weights & Rig";
    let right = w - head.x - canvas.measure(title, u * 1.4);
    canvas.label(Vec2::new(right, head.y), title, u * 1.4, WHITE);
    let left = head.x + brand + 3.5 * u;
    let name = canvas.fit(&model.scene.name, 1.2 * u, right - left - u);
    canvas.label(Vec2::new(left, head.y), &name, 1.2 * u, GREY);
    canvas.line(
        Vec2::new(fw as f32, top as f32),
        Vec2::new(w, top as f32),
        1.,
        DIM,
    );
    canvas.weight_legend(fw as f32, h, u);
    canvas.bone_tree(skeleton, weights, Vec2::new(fw as f32, top as f32), u);
    Ok(canvas.pixels)
}
