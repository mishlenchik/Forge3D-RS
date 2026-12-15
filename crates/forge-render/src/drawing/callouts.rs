//! Measured, paginated leaders for 01 Studio. Every visible, distinct label
//! has a page. Never shorten a word to an ellipsis, discard a crowded row
//! or shrink the type below a legible size to force everything onto page 1.
use super::*;
use std::collections::{HashMap, HashSet};

fn normalize(name: &str) -> String {
    name.split_whitespace().collect::<Vec<_>>().join(" ")
}
struct Row {
    group: usize,
    anchor: Vec2,
    lines: Vec<String>,
    y: f32,
}
impl Row {
    fn height(&self, pitch: f32) -> f32 {
        pitch * (self.lines.len() as f32 + 0.45)
    }
}

struct Layout {
    labels: HashMap<String, usize>,
    pages: Vec<Vec<Row>>,
    font: f32,
    pitch: f32,
    x: f32,
}
impl Layout {
    fn new<'a>(
        canvas: &Canvas,
        anchors: impl Iterator<Item = (Vec2, &'a str)>,
        span: Vec2,
        u: f32,
    ) -> Self {
        let x = span.x * 0.748;
        let width = span.x * 0.222;
        let font = (u * 1.03).max(11.);
        let pitch = font * 1.08;
        let top = span.y * 0.135;
        let bottom = span.y * 0.907;
        let available = bottom - top;
        let max_lines = ((available / pitch - 0.45).floor() as usize).max(1);
        let mut seen = HashMap::<String, usize>::new();
        let mut labels = Vec::<(Vec2, String)>::new();
        for (p, name) in anchors {
            let clean = normalize(name);
            if clean.is_empty() {
                continue;
            }
            let key = clean.to_lowercase();
            if let Some(&i) = seen.get(&key) {
                if (p.x - x).abs() < (labels[i].0.x - x).abs() {
                    labels[i].0 = p;
                }
            } else {
                seen.insert(key, labels.len());
                labels.push((p, clean));
            }
        }
        let mut anchors = labels
            .iter()
            .enumerate()
            .map(|(id, (p, _))| (id, *p))
            .collect::<Vec<_>>();
        // A representative first page spans the model's full height. These
        // priorities only affect ordering; adjacent anchors are never lost.
        let featured = leader_rows(&anchors, pitch)
            .into_iter()
            .map(|(id, _)| id)
            .collect::<HashSet<_>>();
        anchors.sort_by(|(a, p), (b, q)| {
            featured
                .contains(b)
                .cmp(&featured.contains(a))
                .then_with(|| p.y.total_cmp(&q.y))
                .then_with(|| a.cmp(b))
        });
        let mut pages = Vec::new();
        let mut page = Vec::new();
        let mut used = 0.;
        for (index, anchor) in anchors {
            let lines = wrap(canvas, &labels[index].1, font, width);
            for section in lines.chunks(max_lines) {
                let row = Row {
                    group: index,
                    anchor,
                    lines: section.to_vec(),
                    y: anchor.y,
                };
                let height = row.height(pitch);
                if !page.is_empty() && used + height > available {
                    pages.push(std::mem::take(&mut page));
                    used = 0.;
                }
                page.push(row);
                used += height;
            }
        }
        pages.push(page);
        for rows in &mut pages {
            rows.sort_by(|a, b| {
                a.anchor
                    .y
                    .total_cmp(&b.anchor.y)
                    .then_with(|| b.anchor.x.total_cmp(&a.anchor.x))
            });
            let mut previous = top;
            for row in rows.iter_mut() {
                let half = row.height(pitch) * 0.5;
                row.y = row.anchor.y.max(previous + half);
                previous = row.y + half;
            }
            let mut next = bottom;
            for row in rows.iter_mut().rev() {
                let half = row.height(pitch) * 0.5;
                row.y = row.y.min(next - half);
                next = row.y - half;
            }
        }
        Self {
            labels: seen,
            pages,
            font,
            pitch,
            x,
        }
    }
    /// Resolve an exact, visible part through the same normalized label
    /// groups as drawing. A repeated label may point to another instance:
    /// report both anchors instead of implying they are interchangeable.
    fn select(
        &self,
        frame: &Frame,
        model: &Model,
        origin: Vec2,
        id: &str,
    ) -> Result<crate::StudioLabelPage> {
        let (index,anchor)=frame.anchors.iter().find(|(i,_)|model.parts[*i].id==id)
            .ok_or_else(||ForgeError("part has no visible Studio label in this camera; inspect visibility or choose another camera".into()))?;
        let key = normalize(model.parts[*index].label).to_lowercase();
        let label = self
            .labels
            .get(&key)
            .ok_or_else(|| ForgeError("part has no nonempty label".into()))?;
        let mut hits = self.pages.iter().enumerate().filter_map(|(n, rows)| {
            rows.iter()
                .find(|r| r.group == *label)
                .map(|row| (n + 1, row))
        });
        let (page, row) = hits
            .next()
            .ok_or_else(|| ForgeError("missing Studio label row".into()))?;
        let last_page = hits.next_back().map_or(page, |(n, _)| n);
        let mut leader = None;
        let mut matched = 0usize;
        for (i, p) in &frame.anchors {
            let surface = &model.parts[*i];
            if normalize(surface.label).to_lowercase() == key {
                matched += 1;
                if *p == row.anchor && leader.is_none() {
                    leader = Some(surface.id);
                }
            }
        }
        Ok(crate::StudioLabelPage {
            page,
            pages: self.pages.len(),
            focus: Some(serde_json::json!({
                "part":id,"last_page":last_page,"visible_instances":matched,
                "leader_part":leader,"part_anchor_px":(origin+*anchor).to_array(),
                "leader_anchor_px":(origin+row.anchor).to_array(),
                "label_left_center_px":(origin+Vec2::new(self.x,row.y)).to_array()
            })),
        })
    }
}

/// Wrap at spaces first, then split a single long identifier at Unicode
/// character boundaries using actual font advances rather than byte length.
fn wrap(canvas: &Canvas, text: &str, size: f32, width: f32) -> Vec<String> {
    let font = canvas.font.as_scaled(PxScale::from(size));
    let space = font.h_advance(font.glyph_id(' '));
    let mut result = Vec::new();
    let mut line = String::new();
    let mut used = 0.;
    for word in text.split_whitespace() {
        if !line.is_empty() {
            if used + space + canvas.measure(word, size) > width {
                result.push(std::mem::take(&mut line));
                used = 0.;
            } else {
                line.push(' ');
                used += space;
            }
        }
        for c in word.chars().filter(|c| !c.is_control()) {
            let advance = font.h_advance(font.glyph_id(c));
            if !line.is_empty() && used + advance > width {
                result.push(std::mem::take(&mut line));
                used = 0.;
            }
            used += advance;
            line.push(c);
        }
    }
    if !line.is_empty() {
        result.push(line);
    }
    result
}

impl Canvas {
    pub(super) fn callouts(
        &mut self,
        frame: &Frame,
        model: &Model,
        origin: Vec2,
        span: Vec2,
        u: f32,
        requested: crate::LabelRequest<'_>,
    ) -> Result<crate::StudioLabelPage> {
        let layout = Layout::new(
            self,
            frame
                .anchors
                .iter()
                .map(|(i, p)| (*p, model.parts[*i].label)),
            span,
            u,
        );
        let pages = layout.pages.len();
        let selected = match requested {
            crate::LabelRequest::Page(page) => crate::StudioLabelPage {
                page,
                pages,
                focus: None,
            },
            crate::LabelRequest::Part(part) => layout.select(frame, model, origin, part)?,
        };
        let page = selected.page;
        let Some(rows) = page.checked_sub(1).and_then(|i| layout.pages.get(i)) else {
            return Err(ForgeError(format!(
                "label page {page} is outside 1..={pages}"
            )));
        };
        let x = origin.x + layout.x;
        let stroke = (u * 0.065).max(0.86);
        for row in rows {
            let anchor = origin + row.anchor;
            let tail = Vec2::new(x - 0.42 * u, origin.y + row.y);
            let bend = Vec2::new((tail.x - 1.34 * u).max(anchor.x), anchor.y);
            self.line(anchor, bend, stroke, GREY);
            self.line(bend, tail, stroke, GREY);
            self.dot(anchor, (u * 0.25).max(2.), BLACK);
            self.dot(anchor, (u * 0.162).max(1.3), ACCENT);
            let first =
                tail.y + layout.font * 0.33 - layout.pitch * 0.5 * (row.lines.len() - 1) as f32;
            for (j, line) in row.lines.iter().enumerate() {
                let pos = Vec2::new(x, first + layout.pitch * j as f32);
                self.label(pos + Vec2::splat(0.9), line, layout.font, BLACK);
                self.label(pos, line, layout.font, WHITE);
            }
        }
        if pages > 1 {
            let counter = format!("LABELS  {page} / {pages}");
            let size = (layout.font * 0.84).min((span.x * 0.225) / self.measure(&counter, 1.));
            self.label(
                Vec2::new(x, origin.y + span.y * 0.964),
                &counter,
                size,
                ACCENT,
            );
        }
        Ok(selected)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn canvas() -> Canvas {
        Canvas {
            pixels: vec![],
            width: 0,
            height: 0,
            font: FontRef::try_from_slice(include_bytes!("../../assets/LiberationSans-Bold.ttf"))
                .unwrap(),
        }
    }
    #[test]
    fn crowded_anchors_and_long_unicode_ids_are_not_dropped_or_truncated() {
        let canvas = canvas();
        let span = Vec2::new(318., 220.);
        let mut names: Vec<String> = (0..30).map(|n| format!("Модуль{n}")).collect();
        names.push("сверхдлинный_номер_детали_".repeat(30));
        names.push("  мОдУлЬ0  ".into());
        let layout = Layout::new(
            &canvas,
            names.iter().map(|n| (Vec2::new(25., 212.), n.as_str())),
            span,
            8.5,
        );
        assert!(layout.pages.len() > 2 && layout.font >= 11.);
        let mut actual = String::new();
        for page in &layout.pages {
            let mut bottom = span.y * 0.135 - 0.01;
            for row in page {
                let half = row.height(layout.pitch) * 0.5;
                assert!(row.y - half >= bottom - 0.01);
                bottom = row.y + half;
                for line in &row.lines {
                    assert!(canvas.measure(line, layout.font) <= span.x * 0.222 + 0.001);
                    actual.push_str(line);
                }
            }
            assert!(bottom <= span.y * 0.907 + 0.01);
        }
        assert_eq!(actual, names[..names.len() - 1].concat());
        let long = layout.labels[&normalize(&names[30]).to_lowercase()];
        assert!(
            layout
                .pages
                .iter()
                .filter(|rows| rows.iter().any(|row| row.group == long))
                .count()
                > 1
        );
        assert_eq!(layout.labels.len(), 31);
    }

    #[test]
    fn repeated_instances_prefer_the_visible_pixel_closest_to_the_gutter() {
        let layout = Layout::new(
            &canvas(),
            [
                (Vec2::new(15., 104.), "Door"),
                (Vec2::new(360., 200.), "DOOR"),
                (Vec2::new(12., 35.), "  door "),
            ]
            .into_iter(),
            Vec2::new(480., 300.),
            9.,
        );
        assert_eq!(layout.pages[0].len(), 1);
        assert_eq!(layout.pages[0][0].anchor, Vec2::new(360., 200.));
    }
    #[test]
    fn clusters_can_share_one_page_without_losing_their_original_anchors() {
        let c = canvas();
        let layout = Layout::new(
            &c,
            ["Mast", "Panel", "Panel", "Foot"]
                .into_iter()
                .map(|s| (Vec2::splat(2.), s)),
            Vec2::new(480., 300.),
            9.,
        );
        assert_eq!(layout.pages.len(), 1);
        assert_eq!(layout.pages[0].len(), 3);
        assert!(layout.pages[0].iter().all(|r| r.anchor == Vec2::splat(2.)));
        assert!(layout.pages[0]
            .windows(2)
            .all(|p| p[1].y - p[0].y >= layout.pitch));
    }
}
