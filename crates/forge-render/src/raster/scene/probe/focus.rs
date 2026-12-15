//! Isolate a selected part on the *same* normalized model and lens as the
//! measured frame. Removing the other parts and refitting would invalidate
//! the denominator. A depth-only pass uses no image decoder or shader.
use super::*;

#[derive(Default)]
struct Range {
    bounds: Option<[usize; 4]>,
    pixels: usize,
}
impl Range {
    fn include(&mut self, index: usize, width: usize) {
        let (x, y) = (index % width, index / width);
        let [x0, y0, x1, y1] = self.bounds.get_or_insert([x, y, x, y]);
        *x0 = (*x0).min(x);
        *y0 = (*y0).min(y);
        *x1 = (*x1).max(x);
        *y1 = (*y1).max(y);
        self.pixels += 1;
    }
    fn xywh(&self) -> Option<[usize; 4]> {
        self.bounds
            .map(|[x0, y0, x1, y1]| [x0, y0, x1 - x0 + 1, y1 - y0 + 1])
    }
}

fn no_samples(
    vertices: &[Vec3],
    cam: &Camera,
    [width, height]: [usize; 2],
) -> (&'static str, &'static str) {
    let depth = |p: Vec3| 1. - cam.perspective * cam.eye.dot(p - cam.offset);
    if vertices.iter().all(|p| depth(*p) <= 0.) {
        return (
            "behind_camera",
            "Choose an eye on the other side or aim the camera at the part.",
        );
    }
    // A common outside half-space proves exclusion for the entire mesh.
    // Do not infer occlusion from a zero sample count or an AABB alone.
    if vertices.iter().all(|p| depth(*p) >= shadow::NEAR) {
        let mut outside = [true; 4];
        for &p in vertices {
            let pixel = cam.project(p);
            outside[0] &= pixel.x < 0.;
            outside[1] &= pixel.y < 0.;
            outside[2] &= pixel.x >= width as f32;
            outside[3] &= pixel.y >= height as f32;
        }
        if outside.contains(&true) {
            return (
                "outside_frame",
                "Re-aim the lens at the part or widen the field of view.",
            );
        }
    }
    ("not_sampled","No pixel centres hit this part. Check clipping, edge-on surfaces and small features at higher resolution.")
}

pub(super) fn measure_part(
    model: &Model,
    target: usize,
    cam: &Camera,
    size: [usize; 2],
    samples: &[Sample],
    lens: Option<&SceneCamera>,
) -> CameraVisibility {
    let part = &model.parts[target];
    let [w, h] = size;
    let mut isolated = vec![f32::NEG_INFINITY; w * h];
    for face in &part.faces {
        clip_triangle(cam, face.map(|index| part.pos[index]), w, h, |i, _, z| {
            isolated[i] = isolated[i].max(z);
        });
    }

    let mut covered = Range::default();
    let mut visible = Range::default();
    let mut blocked = vec![0usize; model.parts.len()];
    let mut tied = 0;
    for (i, (&z, sample)) in isolated.iter().zip(samples).enumerate() {
        if !z.is_finite() {
            continue;
        }
        covered.include(i, w);
        if sample.part == target as u32 {
            visible.include(i, w);
        } else if sample.part != u32::MAX {
            blocked[sample.part as usize] += 1;
            tied += usize::from(z == sample.z);
        }
    }
    let mut blockers: Vec<_> = model
        .parts
        .iter()
        .zip(blocked)
        .filter(|(_, n)| *n > 0)
        .map(|(p, n)| (p.id, n))
        .collect();
    blockers.sort_unstable_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(b.0)));
    let top: Vec<_> = blockers
        .iter()
        .take(3)
        .map(|(id, pixels)| json!({"id":id,"pixels":pixels}))
        .collect();
    let hidden = covered.pixels - visible.pixels;
    let (state, hint) = if covered.pixels == 0 {
        no_samples(&part.pos, cam, size)
    } else if visible.pixels == 0 && tied == hidden {
        (
            "depth_tie",
            "Check overlapping surfaces at equal depth before moving the camera.",
        )
    } else if visible.pixels == 0 {
        (
            "occluded",
            "Check the leading blockers or select a different camera before moving geometry.",
        )
    } else if hidden > 0 {
        (
            "partially_visible",
            "Inspect the blocking parts and the visible fraction before changing framing.",
        )
    } else {
        (
            "visible",
            "All sampled in-frame pixels of this part are frontmost. Check frame edges separately.",
        )
    };
    let fraction = (covered.pixels > 0).then(|| visible.pixels as f64 / covered.pixels as f64);
    let touches = covered
        .bounds
        .is_some_and(|[l, t, r, b]| l == 0 || t == 0 || r + 1 == w || b + 1 == h);
    let focus = json!({"id":part.id,"state":state,"projected_pixels":covered.pixels,"visible_pixels":visible.pixels,
           "hidden_pixels":hidden,"depth_ties":tied,"visible_fraction_in_frame":fraction,
           "projected_xywh_px":covered.xywh(),"visible_xywh_px":visible.xywh(),"touches_edge":touches,
           "blockers":top,"blockers_omitted":blockers.len().saturating_sub(3),"hint":hint});
    CameraVisibility {
        camera: lens.map(|c| c.name.clone()),
        visible_pixels: visible.pixels,
        projected_pixels: covered.pixels,
        touches_edge: touches,
        focus,
    }
}
