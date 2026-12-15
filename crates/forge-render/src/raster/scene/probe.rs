//! Bounded, in-memory beauty evidence for a proposed or committed scene.
//! Visibility is the front-most rasterized surface at one sample per pixel,
//! not a test for topology, framing intent, transparency or adequate exposure.
use super::*;
use serde_json::{json, Value};
mod focus;
mod tone;
pub(super) use tone::bracket;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Meter {
    Off,
    Baseline,
    Selected,
}

pub(super) struct Evidence<'a> {
    pub(super) result: &'a mut Value,
    pub(super) focus: Option<usize>,
    pub(super) meter: Meter,
}

/// RGB8 display pixels are separate from the small JSON measurements so
/// text-only clients never need to handle the image or a data URI.
#[derive(Debug)]
pub struct BeautyProbe {
    pub width: u32,
    pub height: u32,
    pub rgb: Vec<u8>,
    pub measurements: Value,
}

/// Render through the actual single-sample CPU beauty pipeline, never a
/// surrogate grey-box viewer. The long side is 256 pixels. Only the selected
/// camera is sampled; subpixel or occluded parts can be absent from this view.
pub fn probe_beauty(scene: &Scene, camera: Option<&str>, aspect_ratio: f32) -> Result<BeautyProbe> {
    probe_beauty_focused(scene, camera, aspect_ratio, None)
}

/// Optionally compare one part's in-frame silhouette to the full frame using
/// the very same camera, clipping and front-depth samples. The denominator
/// excludes out-of-frame pixels. Zero samples is not evidence of occlusion.
pub fn probe_beauty_focused(
    scene: &Scene,
    camera: Option<&str>,
    aspect_ratio: f32,
    focus_part: Option<&str>,
) -> Result<BeautyProbe> {
    probe_with_meter(scene, camera, aspect_ratio, focus_part, Meter::Off)
}

/// Compare a bounded set of neighboring exposure values in one CPU Beauty
/// pass. No exposure is applied to the caller's scene or returned image.
/// Read `measurements.exposure_bracket` for the selected display evidence.
pub fn probe_exposure(
    scene: &Scene,
    camera: Option<&str>,
    aspect_ratio: f32,
    focus_part: Option<&str>,
) -> Result<BeautyProbe> {
    probe_with_meter(scene, camera, aspect_ratio, focus_part, Meter::Baseline)
}

/// The exposure study's proposed RGB8 image. If there is no recommendation,
/// returns the original frame. The selected image and its measurements are
/// derived from one pass; no edit is applied or authorized.
pub fn probe_exposure_preview(
    scene: &Scene,
    camera: Option<&str>,
    aspect_ratio: f32,
    focus_part: Option<&str>,
) -> Result<BeautyProbe> {
    probe_with_meter(scene, camera, aspect_ratio, focus_part, Meter::Selected)
}

fn probe_with_meter(
    scene: &Scene,
    camera: Option<&str>,
    aspect_ratio: f32,
    focus_part: Option<&str>,
    meter: Meter,
) -> Result<BeautyProbe> {
    let (width, height) = probe_size(scene, aspect_ratio)?;
    let model = Model::new(scene)?;
    let focus = focus_part.map(|id| focus_index(&model, id)).transpose()?;
    let mut measurements = Value::Null;
    let frame = draw_internal(
        &model,
        [width, height],
        &mut Studio::cpu(),
        camera,
        false,
        Some(1),
        Some(Evidence {
            result: &mut measurements,
            meter,
            focus,
        }),
    )?;
    Ok(BeautyProbe {
        width: width as u32,
        height: height as u32,
        rgb: frame.rgb,
        measurements,
    })
}

fn probe_size(scene: &Scene, aspect_ratio: f32) -> Result<(usize, usize)> {
    if !(0.1..=10.).contains(&aspect_ratio) {
        return Err(ForgeError("frame aspect ratio must be in 0.1..=10".into()));
    }
    if scene.parts.len() > 4096 || scene.triangle_count() > 350_000 {
        return Err(ForgeError(
            "frame probe limited to 4096 parts and 350000 triangles".into(),
        ));
    }
    let (width, height) = if aspect_ratio >= 1. {
        (256, (256. / aspect_ratio).round() as usize)
    } else {
        ((256. * aspect_ratio).round() as usize, 256)
    };
    Ok((width, height))
}

fn focus_index(model: &Model, id: &str) -> Result<usize> {
    model
        .parts
        .iter()
        .position(|p| p.id == id && !p.faces.is_empty())
        .ok_or_else(|| ForgeError(format!("missing renderable focus part {id:?}")))
}

/// Geometry-only evidence for one authored lens. The JSON in `focus`
/// matches an explicit `probe_beauty_focused` at the same aspect ratio.
#[derive(Debug)]
pub struct CameraVisibility {
    pub camera: Option<String>,
    pub visible_pixels: usize,
    pub projected_pixels: usize,
    pub touches_edge: bool,
    pub focus: Value,
}

/// Compare the baseline lens first, then other authored cameras in order.
/// Limits: eight cameras and 1.4 million source triangles across views.
/// This is a geometric depth test, not a light, opacity or texture measure.
/// No materials are shaded and no image input is read.
pub fn probe_part_cameras(
    scene: &Scene,
    baseline: Option<&str>,
    aspect_ratio: f32,
    part: &str,
) -> Result<Vec<CameraVisibility>> {
    let (w, h) = probe_size(scene, aspect_ratio)?;
    scene.validate_declarative()?;
    let model = Model::new(scene)?;
    let index = focus_index(&model, part)?;
    let first = match baseline {
        Some(name) => scene
            .cameras
            .iter()
            .position(|lens| lens.name == name)
            .ok_or_else(|| ForgeError(format!("unknown camera {name:?}")))?,
        None => 0,
    };
    let limit = (1_400_000usize / scene.triangle_count().max(1)).min(8);
    let order = std::iter::once(first).chain((0..scene.cameras.len()).filter(|&i| i != first));
    let mut samples = vec![CLEAR; w * h];
    let mut result = Vec::with_capacity(limit);
    for i in order.take(limit) {
        samples.fill(CLEAR);
        let lens = scene.cameras.get(i);
        let cam = super::camera(&model, lens, Vec2::new(w as f32, h as f32));
        // Same near clip, perspective depth, part order and strict front
        // comparison as the shaded pass. No material or hit buffers needed.
        for (idx, geometry) in model.parts.iter().enumerate() {
            for face in &geometry.faces {
                clip_triangle(&cam, face.map(|j| geometry.pos[j]), w, h, |pixel, _, z| {
                    if z > samples[pixel].z {
                        samples[pixel].z = z;
                        samples[pixel].part = idx as u32;
                    }
                });
            }
        }
        result.push(focus::measure_part(
            &model,
            index,
            &cam,
            [w, h],
            &samples,
            lens,
        ));
    }
    Ok(result)
}

fn percentile(hist: &[usize; 256], total: usize, p: usize) -> usize {
    let rank = (total * p).div_ceil(100);
    let mut n = 0;
    hist.iter()
        .position(|count| {
            n += count;
            n >= rank
        })
        .unwrap_or(255)
}

pub(super) fn observe(
    model: &Model,
    lens: Option<&SceneCamera>,
    size: [usize; 2],
    samples: &[Sample],
    rgb: &[u8],
    cam: &Camera,
    index: Option<usize>,
) -> Value {
    let ids = model.parts.iter().map(|v| v.id).collect::<Vec<_>>();
    let mut result = measure(&ids, size, samples, rgb);
    result["camera"] = json!(lens.map(|v| &v.name));
    if let Some(i) = index {
        result["focus"] = focus::measure_part(model, i, cam, size, samples, lens).focus;
        if let Some(tone) = tone::selected(samples, rgb, i) {
            result["focus_luma8"] = tone.json();
        }
    }
    result
}

fn measure(ids: &[&str], [width, height]: [usize; 2], samples: &[Sample], rgb: &[u8]) -> Value {
    debug_assert_eq!(width * height, samples.len());
    debug_assert_eq!(rgb.len(), samples.len() * 3);
    let mut hist = [0usize; 256];
    let mut hits = vec![0usize; ids.len()];
    let mut min = [width, height];
    let mut max = [0, 0];
    let mut covered = 0usize;
    let mut center = [0usize; 2];
    for (i, (sample, px)) in samples.iter().zip(rgb.as_chunks::<3>().0).enumerate() {
        if sample.part == u32::MAX {
            continue;
        }
        hits[sample.part as usize] += 1;
        covered += 1;
        for (axis, v) in [i % width, i / width].into_iter().enumerate() {
            min[axis] = min[axis].min(v);
            max[axis] = max[axis].max(v);
            center[axis] += v;
        }
        hist[tone::luma(px)] += 1;
    }
    let mut visible = ids
        .iter()
        .copied()
        .zip(hits)
        .filter(|(_, n)| *n > 0)
        .collect::<Vec<_>>();
    visible.sort_unstable_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(b.0)));
    let largest = visible
        .iter()
        .take(4)
        .map(|(id, n)| json!({"id":id,"pixels":n}))
        .collect::<Vec<_>>();
    let mut flags = Vec::new();
    let mut result = json!({
        "width":width,"height":height,"backend":"cpu","samples":1,
        "method":"Beauty RGB8; frontmost geometry at pixel centres. Edge and tone flags are review cues, not failures.",
        "geometry_pixels":covered,"coverage":covered as f64/(width*height) as f64,
        "visible_parts":visible.len(),"renderable_parts":ids.len(),"largest_visible":largest
    });
    if covered == 0 {
        flags.push("no_visible_geometry");
    } else {
        let tone = tone::Tone::from_histogram(&hist, covered);
        let tone::Tone {
            p05,
            p95,
            dark,
            light,
            ..
        } = tone;
        let edges = [
            ("left", min[0] == 0),
            ("top", min[1] == 0),
            ("right", max[0] + 1 == width),
            ("bottom", max[1] + 1 == height),
        ]
        .into_iter()
        .filter_map(|(edge, touched)| touched.then_some(edge))
        .collect::<Vec<_>>();
        if covered * 50 < width * height {
            flags.push("small_projection");
        }
        if !edges.is_empty() {
            flags.push("touches_frame");
        }
        if 5 * dark >= covered {
            flags.push("dark_shadows");
        }
        if 5 * light >= covered {
            flags.push("bright_highlights");
        }
        if covered >= 32 && p95 - p05 < 16 {
            flags.push("narrow_tone_range");
        }
        result["bounds_xywh_px"] =
            json!([min[0], min[1], max[0] - min[0] + 1, max[1] - min[1] + 1]);
        result["centroid_uv"] = json!([
            (center[0] as f64 / covered as f64 + 0.5) / width as f64,
            (center[1] as f64 / covered as f64 + 0.5) / height as f64
        ]);
        result["touches_edges"] = json!(edges);
        result["foreground_luma8"] = tone.json();
    }
    result["flags"] = json!(flags);
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn probe_luma_and_visibility_exclude_sky_and_preserve_equal_area_order() {
        let mut samples = [CLEAR; 8];
        let mut rgb = vec![70; 24];
        for (index, id, v) in [(1, 0, 255), (2, 1, 0), (5, 1, 200), (6, 0, 50)] {
            samples[index].part = id;
            rgb[3 * index..3 * index + 3].fill(v);
        }
        let m = measure(&["z", "a", "hidden"], [4, 2], &samples, &rgb);
        assert_eq!(m["geometry_pixels"], 4);
        assert_eq!(m["coverage"], 0.5);
        assert_eq!(m["centroid_uv"], json!([0.5, 0.5]));
        assert_eq!(m["bounds_xywh_px"], json!([1, 0, 2, 2]));
        assert_eq!(m["largest_visible"][0], json!({"id":"a","pixels":2}));
        assert_eq!(m["visible_parts"], 2);
        assert_eq!(m["touches_edges"], json!(["top", "bottom"]));
        assert_eq!(
            m["foreground_luma8"],
            json!({"p05":0,"p50":50,"p95":255,"pixels_at_most_5":1,"pixels_at_least_250":1})
        );
        assert_eq!(
            m["flags"],
            json!(["touches_frame", "dark_shadows", "bright_highlights"])
        );
        let blank = measure(&["z"], [4, 2], &[CLEAR; 8], &rgb);
        assert_eq!(blank["flags"], json!(["no_visible_geometry"]));
        assert!(blank.get("centroid_uv").is_none() && blank.get("foreground_luma8").is_none());
    }
}
