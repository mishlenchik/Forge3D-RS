//! Display-space evidence; all estimates are made from the actual final
//! radiance buffer, never by multiplying already tone-mapped RGB bytes.
use super::*;

pub(super) fn luma(px: &[u8]) -> usize {
    // Fixed-point approximation of Rec. 709 on display RGB.
    (54 * px[0] as usize + 183 * px[1] as usize + 19 * px[2] as usize + 128) >> 8
}

#[derive(Debug, Clone, Copy)]
pub(super) struct Tone {
    pub p05: usize,
    pub p50: usize,
    pub p95: usize,
    pub dark: usize,
    pub light: usize,
}
impl Tone {
    pub fn from_histogram(hist: &[usize; 256], count: usize) -> Self {
        debug_assert!(count > 0);
        let [p05, p50, p95] = [5, 50, 95].map(|p| percentile(hist, count, p));
        Self {
            p05,
            p50,
            p95,
            dark: hist[..=5].iter().sum(),
            light: hist[250..].iter().sum(),
        }
    }

    pub fn json(self) -> Value {
        json!({"p05":self.p05,"p50":self.p50,"p95":self.p95,
            "pixels_at_most_5":self.dark,"pixels_at_least_250":self.light})
    }
    fn extremes(self) -> usize {
        self.dark + self.light
    }

    // Prefer fewer clipped samples, then a broad middle-toned band. Search
    // closest offsets first and keep the first tie; never "correct" an
    // already balanced night shot just to move its median towards grey.
    fn rank(self) -> (usize, usize) {
        (self.extremes(), self.p50.abs_diff(self.p50.clamp(55, 200)))
    }
    fn needs_review(self, count: usize) -> bool {
        self.dark * 5 >= count || self.light * 5 >= count || !(20..=235).contains(&self.p50)
    }
}

pub(super) fn selected(samples: &[Sample], rgb: &[u8], id: usize) -> Option<Tone> {
    let mut hist = [0; 256];
    let mut count = 0;
    for (sample, pixel) in samples.iter().zip(rgb.as_chunks::<3>().0) {
        if sample.part == id as u32 {
            hist[luma(pixel)] += 1;
            count += 1;
        }
    }
    (count > 0).then(|| Tone::from_histogram(&hist, count))
}

struct Meter {
    part: Tone,
    pixels: usize,
    all: Tone,
    total: usize,
}
fn meter(samples: &[Sample], rgb: &[u32], target: Option<usize>) -> Option<Meter> {
    let (mut hist, mut selected) = ([0; 256], [0; 256]);
    let (mut total, mut pixels) = (0, 0);
    for (s, px) in samples.iter().zip(rgb) {
        if s.part == u32::MAX {
            continue;
        }
        let y = luma(&px.to_le_bytes());
        hist[y] += 1;
        total += 1;
        if target.is_none_or(|id| s.part == id as u32) {
            selected[y] += 1;
            pixels += 1;
        }
    }
    (pixels > 0).then(|| Meter {
        part: Tone::from_histogram(&selected, pixels),
        pixels,
        all: Tone::from_histogram(&hist, total),
        total,
    })
}

/// Seven EV settings at most. The scene, camera, shadows, visibility, fog,
/// bloom and indirect light remain fixed. Reapply the actual lens blur after
/// every tone map so each selected percentile is directly reproducible.
pub fn bracket(
    samples: &[Sample],
    target: Option<usize>,
    linear: &[Vec3],
    rgb: &[u32],
    ev: f32,
    mut preview: Option<&mut [u8]>,
    apply_lens: impl Fn(&mut [u32]),
) -> Value {
    debug_assert_eq!(samples.len(), linear.len());
    let scope = if target.is_some() {
        "part"
    } else {
        "foreground"
    };
    let Some(base) = meter(samples, rgb, target) else {
        return json!({"scope":scope,"state":"not_visible","pixels":0,"tested":1});
    };
    let mut best = base.part;
    let mut chosen = ev;
    let mut tested = vec![ev];
    let mut blocked = 0;
    let state = if base.pixels < 32 {
        "too_few_pixels"
    } else if !base.part.needs_review(base.pixels) {
        "balanced"
    } else {
        let mut output = Vec::with_capacity(rgb.len());
        for shift in [-1., 1., -2., 2., -4., 4.] {
            let adjusted = (ev + shift).clamp(-32., 32.);
            if tested.contains(&adjusted) {
                continue;
            }
            tested.push(adjusted);
            let gain = adjusted.exp2();
            output.clear();
            output.extend(linear.iter().map(|&c| studio::display_radiance(c, gain)));
            apply_lens(&mut output);
            // The mask belongs to the fixed depth pass, not to the display color.
            let Some(candidate) = meter(samples, &output, target) else {
                continue;
            };
            // Don't rescue an object by burning out or crushing a large part
            // of the image elsewhere. Admit up to five percentage points.
            if candidate.all.extremes() > base.all.extremes() + base.total / 20 {
                blocked += 1;
                continue;
            }
            if candidate.part.rank() < best.rank() {
                best = candidate.part;
                chosen = adjusted;
                // A bounded, single-sample probe has one RGB8 triplet per
                // packed pixel. Copy from the already focused winner, never
                // from an image multiplied by an exposure correction.
                if let Some(dst) = preview.as_deref_mut() {
                    debug_assert_eq!(dst.len(), output.len() * 3);
                    for (pixel, packed) in dst.as_chunks_mut::<3>().0.iter_mut().zip(&output) {
                        pixel.copy_from_slice(&packed.to_le_bytes()[..3]);
                    }
                }
            }
        }
        if chosen == ev {
            "no_safe_gain"
        } else {
            "review"
        }
    };
    json!({"scope":scope,"state":state,"pixels":base.pixels,"tested":tested.len(),
        "blocked_by_frame":blocked,
        "baseline":{"exposure":ev,"luma8":base.part.json()},
        "selected":{"exposure":chosen,"luma8":best.json()}})
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn exposure_meter_separates_foreground_and_protects_other_visible_subjects() {
        let mut samples = vec![CLEAR; 180];
        for (i, s) in samples[..160].iter_mut().enumerate() {
            s.part = if i < 40 { 0 } else { 1 };
        }
        let observe = |other: f32, target: Option<usize>| {
            let values = (0..samples.len())
                .map(|i| {
                    Vec3::splat(if i < 40 {
                        0.001
                    } else if i < 160 {
                        other
                    } else {
                        1e8
                    })
                })
                .collect::<Vec<_>>();
            let pixels = values
                .iter()
                .map(|&c| studio::display_radiance(c, 1.))
                .collect::<Vec<_>>();
            bracket(&samples, target, &values, &pixels, 0., None, |_| {})
        };
        let dark = observe(0.001, Some(0));
        assert_eq!(dark["state"], "review", "{dark}");
        assert_eq!(dark["pixels"], 40);
        assert_eq!(dark["tested"], 7);
        assert!(dark["selected"]["exposure"].as_f64().unwrap() > 0.);
        let all = observe(0.001, None);
        assert_eq!(all["pixels"], 160);
        assert_eq!(
            dark["selected"]["luma8"]["p50"],
            all["selected"]["luma8"]["p50"]
        );
        let guarded = observe(6., Some(0));
        assert!(
            guarded["blocked_by_frame"].as_u64().unwrap() > 0,
            "{guarded}"
        );
        let hidden = observe(1., Some(2));
        assert_eq!(hidden["state"], "not_visible");
        assert!(hidden.get("selected").is_none());
    }

    #[test]
    fn no_exposure_recommendation_for_black_tiny_or_balanced_regions() {
        let read = |n: usize, c: f32, ev: f32| {
            let mut s = vec![CLEAR; n];
            for p in &mut s {
                p.part = 0;
            }
            let v = Vec3::splat(c);
            let pixels = vec![studio::display_radiance(v, ev.exp2()); n];
            bracket(&s, None, &vec![v; n], &pixels, ev, None, |_| {})
        };
        for (n, c, ev, state) in [
            (40, 0., 0., "no_safe_gain"),
            (40, 0., -32., "no_safe_gain"),
            (31, 0., 0., "too_few_pixels"),
            (50, 0.18, 0., "balanced"),
        ] {
            let m = read(n, c, ev);
            assert_eq!(m["state"], state, "{m}");
            assert_eq!(m["selected"], m["baseline"]);
            assert_eq!(
                m["tested"],
                if ev == -32. {
                    4
                } else if n == 40 {
                    7
                } else {
                    1
                }
            );
        }
    }
}
