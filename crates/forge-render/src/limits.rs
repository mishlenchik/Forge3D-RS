//! Output-space budgets for render requests. Beauty has no text or sheet
//! panels; composition thumbnails need not allocate a full diagnostic sheet.
use super::RenderOptions;
use forge_core::{ForgeError, KernelDiagnostic, KernelSuggestion::Integer};

const LIBRARY_SIDE: u32 = 8192;
const SINGLE_PIXELS: u64 = 12_000_000;
const SHEET_PIXELS: u64 = 24_000_000;
pub(super) const FOUR_SAMPLE_PIXELS: u64 = SINGLE_PIXELS / 4;
pub(super) const AUTO_FOUR_SAMPLE_PIXELS: u64 = 530_000;

impl RenderOptions {
    /// CLI and MCP limit. The native Rust rendering API supports up to 8192.
    pub const PREVIEW_MAX_SIDE: u32 = 4096;
    /// Smallest clean single-frame render in either orientation.
    pub const BEAUTY_MIN_SIDE: u32 = 64;
    /// Keep type, callouts and guides legible in diagnostic views.
    pub const SHEET_MIN_SIZE: [u32; 2] = [640, 480];

    /// Validate requested CLI/MCP dimensions before loading any geometry
    /// or textures. Returns the resolved sample count (one for sheets).
    pub fn preview_samples(
        self,
        beauty: bool,
        samples: Option<u32>,
    ) -> Result<u32, KernelDiagnostic> {
        self.check(beauty, samples, Self::PREVIEW_MAX_SIDE, SINGLE_PIXELS)
    }

    pub(super) fn validate_sheet(self, single: bool) -> forge_core::Result<()> {
        let pixels = if single { SINGLE_PIXELS } else { SHEET_PIXELS };
        self.check(false, None, LIBRARY_SIDE, pixels)
            .map(|_| ())
            .map_err(|e| ForgeError(e.to_string()))
    }
    pub(super) fn validate_beauty(self, samples: Option<u32>) -> forge_core::Result<u32> {
        self.check(true, samples, LIBRARY_SIDE, SINGLE_PIXELS)
            .map_err(|e| ForgeError(e.to_string()))
    }
    fn check(
        self,
        beauty: bool,
        samples: Option<u32>,
        max_side: u32,
        area: u64,
    ) -> Result<u32, KernelDiagnostic> {
        if !beauty && samples.is_some() {
            return Err(KernelDiagnostic::new(
                "render.mode",
                "/samples",
                "samples requires beauty=true",
                "Omit samples for a sheet or select Beauty mode.",
            ));
        }
        if samples.is_some_and(|n| !matches!(n, 1 | 4)) {
            return Err(KernelDiagnostic::new(
                "render.samples",
                "/samples",
                "beauty samples must be 1 or 4",
                "Use 1 for a fast preview, 4 up to 3 MP, or omit for automatic sampling.",
            )
            .suggest("/samples", Integer(1)));
        }
        let [min_w, min_h] = if beauty {
            [Self::BEAUTY_MIN_SIDE; 2]
        } else {
            Self::SHEET_MIN_SIZE
        };
        let mode = if beauty { "beauty" } else { "diagnostic" };
        let [w, h] = [self.width, self.height];
        let pixels = u64::from(w) * u64::from(h);
        let target = samples.unwrap_or(if beauty && pixels <= AUTO_FOUR_SAMPLE_PIXELS {
            4
        } else {
            1
        });
        let budget = if target == 4 {
            FOUR_SAMPLE_PIXELS
        } else {
            area
        };
        let issue = if let Some((name, n, min)) = [("width", w, min_w), ("height", h, min_h)]
            .into_iter()
            .find(|(_, n, min)| *n < *min || *n > max_side)
        {
            KernelDiagnostic::new("render.dimension",format!("/{name}"),
                format!("{mode} {name} {n} is outside {min}..={max_side} pixels"),
                format!("Use at least {min_w}×{min_h}, up to {max_side} per side and {} MP at this sample count.",budget/1_000_000))
        } else if pixels > budget {
            // When practical, keep both the requested framing and resolution.
            if target == 4 && pixels <= area {
                return Err(KernelDiagnostic::new(
                    "render.sample_budget",
                    "/samples",
                    "four-sample beauty limited to 3 MP output",
                    "Use one sample at this size or reduce the output to at most 3 MP.",
                )
                .budget(pixels, budget)
                .suggest("/samples", Integer(1)));
            }
            KernelDiagnostic::new("render.pixel_budget","",format!("{mode} output exceeds {} MP",budget/1_000_000),
                "Reduce both dimensions together. Budget counts output pixels, not channels or bytes.").budget(pixels,budget)
        } else {
            return Ok(target);
        };
        Err(self.fit(issue, [min_w, min_h], max_side, budget))
    }

    /// Allowed per-frame extent and sample count of an MCP motion strip.
    pub const STRIP_SIDE: [u32; 2] = [96, 1600];
    pub const STRIP_FRAMES: [usize; 2] = [2, 12];

    /// Check a whole motion request before evaluating any poses.
    pub fn preview_strip(self, frames: usize) -> Result<(), KernelDiagnostic> {
        self.strip_bounds(frames, Self::STRIP_FRAMES, Self::STRIP_SIDE[1])
    }

    pub(super) fn strip_bounds(
        self,
        frames: usize,
        [min_frames, max_frames]: [usize; 2],
        max_side: u32,
    ) -> Result<(), KernelDiagnostic> {
        const STRIP_PIXELS: u64 = 30_000_000;
        if !(min_frames..=max_frames).contains(&frames) {
            return Err(KernelDiagnostic::new(
                "render.strip_count",
                "/times_s",
                format!("expected {min_frames}..={max_frames} strip frames, got {frames}"),
                "Use ordered, nonnegative sample times within the clip.",
            ));
        }
        let min = Self::STRIP_SIDE[0];
        let pixels = u64::from(self.width) * u64::from(self.height);
        let requested = pixels.saturating_mul(frames as u64);
        let issue = if let Some((key, n)) = [("width", self.width), ("height", self.height)]
            .into_iter()
            .find(|(_, n)| !(min..=max_side).contains(n))
        {
            KernelDiagnostic::new(
                "render.dimension",
                format!("/{key}"),
                format!("strip {key} {n} is outside {min}..={max_side} pixels"),
                "Limit the area of all frames combined to 30 MP.",
            )
        } else if requested > STRIP_PIXELS {
            KernelDiagnostic::new(
                "render.strip_budget",
                "",
                format!("{frames} frames exceed the shared 30 MP strip budget"),
                "Reduce both frame dimensions or sample fewer times.",
            )
            .budget(requested, STRIP_PIXELS)
        } else {
            return Ok(());
        };
        Err(self.fit(issue, [min; 2], max_side, STRIP_PIXELS / frames as u64))
    }

    fn fit(
        self,
        issue: KernelDiagnostic,
        [min_w, min_h]: [u32; 2],
        max_side: u32,
        budget: u64,
    ) -> KernelDiagnostic {
        let [w, h] = [self.width, self.height];
        // A single suggestion must clear both axis and area limits. Clamp
        // impossible axes before computing the largest proportional fit.
        let mut x = w.clamp(min_w, max_side);
        let mut y = h.clamp(min_h, max_side);
        let span = u64::from(x) * u64::from(y);
        if span > budget {
            let scale = (budget as f64 / span as f64).sqrt();
            x = ((x as f64 * scale) as u32).max(min_w);
            y = ((y as f64 * scale) as u32).max(min_h);
            // Very wide/tall native sheets may hit a legibility minimum.
            x = x.min((budget / y as u64) as u32);
            if x < min_w {
                x = min_w;
                y = y.min((budget / x as u64) as u32);
            }
        }
        let mut adjusted = issue;
        if x != w {
            adjusted = adjusted.suggest("/width", Integer(x as u64));
        }
        if y != h {
            adjusted = adjusted.suggest("/height", Integer(y as u64));
        }
        adjusted
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn dims(width: u32, height: u32) -> RenderOptions {
        RenderOptions { width, height }
    }
    #[test]
    fn strips_share_one_pixel_budget_and_suggestions_keep_the_sample_count() {
        assert_eq!(dims(96, 96).preview_strip(2), Ok(()));
        assert_eq!(dims(1600, 1600).preview_strip(11), Ok(()));
        let issue = dims(1600, 1600).preview_strip(12).unwrap_err();
        assert_eq!(issue.code, "render.strip_budget");
        assert_eq!(
            (issue.requested, issue.limit),
            (Some(30_720_000), Some(30_000_000))
        );
        assert_eq!(
            dims(1600, 1600).preview_strip(13).unwrap_err().path,
            "/times_s"
        );
        assert_eq!(dims(96, 96).preview_strip(0).unwrap_err().path, "/times_s");
        let inputs = [
            0,
            1,
            95,
            96,
            101,
            384,
            512,
            1152,
            1576,
            1582,
            1600,
            1601,
            2048,
            u32::MAX,
        ];
        for n in [2, 11, 12] {
            for width in inputs {
                for height in inputs {
                    let allowed = (96..=1600).contains(&width)
                        && (96..=1600).contains(&height)
                        && width * height * n as u32 <= 30_000_000;
                    let result = dims(width, height).preview_strip(n);
                    assert_eq!(result.is_ok(), allowed);
                    if let Err(issue) = result {
                        let mut corrected = dims(width, height);
                        for (path, value) in *issue.suggested_values.unwrap() {
                            let Integer(k) = value else {
                                panic!("bad recovery type")
                            };
                            match path.as_str() {
                                "/width" => corrected.width = k as u32,
                                "/height" => corrected.height = k as u32,
                                _ => panic!("only resolution may change"),
                            }
                        }
                        assert_eq!(corrected.preview_strip(n), Ok(()));
                    }
                }
            }
        }
        assert_eq!(dims(2048, 2048).strip_bounds(7, [1, 48], 2048), Ok(()));
        assert!(dims(2048, 2048).strip_bounds(8, [1, 48], 2048).is_err());
    }
    #[test]
    fn beauty_and_sheet_extents_are_different_and_never_expand_existing_upper_bounds() {
        assert_eq!(dims(64, 64).preview_samples(true, None), Ok(4));
        assert_eq!(dims(530, 1000).preview_samples(true, None), Ok(4));
        assert_eq!(dims(531, 1000).preview_samples(true, None), Ok(1));
        assert_eq!(dims(640, 400).preview_samples(true, Some(1)), Ok(1));
        assert_eq!(
            dims(640, 400)
                .preview_samples(false, None)
                .unwrap_err()
                .path,
            "/height"
        );
        assert_eq!(dims(640, 480).preview_samples(false, None), Ok(1));
        assert_eq!(
            dims(64, 64)
                .preview_samples(true, Some(2))
                .unwrap_err()
                .code,
            "render.samples"
        );
        assert_eq!(
            dims(640, 480)
                .preview_samples(false, Some(1))
                .unwrap_err()
                .code,
            "render.mode"
        );
        assert_eq!(dims(2000, 1500).preview_samples(true, Some(4)), Ok(4));
        assert_eq!(dims(3000, 4000).preview_samples(true, Some(1)), Ok(1));
        assert!(dims(8192, 480).validate_beauty(None).is_ok());
        assert!(dims(8193, 480).validate_beauty(None).is_err());
        assert!(dims(6000, 4000).validate_sheet(false).is_ok());
        assert!(dims(6000, 4001).validate_sheet(false).is_err());
        assert!(dims(6000, 4000).validate_sheet(true).is_err());
    }

    #[test]
    fn dimension_suggestions_jointly_fit_axis_pixel_and_sample_budgets() {
        let edges = [
            0,
            1,
            63,
            64,
            96,
            320,
            479,
            480,
            639,
            640,
            768,
            1500,
            2000,
            2001,
            3000,
            4000,
            4096,
            4097,
            8192,
            u32::MAX,
        ];
        for w in edges {
            for h in edges {
                for (beauty, samples) in [
                    (false, None),
                    (true, None),
                    (true, Some(4)),
                    (true, Some(1)),
                ] {
                    let mut cfg = dims(w, h);
                    let Err(issue) = cfg.preview_samples(beauty, samples) else {
                        continue;
                    };
                    let mut requested = samples;
                    for (path, suggestion) in *issue.suggested_values.unwrap() {
                        let Integer(n) = suggestion else {
                            panic!("expected integer replacement");
                        };
                        let value = u32::try_from(n).unwrap();
                        match path.as_str() {
                            "/samples" => requested = Some(value),
                            "/width" => cfg.width = value,
                            "/height" => cfg.height = value,
                            _ => panic!("unexpected field"),
                        }
                    }
                    cfg.preview_samples(beauty, requested)
                        .unwrap_or_else(|e| panic!("{w}×{h} {samples:?}: {e}"));
                }
            }
        }
    }
}
