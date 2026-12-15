//! Segment validation is shared by authoring and prepared playback. Only
//! handles on an active Bezier span constrain its time parameterization.
use super::{AnimationCurve, CurveInterpolation, CurveKey, CurveModifier, ForgeError, Result};
use crate::{KernelDiagnostic, KernelSuggestion};

fn default_times(start: f32, end: f32) -> (f64, f64) {
    let (a, b) = (f64::from(start), f64::from(end));
    let third = (b - a) / 3.;
    (a + third, b - third)
}

impl CurveKey {
    /// Absolute (seconds, value) controls for the outgoing Bezier segment.
    /// Compute omitted controls in f64: rounding their timestamps back to
    /// f32 can change the shape of a short segment far from the time origin.
    pub fn segment_handles(&self, next: &Self) -> (glam::DVec2, glam::DVec2) {
        let (outgoing, incoming) = default_times(self.time_s, next.time_s);
        (
            self.out_handle.map_or_else(
                || glam::DVec2::new(outgoing, f64::from(self.value)),
                |p| p.as_dvec2(),
            ),
            next.in_handle.map_or_else(
                || glam::DVec2::new(incoming, f64::from(next.value)),
                |p| p.as_dvec2(),
            ),
        )
    }
}

fn handles(
    i: usize,
    start: &CurveKey,
    end: &CurveKey,
) -> std::result::Result<(), KernelDiagnostic> {
    let (b, c) = start.segment_handles(end);
    let valid =
        |x: f64, y: f64| f64::from(start.time_s) <= x && x <= y && y <= f64::from(end.time_s);
    if valid(b.x, c.x) {
        return Ok(());
    }
    let (left, right) = default_times(start.time_s, end.time_s);
    // Prefer clearing one control when that suffices. An explicit null and
    // an omitted handle both restore the canonical control for this span.
    let reset_out = start.out_handle.is_some() && (valid(left, c.x) || !valid(b.x, right));
    let reset_in = end.in_handle.is_some() && (!reset_out || !valid(left, c.x));
    let outgoing = format!("/keys/{i}/out_handle");
    let incoming = format!("/keys/{}/in_handle", i + 1);
    let path = if reset_out { &outgoing } else { &incoming };
    let mut issue = KernelDiagnostic::new(
        "curve.handle_order",
        format!("{path}/0"),
        "non-monotone Bezier handle times",
        format!(
            "keep {} <= out <= in <= {} seconds, or reset the marked handles to null",
            start.time_s, end.time_s
        ),
    );
    if reset_out {
        issue = issue.suggest(outgoing, KernelSuggestion::Reset);
    }
    if reset_in {
        issue = issue.suggest(incoming, KernelSuggestion::Reset);
    }
    Err(issue)
}

impl AnimationCurve {
    pub fn validate(&self) -> Result<()> {
        self.validate_detailed().map_err(|_| {
            ForgeError("invalid animation curve keys, times, handles, or modifiers".into())
        })
    }

    /// Verify all spans and modifiers once, with pointers relative to this
    /// curve. Does not change any keys or evaluate the animated values.
    pub fn validate_detailed(&self) -> std::result::Result<(), KernelDiagnostic> {
        if self.keys.is_empty() {
            return Err(KernelDiagnostic::new(
                "curve.empty",
                "/keys",
                "invalid curve, time or key order",
                "supply at least one finite time/value key",
            ));
        }
        for (i, key) in self.keys.iter().enumerate() {
            if !key.time_s.is_finite() || (i > 0 && self.keys[i - 1].time_s >= key.time_s) {
                return Err(KernelDiagnostic::new(
                    "curve.key_time",
                    format!("/keys/{i}/time_s"),
                    "invalid curve, time or key order",
                    "use finite times in strictly increasing order",
                ));
            }
            if !key.value.is_finite() {
                return Err(KernelDiagnostic::new(
                    "curve.key_value",
                    format!("/keys/{i}/value"),
                    "invalid curve, time or key order",
                    "use a finite key value",
                ));
            }
            for (name, handle) in [("in_handle", key.in_handle), ("out_handle", key.out_handle)] {
                if let Some(v) = handle.filter(|v| !v.is_finite()) {
                    let path = format!("/keys/{i}/{name}");
                    let axis = usize::from(v.x.is_finite());
                    return Err(KernelDiagnostic::new(
                        "curve.handle",
                        format!("{path}/{axis}"),
                        "invalid curve, time or key order",
                        "use finite [time, value] or null",
                    )
                    .suggest(path, KernelSuggestion::Reset));
                }
            }
        }
        for (i, span) in self.keys.windows(2).enumerate() {
            if span[0].interpolation == CurveInterpolation::Bezier {
                handles(i, &span[0], &span[1])?;
            }
        }
        for (i, modifier) in self.modifiers.iter().enumerate() {
            if let CurveModifier::Noise {
                amplitude,
                frequency_hz,
                ..
            } = *modifier
            {
                if !amplitude.is_finite() || amplitude < 0. {
                    return Err(KernelDiagnostic::new(
                        "curve.noise_amplitude",
                        format!("/modifiers/{i}/amplitude"),
                        "invalid curve noise",
                        "use a finite, nonnegative amplitude",
                    ));
                }
                if !frequency_hz.is_finite() || frequency_hz <= 0. {
                    return Err(KernelDiagnostic::new(
                        "curve.noise_frequency",
                        format!("/modifiers/{i}/frequency_hz"),
                        "invalid curve noise",
                        "use a finite, positive frequency in hertz",
                    ));
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Vec2;
    use serde_json::json;

    fn span() -> AnimationCurve {
        serde_json::from_value(json!({"keys":[
            {"time_s":0,"value":-1,"interpolation":"bezier"},
            {"time_s":1,"value":2}
        ]}))
        .unwrap()
    }

    #[test]
    fn suggested_handle_resets_fix_all_bad_pairs_without_changing_keyframes() {
        for out in [
            None,
            Some(-0.1),
            Some(0.),
            Some(0.1),
            Some(0.6),
            Some(0.99),
            Some(1.1),
        ] {
            for input in [
                None,
                Some(-0.5),
                Some(0.1),
                Some(0.55),
                Some(0.7),
                Some(1.),
                Some(1.1),
            ] {
                let mut curve = span();
                curve.keys[0].out_handle = out.map(|x| Vec2::new(x, 0.));
                curve.keys[1].in_handle = input.map(|x| Vec2::new(x, 1.));
                let (a, b) = curve.keys[0].segment_handles(&curve.keys[1]);
                let valid = 0. <= a.x && a.x <= b.x && b.x <= 1.;
                assert_eq!(curve.validate().is_ok(), valid);
                let Err(issue) = curve.validate_detailed() else {
                    continue;
                };
                let mut wire = serde_json::to_value(&curve).unwrap();
                assert!(wire.pointer(&issue.path).is_some());
                let edits = serde_json::to_value(issue.suggested_values.unwrap()).unwrap();
                for (path, value) in edits.as_object().unwrap() {
                    assert!(value.is_null());
                    *wire.pointer_mut(path).unwrap() = value.clone();
                }
                let corrected: AnimationCurve = serde_json::from_value(wire).unwrap();
                corrected.validate_detailed().unwrap();
                for (a, b) in curve.keys.iter().zip(&corrected.keys) {
                    assert_eq!(
                        (a.time_s, a.value, a.interpolation),
                        (b.time_s, b.value, b.interpolation)
                    );
                }
                curve.keys[0].interpolation = CurveInterpolation::Stepped;
                curve.validate().unwrap();
            }
        }
    }

    #[test]
    fn invalid_fields_are_addressed_individually_and_extreme_finite_times_do_not_overflow() {
        let mut curve = span();
        curve.keys[1].time_s = 0.;
        assert_eq!(
            curve.validate_detailed().unwrap_err().path,
            "/keys/1/time_s"
        );
        curve.keys[0].time_s = -f32::MAX;
        curve.keys[1].time_s = f32::MAX;
        let (b, c) = curve.keys[0].segment_handles(&curve.keys[1]);
        assert!(b.is_finite() && c.is_finite() && b.x < c.x);
        curve.validate().unwrap();
        curve.keys[1].in_handle = Some(Vec2::new(0., f32::NAN));
        assert_eq!(
            curve.validate_detailed().unwrap_err().path,
            "/keys/1/in_handle/1"
        );
        curve.keys[1].in_handle = None;
        curve.modifiers.push(CurveModifier::Noise {
            frequency_hz: 0.,
            amplitude: 0.5,
            seed: 0,
        });
        assert_eq!(
            curve.validate_detailed().unwrap_err().path,
            "/modifiers/0/frequency_hz"
        );
    }
}
