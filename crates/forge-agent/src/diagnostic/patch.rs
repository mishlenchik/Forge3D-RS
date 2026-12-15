//! Small RFC 6902 proposals for model clients. Project only the numeric
//! targets in a typed kernel diagnostic, never an entire edit or scene.
//! Do not use the normalized/f32 command as the source of `test` values.
use super::EditDiagnostic;
use forge_core::{KernelDiagnostic, KernelSuggestion};
use serde_json::{json, Value};

const MAX_CHANGES: usize = 4;
const MAX_ARRAY: usize = 64;
const MAX_PATCH_BYTES: usize = 4096;

fn compact_number(value: &Value) -> bool {
    value.is_number()
        || value
            .as_array()
            .is_some_and(|items| items.len() <= MAX_ARRAY && items.iter().all(Value::is_number))
}

fn ancestor(path: &str, other: &str) -> bool {
    other
        .strip_prefix(path)
        .is_some_and(|rest| rest.starts_with('/'))
}

fn build(detail: &KernelDiagnostic, source: &Value) -> Option<Box<[Value]>> {
    let values = detail.suggested_values.as_deref()?;
    if values.is_empty() || values.len() > MAX_CHANGES {
        return None;
    }
    // One stale or unsupported member invalidates the *whole* proposal.
    // Check every test before the first replacement, including two-handle
    // Bezier repairs and coupled slope/curvature constraints.
    let mut tests = Vec::with_capacity(2 * values.len());
    let mut edits = Vec::with_capacity(values.len());
    for (pointer, replacement) in values {
        if pointer.len() > 256
            || pointer.strip_prefix('/')?.split('/').any(|token| {
                token.is_empty()
                    || !token
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || b == b'_')
            })
            || values.keys().any(|other| ancestor(pointer, other))
            || matches!(replacement, KernelSuggestion::Indices(ids) if ids.len() > MAX_ARRAY)
        {
            return None;
        }
        let old = source.pointer(pointer)?;
        if !compact_number(old) {
            return None;
        }
        let new = serde_json::to_value(replacement).ok()?;
        if &new == old
            || !new.is_null() && (!compact_number(&new) || old.is_array() != new.is_array())
        {
            return None;
        }
        tests.push(json!({"op":"test","path":pointer,"value":old}));
        edits.push(json!({"op":"replace","path":pointer,"value":new}));
    }
    tests.extend(edits);
    (serde_json::to_vec(&tests).ok()?.len() <= MAX_PATCH_BYTES).then(|| tests.into_boxed_slice())
}

impl EditDiagnostic {
    pub(crate) fn with_patch(mut self, source: &Value) -> Self {
        self.suggested_patch = build(&self.detail, source);
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn proposals_omit_ambiguous_large_private_or_missing_targets_as_a_unit() {
        let issue = |path: &str| {
            KernelDiagnostic::new("test", "", "", "").suggest(path, KernelSuggestion::Integer(2))
        };
        let input = json!({"ok":1,"same":2,"name":"private.png","array":[1,2],"long":vec![1;65],
            "nested":[[1,2]],"object":{"id":"don't echo"},"escaped/key":7,"":9});
        let valid = issue("/ok");
        assert_eq!(
            &*build(&valid, &input).unwrap(),
            &[
                json!({"op":"test","path":"/ok","value":1}),
                json!({"op":"replace","path":"/ok","value":2})
            ]
        );
        for path in [
            "",
            "/",
            "/same",
            "/name",
            "/missing",
            "/long",
            "/nested",
            "/object",
            "/escaped~1key",
            "/array/5",
        ] {
            let bad = issue(path).suggest("/ok", KernelSuggestion::Integer(2));
            assert!(build(&bad, &input).is_none(), "{path}");
        }
        assert!(build(
            &issue("/array/0").suggest("/array", KernelSuggestion::Pair([2, 3])),
            &input
        )
        .is_none());
        assert!(build(
            &issue("/ok").suggest("/array", KernelSuggestion::Indices(vec![0; 65])),
            &input
        )
        .is_none());
        let huge = json!({"array":vec![u64::MAX;64],"b":vec![u64::MAX;64],"c":vec![u64::MAX;64]});
        let three = KernelDiagnostic::new("test", "", "", "")
            .suggest(
                "/array",
                KernelSuggestion::Indices(vec![usize::MAX - 1; 64]),
            )
            .suggest("/b", KernelSuggestion::Indices(vec![usize::MAX - 1; 64]))
            .suggest("/c", KernelSuggestion::Indices(vec![usize::MAX - 1; 64]));
        assert!(build(&three, &huge).is_none());
    }
}
