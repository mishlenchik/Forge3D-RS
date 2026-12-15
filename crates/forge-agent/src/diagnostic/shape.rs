//! Failure-only schema traversal. Stop at ambiguous unions or the bounded
//! node budget and leave Serde's original diagnosis intact in those cases.
use super::{field, short, EditDiagnostic};
use crate::mcp::catalog::closest;
use serde_json::Value;

const LIMIT: usize = 4_096;
const DEPTH: usize = 48;

pub(super) fn locate(raw: &Value, schema: &Value) -> Option<EditDiagnostic> {
    let mut remaining = LIMIT;
    visit(raw, schema, "", &mut remaining, 0)
}
fn pointer(parent: &str, key: &str) -> String {
    // Never echo an unbounded attacker-controlled key. Point at its parent.
    if key.len() > 128 || parent.len() > 480 {
        return parent.to_owned();
    }
    format!("{parent}/{}", key.replace('~', "~0").replace('/', "~1"))
}
fn accepts(raw: &Value, kind: &str) -> bool {
    match kind {
        "string" => raw.is_string(),
        "number" => raw.is_number(),
        "integer" => raw.is_i64() || raw.is_u64(),
        "boolean" => raw.is_boolean(),
        "array" => raw.is_array(),
        "object" => raw.is_object(),
        "null" => raw.is_null(),
        _ => true,
    }
}
fn variant_error<'a>(
    path: &str,
    value: &str,
    choices: impl Iterator<Item = &'a str>,
) -> EditDiagnostic {
    let choices = choices.take(64).collect::<Vec<_>>();
    let hint = closest(value, choices.iter().copied())
        .map(|candidate| format!("Did you mean {candidate:?}?"))
        .unwrap_or_else(|| format!("Expected one of: {}.", short(&choices.join(", "), 180)));
    field(
        "command.variant",
        path,
        format!("unknown value {:?}", short(value, 64)),
        hint,
    )
}
fn tags(schema: &Value) -> impl Iterator<Item = &str> {
    let kind = &schema["properties"]["type"];
    kind["const"].as_str().into_iter().chain(
        kind["enum"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str),
    )
}
fn visit(
    raw: &Value,
    schema: &Value,
    path: &str,
    budget: &mut usize,
    depth: usize,
) -> Option<EditDiagnostic> {
    if depth > DEPTH || *budget == 0 {
        return None;
    }
    *budget -= 1;
    if let Some(variants) = schema.get("oneOf").and_then(Value::as_array) {
        if variants.iter().all(|v| tags(v).next().is_some()) {
            let key = pointer(path, "type");
            let Some(tag) = raw.get("type").and_then(Value::as_str) else {
                return Some(field(
                    "command.missing_tag",
                    key,
                    "a type tag is required",
                    "Choose a type from this operation's schema.",
                ));
            };
            if let Some(selected) = variants
                .iter()
                .find(|v| tags(v).any(|candidate| candidate == tag))
            {
                return visit(raw, selected, path, budget, depth + 1);
            }
            return Some(variant_error(&key, tag, variants.iter().flat_map(tags)));
        }
        let mut matching = variants
            .iter()
            .filter(|v| v["type"].as_str().is_some_and(|kind| accepts(raw, kind)));
        if let Some(candidate) = matching.next() {
            if matching.next().is_none() {
                return visit(raw, candidate, path, budget, depth + 1);
            }
        }
    }
    if let Some(kind) = schema.get("type").and_then(Value::as_str) {
        if !accepts(raw, kind) {
            return Some(field(
                "command.type",
                path,
                format!("expected {kind}"),
                format!("Provide a JSON {kind}; do not quote numbers or booleans."),
            ));
        }
    }
    if let (Some(value), Some(choices)) =
        (raw.as_str(), schema.get("enum").and_then(Value::as_array))
    {
        if !choices.contains(raw) {
            return Some(variant_error(
                path,
                value,
                choices.iter().filter_map(Value::as_str),
            ));
        }
    }
    if let (Some(values), Some(properties)) = (
        raw.as_object(),
        schema.get("properties").and_then(Value::as_object),
    ) {
        if properties.contains_key("rotation") && properties.contains_key("rotation_deg") {
            if !raw["rotation"].is_null() && !raw["rotation_deg"].is_null() {
                return Some(field(
                    "transform.rotation_conflict",
                    pointer(path, "rotation_deg"),
                    "choose rotation or rotation_deg, not both",
                    "Keep just the quaternion [x,y,z,w] or the three Euler angles in degrees.",
                ));
            }
            if let Some(q) = raw["rotation"].as_array().filter(|q| q.len() == 4) {
                if q.iter().all(|v| v.as_f64() == Some(0.)) {
                    return Some(field(
                        "transform.zero_quaternion",
                        pointer(path, "rotation"),
                        "a zero quaternion cannot encode an orientation",
                        "Use [0,0,0,1] for identity or omit rotation.",
                    ));
                }
            }
        }
        if schema.get("additionalProperties") == Some(&Value::Bool(false)) {
            for key in values.keys().take(*budget) {
                if !properties.contains_key(key) {
                    let hint = closest(key, properties.keys().map(String::as_str))
                        .map(|name| format!("Did you mean {name:?}?"))
                        .unwrap_or_else(|| {
                            "Remove this field or check the operation schema.".into()
                        });
                    return Some(field(
                        "command.unknown_field",
                        pointer(path, key),
                        format!("unknown field {:?}", short(key, 64)),
                        hint,
                    ));
                }
            }
        }
        for key in schema["required"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
        {
            if !values.contains_key(key) {
                return Some(field(
                    "command.required",
                    pointer(path, key),
                    format!("missing field {key:?}"),
                    "Supply the required value; see the per-operation example.",
                ));
            }
        }
        for (name, shape) in properties {
            if let Some(value) = values.get(name) {
                if let Some(error) = visit(value, shape, &pointer(path, name), budget, depth + 1) {
                    return Some(error);
                }
            }
            if *budget == 0 {
                break;
            }
        }
    }
    if let Some(items) = raw.as_array() {
        let n = items.len() as u64;
        let min = schema["minItems"].as_u64().unwrap_or(0);
        let max = schema["maxItems"].as_u64().unwrap_or(u64::MAX);
        if n < min || n > max {
            let hint = if min == max {
                format!("Supply exactly {min} items.")
            } else if n < min {
                format!("Supply at least {min} items.")
            } else {
                format!("Supply at most {max} items.")
            };
            return Some(field(
                "command.length",
                path,
                format!("unexpected array length {n}"),
                hint,
            ));
        }
        if let Some(item) = schema.get("items") {
            for (i, value) in items.iter().enumerate() {
                if *budget == 0 {
                    break;
                }
                if let Some(error) = visit(value, item, &format!("{path}/{i}"), budget, depth + 1) {
                    return Some(error);
                }
            }
        }
    }
    None
}
