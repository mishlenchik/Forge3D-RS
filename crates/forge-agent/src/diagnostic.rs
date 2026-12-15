//! Structured authoring errors. In an MCP call, paths are relative to
//! arguments. In a document they start at the root, not at the failed node.
//! Command numbers are one-based for people, JSON Pointer indices zero-based.
use super::{err, mcp, Command, ForgeError};
use forge_core::KernelDiagnostic;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::fmt;

mod declaration;
mod shape;
pub(crate) use declaration::Declaration;

pub type DiagnosticResult<T> = std::result::Result<T, EditDiagnostic>;

#[derive(Debug, Serialize)]
pub struct EditDiagnostic {
    #[serde(flatten)]
    pub detail: Box<KernelDiagnostic>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub command: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub op: Option<String>,
    /// Bounded samples and complete counts for transactional QA failures.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub qa: Option<Box<Value>>,
}

impl EditDiagnostic {
    pub(crate) fn operation(mut self, op: &str) -> Self {
        if !op.is_empty() {
            self.op = Some(short(op, 64));
        }
        self
    }
    pub(crate) fn at(mut self, index: usize, op: &str) -> Self {
        self.detail = Box::new((*self.detail).under(&format!("/commands/{index}")));
        self.command = Some(index + 1);
        self.operation(op)
    }
}

impl fmt::Display for EditDiagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(index) = self.command {
            write!(f, "command {index}: ")?;
        }
        if self.detail.code == "edit.failed" && self.detail.path.is_empty() {
            return f.write_str(&self.detail.message);
        }
        self.detail.fmt(f)?;
        if let Some(qa) = &self.qa {
            write!(f, "; QA={qa}")?;
        }
        Ok(())
    }
}

impl std::error::Error for EditDiagnostic {}
impl From<KernelDiagnostic> for EditDiagnostic {
    fn from(detail: KernelDiagnostic) -> Self {
        Self {
            detail: Box::new(detail),
            command: None,
            op: None,
            qa: None,
        }
    }
}
impl From<ForgeError> for EditDiagnostic {
    fn from(e: ForgeError) -> Self {
        failed(e.to_string())
    }
}
impl From<std::io::Error> for EditDiagnostic {
    fn from(e: std::io::Error) -> Self {
        field(
            "input.read",
            "",
            e.to_string(),
            "Check that the input exists and is readable.",
        )
    }
}
impl From<EditDiagnostic> for ForgeError {
    fn from(issue: EditDiagnostic) -> Self {
        err(issue.to_string())
    }
}

pub(crate) fn field(
    code: &'static str,
    path: impl Into<String>,
    message: impl Into<String>,
    hint: impl Into<String>,
) -> EditDiagnostic {
    KernelDiagnostic::new(code, path, message, hint).into()
}
pub(crate) fn failed(message: impl Into<String>) -> EditDiagnostic {
    field(
        "edit.failed",
        "",
        message,
        "Inspect the current scene and check the operation's schema before retrying.",
    )
}
fn short(value: &str, limit: usize) -> String {
    let mut chars = value.chars();
    let mut s = chars.by_ref().take(limit).collect::<String>();
    if chars.next().is_some() {
        s.push('…');
    }
    s
}

pub(crate) fn op(raw: &Value) -> &str {
    raw.get("op").and_then(Value::as_str).unwrap_or("")
}

/// Native Serde is the authority. Walk the advertised operation schema only
/// for rejected payloads, to locate nested type errors without reparsing
/// error strings or applying a second validator on successful edits.
pub(crate) fn decode(raw: &Value) -> DiagnosticResult<Command> {
    Command::deserialize(raw).map_err(|cause| {
        let operation = op(raw);
        if operation.is_empty() {
            return field(
                "command.missing_operation",
                "/op",
                "expected a command tagged with op",
                "Use forge3d schema --list, then add an op string to the command.",
            );
        }
        let shape = match mcp::command_schema(operation) {
            Ok(shape) => shape,
            Err(e) => {
                return field(
                    "command.unknown_operation",
                    "/op",
                    e.to_string(),
                    "Use a name from forge3d schema --list.",
                )
                .operation(operation)
            }
        };
        shape::locate(raw, &shape)
            .unwrap_or_else(|| {
                field(
                    "command.invalid",
                    "",
                    short(&cause.to_string(), 300),
                    format!("Compare with forge3d schema --op {operation} --format yaml-example."),
                )
            })
            .operation(operation)
    })
}

pub(crate) fn decode_batch(values: Vec<Value>) -> DiagnosticResult<Vec<(String, Command)>> {
    values
        .into_iter()
        .enumerate()
        .map(|(index, raw)| {
            let operation = op(&raw);
            decode(&raw)
                .map(|command| (operation.to_owned(), command))
                .map_err(|issue| issue.at(index, operation))
        })
        .collect()
}

pub(crate) fn primitive_error(
    primitive: &forge_geom::Primitive,
    cause: ForgeError,
) -> EditDiagnostic {
    use forge_geom::Primitive::*;
    let path = match primitive {
        Box { size } => size
            .to_array()
            .into_iter()
            .position(|n| !(n.is_finite() && n > 0.))
            .map(|i| format!("/primitive/size/{i}"))
            .unwrap_or_else(|| "/primitive/size".into()),
        UvSphere { radius, .. }
        | Icosphere { radius, .. }
        | Cylinder { radius, .. }
        | Cone { radius, .. }
            if !radius.is_finite() || *radius <= 0. =>
        {
            "/primitive/radius".into()
        }
        Cylinder { height, .. } | Cone { height, .. } if !height.is_finite() || *height <= 0. => {
            "/primitive/height".into()
        }
        _ => "/primitive".into(),
    };
    field(
        "primitive.invalid",
        path,
        cause.to_string(),
        "Use finite positive dimensions in metres and valid tessellation for this primitive.",
    )
}
