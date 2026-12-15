//! Stable, structured diagnostics for read-only kernel estimates.
use crate::ForgeError;
use serde::Serialize;
use std::fmt;

/// The path is a JSON Pointer relative to the supplied graph or simulation
/// request. Match on `code`, never on prose. For a rejected budget, `requested`
/// is a proven lower bound (saturating at u64::MAX), not an allocation size.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct KernelDiagnostic {
    pub code: &'static str,
    pub path: String,
    pub message: String,
    pub hint: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub requested: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub limit: Option<u64>,
}

impl KernelDiagnostic {
    /// Mount a diagnostic under an already escaped parent JSON Pointer.
    pub fn under(mut self, parent: &str) -> Self {
        self.path.insert_str(0, parent);
        self
    }
    pub fn new(
        code: &'static str,
        path: impl Into<String>,
        message: impl Into<String>,
        hint: impl Into<String>,
    ) -> Self {
        Self {
            code,
            path: path.into(),
            message: message.into(),
            hint: hint.into(),
            requested: None,
            limit: None,
        }
    }

    /// Attach the proven lower bound and permitted maximum.
    pub fn budget(mut self, requested: u64, limit: u64) -> Self {
        self.requested = Some(requested);
        self.limit = Some(limit);
        self
    }
}

impl fmt::Display for KernelDiagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "[{}] {}: {}", self.code, self.path, self.message)?;
        if let (Some(requested), Some(limit)) = (self.requested, self.limit) {
            write!(f, " (requires at least {requested}, limit {limit})")?;
        }
        write!(f, "; {}", self.hint)
    }
}

impl std::error::Error for KernelDiagnostic {}

impl From<KernelDiagnostic> for ForgeError {
    fn from(error: KernelDiagnostic) -> Self {
        Self(error.to_string())
    }
}
