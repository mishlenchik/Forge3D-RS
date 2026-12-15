//! Stable, structured diagnostics for kernel estimates and geometry execution.
use crate::ForgeError;
use serde::Serialize;
use std::{collections::BTreeMap, fmt};

/// A finite, signed length suggested for a recipe field. Serialized as a
/// JSON number, not as a string. The private field prevents NaN values.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(transparent)]
pub struct SuggestedMetres(f32);

impl SuggestedMetres {
    pub fn new(value: f32) -> Option<Self> {
        value.is_finite().then_some(Self(value))
    }

    pub fn get(self) -> f32 {
        self.0
    }
}

// Verified finite at construction. All inhabitable values are reflexive.
impl Eq for SuggestedMetres {}

/// Replacements offered for review, never automatically applied. Integer
/// degrees round outward so a suggested interval contains the sampled angle.
/// A diagnostic may offer multiple replacements that should be tried together.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(untagged)]
pub enum KernelSuggestion {
    Integer(u64),
    Metres(SuggestedMetres),
    Pair([u64; 2]),
    /// A complete replacement for a short selection, in caller order.
    Indices(Vec<usize>),
    /// Restore an optional value to its default (JSON null).
    Reset,
}

impl fmt::Display for KernelSuggestion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Integer(n) => write!(f, "{n}"),
            Self::Metres(n) => write!(f, "{}", n.get()),
            Self::Pair(p) => write!(f, "{p:?}"),
            Self::Indices(ids) => write!(f, "{ids:?}"),
            Self::Reset => f.write_str("null"),
        }
    }
}

/// The path is a JSON Pointer relative to the supplied graph or simulation
/// request. Match on `code`, never on prose. For a rejected budget, `requested`
/// is a proven lower bound (saturating at u64::MAX), not an allocation size.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct KernelDiagnostic {
    pub code: &'static str,
    pub path: String,
    pub message: String,
    pub hint: Box<str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub requested: Option<u64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub limit: Option<u64>,
    /// Keys use the same JSON Pointer root as `path`. Re-run validation
    /// after any edits: a local suggestion cannot certify the rest of a DAG.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub suggested_values: Option<Box<BTreeMap<String, KernelSuggestion>>>,
}

impl KernelDiagnostic {
    /// Mount a diagnostic under an already escaped parent JSON Pointer.
    pub fn under(mut self, parent: &str) -> Self {
        self.path.insert_str(0, parent);
        if let Some(values) = &mut self.suggested_values {
            let original = std::mem::take(&mut **values);
            values.extend(original.into_iter().map(|(mut path, value)| {
                path.insert_str(0, parent);
                (path, value)
            }));
        }
        self
    }

    /// Attach a candidate value under an already escaped JSON Pointer.
    pub fn suggest(mut self, path: impl Into<String>, value: KernelSuggestion) -> Self {
        self.suggested_values
            .get_or_insert_with(Box::default)
            .insert(path.into(), value);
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
            hint: hint.into().into_boxed_str(),
            suggested_values: None,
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
