//! Raw observations, not acceptance labels. Preserve failures as first-class results.
use super::check;
use crate::Result;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AutopilotFault {
    BrokenCoordinates,
    FloatingParts,
    ThinWalls,
    UvSeamArtifacts,
}

/// Acceptance policy is distinct from every measured observation.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RecoveryPolicy {
    pub max_attempts: u16,
    pub min_wall_mm: f64,
    pub max_gap_mm: f64,
    pub max_uv_error: f64,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AssetObservation {
    pub invalid_coordinates: u32,
    pub max_gap_mm: f64,
    pub min_wall_mm: f64,
    pub max_uv_error: f64,
    pub errors: u32,
    pub warnings: u32,
}
impl AssetObservation {
    fn valid(&self) -> bool {
        [self.max_gap_mm, self.min_wall_mm, self.max_uv_error]
            .into_iter()
            .all(|x| x.is_finite() && x >= 0.0)
    }
    pub fn passes(&self, p: &RecoveryPolicy) -> bool {
        self.valid()
            && self.errors == 0
            && self.warnings == 0
            && self.invalid_coordinates == 0
            && self.max_gap_mm <= p.max_gap_mm
            && self.min_wall_mm >= p.min_wall_mm
            && self.max_uv_error <= p.max_uv_error
    }
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AutopilotTrial {
    pub case_id: u32,
    pub fault: AutopilotFault,
    pub rejection: Option<String>,
    pub before_digest: String,
    pub after_rollback_digest: String,
    /// Count of injected invalid edits which escaped the transaction boundary.
    pub invalid_commits: u32,
    /// Server-proposed action name and actual call, not a guessed plan.
    pub proposed_tool: Option<String>,
    pub executed_tool: Option<String>,
    pub attempts: u16,
    pub accepted_edits: u16,
    pub final_digest: String,
    pub observed: Option<AssetObservation>,
    pub elapsed_us: u64,
}
impl AutopilotTrial {
    pub fn recovered(&self, policy: &RecoveryPolicy) -> bool {
        self.rejection
            .as_ref()
            .is_some_and(|s| !s.trim().is_empty())
            && !self.before_digest.trim().is_empty()
            && self.before_digest == self.after_rollback_digest
            && self.invalid_commits == 0
            && self
                .proposed_tool
                .as_ref()
                .is_some_and(|s| !s.trim().is_empty())
            && self.proposed_tool == self.executed_tool
            && self.accepted_edits > 0
            && self.accepted_edits <= self.attempts
            && self.attempts <= policy.max_attempts
            && !self.final_digest.trim().is_empty()
            && self.observed.is_some_and(|v| v.passes(policy))
    }
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AutopilotBenchmarkReport {
    pub input_id: String,
    pub seed: u64,
    pub policy: RecoveryPolicy,
    pub trials: Vec<AutopilotTrial>,
}
impl AutopilotBenchmarkReport {
    /// A well-formed report may describe an unsuccessful run.
    pub fn validate(&self) -> Result<()> {
        let p = self.policy;
        let bounded = |s: &str| !s.trim().is_empty() && s.len() <= 1024;
        check(
            bounded(&self.input_id)
                && (1..=4096).contains(&self.trials.len())
                && (1..=1024).contains(&p.max_attempts)
                && p.min_wall_mm > 0.0
                && [p.min_wall_mm, p.max_gap_mm, p.max_uv_error]
                    .into_iter()
                    .all(|x| x.is_finite() && x >= 0.0),
            "invalid benchmark policy or size",
        )?;
        let mut ids = std::collections::HashSet::new();
        for t in &self.trials {
            check(
                ids.insert(t.case_id)
                    && t.accepted_edits <= t.attempts
                    && [
                        t.before_digest.as_str(),
                        t.after_rollback_digest.as_str(),
                        t.final_digest.as_str(),
                    ]
                    .into_iter()
                    .all(bounded)
                    && [&t.proposed_tool, &t.executed_tool, &t.rejection]
                        .into_iter()
                        .flatten()
                        .all(|s| bounded(s))
                    && t.observed.is_none_or(|o| o.valid()),
                "invalid benchmark observation",
            )?;
        }
        Ok(())
    }
    pub fn recovered_count(&self) -> usize {
        self.trials
            .iter()
            .filter(|t| t.recovered(&self.policy))
            .count()
    }
    pub fn passed(&self) -> bool {
        use AutopilotFault::*;
        self.validate().is_ok()
            && self.recovered_count() == self.trials.len()
            && [BrokenCoordinates, FloatingParts, ThinWalls, UvSeamArtifacts]
                .into_iter()
                .all(|f| self.trials.iter().any(|t| t.fault == f))
    }
}
