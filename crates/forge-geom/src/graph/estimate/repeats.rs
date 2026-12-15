//! Offer one local edit on budget errors. Base the edit on upper bounds,
//! not the lower bound that caused rejection: a legal copy count alone does
//! not imply that all those copies will fit the mesh and total work limits.
use super::{
    At, GeoNode, KernelDiagnostic, MeshEstimate, CORNERS, FACES, MAX_INSTANCES, VERTICES, WORK,
};
use forge_core::KernelSuggestion;

fn capacity(source: MeshEstimate, prior: u64) -> u64 {
    (MAX_INSTANCES as u64)
        .min(VERTICES / source.vertices.max.max(1))
        .min(FACES / source.faces.max.max(1))
        .min(CORNERS / source.corners.max.max(1))
        .min(WORK.saturating_sub(prior) / source.units().max.max(1))
}

// Preserve the grid's longer axis. The square root is taken after integer
// division, so extreme u32 dimensions never require a float conversion.
fn scale_grid([x, z]: [u32; 2], limit: u64) -> [u64; 2] {
    let (big, small) = (u64::from(x.max(z)), u64::from(x.min(z)));
    debug_assert!(small > 0 && limit > 0 && limit < big * small);
    let major = (limit * big / small).isqrt().clamp(1, limit.min(big));
    let minor = ((major * small + big / 2) / big).clamp(1, small.min(limit / major));
    if x >= z {
        [major, minor]
    } else {
        [minor, major]
    }
}

impl At {
    pub(super) fn budget_hint(
        &self,
        node: &GeoNode,
        sizes: &[MeshEstimate],
        prior: u64,
        mut error: KernelDiagnostic,
    ) -> KernelDiagnostic {
        if error.requested.is_none() {
            return error;
        }
        let source = match *node {
            GeoNode::Recursive { input, .. } | GeoNode::City { input, .. } => input,
            GeoNode::Scatter { instance, .. } => instance,
            _ => return error,
        };
        let limit = capacity(sizes[source], prior);
        if limit == 0 {
            return error;
        }
        let (field, candidate) = match *node {
            GeoNode::City { grid, .. } if u64::from(grid[0]) * u64::from(grid[1]) > limit => {
                ("grid", KernelSuggestion::Pair(scale_grid(grid, limit)))
            }
            GeoNode::Scatter { count, .. } if count as u64 > limit => {
                ("count", KernelSuggestion::Integer(limit))
            }
            GeoNode::Recursive {
                ref branches,
                depth,
                include_intermediate,
                ..
            } => {
                let possible = |&d: &u8| {
                    crate::graph::grammar_size(branches.len(), d, include_intermediate) <= limit
                };
                let Some(depth) = (0..depth).rev().find(possible) else {
                    return error;
                };
                ("depth", KernelSuggestion::Integer(u64::from(depth)))
            }
            _ => return error,
        };
        let value = match candidate {
            KernelSuggestion::Integer(n) => n.to_string(),
            KernelSuggestion::Pair(pair) => format!("{pair:?}"),
        };
        error.hint = format!(
            "try {field} = {value} to fit through this node; recheck later nodes and geometry"
        )
        .into_boxed_str();
        error.suggest(format!("/nodes/{}/{field}", self.0), candidate)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn integer_shrink_never_enlarges_an_axis_or_exceeds_the_limit() {
        for x in [1, 2, 3, 37, 256, 4000, u32::MAX] {
            for z in [1, 2, 3, 35, 289, 7000, u32::MAX] {
                for cap in [1, 2, 3, 4, 17, 256, 499, 99999, 100000] {
                    if u64::from(x) * u64::from(z) <= cap {
                        continue;
                    }
                    let [u, v] = scale_grid([x, z], cap);
                    assert!((1..=u64::from(x)).contains(&u));
                    assert!((1..=u64::from(z)).contains(&v));
                    assert!(u * v <= cap);
                    assert_eq!([v, u], scale_grid([z, x], cap));
                }
            }
        }
    }
}
