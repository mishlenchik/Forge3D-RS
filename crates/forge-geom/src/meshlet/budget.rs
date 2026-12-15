//! Reusable full-coverage cuts for an interactive preview. Never discard
//! a low-priority patch: replace a parent by *all* children, or keep it.
use super::{LodNode, LodView, MeshletHierarchy};
use forge_core::Result;
use serde::Serialize;
use std::{cmp::Reverse, collections::BinaryHeap};

/// Borrowed until the next call to [MeshletSelector::select_lod]. Each
/// cluster ID indexes [MeshletHierarchy::meshlets]. Its global triangles
/// address original render vertices, preserving UV and normal assignments.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct BudgetedLod<'a> {
    pub meshlets: &'a [usize],
    pub triangle_count: usize,
    /// Smallest full cut in this hierarchy, independent of camera position.
    pub minimum_triangles: usize,
    /// False only if even the coarsest complete cut exceeds the allowance.
    pub within_budget: bool,
    /// True if this is exactly the unrestricted screen-error selection.
    /// Independent of `within_budget`: a distant view may already be minimal.
    pub target_met: bool,
}

/// Per-view scratch. Reuse across camera moves or different hierarchies.
/// Buffers grow to a high-water mark, never hold references to the source,
/// and require no revalidation of mesh positions or vertex attributes.
#[derive(Default)]
pub struct MeshletSelector {
    ids: Vec<usize>,
    split: Vec<bool>,
    // Positive IEEE-754 bit patterns order like their floating values.
    // At equal priority refine coarser levels, then lower Morton IDs.
    pending: BinaryHeap<(u64, u8, Reverse<usize>)>,
}

struct Request<'a> {
    tree: &'a MeshletHierarchy,
    view: LodView,
    focal: f64,
}

impl MeshletHierarchy {
    /// Exact lower bound for a cut covering every patch. Grouping nodes
    /// already count all children; a replacement strictly reduces this sum.
    pub fn minimum_triangles(&self) -> usize {
        self.roots
            .iter()
            .map(|&id| self.nodes[id].triangle_count)
            .sum()
    }
}

impl LodNode {
    // Use the same error comparison for unrestricted, visible and
    // budgeted selectors. A view inside a node asks for maximum priority.
    pub(super) fn requested_error(&self, view: LodView, focal: f64) -> Option<f64> {
        if self.children.is_empty() {
            return None;
        }
        if self.meshlets.is_empty() {
            return Some(f64::INFINITY);
        }
        let near = self.sphere.center.as_dvec3().distance(view.eye.as_dvec3())
            - f64::from(self.sphere.radius);
        if near <= 0. {
            return Some(f64::INFINITY);
        }
        let projected = f64::from(self.error_m) * focal;
        if view.max_error_px > 0. && projected <= near * f64::from(view.max_error_px) {
            None
        } else {
            Some(projected / near)
        }
    }
}

impl MeshletSelector {
    /// Return a complete, crack-free cut in the original traversal order.
    /// First try the requested [LodView] unchanged. If too expensive, refine
    /// the largest projected errors first, skipping replacements that do
    /// not fit. This is a deterministic greedy choice, not a global optimum.
    /// Even a zero allowance returns the cheapest complete cut, explicitly
    /// marked over budget. Drop the preview or revise its budget in that case.
    /// This is render-only geometry, never an editing or simulation proxy.
    pub fn select_lod(
        &mut self,
        tree: &MeshletHierarchy,
        view: LodView,
        max_triangles: usize,
    ) -> Result<BudgetedLod<'_>> {
        let request = Request {
            tree,
            view,
            focal: view.focal_length()?,
        };
        self.ids.clear();
        self.pending.clear();
        let minimum_triangles = tree.minimum_triangles();
        let limit = max_triangles.max(minimum_triangles);
        let mut triangle_count = 0;
        let target_met = tree
            .roots
            .iter()
            .all(|&id| self.try_target(&request, id, limit, &mut triangle_count));
        if !target_met {
            self.ids.clear();
            self.split.resize(tree.nodes.len(), false);
            triangle_count = minimum_triangles;
            for &id in &tree.roots {
                self.offer(&request, id);
            }
            while triangle_count < limit {
                let Some((_, _, Reverse(id))) = self.pending.pop() else {
                    break;
                };
                let node = &tree.nodes[id];
                let children: usize = node
                    .children
                    .iter()
                    .map(|&c| tree.nodes[c].triangle_count)
                    .sum();
                let cost = children - node.triangle_count;
                if cost > limit - triangle_count {
                    continue;
                }
                triangle_count += cost;
                self.split[id] = true;
                for &child in &node.children {
                    self.offer(&request, child);
                }
            }
            for &id in &tree.roots {
                self.emit(tree, id);
            }
        }
        Ok(BudgetedLod {
            meshlets: &self.ids,
            triangle_count,
            minimum_triangles,
            within_budget: triangle_count <= max_triangles,
            target_met,
        })
    }

    // Recursion depth is bounded by MeshletConfig::max_levels (at most 16).
    fn try_target(&mut self, r: &Request<'_>, id: usize, limit: usize, count: &mut usize) -> bool {
        let node = &r.tree.nodes[id];
        if node.requested_error(r.view, r.focal).is_some() {
            return node
                .children
                .iter()
                .all(|&child| self.try_target(r, child, limit, count));
        }
        if node.triangle_count > limit - *count {
            return false;
        }
        *count += node.triangle_count;
        self.ids.extend(node.meshlets.clone());
        true
    }

    fn offer(&mut self, r: &Request<'_>, id: usize) {
        let node = &r.tree.nodes[id];
        if node.meshlets.is_empty() {
            for &child in &node.children {
                self.offer(r, child);
            }
            return;
        }
        // Only reachable nodes need resetting, even when the previous
        // frame chose an entirely different tree or a much finer cut.
        self.split[id] = false;
        if let Some(error) = node.requested_error(r.view, r.focal) {
            self.pending
                .push((error.to_bits(), node.level, Reverse(id)));
        }
    }

    fn emit(&mut self, tree: &MeshletHierarchy, id: usize) {
        let node = &tree.nodes[id];
        if node.meshlets.is_empty() || self.split[id] {
            for &child in &node.children {
                self.emit(tree, child);
            }
        } else {
            self.ids.extend(node.meshlets.clone());
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::Primitive;
    use forge_core::Vec3;

    #[test]
    fn warmed_camera_path_reuses_all_three_buffers() {
        let mesh = Primitive::Torus {
            major_radius: 1.,
            minor_radius: 0.2,
            segments: 64,
            sides: 24,
        }
        .evaluate_detailed()
        .unwrap();
        let tree = MeshletHierarchy::new(&mesh).unwrap();
        let mut scratch = MeshletSelector::default();
        let min = tree.minimum_triangles();
        let run = |scratch: &mut MeshletSelector| {
            for i in 0..24 {
                let eye = Vec3::new(0.1 * i as f32, 0.2, 0.);
                let view = LodView {
                    eye,
                    vertical_fov_deg: 60.,
                    viewport_height_px: 720,
                    max_error_px: 0.,
                };
                let budget = min + (mesh.triangle_count() - min) * i / 23;
                assert!(
                    scratch
                        .select_lod(&tree, view, budget)
                        .unwrap()
                        .within_budget
                );
            }
            (
                scratch.ids.capacity(),
                scratch.split.capacity(),
                scratch.pending.capacity(),
            )
        };
        let capacity = run(&mut scratch);
        assert!(capacity.0 > 0 && capacity.1 > 0 && capacity.2 > 0);
        assert_eq!(capacity, run(&mut scratch));
    }
}
