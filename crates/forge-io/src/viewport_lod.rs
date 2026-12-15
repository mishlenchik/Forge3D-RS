//! Screen-space triangle budgets for transient viewports.
//!
//! A cut addresses the *original* scene indices and never replaces authored
//! geometry, vertex labels, tangents or UVs. Rebuild this cache after any
//! geometry, topology or transform change, including animated frames.
use forge_core::{ForgeError, Mat4, Result, Scene, Vec3};
use forge_geom::{LodView, MeshletHierarchy, MeshletSelector};
use serde::Serialize;

const MAX_TRIANGLES: usize = 8_388_608;

/// Statistics for a complete cut. A budget below the minimum does not
/// discard objects or punch holes: the smallest complete cut is returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct ViewportBudget {
    pub source_triangles: usize,
    pub minimum_triangles: usize,
    pub budget: usize,
    pub selected_triangles: usize,
    pub within_budget: bool,
    pub target_met: bool,
    pub reduced_parts: usize,
}

/// Immutable source-space hierarchy and reusable camera selection storage.
pub struct ViewportMeshlets {
    entries: Vec<Entry>,
    scratch: MeshletSelector,
    minimum: usize,
    source: usize,
}

struct Entry {
    source: usize,
    minimum: usize,
    detail: Option<Box<Detail>>,
    // Empty means original winding and source triangle order, not culling.
    selected: Vec<[u32; 3]>,
}
struct Detail {
    hierarchy: MeshletHierarchy,
    inverse: Mat4,
    condition: f32,
}

/// Borrowed until the next camera selection. Indices are local to one
/// original mesh; material and atlas bindings continue to use the part ID.
pub struct ViewportCut<'a> {
    pub report: ViewportBudget,
    entries: &'a [Entry],
}
impl ViewportCut<'_> {
    /// None means draw every original triangle of this part.
    pub fn reduced_indices(&self, part_index: usize) -> Option<&[[u32; 3]]> {
        let entry = self.entries.get(part_index)?;
        (!entry.selected.is_empty()).then_some(&entry.selected)
    }
}

// Gershgorin bound on the largest eigenvalue of the linear Gram matrix.
// Multiplying these bounds for M and inverse(M) is conservative for parent
// shear/nonuniform scale. A pure similarity has condition one.
fn stretch(m: Mat4) -> f64 {
    let cols = [m.x_axis, m.y_axis, m.z_axis].map(|v| v.truncate().as_dvec3());
    cols.iter()
        .map(|a| cols.iter().map(|b| a.dot(*b).abs()).sum::<f64>())
        .fold(0., f64::max)
        .sqrt()
}

impl ViewportMeshlets {
    /// Build once for the current scene pose; no texture copies are needed.
    pub fn new(scene: &Scene) -> Result<Self> {
        let source = scene.triangle_count();
        if source > MAX_TRIANGLES {
            return Err(ForgeError(
                "viewport meshlets support at most 8388608 source triangles".into(),
            ));
        }
        let mut entries = Vec::with_capacity(scene.parts.len());
        let mut minimum = 0;
        for part in &scene.parts {
            let n = part.mesh.triangle_count();
            // Any 21 triangles fit the 64-vertex / 124-triangle defaults
            // even without any sharing. A lone cluster cannot be simplified.
            let detail = if n > 21 {
                let matrix = scene.world_matrix(&part.id)?;
                if !matrix.is_finite()
                    || !matrix.determinant().is_finite()
                    || matrix.determinant() == 0.
                {
                    return Err(ForgeError("invalid viewport transformation".into()));
                }
                let inverse = matrix.inverse();
                if !inverse.is_finite() {
                    return Err(ForgeError("invalid inverse viewport transformation".into()));
                }
                let condition = (stretch(matrix) * stretch(inverse)).max(1.) as f32;
                let hierarchy = MeshletHierarchy::new(&part.mesh)?;
                (hierarchy.minimum_triangles() < n).then(|| {
                    Box::new(Detail {
                        hierarchy,
                        inverse,
                        condition,
                    })
                })
            } else {
                None
            };
            let part_min = detail
                .as_ref()
                .map_or(n, |level| level.hierarchy.minimum_triangles());
            minimum += part_min;
            entries.push(Entry {
                source: n,
                minimum: part_min,
                detail,
                selected: Vec::new(),
            });
        }
        Ok(Self {
            entries,
            scratch: MeshletSelector::default(),
            source,
            minimum,
        })
    }

    /// Reserve every part's complete minimum, distributing the remaining
    /// triangles proportional to refinable detail. Parts that fit their
    /// view-dependent error target return unused space to subsequent parts.
    pub fn select(
        &mut self,
        eye: Vec3,
        vertical_fov_deg: f32,
        viewport_height_px: u32,
        max_error_px: f32,
        budget: usize,
    ) -> Result<ViewportCut<'_>> {
        if budget == 0
            || !eye.is_finite()
            || !(vertical_fov_deg > 0. && vertical_fov_deg < 180.)
            || viewport_height_px == 0
            || !max_error_px.is_finite()
            || max_error_px < 0.
        {
            return Err(ForgeError(
                "expected a finite perspective view and a positive triangle budget".into(),
            ));
        }
        let mut remaining = self.source - self.minimum;
        let mut surplus = budget.min(self.source).saturating_sub(self.minimum);
        let mut selected_triangles = self.minimum;
        let mut target_met = true;
        let mut reduced_parts = 0;
        for entry in &mut self.entries {
            let Some(level) = &entry.detail else { continue };
            let headroom = entry.source - entry.minimum;
            let grant = ((surplus as u64 * headroom as u64) / remaining as u64) as usize;
            let view = LodView {
                eye: level.inverse.transform_point3(eye),
                vertical_fov_deg,
                viewport_height_px,
                max_error_px: max_error_px / level.condition,
            };
            let tree = &level.hierarchy;
            let cut = self.scratch.select_lod(tree, view, entry.minimum + grant)?;
            target_met &= cut.target_met;
            let spent = cut.triangle_count - entry.minimum;
            debug_assert!(spent <= grant);
            selected_triangles += spent;
            surplus -= spent;
            remaining -= headroom;
            entry.selected.clear();
            if cut.triangle_count < entry.source {
                entry.selected.reserve(cut.triangle_count);
                for &id in cut.meshlets {
                    entry
                        .selected
                        .extend(tree.meshlets()[id].global_triangles());
                }
                debug_assert_eq!(entry.selected.len(), cut.triangle_count);
                reduced_parts += 1;
            }
        }
        Ok(ViewportCut {
            entries: &self.entries,
            report: ViewportBudget {
                source_triangles: self.source,
                minimum_triangles: self.minimum,
                budget,
                selected_triangles,
                within_budget: selected_triangles <= budget,
                target_met,
                reduced_parts,
            },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_core::{Part, Quat, Transform};
    use forge_geom::{GeoNode, GeoNodeGraph, Primitive};

    fn sample() -> Scene {
        let terrain = GeoNodeGraph {
            nodes: vec![GeoNode::Terrain {
                size: [8., 8.],
                cells: [48, 48],
                amplitude: 0.13,
                frequency: 0.7,
                octaves: 3,
                seed: 21,
            }],
            output: 0,
        }
        .evaluate()
        .unwrap();
        let cube = Primitive::Box { size: Vec3::ONE }
            .evaluate_detailed()
            .unwrap();
        Scene {
            parts: vec![
                Part {
                    id: "first".into(),
                    mesh: terrain.clone(),
                    transform: Transform {
                        rotation: Quat::from_rotation_y(0.4),
                        scale: Vec3::new(1.5, 0.9, -1.2),
                        ..Default::default()
                    },
                    ..Default::default()
                },
                Part {
                    id: "second".into(),
                    mesh: terrain,
                    parent: Some("first".into()),
                    transform: Transform {
                        translation: Vec3::X * 10.,
                        rotation: Quat::from_rotation_y(0.83),
                        ..Default::default()
                    },
                    ..Default::default()
                },
                Part {
                    id: "marker".into(),
                    mesh: cube,
                    ..Default::default()
                },
            ],
            ..Default::default()
        }
    }

    #[test]
    fn budget_covers_independent_meshes_and_full_detail_is_exact_after_reuse() {
        let scene = sample();
        let before = scene.clone();
        let mut lod = ViewportMeshlets::new(&scene).unwrap();
        let n = scene.triangle_count();
        let mut counts = vec![];
        for budget in [n, 1, n / 2, n * 2, n / 2, 1, n] {
            let cut = lod
                .select(Vec3::new(4., 2., 6.), 48., 720, 0., budget)
                .unwrap();
            let r = cut.report;
            assert_eq!(r.source_triangles, n);
            assert!(r.minimum_triangles < r.source_triangles);
            assert_eq!(r.within_budget, budget >= r.minimum_triangles);
            assert_eq!(r.target_met, budget >= n);
            assert!(r.selected_triangles <= r.minimum_triangles.max(budget));
            if budget == 1 {
                assert_eq!(r.selected_triangles, r.minimum_triangles);
            }
            if budget >= n {
                assert_eq!(r.reduced_parts, 0);
            }
            let mut total = 0;
            for (i, p) in scene.parts.iter().enumerate() {
                total += if let Some(ids) = cut.reduced_indices(i) {
                    assert!(!ids.is_empty() && ids.len() < p.mesh.triangle_count());
                    assert!(ids
                        .iter()
                        .flatten()
                        .all(|&v| (v as usize) < p.mesh.positions.len()));
                    ids.len()
                } else {
                    p.mesh.triangle_count()
                };
            }
            assert!(cut.reduced_indices(2).is_none());
            assert_eq!(total, r.selected_triangles);
            counts.push(total);
        }
        assert_eq!(counts[0], counts[6]);
        assert_eq!(counts[1], counts[5]);
        assert_eq!(counts[2], counts[4]);
        assert_eq!(before, scene);
    }

    #[test]
    fn projection_is_pose_aware_and_bad_inputs_do_not_degrade_the_next_cut() {
        let scene = sample();
        let mut lod = ViewportMeshlets::new(&scene).unwrap();
        let far = Vec3::new(12000., 30000., 40000.);
        assert!(lod.select(far, 45., 600, 1., 0).is_err());
        assert!(lod.select(far, 180., 600, 1., 100).is_err());
        assert!(lod.select(Vec3::NAN, 45., 600, 1., 100).is_err());
        let far = lod.select(far, 45., 600, 1., usize::MAX).unwrap().report;
        let near = lod
            .select(Vec3::Z, 45., 600, 1., usize::MAX)
            .unwrap()
            .report;
        assert!(far.target_met && near.target_met && far.within_budget && near.within_budget);
        assert!(far.selected_triangles < near.selected_triangles);
        assert_eq!(stretch(Mat4::IDENTITY), 1.);
        assert!((stretch(Mat4::from_scale(Vec3::splat(3.))) - 3.).abs() < 1e-6);
        let m = scene.world_matrix("second").unwrap();
        assert!(stretch(m) * stretch(m.inverse()) > 1.1);
    }
}
