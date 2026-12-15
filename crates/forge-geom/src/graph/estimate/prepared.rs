//! A graph knows only intervals until the input mesh exists. Refine them
//! against the welded half-edge topology once it does. Array and offset checks
//! may construct transient positions, not a published mesh.
mod clearance;
use super::{At, CountBounds, Forecast, MeshEstimate, VERTICES};
use crate::{
    graph::TriangleLimit, operators, pair, stack::ArrayLayout, topology, HalfEdgeMesh,
    KernelDiagnostic, Modifier,
};
use forge_core::{ForgeError, Mesh};
use std::collections::{btree_map::Entry, BTreeMap};

struct Prepared {
    top: HalfEdgeMesh,
    counts: MeshEstimate,
    array: Option<ArrayLayout>,
}

impl Modifier {
    /// Check a modifier against an actual, immutable source mesh. Face IDs
    /// address the input polygons and edge endpoints address render vertices.
    /// Welded UV and normal seams do not create artificial boundary edges.
    /// Bounds describe successful results. Check local edge clearances and
    /// exact array cap removal before emission. Global clipping and final manifold
    /// checks can still fail while building the mesh.
    pub fn preflight_detailed(&self, mesh: &Mesh) -> Forecast<MeshEstimate> {
        let Prepared { top, counts, .. } = At::Modifier.prepare(mesh, self)?;
        At::Modifier.clearance(&top, self)?;
        Ok(counts)
    }

    /// Build a new mesh and locate errors relative to this modifier. The
    /// empty pointer denotes the whole operation (e.g. unsuitable input).
    pub fn evaluate_detailed(&self, mesh: &Mesh) -> Forecast<Mesh> {
        self.evaluate_bounded(mesh, u64::MAX)
    }

    /// Enforce an inclusive result limit. The input does not count toward
    /// this allowance. Check the topology-refined minimum before building
    /// the result and verify its triangle count after clipping and welding.
    pub fn evaluate_bounded(&self, mesh: &Mesh, max_triangles: u64) -> Forecast<Mesh> {
        let limit = TriangleLimit(max_triangles);
        limit.finish(At::Modifier.execute_modifier(mesh, self, limit)?)
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Selection {
    Boundary,
    Weight,
}

#[derive(Clone, Copy)]
enum State {
    Missing,
    Interior,
    Boundary,
}

/// Counts before triangulating concavities and splitting normal seams.
/// Every polygon of k vertices still contributes exactly k-2 triangles.
fn polygons(faces: u64, corners: u64) -> MeshEstimate {
    MeshEstimate {
        faces: CountBounds::exact(faces),
        corners: CountBounds::exact(corners),
        triangles: CountBounds::exact(corners - 2 * faces),
        ..MeshEstimate::unknown()
    }
    .clipped()
    .shaded()
}

impl At {
    fn input_problem(&self, cause: ForgeError) -> KernelDiagnostic {
        self.error(
            "graph.modifier_input",
            "/modifier",
            &cause.0,
            "repair the input mesh and winding before applying this modifier",
        )
    }
    fn output_problem(&self, op: &Modifier, cause: ForgeError) -> KernelDiagnostic {
        use Modifier::*;
        let (field, hint) = match op {
            Bevel { .. } | BevelLimited { .. } => (
                "/modifier/width",
                "reduce width and verify convex faces at selected corners",
            ),
            Solidify { .. } => (
                "/modifier/thickness",
                "reduce the absolute thickness and verify shell orientation",
            ),
            Inset { .. } => (
                "/modifier/amount",
                "use a smaller inset on convex faces with enough clearance",
            ),
            ExtrudeFaces { .. } => (
                "/modifier/distance",
                "reduce extrusion or separate opposing face regions",
            ),
            ExtrudeEdges { .. } => (
                "/modifier/offset",
                "move away from the chosen boundary without collapsing side faces",
            ),
            Subdivision { .. } | CatmullClark { .. } => (
                "/modifier/levels",
                "reduce subdivision or simplify the source",
            ),
            Noise { .. } => (
                "/modifier/amplitude",
                "reduce displacement and check local face clearance",
            ),
            Array { .. } => (
                "/modifier",
                "avoid coincident copies, repeated rotations and incompatible caps",
            ),
            Mirror { .. } => ("/modifier", "check plane location and weld tolerance"),
            _ => ("/modifier", "check mesh topology and UV or normal splits"),
        };
        self.error("graph.modifier", field, &cause.0, hint)
    }

    fn prepare(&self, mesh: &Mesh, op: &Modifier) -> Forecast<Prepared> {
        let top = HalfEdgeMesh::new(mesh).map_err(|e| self.input_problem(e))?;
        let source = MeshEstimate::measured(mesh);
        let estimate = self.modifier(source, op)?;
        let array = ArrayLayout::prepare(mesh, op).map_err(|cause| {
            let field = match op {
                Modifier::Array {
                    axis: Some(_),
                    offset,
                    ..
                } if *offset == forge_core::Vec3::ZERO => "/modifier/angle_degrees",
                _ => "/modifier/offset",
            };
            self.error(
                "graph.array_layout",
                field,
                &cause.0,
                "check the pitch, rotation center and opposite winding of shared caps",
            )
        })?;
        let result = if let Some(layout) = &array {
            if layout.uncut() && !mesh.normals.is_empty() {
                // Uncut copies retain authored normals and original seams.
                let copies = layout.faces / source.faces.min;
                source.times(copies).clipped()
            } else {
                polygons(layout.faces, layout.corners)
            }
        } else {
            self.refine(&top, op, estimate)?
        };
        Ok(Prepared {
            top,
            counts: self.bounded(result, "/modifier")?,
            array,
        })
    }

    pub(in crate::graph) fn execute_modifier(
        &self,
        mesh: &Mesh,
        op: &Modifier,
        limit: TriangleLimit,
    ) -> Forecast<Mesh> {
        use Modifier::*;
        if matches!(
            op,
            Normals { .. } | Unwrap { .. } | WeightedNormals { .. } | AutoSmooth { .. }
        ) {
            // Shading paths already construct their own welded groups.
            // Don't build a second topology for a successful command.
            topology::check_mesh(mesh).map_err(|e| self.input_problem(e))?;
            let output = self.modifier(MeshEstimate::measured(mesh), op)?;
            limit.before(self.bounded(output, "/modifier")?)?;
            return operators::apply_modifier(mesh, op).map_err(|cause| {
                if let Err(e) = HalfEdgeMesh::new(mesh) {
                    self.input_problem(e)
                } else {
                    self.output_problem(op, cause)
                }
            });
        }
        let Prepared { top, counts, array } = self.prepare(mesh, op)?;
        limit.before(counts)?;
        // Successful builds already checked directions while placing
        // corners. Revisit only rejected edits to derive a repair.
        operators::apply_topological(mesh, &top, op, array).map_err(|cause| {
            self.clearance(&top, op)
                .err()
                .unwrap_or_else(|| self.output_problem(op, cause))
        })
    }

    fn vertex_budget(&self, n: u64) -> Forecast<()> {
        if n > VERTICES {
            return Err(self
                .error(
                    "graph.vertex_limit",
                    "/modifier",
                    "modifier exceeds the welded vertex budget",
                    "simplify the source mesh or select fewer edges or faces",
                )
                .budget(n, VERTICES));
        }
        Ok(())
    }

    fn refine(
        &self,
        top: &HalfEdgeMesh,
        op: &Modifier,
        mut estimate: MeshEstimate,
    ) -> Forecast<MeshEstimate> {
        use Modifier::*;
        let mesh = &top.mesh;
        let v = mesh.positions.len() as u64;
        let f = mesh.faces.len() as u64;
        let c = top.half_edges.len() as u64;
        let boundary = || top.half_edges.iter().filter(|h| h.twin.is_none()).count() as u64;
        if matches!(op, Bevel { .. } | BevelLimited { .. }) && !top.closed() {
            return Err(self.error(
                "graph.modifier_closed",
                "/modifier",
                &format!(
                    "bevel needs a closed mesh; found {} boundary edges",
                    boundary()
                ),
                "close holes or solidify the sheet with fill_rim before beveling",
            ));
        }
        match op {
            Normals { .. } | Unwrap { .. } | WeightedNormals { .. } | AutoSmooth { .. } => {
                estimate.vertices.min = estimate.vertices.min.max(v);
            }
            Bevel { .. } => {
                // One chamfer for each undirected edge and one cap per fan.
                estimate = polygons(f + c / 2 + v, 4 * c);
            }
            BevelLimited { weights, .. } if !weights.is_empty() => {
                self.edges(top, weights.iter().map(|w| w.edge), Selection::Weight)?;
            }
            Solidify { fill_rim, .. } => {
                self.vertex_budget(2 * v)?;
                let rim = if *fill_rim { boundary() } else { 0 };
                estimate = polygons(2 * f + rim, 2 * c + 4 * rim);
            }
            Inset { faces, .. } | ExtrudeFaces { faces, .. } => {
                // Repeated face IDs select one region, as in the operator.
                let mut mask = vec![false; mesh.faces.len()];
                for &id in faces {
                    mask[id] = true;
                }
                let bands = if matches!(op, Inset { .. }) {
                    let inner = mesh
                        .faces
                        .iter()
                        .zip(&mask)
                        .filter(|(_, selected)| **selected)
                        .map(|(face, _)| face.len() as u64)
                        .sum::<u64>();
                    self.vertex_budget(v + inner)?;
                    inner
                } else {
                    let mut rim = vec![false; mesh.positions.len()];
                    let mut count = 0;
                    for h in &top.half_edges {
                        if mask[h.face] && !h.twin.is_some_and(|j| mask[top.half_edges[j].face]) {
                            count += 1;
                            rim[h.origin as usize] = true;
                            rim[top.half_edges[h.next].origin as usize] = true;
                        }
                    }
                    self.vertex_budget(v + rim.into_iter().filter(|&x| x).count() as u64)?;
                    count
                };
                estimate = polygons(f + bands, c + 4 * bands);
            }
            ExtrudeEdges { edges, .. } => {
                let bands = self.edges(top, edges.iter().copied(), Selection::Boundary)?;
                estimate = polygons(f + bands, c + 4 * bands);
            }
            Noise { frequency, .. }
                if mesh
                    .positions
                    .iter()
                    .any(|&p| (p * *frequency).abs().max_element() >= i32::MAX as f32) =>
            {
                return Err(self.error(
                    "graph.parameter",
                    "/modifier/frequency",
                    "noise coordinates out of range",
                    "lower frequency or recenter the source mesh",
                ));
            }
            _ => {}
        }
        Ok(estimate)
    }

    fn edges(
        &self,
        top: &HalfEdgeMesh,
        ids: impl Iterator<Item = [u32; 2]>,
        kind: Selection,
    ) -> Forecast<u64> {
        let path = |i: usize| match kind {
            Selection::Boundary => format!("/modifier/edges/{i}"),
            Selection::Weight => format!("/modifier/weights/{i}/edge"),
        };
        let mut selected = BTreeMap::new();
        for (i, [a, b]) in ids.enumerate() {
            // The shared parameter pass has checked the render vertex range.
            let key = pair(
                top.source_vertices[a as usize],
                top.source_vertices[b as usize],
            );
            match selected.entry(key) {
                Entry::Vacant(entry) => {
                    entry.insert((i, State::Missing));
                }
                Entry::Occupied(entry) if kind == Selection::Weight => {
                    return Err(self.error(
                        "graph.modifier_duplicate",
                        &path(i),
                        &format!(
                            "this welded edge already has a weight at entry {}",
                            entry.get().0
                        ),
                        "specify one weight per edge, including across UV or normal seams",
                    ));
                }
                _ => {} // Boundary extensions coalesce repeated selections.
            }
        }
        for h in &top.half_edges {
            let key = pair(h.origin, top.half_edges[h.next].origin);
            if let Some((_, state)) = selected.get_mut(&key) {
                *state = if h.twin.is_none() {
                    State::Boundary
                } else {
                    State::Interior
                };
            }
        }
        // Report the first bad entry in caller order, not the first welded ID.
        let bad = selected
            .values()
            .filter(|(_, state)| match state {
                State::Missing => true,
                State::Interior => kind == Selection::Boundary,
                State::Boundary => false,
            })
            .min_by_key(|(i, _)| *i);
        if let Some(&(i, state)) = bad {
            let (code, message, hint) = match state {
                State::Interior => (
                    "graph.modifier_boundary",
                    "selected edge has faces on both sides",
                    "select an open boundary; use extrude_faces on closed solids",
                ),
                _ => (
                    "graph.modifier_edge",
                    "selected vertices do not form an edge",
                    "select two different connected vertices from the input mesh",
                ),
            };
            return Err(self.error(code, &path(i), message, hint));
        }
        if kind == Selection::Boundary {
            let mut lifted = vec![false; top.mesh.positions.len()];
            for &(i, j) in selected.keys() {
                lifted[i as usize] = true;
                lifted[j as usize] = true;
            }
            self.vertex_budget(
                top.mesh.positions.len() as u64 + lifted.into_iter().filter(|&x| x).count() as u64,
            )?;
        }
        Ok(selected.len() as u64)
    }
}
