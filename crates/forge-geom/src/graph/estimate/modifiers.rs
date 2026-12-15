//! Modifier estimates account for welded seams, cap removal and clipping.
use super::{At, Forecast, MeshEstimate, CORNERS, FACES, VERTICES};
use crate::{finite, KernelDiagnostic, Modifier, NormalMode};
use forge_core::KernelSuggestion;
impl At {
    pub(super) fn modifier(
        &self,
        source: MeshEstimate,
        modifier: &Modifier,
    ) -> Forecast<MeshEstimate> {
        use Modifier::*;
        let angle = |a: f32| {
            self.require(
                (0.0..=180.).contains(&a),
                "/modifier/angle_degrees",
                "use an angle in 0..=180 degrees",
            )
        };
        let half_edges = |count: u64, field: &str| {
            if count > VERTICES / 2 {
                return Err(self
                    .error(
                        "graph.modifier_limit",
                        field,
                        "modifier input exceeds mesh budget",
                        "reduce subdivision levels or simplify the input",
                    )
                    .budget(count, VERTICES / 2));
            }
            Ok(())
        };
        let faces = |selected: &[usize]| {
            self.require(
                !selected.is_empty(),
                "/modifier/faces",
                "supply a nonempty list of zero-based face indices",
            )?;
            if let Some((i, face)) = selected
                .iter()
                .enumerate()
                .find(|(_, face)| (**face as u64) >= source.faces.max)
            {
                return Err(self.error(
                    "graph.parameter",
                    &format!("/modifier/faces/{i}"),
                    &format!("invalid face index {face}"),
                    &format!("use a face index below {} on this input", source.faces.max),
                ));
            }
            Ok(())
        };
        let endpoint = |edge: [u32; 2]| {
            edge.into_iter()
                .position(|id| u64::from(id) >= source.vertices.max)
        };
        let suggest = |field: &str, target: u64, issue: KernelDiagnostic| {
            let path = self.pointer(field);
            if target > 0 {
                issue.suggest(path, KernelSuggestion::Integer(target))
            } else {
                issue
            }
        };
        Ok(match *modifier {
            Normals {
                mode: NormalMode::Flat,
            } => MeshEstimate {
                vertices: source.corners,
                ..source
            },
            Normals { .. } | Unwrap { .. } => source.shaded(),
            AutoSmooth { angle_degrees } | WeightedNormals { angle_degrees } => {
                angle(angle_degrees)?;
                source.shaded()
            }
            Subdivision { levels } | CatmullClark { levels } => {
                let field = "/modifier/levels";
                let cap = (1..=6)
                    .rev()
                    .find(|&level| {
                        source.corners.max.saturating_mul(4u64.pow(level - 1)) <= VERTICES / 2
                    })
                    .unwrap_or(0);
                self.require(levels <= 6, field, "use 0..=6 subdivision levels")
                    .map_err(|e| suggest(field, u64::from(cap), e))?;
                if levels == 0 {
                    return Ok(source);
                }
                // Every source half-edge produces a quad at each iteration.
                let quads = source.corners.times(4u64.pow(levels - 1));
                half_edges(quads.min, field).map_err(|e| suggest(field, u64::from(cap), e))?;
                MeshEstimate {
                    faces: quads,
                    corners: quads.times(4),
                    triangles: quads.times(2),
                    ..MeshEstimate::unknown()
                }
                .clipped()
                .shaded()
            }
            Array {
                count,
                offset,
                axis,
                angle_degrees,
                center,
            } => {
                let field = "/modifier/count";
                let cap = 10_000
                    .min(VERTICES / source.vertices.max.max(1))
                    .min(FACES / source.faces.max.max(1))
                    .min(CORNERS / source.corners.max.max(1));
                self.require(
                    (1..=10_000).contains(&count),
                    field,
                    "use 1..=10000 array copies including the original",
                )
                .map_err(|e| suggest(field, if count == 0 { 1 } else { cap }, e))?;
                self.require(
                    angle_degrees.is_finite(),
                    "/modifier/angle_degrees",
                    "use a finite total sweep in degrees",
                )?;
                self.require(
                    center.is_finite(),
                    "/modifier/center",
                    "use a finite center in metres",
                )?;
                self.require(
                    offset.is_finite()
                        && (count == 1
                            || offset != forge_core::Vec3::ZERO
                            || (axis.is_some() && angle_degrees != 0.)),
                    "/modifier/offset",
                    "use a finite nonzero offset or a rotation axis and sweep",
                )?;
                // Cap matching needs the raw placements and face keys.
                // Never rely on unproven cancellation to fit scratch limits.
                let copies = source.times(u64::from(count));
                for (n, limit) in [
                    (copies.vertices.min, VERTICES),
                    (copies.faces.min, FACES),
                    (copies.corners.min, CORNERS),
                ] {
                    if n > limit {
                        let issue = self
                            .error(
                                "graph.array_limit",
                                field,
                                "array exceeds mesh budget",
                                "reduce copy count or simplify the source",
                            )
                            .budget(n, limit);
                        return Err(suggest(field, cap, issue));
                    }
                }
                let mut range = MeshEstimate::unknown();
                range.triangles.max = range.triangles.max.min(copies.triangles.max);
                range
            }
            Noise {
                amplitude,
                frequency,
                ..
            } => {
                self.require(
                    amplitude.is_finite(),
                    "/modifier/amplitude",
                    "use a finite displacement in metres",
                )?;
                self.require(
                    finite(frequency),
                    "/modifier/frequency",
                    "use a finite positive frequency",
                )?;
                source.clipped().shaded()
            }
            Bevel { width } | BevelLimited { width, .. } => {
                self.require(
                    finite(width),
                    "/modifier/width",
                    "use positive bevel width below face clearance",
                )?;
                if let BevelLimited {
                    angle_degrees,
                    ref weights,
                    ..
                } = *modifier
                {
                    angle(angle_degrees)?;
                    for (i, w) in weights.iter().enumerate() {
                        if !(0.0..=1.).contains(&w.weight) {
                            return Err(self.error(
                                "graph.parameter",
                                &format!("/modifier/weights/{i}/weight"),
                                "invalid bevel weight",
                                "use a finite weight in 0..=1",
                            ));
                        }
                        if let Some(j) = endpoint(w.edge) {
                            return Err(self.error(
                                "graph.parameter",
                                &format!("/modifier/weights/{i}/edge/{j}"),
                                "invalid edge vertex",
                                "use an existing render vertex index",
                            ));
                        }
                    }
                } else {
                    half_edges(source.corners.min, "/modifier")?;
                }
                MeshEstimate::unknown()
            }
            Solidify { thickness, .. } => {
                self.require(
                    finite(thickness.abs()),
                    "/modifier/thickness",
                    "supply finite nonzero thickness",
                )?;
                let mut out = MeshEstimate::unknown();
                out.faces.min = source.faces.min * 2;
                out.corners.min = source.corners.min * 2;
                out.triangles.min = source.triangles.min * 2;
                out
            }
            Mirror { plane, weld, .. } => {
                self.require(
                    plane.is_finite(),
                    "/modifier/plane",
                    "use a finite plane location",
                )?;
                self.require(
                    weld.is_finite() && weld >= 0.,
                    "/modifier/weld",
                    "use a finite nonnegative weld tolerance",
                )?;
                MeshEstimate::unknown()
            }
            ExtrudeFaces {
                faces: ref ids,
                distance,
            } => {
                faces(ids)?;
                self.require(
                    finite(distance.abs()),
                    "/modifier/distance",
                    "use finite nonzero extrusion distance",
                )?;
                MeshEstimate::unknown()
            }
            ExtrudeEdges { ref edges, offset } => {
                self.require(
                    !edges.is_empty(),
                    "/modifier/edges",
                    "select boundary edges by render vertex index",
                )?;
                for (i, &edge) in edges.iter().enumerate() {
                    if let Some(j) = endpoint(edge) {
                        return Err(self.error(
                            "graph.parameter",
                            &format!("/modifier/edges/{i}/{j}"),
                            "invalid edge vertex",
                            "use an existing render vertex index",
                        ));
                    }
                }
                self.require(
                    offset.is_finite() && offset != forge_core::Vec3::ZERO,
                    "/modifier/offset",
                    "use a finite nonzero extrusion offset",
                )?;
                MeshEstimate::unknown()
            }
            Inset {
                faces: ref ids,
                amount,
            } => {
                faces(ids)?;
                self.require(
                    finite(amount),
                    "/modifier/amount",
                    "use a positive inset below face clearance",
                )?;
                MeshEstimate::unknown()
            }
        })
    }
}
