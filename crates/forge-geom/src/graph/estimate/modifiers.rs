//! Modifier estimates account for welded seams, cap removal and clipping.
use super::{At, Forecast, MeshEstimate, FACES, VERTICES};
use crate::{finite, Modifier, NormalMode};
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
                !selected.is_empty() && selected.iter().all(|&i| (i as u64) < source.faces.max),
                "/modifier/faces",
                "supply a nonempty list of zero-based face indices on the input mesh",
            )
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
                self.require(
                    levels <= 6,
                    "/modifier/levels",
                    "use 0..=6 subdivision levels",
                )?;
                if levels == 0 {
                    return Ok(source);
                }
                // Every source half-edge produces a quad at each iteration.
                let quads = source.corners.times(4u64.pow(levels - 1));
                half_edges(quads.min, "/modifier/levels")?;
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
                self.require(
                    (1..=10_000).contains(&count),
                    "/modifier/count",
                    "use 1..=10000 array copies including the original",
                )?;
                self.require(
                    offset.is_finite()
                        && angle_degrees.is_finite()
                        && center.is_finite()
                        && (count == 1
                            || offset != forge_core::Vec3::ZERO
                            || (axis.is_some() && angle_degrees != 0.)),
                    "/modifier/offset",
                    "use a finite nonzero offset or a rotation axis and sweep",
                )?;
                // The array operator allocates before deleting coincident
                // interior caps. Only its vertex/face limits apply here.
                let copies = source.times(u64::from(count));
                for (n, limit) in [(copies.vertices.min, VERTICES), (copies.faces.min, FACES)] {
                    if n > limit {
                        return Err(self
                            .error(
                                "graph.array_limit",
                                "/modifier/count",
                                "array exceeds mesh budget",
                                "reduce copy count or simplify the source",
                            )
                            .budget(n, limit));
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
                    amplitude.is_finite() && finite(frequency),
                    "/modifier/frequency",
                    "supply finite amplitude and positive frequency",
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
                    self.require(
                        weights.iter().all(|w| {
                            (0.0..=1.).contains(&w.weight)
                                && w.edge.iter().all(|&i| u64::from(i) < source.vertices.max)
                        }),
                        "/modifier/weights",
                        "use existing vertex indices and weights in 0..=1",
                    )?;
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
                    plane.is_finite() && weld.is_finite() && weld >= 0.,
                    "/modifier/weld",
                    "use a finite plane and a finite nonnegative weld tolerance",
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
                    !edges.is_empty()
                        && edges
                            .iter()
                            .flatten()
                            .all(|&i| u64::from(i) < source.vertices.max),
                    "/modifier/edges",
                    "supply existing boundary edges by vertex index",
                )?;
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
