//! Reuse actual f32 placement and f64 ear clipping on small extrusions.
//! This is a trial of cap and rim geometry, not a global intersection test.
use super::{At, Forecast, HalfEdgeMesh};
use crate::{check, operators::FaceLift, point, topology};
use forge_core::{KernelSuggestion, SuggestedMetres};
use std::collections::HashMap;

/// Bound both the number of corner visits and the worst case of searching
/// repeatedly for unblocked ears. Larger edits still get the linear rim
/// audit and full validation when materialized.
fn affordable(top: &HalfEdgeMesh) -> bool {
    top.half_edges.len() <= 16_384
        && top.mesh.faces.iter().all(|f| f.len() <= 64)
        && top.mesh.faces.iter().map(|f| f.len().pow(3)).sum::<usize>() <= 1_048_576
}

fn trial(lift: &FaceLift<'_>, closed: bool, distance: f32) -> Result<(), String> {
    let mut scratch = Vec::new();
    let mut weld = HashMap::new();
    let mut origin = None;
    let mut volume = 0.;
    let mut location = (0, false);
    lift.visit(distance, |cloud, face, wall, ids| {
        location = (face, wall);
        for &id in ids {
            let p = point(cloud, id);
            check(p.is_finite(), "non-finite vertex")?;
            if closed {
                // In a closed manifold both original vertex fans are
                // cycles. Welding the cycles either duplicates an edge
                // or produces a bow tie. An open boundary can instead
                // close legitimately, so don't assume that there.
                let key = p.to_array().map(|v| if v == 0. { 0 } else { v.to_bits() });
                check(
                    *weld.entry(key).or_insert(id) == id,
                    "extrusion merges distinct vertices",
                )?;
            }
        }
        check(
            topology::area_vector(cloud, ids).length_squared() > 0.,
            "zero area polygon",
        )?;
        // compact() uses the first pre-clipping vertex as volume origin.
        let center = *origin.get_or_insert_with(|| point(cloud, ids[0]).as_dvec3());
        let mut triangle = |ids: [u32; 3]| {
            let [a, b, c] = ids.map(|id| point(cloud, id).as_dvec3() - center);
            volume += a.dot(b.cross(c));
        };
        scratch.clear();
        scratch.extend_from_slice(ids);
        topology::clip_face(cloud, &mut scratch, &mut triangle)?;
        for pair in scratch[1..].windows(2) {
            triangle([scratch[0], pair[0], pair[1]]);
        }
        Ok(())
    })
    .map_err(|cause| {
        let (face, wall) = location;
        let part = if wall { "side of face" } else { "face" };
        format!("{part} {face}: {}", cause.0)
    })?;
    if closed && volume == 0. {
        return Err("the closed shell has zero signed volume".into());
    }
    Ok(())
}

pub(super) fn accepts_bridge(top: &HalfEdgeMesh, faces: &[usize], distance: f32) -> bool {
    affordable(top)
        && FaceLift::new(top, faces).is_ok_and(|lift| trial(&lift, top.closed(), distance).is_ok())
}

impl At {
    pub(in crate::graph::estimate::prepared) fn extrusion_distance(
        &self,
        top: &HalfEdgeMesh,
        faces: &[usize],
        distance: f32,
    ) -> Forecast<()> {
        if !affordable(top) {
            return Ok(());
        }
        let lift = FaceLift::new(top, faces).map_err(|cause| {
            self.error(
                "graph.modifier_normals",
                "/modifier/faces",
                &cause.0,
                "separate selected faces whose opposing normals cancel at a shared vertex",
            )
        })?;
        let closed = top.closed();
        let Err(reason) = trial(&lift, closed, distance) else {
            return Ok(());
        };
        let field = "/modifier/distance";
        let mut issue = self.error(
            "graph.modifier_distance",
            field,
            &format!("extrusion by {distance} m failed: {reason}"),
            "adjust the distance or split the selected region to avoid collapsed faces",
        );
        let mut smaller = distance;
        for _ in 0..5 {
            smaller *= 0.5;
            let Some(value) = SuggestedMetres::new(smaller).filter(|x| x.get() != 0.) else {
                break;
            };
            if trial(&lift, closed, smaller).is_ok() {
                issue.hint =
                    format!("try {smaller} m; the lifted polygons pass, recheck the full mesh")
                        .into();
                issue = issue.suggest(self.pointer(field), KernelSuggestion::Metres(value));
                break;
            }
        }
        Err(issue)
    }
}
