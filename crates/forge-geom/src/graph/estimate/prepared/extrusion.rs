//! A vertex has one lifted copy per extrusion. Two selected sectors
//! meeting only at that vertex would put four or more side faces on the
//! same vertical edge. Detect that pinch in the original welded topology.
mod distance;
use super::{At, Forecast};
use crate::{pair, point, topology, HalfEdgeMesh, KernelDiagnostic};
use forge_core::{KernelSuggestion, SuggestedMetres, Vec3};
use std::collections::{BTreeMap, BTreeSet};

/// Rim degrees above two are all invalid; saturate on high-valence fans.
fn boundary(top: &HalfEdgeMesh, mask: &[bool]) -> (u64, Vec<u8>) {
    let mut rim = vec![0u8; top.mesh.positions.len()];
    let mut count = 0;
    for h in &top.half_edges {
        if mask[h.face] && !h.twin.is_some_and(|j| mask[top.half_edges[j].face]) {
            count += 1;
            for id in [h.origin, top.half_edges[h.next].origin] {
                let n = &mut rim[id as usize];
                *n = n.saturating_add(1);
            }
        }
    }
    (count, rim)
}

impl At {
    pub(super) fn extrusion_bands(
        &self,
        top: &HalfEdgeMesh,
        mask: &[bool],
        faces: &[usize],
        distance: f32,
    ) -> Forecast<u64> {
        let (bands, rim) = boundary(top, mask);
        if let Some(v) = rim.iter().position(|&degree| degree > 2) {
            return Err(self.pinch(top, mask, faces, v as u32, distance));
        }
        self.vertex_budget(
            top.mesh.positions.len() as u64 + rim.iter().filter(|&&x| x != 0).count() as u64,
        )?;
        Ok(bands)
    }

    fn pinch(
        &self,
        top: &HalfEdgeMesh,
        mask: &[bool],
        faces: &[usize],
        v: u32,
        distance: f32,
    ) -> KernelDiagnostic {
        // Recover face adjacency around this vertex, not connectivity
        // elsewhere on the mesh. Respect caller order even with aliases.
        let other = |id: usize| top.half_edges[id].face;
        let incident: BTreeMap<_, _> = top
            .half_edges
            .iter()
            .filter(|h| h.origin == v)
            .map(|h| {
                (
                    h.face,
                    [top.half_edges[h.prev].twin.map(other), h.twin.map(other)],
                )
            })
            .collect();
        let first = faces.iter().copied().find(|i| incident.contains_key(i));
        let mut stack: Vec<_> = first.into_iter().collect();
        let mut reached = BTreeSet::new();
        while let Some(id) = stack.pop() {
            if reached.insert(id) {
                stack.extend(incident[&id].iter().flatten().copied().filter(|&i| mask[i]));
            }
        }
        let at = faces
            .iter()
            .position(|i| incident.contains_key(i) && !reached.contains(i))
            .unwrap_or(0);
        let vertex = top
            .source_vertices
            .iter()
            .position(|&i| i == v)
            .unwrap_or(v as usize);
        let message = format!(
            "face {} pinches another selected region at vertex {vertex}; side walls would share an edge",
            faces[at]
        );
        let mut issue = self.error(
            "graph.modifier_pinched",
            &format!("/modifier/faces/{at}"),
            &message,
            "connect the selected regions with a full edge or extrude them separately",
        );

        // A proposed bridge adds just one face. Keep every caller entry,
        // never delete an island and never publish a partial repair.
        if faces.len() < 64 && top.half_edges.len() <= 16_384 {
            let mut trial = mask.to_vec();
            for (&id, _) in incident
                .iter()
                .filter(|(id, neighbors)| {
                    !mask[**id] && neighbors.iter().all(|i| i.is_some_and(|j| mask[j]))
                })
                .take(4)
            {
                trial[id] = true;
                let (_, degrees) = boundary(top, &trial);
                trial[id] = false;
                if degrees.iter().all(|&degree| degree <= 2) {
                    let mut supplied = faces.to_vec();
                    supplied.push(id);
                    if !distance::accepts_bridge(top, &supplied, distance) {
                        continue;
                    }
                    issue.hint = format!("try adding face {id}; the rim passes, recheck the shape")
                        .into_boxed_str();
                    return issue.suggest(
                        self.pointer("/modifier/faces"),
                        KernelSuggestion::Indices(supplied),
                    );
                }
            }
        }
        issue
    }

    pub(super) fn extrusion_offset(
        &self,
        top: &HalfEdgeMesh,
        edges: &[[u32; 2]],
        offset: Vec3,
    ) -> Forecast<()> {
        let ids = |e: [u32; 2]| e.map(|id| top.source_vertices[id as usize]);
        let span = |e: [u32; 2], d: Vec3| {
            let [a, b] = ids(e).map(|v| point(&top.mesh, v));
            let (c, h) = (a + d, b + d);
            if !c.is_finite() || !h.is_finite() || [a, b].contains(&c) || [a, b, c].contains(&h) {
                return false;
            }
            // Same [b,a,c,h] side as the builder, after f32 placement.
            let [p, q, r, s] = [b, a, c, h].map(|x| x.as_dvec3());
            ((q - p).cross(r - p) + (r - p).cross(s - p)).length_squared() > 0.
        };
        let Some(i) = edges.iter().position(|&e| !span(e, offset)) else {
            return Ok(());
        };
        let field = "/modifier/offset";
        let mut issue = self.error(
            "graph.modifier_offset",
            field,
            &format!(
                "offset collapses the side wall at selected edge {i} ({:?})",
                edges[i]
            ),
            "use a finite displacement transverse to each selected boundary edge",
        );
        if edges.len() > 64 || top.half_edges.len() > 16_384 {
            return Err(issue);
        }
        let [a, b] = ids(edges[i]);
        let Some(edge) = top
            .half_edges
            .iter()
            .find(|h| pair(h.origin, top.half_edges[h.next].origin) == pair(a, b))
        else {
            return Err(issue);
        };
        let n = topology::normal(&top.mesh, &top.mesh.faces[edge.face]).as_dvec3();
        let direction = |v: u32| point(&top.mesh, v).as_dvec3();
        let along = direction(top.half_edges[edge.next].origin) - direction(edge.origin);
        let length = offset.as_dvec3().length();
        for axis in [along.cross(n).normalize_or_zero(), n, -n] {
            let trial = (axis * length).as_vec3();
            if !trial.is_finite() || !edges.iter().all(|&e| span(e, trial)) {
                continue;
            }
            let collides = edges
                .iter()
                .flat_map(|&e| ids(e))
                .any(|v| top.mesh.positions.contains(&(point(&top.mesh, v) + trial)));
            if collides {
                continue;
            }
            for k in 0..3 {
                if trial[k] != offset[k] {
                    let Some(value) = SuggestedMetres::new(trial[k]) else {
                        continue;
                    };
                    issue = issue.suggest(
                        self.pointer(&format!("{field}/{k}")),
                        KernelSuggestion::Metres(value),
                    );
                }
            }
            issue.hint =
                "try the transverse offset; all side walls span an area, recheck the full mesh"
                    .into();
            break;
        }
        Err(issue)
    }
}
