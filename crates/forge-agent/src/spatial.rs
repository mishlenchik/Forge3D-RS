//! Deterministic scene-space surface interrogation and exact mesh separation.
use crate::{err, transform_mesh, Session};
use forge_core::{Aabb, Mesh, Result, Scene, SpatialQuery, SurfaceRay, Vec3};
use serde_json::{json, Value};
use std::collections::HashSet;
pub(crate) mod distance;
mod section;

pub(crate) fn execute(session: &Session, query: SpatialQuery) -> Result<Value> {
    match query {
        SpatialQuery::SampleSurface {
            part,
            region,
            rays,
            count,
        } => {
            let mesh = part_mesh(session.scene(), &part)?;
            let filtered = if let Some(name) = &region {
                let state = session
                    .sculpt_state(&part)
                    .ok_or_else(|| err("part has no named regions"))?;
                let region = state
                    .regions
                    .get(name)
                    .ok_or_else(|| err(format!("unknown region {name:?}")))?;
                let allowed = region
                    .vertex_indices
                    .iter()
                    .copied()
                    .collect::<HashSet<_>>();
                Mesh {
                    faces: mesh
                        .faces
                        .iter()
                        .filter(|f| f.iter().any(|i| allowed.contains(i)))
                        .cloned()
                        .collect(),
                    ..mesh
                }
            } else {
                mesh
            };
            if filtered.faces.is_empty() {
                return Err(err("region has no sampled surface"));
            }
            let bvh = forge_geom::SculptBvh::new(&filtered)?;
            let mut samples = Vec::new();
            let (method, requested) = if rays.is_empty() {
                let count = if count == 0 { 24 } else { count.clamp(1, 256) };
                samples.extend(
                    area_samples(&filtered, count)
                        .into_iter()
                        .map(|(p, n, i)| json!({"point":p,"normal":n,"triangle":i})),
                );
                ("deterministic_area_stratified", count)
            } else {
                if rays.len() > 256 {
                    return Err(err("sample_surface accepts up to 256 rays"));
                }
                let requested = rays.len();
                for (i, r) in rays.into_iter().enumerate() {
                    valid_ray(r)?;
                    if let Some(h) = bvh.raycast(r.origin, r.direction.normalize()) {
                        samples.push(json!({"ray_index":i,"point":h.position,"normal":h.normal,"triangle":h.triangle,"distance_m":h.distance}));
                    }
                }
                ("exact_triangle_raycast", requested)
            };
            Ok(
                json!({"part":part,"region":region,"space":"world","method":method,"region_membership":"triangles touching any named region vertex","requested":requested,"hits":samples.len(),"samples":samples}),
            )
        }
        SpatialQuery::MeasureClearance { part, other } => {
            let mesh = part_mesh(session.scene(), &part)?;
            let wall = wall_thickness(&mesh, 96)?;
            if let Some(other) = other {
                if part == other {
                    return Err(err("distance requires two distinct parts"));
                }
                let target = part_mesh(session.scene(), &other)?;
                let closest = distance::separation(&mesh, &target)?;
                // Detect both surface contact and complete solid containment without
                // equating contact with volume overlap.
                let pair = Scene {
                    name: String::new(),
                    parts: vec![
                        forge_core::Part {
                            id: part.clone(),
                            mesh,
                            ..Default::default()
                        },
                        forge_core::Part {
                            id: other.clone(),
                            mesh: target,
                            ..Default::default()
                        },
                    ],
                    ..Default::default()
                };
                let diagnostics = forge_geom::diagnostics(&pair, 1e-5)?;
                let overlap = diagnostics.intersections > 0;
                let warn = if overlap {
                    Some("Positive-volume penetration or containment detected; reposition with inspect_spatial and attach_part.")
                } else if closest.distance_m < 0.0001 {
                    Some("Surfaces contact within 0.1 mm; confirm this joint is intentional.")
                } else {
                    None
                };
                Ok(
                    json!({"part":part,"other":other,"space":"world","minimum_surface_distance_m":closest.distance_m,"points_m":[closest.a,closest.b],"method":"exact_triangle_pairs_bvh","intersecting":overlap,"wall_thickness":wall,"hint":warn}),
                )
            } else {
                Ok(json!({"part":part,"space":"world","wall_thickness":wall}))
            }
        }
        SpatialQuery::SliceCrossSection { part, axis, offset } => {
            if !offset.is_finite() {
                return Err(err("plane offset is not finite"));
            }
            let mesh = part_mesh(session.scene(), &part)?;
            section::slice(&mesh, &part, axis, offset)
        }
    }
}
fn valid_ray(r: SurfaceRay) -> Result<()> {
    if r.origin.is_finite() && r.direction.is_finite() && r.direction.length_squared() > 1e-12 {
        Ok(())
    } else {
        Err(err(
            "ray origin/direction must be finite and direction nonzero",
        ))
    }
}
pub(crate) fn part_mesh(scene: &Scene, id: &str) -> Result<Mesh> {
    let p = scene
        .part(id)
        .ok_or_else(|| err(format!("unknown part {id:?}")))?;
    if p.mesh.faces.is_empty() {
        return Err(err(format!("{id:?} has no triangles")));
    }
    Ok(transform_mesh(&p.mesh, scene.world_matrix(id)?))
}
fn area_samples(mesh: &Mesh, count: usize) -> Vec<(Vec3, Vec3, usize)> {
    let mut weighted = Vec::new();
    let mut total = 0.0_f64;
    for (i, ids) in mesh.triangles().enumerate() {
        let [a, b, c] = ids.map(|v| mesh.positions[v as usize]);
        let face = (b - a).cross(c - a);
        if face.length_squared() > 1e-24 {
            total += f64::from(face.length() * 0.5);
            weighted.push((total, i, ids, face.normalize()));
        }
    }
    if weighted.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::new();
    for i in 0..count {
        let target = total * (i as f64 + 0.5) / (count as f64);
        let k = weighted
            .partition_point(|f| f.0 < target)
            .min(weighted.len() - 1);
        let (_, tri, ids, n) = weighted[k];
        let u = ((i as f32 + 0.5) * 0.754_877_7).fract().sqrt();
        let v = ((i as f32 + 0.5) * 0.569_840_3).fract();
        let w = [1. - u, u * (1. - v), u * v];
        let p = ids
            .into_iter()
            .zip(w)
            .fold(Vec3::ZERO, |a, (id, w)| a + mesh.positions[id as usize] * w);
        let mut normal = if mesh.normals.len() == mesh.positions.len() {
            ids.into_iter()
                .zip(w)
                .fold(Vec3::ZERO, |a, (id, w)| a + mesh.normals[id as usize] * w)
                .normalize_or_zero()
        } else {
            n
        };
        if normal.length_squared() < 1e-14 || normal.dot(n) <= 0.0 {
            normal = n;
        }
        out.push((p, normal, tri));
    }
    out
}
pub(crate) fn wall_min(mesh: &Mesh, count: usize) -> Option<f32> {
    // Exact segment intersection for each shot; sampling coverage is explicit
    // and never reported as a proven global minimum thickness.
    if !forge_geom::is_watertight(mesh) {
        return None;
    }
    let bvh = forge_geom::SculptBvh::new(mesh).ok()?;
    let epsilon = mesh.bounds()?.size().max_element().max(1e-5) * 1e-5;
    area_samples(mesh, count)
        .into_iter()
        .filter_map(|(p, _, i)| {
            let mut out = None;
            let ids = mesh.triangles().nth(i)?;
            let [a, b, c] = ids.map(|j| mesh.positions[j as usize]);
            let normal = (b - a).cross(c - a).normalize_or_zero();
            if normal != Vec3::ZERO {
                let start = p - normal * epsilon;
                if let Some(h) = bvh.raycast(start, -normal) {
                    if i != h.triangle && h.normal.dot(normal) < -0.1 {
                        out = Some(h.distance + epsilon);
                    }
                }
            }
            out
        })
        .min_by(f32::total_cmp)
}
fn wall_thickness(mesh: &Mesh, count: usize) -> Result<Value> {
    let thickness = wall_min(mesh, count);
    Ok(
        json!({"min_sampled_m":thickness,"method":"exact_inward_triangle_hits_area_stratified","sample_budget":count,
        "global_minimum_proven":false,"thin_wall_warning":thickness.is_some_and(|v|v<0.001),
        "hint":if thickness.is_none(){Some("Closed, consistently oriented opposing surfaces are required; inspect manifold status and cross-sections.")}else{None}}),
    )
}

pub(crate) fn region_bounds(
    session: &Session,
    scene: &Scene,
    part: &str,
    region: &str,
) -> Result<Aabb> {
    let state = session
        .sculpt_state(part)
        .ok_or_else(|| err("no named regions for part"))?;
    let ids = &state
        .regions
        .get(region)
        .ok_or_else(|| err("unknown region"))?
        .vertex_indices;
    let m = scene.world_matrix(part)?;
    let p = scene.part(part).ok_or_else(|| err("unknown part"))?;
    Aabb::from_points(ids.iter().filter_map(|&i| {
        p.mesh
            .positions
            .get(i as usize)
            .map(|&v| m.transform_point3(v))
    }))
    .ok_or_else(|| err("region has no positions in this revision"))
}
