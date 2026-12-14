//! Orientation recovery for independent imported shells. Never use proximity
//! welding here: only identical positions across UV/normal seams match.
use crate::{check, edges, pair, point, recalculate_normals, topology, HalfEdgeMesh, NormalMode};
use forge_core::*;
use serde::Serialize;
use std::collections::{HashMap, VecDeque};

#[derive(Debug, Default, Clone, Copy, PartialEq, Serialize)]
pub struct WindingReport {
    pub shells: usize,
    pub closed_shells: usize,
    pub flipped_faces: usize,
    /// Original normals opposed to the angle-weighted repaired vertex normal.
    pub opposed_normals: usize,
}

/// Rebuild coherent winding without dropping UVs, changing vertex IDs or
/// filling holes. Closed shells are independent solids, NOT nested subtraction
/// cutters; open components retain majority orientation. Reject ambiguous fans.
pub fn repair_imported_mesh(input: &Mesh) -> Result<(Mesh, WindingReport)> {
    topology::check_mesh(input)?;
    let mut weld = HashMap::new();
    let ids: Vec<_> = input
        .positions
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let k = p.to_array().map(|x| if x == 0. { 0 } else { x.to_bits() });
            *weld.entry(k).or_insert(i as u32)
        })
        .collect();
    let count = input.faces.len();
    let mut graph = vec![Vec::new(); count];
    let mut links = HashMap::new();
    for (i, f) in input.faces.iter().enumerate() {
        for (a, b) in edges(f) {
            let (u, v) = (ids[a as usize], ids[b as usize]);
            check(u != v, "collapsed imported edge")?;
            let t = links.entry(pair(u, v)).or_insert(Some((i, u < v)));
            let (j, forward) =
                t.ok_or_else(|| ForgeError("more than two faces at an imported edge".into()))?;
            if j != i {
                let opposite = forward == (u < v);
                graph[i].push((j, opposite));
                graph[j].push((i, opposite));
                *t = None;
            }
        }
    }
    let mut seen = vec![None; count];
    let mut report = WindingReport::default();
    let mut mesh = input.clone();
    for seed in 0..count {
        if seen[seed].is_some() {
            continue;
        }
        let mut q = VecDeque::from([seed]);
        let mut component = vec![];
        let mut closed = true;
        let mut volume6 = 0f64;
        let mut negative_count = 0;
        let origin = point(input, input.faces[seed][0]).as_dvec3();
        seen[seed] = Some(false);
        while let Some(i) = q.pop_front() {
            component.push(i);
            let f = &input.faces[i];
            closed &= graph[i].len() == f.len();
            let reverse = seen[i].unwrap();
            negative_count += usize::from(reverse);
            volume6 += (point(input, f[0]).as_dvec3() - origin)
                .dot(topology::area_vector(input, f))
                * if reverse { -1. } else { 1. };
            for &(j, odd) in &graph[i] {
                let parity = reverse ^ odd;
                if let Some(prior) = seen[j] {
                    check(prior == parity, "non-orientable imported shell")?;
                } else {
                    seen[j] = Some(parity);
                    q.push_back(j);
                }
            }
        }
        report.shells += 1;
        report.closed_shells += usize::from(closed);
        let invert = if closed {
            check(
                volume6.is_finite() && volume6 != 0.,
                "zero volume imported shell",
            )?;
            volume6 < 0.
        } else {
            negative_count * 2 > component.len()
        };
        for i in component {
            if seen[i].unwrap() ^ invert {
                // Keep the fan root fixed for any non-triangle.
                mesh.faces[i][1..].reverse();
                report.flipped_faces += 1;
            }
        }
    }
    let rebuilt = recalculate_normals(&mesh, NormalMode::AngleWeighted)?;
    mesh.normals = vec![Vec3::ZERO; input.positions.len()];
    for (src, dst) in mesh.faces.iter().zip(&rebuilt.faces) {
        for (&a, &b) in src.iter().zip(dst) {
            mesh.normals[a as usize] = rebuilt.normals[b as usize];
        }
    }
    report.opposed_normals = input
        .normals
        .iter()
        .zip(&mesh.normals)
        .filter(|(a, b)| a.dot(**b) < 0.)
        .count();
    Ok((mesh, report))
}

/// Keep valid authored topology intact (including subtractive shells).
/// Only ambiguous edge winding needs recovery before welded-graph operations.
pub(crate) fn topology_or_repair(mesh: &Mesh) -> Result<HalfEdgeMesh> {
    HalfEdgeMesh::new(mesh).or_else(|_| HalfEdgeMesh::new(&repair_imported_mesh(mesh)?.0))
}

/// Choose the largest body by polygon area, bake the entire original transform,
/// repair independent solids, centre the support on XZ and ground its real
/// lowest vertex. The returned translation can be inverted to recover world space.
pub fn prepare_imported_body(scene: &Scene) -> Result<(Part, WindingReport, Vec3)> {
    let normalized = crate::normalize_imported_scene(scene)?;
    let area = |p: &Part| {
        p.mesh
            .faces
            .iter()
            .map(|f| topology::area_vector(&p.mesh, f).length())
            .sum::<f64>()
    };
    let mut part = normalized
        .parts
        .iter()
        .filter(|p| !p.mesh.faces.is_empty())
        .max_by(|a, b| area(a).total_cmp(&area(b)).then_with(|| b.id.cmp(&a.id)))
        .cloned()
        .ok_or_else(|| ForgeError("no imported surface".into()))?;
    let pivot = normalized.world_matrix(&part.id)?.w_axis.truncate();
    let (mut mesh, report) = repair_imported_mesh(&part.mesh)?;
    let b = mesh.bounds().unwrap();
    let delta = Vec3::new(-b.center().x, -b.min.y, -b.center().z);
    for p in &mut mesh.positions {
        *p += delta;
    }
    part.mesh = mesh;
    part.parent = None;
    part.transform = Transform::default();
    Ok((part, report, delta - pivot))
}

/// Geometry-driven rig for an elongated body. This is not an anatomical
/// classifier: bend sites follow narrow sections of the largest shell, with
/// the root at the less segmented end. Return sites in bind coordinates.
pub fn auto_axial_skeleton(mesh: &Mesh) -> Result<(Skeleton, Vec<Vec3>)> {
    let parts = crate::import_analysis::shells(mesh)?;
    let main = parts
        .iter()
        .max_by_key(|m| m.triangle_count())
        .ok_or_else(|| ForgeError("missing body shell".into()))?;
    let b = main.bounds().unwrap();
    let k = b.size().max_position();
    let mut joints = crate::detect_joint_centers(main)?;
    check(
        !joints.is_empty(),
        "axial rig requires a detectable narrow section",
    )?;
    joints.sort_by(|a, b| a[k].total_cmp(&b[k]));
    let high = b.max[k] - joints.last().unwrap()[k] > joints[0][k] - b.min[k];
    if high {
        joints.reverse();
    }
    let mut start = b.center();
    let mut end = start;
    start[k] = if high { b.max[k] } else { b.min[k] };
    end[k] = if high { b.min[k] } else { b.max[k] };
    let mut skeleton = Skeleton::default();
    let mut prev = Vec3::ZERO;
    for (i, p) in std::iter::once(start)
        .chain(joints.iter().copied())
        .chain(std::iter::once(end))
        .enumerate()
    {
        skeleton.bones.push(Bone {
            name: format!("spine_{i}"),
            parent: i.checked_sub(1),
            bind: Transform {
                translation: p - prev,
                ..Default::default()
            },
            limits: None,
        });
        prev = p;
    }
    skeleton.world_bind_matrices()?;
    Ok((skeleton, joints))
}
