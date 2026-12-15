//! Automatic skinning and pose solving in bind-world (right-handed Y-up).
use crate::{check, pose_world_matrices};
use forge_core::*;
use std::{cmp::Reverse, collections::BinaryHeap};

fn distance(p: Vec3, a: Vec3, b: Vec3) -> f32 {
    let d = b - a;
    p.distance(a + d * ((p - a).dot(d) / d.length_squared().max(1e-30)).clamp(0., 1.))
}

/// Multi-source Dijkstra on the welded edge graph. For each bone, seed only
/// vertices in its segment Voronoi region. Distances propagate over the
/// surface, never between disjoint shells or across a folded limb's air gap.
/// Heat mode diffuses those fields across inverse-length weighted edges.
pub fn auto_skin_mesh(
    mesh: &Mesh,
    skeleton: &Skeleton,
    cfg: &SkinningConfig,
) -> Result<Vec<VertexSkinWeights>> {
    cfg.validate()?;
    let bind = skeleton.world_bind_matrices()?;
    let top = crate::repair::topology_or_repair(mesh)?;
    let p = &top.mesh.positions;
    let n = p.len();
    let count = bind.len();
    check(
        count > 0 && count <= u16::MAX as usize && n.saturating_mul(count) <= 6_000_000,
        "invalid skeleton or binding budget exceeded",
    )?;
    if cfg.method == SkinningMethod::Heat {
        check(
            n * count * cfg.iterations as usize <= 180_000_000,
            "heat iteration budget exceeded",
        )?;
    }
    let mut segments = vec![vec![]; count];
    for (i, b) in skeleton.bones.iter().enumerate() {
        if let Some(parent) = b.parent {
            segments[parent].push(bind[i].w_axis.truncate());
        }
    }
    for (i, children) in segments.iter_mut().enumerate() {
        if children.is_empty() {
            children.push(bind[i].w_axis.truncate());
        }
    }
    let mut graph = vec![vec![]; n];
    for h in &top.half_edges {
        let a = h.origin as usize;
        let b = top.half_edges[h.next].origin as usize;
        let l = p[a].distance(p[b]);
        check(l > 0. && l.is_finite(), "invalid geodesic edge")?;
        graph[a].push((b, l));
        if h.twin.is_none() {
            graph[b].push((a, l));
        }
    }
    let eps = (top.mesh.bounds().unwrap().size().length() * 1e-6).max(1e-12);
    let mut fields = vec![f32::INFINITY; n * count];
    let mut near = vec![f32::INFINITY; n];
    for (v, &q) in p.iter().enumerate() {
        for (i, ends) in segments.iter().enumerate() {
            let a = bind[i].w_axis.truncate();
            let d = ends
                .iter()
                .map(|&b| distance(q, a, b))
                .fold(f32::INFINITY, f32::min);
            fields[v * count + i] = d;
            near[v] = near[v].min(d);
        }
        check(near[v].is_finite(), "non-finite binding distance")?;
    }
    for i in 0..count {
        let mut heap = BinaryHeap::new();
        for v in 0..n {
            let d = &mut fields[v * count + i];
            if *d <= near[v] + eps {
                // Positive finite f32 bit patterns are monotonically ordered.
                heap.push(Reverse((d.to_bits(), v)));
            } else {
                *d = f32::INFINITY;
            }
        }
        while let Some(Reverse((bits, v))) = heap.pop() {
            let d = f32::from_bits(bits);
            if d > fields[v * count + i] {
                continue;
            }
            for &(j, l) in &graph[v] {
                let old = &mut fields[j * count + i];
                if d + l < *old {
                    *old = d + l;
                    heap.push(Reverse((old.to_bits(), j)));
                }
            }
        }
    }
    for (v, row) in fields.chunks_exact_mut(count).enumerate() {
        let mut sum = 0.;
        for w in row.iter_mut() {
            *w = ((near[v] + eps) / (*w + eps))
                .clamp(0., 1.)
                .powf(cfg.falloff);
            sum += *w;
        }
        for w in row {
            *w /= sum;
        }
    }
    if cfg.method == SkinningMethod::Heat {
        let mut next = fields.clone();
        for _ in 0..cfg.iterations {
            for (i, edges) in graph.iter().enumerate() {
                let degree = edges.iter().map(|(_, l)| 1. / l).sum::<f32>();
                for j in 0..count {
                    let avg = edges
                        .iter()
                        .map(|&(v, l)| fields[v * count + j] / l)
                        .sum::<f32>()
                        / degree;
                    next[i * count + j] = 0.55 * fields[i * count + j] + 0.45 * avg;
                }
            }
            std::mem::swap(&mut next, &mut fields);
        }
    }
    let mut result = vec![];
    for row in fields.chunks_exact(count) {
        let mut ranked: Vec<_> = row
            .iter()
            .enumerate()
            .filter(|(_, w)| **w > 0.)
            .map(|(i, &v)| (i as u16, v))
            .collect();
        ranked.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        result.push(VertexSkinWeights::normalized(
            ranked.into_iter().take(cfg.max_influences as usize),
        )?);
    }
    Ok(top
        .source_vertices
        .iter()
        .map(|&i| result[i as usize])
        .collect())
}

pub fn solve_fk(s: &Skeleton, pose: &BonePose) -> Result<Vec<Mat4>> {
    pose_world_matrices(s, pose)
}

fn unit(v: Vec3) -> Result<Vec3> {
    v.try_normalize()
        .ok_or_else(|| ForgeError("degenerate IK segment".into()))
}
fn side(axis: Vec3, pole: Vec3) -> Vec3 {
    (pole - axis * axis.dot(pole))
        .try_normalize()
        .unwrap_or_else(|| axis.any_orthonormal_vector())
}

fn align(s: &Skeleton, ids: &[usize], p: &[Vec3], pose: &mut BonePose) -> Result<()> {
    // Assemble the chain proximal to distal, recomputing constrained FK
    // after each correction. A world-space arc is conjugated to local bind.
    for (j, w) in ids.windows(2).enumerate() {
        let world = solve_fk(s, pose)?;
        let a = world[w[0]];
        let b = world[w[1]];
        let (scale, rot, origin) = a.to_scale_rotation_translation();
        check(
            (scale.max_element() - scale.min_element()).abs() <= 1e-5 * scale.max_element(),
            "IK requires uniform world scale",
        )?;
        let current = unit(b.w_axis.truncate() - origin)?;
        let desired = unit(p[j + 1] - p[j])?;
        let arc = Quat::from_rotation_arc(current, desired);
        let bone = &s.bones[w[0]];
        let prior = pose.get(&bone.name).copied().unwrap_or(Quat::IDENTITY);
        let delta = prior * rot.conjugate() * arc * rot;
        pose.insert(bone.name.clone(), crate::rig::bounded(delta, bone.limits)?);
    }
    Ok(())
}

/// Analytic law-of-cosines for a two-link chain. Longer chains use FABRIK.
/// The named end bone is the effector point (not an implicit tip extension).
/// Unreachable targets extend to the closest reachable radius; joint limits
/// always take precedence. Call solve_fk to inspect the achieved residual.
pub fn solve_ik(s: &Skeleton, chain: &IkChain, pose: &BonePose) -> Result<BonePose> {
    check(
        (2..=128).contains(&chain.bones.len())
            && chain.target.is_finite()
            && chain.pole.is_none_or(|x| x.is_finite())
            && chain.tolerance_m.is_finite()
            && chain.tolerance_m > 0.
            && chain.iterations > 0
            && chain.iterations <= 4096,
        "invalid IK request",
    )?;
    let ids = chain
        .bones
        .iter()
        .map(|name| {
            s.bone_index(name)
                .ok_or_else(|| ForgeError(format!("unknown IK bone {name}")))
        })
        .collect::<Result<Vec<_>>>()?;
    check(
        ids.windows(2).all(|w| s.bones[w[1]].parent == Some(w[0])),
        "IK chain is not contiguous",
    )?;
    let world = solve_fk(s, pose)?;
    let mut p: Vec<_> = ids.iter().map(|&i| world[i].w_axis.truncate()).collect();
    let end = p.len() - 1;
    let l: Vec<_> = p.windows(2).map(|w| w[0].distance(w[1])).collect();
    check(
        l.iter().all(|&d| d > 1e-7 && d.is_finite()),
        "zero-length IK bone",
    )?;
    let root = p[0];
    let length = l.iter().sum::<f32>();
    let reach = chain.target - root;
    let dir = reach.try_normalize().unwrap_or(unit(p[1] - root)?);
    let toward = side(dir, chain.pole.unwrap_or(p[1]) - root);
    if reach.length() >= length || end == 1 {
        for j in 0..end {
            p[j + 1] = p[j] + l[j] * dir
        }
    } else if end == 2 {
        let r = reach.length().max((l[0] - l[1]).abs());
        let d = if r <= 1e-8 {
            0.
        } else {
            ((l[0] * l[0] - l[1] * l[1] + r * r) / (2. * r)).clamp(-l[0], l[0])
        };
        p[1] = root + d * dir + (l[0] * l[0] - d * d).max(0.).sqrt() * toward;
        p[2] = root + r * dir;
    } else {
        // Break the straight-chain singularity in the requested pole plane.
        if chain.pole.is_some()
            || p[1..end]
                .iter()
                .all(|q| (*q - root).cross(dir).length() < length * 1e-6)
        {
            for (i, q) in p.iter_mut().enumerate().take(end).skip(1) {
                let t = i as f32 / end as f32;
                *q = root
                    + dir * (length * t)
                    + toward * (length * 0.18 * (std::f32::consts::PI * t).sin());
            }
        }
        for _ in 0..chain.iterations {
            p[end] = chain.target;
            for j in (0..end).rev() {
                let away = (p[j] - p[j + 1]).try_normalize().unwrap_or(-dir);
                p[j] = p[j + 1] + l[j] * away;
            }
            p[0] = root;
            for j in 0..end {
                let along = (p[j + 1] - p[j]).try_normalize().unwrap_or(dir);
                p[j + 1] = p[j] + l[j] * along;
            }
            if p[end].distance(chain.target) <= chain.tolerance_m {
                break;
            }
        }
    }
    let mut solved = pose.clone();
    align(s, &ids, &p, &mut solved)?;
    solve_fk(s, &solved)?;
    Ok(solved)
}

/// Rebind selected deformable parts in the skeleton's world bind frame.
/// Existing assignments outside the selection are untouched. All weights
/// are prepared before publication, including for mirrored instances.
pub fn auto_skin_parts(
    doc: &mut RigDocument,
    parts: &[String],
    cfg: &SkinningConfig,
) -> Result<()> {
    cfg.validate()?;
    check((1..=256).contains(&parts.len()), "invalid skin selection")?;
    let mut updates = std::collections::BTreeMap::new();
    let mut remaining = 6_000_000usize;
    let mut diffusion = 180_000_000usize;
    for id in parts {
        check(!updates.contains_key(id), "duplicate skin selection")?;
        let mut matches = doc.scene.parts.iter().filter(|p| p.id == *id);
        let part = matches
            .next()
            .ok_or_else(|| ForgeError(format!("unknown skin part {id}")))?;
        check(matches.next().is_none(), "ambiguous skin part")?;
        let n = part
            .mesh
            .positions
            .len()
            .saturating_mul(doc.skeleton.bones.len());
        remaining = remaining
            .checked_sub(n)
            .ok_or_else(|| ForgeError("scene binding budget exceeded".into()))?;
        if cfg.method == SkinningMethod::Heat {
            diffusion = diffusion
                .checked_sub(n.saturating_mul(usize::from(cfg.iterations)))
                .ok_or_else(|| ForgeError("scene diffusion budget exceeded".into()))?;
        }
        let world = doc.scene.world_matrix(id)?;
        check(
            world.is_finite() && world.inverse().is_finite(),
            "singular skin transform",
        )?;
        let mut mesh = part.mesh.clone();
        mesh.normals.clear();
        mesh.uvs.clear();
        for v in &mut mesh.positions {
            *v = world.transform_point3(*v);
        }
        if world.determinant() < 0. {
            for f in &mut mesh.faces {
                f.reverse();
            }
        }
        updates.insert(id.clone(), auto_skin_mesh(&mesh, &doc.skeleton, cfg)?);
    }
    doc.skins.extend(updates);
    Ok(())
}
