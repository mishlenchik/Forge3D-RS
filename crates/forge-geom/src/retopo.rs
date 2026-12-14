//! Retopology works shell by shell. A cylinder-like genus-zero component gets
//! a regular sweep of cross-sections. On bifurcations, handles or open sheets
//! the fallback pairs triangles across the best-conditioned shared diagonals.
//! Always discard stale UVs after changing vertex IDs.
use crate::{
    check, edges, import_analysis::shells, pair, point, recalculate_normals, remesh_isotropic,
    signed_volume, topology, vertex, HalfEdgeMesh, NormalMode, SculptBvh, LIMIT,
};
use forge_core::{ForgeError, Mesh, Result, RetopoConfig, Vec3};
use std::collections::HashMap;

/// Project each cage point to the nearest triangle. Reject a degenerate or
/// flipped result instead of leaking a partially projected, invalid cage.
pub fn shrinkwrap(mesh: &Mesh, target: &Mesh) -> Result<Mesh> {
    let closed = HalfEdgeMesh::new(mesh)?.closed();
    let surface = SculptBvh::new(target)?;
    let mut out = mesh.clone();
    for p in &mut out.positions {
        *p = surface
            .closest(*p)
            .ok_or_else(|| ForgeError("no projection target".into()))?
            .position;
    }
    for f in &mesh.faces {
        check(
            topology::area_vector(mesh, f).dot(topology::area_vector(&out, f)) > 0.,
            "shrinkwrap would flip or collapse a face",
        )?;
    }
    check(
        HalfEdgeMesh::new(&out)?.closed() == closed,
        "shrinkwrap changed connectivity",
    )?;
    recalculate_normals(&out, NormalMode::AngleWeighted)
}

fn area(m: &Mesh) -> f32 {
    m.faces
        .iter()
        .map(|f| topology::area_vector(m, f).length() as f32 * 0.5)
        .sum()
}

fn contours(m: &Mesh, axis: usize, h: f32) -> Vec<[Vec3; 2]> {
    let mut out = Vec::new();
    for f in &m.faces {
        let mut a = None;
        for (i, j) in edges(f) {
            let (p, q) = (point(m, i), point(m, j));
            if (p[axis] > h) != (q[axis] > h) {
                let mut cut = p.lerp(q, (h - p[axis]) / (q[axis] - p[axis]));
                cut[axis] = h;
                if let Some(v) = a.take() {
                    if v != cut {
                        out.push([v, cut])
                    }
                } else {
                    a = Some(cut)
                }
            }
        }
    }
    out
}

/// Axial local-minimum detection, not an anatomical classification. Avoid
/// calling tapering tips or tiny variations on smooth cylinders a joint.
pub fn detect_joint_centers(mesh: &Mesh) -> Result<Vec<Vec3>> {
    topology::check_mesh(mesh)?;
    let b = mesh.bounds().unwrap();
    let k = b.size().max_position();
    let a = (k + 1) % 3;
    let c = (k + 2) % 3;
    if b.size()[k] < 1.25 * b.size()[a].max(b.size()[c]) {
        return Ok(vec![]);
    }
    let mut samples = vec![];
    for i in 0..41 {
        let h = b.min[k] + (i as f32 + 0.5) / 41. * b.size()[k];
        let lines = contours(mesh, k, h);
        let center = forge_core::Aabb::from_points(lines.iter().flatten().copied())
            .map_or(b.center(), |p| p.center());
        let circumference = lines.iter().map(|[x, y]| x.distance(*y)).sum::<f32>();
        samples.push((circumference, center));
    }
    let mut joints = vec![];
    for i in 4..37 {
        let (v, p) = samples[i];
        if v > 0.
            && v < 0.89 * samples[i - 4].0.min(samples[i + 4].0)
            && v <= samples[i - 1].0
            && v < samples[i + 1].0
        {
            joints.push(p);
        }
    }
    Ok(joints)
}

fn levels(m: &Mesh, k: usize, joints: &[Vec3], cfg: &RetopoConfig) -> Result<Vec<f32>> {
    if !cfg.preserve_joint_loops {
        return Ok(vec![]);
    }
    let b = m.bounds().unwrap();
    let auto;
    let js = if joints.is_empty() {
        auto = detect_joint_centers(m)?;
        &auto[..]
    } else {
        joints
    };
    let mut z = vec![];
    for &p in js {
        if !p.cmpge(b.min).all() || !p.cmple(b.max).all() {
            continue;
        }
        let h = p[k];
        let gap = cfg
            .joint_loop_spacing_m
            .min((h - b.min[k]).min(b.max[k] - h) * 0.45);
        if gap > b.size()[k] * 1e-5 {
            z.extend([h - gap, h, h + gap])
        }
    }
    z.sort_by(f32::total_cmp);
    z.dedup_by(|x, y| (*x - *y).abs() < b.size()[k] * 1e-6);
    Ok(z)
}

// Axial cross-section sampling via first hits from an interior ray bundle.
// Requiring inward origin, outward hits, and a volume/deviation test rejects
// hollow, concave or branching cases rather than filling missing limbs.
fn axial(m: &Mesh, k: usize, budget: usize, z: &[f32]) -> Option<Mesh> {
    let bounds = m.bounds()?;
    let extent = bounds.size()[k];
    let step = (area(m) / budget as f32).sqrt();
    let n = (extent / step).round().clamp(5., 384.) as usize;
    let sides = (budget / (n + 1)).clamp(6, 384);
    if n * m.faces.len() > 12_000_000 {
        return None;
    }
    let mut planes = z.to_vec();
    for i in 1..=n {
        let h = bounds.min[k]
            + extent * 0.5 * (1. - (std::f32::consts::PI * i as f32 / (n + 1) as f32).cos());
        if z.iter().all(|&q| (q - h).abs() > step * 0.45) {
            planes.push(h)
        }
    }
    planes.sort_by(f32::total_cmp);
    let bvh = SculptBvh::new(m).ok()?;
    let mut out = Mesh::default();
    let mut first = None;
    let mut last = None;
    for (row, &h) in planes.iter().enumerate() {
        let lines = contours(m, k, h);
        let center = forge_core::Aabb::from_points(lines.iter().flatten().copied())?.center();
        first.get_or_insert(center);
        last = Some(center);
        for i in 0..sides {
            let (s, c) = (std::f32::consts::TAU * i as f32 / sides as f32).sin_cos();
            let mut dir = Vec3::ZERO;
            dir[(k + 1) % 3] = c;
            dir[(k + 2) % 3] = s;
            let hit = bvh.raycast(center, dir)?;
            if hit.normal.dot(dir) < 0.03 {
                return None;
            }
            out.positions.push(hit.position);
        }
        if row > 0 {
            let offset = ((row - 1) * sides) as u32;
            for i in 0..sides {
                let a = offset + i as u32;
                let b = offset + ((i + 1) % sides) as u32;
                out.faces
                    .push(vec![a, b, b + sides as u32, a + sides as u32]);
            }
        }
    }
    let mut up = Vec3::ZERO;
    up[k] = 1.;
    let base = vertex(&mut out, bvh.raycast(first?, -up)?.position);
    let tip = vertex(&mut out, bvh.raycast(last?, up)?.position);
    let offset = ((planes.len() - 1) * sides) as u32;
    for i in 0..sides {
        let (a, b) = (i as u32, ((i + 1) % sides) as u32);
        out.faces.push(vec![base, b, a]);
        out.faces.push(vec![tip, a + offset, b + offset]);
    }
    let volume_ratio = signed_volume(&out) / signed_volume(m);
    if !(0.935..=1.04).contains(&volume_ratio) {
        return None;
    }
    let eval = SculptBvh::new(&out).ok()?;
    let max_deviation = (step * 0.58).min(extent * 0.033);
    for &v in &m.positions {
        if eval.closest(v)?.distance > max_deviation {
            return None;
        }
    }
    Some(out)
}

// A matching across high-quality diagonals. Keep the old diagonal as the
// fan diagonal, so the piecewise linear surface is identical before smoothing.
fn pair_faces(m: &Mesh) -> Result<Mesh> {
    let source = Mesh {
        positions: m.positions.clone(),
        faces: m.triangles().map(|x| x.to_vec()).collect(),
        ..Default::default()
    };
    let t = HalfEdgeMesh::new(&source)?;
    let e = &t.half_edges;
    let m = &t.mesh;
    let mut candidates = vec![];
    for (i, h) in e.iter().enumerate() {
        let Some(twin) = h.twin.filter(|&j| j > i) else {
            continue;
        };
        let g = &e[twin];
        let u = h.origin;
        let v = g.origin;
        let f = [u, e[g.prev].origin, v, e[h.prev].origin];
        let na = topology::normal(m, &m.faces[h.face]);
        let nb = topology::normal(m, &m.faces[g.face]);
        let dot = na.dot(nb);
        if dot < 0.73 {
            continue;
        }
        let n = (na + nb).normalize_or_zero();
        let dirs = f.map(|i| point(m, i));
        let mut score = 1f32;
        for j in 0..4 {
            let left = (dirs[j] - dirs[(j + 3) % 4]).normalize_or_zero();
            let right = (dirs[(j + 1) % 4] - dirs[j]).normalize_or_zero();
            score = score.min(left.cross(right).dot(n));
        }
        if score > 0.14 {
            candidates.push((score + 0.7 * dot, h.face, g.face, f));
        }
    }
    candidates.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
    let mut used = vec![false; m.faces.len()];
    let mut faces = Vec::new();
    for (_, i, j, f) in candidates {
        if !used[i] && !used[j] {
            used[i] = true;
            used[j] = true;
            faces.push(f.to_vec());
        }
    }
    faces.extend(
        m.faces
            .iter()
            .zip(used)
            .filter(|(_, used)| !*used)
            .map(|(f, _)| f.clone()),
    );
    Ok(Mesh {
        positions: m.positions.clone(),
        faces,
        ..Default::default()
    })
}

// Shared split IDs across adjacent faces produce true edge rings, not a
// shader overlay. The cut runs after matching so no ring can be paired away.
fn slice(m: &mut Mesh, k: usize, h: f32) -> Result<()> {
    let mut cuts = HashMap::new();
    for f in std::mem::take(&mut m.faces) {
        let mut halves = [Vec::new(), Vec::new()];
        if f.iter().all(|&i| point(m, i)[k] <= h) || f.iter().all(|&i| point(m, i)[k] >= h) {
            m.faces.push(f);
            continue;
        }
        for (a, b) in edges(&f) {
            let (p, q) = (point(m, a), point(m, b));
            if p[k] <= h {
                halves[0].push(a)
            }
            if p[k] >= h {
                halves[1].push(a)
            }
            if (p[k] - h) * (q[k] - h) < 0. {
                let v = *cuts.entry(pair(a, b)).or_insert_with(|| {
                    let mut r = p.lerp(q, (h - p[k]) / (q[k] - p[k]));
                    r[k] = h;
                    vertex(m, r)
                });
                halves[0].push(v);
                halves[1].push(v);
            }
        }
        for mut piece in halves {
            check((3..=5).contains(&piece.len()), "non-convex loop cut")?;
            if piece.len() == 5 {
                let mut best = (0., 0);
                for j in 0..5 {
                    let u = point(m, piece[j]);
                    let v = point(m, piece[(j + 1) % 5]);
                    let w = point(m, piece[(j + 2) % 5]);
                    let area = (v - u).cross(w - u).length_squared();
                    if area > best.0 {
                        best = (area, j)
                    }
                }
                piece.rotate_left(best.1);
                m.faces.push(piece[0..3].to_vec());
                piece.remove(1);
            }
            m.faces.push(piece);
        }
    }
    topology::check_mesh(m)
}
fn all_quads(m: &Mesh) -> Mesh {
    let mut out = Mesh {
        positions: m.positions.clone(),
        ..Default::default()
    };
    let mut cuts = HashMap::new();
    for f in &m.faces {
        let center = vertex(
            &mut out,
            f.iter().map(|&i| point(m, i)).sum::<Vec3>() / f.len() as f32,
        );
        let mid: Vec<_> = edges(f)
            .map(|(a, b)| {
                *cuts
                    .entry(pair(a, b))
                    .or_insert_with(|| vertex(&mut out, (point(m, a) + point(m, b)) * 0.5))
            })
            .collect();
        for (i, &v) in f.iter().enumerate() {
            out.faces
                .push(vec![v, mid[i], center, mid[(i + f.len() - 1) % f.len()]]);
        }
    }
    out
}

fn regularize(m: &Mesh, target: usize, project: bool) -> Mesh {
    if m.triangle_count() < target * 4 || m.triangle_count() > 360_000 {
        return m.clone();
    }
    let goal = (area(m) / (target as f32)).sqrt();
    if let Ok(mut candidate) = remesh_isotropic(m, goal) {
        if project {
            let Ok(projected) = shrinkwrap(&candidate, m) else {
                return m.clone();
            };
            candidate = projected;
        }
        let ratio = signed_volume(&candidate) / signed_volume(m);
        if (0.95..=1.05).contains(&ratio) && candidate.triangle_count() < m.triangle_count() {
            if let Ok(tree) = SculptBvh::new(&candidate) {
                if m.positions
                    .iter()
                    .all(|&p| tree.closest(p).is_some_and(|q| q.distance < goal * 0.6))
                {
                    return candidate;
                }
            }
        }
    }
    m.clone()
}

fn retopo_shell(m: &Mesh, budget: usize, joints: &[Vec3], cfg: &RetopoConfig) -> Result<Mesh> {
    let topology = HalfEdgeMesh::new(m)?;
    let k = m.bounds().unwrap().size().max_position();
    let cuts = levels(m, k, joints, cfg)?;
    check(cuts.len() <= 192, "too many axial cuts")?;
    let closed = topology.closed();
    let sphere_topology =
        closed && m.positions.len() + m.faces.len() == topology.half_edges.len() / 2 + 2;
    if sphere_topology && m.faces.len() >= 60 {
        if let Some(cage) = axial(m, k, budget, &cuts) {
            if let Ok(cage) = if cfg.shrinkwrap {
                shrinkwrap(&cage, m)
            } else {
                Ok(cage)
            } {
                if crate::is_watertight(&cage) {
                    return Ok(cage);
                }
            }
        }
    }
    let shape = if closed {
        regularize(m, budget, cfg.shrinkwrap)
    } else {
        m.clone()
    };
    let mut result = pair_faces(&shape)?;
    for h in cuts {
        slice(&mut result, k, h)?;
    }
    if result.faces.iter().filter(|f| f.len() == 4).count() * 2 <= result.faces.len() {
        check(
            result.faces.len() <= LIMIT / 4,
            "quadrangulation budget exceeded",
        )?;
        result = all_quads(&result);
    }
    if cfg.shrinkwrap {
        // Reproject newly generated points as well as a reduced cage.
        result = shrinkwrap(&result, m)?;
    }
    check(
        HalfEdgeMesh::new(&result)?.closed() == closed,
        "retopo changed boundary state",
    )?;
    Ok(result)
}

/// Local-space joint points. Without hints, elongated necks are detected from
/// local minima in slice perimeter. The face budget is soft: do not sacrifice
/// watertightness, genus or protected loops to meet a reduction target.
pub fn auto_retopology(mesh: &Mesh, joints: &[Vec3], cfg: &RetopoConfig) -> Result<Mesh> {
    cfg.validate()?;
    check(
        cfg.target_faces <= LIMIT && joints.len() <= 64 && joints.iter().all(|p| p.is_finite()),
        "invalid retopology budget or joints",
    )?;
    let fixed;
    let mesh = if HalfEdgeMesh::new(mesh).is_err() {
        fixed = crate::repair_imported_mesh(mesh)?.0;
        &fixed
    } else {
        mesh
    };
    let components = shells(mesh)?;
    let total = mesh.triangle_count();
    let mut out = Mesh::default();
    for shell in &components {
        let budget = ((shell.triangle_count() as f64 / total as f64 * cfg.target_faces as f64)
            .round() as usize)
            .clamp(12, (shell.triangle_count() / 2).max(12));
        let result = retopo_shell(shell, budget, joints, cfg)?;
        let offset = out.positions.len() as u32;
        out.positions.extend(result.positions);
        out.faces.extend(
            result
                .faces
                .into_iter()
                .map(|f| f.into_iter().map(|v| v + offset).collect()),
        );
        check(
            out.positions.len() <= LIMIT && out.faces.len() <= LIMIT,
            "retopology exceeds mesh budget",
        )?;
    }
    recalculate_normals(&out, NormalMode::AngleWeighted)
}
