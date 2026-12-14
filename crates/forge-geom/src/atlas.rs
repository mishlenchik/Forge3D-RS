//! Projection charts, area-normalized texel density, and shelf packing.
//! Every triangle is checked *after* conversion to the final f32 UVs. A
//! folded projection is cut and repacked, never hidden under another island.
use super::*;
use forge_core::{TexelDensity, UvAtlas, UvIsland, UvUnwrapParams};
use glam::{DVec2, DVec3};
use std::collections::{HashMap, HashSet, VecDeque};

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct UvAtlasMetrics {
    /// Fraction of the image area covered by triangle interiors, excluding padding.
    pub coverage: f64,
    /// Extra render vertices used to split charts (relative to used input IDs).
    pub seam_vertices: usize,
    pub min_density: f64,
    pub max_density: f64,
    /// Square root of total texel area divided by total surface area.
    pub achieved_density: f64,
}

fn validate_size(width: u32, height: u32, padding: u32) -> Result<()> {
    check(
        (1..=8192).contains(&width)
            && (1..=8192).contains(&height)
            && padding.saturating_mul(2) < width.min(height),
        "UV atlas must be 1..8192 pixels per side with room for padding",
    )
}
fn cross([a, b, c]: [DVec3; 3]) -> DVec3 {
    (b - a).cross(c - a)
}
fn orient(a: DVec2, b: DVec2, c: DVec2) -> f64 {
    (b - a).perp_dot(c - a)
}
fn area([a, b, c]: [DVec2; 3]) -> f64 {
    orient(a, b, c)
}

struct Surface<'a> {
    mesh: &'a Mesh,
    tris: Vec<[u32; 3]>,
    normals: Vec<DVec3>,
    welded: Vec<u32>,
    areas: Vec<f64>,
    neighbors: Vec<[usize; 3]>,
}
const NONE: usize = usize::MAX;
impl<'a> Surface<'a> {
    fn new(mesh: &'a Mesh) -> Result<Self> {
        topology::check_mesh(mesh)?;
        check(
            mesh.triangle_count() <= LIMIT,
            "UV triangle budget exceeded",
        )?;
        let tris = mesh.triangles().collect::<Vec<_>>();
        let mut normals = Vec::with_capacity(tris.len());
        let mut areas = Vec::with_capacity(tris.len());
        let mut neighbors = vec![[NONE; 3]; tris.len()];
        // Reconnect shading and pre-existing UV seams by exact coordinates.
        // Preserve original source IDs and hard normals in the output. More
        // than two incident faces (e.g. touching solids) are never stitched.
        let mut positions = HashMap::new();
        let welded = mesh
            .positions
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let key = p.to_array().map(|v| if v == 0. { 0 } else { v.to_bits() });
                *positions.entry(key).or_insert(i as u32)
            })
            .collect::<Vec<_>>();
        let mut edges = HashMap::new();
        for (i, &tri) in tris.iter().enumerate() {
            let n = cross(tri.map(|id| point(mesh, id).as_dvec3()));
            let len = n.length();
            check(len > 0., "UV unwrap: degenerate source triangle")?;
            normals.push(n / len);
            areas.push(0.5 * len);
            for j in 0..3 {
                let (a, b) = (welded[tri[j] as usize], welded[tri[(j + 1) % 3] as usize]);
                let shared = edges.entry(pair(a, b)).or_insert((i, j, a));
                let (k, s, first) = *shared;
                if k == i || k == NONE {
                    continue;
                }
                if neighbors[k][s] != NONE {
                    let other = neighbors[k][s];
                    for link in &mut neighbors[other] {
                        if *link == k {
                            *link = NONE;
                        }
                    }
                    neighbors[k][s] = NONE;
                    shared.0 = NONE;
                } else if first == b {
                    neighbors[k][s] = i;
                    neighbors[i][j] = k;
                } else {
                    shared.0 = NONE;
                }
            }
        }
        Ok(Self {
            mesh,
            tris,
            normals,
            welded,
            areas,
            neighbors,
        })
    }

    fn regions(&self) -> Vec<Vec<usize>> {
        // Six connected directional seeds prevent coherent circular patches
        // from getting diced into many strips by a single face's normal.
        let poles = self
            .normals
            .iter()
            .map(|n| {
                let d = n.abs().max_position();
                d * 2 + usize::from(n[d] < 0.)
            })
            .collect::<Vec<_>>();
        let mut owner = vec![NONE; self.tris.len()];
        let mut regions = Vec::new();
        for i in 0..self.tris.len() {
            if owner[i] != NONE {
                continue;
            }
            let mut q = VecDeque::from([i]);
            owner[i] = regions.len();
            let mut ids = Vec::new();
            while let Some(t) = q.pop_front() {
                ids.push(t);
                for &j in &self.neighbors[t] {
                    if j != NONE && owner[j] == NONE && poles[i] == poles[j] {
                        owner[j] = regions.len();
                        q.push_back(j);
                    }
                }
            }
            regions.push(ids);
        }
        self.coalesce(regions, owner)
    }

    fn cone(&self, ids: &[usize], center: DVec3) -> (DVec3, f64) {
        // Angular minimax refinement; blend towards the current furthest
        // outlier with a diminishing step to avoid squeezing a small bevel.
        let mut n = center.normalize();
        let mut best = (n, -1.);
        for k in 0..22 {
            let mut worst = 1.;
            let mut far = n;
            for &i in ids {
                let dot = n.dot(self.normals[i]);
                if dot < worst {
                    worst = dot;
                    far = self.normals[i];
                }
            }
            if worst > best.1 {
                best = (n, worst);
            }
            if worst > 0.82 {
                break;
            }
            n = (n * (k as f64 + 2.) + far).normalize();
        }
        best
    }

    fn coalesce(&self, mut regions: Vec<Vec<usize>>, mut owner: Vec<usize>) -> Vec<Vec<usize>> {
        let mut sums = regions
            .iter()
            .map(|ids| {
                ids.iter()
                    .map(|&i| self.areas[i] * self.normals[i])
                    .sum::<DVec3>()
            })
            .collect::<Vec<_>>();
        let mut areas = regions
            .iter()
            .map(|ids| ids.iter().map(|&i| self.areas[i]).sum::<f64>())
            .collect::<Vec<_>>();
        let mut work = 0usize;
        for _ in 0..8 {
            let mut order: Vec<_> = (0..regions.len())
                .filter(|&i| !regions[i].is_empty())
                .collect();
            order.sort_unstable_by(|&a, &b| areas[a].total_cmp(&areas[b]).then(a.cmp(&b)));
            let mut changed = false;
            let mut used = vec![false; regions.len()];
            for i in order {
                if used[i] || work > self.tris.len() * 96 {
                    continue;
                }
                let mut joins = vec![];
                for &t in &regions[i] {
                    for &k in &self.neighbors[t] {
                        if k == NONE
                            || owner[k] == i
                            || (used[owner[k]] && areas[i] > areas[owner[k]] * 0.04)
                        {
                            continue;
                        }
                        if self.normals[t].dot(self.normals[k]) > 0.08 {
                            joins.push(owner[k]);
                        }
                    }
                }
                joins.sort_unstable();
                joins.dedup();
                joins.sort_unstable_by(|&a, &b| {
                    let merit = |j: usize| sums[i].normalize().dot(sums[j].normalize());
                    merit(b).total_cmp(&merit(a)).then(a.cmp(&b))
                });
                for j in joins.into_iter().take(6) {
                    let n = sums[i] + sums[j];
                    if n.length() < 0.64 * (areas[i] + areas[j]) {
                        continue;
                    }
                    let ids: Vec<_> = regions[j].iter().chain(&regions[i]).copied().collect();
                    work += ids.len();
                    if self.cone(&ids, n).1
                        < if areas[i] < areas[j] * 0.04 {
                            0.34
                        } else {
                            0.50
                        }
                    {
                        continue;
                    }
                    for &t in &regions[i] {
                        owner[t] = j;
                    }
                    regions[i].clear();
                    regions[j] = ids;
                    areas[j] += areas[i];
                    let added = sums[i];
                    sums[j] += added;
                    used[i] = true;
                    used[j] = true;
                    changed = true;
                    break;
                }
            }
            if !changed {
                break;
            }
        }
        regions.retain(|ids| !ids.is_empty());
        regions
    }

    // Split a folded chart along a dual-graph bisector. Two simultaneous
    // flood fills from distant seeds keep both halves connected, instead of
    // exploding irregular boundaries into many one-triangle islands.
    fn cut(&self, region: &[usize], out: &mut Vec<Vec<usize>>) {
        let flood = |seeds: &[usize]| {
            let mut todo: HashSet<_> = region.iter().copied().collect();
            let mut q = VecDeque::new();
            let mut sides = vec![vec![]; seeds.len()];
            for (side, &i) in seeds.iter().enumerate() {
                todo.remove(&i);
                q.push_back((side, i));
            }
            while let Some((side, i)) = q.pop_front() {
                sides[side].push(i);
                for j in self.neighbors[i] {
                    if todo.remove(&j) {
                        q.push_back((side, j));
                    }
                }
            }
            sides
        };
        let i = *flood(&[region[0]])[0].last().unwrap();
        let j = *flood(&[i])[0].last().unwrap();
        out.extend(flood(&[i, j]));
    }
}

struct Chart {
    ids: Vec<usize>,
    map: HashMap<u32, DVec2>,
    size: DVec2,
}
impl Chart {
    fn new(g: &Surface, ids: Vec<usize>, wide: bool) -> Self {
        let mut n = DVec3::ZERO;
        let mut world_area = 0.;
        for &i in &ids {
            n += g.normals[i] * g.areas[i];
            world_area += g.areas[i];
        }
        let n = g.cone(&ids, n).0;
        let p = |id| point(g.mesh, id).as_dvec3();
        let [a, b, c] = g.tris[ids[0]].map(p);
        let u = if ids.len() == 1 {
            [b - a, c - b, a - c]
                .into_iter()
                .max_by(|a, b| a.length_squared().total_cmp(&b.length_squared()))
                .unwrap()
                .normalize()
        } else {
            let mut ax = DVec3::ZERO;
            ax[n.abs().min_position()] = 1.;
            ax.cross(n).normalize()
        };
        let v = n.cross(u);
        let mut vertices = HashMap::new();
        let mut coords = vec![];
        let mut faces = Vec::with_capacity(ids.len());
        for &t in &ids {
            let f = g.tris[t].map(|id| {
                let key = g.welded[id as usize];
                *vertices.entry(key).or_insert_with(|| {
                    let q = p(key) - a;
                    coords.push(DVec2::new(q.dot(u), q.dot(v)));
                    coords.len() - 1
                })
            });
            faces.push((f, 2. * g.areas[t]));
        }
        let scale = |coords: &mut [DVec2]| {
            let flat = faces
                .iter()
                .map(|(f, _)| area(f.map(|i| coords[i])))
                .sum::<f64>();
            let correction = (2. * world_area / flat).sqrt();
            for p in coords {
                *p *= correction;
            }
        };
        scale(&mut coords);
        Self::equalize(&mut coords, &faces);
        scale(&mut coords);
        let mut best = f64::INFINITY;
        let mut frame = (DVec2::X, DVec2::Y, DVec2::ZERO, DVec2::ZERO);
        let steps = if ids.len() == 1 { 1 } else { 16 };
        for k in 0..steps {
            let (s, c) = (std::f64::consts::FRAC_PI_2 * k as f64 / steps as f64).sin_cos();
            let du = DVec2::new(c, s);
            let dv = du.perp();
            let mut lo = DVec2::INFINITY;
            let mut hi = DVec2::NEG_INFINITY;
            for &q in &coords {
                let uv = DVec2::new(q.dot(du), q.dot(dv));
                lo = lo.min(uv);
                hi = hi.max(uv);
            }
            let dim = hi - lo;
            let cost = dim.x * dim.y;
            if cost < best * (1. - 1e-12) {
                best = cost;
                frame = if (dim.x >= dim.y) == wide {
                    (du, dv, lo, dim)
                } else {
                    (dv, -du, DVec2::new(lo.y, -hi.x), DVec2::new(dim.y, dim.x))
                }
            }
        }
        let (du, dv, lo, size) = frame;
        let map = vertices
            .into_iter()
            .map(|(key, i)| {
                let p = coords[i];
                (key, DVec2::new(p.dot(du), p.dot(dv)) - lo)
            })
            .collect();
        Self { ids, map, size }
    }
    // A one-vertex update changes each incident signed area linearly.
    // Solve these tiny least-squares systems in Gauss-Seidel order while
    // bounding each step to preserve positive triangle orientation.
    fn equalize(coords: &mut [DVec2], faces: &[([usize; 3], f64)]) {
        if faces
            .iter()
            .all(|(f, a)| (area(f.map(|i| coords[i])) / a - 1.).abs() < 0.001)
        {
            return;
        }
        let mut incident = vec![vec![]; coords.len()];
        for &([a, b, c], goal) in faces {
            for (i, j, k) in [(a, b, c), (b, c, a), (c, a, b)] {
                incident[i].push((j, k, goal));
            }
        }
        for it in 0..16 {
            for k in 0..coords.len() {
                let i = if it % 2 == 0 { k } else { coords.len() - 1 - k };
                let center = coords[i];
                let (mut xx, mut xy, mut yy) = (0., 0., 0.);
                let mut rhs = DVec2::ZERO;
                for &(j, k, goal) in &incident[i] {
                    let grad = (coords[k] - coords[j]).perp() / goal;
                    let err = 1. - grad.dot(center - coords[j]);
                    xx += grad.x * grad.x;
                    xy += grad.x * grad.y;
                    yy += grad.y * grad.y;
                    rhs += err * grad;
                }
                let reg = (xx + yy) * 0.06;
                xx += reg;
                yy += reg;
                let dp = DVec2::new(rhs.x * yy - rhs.y * xy, rhs.y * xx - rhs.x * xy)
                    / (xx * yy - xy * xy);
                let mut alpha = 0.95f64;
                for &(j, k, goal) in &incident[i] {
                    let grad = (coords[k] - coords[j]).perp() / goal;
                    let da = grad.dot(dp);
                    if da < 0. {
                        alpha = alpha.min(((grad.dot(center - coords[j]) - 0.60) / (-da)).max(0.));
                    }
                }
                coords[i] += alpha * dp;
            }
        }
    }
}

// First-fit decreasing shelf packer. A max-width segment tree chooses the
// earliest shelf in O(log shelves) even on densely segmented assemblies.
fn pack(charts: &[Chart], p: &UvUnwrapParams, density: f64) -> Option<Vec<DVec2>> {
    let width = p.width;
    let height = p.height;
    let n = charts.len().next_power_of_two();
    let mut avail = vec![0u32; 2 * n];
    let mut shelves = Vec::new();
    let mut used = 0;
    let mut bases = Vec::with_capacity(charts.len());
    for c in charts {
        let dim = c.size * density;
        let pixels = dim.ceil().max(DVec2::ONE);
        if pixels.x > width as f64 || pixels.y > height as f64 {
            return None;
        }
        let w = pixels.x as u32 + p.padding * 2;
        let h = pixels.y as u32 + p.padding * 2;
        if w > width || h > height {
            return None;
        }
        let mut i = 1;
        if avail[i] < w {
            if used + h > height {
                return None;
            }
            i = n + shelves.len();
            avail[i] = width;
            shelves.push(used);
            used += h;
        } else {
            while i < n {
                i *= 2;
                if avail[i] < w {
                    i += 1;
                }
            }
        }
        let base = DVec2::new((width - avail[i]) as f64, shelves[i - n] as f64);
        bases.push(base + DVec2::splat(p.padding as f64) + (pixels - dim) * 0.5);
        avail[i] -= w;
        while i > 1 {
            i /= 2;
            avail[i] = avail[2 * i].max(avail[2 * i + 1]);
        }
    }
    Some(bases)
}

fn layout(charts: &[Chart], p: &UvUnwrapParams) -> Result<(f64, Vec<DVec2>)> {
    if let Some(r) = p.texels_per_unit {
        let d = f64::from(r);
        let bases=pack(charts,p,d).ok_or_else(||ForgeError(format!(
            "UV density {r} px/unit does not fit {}x{} with {} px padding; lower density or enlarge atlas",
            p.width, p.height,p.padding)))?;
        return Ok((d, bases));
    }
    let mut bases = pack(charts, p, 0.).ok_or_else(|| {
        ForgeError(format!(
            "{} UV islands cannot fit {}x{} with {} px padding",
            charts.len(),
            p.width,
            p.height,
            p.padding
        ))
    })?;
    let mut lo = 0.;
    let area = charts.iter().map(|c| c.size.x * c.size.y).sum::<f64>();
    let mut hi = ((p.width * p.height) as f64 / area).sqrt();
    for chart in charts {
        hi = hi
            .min((p.width - 2 * p.padding) as f64 / chart.size.x)
            .min((p.height - 2 * p.padding) as f64 / chart.size.y);
    }
    for _ in 0..30 {
        let mid = (lo + hi) * 0.5;
        if let Some(b) = pack(charts, p, mid) {
            lo = mid;
            bases = b;
        } else {
            hi = mid;
        }
    }
    check(finite(lo as f32), "UV density cannot be represented")?;
    Ok((lo, bases))
}

struct Tri2 {
    p: [DVec2; 3],
    lo: DVec2,
    hi: DVec2,
}
impl Tri2 {
    fn new(p: [DVec2; 3]) -> Self {
        let [a, b, c] = p;
        Self {
            p,
            lo: a.min(b).min(c),
            hi: a.max(b).max(c),
        }
    }
    // All triangles CCW. Strict interior intersection requires that every
    // oriented edge of both triangles has a point on its interior side.
    // Touching corners and shared edges are therefore legal.
    fn overlaps(&self, b: &Self) -> bool {
        if self.hi.cmple(b.lo).any() || b.hi.cmple(self.lo).any() {
            return false;
        }
        [(self, b), (b, self)].into_iter().all(|(lhs, rhs)| {
            (0..3).all(|i| {
                rhs.p
                    .iter()
                    .any(|&p| orient(lhs.p[i], lhs.p[(i + 1) % 3], p) > 0.)
            })
        })
    }
}

// Visit only ambiguous bounding boxes; median split on longest centroid
// extent limits work on thin, vertical strips and atlas-wide surfaces.
fn conflicts(tris: &[Tri2], report: &mut impl FnMut(usize, usize)) -> Result<()> {
    fn visit(
        tris: &[Tri2],
        ids: &mut [usize],
        budget: &mut usize,
        report: &mut impl FnMut(usize, usize),
    ) -> Result<()> {
        if ids.len() <= 8 {
            for (k, &i) in ids.iter().enumerate() {
                for &j in &ids[..k] {
                    if tris[i].overlaps(&tris[j]) {
                        report(i, j);
                    }
                }
            }
            return Ok(());
        }
        let center = |i: usize| (tris[i].lo + tris[i].hi) * 0.5;
        let mut lo = DVec2::INFINITY;
        let mut hi = DVec2::NEG_INFINITY;
        for &i in ids.iter() {
            lo = lo.min(center(i));
            hi = hi.max(center(i));
        }
        let axis = (hi - lo).max_position();
        let half = ids.len() / 2;
        ids.select_nth_unstable_by(half, |&a, &b| {
            center(a)[axis].total_cmp(&center(b)[axis]).then(a.cmp(&b))
        });
        let split = center(ids[half])[axis];
        let (a, b) = ids.split_at_mut(half);
        let left: Vec<_> = a
            .iter()
            .copied()
            .filter(|&i| tris[i].hi[axis] > split)
            .collect();
        let mid: Vec<_> = b
            .iter()
            .copied()
            .filter(|&j| tris[j].lo[axis] < split)
            .collect();
        // Sort endpoints on the split axis; pre-filter on the other axis.
        // Pairs with just one straddler may also meet away from the plane.
        let other = 1 - axis;
        let mut a_sorted = a.to_vec();
        let mut b_sorted = b.to_vec();
        a_sorted.sort_unstable_by(|&i, &j| tris[i].hi[axis].total_cmp(&tris[j].hi[axis]));
        b_sorted.sort_unstable_by(|&i, &j| tris[i].lo[axis].total_cmp(&tris[j].lo[axis]));
        let mut compare = |i: usize, j: usize| -> Result<()> {
            *budget = budget
                .checked_sub(1)
                .ok_or_else(|| ForgeError("UV overlap check complexity exceeded".into()))?;
            if tris[i].hi[other] > tris[j].lo[other]
                && tris[j].hi[other] > tris[i].lo[other]
                && tris[i].overlaps(&tris[j])
            {
                report(i, j);
            }
            Ok(())
        };
        for i in left {
            for &j in &b_sorted {
                if tris[j].lo[axis] >= tris[i].hi[axis] {
                    break;
                }
                compare(i, j)?;
            }
        }
        for j in mid {
            for &i in a_sorted.iter().rev() {
                if tris[i].hi[axis] <= tris[j].lo[axis] {
                    break;
                }
                if tris[i].hi[axis] <= split {
                    compare(i, j)?;
                }
            }
        }
        visit(tris, a, budget, report)?;
        visit(tris, b, budget, report)
    }
    let mut ids: Vec<_> = (0..tris.len()).collect();
    let mut budget = 64_000_000usize;
    visit(tris, &mut ids, &mut budget, report)
}

fn inspect(atlas: &UvAtlas, failing: &mut [bool]) -> Result<UvAtlasMetrics> {
    let m = &atlas.mesh;
    validate_size(atlas.width, atlas.height, atlas.padding)?;
    topology::check_mesh(m)?;
    check(
        !m.uvs.is_empty()
            && m.faces.iter().all(|t| t.len() == 3)
            && m.positions.len() == atlas.source_vertices.len(),
        "invalid atlas vertices or triangles",
    )?;
    let size = DVec2::new(atlas.width as f64, atlas.height as f64);
    let pad = atlas.padding as f64;
    let mut owners = vec![NONE; m.faces.len()];
    for (chart, island) in atlas.islands.iter().enumerate() {
        check(!island.triangles.is_empty(), "empty UV island")?;
        for &i in &island.triangles {
            let id = i as usize;
            check(
                id < owners.len() && owners[id] == NONE,
                "invalid or duplicate UV triangle assignment",
            )?;
            owners[id] = chart;
        }
    }
    check(!owners.contains(&NONE), "UV island assignment incomplete")?;
    let mut min_density = f64::INFINITY;
    let mut max_density = 0f64;
    let mut world = 0.;
    let mut uv = 0.;
    let mut tris = Vec::with_capacity(m.faces.len());
    for (i, t) in m.triangles().enumerate() {
        let p = t.map(|v| m.uvs[v as usize].as_dvec2());
        check(
            p.iter().all(|v| {
                let px = *v * size;
                v.min_element() >= 0.
                    && v.max_element() <= 1.
                    && px.min_element() >= pad - 0.0005
                    && (size - px).min_element() >= pad - 0.0005
            }),
            "UV outside atlas padding",
        )?;
        let at = area(p);
        if at <= 0. {
            failing[owners[i]] = true;
        }
        let a = cross(t.map(|v| point(m, v).as_dvec3())).length();
        let d = (at.max(0.) * size.x * size.y / a).sqrt();
        min_density = min_density.min(d);
        max_density = max_density.max(d);
        world += a;
        uv += at;
        tris.push(Tri2::new(p));
    }
    conflicts(&tris, &mut |i, j| {
        failing[owners[i]] = true;
        failing[owners[j]] = true;
    })?;
    let used = atlas
        .source_vertices
        .iter()
        .copied()
        .collect::<HashSet<_>>()
        .len();
    Ok(UvAtlasMetrics {
        coverage: uv * 0.5,
        seam_vertices: atlas.source_vertices.len() - used,
        min_density,
        max_density,
        achieved_density: (uv * size.x * size.y / world).sqrt(),
    })
}

/// Re-measure triangle areas and run a strict separating-axis overlap
/// check across all charts, including hand-edited or deserialized UVs.
pub fn uv_atlas_metrics(atlas: &UvAtlas) -> Result<UvAtlasMetrics> {
    let mut failing = vec![false; atlas.islands.len()];
    let result = inspect(atlas, &mut failing)?;
    check(
        !failing.contains(&true),
        "UV atlas contains inverted, collapsed or overlapping triangles",
    )?;
    Ok(result)
}

fn emit(g: &Surface, charts: &[Chart], p: &UvUnwrapParams) -> Result<UvAtlas> {
    let (density, bases) = layout(charts, p)?;
    let size = DVec2::new(p.width as f64, p.height as f64);
    let mut out = UvAtlas {
        width: p.width,
        height: p.height,
        padding: p.padding,
        density: TexelDensity {
            requested: p.texels_per_unit.unwrap_or(density as f32),
            achieved: 0.,
        },
        ..Default::default()
    };
    out.mesh.faces = vec![vec![]; g.tris.len()];
    let mut remap = HashMap::new();
    for (chart, base) in charts.iter().zip(bases) {
        remap.clear();
        let mut triangles: Vec<u32> = chart.ids.iter().map(|&id| id as u32).collect();
        triangles.sort_unstable();
        for &t in &triangles {
            let face = g.tris[t as usize].map(|id| {
                *remap.entry(id).or_insert_with(|| {
                    let pos = point(g.mesh, id);
                    let uv = (base + chart.map[&g.welded[id as usize]] * density) / size;
                    out.source_vertices.push(id);
                    out.mesh.uvs.push(uv.as_vec2());
                    if let Some(&n) = g.mesh.normals.get(id as usize) {
                        out.mesh.normals.push(n);
                    }
                    vertex(&mut out.mesh, pos)
                })
            });
            check(
                out.mesh.positions.len() <= LIMIT,
                "UV seam vertex budget exceeded",
            )?;
            out.mesh.faces[t as usize] = face.to_vec();
        }
        out.islands.push(UvIsland { triangles });
    }
    Ok(out)
}

/// Triangulates in the input fan order, splits render
/// vertices at chart seams, and preserves existing normals. Dimensions and
/// padding are in pixels per chart side; the guaranteed space between chart
/// rectangles is twice the padding. Some(d) is strict: fail if it cannot fit.
/// None searches for a high-utilization scale. Coverage and area-weighted
/// density are always measured from the actual output UVs.
pub fn uv_unwrap(mesh: &Mesh, p: &UvUnwrapParams) -> Result<UvAtlas> {
    validate_size(p.width, p.height, p.padding)?;
    check(
        p.texels_per_unit.is_none_or(finite),
        "invalid UV texel density",
    )?;
    let g = Surface::new(mesh)?;
    let create = |ids| Chart::new(&g, ids, p.width >= p.height);
    let mut charts: Vec<_> = g.regions().into_iter().map(create).collect();
    for _ in 0..24 {
        charts.sort_unstable_by(|a, b| {
            b.size
                .y
                .total_cmp(&a.size.y)
                .then(b.size.x.total_cmp(&a.size.x))
                .then(a.ids[0].cmp(&b.ids[0]))
        });
        let mut out = emit(&g, &charts, p)?;
        let mut failed = vec![false; charts.len()];
        let stats = inspect(&out, &mut failed)?;
        if !failed.contains(&true) {
            out.density.achieved = stats.achieved_density as f32;
            check(
                finite(out.density.achieved)
                    && (out.density.achieved / out.density.requested - 1.).abs() < 0.001,
                "requested UV density is below floating point precision",
            )?;
            return Ok(out);
        }
        let mut regions = Vec::new();
        let mut kept = Vec::new();
        for (chart, invalid) in charts.into_iter().zip(failed) {
            if invalid {
                check(
                    chart.ids.len() > 1,
                    "UV triangle cannot be represented at this scale",
                )?;
                g.cut(&chart.ids, &mut regions);
            } else {
                kept.push(chart);
            }
        }
        kept.extend(regions.into_iter().map(create));
        charts = kept;
    }
    Err(ForgeError("UV chart subdivision limit reached".into()))
}
