//! The CPU prepares interpolation coordinates and acceleration structures,
//! not procedural pixels. Position welding closes UV seams for the curvature
//! stencil and the manifold test. It never edits the input mesh.
use forge_core::{BakeConfig, BakeMap, ForgeError, Result, UvAtlas, Vec2, Vec3};
use std::collections::HashMap;

type V = [f32; 4];
type Tri = [V; 11];
type BvhNode = [V; 3];
const MAX_TRIS: usize = 220_000;
const MAX_SITES: usize = 1_200_000;

pub(super) struct Data {
    pub coverage: Vec<[u32; 2]>,
    pub triangles: Vec<Tri>,
    pub queries: Vec<[V; 3]>,
    pub rings: Vec<[V; 2]>,
    pub bvh: Vec<BvhNode>,
    pub scale: f32,
}

/// +1 / -1 for a closed shell (positive / reversed winding), 0 for open
/// sheets. Reverse edge counts balance even at coplanar mating interfaces.
/// The signed volumes use f64 so very thin closed features retain their sign.
fn shell_sense(faces: &[[usize; 3]], positions: &[Vec3], weld: &[usize]) -> Vec<f32> {
    fn find(parent: &mut [usize], mut v: usize) -> usize {
        while parent[v] != v {
            parent[v] = parent[parent[v]];
            v = parent[v];
        }
        v
    }
    let mut parent: Vec<_> = (0..positions.len()).collect();
    let mut balance = HashMap::<(usize, usize), i32>::with_capacity(faces.len() * 2);
    for f in faces {
        let v = f.map(|k| weld[k]);
        for j in 0..3 {
            let (a, b) = (v[j], v[(j + 1) % 3]);
            *balance.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
            let a = find(&mut parent, a);
            let b = find(&mut parent, b);
            parent[a.max(b)] = a.min(b);
        }
    }
    let mut volume = vec![0_f64; parent.len()];
    for f in faces {
        let [a, b, c] = f.map(|k| positions[k].as_dvec3());
        volume[find(&mut parent, weld[f[0]])] += a.dot(b.cross(c));
    }
    for ((a, b), net) in balance {
        if net != 0 || a == b {
            volume[find(&mut parent, a)] = 0.;
        }
    }
    faces
        .iter()
        .map(|f| {
            let v = volume[find(&mut parent, weld[f[0]])];
            if v.abs() <= 1e-18 {
                0.
            } else {
                v.signum() as f32
            }
        })
        .collect()
}

fn hierarchy(faces: &mut [([Vec3; 3], usize)], senses: &[f32], out: &mut Vec<BvhNode>) {
    let start = out.len();
    if faces.len() == 1 {
        let ([p, b, c], id) = faces[0];
        out.push([
            p.extend(-((id + 1) as f32)).to_array(),
            (b - p).extend(senses[id]).to_array(),
            (c - p).extend(0.).to_array(),
        ]);
        return;
    }
    let mut low = Vec3::splat(f32::INFINITY);
    let mut high = -low;
    for &point in faces.iter().flat_map(|f| &f.0) {
        low = low.min(point);
        high = high.max(point);
    }
    let extent = high - low;
    let axis = if extent.x >= extent.y.max(extent.z) {
        0
    } else if extent.y > extent.z {
        1
    } else {
        2
    };
    let mid = faces.len() / 2;
    let center = |f: &[Vec3; 3]| f[0][axis] + f[1][axis] + f[2][axis];
    faces.select_nth_unstable_by(mid, |a, b| center(&a.0).total_cmp(&center(&b.0)));
    out.push([[0.; 4]; 3]);
    let (left, right) = faces.split_at_mut(mid);
    hierarchy(left, senses, out);
    hierarchy(right, senses, out);
    // Preorder with escape link: a miss skips the entire subtree, avoiding
    // a dynamically sized stack on the GPU.
    out[start] = [
        (low - Vec3::splat(1e-6))
            .extend(out.len() as f32)
            .to_array(),
        (high + Vec3::splat(1e-6)).extend(0.).to_array(),
        [0.; 4],
    ];
}

fn fill_margin(coverage: &mut [[u32; 2]], r: usize, margin: usize) {
    if margin == 0 {
        return;
    }
    let mut queue = Vec::new();
    for i in 0..coverage.len() {
        if coverage[i][0] != 0
            && ((i % r != 0 && coverage[i - 1][0] == 0)
                || (i % r + 1 < r && coverage[i + 1][0] == 0)
                || (i >= r && coverage[i - r][0] == 0)
                || (i + r < coverage.len() && coverage[i + r][0] == 0))
        {
            queue.push(i);
        }
    }
    let mut next = Vec::new();
    for _ in 0..margin {
        if queue.is_empty() {
            break;
        }
        for i in queue.drain(..) {
            let x = i % r;
            let y = i / r;
            for j in y.saturating_sub(1)..=(y + 1).min(r - 1) {
                for k in x.saturating_sub(1)..=(x + 1).min(r - 1) {
                    let q = j * r + k;
                    if coverage[q][0] == 0 {
                        coverage[q] = coverage[i];
                        next.push(q);
                    }
                }
            }
        }
        std::mem::swap(&mut queue, &mut next);
    }
}
fn uv_coverage(atlas: &UvAtlas, faces: &[[usize; 3]], r: usize) -> Result<Vec<[u32; 2]>> {
    let mut coverage = vec![[0u32; 2]; r * r];
    let mut work = 0usize;
    let pack = |f: f32| (f.clamp(0., 1.) * 65535.).round() as u32;
    for (id, f) in faces.iter().enumerate() {
        let tri = f.map(|i| (atlas.mesh.uvs[i] * r as f32).extend(0.));
        let [a, b, c] = tri;
        let size = (a.max(b).max(c).ceil() - a.min(b).min(c).floor()).as_uvec3();
        work += size.x as usize * size.y as usize;
        if work > 400_000_000 {
            return Err(ForgeError("UV raster budget exceeded".into()));
        }
        let mut overlap = false;
        crate::raster::triangle(tri, r, r, |i, bary, _| {
            if coverage[i][0] != 0 {
                let prev = coverage[i][1];
                let (x, y) = (prev & 65535, prev >> 16);
                if bary.min_element() > 0.0001 && x > 6 && y > 6 && x + y < 65529 {
                    overlap = true;
                }
            }
            coverage[i] = [id as u32 + 1, pack(bary.y) | (pack(bary.z) << 16)];
        });
        if overlap {
            return Err(ForgeError(format!(
                "overlapping interior atlas texels at triangle {id}"
            )));
        }
    }
    // A sliver between pixel centers can be perfectly valid geometry. Seed
    // its centroid, then walk every edge at subpixel intervals *after* the
    // exact raster pass. Never replace a real center or hide an overlap.
    // Dilation now reaches both bilinear taps even along very thin islands.
    let mut seed = |id: usize, p: Vec2, bary: Vec3| {
        let q = p.as_uvec2();
        let i = (q.y as usize).min(r - 1) * r + (q.x as usize).min(r - 1);
        if coverage[i][0] == 0 {
            coverage[i] = [id as u32 + 1, pack(bary.y) | (pack(bary.z) << 16)];
        }
    };
    for (id, f) in faces.iter().enumerate() {
        let [a, b, c] = f.map(|i| atlas.mesh.uvs[i] * r as f32);
        seed(id, (a + b + c) / 3., Vec3::splat(1. / 3.));
    }
    let basis = [Vec3::X, Vec3::Y, Vec3::Z];
    for (id, f) in faces.iter().enumerate() {
        let tri = f.map(|i| atlas.mesh.uvs[i] * r as f32);
        for j in 0..3 {
            let k = (j + 1) % 3;
            let n = ((tri[j] - tri[k]).abs().max_element() * 2.).ceil().max(1.) as usize;
            work += n;
            if work > 450_000_000 {
                return Err(ForgeError("UV edge raster budget exceeded".into()));
            }
            for l in 0..=n {
                let t = l as f32 / n as f32;
                seed(id, tri[j].lerp(tri[k], t), basis[j].lerp(basis[k], t));
            }
        }
    }
    let margin =
        (atlas.padding as f32 * r as f32 / atlas.width.max(atlas.height) as f32).round() as usize;
    fill_margin(&mut coverage, r, margin.min(r));
    Ok(coverage)
}

fn subdivisions(tri: &[Vec3; 3], density: f32) -> usize {
    let [a, b, c] = *tri;
    let span = a.distance(b).max(b.distance(c)).max(c.distance(a));
    ((span * density).ceil() as usize).clamp(1, 128)
}

pub(super) fn prepare(atlas: &UvAtlas, c: &BakeConfig) -> Result<Data> {
    let mesh = &atlas.mesh;
    let count = mesh.positions.len();
    let r = c.resolution as usize;
    if atlas.width == 0
        || atlas.height == 0
        || atlas.padding > atlas.width.min(atlas.height) / 2
        || mesh.faces.is_empty()
        || mesh.faces.len() > MAX_TRIS
        || count > MAX_TRIS * 3
        || mesh.uvs.len() != count
        || (!mesh.normals.is_empty() && mesh.normals.len() != count)
        || mesh.positions.iter().any(|v| !v.is_finite())
        || mesh
            .uvs
            .iter()
            .any(|v| !v.is_finite() || v.min_element() < 0. || v.max_element() > 1.)
        || mesh.normals.iter().any(|v| {
            !v.is_finite() || v.length_squared() < 1e-12 || !v.length_squared().is_finite()
        })
        || mesh
            .faces
            .iter()
            .any(|f| f.len() != 3 || f.iter().any(|&i| i as usize >= count))
    {
        return Err(ForgeError(
            "expected a finite, indexed, triangulated UV atlas (up to 220000 triangles)".into(),
        ));
    }
    let bounds = mesh
        .bounds()
        .ok_or_else(|| ForgeError("missing mesh bounds".into()))?;
    let scale = bounds.size().max_element();
    if !scale.is_finite() || scale <= 1e-12 || !bounds.center().is_finite() {
        return Err(ForgeError("degenerate mesh extent".into()));
    }
    let pos: Vec<_> = mesh
        .positions
        .iter()
        .map(|&p| (p - bounds.center()) / scale)
        .collect();
    let faces: Vec<_> = mesh.triangles().map(|f| f.map(|i| i as usize)).collect();
    let mut weld = HashMap::new();
    let ids: Vec<usize> = pos
        .iter()
        .map(|p| {
            let next = weld.len();
            *weld.entry((*p * 1e6).round().as_ivec3()).or_insert(next)
        })
        .collect();
    let mut incident = vec![Vec::new(); weld.len()];
    let mut surfaces = Vec::with_capacity(faces.len());
    for (id, &f) in faces.iter().enumerate() {
        let tri = f.map(|i| pos[i]);
        let [a, b, c] = tri;
        let [u, v, w] = f.map(|i| mesh.uvs[i]);
        if (b - a).cross(c - a).length_squared() <= 1e-24 || (v - u).perp_dot(w - u).abs() < 1e-16 {
            return Err(ForgeError(format!(
                "degenerate position or UV triangle {id}"
            )));
        }
        surfaces.push(tri);
        for i in 0..3 {
            let left = (tri[(i + 1) % 3] - tri[i]).normalize();
            let right = (tri[(i + 2) % 3] - tri[i]).normalize();
            incident[ids[f[i]]].push([left.extend(0.).to_array(), right.extend(0.).to_array()]);
        }
    }
    let mut rings = Vec::with_capacity(faces.len() * 3);
    let mut ranges = Vec::with_capacity(incident.len());
    for entries in incident {
        if entries.len() > 4096 {
            return Err(ForgeError("oversized curvature stencil".into()));
        }
        ranges.push([rings.len() as f32, entries.len() as f32]);
        rings.extend(entries);
    }
    // Large faces require interior sites, not only their vertices. Refine
    // adaptively in geometry space; cap the total site count, not ray length.
    let mut density = if c.maps.contains(&BakeMap::Ao) {
        (r as f32 / 24.).clamp(16., 112.)
    } else {
        0.
    };
    while surfaces
        .iter()
        .map(|f| {
            let n = subdivisions(f, density);
            (n + 1) * (n + 2) / 2
        })
        .sum::<usize>()
        > MAX_SITES
    {
        density *= 0.75;
    }
    let senses = shell_sense(&faces, &pos, &ids);
    let mut charts: Vec<_> = (0..faces.len()).collect();
    if atlas.islands.len() > faces.len() {
        return Err(ForgeError("too many UV islands".into()));
    }
    let mut assignments = 0usize;
    for (chart, island) in atlas.islands.iter().enumerate() {
        for &index in &island.triangles {
            let i = index as usize;
            assignments += 1;
            if i >= faces.len() || charts[i] >= faces.len() || assignments > faces.len() {
                return Err(ForgeError(
                    "invalid or duplicate island triangle index".into(),
                ));
            }
            charts[i] = faces.len() + chart;
        }
    }
    let mut queries = Vec::new();
    let mut triangles = Vec::with_capacity(faces.len());
    for (id, (&f, tri)) in faces.iter().zip(&surfaces).enumerate() {
        let [p, a, b] = *tri;
        let e = a - p;
        let g = b - p;
        let face = e.cross(g).normalize();
        let [u, v, w] = f.map(|i| mesh.uvs[i]);
        let Vec2 { x: du, y: dv } = v - u;
        let Vec2 { x: eu, y: ev } = w - u;
        let det = du * ev - dv * eu;
        let outward = if senses[id] < 0. { -face } else { face };
        // A fraction of one geometric texel, bounded by ray reach and
        // normalized scene size. Always offset along the true face rather
        // than a shading normal that can point inside at a hard edge.
        let pitch = (e.cross(g).length() / det.abs()).sqrt() / r as f32;
        let bias = (pitch * 0.26)
            .clamp(2e-6, 5e-4)
            .min(c.ao_distance / scale * 0.01)
            .max(1e-7);
        let ray = (outward * bias).extend(-((id + 1) as f32)).to_array();
        let t = (e * ev - g * dv) / det;
        let b = (g * du - e * eu) / det;
        let ns = f.map(|i| mesh.normals.get(i).copied().unwrap_or(face).normalize());
        let mut packet = [[0.; 4]; 11];
        let n = subdivisions(tri, density);
        for k in 0..3 {
            let normal = ns[k];
            let tangent = (t - normal * t.dot(normal))
                .try_normalize()
                .ok_or_else(|| {
                    ForgeError("a surface normal is parallel to its UV tangent".into())
                })?;
            let sign = if normal.cross(tangent).dot(b) < 0. {
                -1.
            } else {
                1.
            };
            packet[k] = tri[k].extend(0.).to_array();
            packet[k + 3] = normal.extend(0.).to_array();
            packet[k + 6] = tangent.extend(sign).to_array();
        }
        packet[0][3] = queries.len() as f32;
        packet[1][3] = n as f32;
        packet[2][3] = charts[id] as f32;
        triangles.push(packet);
        for j in 0..=n {
            for i in 0..=n - j {
                let weights = Vec3::new((n - i - j) as f32, i as f32, j as f32) / n as f32;
                let interpolate =
                    |q: [Vec3; 3]| q[0] * weights.x + q[1] * weights.y + q[2] * weights.z;
                let p = interpolate(*tri);
                let normal = interpolate(ns).try_normalize().unwrap_or(face);
                let [start, len] = if i + j == 0 {
                    ranges[ids[f[0]]]
                } else if i == n {
                    ranges[ids[f[1]]]
                } else if j == n {
                    ranges[ids[f[2]]]
                } else {
                    [0., 0.]
                };
                queries.push([
                    p.extend(start).to_array(),
                    normal.extend(len).to_array(),
                    ray,
                ]);
            }
        }
    }
    let mut bvh = Vec::with_capacity(surfaces.len() * 2);
    let mut leaves: Vec<_> = surfaces.into_iter().zip(0..).collect();
    hierarchy(&mut leaves, &senses, &mut bvh);
    let coverage = uv_coverage(atlas, &faces, r)?;
    Ok(Data {
        coverage,
        triangles,
        queries,
        rings,
        bvh,
        scale,
    })
}
