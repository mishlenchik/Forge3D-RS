//! Closed-surface voxel reconstruction and CSG. Signs are nonzero winding
//! numbers from exact-axis scanlines; the narrow band uses triangle distances
//! rather than binary occupancy, so oblique walls are not turned into stairs.
//! A single globally conforming tetrahedralization avoids cube saddle cases.
use super::*;
use forge_core::{Aabb, VoxelRemeshParams};
use glam::{DVec2, DVec3};
use std::collections::HashMap;

const MAX_CELLS: usize = 32_000_000;
const MAX_RASTER_WORK: u64 = 200_000_000;
struct Grid {
    start: DVec3,
    step: f64,
    nx: usize,
    ny: usize,
    nz: usize,
}
impl Grid {
    fn new(bounds: Aabb, p: &VoxelRemeshParams) -> Result<Self> {
        check(
            finite(p.voxel_size) && p.max_cells > 0,
            "voxel_size and max_cells must be positive and finite",
        )?;
        let step = p.voxel_size as f64;
        let min = bounds.min.as_dvec3();
        let extent = bounds.max.as_dvec3() - min;
        // A one-cell exterior collar on both sides. A fixed, asymmetric
        // subcell offset reduces coincident grid/face and vertex ties.
        let phi = (1. + 5f64.sqrt()) * 0.5;
        let start = min - step * DVec3::new(3. - phi, std::f64::consts::SQRT_2, phi);
        let size = (extent / step).ceil() + DVec3::splat(4.);
        let cap = (p.max_cells as usize).min(MAX_CELLS);
        let count = size.x * size.y * size.z;
        if count > cap as f64 {
            return Err(ForgeError(format!(
                "voxel grid {:.0}x{:.0}x{:.0} including exterior collar needs {:.0} samples; cap is {cap}; increase voxel_size",
                size.x,size.y,size.z,count
            )));
        }
        Ok(Self {
            start,
            step,
            nx: size.x as usize,
            ny: size.y as usize,
            nz: size.z as usize,
        })
    }
    fn len(&self) -> usize {
        self.nx * self.ny * self.nz
    }
    fn coordinates(&self, id: usize) -> DVec3 {
        DVec3::new(
            (id % self.nx) as f64,
            (id / self.nx % self.ny) as f64,
            (id / (self.nx * self.ny)) as f64,
        )
    }
    fn corners(&self, id: usize) -> [usize; 8] {
        let x = id;
        let y = id + self.nx;
        let z = self.nx * self.ny;
        [x, x + 1, y, y + 1, x + z, x + z + 1, y + z, y + z + 1]
    }
}

// Accept multiple closed shells and seams. At a common edge of touching
// solids there may be more than two incident faces; oriented edge balance,
// rather than the stronger 2-manifold criterion, is the winding invariant.
fn validate(m: &Mesh) -> Result<Aabb> {
    topology::check_mesh(m)?;
    check(
        m.triangle_count() <= LIMIT,
        "voxel source triangle budget exceeded",
    )?;
    let mut lookup = HashMap::new();
    let ids = m
        .positions
        .iter()
        .map(|p| {
            let key = p.to_array().map(|x| if x == 0. { 0 } else { x.to_bits() });
            let next = lookup.len() as u32;
            *lookup.entry(key).or_insert(next)
        })
        .collect::<Vec<_>>();
    let mut balance = HashMap::new();
    for f in &m.faces {
        for (i, j) in edges(f) {
            let (a, b) = (ids[i as usize], ids[j as usize]);
            check(a != b, "voxel source contains a collapsed edge")?;
            *balance.entry(pair(a, b)).or_insert(0i32) += if a < b { 1 } else { -1 };
        }
    }
    check(
        balance.values().all(|&v| v == 0),
        "voxel source must be closed and consistently wound",
    )?;
    Aabb::from_points(m.faces.iter().flatten().map(|&i| point(m, i)))
        .ok_or_else(|| ForgeError("empty voxel input".into()))
}

// Use a canonical endpoint to make the opposite edge evaluations exact
// negatives even when a sample lies on a shared projected diagonal.
fn edge(a: DVec2, b: DVec2, p: DVec2) -> f64 {
    if a.y < b.y || a.y == b.y && a.x < b.x {
        (b - a).perp_dot(p - a)
    } else {
        -(a - b).perp_dot(p - b)
    }
}
fn inside(e: f64, a: DVec2, b: DVec2) -> bool {
    e > 0. || e == 0. && (a.y < b.y || a.y == b.y && a.x < b.x)
}

struct Field {
    inside: Vec<u8>,
    bvh: SculptBvh,
}
impl Field {
    fn build(m: &Mesh, g: &Grid) -> Result<Self> {
        let pos: Vec<_> = m
            .positions
            .iter()
            .map(|v| (v.as_dvec3() - g.start) / g.step)
            .collect();
        let mut delta = vec![0i32; g.len()];
        let mut work = 0u64;
        for f in m.triangles() {
            let [a, mut b, mut c] = f.map(|i| pos[i as usize]);
            let yz = |q: DVec3| DVec2::new(q.y, q.z);
            let area = edge(yz(a), yz(b), yz(c));
            if area == 0. {
                continue;
            }
            let sign = if area < 0. {
                std::mem::swap(&mut b, &mut c);
                -1
            } else {
                1
            };
            let (p, q, r) = (yz(a), yz(b), yz(c));
            let lo = p.min(q).min(r).ceil();
            let hi = p.max(q).max(r).floor();
            if lo.cmpgt(hi).any() {
                continue;
            }
            work += (hi.x - lo.x + 1.) as u64 * (hi.y - lo.y + 1.) as u64;
            check(
                work <= MAX_RASTER_WORK,
                "voxel scanline triangle budget exceeded; increase voxel_size",
            )?;
            for z in lo.y as usize..=hi.y as usize {
                for y in lo.x as usize..=hi.x as usize {
                    let uv = DVec2::new(y as f64, z as f64);
                    let u = edge(q, r, uv);
                    let v = edge(r, p, uv);
                    let w = edge(p, q, uv);
                    if !(inside(u, q, r) && inside(v, r, p) && inside(w, p, q)) {
                        continue;
                    }
                    let x = ((a.x * u + b.x * v + c.x * w) / (u + v + w)).ceil() as usize;
                    check(
                        x > 0 && x < g.nx && y < g.ny && z < g.nz,
                        "voxel scanline escaped lattice",
                    )?;
                    delta[(z * g.ny + y) * g.nx + x] += sign;
                }
            }
        }
        let mut occupancy = Vec::with_capacity(g.len());
        for row in delta.chunks_exact(g.nx) {
            let mut count = 0;
            for &d in row {
                count += d;
                occupancy.push(u8::from(count != 0));
            }
            check(count == 0, "unbalanced boundary on voxel scanline")?;
        }
        drop(delta);
        check(
            occupancy.contains(&1),
            "no solid voxel samples; refine voxel_size or check winding",
        )?;
        let scaled = Mesh {
            positions: pos.iter().map(|v| v.as_vec3()).collect(),
            faces: m.faces.clone(),
            ..Default::default()
        };
        Ok(Self {
            inside: occupancy,
            bvh: SculptBvh::new(&scaled)?,
        })
    }
    fn sample(&self, i: usize, at: Vec3) -> Result<f32> {
        let hit = self
            .bvh
            .closest(at)
            .ok_or_else(|| ForgeError("voxel distance query failed".into()))?;
        check(hit.distance.is_finite(), "non-finite voxel distance")?;
        // The furthest possible opposite-sign corner is sqrt(3) cells
        // away. Bound the narrow band and keep zero crossings off vertices.
        let d = hit.distance.clamp(1e-4, 2.);
        Ok(if self.inside[i] == 1 { -d } else { d })
    }
}

// The identical six tetrahedra in every cell induce matching diagonals
// on shared faces. Corner bits are (z,y,x), with 0--7 the body diagonal.
const TETS: [[usize; 4]; 6] = [
    [0, 1, 3, 7],
    [0, 3, 2, 7],
    [0, 2, 6, 7],
    [0, 6, 4, 7],
    [0, 4, 5, 7],
    [0, 5, 1, 7],
];
struct IsoSurface<'a> {
    g: &'a Grid,
    values: Vec<f32>,
    points: HashMap<(u32, u32), u32>,
    out: Mesh,
}
impl IsoSurface<'_> {
    fn crossing(&mut self, i: usize, j: usize) -> u32 {
        let key = pair(i as u32, j as u32);
        *self.points.entry(key).or_insert_with(|| {
            let di = f64::from(self.values[i]);
            let dj = f64::from(self.values[j]);
            // Guard against slivers caused by the zero set passing within
            // 1% of a corner. The perturbation is at most .018 voxel.
            let t = (di / (di - dj)).clamp(0.01, 0.99);
            let grid_p = self.g.coordinates(i).lerp(self.g.coordinates(j), t);
            vertex(
                &mut self.out,
                (self.g.start + self.g.step * grid_p).as_vec3(),
            )
        })
    }
    fn face(&mut self, mut f: [u32; 3], direction: DVec3) -> Result<()> {
        check(
            self.out.faces.len() < LIMIT && self.out.positions.len() <= LIMIT,
            "voxel output exceeds mesh budget; increase voxel_size",
        )?;
        let [a, b, c] = f.map(|id| point(&self.out, id).as_dvec3());
        let facing = (b - a).cross(c - a).dot(direction);
        check(
            facing.is_finite() && facing != 0.,
            "voxel edge collapsed in f32; recenter or rescale the mesh",
        )?;
        if facing < 0. {
            f.swap(1, 2);
        }
        self.out.faces.push(f.to_vec());
        Ok(())
    }
    fn tetra(&mut self, tet: [usize; 4]) -> Result<()> {
        let mut neg = [0; 4];
        let mut pos = [0; 4];
        let (mut n, mut p) = (0, 0);
        for i in tet {
            if self.values[i] < 0. {
                neg[n] = i;
                n += 1;
            } else {
                pos[p] = i;
                p += 1;
            }
        }
        if n == 0 || p == 0 {
            return Ok(());
        }
        let dir = self.g.coordinates(pos[0]) - self.g.coordinates(neg[0]);
        if n == 2 {
            let [a, b, c, d] = [
                self.crossing(neg[0], pos[0]),
                self.crossing(neg[1], pos[0]),
                self.crossing(neg[1], pos[1]),
                self.crossing(neg[0], pos[1]),
            ];
            let length = |i, j| {
                point(&self.out, i)
                    .as_dvec3()
                    .distance_squared(point(&self.out, j).as_dvec3())
            };
            if length(a, c) <= length(b, d) {
                self.face([a, b, c], dir)?;
                self.face([a, c, d], dir)?;
            } else {
                self.face([a, b, d], dir)?;
                self.face([b, c, d], dir)?;
            }
        } else {
            let (one, many) = if n == 1 { (neg[0], pos) } else { (pos[0], neg) };
            let f = [many[0], many[1], many[2]].map(|j| self.crossing(one, j));
            self.face(f, dir)?;
        }
        Ok(())
    }
}

fn extract(g: &Grid, a: &Field, b: Option<(&Field, BooleanOp)>) -> Result<Mesh> {
    let mut iso = IsoSurface {
        g,
        values: vec![f32::NAN; g.len()],
        points: HashMap::new(),
        out: Mesh::default(),
    };
    let occupied = |i: usize| {
        let u = a.inside[i] != 0;
        match b {
            None => u,
            Some((other, BooleanOp::Union)) => u || other.inside[i] != 0,
            Some((other, BooleanOp::Intersection)) => u && other.inside[i] != 0,
            Some((other, BooleanOp::Difference)) => u && other.inside[i] == 0,
        }
    };
    for z in 0..g.nz - 1 {
        for y in 0..g.ny - 1 {
            let start = (z * g.ny + y) * g.nx;
            for x in 0..g.nx - 1 {
                let ids = g.corners(start + x);
                let first = occupied(ids[0]);
                if ids[1..].iter().all(|&i| occupied(i) == first) {
                    continue;
                }
                for i in ids {
                    if !iso.values[i].is_nan() {
                        continue;
                    }
                    let p = g.coordinates(i).as_vec3();
                    let d = a.sample(i, p)?;
                    iso.values[i] = match b {
                        None => d,
                        Some((other, BooleanOp::Union)) => d.min(other.sample(i, p)?),
                        Some((other, BooleanOp::Intersection)) => d.max(other.sample(i, p)?),
                        Some((other, BooleanOp::Difference)) => d.max(-other.sample(i, p)?),
                    };
                }
                for t in TETS {
                    iso.tetra(t.map(|k| ids[k]))?;
                }
            }
        }
    }
    let mesh = iso.out;
    drop(iso.values);
    drop(iso.points);
    if mesh.faces.is_empty() {
        return Ok(mesh);
    }
    check(
        is_watertight(&mesh) && signed_volume(&mesh) > 0.,
        "voxel output is not a closed positive volume",
    )?;
    auto_smooth(&mesh, 50.)
}

/// Rebuild closed, consistently wound surfaces in the current coordinate
/// space. Overlapping outward shells coalesce; inverted inner shells remain
/// cavities. Detail smaller than a few cells is not guaranteed to survive.
/// New topology gets new normals. UVs need a new atlas after remeshing.
pub fn voxel_remesh(mesh: &Mesh, params: &VoxelRemeshParams) -> Result<Mesh> {
    let bounds = validate(mesh)?;
    let grid = Grid::new(bounds, params)?;
    let a = Field::build(mesh, &grid)?;
    extract(&grid, &a, None)
}

/// Grid CSG for complex, overlapping closed surfaces. Both operands are
/// sampled on one shared lattice. Empty difference/intersection is legal.
/// max_cells limits the number of lattice samples including exterior collar.
pub fn voxel_boolean(
    a: &Mesh,
    b: &Mesh,
    op: BooleanOp,
    params: &VoxelRemeshParams,
) -> Result<Mesh> {
    let bounds = validate(a)?.union(validate(b)?);
    let grid = Grid::new(bounds, params)?;
    let a = Field::build(a, &grid)?;
    let b = Field::build(b, &grid)?;
    extract(&grid, &a, Some((&b, op)))
}
