//! Finish a through-bore in a voxel-cut ellipsoid seat on a flat plate.
//! Unlike a free Laplacian filter this retains the designed wall radius,
//! and leaves the plate chamfers and their split normals byte-identical.
use super::*;

struct Seat {
    step: f32,
    bore: Vec3,
    radius: f32,
    center: Vec3,
    radii: Vec3,
    plate: f32,
}
impl Seat {
    fn field(&self, p: Vec3) -> (f32, Vec3) {
        let q = (p - self.center) / self.radii;
        let grad = q / self.radii;
        let shell = (q.length() - 1.) * q.length() / grad.length().max(1e-12);
        let plate = p.y.abs() - self.plate;
        let join = self.step * 1.35;
        let v = (0.5 + 0.5 * (plate - shell) / join).clamp(0., 1.);
        let shell = plate + (shell - plate) * v - join * v * (1. - v);
        let normal = Vec3::Y * p.y.signum() * (1. - v) + grad.normalize_or_zero() * v;
        let radial = (p - self.bore) * Vec3::new(1., 0., 1.);
        let wall = self.radius - radial.length();
        // A local polynomial smooth maximum rolls the two sharp lips
        // over a narrow band, without rounding the entire workpiece.
        let k = 1.65 * self.step;
        let h = (0.5 + 0.5 * (shell - wall) / k).clamp(0., 1.);
        let normal = h * normal - (1. - h) * radial.normalize_or_zero();
        (wall + (shell - wall) * h + k * h * (1. - h), normal)
    }
    fn influence(&self, p: Vec3) -> f32 {
        let smooth = |d: f32| {
            let x = d.clamp(0., 1.);
            x * x * (3. - 2. * x)
        };
        let radial = (p.x - self.bore.x).hypot(p.z - self.bore.z);
        let lip = 1. - smooth(((radial - self.radius).abs() / self.step - 2.) / 2.);
        let ellipsoid = ((p - self.center) / self.radii).length();
        let seat =
            1. - smooth(((ellipsoid - 1.) * self.radii.min_element() / self.step - 0.75) / 0.8);
        lip.max(seat)
    }
}

/// Polish a Y-axis through-bore cutting an ellipsoidal boss, where the plate
/// is centered on y=0. Requires a closed triangulated voxel result. Keeps
/// all original vertex IDs and seams; travel is limited to one voxel per
/// original vertex. High-sag chords on the front-right lip are refined
/// locally, appending support vertices. Rebuild any UV atlas after a cut.
pub fn finish_bore(
    cut: &Mesh,
    voxel_size: f32,
    bore_origin: Vec3,
    bore_radius: f32,
    seat_center: Vec3,
    seat_radii: Vec3,
    plate_half_height: f32,
) -> Result<Mesh> {
    check(
        finite(voxel_size)
            && finite(bore_radius)
            && finite(plate_half_height)
            && bore_origin.is_finite()
            && seat_center.is_finite()
            && seat_radii.is_finite()
            && seat_radii.min_element() > 0.
            && bore_radius > voxel_size * 3.,
        "invalid seat dimensions or unresolved bore",
    )?;
    let seat = Seat {
        step: voxel_size,
        bore: bore_origin,
        radius: bore_radius,
        center: seat_center,
        radii: seat_radii,
        plate: plate_half_height,
    };
    let topology = HalfEdgeMesh::new(cut)?;
    check(
        topology.closed() && cut.faces.iter().all(|f| f.len() == 3),
        "bore finish needs closed triangles",
    )?;
    let m = &topology.mesh;
    let initial = signed_volume(m);
    check(initial > 0., "bore finish requires exterior winding")?;
    let mut fans = vec![vec![]; m.positions.len()];
    for [a, b, c] in m.triangles() {
        for (i, j, k) in [(a, b, c), (b, c, a), (c, a, b)] {
            fans[i as usize].push((j as usize, k as usize));
        }
    }
    let mut positions = m.positions.clone();
    let weights: Vec<_> = positions.iter().map(|&p| seat.influence(p)).collect();
    // Simultaneous, bounded fairing keeps a thin tetrahedral sliver from
    // being pushed past its neighbour by a serial update. Each step reprojects
    // onto the rolled lip. The final two passes only restore the field.
    let passes = 16;
    for pass in 0..passes {
        let prev = positions.clone();
        for i in 0..prev.len() {
            let w = weights[i];
            if w == 0. {
                continue;
            }
            let ring = &fans[i];
            let mean = ring.iter().map(|&(j, _)| prev[j]).sum::<Vec3>() / ring.len() as f32;
            let mut q = prev[i].lerp(mean, if pass + 2 < passes { 0.58 * w } else { 0. });
            for _ in 0..2 {
                let (d, n) = seat.field(q);
                q -= w * d * n / n.length_squared().max(0.14);
            }
            positions[i] = m.positions[i] + (q - m.positions[i]).clamp_length_max(voxel_size * w);
        }
    }
    let mut result = cut.clone();
    for (i, &id) in topology.source_vertices.iter().enumerate() {
        let j = id as usize;
        let w = weights[j];
        if w == 0. {
            continue;
        }
        result.positions[i] = positions[j];
        if let Some(n) = result.normals.get_mut(i) {
            let analytic = seat.field(positions[j]).1.normalize_or_zero();
            if let Some(unit) = n.lerp(analytic, w).try_normalize() {
                *n = unit;
            }
        }
    }
    fair_front_lip(&mut result, &seat)?;
    check(
        (signed_volume(&result) / initial - 1.).abs() < 0.012 && is_watertight(&result),
        "bore finish exceeded volume or topology tolerance",
    )?;
    // A manifold can still fold over itself at a sliver. Refuse to output
    // inverted corners instead of silently replacing their shading normals.
    if !result.normals.is_empty() {
        for face in result.triangles() {
            let [a, b, c] = face.map(|id| point(&result, id).as_dvec3());
            let geom = (b - a).cross(c - a);
            check(
                face.iter()
                    .all(|&id| geom.dot(result.normals[id as usize].as_dvec3()) > 0.),
                "bore finish produced a flipped corner; refine voxel resolution",
            )?;
        }
    }
    Ok(result)
}
// One adaptive patch pass: the linear chord of an otherwise accurate
// voxel surface can miss a tight shoulder by more than a millimetre.
// Sample each incident feature edge just once in geometric order. A
// small transition fan keeps the existing plate topology conforming.
fn fair_front_lip(mesh: &mut Mesh, seat: &Seat) -> Result<()> {
    use std::collections::HashMap;
    // In Y-up object space the near-right quadrant faces +Z and +X.
    // Locate two disjoint residuals from signed distance, not face IDs.
    let mut spots = Vec::new();
    for f in &mesh.faces {
        for (i, j) in edges(f) {
            let m = 0.5 * (point(mesh, i) + point(mesh, j));
            let dr = (m.x - seat.bore.x).hypot(m.z - seat.bore.z) - seat.radius;
            if m.x > seat.bore.x
                && m.z > seat.bore.z
                && m.y > seat.plate + seat.step * 2.
                && dr.abs() < seat.step
                && -seat.field(m).0 > seat.step * 0.10
                && spots.iter().all(|&p| m.distance(p) > 3. * seat.step)
            {
                spots.push(m);
                if spots.len() == 2 {
                    break;
                }
            }
        }
        if spots.len() == 2 {
            break;
        }
    }
    if spots.is_empty() {
        return Ok(());
    }
    let step = seat.step;
    let support = |p: Vec3| {
        spots
            .iter()
            .any(|c| p.distance_squared(*c) < (step * 1.8).powi(2))
    };
    let project = |mut p: Vec3| {
        let p0 = p;
        for _ in 0..4 {
            let (d, n) = seat.field(p);
            p -= n * d / n.length_squared().max(0.14);
        }
        p0 + (p - p0).clamp_length_max(0.6 * step)
    };
    let insert = |mesh: &mut Mesh, p: Vec3, uv: Option<Vec2>| {
        let p = project(p);
        if !mesh.normals.is_empty() {
            mesh.normals.push(seat.field(p).1.normalize_or_zero());
        }
        if let Some(uv) = uv {
            mesh.uvs.push(uv);
        }
        vertex(mesh, p)
    };
    let mut samples: HashMap<(u32, u32), [u32; 3]> = HashMap::new();
    let mut faces = Vec::with_capacity(mesh.faces.len());
    for f in std::mem::take(&mut mesh.faces) {
        let t = [f[0], f[1], f[2]];
        let mark = t.map(|id| support(point(mesh, id)));
        if !mark.contains(&true) {
            faces.push(f);
            continue;
        }
        let mut ring = Vec::new();
        let mut grid = [[0u32; 5]; 5];
        let mut count = 0;
        for k in 0..3 {
            let a = t[k];
            let b = t[(k + 1) % 3];
            ring.push(a);
            if !mark[k] && !mark[(k + 1) % 3] {
                continue;
            }
            count += 1;
            // Both sides of a split-normal seam evaluate the same sequence
            // of dyadic positions, independent of the endpoint IDs.
            let (i, j) = pair(a, b);
            let ids = *samples.entry((i, j)).or_insert_with(|| {
                [0.25, 0.5, 0.75].map(|u| {
                    let mid = point(mesh, i) * (1. - u) + point(mesh, j) * u;
                    let uv = (!mesh.uvs.is_empty())
                        .then(|| mesh.uvs[i as usize] * (1. - u) + mesh.uvs[j as usize] * u);
                    insert(mesh, mid, uv)
                })
            });
            let [x, y, z] = ids;
            let seq = if a == i { [x, y, z] } else { [z, y, x] };
            ring.extend(seq);
            for (h, id) in [a, seq[0], seq[1], seq[2], b].into_iter().enumerate() {
                match k {
                    0 => grid[0][h] = id,
                    1 => grid[h][4 - h] = id,
                    _ => grid[4 - h][0] = id,
                }
            }
        }
        let mut bary = |x: f32, y: f32| {
            let w = [1. - x - y, x, y];
            let p = (0..3).map(|i| point(mesh, t[i]) * w[i]).sum::<Vec3>();
            let uv = (!mesh.uvs.is_empty())
                .then(|| (0..3).map(|i| mesh.uvs[t[i] as usize] * w[i]).sum::<Vec2>());
            insert(mesh, p, uv)
        };
        if count == 3 {
            grid[1][1] = bary(0.25, 0.25);
            grid[2][1] = bary(0.25, 0.50);
            grid[1][2] = bary(0.50, 0.25);
            for y in 0..4 {
                for x in 0..4 - y {
                    faces.push(vec![grid[y][x], grid[y][x + 1], grid[y + 1][x]]);
                    if x + y < 3 {
                        faces.push(vec![grid[y][x + 1], grid[y + 1][x + 1], grid[y + 1][x]]);
                    }
                }
            }
        } else {
            let center = bary(1. / 3., 1. / 3.);
            for (a, b) in edges(&ring) {
                faces.push(vec![a, b, center]);
            }
        }
        check(
            faces.len() <= LIMIT && mesh.positions.len() <= LIMIT,
            "local bore refinement exceeds mesh budget",
        )?;
    }
    check(faces.len() <= LIMIT, "bore face budget exceeded")?;
    mesh.faces = faces;
    Ok(())
}
