//! Reproducible world operators. Seeds are local to nodes; inserting a
//! disconnected producer never changes the random stream of another node.
use super::{estimate::At, instances, Budget, KernelDiagnostic};
use crate::preflight::Forecast;
use crate::{auto_smooth, check, finite, operators, point, topology, vertex, HalfEdgeMesh};
use forge_core::{KernelSuggestion, Mat4, Mesh, Quat, Result, Vec3};
use glam::DVec3;
use std::collections::HashMap;

struct Random(u64);

impl Random {
    // SplitMix64, with the high 53 bits mapped to a half-open unit interval.
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e3779b97f4a7c15);
        let mut n = self.0;
        n = (n ^ (n >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        n = (n ^ (n >> 27)).wrapping_mul(0x94d049bb133111eb);
        ((n ^ (n >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
}

pub(super) fn city(
    source: &Mesh,
    grid: [u32; 2],
    spacing: [f32; 2],
    floors: [u32; 2],
    seed: u32,
) -> Result<Mesh> {
    let [nx, nz] = grid;
    let count = (nx as usize).saturating_mul(nz as usize);
    Budget::default().add(source, count)?;
    check(
        spacing.into_iter().all(finite)
            && floors[0] > 0
            && floors[0] <= floors[1]
            && floors[1] <= 4096,
        "invalid city spacing or floor range",
    )?;
    let b = source.bounds().expect("validated source");
    let mut random = Random(u64::from(seed));
    let mut transforms = Vec::with_capacity(count);
    for z in 0..nz {
        for x in 0..nx {
            let height = floors[0] + (random.unit() * f64::from(floors[1] - floors[0] + 1)) as u32;
            let grid_position =
                |i: u32, n: u32, step: f32| (i as f32 - 0.5 * (n - 1) as f32) * step;
            let scale = Vec3::new(1., height as f32, 1.);
            let center = b.center();
            let position = Vec3::new(
                grid_position(x, nx, spacing[0]) - center.x,
                -b.min.y * scale.y,
                grid_position(z, nz, spacing[1]) - center.z,
            );
            transforms.push(Mat4::from_scale_rotation_translation(
                scale,
                Quat::IDENTITY,
                position,
            ));
        }
    }
    instances(source, &transforms)
}

pub(super) fn terrain(
    size: [f32; 2],
    cells: [u32; 2],
    amplitude: f32,
    frequency: f32,
    octaves: u8,
    seed: u32,
) -> Result<Mesh> {
    check(
        size.into_iter().all(finite)
            && cells.into_iter().all(|n| (1..=512).contains(&n))
            && amplitude.is_finite()
            && amplitude >= 0.
            && finite(frequency)
            && (1..=12).contains(&octaves),
        "invalid terrain dimensions, noise or tessellation",
    )?;
    let [nx, nz] = cells;
    let [width, depth] = size;
    let sample = |x: u32, z: u32| z * (nx + 1) + x;
    let mut mesh = Mesh::default();
    let mut low = f32::INFINITY;
    for z in 0..=nz {
        for x in 0..=nx {
            let mut p = Vec3::new(
                (x as f32 / nx as f32 - 0.5) * width,
                0.,
                (z as f32 / nz as f32 - 0.5) * depth,
            );
            let mut coord = p * frequency;
            let (mut gain, mut sum, mut h) = (1., 0., 0.);
            for octave in 0..octaves {
                check(
                    coord.is_finite() && coord.abs().max_element() < i32::MAX as f32,
                    "terrain noise coordinates out of range",
                )?;
                h += gain * operators::noise(coord, seed.wrapping_add(u32::from(octave)));
                sum += gain;
                gain *= 0.5;
                coord *= 2.;
            }
            p.y = amplitude * (h / sum);
            low = low.min(p.y);
            vertex(&mut mesh, p);
            if x > 0 && z > 0 {
                let a = sample(x - 1, z - 1);
                let b = sample(x - 1, z);
                let c = sample(x, z);
                let d = sample(x, z - 1);
                mesh.faces.extend([vec![a, b, c], vec![a, c, d]]);
            }
        }
    }
    // Close a conforming perimeter, without a high-valence concave cap.
    let rim: Vec<_> = (0..nz)
        .map(|z| sample(0, z))
        .chain((0..nx).map(|x| sample(x, nz)))
        .chain((1..=nz).rev().map(|z| sample(nx, z)))
        .chain((1..=nx).rev().map(|x| sample(x, 0)))
        .collect();
    let bottom = low - (width / nx as f32).min(depth / nz as f32);
    let center = vertex(&mut mesh, Vec3::Y * bottom);
    let mut lower = Vec::with_capacity(rim.len());
    for &i in &rim {
        let p = point(&mesh, i);
        lower.push(vertex(&mut mesh, Vec3::new(p.x, bottom, p.z)));
    }
    for i in 0..rim.len() {
        let j = (i + 1) % rim.len();
        mesh.faces.push(vec![rim[j], rim[i], lower[i], lower[j]]);
        mesh.faces.push(vec![lower[j], lower[i], center]);
    }
    auto_smooth(&mesh, 50.)
}

pub(super) struct Scatter {
    pub count: usize,
    pub min_distance: f32,
    pub slope_deg: [f32; 2],
    pub curvature_deg: [f32; 2],
    pub align_to_normal: bool,
    pub seed: u32,
}

struct Patch {
    triangle: [u32; 3],
    normal: Vec3,
    cumulative_area: f64,
}

fn angle(cosine: f64) -> f64 {
    cosine.clamp(-1., 1.).acos().to_degrees()
}

fn gap(angle: f64, [low, high]: [f32; 2]) -> f64 {
    let distance = (angle - angle.clamp(f64::from(low), f64::from(high))).abs();
    if distance <= 1e-6 {
        0.
    } else {
        distance
    }
}

fn widen([lo, hi]: [f32; 2], value: f64) -> [u64; 2] {
    [
        f64::from(lo).min(value).floor() as u64,
        f64::from(hi).max(value).ceil() as u64,
    ]
}

// Prefer a correction to one field, then the smallest total widening,
// breaking ties by original triangle order. Both angles must come from
// the same real triangle: independent extrema can describe an empty set.
struct Adjustment {
    score: (u8, f64),
    slope: f64,
    curvature: f64,
}

impl Scatter {
    fn suggest(&self, at: &At, best: Adjustment) -> KernelDiagnostic {
        let slope = widen(self.slope_deg, best.slope);
        let curve = widen(self.curvature_deg, best.curvature);
        let (code, path, hint) = if gap(best.slope, self.slope_deg) == 0. {
            (
                "graph.scatter_curvature",
                "/curvature_deg",
                format!("set curvature_deg to {curve:?}"),
            )
        } else if gap(best.curvature, self.curvature_deg) == 0. {
            (
                "graph.scatter_slope",
                "/slope_deg",
                format!("set slope_deg to {slope:?}"),
            )
        } else {
            (
                "graph.scatter_filters",
                "",
                format!("set slope_deg to {slope:?} and curvature_deg to {curve:?}"),
            )
        };
        let message = format!(
            "{hint} to include a face (slope {:.4}°, curvature {:.4}°)",
            best.slope, best.curvature
        );
        let mut issue = at.error(
            code,
            path,
            "no scatter surface matches slope and curvature",
            &message,
        );
        if gap(best.slope, self.slope_deg) > 0. {
            issue = issue.suggest(
                format!("/nodes/{}/slope_deg", at.0),
                KernelSuggestion::Pair(slope),
            );
        }
        if gap(best.curvature, self.curvature_deg) > 0. {
            issue = issue.suggest(
                format!("/nodes/{}/curvature_deg", at.0),
                KernelSuggestion::Pair(curve),
            );
        }
        issue
    }

    fn patches(&self, surface: &Mesh, at: &At) -> Forecast<Vec<Patch>> {
        let topology = HalfEdgeMesh::new(surface).map_err(|cause| {
            at.error(
                "graph.scatter_surface",
                "/surface",
                &cause.0,
                "choose a manifold surface without coincident duplicate faces",
            )
        })?;
        let m = &topology.mesh;
        let normals: Vec<_> = m
            .faces
            .iter()
            .map(|f| topology::area_vector(m, f).normalize())
            .collect();
        let mut cosines = vec![1f64; m.faces.len()];
        for h in &topology.half_edges {
            if let Some(twin) = h.twin {
                let g = topology.half_edges[twin].face;
                cosines[h.face] = cosines[h.face].min(normals[h.face].dot(normals[g]));
            }
        }
        let mut patches = Vec::new();
        let mut area = 0.;
        let mut best: Option<Adjustment> = None;
        for (fi, f) in m.faces.iter().enumerate() {
            let curvature = angle(cosines[fi]);
            let dc = gap(curvature, self.curvature_deg);
            if dc > 0. && !patches.is_empty() {
                continue;
            }
            // Retain the original fan IDs rather than welded vertex IDs.
            let source = &surface.faces[fi];
            for i in 1..f.len() - 1 {
                let triangle = [source[0], source[i], source[i + 1]];
                let [a, b, c] = triangle.map(|id| point(surface, id).as_dvec3());
                let n = (b - a).cross(c - a);
                let Some(unit) = n.try_normalize() else {
                    continue;
                };
                let slope = angle(unit.y);
                let ds = gap(slope, self.slope_deg);
                if ds == 0. && dc == 0. {
                    area += n.length() * 0.5;
                    patches.push(Patch {
                        triangle,
                        normal: unit.as_vec3(),
                        cumulative_area: area,
                    });
                } else if patches.is_empty() {
                    let score = (u8::from(ds > 0.) + u8::from(dc > 0.), ds + dc);
                    if best.as_ref().is_none_or(|previous| score < previous.score) {
                        best = Some(Adjustment {
                            score,
                            slope,
                            curvature,
                        });
                    }
                }
            }
        }
        if patches.is_empty() {
            if let Some(best) = best {
                return Err(self.suggest(at, best));
            }
        }
        if !area.is_finite() || area <= 0. {
            return Err(at.error(
                "graph.scatter_surface",
                "/surface",
                "invalid scatter surface area",
                "choose a finite, nondegenerate surface",
            ));
        }
        Ok(patches)
    }

    pub fn evaluate(&self, surface: &Mesh, source: &Mesh, at: &At) -> Forecast<Mesh> {
        let instance = |cause: forge_core::ForgeError| {
            at.error(
                "graph.scatter_instance",
                "/instance",
                &cause.0,
                "simplify the prototype and check its geometry near the origin",
            )
        };
        Budget::default()
            .add(source, self.count)
            .map_err(instance)?;
        let patches = self.patches(surface, at)?;
        let total = patches.last().expect("positive area").cumulative_area;
        let mut random = Random(u64::from(self.seed));
        let mut transforms = Vec::with_capacity(self.count);
        let mut bins: HashMap<[i64; 3], Vec<DVec3>> = HashMap::new();
        let spacing = f64::from(self.min_distance);
        // A smaller request also has fewer attempts. Only recommend an
        // accepted prefix reached within that smaller request's own budget.
        let attempts = |count: usize| count * 64 + 64;
        let mut replayable = 0;
        'sample: for trial in 1..=attempts(self.count) {
            let target = random.unit() * total;
            let index = patches
                .partition_point(|f| f.cumulative_area <= target)
                .min(patches.len() - 1);
            let patch = &patches[index];
            let [a, b, c] = patch.triangle.map(|id| point(surface, id).as_dvec3());
            let u = random.unit().sqrt();
            let v = random.unit();
            // Compare the stored f32 anchors, not the unrounded samples.
            let anchor = a.lerp(b.lerp(c, v), u).as_vec3();
            let p = anchor.as_dvec3();
            let key = (p / spacing).floor();
            if key.abs().max_element() >= 1e15 {
                return Err(at.error(
                    "graph.scatter_precision",
                    "/min_distance",
                    "scatter grid precision exceeded",
                    "increase min_distance or recenter the surface before placing instances",
                ));
            }
            let [x, y, z] = key.as_i64vec3().to_array();
            for i in x - 1..=x + 1 {
                for j in y - 1..=y + 1 {
                    for k in z - 1..=z + 1 {
                        if bins.get(&[i, j, k]).is_some_and(|ps| {
                            ps.iter()
                                .any(|q| p.distance_squared(*q) < spacing * spacing)
                        }) {
                            continue 'sample;
                        }
                    }
                }
            }
            bins.entry([x, y, z]).or_default().push(p);
            let rotation = if self.align_to_normal {
                Quat::from_rotation_arc(Vec3::Y, patch.normal)
            } else {
                Quat::IDENTITY
            };
            transforms.push(Mat4::from_rotation_translation(rotation, anchor));
            if transforms.len() == self.count {
                return instances(source, &transforms).map_err(instance);
            }
            if trial <= attempts(transforms.len()) {
                replayable = transforms.len();
            }
        }
        let hint = format!("set count to {replayable} to replay this seed, or reduce min_distance");
        Err(at
            .error(
                "graph.scatter_packing",
                "/count",
                &format!(
                    "scatter packed {} of {} anchors",
                    transforms.len(),
                    self.count
                ),
                &hint,
            )
            .suggest(
                format!("/nodes/{}/count", at.0),
                KernelSuggestion::Integer(replayable as u64),
            ))
    }
}
