mod world;
use super::*;
use forge_core::{Aabb, Mat4, Scene};
use std::collections::VecDeque;
pub(crate) use world::{Bounds64, Worlds};
/// Oriented bounds with three orthonormal unit axes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Obb {
    pub center: Vec3,
    pub axes: [Vec3; 3],
    pub half: Vec3,
}
impl Obb {
    /// Refit actual transformed vertices, including non-uniform parent scale/shear.
    pub fn from_mesh(m: &Mesh, world: Mat4) -> Result<Self> {
        Self::from_world_points(
            world,
            m.positions.iter().map(|&p| world.transform_point3(p)),
        )
    }

    pub(crate) fn from_world_points(
        world: Mat4,
        points: impl Iterator<Item = Vec3>,
    ) -> Result<Self> {
        let x = world
            .x_axis
            .truncate()
            .try_normalize()
            .ok_or_else(|| ForgeError("singular transform".into()))?;
        let z = x
            .cross(world.y_axis.truncate())
            .try_normalize()
            .ok_or_else(|| ForgeError("singular transform".into()))?;
        let y = z.cross(x);
        let a = Aabb::from_points(points.map(|v| Vec3::new(v.dot(x), v.dot(y), v.dot(z))))
            .ok_or_else(|| ForgeError("empty or invalid bounds".into()))?;
        let c = a.center();
        Ok(Self {
            center: c.x * x + c.y * y + c.z * z,
            axes: [x, y, z],
            half: a.size() * 0.5,
        })
    }
    fn radius(&self, axis: Vec3) -> f32 {
        self.half
            .dot(Vec3::from_array(self.axes.map(|v| v.dot(axis).abs())))
    }
    /// Minimum SAT penetration along six face normals and nine edge cross axes.
    /// Negative values indicate separation, zero indicates contact.
    pub fn penetration(&self, b: &Self) -> f32 {
        let delta = b.center - self.center;
        let cross = self
            .axes
            .into_iter()
            .flat_map(|a| b.axes.map(|v| a.cross(v)));
        self.axes
            .into_iter()
            .chain(b.axes)
            .chain(cross)
            .filter(|v| v.length_squared() > 1e-12)
            .map(|v| {
                let n = v.normalize();
                self.radius(n) + b.radius(n) - delta.dot(n).abs()
            })
            .fold(f32::INFINITY, f32::min)
    }
    pub fn overlaps(&self, other: &Self, tolerance: f32) -> bool {
        self.penetration(other) > tolerance
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SpatialReport {
    /// Candidate clipping pairs, not an exact triangle intersection test.
    pub clipping: Vec<[String; 2]>,
    /// Contact (within tolerance) or shallow penetration in validation mode.
    /// Intentional joints and surface overlays are excluded.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub surface_contacts: Vec<[String; 2]>,
    /// Isolated parts, relative to other geometric parts (no implicit ground).
    pub floating: Vec<String>,
    /// Connected components, empty for a single assembly.
    pub disconnected: Vec<Vec<String>>,
}
/// Sweep-and-prune AABBs followed by OBB separating-axis tests.
pub fn spatial_report(scene: &Scene, tolerance: f32) -> Result<SpatialReport> {
    valid_tolerance(tolerance)?;
    let mut entries = vec![];
    let mut worlds = Worlds::new(scene);
    for p in &scene.parts {
        if p.mesh.positions.is_empty() {
            continue;
        }
        let world = worlds.matrix(&p.id)?;
        let points = p
            .mesh
            .positions
            .iter()
            .map(|p| world.transform_point3(p.as_dvec3()));
        entries.push((p.id.as_str(), Bounds64::fit(world, points)?));
    }
    report_with(entries, tolerance, |_, _, d| Some(d > f64::from(tolerance)))
}

pub(crate) fn valid_tolerance(tolerance: f32) -> Result<()> {
    check(
        tolerance >= 0. && tolerance.is_finite(),
        "expected nonnegative finite tolerance",
    )
}

pub(crate) fn report_with(
    mut entries: Vec<(&str, Bounds64)>,
    tolerance: f32,
    mut narrow: impl FnMut(&str, &str, f64) -> Option<bool>,
) -> Result<SpatialReport> {
    entries.sort_by(|a, b| a.1.min.x.total_cmp(&b.1.min.x).then(a.0.cmp(b.0)));
    let mut report = SpatialReport::default();
    let mut adjacent = vec![vec![]; entries.len()];
    let tolerance = f64::from(tolerance);
    let t = glam::DVec3::splat(tolerance);
    for (i, &(id, a)) in entries.iter().enumerate() {
        for (j, &(other, b)) in entries.iter().enumerate().skip(i + 1) {
            if b.min.x > a.max.x + tolerance {
                break;
            }
            if (a.max + t).cmplt(b.min).any() || (b.max + t).cmplt(a.min).any() {
                continue;
            }
            let d = a.penetration(&b);
            if d < -tolerance {
                continue;
            }
            let Some(clipping) = narrow(id, other, d) else {
                continue;
            };
            adjacent[i].push(j);
            adjacent[j].push(i);
            if clipping {
                report
                    .clipping
                    .push([id.min(other).to_string(), id.max(other).to_string()]);
            }
        }
    }
    let mut seen = vec![false; entries.len()];
    for i in 0..entries.len() {
        if seen[i] {
            continue;
        }
        let mut queue = VecDeque::from([i]);
        let mut group = vec![];
        seen[i] = true;
        while let Some(j) = queue.pop_front() {
            group.push(entries[j].0.to_string());
            for &k in &adjacent[j] {
                if !seen[k] {
                    seen[k] = true;
                    queue.push_back(k);
                }
            }
        }
        group.sort();
        if group.len() == 1 && entries.len() > 1 {
            report.floating.push(group[0].clone())
        }
        report.disconnected.push(group);
    }
    if report.disconnected.len() == 1 {
        report.disconnected.clear()
    }
    report.disconnected.sort();
    report.clipping.sort();
    report.floating.sort();
    Ok(report)
}
