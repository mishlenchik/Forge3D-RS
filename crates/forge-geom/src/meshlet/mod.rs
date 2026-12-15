//! Spatial triangle clusters with a crack-free hierarchy of replacement
//! patches. No copying of vertex attributes: every index is an original
//! vertex, including on split UV/normal seams.
//!
//! Build once with [MeshletHierarchy::build]. At runtime [MeshletHierarchy::select_lod]
//! returns an ordered cut of the forest. Each meshlet in that cut can be
//! streamed or drawn independently without expanding the original polygons.
mod simplify;

use crate::check;
use forge_core::{Mat4, Mesh, Result, Vec3};
use glam::{DVec3, DVec4};
use serde::{Deserialize, Serialize};
use std::ops::Range;

type Triangle = [u32; 3];

const MAX_ELEMENTS: usize = 8 * 1024 * 1024;
const MAX_PATCH: usize = 4096;
const MAX_CLUSTERS: usize = 1024 * 1024;
const MAX_NODES: usize = 2 * MAX_CLUSTERS;
const NONE: u32 = u32::MAX;

/// A vertex is addressed by one byte within its own meshlet.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MeshletConfig {
    pub max_vertices: u16,
    pub max_triangles: u16,
    /// Including the source level. One disables simplification.
    pub max_levels: u8,
    /// Original edges with a larger dihedral are pinned throughout the tree.
    pub crease_angle_deg: f32,
}

impl Default for MeshletConfig {
    fn default() -> Self {
        Self {
            max_vertices: 64,
            max_triangles: 124,
            max_levels: 12,
            crease_angle_deg: 55.,
        }
    }
}

impl MeshletConfig {
    pub fn validate(&self) -> Result<()> {
        check(
            (3..=256).contains(&self.max_vertices)
                && (1..=512).contains(&self.max_triangles)
                && (1..=16).contains(&self.max_levels)
                && (0.0..=180.).contains(&self.crease_angle_deg),
            "invalid meshlet limits or crease angle",
        )
    }
}

/// Perspective error estimate uses distance to the nearest point of the
/// enclosing sphere. The eye and projection must be in source mesh space.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LodView {
    pub eye: Vec3,
    pub vertical_fov_deg: f32,
    pub viewport_height_px: u32,
    /// Zero always selects original source triangles.
    pub max_error_px: f32,
}

impl LodView {
    fn focal_length(self) -> Result<f64> {
        check(
            self.eye.is_finite()
                && self.vertical_fov_deg > 0.0
                && self.vertical_fov_deg < 180.
                && self.viewport_height_px > 0
                && self.max_error_px >= 0.
                && self.max_error_px.is_finite(),
            "invalid meshlet perspective view",
        )?;
        let half_angle = 0.5 * f64::from(self.vertical_fov_deg).to_radians();
        Ok(f64::from(self.viewport_height_px) / (2. * half_angle.tan()))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct BoundingSphere {
    pub center: Vec3,
    pub radius: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct NormalCone {
    pub axis: Vec3,
    /// Minimum dot product of the unit axis and a triangle's unit face normal.
    /// Non-positive values disable culling.
    pub cutoff_cos: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Meshlet {
    /// Original vertex IDs, not welded spatial indices.
    pub vertices: Vec<u32>,
    /// Local indices within [Meshlet::vertices].
    pub triangles: Vec<[u8; 3]>,
    pub sphere: BoundingSphere,
    pub cone: NormalCone,
}

impl Meshlet {
    pub fn global_triangles(&self) -> impl Iterator<Item = Triangle> + '_ {
        self.triangles
            .iter()
            .map(|t| t.map(|i| self.vertices[usize::from(i)]))
    }

    /// Conservative for a perspective camera. Disable for two-sided materials.
    pub fn back_facing(&self, eye: Vec3) -> bool {
        if self.cone.cutoff_cos <= 0. {
            return false;
        }
        let v = eye.as_dvec3() - self.sphere.center.as_dvec3();
        let along = v.dot(self.cone.axis.as_dvec3().normalize());
        if along >= 0. {
            return false;
        }
        let lateral = (v.length_squared() - along * along).max(0.).sqrt();
        let c = f64::from(self.cone.cutoff_cos);
        along * c + lateral * (1. - c * c).max(0.).sqrt() < -f64::from(self.sphere.radius)
    }
}

/// A selected node replaces *all* its descendants. A grouping node with an
/// empty meshlet range is traversed unconditionally; it stores no duplicate
/// geometry if there were too few safe collapses at that level.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct LodNode {
    pub children: Vec<usize>,
    pub meshlets: Range<usize>,
    pub sphere: BoundingSphere,
    pub level: u8,
    pub triangle_count: usize,
    /// Conservative upper bound on accumulated endpoint movement in metres.
    pub error_m: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct MeshletHierarchy {
    meshlets: Vec<Meshlet>,
    nodes: Vec<LodNode>,
    roots: Vec<usize>,
    leaf_count: usize,
    source_vertices: usize,
}

#[derive(Clone, Copy)]
struct Bounds {
    min: DVec3,
    max: DVec3,
}

impl Bounds {
    fn empty() -> Self {
        Self {
            min: DVec3::splat(f64::INFINITY),
            max: DVec3::splat(f64::NEG_INFINITY),
        }
    }

    fn add(&mut self, p: DVec3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    fn sphere(self) -> Result<BoundingSphere> {
        let center = ((self.min + self.max) * 0.5).as_vec3();
        let extent = (center.as_dvec3() - self.min).max(self.max - center.as_dvec3());
        let radius = (extent.length() as f32).next_up();
        check(radius.is_finite(), "meshlet sphere overflow")?;
        Ok(BoundingSphere { center, radius })
    }
}

fn points(mesh: &Mesh, t: Triangle) -> [DVec3; 3] {
    t.map(|i| mesh.positions[i as usize].as_dvec3())
}

fn area_vector(mesh: &Mesh, t: Triangle) -> DVec3 {
    let [a, b, c] = points(mesh, t);
    (b - a).cross(c - a)
}

// Dilate 21 bits into every third bit of a 63-bit Morton key.
fn spread(bits: u64) -> u64 {
    let mut x = bits & 0x1f_ffff;
    x = (x | x << 32) & 0x001f_0000_0000_ffff;
    x = (x | x << 16) & 0x001f_0000_ff00_00ff;
    x = (x | x << 8) & 0x100f_00f0_0f00_f00f;
    x = (x | x << 4) & 0x10c3_0c30_c30c_30c3;
    (x | x << 2) & 0x1249_2492_4924_9249
}

fn spatial_order(mesh: &Mesh) -> Result<Vec<Triangle>> {
    let n = mesh.positions.len();
    check(
        (3..=MAX_ELEMENTS).contains(&n)
            && (1..=MAX_ELEMENTS).contains(&mesh.faces.len())
            && mesh.positions.iter().all(|p| p.is_finite())
            && (mesh.uvs.is_empty()
                || (mesh.uvs.len() == n && mesh.uvs.iter().all(|p| p.is_finite())))
            && (mesh.normals.is_empty()
                || (mesh.normals.len() == n && mesh.normals.iter().all(|p| p.is_finite()))),
        "invalid meshlet vertex attributes or mesh size",
    )?;
    let mut count = 0;
    let mut bounds = Bounds::empty();
    for face in &mesh.faces {
        check(
            face.len() >= 3 && face.len() - 2 <= MAX_ELEMENTS - count,
            "malformed polygon or meshlet triangle budget exceeded",
        )?;
        count += face.len() - 2;
        for &v in face {
            check((v as usize) < n, "invalid meshlet vertex index")?;
            bounds.add(mesh.positions[v as usize].as_dvec3());
        }
    }
    let span = (bounds.max - bounds.min).max_element();
    check(span > 0., "empty meshlet extent")?;
    let scale = 0x1f_ffff as f64 / span;
    let mut sorted = Vec::with_capacity(count);
    for t in mesh.triangles() {
        let [a, b, c] = points(mesh, t);
        check(
            (b - a).cross(c - a).length_squared() > 0.,
            "degenerate meshlet triangle",
        )?;
        let unit = ((a + b + c) / 3. - bounds.min) * scale;
        let [x, y, z] = unit
            .to_array()
            .map(|x| spread(x.clamp(0., 0x1f_ffff as f64) as u64));
        sorted.push((x | y << 1 | z << 2, t));
    }
    // Total index tie-break: never depend on hash order or allocator layout.
    sorted.sort_unstable();
    Ok(sorted.into_iter().map(|(_, t)| t).collect())
}

fn normal_cone(normals: &[DVec3]) -> NormalCone {
    let axis = normals
        .iter()
        .copied()
        .sum::<DVec3>()
        .try_normalize()
        .unwrap_or(DVec3::Y)
        .as_vec3();
    let direction = axis.as_dvec3().normalize();
    let limit = normals.iter().map(|n| n.dot(direction)).fold(1., f64::min);
    NormalCone {
        axis,
        cutoff_cos: ((limit as f32) - 4. * f32::EPSILON).max(-1.),
    }
}

/// One inverse index map is reused for the entire build; only touched slots
/// are reset. Even a very large mesh needs no hash map per cluster.
struct Builder<'a> {
    source: &'a Mesh,
    config: MeshletConfig,
    inverse: Vec<u32>,
    protected: Vec<bool>,
    hierarchy: MeshletHierarchy,
}

#[derive(Clone, Copy)]
struct Patch {
    node: usize,
    bounds: Bounds,
}

struct Group<'a> {
    children: &'a [Patch],
    original: usize,
    triangles: Vec<Triangle>,
    movement: f64,
}

impl Builder<'_> {
    fn cluster(&mut self, mut input: &[Triangle], leaves: bool) -> Result<Vec<Patch>> {
        let mut frontier = vec![];
        let mut normals = Vec::with_capacity(usize::from(self.config.max_triangles));
        while !input.is_empty() {
            check(
                self.hierarchy.meshlets.len() < MAX_CLUSTERS,
                "meshlet cluster budget exceeded",
            )?;
            let mut vertices = Vec::new();
            let mut triangles = Vec::new();
            let mut bounds = Bounds::empty();
            normals.clear();
            for &t in input.iter().take(usize::from(self.config.max_triangles)) {
                let extra = t
                    .iter()
                    .filter(|&&v| self.inverse[v as usize] == NONE)
                    .count();
                if vertices.len() + extra > usize::from(self.config.max_vertices) {
                    break;
                }
                let local = t.map(|v| {
                    let slot = &mut self.inverse[v as usize];
                    if *slot == NONE {
                        *slot = vertices.len() as u32;
                        vertices.push(v);
                        bounds.add(self.source.positions[v as usize].as_dvec3());
                    }
                    *slot as u8
                });
                triangles.push(local);
                normals.push(area_vector(self.source, t).normalize());
            }
            input = &input[triangles.len()..];
            for &v in &vertices {
                self.inverse[v as usize] = NONE;
            }
            let sphere = bounds.sphere()?;
            if leaves {
                let start = self.hierarchy.meshlets.len();
                frontier.push(Patch {
                    node: self.hierarchy.nodes.len(),
                    bounds,
                });
                self.hierarchy.nodes.push(LodNode {
                    children: vec![],
                    meshlets: start..start + 1,
                    sphere,
                    level: 0,
                    triangle_count: triangles.len(),
                    error_m: 0.,
                });
            }
            self.hierarchy.meshlets.push(Meshlet {
                vertices,
                triangles,
                sphere,
                cone: normal_cone(&normals),
            });
        }
        Ok(frontier)
    }

    /// Only independent reductions run concurrently. Scratch index maps are
    /// private to a worker; publishing ranges and node IDs stays in canonical
    /// Morton order. A thread never mutates an input mesh or an existing level.
    fn reduce_groups(&mut self, jobs: &mut [Group<'_>], workers: usize) -> Result<()> {
        let source = self.source;
        let protected = &self.protected;
        let hierarchy = &self.hierarchy;
        let cosine = f64::from(self.config.crease_angle_deg).to_radians().cos();
        let work = |groups: &mut [Group<'_>], inverse: &mut [u32]| {
            for job in groups {
                if job.children.len() < 2 {
                    continue;
                }
                job.triangles.reserve(job.original);
                for p in job.children {
                    hierarchy.gather(p.node, &mut job.triangles);
                }
                if !job
                    .triangles
                    .iter()
                    .flatten()
                    .all(|&id| protected[id as usize])
                {
                    job.movement =
                        simplify::reduce(source, &mut job.triangles, inverse, protected, cosine);
                }
                if job.triangles.len() * 10 > job.original * 9 {
                    // A grouping-only parent retains the child's exact cut.
                    job.triangles = vec![];
                }
            }
        };
        // At most 128 MiB of dense inverse indices across all workers.
        let count = workers
            .min(jobs.len().div_ceil(4))
            .min(32 * 1024 * 1024 / source.positions.len());
        if count <= 1 {
            work(jobs, &mut self.inverse);
            return Ok(());
        }
        let size = jobs.len().div_ceil(count);
        let (main, others) = jobs.split_at_mut(size);
        std::thread::scope(|scope| -> Result<()> {
            let mut handles = vec![];
            for chunk in others.chunks_mut(size) {
                let worker = &work;
                handles.push(std::thread::Builder::new().spawn_scoped(scope, move || {
                    let mut scratch = vec![NONE; source.positions.len()];
                    worker(chunk, &mut scratch);
                })?);
            }
            work(main, &mut self.inverse);
            for handle in handles {
                handle
                    .join()
                    .map_err(|_| forge_core::ForgeError("meshlet worker failed".into()))?;
            }
            Ok(())
        })
    }

    fn publish(&mut self, job: Group<'_>, level: u8) -> Result<Patch> {
        if job.children.len() == 1 {
            return Ok(job.children[0]);
        }
        let mut bounds = Bounds::empty();
        let mut children = Vec::with_capacity(job.children.len());
        let mut error = 0f32;
        for &p in job.children {
            bounds.add(p.bounds.min);
            bounds.add(p.bounds.max);
            children.push(p.node);
            error = error.max(self.hierarchy.nodes[p.node].error_m);
        }
        let start = self.hierarchy.meshlets.len();
        let mut triangle_count = job.original;
        if !job.triangles.is_empty() {
            self.cluster(&job.triangles, false)?;
            triangle_count = job.triangles.len();
            error = ((f64::from(error) + job.movement) as f32).next_up();
            check(error.is_finite(), "meshlet error bound overflow")?;
        }
        check(
            self.hierarchy.nodes.len() < MAX_NODES,
            "meshlet node budget exceeded",
        )?;
        let node = self.hierarchy.nodes.len();
        self.hierarchy.nodes.push(LodNode {
            children,
            meshlets: start..self.hierarchy.meshlets.len(),
            sphere: bounds.sphere()?,
            level,
            triangle_count,
            error_m: error,
        });
        Ok(Patch { node, bounds })
    }

    fn finish(mut self, mut frontier: Vec<Patch>, workers: usize) -> Result<MeshletHierarchy> {
        for level in 1..self.config.max_levels {
            if frontier.len() < 2 {
                break;
            }
            let mut jobs = vec![];
            let mut remaining = &frontier[..];
            while !remaining.is_empty() {
                let mut count = 0;
                let mut size = 0;
                for p in remaining.iter().take(4) {
                    let n = self.hierarchy.nodes[p.node].triangle_count;
                    if size + n > MAX_PATCH {
                        break;
                    }
                    count += 1;
                    size += n;
                }
                jobs.push(Group {
                    children: &remaining[..count],
                    original: size,
                    triangles: vec![],
                    movement: 0.,
                });
                remaining = &remaining[count..];
            }
            if jobs.len() == frontier.len() {
                break;
            }
            self.reduce_groups(&mut jobs, workers)?;
            let mut next = Vec::with_capacity(jobs.len());
            for job in jobs {
                next.push(self.publish(job, level)?);
            }
            frontier = next;
        }
        self.hierarchy.roots = frontier.into_iter().map(|p| p.node).collect();
        Ok(self.hierarchy)
    }
}

impl MeshletHierarchy {
    pub fn new(source: &Mesh) -> Result<Self> {
        Self::build(source, MeshletConfig::default())
    }

    /// Partition up to 8,388,608 source triangles. The render-only path
    /// validates indices and attributes but does not allocate a half-edge
    /// topology for the full mesh or impose the edit kernel's smaller limit.
    /// Small inputs run serially; large inputs use up to four workers.
    pub fn build(source: &Mesh, config: MeshletConfig) -> Result<Self> {
        let workers = if source.faces.len() < 16_384 {
            1
        } else {
            std::thread::available_parallelism().map_or(1, |n| n.get().min(4))
        };
        Self::build_with_workers(source, config, workers)
    }

    /// Explicit upper limit of 1..=8 workers, including the caller. Use 1
    /// when embedding into another worker pool. Results do not depend on
    /// the scheduling order or the number of workers.
    pub fn build_with_workers(
        source: &Mesh,
        config: MeshletConfig,
        workers: usize,
    ) -> Result<Self> {
        check((1..=8).contains(&workers), "expected 1..=8 meshlet workers")?;
        config.validate()?;
        let ordered = spatial_order(source)?;
        let n = source.positions.len();
        let mut builder = Builder {
            source,
            config,
            inverse: vec![NONE; n],
            protected: vec![],
            hierarchy: Self {
                meshlets: vec![],
                nodes: vec![],
                roots: vec![],
                leaf_count: 0,
                source_vertices: n,
            },
        };
        let leaves = builder.cluster(&ordered, true)?;
        builder.hierarchy.leaf_count = leaves.len();
        if config.max_levels > 1 && leaves.len() > 1 {
            builder.protected = simplify::features(
                source,
                &ordered,
                f64::from(config.crease_angle_deg).to_radians().cos(),
            );
        }
        drop(ordered);
        builder.finish(leaves, workers)
    }

    pub fn meshlets(&self) -> &[Meshlet] {
        &self.meshlets
    }

    pub fn nodes(&self) -> &[LodNode] {
        &self.nodes
    }

    pub fn roots(&self) -> &[usize] {
        &self.roots
    }

    /// The initial leaf meshlets occupy the contiguous range 0..leaf_count.
    pub fn leaf_count(&self) -> usize {
        self.leaf_count
    }

    fn gather(&self, index: usize, output: &mut Vec<Triangle>) {
        let node = &self.nodes[index];
        if node.meshlets.is_empty() {
            for &child in &node.children {
                self.gather(child, output);
            }
        } else {
            for cluster in &self.meshlets[node.meshlets.clone()] {
                output.extend(cluster.global_triangles());
            }
        }
    }

    /// No visibility culling: this cut always covers the entire mesh.
    pub fn select_lod(&self, view: LodView) -> Result<Vec<usize>> {
        self.select(view, None, false)
    }

    /// Cull against the six clip planes of a wgpu-style mesh-to-clip matrix
    /// (-w..w for X/Y, 0..w for depth). Only enable cone culling for
    /// one-sided, consistently wound source geometry.
    pub fn select_visible(
        &self,
        view: LodView,
        mesh_to_clip: Mat4,
        cull_backfaces: bool,
    ) -> Result<Vec<usize>> {
        check(
            mesh_to_clip.is_finite() && mesh_to_clip.inverse().is_finite(),
            "invalid meshlet projection",
        )?;
        let [x, y, z, w] = mesh_to_clip
            .transpose()
            .to_cols_array_2d()
            .map(|row| DVec4::from_array(row.map(f64::from)));
        let mut planes = [w + x, w - x, w + y, w - y, z, w - z];
        for plane in &mut planes {
            let magnitude = plane.truncate().length();
            // Infinite-far perspective has a nonnegative constant far plane.
            if magnitude > 0. {
                *plane /= magnitude;
            }
        }
        self.select(view, Some(planes), cull_backfaces)
    }

    fn select(&self, view: LodView, planes: Option<[DVec4; 6]>, cull: bool) -> Result<Vec<usize>> {
        let focal = view.focal_length()?;
        let inside = |sphere: BoundingSphere| {
            let center = sphere.center.as_dvec3().extend(1.);
            planes.as_ref().is_none_or(|planes| {
                planes
                    .iter()
                    .all(|p| p.dot(center) >= -f64::from(sphere.radius))
            })
        };
        let mut stack: Vec<_> = self.roots.iter().copied().rev().collect();
        let mut cut = vec![];
        while let Some(id) = stack.pop() {
            let node = &self.nodes[id];
            if !inside(node.sphere) {
                continue;
            }
            let near = node.sphere.center.as_dvec3().distance(view.eye.as_dvec3())
                - f64::from(node.sphere.radius);
            let fits = near > 0.
                && view.max_error_px > 0.
                && f64::from(node.error_m) * focal <= near * f64::from(view.max_error_px);
            if node.children.is_empty() || (!node.meshlets.is_empty() && fits) {
                for i in node.meshlets.clone() {
                    let cluster = &self.meshlets[i];
                    if inside(cluster.sphere) && !(cull && cluster.back_facing(view.eye)) {
                        cut.push(i);
                    }
                }
            } else {
                stack.extend(node.children.iter().rev().copied());
            }
        }
        Ok(cut)
    }

    /// Expand a selected cut (or its visible subset) with the *original*
    /// source attributes. Rendering directly from the IDs avoids this copy.
    pub fn materialize(&self, source: &Mesh, ids: &[usize]) -> Result<Mesh> {
        let n = self.source_vertices;
        check(
            source.positions.len() == n
                && (source.uvs.is_empty() || source.uvs.len() == n)
                && (source.normals.is_empty() || source.normals.len() == n)
                && ids.len() <= self.meshlets.len(),
            "incompatible meshlet selection or source attributes",
        )?;
        let mut result = Mesh::default();
        let mut inverse = vec![NONE; n];
        let mut visited = vec![false; self.meshlets.len()];
        for &i in ids {
            check(
                i < visited.len() && !visited[i],
                "invalid or duplicate meshlet ID",
            )?;
            visited[i] = true;
            for t in self.meshlets[i].global_triangles() {
                let face = t.map(|v| {
                    let id = v as usize;
                    if inverse[id] == NONE {
                        inverse[id] = result.positions.len() as u32;
                        result.positions.push(source.positions[id]);
                        if !source.uvs.is_empty() {
                            result.uvs.push(source.uvs[id]);
                        }
                        if !source.normals.is_empty() {
                            result.normals.push(source.normals[id]);
                        }
                    }
                    inverse[id]
                });
                result.faces.push(face.to_vec());
            }
        }
        Ok(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn morton_spread_keeps_all_twenty_one_bits() {
        for bit in 0..21 {
            assert_eq!(spread(1 << bit), 1 << (3 * bit));
        }
        assert_eq!(spread(0x1f_ffff), 0x1249_2492_4924_9249);
    }
}
