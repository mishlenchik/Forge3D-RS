//! CPU extraction validates the original mesh and the selected hierarchy
//! cut independently. GPU consumers can still use the cluster IDs directly.
use super::{Bounds, MeshletHierarchy, MAX_ELEMENTS, NONE};
use crate::check;
use forge_core::{Mesh, Result};
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};

/// This fingerprint only guards against accidentally mixing revisions within
/// a process. It is neither a security digest nor a persistent asset ID.
/// Caller-supplied indices and numeric attributes are validated separately.
pub(super) fn inspect(mesh: &Mesh) -> Result<(usize, Bounds, u64)> {
    let n = mesh.positions.len();
    check(
        (3..=MAX_ELEMENTS).contains(&n)
            && (1..=MAX_ELEMENTS).contains(&mesh.faces.len())
            && (mesh.uvs.is_empty() || mesh.uvs.len() == n)
            && (mesh.normals.is_empty() || mesh.normals.len() == n),
        "invalid meshlet vertex attributes or mesh size",
    )?;
    let mut key = DefaultHasher::new();
    [n, mesh.uvs.len(), mesh.normals.len(), mesh.faces.len()].hash(&mut key);
    for &v in &mesh.positions {
        check(v.is_finite(), "nonfinite meshlet position")?;
        v.to_array().map(f32::to_bits).hash(&mut key);
    }
    for &uv in &mesh.uvs {
        check(uv.is_finite(), "nonfinite meshlet UV")?;
        uv.to_array().map(f32::to_bits).hash(&mut key);
    }
    for &v in &mesh.normals {
        check(v.is_finite(), "nonfinite meshlet normal")?;
        v.to_array().map(f32::to_bits).hash(&mut key);
    }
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
        face.hash(&mut key);
    }
    Ok((count, bounds, key.finish()))
}

/// A reusable CPU extractor. Immutable borrows prevent the source or tree
/// from changing between calls. Scratch storage belongs to this instance;
/// selectors and other simultaneous views keep no mutable global state.
pub struct MeshletMaterializer<'a> {
    tree: &'a MeshletHierarchy,
    mesh: &'a Mesh,
    inverse: Vec<u32>,
    selected: Vec<bool>,
    active: Vec<bool>,
}

impl MeshletHierarchy {
    /// Validate the source once for a sequence of CPU cuts. Rebuild the
    /// hierarchy after edits to geometry, UV seams or normal attributes.
    pub fn materializer<'a>(&'a self, source: &'a Mesh) -> Result<MeshletMaterializer<'a>> {
        check(
            source.positions.len() == self.source_vertices
                && inspect(source)?.2 == self.source_stamp,
            "meshlet source changed; rebuild the hierarchy after editing the mesh",
        )?;
        Ok(MeshletMaterializer {
            tree: self,
            mesh: source,
            inverse: vec![],
            selected: vec![false; self.meshlets.len()],
            active: vec![false; self.nodes.len()],
        })
    }

    /// Expand a selected cut (or a visible subset) with original attributes.
    /// For repeated expansion use [Self::materializer] to amortize validation.
    /// Drawing cluster IDs directly avoids copying the geometry.
    pub fn materialize(&self, source: &Mesh, ids: &[usize]) -> Result<Mesh> {
        self.materializer(source)?.materialize(ids)
    }
}

impl MeshletMaterializer<'_> {
    fn validate_cut(&mut self, ids: &[usize]) -> Result<usize> {
        check(ids.len() <= self.selected.len(), "too many meshlet IDs")?;
        self.selected.fill(false);
        let mut count = 0;
        for &i in ids {
            check(
                i < self.selected.len() && !self.selected[i],
                "invalid or duplicate meshlet ID",
            )?;
            self.selected[i] = true;
            count += self.tree.meshlets[i].triangles.len();
        }
        // Nodes are stored children first. Mark each occupied subtree once;
        // never draw a replacement patch together with the detail it replaced.
        for (i, node) in self.tree.nodes.iter().enumerate() {
            let here = node.meshlets.clone().any(|id| self.selected[id]);
            let below = node.children.iter().any(|&child| self.active[child]);
            check(
                !(here && below),
                "overlapping meshlet levels; select a replacement or its descendants, not both",
            )?;
            self.active[i] = here || below;
        }
        check(count <= MAX_ELEMENTS, "meshlet cut exceeds triangle limit")?;
        Ok(count)
    }

    /// An error (including a duplicate or overlapping LOD) leaves the
    /// extractor reusable. Empty visibility is a valid empty mesh.
    pub fn materialize(&mut self, ids: &[usize]) -> Result<Mesh> {
        if ids.is_empty() {
            return Ok(Mesh::default());
        }
        let count = self.validate_cut(ids)?;
        self.inverse.resize(self.tree.source_vertices, NONE);
        let vertices = (count * 3).min(self.tree.source_vertices);
        let mut result = Mesh {
            positions: Vec::with_capacity(vertices),
            faces: Vec::with_capacity(count),
            ..Default::default()
        };
        for &i in ids {
            for t in self.tree.meshlets[i].global_triangles() {
                let face = t.map(|v| {
                    let id = v as usize;
                    if self.inverse[id] == NONE {
                        self.inverse[id] = result.positions.len() as u32;
                        result.positions.push(self.mesh.positions[id]);
                        if !self.mesh.uvs.is_empty() {
                            result.uvs.push(self.mesh.uvs[id]);
                        }
                        if !self.mesh.normals.is_empty() {
                            result.normals.push(self.mesh.normals[id]);
                        }
                    }
                    self.inverse[id]
                });
                result.faces.push(face.to_vec());
            }
        }
        // Clear only the touched cells. A distant view need not walk all
        // eight million possible source vertices to reuse the index map.
        for &i in ids {
            for &v in &self.tree.meshlets[i].vertices {
                self.inverse[v as usize] = NONE;
            }
        }
        Ok(result)
    }
}
