//! Read-only maps for ordinary multi-material GLBs. These do not constitute
//! a shared editable paint atlas: an override on one part must never affect
//! another part that happens to have UVs in the same numeric range.
use super::{error, rgba_image_any, AnimatedGlb, BakedPbr, HashSet, Result};
use std::{collections::BTreeMap, sync::Arc};

pub type ViewportMaterials = BTreeMap<String, Arc<BakedPbr>>;
const MAX_BYTES: usize = 128 * 1024 * 1024;
const MAX_BINDINGS: usize = 512;

fn embedded(info: gltf::texture::Info<'_>) -> Option<usize> {
    let source = info.texture().source();
    if info.tex_coord() != 0
        || !matches!(
            source.source(),
            gltf::image::Source::View {
                mime_type: "image/png",
                ..
            }
        )
    {
        return None;
    }
    Some(source.index())
}

impl AnimatedGlb {
    /// The viewer supports embedded, UV0 PNGs. Never resolve filenames or
    /// URLs from a GLB. Skip unsupported formats just like an untextured part.
    pub fn has_viewport_textures(&self) -> bool {
        self.doc.materials().any(|m| {
            m.pbr_metallic_roughness()
                .base_color_texture()
                .and_then(embedded)
                .is_some()
        })
    }

    /// Decode each distinct image pair once, outside the scrub/render loop.
    /// Keys match the stable node/primitive identifiers from decode_frame.
    pub fn viewport_materials(&self) -> Result<ViewportMaterials> {
        let mut materials = ViewportMaterials::new();
        let mut cache = BTreeMap::<(usize, Option<usize>), Arc<BakedPbr>>::new();
        let mut used = 0usize;
        let scene = self
            .doc
            .default_scene()
            .or_else(|| self.doc.scenes().next())
            .ok_or_else(|| error("GLB lacks a scene"))?;
        let mut visited = HashSet::new();
        let mut pending: Vec<_> = scene.nodes().collect();
        while let Some(node) = pending.pop() {
            if !visited.insert(node.index()) {
                return Err(error("repeated node in material preview"));
            }
            pending.extend(node.children());
            let Some(mesh) = node.mesh() else { continue };
            for primitive in mesh.primitives() {
                if primitive.get(&gltf::Semantic::TexCoords(0)).is_none() {
                    continue;
                }
                let m = primitive.material();
                let pbr = m.pbr_metallic_roughness();
                let Some(color) = pbr.base_color_texture().and_then(embedded) else {
                    continue;
                };
                let orm = pbr.metallic_roughness_texture().and_then(embedded);
                let key = (color, orm);
                let map = if let Some(existing) = cache.get(&key) {
                    Arc::clone(existing)
                } else {
                    if cache.len() >= MAX_BINDINGS {
                        return Err(error("too many viewport material textures"));
                    }
                    let mut decode = |id| {
                        let image = rgba_image_any(&self.doc, &self.buffers[0], id)?;
                        used += image.2.len();
                        if used > MAX_BYTES {
                            return Err(error("viewport material textures exceed 128 MiB"));
                        }
                        Ok(image)
                    };
                    let (width, height, base_color) = decode(color)?;
                    let metallic_roughness = if let Some(id) = orm {
                        let (w, h, bytes) = decode(id)?;
                        // Nonmatching external PBR maps are not UV-aligned to
                        // this chart; keep its authored scalar factors instead.
                        if (w, h) == (width, height) {
                            bytes
                        } else {
                            Vec::new()
                        }
                    } else {
                        Vec::new()
                    };
                    let maps = Arc::new(BakedPbr {
                        width,
                        height,
                        base_color,
                        metallic_roughness,
                        ..Default::default()
                    });
                    cache.insert(key, Arc::clone(&maps));
                    maps
                };
                materials.insert(format!("node-{}-{}", node.index(), primitive.index()), map);
            }
        }
        Ok(materials)
    }
}
