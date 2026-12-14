//! Bake the actual authored surface onto independent, padded triangle charts.
//! No extra wall polygons; every previewer sees ordinary glTF PBR textures.
use crate::{error, gltf_format::Binary, read_limited};
use forge_core::*;
use forge_render::stage7::{DevicePolicy, GraphProgram, Hdri};
use serde_json::{json, Value};
use std::path::Path;

#[derive(Default)]
pub(crate) struct Maps {
    pub images: Vec<Value>,
    pub textures: Vec<Value>,
}

impl Maps {
    fn push(&mut self, bin: &mut Binary, side: usize, rgb: &[u8]) -> Result<Value> {
        let mut data = Vec::new();
        {
            let mut e = png::Encoder::new(&mut data, side as u32, side as u32);
            e.set_color(png::ColorType::Rgb);
            e.set_depth(png::BitDepth::Eight);
            let mut w = e.write_header().map_err(|e| error(e.to_string()))?;
            w.write_image_data(rgb).map_err(|e| error(e.to_string()))?;
        }
        let i = self.images.len();
        self.images
            .push(json!({"mimeType":"image/png","bufferView":bin.embedded_image(data)?}));
        self.textures.push(json!({"source":i,"sampler":0}));
        Ok(json!({"index":i}))
    }
    pub fn finish(self, doc: &mut Value) {
        if !self.images.is_empty() {
            doc["images"] = json!(self.images);
            doc["textures"] = json!(self.textures);
            doc["samplers"] =
                json!([{"magFilter":9729,"minFilter":9729,"wrapS":33071,"wrapT":33071}]);
        }
    }

    pub fn bake(
        &mut self,
        bin: &mut Binary,
        scene: &Scene,
        part: &Part,
        material: &mut Value,
    ) -> Result<Option<Mesh>> {
        let graph = scene.shader_for(part);
        let mut decals = Vec::new();
        for d in scene.decals.iter().filter(|d| d.target == part.id) {
            if d.face == DecalFace::Uv && part.mesh.uvs.len() != part.mesh.positions.len() {
                return Err(error("UV decal requires a complete UV channel"));
            }
            let image = d
                .image
                .as_deref()
                .map(|s| DecalImage::from_png(&read_limited(Path::new(s))?))
                .transpose()?;
            decals.push((d, image));
        }
        if graph.is_none() && decals.is_empty() {
            return Ok(None);
        }
        let program = graph
            .map(|g| {
                let mut hdr = Hdri::studio();
                hdr.key.clone_from(&g.world.hdri_key);
                GraphProgram::new(g.clone(), hdr, DevicePolicy::Cpu)
            })
            .transpose()?;
        let src = &part.mesh;
        let bounds = src
            .bounds()
            .ok_or_else(|| error("missing bounds for material bake"))?;
        let world = scene.world_matrix(&part.id)?;
        let normal_matrix = world.inverse().transpose();
        let n = src.triangle_count();
        let cols = (n as f64).sqrt().ceil() as usize;
        if !(1..=256).contains(&cols) {
            return Err(error("surface bake needs 1..65536 triangles per part"));
        }
        let side =
            if decals.is_empty() { 256usize } else { 1024 }.max((cols * 8).next_power_of_two());
        let tile = side / cols;
        let mut base = vec![0u8; side * side * 3];
        let mut mr = vec![0u8; base.len()];
        let mut mesh = Mesh::default();
        for (i, tri) in src.triangles().enumerate() {
            let [a, b, c] = tri.map(|j| src.positions[j as usize]);
            let face = (b - a).cross(c - a).normalize_or_zero();
            let normal = normal_matrix.transform_vector3(face).normalize_or_zero();
            let x0 = i % cols * tile;
            let y0 = i / cols * tile;
            let inset = 1.5;
            let size = tile as f32 - 2. * inset;
            let origin = Vec2::new(x0 as f32 + inset, y0 as f32 + inset);
            let start = mesh.positions.len() as u32;
            mesh.faces.push(vec![start, start + 1, start + 2]);
            for (idx, p) in tri.into_iter().zip([Vec2::ZERO, Vec2::X, Vec2::Y]) {
                mesh.positions.push(src.positions[idx as usize]);
                if !src.normals.is_empty() {
                    mesh.normals.push(src.normals[idx as usize]);
                }
                mesh.uvs.push((origin + p * size) / side as f32);
            }
            for y in 0..tile {
                for x in 0..tile {
                    let mut q = ((Vec2::new(x as f32, y as f32) + Vec2::splat(0.5 - inset)) / size)
                        .max(Vec2::ZERO);
                    q /= q.element_sum().max(1.);
                    let at = a + (b - a) * q.x + (c - a) * q.y;
                    let uv = (!src.uvs.is_empty()).then(|| {
                        let [u, v, w] = tri.map(|j| src.uvs[j as usize]);
                        u + (v - u) * q.x + (w - u) * q.y
                    });
                    let shaded = program.as_ref().map(|p| {
                        p.evaluate_material(&part.material, world.transform_point3(at), normal, 0.)
                    });
                    let m = shaded.as_ref().unwrap_or(&part.material);
                    let mut rgb =
                        Vec3::from_array([m.base_color[0], m.base_color[1], m.base_color[2]]);
                    for (decal, image) in &decals {
                        if let Some(coord) = forge_geom::decal_uv(decal, bounds, at, face, uv) {
                            let [r, g, b, alpha] =
                                forge_geom::decal_sample(decal, coord, image.as_ref());
                            rgb = rgb.lerp(Vec3::new(r, g, b), alpha);
                        }
                    }
                    let offset = ((y + y0) * side + x + x0) * 3;
                    base[offset..offset + 3].copy_from_slice(&rgb.to_array().map(srgb));
                    mr[offset..offset + 3].copy_from_slice(&[
                        255,
                        byte(m.roughness),
                        byte(m.metallic),
                    ]);
                }
            }
        }
        let pbr = &mut material["pbrMetallicRoughness"];
        pbr["baseColorFactor"] = json!([1., 1., 1., part.material.base_color[3].clamp(0., 1.)]);
        pbr["baseColorTexture"] = self.push(bin, side, &base)?;
        if let Some(g) = graph {
            pbr["roughnessFactor"] = json!(1.);
            pbr["metallicFactor"] = json!(1.);
            pbr["metallicRoughnessTexture"] = self.push(bin, side, &mr)?;
            material["extras"]["forgeShaderGraph"] = json!(g);
        }
        Ok(Some(mesh))
    }
}
fn byte(v: f32) -> u8 {
    (v.clamp(0., 1.) * 255.).round() as u8
}
fn srgb(v: f32) -> u8 {
    byte(if v <= 0.0031308 {
        12.92 * v
    } else {
        1.055 * v.powf(1. / 2.4) - 0.055
    })
}

pub fn lights(scene: &Scene, nodes: &mut Vec<Value>, roots: &mut Vec<usize>, doc: &mut Value) {
    let mut lights = vec![];
    for (idx, l) in scene.lights.iter().enumerate() {
        // KHR_lights_punctual colors are bounded. Preserve HDR radiance in intensity.
        let energy = l.color.into_iter().fold(1.0, f32::max);
        let mut light = json!({"type":l.kind,"name":l.name,"color":l.color.map(|c|c/energy),"intensity":f64::from(l.intensity)*f64::from(energy),
            "extras":{"radius":l.radius,"softShadows":l.soft_shadows}});
        if l.kind != LightKind::Directional && l.range > 0. {
            light["range"] = json!(l.range);
        }
        if l.kind == LightKind::Spot {
            light["spot"] = json!({"innerConeAngle":l.inner_cone_deg.to_radians(),"outerConeAngle":f64::from(l.outer_cone_deg).to_radians()});
        }
        lights.push(light);
        let rot = if l.kind == LightKind::Point {
            Quat::IDENTITY
        } else {
            Quat::from_rotation_arc(Vec3::NEG_Z, l.direction.normalize()).normalize()
        };
        roots.push(nodes.len());
        nodes.push(json!({"name":l.name,"translation":l.position,"rotation":rot,"extensions":{"KHR_lights_punctual":{"light":idx}}}));
    }
    doc["extensions"]["KHR_lights_punctual"] = json!({"lights":lights});
}
