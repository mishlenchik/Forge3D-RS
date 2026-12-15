//! Editable GLB archive: stock glTF scene/accessor/skin/animation data remains authoritative.
//! Forge curve and layer metadata augments, rather than replaces, interoperable animation/maps.
mod materials;
use crate::{
    baked::{append_baked_maps, encode_png, rgba_len, validate_baked},
    error,
    gltf_format::{pack_glb, Binary},
    read_limited,
    textured::{
        decode_frame, pose_locals, rgba_image_any, FrameMaps, TexturedPbrGlb, TexturedPbrPose,
    },
    MAX_BYTES,
};
use forge_core::{AuthoredCurveClip, BakedPbr, PaintLayer3D, PaintLayerBlend, Result, Scene};
pub use materials::ViewportMaterials;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::{collections::HashSet, path::Path};

#[derive(Debug, Clone, PartialEq)]
pub struct AnimatedClipInfo {
    pub name: String,
    pub start_seconds: f32,
    pub end_seconds: f32,
    pub channels: usize,
    /// Exact sum of source time accessor lengths over distinct animation samplers.
    pub key_count: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct PaintLayerImage {
    pub layer: PaintLayer3D,
    /// Straight RGBA8, sRGB color and linear alpha (the native painter's output).
    pub rgba: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct EditablePaint {
    pub width: u32,
    pub height: u32,
    pub base_rgba: Vec<u8>,
    pub layers: Vec<PaintLayerImage>,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
struct LayerRef {
    layer: PaintLayer3D,
    image: usize,
}
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
struct PaintRefs {
    base_image: usize,
    layers: Vec<LayerRef>,
}

pub struct AnimatedGlb {
    pub(crate) doc: gltf::Document,
    pub(crate) raw: Value,
    pub(crate) buffers: [Vec<u8>; 1],
    preview_pose: Option<TexturedPbrPose>,
    clips: Vec<AnimatedClipInfo>,
    authored: Vec<AuthoredCurveClip>,
}

fn require_glb(path: &Path) -> Result<()> {
    if path
        .extension()
        .and_then(|v| v.to_str())
        .is_none_or(|v| !v.eq_ignore_ascii_case("glb"))
    {
        return Err(error("expected a .glb asset"));
    }
    Ok(())
}

pub fn import_animated_glb(path: &Path) -> Result<AnimatedGlb> {
    require_glb(path)?;
    decode_animated_glb(&read_limited(path)?)
}

pub fn decode_animated_glb(bytes: &[u8]) -> Result<AnimatedGlb> {
    if bytes.len() as u64 > MAX_BYTES || bytes.get(..4) != Some(b"glTF") {
        return Err(error("expected GLB no larger than 256 MiB"));
    }
    let header = bytes
        .get(12..20)
        .ok_or_else(|| error("incomplete GLB JSON chunk"))?;
    let json_len = u32::from_le_bytes(header[..4].try_into().unwrap()) as usize;
    let end = 20usize
        .checked_add(json_len)
        .filter(|v| *v <= bytes.len())
        .ok_or_else(|| error("invalid GLB JSON bounds"))?;
    let raw =
        serde_json::from_slice(&bytes[20..end]).map_err(|e| error(format!("GLB JSON: {e}")))?;
    let parsed = gltf::Gltf::from_slice(bytes).map_err(|e| error(format!("invalid GLB: {e}")))?;
    let bin = parsed.blob.unwrap_or_default();
    AnimatedGlb::new(parsed.document, raw, bin)
}

pub fn export_animated_glb(asset: &AnimatedGlb, path: &Path) -> Result<()> {
    require_glb(path)?;
    std::fs::write(path, asset.encode()?)?;
    Ok(())
}

impl AnimatedGlb {
    fn new(doc: gltf::Document, raw: Value, bin: Vec<u8>) -> Result<Self> {
        if doc.buffers().count() > 1
            || doc
                .buffers()
                .any(|b| !matches!(b.source(), gltf::buffer::Source::Bin) || b.length() > bin.len())
            || doc
                .images()
                .any(|img| matches!(img.source(), gltf::image::Source::Uri { .. }))
        {
            return Err(error(
                "animated GLB must be self-contained (one BIN buffer and embedded image views)",
            ));
        }
        let mut clips = Vec::new();
        for a in doc.animations() {
            let mut start = f32::INFINITY;
            let mut end = 0_f32;
            let mut channels = 0;
            let mut inputs = HashSet::new();
            let mut key_count = 0usize;
            for c in a.channels() {
                let sampler = c.sampler();
                if inputs.insert(sampler.index()) {
                    key_count = key_count
                        .checked_add(sampler.input().count())
                        .ok_or_else(|| error("animation key count overflow"))?;
                    if key_count > 1_000_000 {
                        return Err(error("animation key budget exceeded"));
                    }
                }
                let reader = c.reader(|_| Some(bin.as_slice()));
                let times = reader
                    .read_inputs()
                    .ok_or_else(|| error("missing animation key times"))?;
                let mut prev = None;
                for t in times {
                    if !t.is_finite() || t < 0. || prev.is_some_and(|p| t <= p) {
                        return Err(error("invalid animation key times"));
                    }
                    start = start.min(t);
                    end = end.max(t);
                    prev = Some(t);
                }
                if prev.is_none() {
                    return Err(error("empty animation sampler"));
                }
                channels += 1;
            }
            if channels == 0 {
                return Err(error("empty animation"));
            }
            let name = a.name().filter(|n| !n.is_empty()).unwrap_or("Animation");
            let name = if doc.animations().filter(|x| x.name() == a.name()).count() == 1
                && a.name().is_some()
            {
                name.to_owned()
            } else {
                // Numeric node/channel identity in the native document is still unchanged.
                format!("{} [animation #{}]", name, a.index())
            };
            clips.push(AnimatedClipInfo {
                name,
                start_seconds: start,
                end_seconds: end,
                channels,
                key_count,
            });
        }
        let preview_pose = parse_opt(&raw["extras"]["forge3d"]["previewPose"])?;
        let authored = parse_opt(&raw["extras"]["forge3d"]["authoredCurves"])?.unwrap_or_default();
        Ok(Self {
            doc,
            raw,
            buffers: [bin],
            clips,
            preview_pose,
            authored,
        })
    }
    pub fn clips(&self) -> &[AnimatedClipInfo] {
        &self.clips
    }
    pub fn authored_curves(&self) -> &[AuthoredCurveClip] {
        &self.authored
    }
    pub fn preview_pose(&self) -> Option<&TexturedPbrPose> {
        self.preview_pose.as_ref()
    }
    pub fn joint_count(&self) -> usize {
        self.doc
            .skins()
            .flat_map(|s| s.joints())
            .map(|n| n.index())
            .collect::<HashSet<_>>()
            .len()
    }
    /// Editable rotation/skin projection for geometry operators. The archive
    /// itself retains all native animation properties, not just bone rotations.
    pub fn scene_and_rig(&self) -> Result<(Scene, Option<forge_core::RigDocument>)> {
        crate::rig_import::scene_and_rig(&self.doc, &self.buffers[0], &self.clips)
    }

    /// Add an exact editable curve clip together with portable stock glTF
    /// channels. Mixed/Bezier/procedural tracks are sampled at 120 Hz plus
    /// exact author keys; a wholly stepped channel stays glTF STEP.
    pub fn add_authored_clip(&mut self, clip: AuthoredCurveClip) -> Result<()> {
        let mut raw = self.raw.clone();
        let mut bin = Binary::from_archive(&raw, self.buffers[0].clone())?;
        crate::rig_import::append_authored_clip(&self.doc, &mut raw, &mut bin, &clip)?;
        let mut clips = self.authored.clone();
        clips.push(clip);
        raw["extras"]["forge3d"]["authoredCurves"] = json!(clips);
        self.commit(raw, bin)
    }
    pub fn encode(&self) -> Result<Vec<u8>> {
        let binary = Binary::from_blob(self.buffers[0].clone());
        pack_glb(&self.raw, binary)
    }

    pub fn render_frame(&self, pose: Option<&TexturedPbrPose>) -> Result<TexturedPbrGlb> {
        let local = self.sample_pose(pose)?;
        let (mut result, maps) = decode_frame(
            &self.doc,
            &self.raw,
            &self.buffers,
            pose,
            Some(&local),
            FrameMaps::Required,
        )?;
        result.baked = maps.ok_or_else(|| error("GLB needs a shared embedded atlas"))?;
        result.pose = pose.cloned();
        Ok(result)
    }
    /// Viewport geometry path; no PNG decode or map clone on each scrubbing tick.
    pub fn viewport_frame(
        &self,
        pose: Option<&TexturedPbrPose>,
    ) -> Result<(Scene, Vec<Vec<[f32; 4]>>)> {
        let local = self.sample_pose(pose)?;
        let (frame, _) = decode_frame(
            &self.doc,
            &self.raw,
            &self.buffers,
            pose,
            Some(&local),
            FrameMaps::Geometry,
        )?;
        Ok((frame.scene, frame.tangents))
    }
    pub fn viewport_atlas(&self) -> Result<Option<BakedPbr>> {
        if !self
            .doc
            .materials()
            .any(|m| m.pbr_metallic_roughness().base_color_texture().is_some())
        {
            return Ok(None);
        }
        let (_, atlas) = decode_frame(
            &self.doc,
            &self.raw,
            &self.buffers,
            None,
            None,
            FrameMaps::Optional,
        )?;
        Ok(atlas)
    }
    pub(crate) fn sample_pose(
        &self,
        pose: Option<&TexturedPbrPose>,
    ) -> Result<Vec<forge_core::Mat4>> {
        let animation = pose
            .map(|p| {
                self.clips
                    .iter()
                    .position(|c| c.name == p.clip)
                    .ok_or_else(|| error("animation clip not found"))
            })
            .transpose()?;
        pose_locals(
            &self.doc,
            animation.zip(pose).map(|(idx, p)| (idx, p.time_seconds)),
            &self.buffers[0],
        )
    }

    /// Recover independently visible layers. Composite stock albedo is usable by
    /// any glTF viewer, without reading this optional Forge-specific metadata.
    pub fn paint_layers(&self) -> Result<Option<EditablePaint>> {
        let Some(r) = parse_opt::<PaintRefs>(&self.raw["extras"]["forge3d"]["paintLayers"])? else {
            return Ok(None);
        };
        let (width, height, base_rgba) = rgba_image_any(&self.doc, &self.buffers[0], r.base_image)?;
        let total = rgba_len(width, height)?
            .checked_mul(1 + r.layers.len())
            .ok_or_else(|| error("paint data overflow"))?;
        if total > MAX_BYTES as usize || r.layers.len() > 12 {
            return Err(error("paint data budget exceeded"));
        }
        let mut layers = Vec::new();
        let mut seen = HashSet::new();
        for e in r.layers {
            validate_layer(&e.layer, &mut seen)?;
            let (w, h, rgba) = rgba_image_any(&self.doc, &self.buffers[0], e.image)?;
            if (w, h) != (width, height) {
                return Err(error("paint layer size mismatch"));
            }
            layers.push(PaintLayerImage {
                layer: e.layer,
                rgba,
            });
        }
        Ok(Some(EditablePaint {
            width,
            height,
            base_rgba,
            layers,
        }))
    }

    /// Rebind a shared atlas on the visible mesh(es), keeping glTF transforms,
    /// animation samplers and skin weights intact. Updates are transactional.
    pub fn set_paint_layers(
        &mut self,
        base_rgba: Vec<u8>,
        layers: Vec<PaintLayerImage>,
        painted: &BakedPbr,
    ) -> Result<()> {
        validate_baked(painted)?;
        let expected = rgba_len(painted.width, painted.height)?;
        if base_rgba.len() != expected
            || painted.base_color.len() != expected
            || layers.len() > 12
            || expected
                .checked_mul(layers.len() + 1)
                .is_none_or(|n| n > MAX_BYTES as usize)
        {
            return Err(error("invalid editable base coat or paint layer budget"));
        }
        let mut seen = HashSet::new();
        for l in &layers {
            validate_layer(&l.layer, &mut seen)?;
            if l.rgba.len() != expected {
                return Err(error("invalid editable paint layer dimensions"));
            }
        }
        let mut doc = self.raw.clone();
        let mut bin = Binary::from_archive(&doc, self.buffers[0].clone())?;
        let bindings = append_baked_maps(&mut bin, &mut doc, painted)?;
        let materials = ensure_array(&mut doc["materials"])?;
        if materials.is_empty() {
            materials.push(json!({}));
        }
        for mat in materials {
            bindings.apply(mat);
        }
        for p in ensure_array(&mut doc["meshes"])?
            .iter_mut()
            .flat_map(|m| m["primitives"].as_array_mut().into_iter().flatten())
        {
            if p.get("material").is_none() {
                p["material"] = json!(0);
            }
        }
        let base_image = append_layer_png(
            &mut bin,
            &mut doc,
            &base_rgba,
            painted.width,
            painted.height,
            "Original base coat",
        )?;
        let mut refs = Vec::new();
        for l in layers {
            let image = append_layer_png(
                &mut bin,
                &mut doc,
                &l.rgba,
                painted.width,
                painted.height,
                &l.layer.id,
            )?;
            refs.push(LayerRef {
                layer: l.layer,
                image,
            });
        }
        doc["extras"]["forge3d"]["paintLayers"] = json!(PaintRefs {
            base_image,
            layers: refs
        });
        self.commit(doc, bin)
    }
    fn commit(&mut self, mut raw: Value, mut bin: Binary) -> Result<()> {
        bin.attach_buffer(&mut raw)?;
        let bytes = pack_glb(&raw, bin)?;
        *self = decode_animated_glb(&bytes)?;
        Ok(())
    }
}

pub(crate) fn parse_opt<T: serde::de::DeserializeOwned>(x: &Value) -> Result<Option<T>> {
    if x.is_null() {
        return Ok(None);
    }
    serde_json::from_value(x.clone())
        .map(Some)
        .map_err(|e| error(format!("invalid Forge3D GLB extras: {e}")))
}
pub(crate) fn ensure_array(x: &mut Value) -> Result<&mut Vec<Value>> {
    if x.is_null() {
        *x = json!([]);
    }
    x.as_array_mut().ok_or_else(|| error("invalid GLB array"))
}
fn validate_layer(l: &PaintLayer3D, seen: &mut HashSet<String>) -> Result<()> {
    if l.id.trim().is_empty()
        || l.id.len() > 128
        || !seen.insert(l.id.clone())
        || !(0.0..=1.0).contains(&l.opacity)
    {
        return Err(error(
            "paint layers need unique IDs and finite opacity in 0..=1",
        ));
    }
    Ok(())
}
fn append_layer_png(
    bin: &mut Binary,
    doc: &mut Value,
    rgba: &[u8],
    w: u32,
    h: u32,
    name: &str,
) -> Result<usize> {
    let view = bin.embedded_image(encode_png(w, h, rgba, true)?)?;
    let imgs = ensure_array(&mut doc["images"])?;
    let n = imgs.len();
    imgs.push(json!({"name":name,"mimeType":"image/png","bufferView":view}));
    Ok(n)
}

/// Blend in linear light and output straight sRGB. Layer RGB is unassociated,
/// so transparent texels cannot contaminate visible colors.
pub fn composite_paint_layers(
    paint: &EditablePaint,
    visibility: Option<&[bool]>,
) -> Result<Vec<u8>> {
    let expected = rgba_len(paint.width, paint.height)?;
    if paint.base_rgba.len() != expected
        || paint.layers.iter().any(|x| x.rgba.len() != expected)
        || visibility.is_some_and(|v| v.len() != paint.layers.len())
    {
        return Err(error("invalid editable paint dimensions"));
    }
    let linear = std::array::from_fn::<_, 256, _>(|u| {
        let s = u as f32 / 255.0;
        if s <= 0.04045 {
            s / 12.92
        } else {
            ((s + 0.055) / 1.055).powf(2.4)
        }
    });
    let to_srgb = |v: f32| {
        let v = v.clamp(0., 1.);
        let s = if v <= 0.0031308 {
            12.92 * v
        } else {
            1.055 * v.powf(1. / 2.4) - 0.055
        };
        (s * 255.).round() as u8
    };
    let active = paint
        .layers
        .iter()
        .enumerate()
        .filter(|(i, l)| visibility.map_or(l.layer.visible, |v| v[*i]))
        .map(|(_, l)| l)
        .collect::<Vec<_>>();
    let mut out = paint.base_rgba.clone();
    if active.is_empty() {
        return Ok(out);
    }
    for (i, p) in out.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        let mut c = [
            linear[p[0] as usize],
            linear[p[1] as usize],
            linear[p[2] as usize],
        ];
        let mut a = p[3] as f32 / 255.;
        for l in &active {
            let x = &l.rgba[4 * i..4 * i + 4];
            if x[3] == 0 {
                continue;
            }
            let w = x[3] as f32 / 255. * l.layer.opacity;
            let aa = w + a * (1. - w);
            if aa <= 0. {
                continue;
            }
            #[allow(clippy::needless_range_loop)]
            for k in 0..3 {
                let src = linear[x[k] as usize];
                let dst = c[k];
                let mixed = match l.layer.blend {
                    PaintLayerBlend::Normal => src,
                    PaintLayerBlend::Multiply => src * dst,
                    PaintLayerBlend::Screen => 1. - (1. - src) * (1. - dst),
                    PaintLayerBlend::Overlay if dst <= 0.5 => 2. * src * dst,
                    PaintLayerBlend::Overlay => 1. - 2. * (1. - src) * (1. - dst),
                    PaintLayerBlend::Add => (src + dst).min(1.),
                };
                c[k] = (w * ((1. - a) * src + a * mixed) + (1. - w) * a * dst) / aa;
            }
            a = aa;
        }
        for k in 0..3 {
            p[k] = to_srgb(c[k]);
        }
        p[3] = (a * 255.).round() as u8;
    }
    Ok(out)
}
