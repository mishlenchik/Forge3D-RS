//! Transactional projection shared by the MCP authority and local viewport.
//! Live layer 0 is the flattened, embedded color atlas. Bone IDs index skin 0.
use crate::{
    error,
    textured::{decode_frame, FrameMaps},
    AnimatedGlb, TexturedPbrPose,
};
use forge_core::*;
use std::{collections::BTreeMap, path::Path, sync::Arc};

pub struct LiveAsset {
    asset: Option<AnimatedGlb>,
    state: LiveSyncState,
    scene: Scene,
    tangents: Vec<Vec<[f32; 4]>>,
    atlas: Option<Arc<BakedPbr>>,
    bones: Vec<usize>,
    overrides: BTreeMap<usize, Transform>,
    parts: BTreeMap<usize, Transform>,
    time: Option<TexturedPbrPose>,
}
impl LiveAsset {
    pub fn open(path: &Path) -> Result<Self> {
        let asset = if crate::mode(path)? == "glb" {
            Some(crate::import_animated_glb(path)?)
        } else {
            None
        };
        let time = asset.as_ref().and_then(|a| {
            a.preview_pose().cloned().or_else(|| {
                a.clips().first().map(|c| TexturedPbrPose {
                    clip: c.name.clone(),
                    time_seconds: c.start_seconds,
                })
            })
        });
        let (scene, tangents, atlas, bones) = if let Some(a) = &asset {
            let (s, t) = a.viewport_frame(time.as_ref())?;
            let bones = a
                .doc
                .skins()
                .next()
                .map(|s| s.joints().map(|j| j.index()).collect())
                .unwrap_or_default();
            (s, t, a.viewport_atlas()?.map(Arc::new), bones)
        } else {
            (
                crate::evaluate_document_scene(&crate::import_document(path)?)?,
                Vec::new(),
                None,
                Vec::new(),
            )
        };
        Ok(Self {
            asset,
            state: LiveSyncState::new(LiveSceneId(1)),
            scene,
            tangents,
            atlas,
            bones,
            overrides: BTreeMap::new(),
            parts: BTreeMap::new(),
            time,
        })
    }
    /// Load static, per-primitive maps for the local viewport only. A
    /// read-only GLB material must never become a writable live paint layer.
    pub fn viewport_materials(&self) -> Result<crate::ViewportMaterials> {
        if self.atlas.is_none() {
            if let Some(asset) = &self.asset {
                return asset.viewport_materials();
            }
        }
        Ok(crate::ViewportMaterials::default())
    }
    pub fn scene(&self) -> &Scene {
        &self.scene
    }
    pub fn state(&self) -> &LiveSyncState {
        &self.state
    }
    pub fn bone_count(&self) -> usize {
        self.bones.len()
    }
    pub fn atlas_size(&self) -> Option<[u16; 2]> {
        self.atlas
            .as_ref()
            .map(|a| [a.width as u16, a.height as u16])
    }
    pub fn atlas(&self) -> Option<Arc<BakedPbr>> {
        self.atlas.clone()
    }
    pub fn tangents(&self) -> &[Vec<[f32; 4]>] {
        &self.tangents
    }
    pub fn clips(&self) -> &[crate::AnimatedClipInfo] {
        self.asset.as_ref().map(|a| a.clips()).unwrap_or_default()
    }
    pub fn time(&self) -> Option<&TexturedPbrPose> {
        self.time.as_ref()
    }
    fn resolve(&self, bone: LiveBoneId) -> Result<usize> {
        self.bones
            .get(bone.0 as usize)
            .copied()
            .ok_or_else(|| error("unknown live bone"))
    }
    pub fn local_pose(&self, bone: LiveBoneId) -> Result<Transform> {
        let node = self.resolve(bone)?;
        if let Some(p) = self.overrides.get(&node) {
            return Ok(*p);
        }
        let (scale, rotation, translation) = self
            .asset
            .as_ref()
            .ok_or_else(|| error("unrigged scene"))?
            .sample_pose(self.time.as_ref())?[node]
            .to_scale_rotation_translation();
        Ok(Transform {
            rotation_deg: None,
            scale,
            rotation,
            translation,
        })
    }
    fn resample(
        &mut self,
        time: Option<TexturedPbrPose>,
        overrides: BTreeMap<usize, Transform>,
    ) -> Result<()> {
        let asset = self
            .asset
            .as_ref()
            .ok_or_else(|| error("not an animated GLB"))?;
        let mut local = asset.sample_pose(time.as_ref())?;
        for (&id, p) in &overrides {
            local[id] = p.matrix()
        }
        let (mut next, _) = decode_frame(
            &asset.doc,
            &asset.raw,
            &asset.buffers,
            time.as_ref(),
            Some(&local),
            FrameMaps::Geometry,
        )?;
        for (&i, p) in &self.parts {
            next.scene
                .parts
                .get_mut(i)
                .ok_or_else(|| error("part disappeared"))?
                .transform = *p
        }
        self.scene = next.scene;
        self.tangents = next.tangents;
        self.overrides = overrides;
        self.time = time;
        Ok(())
    }
    pub fn scrub(&mut self, clip: usize, seconds: f32) -> Result<()> {
        let c = self
            .clips()
            .get(clip)
            .ok_or_else(|| error("unknown clip"))?;
        if !seconds.is_finite() {
            return Err(error("nonfinite time"));
        }
        self.resample(
            Some(TexturedPbrPose {
                clip: c.name.clone(),
                time_seconds: seconds.clamp(c.start_seconds, c.end_seconds),
            }),
            self.overrides.clone(),
        )
    }
    fn check_rect(&self, layer: LiveLayerId, rect: PaintRect) -> Result<()> {
        let [w, h] = self
            .atlas_size()
            .ok_or_else(|| error("no editable color atlas"))?;
        if layer.0 != 0 || rect.max[0] > w || rect.max[1] > h {
            return Err(error("invalid atlas layer or pixel extent"));
        }
        Ok(())
    }
    pub fn apply(&mut self, sender: SyncOrigin, d: &LiveSceneSyncDelta) -> Result<()> {
        let mut state = self.state.clone();
        state.apply_from(sender, d)?;
        match d.edit {
            SyncEdit::SetPart { part, transform } => {
                let i = part.0 as usize;
                let p = self
                    .scene
                    .parts
                    .get_mut(i)
                    .ok_or_else(|| error("unknown live part"))?;
                p.transform = transform;
                self.parts.insert(i, transform);
            }
            SyncEdit::SetBone { bone, pose }
            | SyncEdit::Protect {
                value: HumanOverride::PinnedBonePose(PinnedBonePose { bone, pose, .. }),
            } => {
                let mut overrides = self.overrides.clone();
                overrides.insert(self.resolve(bone)?, pose);
                self.resample(self.time.clone(), overrides)?;
            }
            SyncEdit::Protect {
                value: HumanOverride::ProtectedPaintMask(p),
            } => self.check_rect(p.layer, p.rect)?,
            SyncEdit::Paint {
                layer,
                rect,
                linear_rgba: [r, g, b, a],
            } => {
                self.check_rect(layer, rect)?;
                let maps =
                    Arc::make_mut(self.atlas.as_mut().ok_or_else(|| error("missing atlas"))?);
                let w = maps.width as usize;
                if maps.base_color.len() != w * maps.height as usize * 4 {
                    return Err(error("missing RGBA color map"));
                }
                let srgb = |v: f32| {
                    ((if v <= 0.0031308 {
                        v * 12.92
                    } else {
                        1.055 * v.powf(1. / 2.4) - 0.055
                    }) * 255.)
                        .round() as u8
                };
                let rgba = [srgb(r), srgb(g), srgb(b), (a * 255.).round() as u8];
                for y in rect.min[1]..rect.max[1] {
                    let off = y as usize * w;
                    for x in rect.min[0]..rect.max[0] {
                        let i = (off + x as usize) * 4;
                        maps.base_color[i..i + 4].copy_from_slice(&rgba);
                    }
                }
            }
            SyncEdit::Unlock { lock } => {
                if let Some(HumanOverride::PinnedBonePose(p)) =
                    self.state.locks().iter().find(|x| x.id() == lock)
                {
                    let mut overrides = self.overrides.clone();
                    overrides.remove(&self.resolve(p.bone)?);
                    self.resample(self.time.clone(), overrides)?;
                }
            }
            SyncEdit::ReplaceScene { .. } => {
                return Err(error("new asset requires a fresh live pipe"))
            }
        }
        self.state = state;
        Ok(())
    }
}

impl LiveAsset {
    pub fn bone_world(&self, bone: LiveBoneId) -> Result<Vec3> {
        let node = self.resolve(bone)?;
        let a = self.asset.as_ref().ok_or_else(|| error("not a rig"))?;
        let mut local = a.sample_pose(self.time.as_ref())?;
        for (&id, p) in &self.overrides {
            local[id] = p.matrix()
        }
        let mut parents = vec![None; local.len()];
        for n in a.doc.nodes() {
            for child in n.children() {
                parents[child.index()] = Some(n.index())
            }
        }
        let m = crate::textured::resolve_world(
            node,
            0,
            &parents,
            &local,
            &mut vec![None; local.len()],
        )?;
        Ok(m.transform_point3(Vec3::ZERO))
    }
}
