//! A single fixed-size Copy delta per revision, suitable for a bounded
//! lock-free ring. The transport MUST bound bytes before decoding, establish
//! the sender from its own channel, and reject stale/replayed packets.
use super::{check, unit};
use crate::{Result, Transform};
use serde::{Deserialize, Serialize};

pub const LIVE_SYNC_TARGET_US: u64 = 20_000;
pub const MAX_LIVE_PACKET_BYTES: usize = 4096;
pub const MAX_HUMAN_LOCKS: usize = 256;

macro_rules! id {
    ($name:ident,$num:ty) => {
        #[derive(
            Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize,
        )]
        pub struct $name(pub $num);
    };
}
id!(LiveSceneId, u64);
id!(LiveRevision, u64);
id!(LiveBoneId, u32);
id!(LiveLayerId, u32);
id!(LivePartId, u32);
id!(LiveLockId, u64);

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SyncOrigin {
    AiCore,
    StudioViewport,
}

/// Half-open pixel bounds in a stable layer atlas, including any filter halo.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PaintRect {
    pub min: [u16; 2],
    pub max: [u16; 2],
}
impl PaintRect {
    pub fn validate(self) -> Result<()> {
        check(
            (0..2).all(|i| self.min[i] < self.max[i] && self.max[i] <= 16_384),
            "bad paint rectangle",
        )
    }
    pub fn overlaps(self, b: Self) -> bool {
        (0..2).all(|i| self.min[i] < b.max[i] && b.min[i] < self.max[i])
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PinnedBonePose {
    pub lock: LiveLockId,
    pub bone: LiveBoneId,
    /// Parent-local engine Y-up TRS.
    pub pose: Transform,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProtectedPaintMask {
    pub lock: LiveLockId,
    pub layer: LiveLayerId,
    /// Conservative bounds: split a brush mask into rectangles if desired.
    pub rect: PaintRect,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HumanOverride {
    PinnedBonePose(PinnedBonePose),
    ProtectedPaintMask(ProtectedPaintMask),
}
impl HumanOverride {
    pub fn id(&self) -> LiveLockId {
        match self {
            Self::PinnedBonePose(p) => p.lock,
            Self::ProtectedPaintMask(p) => p.lock,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum SyncEdit {
    SetBone {
        bone: LiveBoneId,
        pose: Transform,
    },
    Paint {
        layer: LiveLayerId,
        rect: PaintRect,
        linear_rgba: [f32; 4],
    },
    SetPart {
        part: LivePartId,
        transform: Transform,
    },
    /// Immutable content-addressed payload, never an arbitrary file path.
    ReplaceScene {
        sha256: [u8; 32],
    },
    Protect {
        value: HumanOverride,
    },
    Unlock {
        lock: LiveLockId,
    },
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LiveSceneSyncDelta {
    pub scene: LiveSceneId,
    pub base: LiveRevision,
    pub revision: LiveRevision,
    pub origin: SyncOrigin,
    pub edit: SyncEdit,
}
fn trs(t: Transform) -> Result<()> {
    check(
        t.translation.is_finite()
            && t.rotation.is_finite()
            && (t.rotation.length_squared() - 1.0).abs() < 1e-3
            && t.scale.is_finite()
            && t.scale.min_element() > 1e-7
            && t.matrix().is_finite(),
        "invalid live transform",
    )
}
impl LiveSceneSyncDelta {
    /// Structural validation only. Authorization requires LiveSyncState::apply_from.
    pub fn validate(&self) -> Result<()> {
        check(
            self.base.0.checked_add(1) == Some(self.revision.0),
            "invalid revision step",
        )?;
        match self.edit {
            SyncEdit::SetBone { pose, .. }
            | SyncEdit::SetPart {
                transform: pose, ..
            } => trs(pose),
            SyncEdit::Paint {
                rect, linear_rgba, ..
            } => {
                rect.validate()?;
                check(linear_rgba.into_iter().all(unit), "invalid linear paint")
            }
            SyncEdit::ReplaceScene { sha256 } => check(sha256 != [0; 32], "missing content digest"),
            SyncEdit::Protect { value } => {
                check(
                    self.origin == SyncOrigin::StudioViewport,
                    "human-only protect",
                )?;
                match value {
                    HumanOverride::PinnedBonePose(p) => trs(p.pose),
                    HumanOverride::ProtectedPaintMask(p) => p.rect.validate(),
                }
            }
            SyncEdit::Unlock { .. } => check(
                self.origin == SyncOrigin::StudioViewport,
                "human-only unlock",
            ),
        }
    }
}
/// Single authoritative writer. No mutable/deserializable lock list is exposed.
/// Stage the scene update separately; commit both or neither. Rejected edits
/// leave the revision and locks intact. Resolve IDs from the same scene epoch.
#[derive(Debug, Clone)]
pub struct LiveSyncState {
    scene: LiveSceneId,
    revision: LiveRevision,
    locks: Vec<HumanOverride>,
}
impl LiveSyncState {
    pub fn new(scene: LiveSceneId) -> Self {
        Self {
            scene,
            revision: LiveRevision(0),
            locks: Vec::with_capacity(MAX_HUMAN_LOCKS),
        }
    }
    pub fn revision(&self) -> LiveRevision {
        self.revision
    }
    pub fn locks(&self) -> &[HumanOverride] {
        &self.locks
    }
    /// sender must be bound to the trusted endpoint, NOT copied from the packet.
    pub fn apply_from(&mut self, sender: SyncOrigin, delta: &LiveSceneSyncDelta) -> Result<()> {
        use HumanOverride::*;
        use SyncEdit::*;
        delta.validate()?;
        check(
            sender == delta.origin && self.scene == delta.scene && self.revision == delta.base,
            "untrusted origin, wrong scene or stale revision",
        )?;
        match delta.edit {
            Protect{value}=>{
                check(self.locks.len()<MAX_HUMAN_LOCKS,"lock budget exceeded")?;
                check(!self.locks.iter().any(|l| l.id()==value.id() || matches!((l,value),(PinnedBonePose(a),PinnedBonePose(b)) if a.bone==b.bone)),"duplicate lock or pinned bone")?;
                self.locks.push(value);
            },
            Unlock{lock}=>{
                let i=self.locks.iter().position(|l|l.id()==lock).ok_or_else(||crate::ForgeError("unknown lock".into()))?;
                self.locks.remove(i);
            },
            SetBone{bone,..}=>check(!self.locks.iter().any(|l| matches!(l,PinnedBonePose(p) if p.bone==bone)),"pinned bone")?,
            Paint{layer,rect,..}=>check(!self.locks.iter().any(|l| matches!(l,ProtectedPaintMask(p) if p.layer==layer && p.rect.overlaps(rect))),"protected paint mask")?,
            // Fail closed for unscoped updates which may change anchors/atlas IDs.
            ReplaceScene{..}|SetPart{..}=>check(self.locks.is_empty(),"explicitly unlock before structural edits")?,
        }
        self.revision = delta.revision;
        Ok(())
    }
}
