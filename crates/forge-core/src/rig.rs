//! Shared authoring and interchange types for skeletal deformation.
use crate::{ForgeError, Mat4, Quat, Result, Scene, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub type BoneTransform = crate::Transform;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum JointLimits {
    Euler {
        min_degrees: Vec3,
        max_degrees: Vec3,
    },
    SwingTwist {
        axis: Vec3,
        max_swing_degrees: f32,
        min_twist_degrees: f32,
        max_twist_degrees: f32,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Bone {
    pub name: String,
    pub parent: Option<usize>,
    /// Parent-relative rest TRS in right-handed Y-up meters.
    #[serde(default)]
    pub bind: BoneTransform,
    #[serde(default)]
    pub limits: Option<JointLimits>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Skeleton {
    pub bones: Vec<Bone>,
}
impl Skeleton {
    pub fn bone_index(&self, name: &str) -> Option<usize> {
        self.bones.iter().position(|b| b.name == name)
    }
    /// Strict parent-before-child ordering keeps animation and file export deterministic.
    pub fn world_bind_matrices(&self) -> Result<Vec<Mat4>> {
        let mut names = BTreeSet::new();
        let mut world = Vec::with_capacity(self.bones.len());
        for (i, b) in self.bones.iter().enumerate() {
            if b.name.trim().is_empty() || !names.insert(b.name.as_str()) {
                return Err(ForgeError(format!(
                    "empty or duplicate bone name at index {i}"
                )));
            }
            if !b.bind.translation.is_finite()
                || !b.bind.scale.is_finite()
                || b.bind.scale.min_element() <= 1.0e-7
                || !b.bind.rotation.is_finite()
                || (b.bind.rotation.length_squared() - 1.0).abs() > 1.0e-3
            {
                return Err(ForgeError(format!("invalid bind transform for {}", b.name)));
            }
            let pm = match b.parent {
                None => Mat4::IDENTITY,
                Some(p) if p < i => world[p],
                _ => return Err(ForgeError(format!("invalid parent for {}", b.name))),
            };
            world.push(pm * b.bind.matrix());
        }
        Ok(world)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct VertexSkinWeights {
    pub joints: [u16; 4],
    pub weights: [f32; 4],
}
impl VertexSkinWeights {
    pub fn rigid(joint: u16) -> Self {
        Self {
            joints: [joint, 0, 0, 0],
            weights: [1.0, 0.0, 0.0, 0.0],
        }
    }
    /// Merge duplicate influences, choose the four largest and normalize.
    pub fn normalized(influences: impl IntoIterator<Item = (u16, f32)>) -> Result<Self> {
        let mut weights = BTreeMap::<u16, f64>::new();
        for (j, w) in influences {
            if !w.is_finite() || w < 0.0 {
                return Err(ForgeError("non-finite or negative skin weight".into()));
            }
            if w > 0.0 {
                *weights.entry(j).or_default() += f64::from(w);
            }
        }
        let mut weights: Vec<_> = weights.into_iter().collect();
        weights.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        let total: f64 = weights.iter().take(4).map(|x| x.1).sum();
        if total <= 0.0 || !total.is_finite() {
            return Err(ForgeError("empty or unbounded skin weights".into()));
        }
        let mut result = Self {
            joints: [0; 4],
            weights: [0.0; 4],
        };
        for (i, (j, w)) in weights.into_iter().take(4).enumerate() {
            result.joints[i] = j;
            result.weights[i] = (w / total) as f32;
        }
        let rem = 1.0 - result.weights.iter().sum::<f32>();
        result.weights[0] += rem;
        Ok(result)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SkinningMode {
    #[default]
    LinearBlend,
    DualQuaternion,
}
/// Bone name -> local rotation delta, applied after bind rotation.
pub type BonePose = BTreeMap<String, Quat>;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RigFrame {
    pub time_seconds: f32,
    pub pose: BonePose,
}
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RigClip {
    pub name: String,
    pub frames: Vec<RigFrame>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RigDocument {
    pub scene: Scene,
    pub skeleton: Skeleton,
    /// In part mesh-local vertex order.
    pub skins: BTreeMap<String, Vec<VertexSkinWeights>>,
    pub clips: Vec<RigClip>,
}
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RenderOverlayMode {
    CleanPresentation,
    #[default]
    DiagnosticViewport,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct GlobalThicknessReport {
    pub attempted_rays: usize,
    pub valid_rays: usize,
    pub valid_fraction: f64,
    pub surface_area_m2: f64,
    pub sampled_surface_fraction: f64,
    pub min_thickness_m: Option<f32>,
    pub sub_threshold_hits: usize,
    pub threshold_m: f32,
    pub misses_by_part: BTreeMap<String, usize>,
    pub minimum_part: Option<String>,
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn top_four_weights_are_stable_and_normalized() {
        let result = VertexSkinWeights::normalized([
            (0, 1.0),
            (1, 3.0),
            (1, 3.0),
            (2, 2.0),
            (3, 4.0),
            (4, 2.0),
        ])
        .unwrap();
        assert_eq!(result.joints, [1, 3, 2, 4]);
        assert!((result.weights.iter().sum::<f32>() - 1.0).abs() < 1e-7);
        assert!(VertexSkinWeights::normalized([(0, f32::NAN)]).is_err());
    }
    #[test]
    fn builds_relative_bind_without_accepting_cycle() {
        let mut sk = Skeleton {
            bones: vec![
                Bone {
                    name: "root".into(),
                    parent: None,
                    bind: BoneTransform::default(),
                    limits: None,
                },
                Bone {
                    name: "child".into(),
                    parent: Some(0),
                    bind: BoneTransform {
                        translation: Vec3::Y,
                        ..BoneTransform::default()
                    },
                    limits: None,
                },
            ],
        };
        assert_eq!(
            sk.world_bind_matrices().unwrap()[1].transform_point3(Vec3::ZERO),
            Vec3::Y
        );
        sk.bones[0].parent = Some(1);
        assert!(sk.world_bind_matrices().is_err());
    }
}
