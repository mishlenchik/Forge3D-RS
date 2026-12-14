//! Validated skeletal posing and geometric QA shared by CLI and MCP.
use crate::{
    err,
    spatial::{distance::Tree, part_mesh},
    validate_scene,
};
use forge_core::{BonePose, Mat4, Result, RigDocument, Scene, SkinningMode, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Default, Deserialize, Serialize)]
#[serde(default, deny_unknown_fields)]
pub struct AuditOptions {
    /// Deliberate physical contacts (hinge pin in a bracket, etc). Every
    /// pair still appears in the measurement. Only surface contact is exempt;
    /// positive-volume overlap and containment always fail.
    pub intentional_pairs: Vec<[String; 2]>,
}

#[derive(Debug, Clone, Serialize)]
pub struct PairClearance {
    pub parts: [String; 2],
    pub surface_gap_mm: f32,
    pub nearest_points_m: [Vec3; 2],
    pub within_contact_tolerance: bool,
    pub volumetric_overlap: bool,
    pub intentional: bool,
}

#[derive(Debug, Serialize)]
pub struct ClearanceAudit {
    pub method: &'static str,
    pub tolerance_mm: f32,
    /// Raw triangle surface separation, including reviewed contacts.
    pub raw_minimum_gap_mm: Option<f32>,
    /// Zero when an unexpected solid volume overlap is found, including containment.
    pub minimum_clearance_mm: Option<f32>,
    pub minimum_interpart_clearance_mm: Option<f32>,
    pub nearest_non_exempt_pair: Option<[String; 2]>,
    pub raw_interpart_overlaps: usize,
    pub unexpected_overlaps: Vec<[String; 2]>,
    pub unexpected_surface_contacts: Vec<[String; 2]>,
    pub non_incident_triangle_contacts: BTreeMap<String, usize>,
    /// Self-contact for these rigidly skinned parts is evaluated in the equivalent
    /// rest geometry, avoiding rotation-dependent floating-point seam artifacts.
    pub rigid_self_contact_rest_parts: Vec<String>,
    pub floating_parts: Vec<String>,
    pub passed: bool,
    pub pairs: Vec<PairClearance>,
}

pub fn bind(mut document: RigDocument) -> Result<RigDocument> {
    if document.skeleton.bones.is_empty() || document.scene.triangle_count() == 0 {
        return Err(err("provide a skeleton and a scene with triangles"));
    }
    validate_scene(&document.scene)?;
    forge_geom::auto_bind(&mut document)?;
    Ok(document)
}

pub fn pose(document: &RigDocument, bone_pose: &BonePose, mode: SkinningMode) -> Result<Scene> {
    validate_scene(&document.scene)?;
    if document.skeleton.bones.is_empty()
        || document.scene.triangle_count() == 0
        || document.skins.is_empty()
    {
        return Err(err(
            "provide a bound skeleton and scene with skin weights and triangles",
        ));
    }
    for (name, rotation) in bone_pose {
        if document.skeleton.bone_index(name).is_none() {
            return Err(err(format!("unknown bone {name:?}")));
        }
        if !rotation.is_finite() || (rotation.length_squared() - 1.).abs() > 1e-3 {
            return Err(err(format!(
                "expected a finite unit quaternion for bone {name:?}"
            )));
        }
    }
    forge_geom::skin_pose(document, bone_pose, mode)
}

pub fn audit(scene: &Scene, options: &AuditOptions) -> Result<ClearanceAudit> {
    audit_impl(scene, options, None)
}

/// Distances and interpart interactions use the actual deformed world meshes.
/// Same-part triangle contact is isometry invariant, so a part skinned solely to
/// one rigid transform can be tested without re-tessellating rotated coplanar
/// caps; continuously skinned parts are always tested in their posed geometry.
pub fn audit_skeletal_pose(
    document: &RigDocument,
    bone_pose: &BonePose,
    mode: SkinningMode,
    options: &AuditOptions,
) -> Result<ClearanceAudit> {
    let posed = pose(document, bone_pose, mode)?;
    let rest_mats = document.skeleton.world_bind_matrices()?;
    let posed_mats = forge_geom::pose_world_matrices(&document.skeleton, bone_pose)?;
    let rigid_joint = |i: usize| {
        let m = posed_mats[i] * rest_mats[i].inverse();
        let (_, r, t) = m.to_scale_rotation_translation();
        r.is_finite()
            && (r.length_squared() - 1.).abs() < 1e-5
            && m.abs_diff_eq(Mat4::from_rotation_translation(r, t), 1e-6)
    };
    let invariant = document
        .skins
        .iter()
        .filter_map(|(k, influences)| {
            let first = influences.first()?;
            let idx = first.joints[0] as usize;
            (idx < rest_mats.len()
                && rigid_joint(idx)
                && influences
                    .iter()
                    .all(|w| w.weights == [1., 0., 0., 0.] && w.joints[0] == first.joints[0]))
            .then_some(k.as_str())
        })
        .collect::<BTreeSet<_>>();
    audit_impl(&posed, options, Some((&document.scene, &invariant)))
}

fn audit_impl(
    scene: &Scene,
    options: &AuditOptions,
    rest_for_rigid: Option<(&Scene, &BTreeSet<&str>)>,
) -> Result<ClearanceAudit> {
    const TOLERANCE_M: f32 = 0.00001;
    const METHOD: &str = "world_triangle_pair_bvh; geometric surface distance, closed-volume interpart overlap, non-incident intrapart triangle contact (coincident mesh vertices welded; shared vertices excluded)";
    validate_scene(scene)?;
    let key = |mut names: [String; 2]| {
        names.sort_unstable();
        names
    };
    let mut parts = BTreeMap::new();
    let mut self_contacts = BTreeMap::new();
    let mut rigid_self_contact_rest_parts = Vec::new();
    for part in &scene.parts {
        if part.mesh.triangle_count() != 0 {
            let tree = Tree::from_mesh(&part_mesh(scene, &part.id)?)?;
            let contacts = if let Some((rest, _)) =
                rest_for_rigid.filter(|(_, ids)| ids.contains(part.id.as_str()))
            {
                rigid_self_contact_rest_parts.push(part.id.clone());
                Tree::from_mesh(&part_mesh(rest, &part.id)?)?.self_contacts(TOLERANCE_M)
            } else {
                tree.self_contacts(TOLERANCE_M)
            };
            if contacts != 0 {
                self_contacts.insert(part.id.clone(), contacts);
            }
            parts.insert(part.id.clone(), tree);
        }
    }
    if parts.is_empty() {
        return Err(err("nothing to audit: scene has no triangles"));
    }
    let mut exemptions = BTreeSet::new();
    for pair in &options.intentional_pairs {
        if pair[0] == pair[1] || !parts.contains_key(&pair[0]) || !parts.contains_key(&pair[1]) {
            return Err(err(format!(
                "intentional pair must name two geometric parts: {pair:?}"
            )));
        }
        if !exemptions.insert(key(pair.clone())) {
            return Err(err(format!("duplicate intentional pair {pair:?}")));
        }
    }
    let diag = forge_geom::diagnostics(scene, TOLERANCE_M)?;
    let overlap: BTreeSet<_> = diag.report.clipping.into_iter().map(key).collect();
    let mut pairs = Vec::new();
    for (i, (a, left)) in parts.iter().enumerate() {
        for (b, right) in parts.iter().skip(i + 1) {
            let ids = [a.clone(), b.clone()];
            let sep = left.between(right);
            pairs.push(PairClearance {
                volumetric_overlap: overlap.contains(&ids),
                intentional: exemptions.contains(&ids),
                parts: ids,
                surface_gap_mm: sep.distance_m * 1000.,
                nearest_points_m: [sep.a, sep.b],
                within_contact_tolerance: sep.distance_m <= TOLERANCE_M,
            });
        }
    }
    let effective_gap = |p: &PairClearance| {
        if p.volumetric_overlap {
            0.
        } else {
            p.surface_gap_mm
        }
    };
    let raw_minimum_gap_mm = pairs
        .iter()
        .map(|p| p.surface_gap_mm)
        .min_by(f32::total_cmp);
    let nearest = pairs
        .iter()
        .filter(|p| !p.intentional || p.volumetric_overlap)
        .min_by(|a, b| effective_gap(a).total_cmp(&effective_gap(b)));
    let minimum_interpart_clearance_mm = nearest.map(effective_gap);
    let minimum_clearance_mm = if self_contacts.is_empty() {
        minimum_interpart_clearance_mm
    } else {
        Some(0.)
    };
    let nearest_non_exempt_pair = nearest.map(|p| p.parts.clone());
    let unexpected_overlaps: Vec<_> = pairs
        .iter()
        .filter(|p| p.volumetric_overlap)
        .map(|p| p.parts.clone())
        .collect();
    let unexpected_surface_contacts: Vec<_> = pairs
        .iter()
        .filter(|p| !p.intentional && p.within_contact_tolerance)
        .map(|p| p.parts.clone())
        .collect();
    let passed = unexpected_overlaps.is_empty()
        && unexpected_surface_contacts.is_empty()
        && self_contacts.is_empty();
    Ok(ClearanceAudit {
        method: METHOD,
        tolerance_mm: TOLERANCE_M * 1000.,
        raw_minimum_gap_mm,
        minimum_clearance_mm,
        minimum_interpart_clearance_mm,
        nearest_non_exempt_pair,
        raw_interpart_overlaps: overlap.len(),
        unexpected_overlaps,
        unexpected_surface_contacts,
        non_incident_triangle_contacts: self_contacts,
        rigid_self_contact_rest_parts,
        floating_parts: diag.report.floating,
        passed,
        pairs,
    })
}

pub(crate) struct ActiveRig {
    pub(crate) document: RigDocument,
    pub(crate) bone_pose: BonePose,
    pub(crate) mode: SkinningMode,
    pub(crate) posed: Scene,
}
impl ActiveRig {
    pub(crate) fn activate(document: RigDocument) -> Result<Self> {
        let document = bind(document)?;
        let bone_pose = BonePose::new();
        let mode = SkinningMode::default();
        let posed = pose(&document, &bone_pose, mode)?;
        Ok(Self {
            document,
            bone_pose,
            mode,
            posed,
        })
    }
    pub(crate) fn set_pose(&mut self, bone_pose: BonePose, mode: SkinningMode) -> Result<()> {
        let posed = pose(&self.document, &bone_pose, mode)?;
        self.bone_pose = bone_pose;
        self.mode = mode;
        self.posed = posed;
        Ok(())
    }
}

pub fn read_json<T: serde::de::DeserializeOwned>(path: &std::path::Path) -> Result<T> {
    use std::io::Read;
    const LIMIT: u64 = 64 * 1024 * 1024;
    let f = std::fs::File::open(path)?;
    let mut bytes = Vec::new();
    f.take(LIMIT + 1).read_to_end(&mut bytes)?;
    if bytes.len() as u64 > LIMIT {
        return Err(err("rig JSON exceeds 64 MiB"));
    }
    serde_json::from_slice(&bytes).map_err(|e| err(format!("{}: {e}", path.display())))
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_core::{Mesh, Part};
    #[test]
    fn reports_non_incident_crossing_inside_one_part() {
        let scene = Scene {
            parts: vec![Part {
                id: "fold".into(),
                mesh: Mesh {
                    positions: vec![
                        Vec3::ZERO,
                        Vec3::X,
                        Vec3::Y,
                        Vec3::new(0.2, 0.2, -1.),
                        Vec3::new(0.2, 0.2, 1.),
                        Vec3::new(0.8, 0.2, 0.),
                    ],
                    faces: vec![vec![0, 1, 2], vec![3, 4, 5]],
                    ..Default::default()
                },
                ..Default::default()
            }],
            ..Default::default()
        };
        let report = audit(&scene, &Default::default()).unwrap();
        assert!(!report.passed);
        assert_eq!(report.non_incident_triangle_contacts.get("fold"), Some(&1));
        assert_eq!(report.minimum_clearance_mm, Some(0.));
    }
    #[test]
    fn metric_clearance_distinguishes_contained_solids_from_separation() {
        use forge_core::Transform;
        use forge_geom::{primitive, Primitive};
        let cube = |id: &str, size: f32, x: f32| Part {
            id: id.into(),
            mesh: primitive(&Primitive::Box {
                size: Vec3::splat(size),
            })
            .unwrap(),
            transform: Transform {
                translation: Vec3::X * x,
                ..Default::default()
            },
            ..Default::default()
        };
        let mut scene = Scene {
            parts: vec![cube("outer", 0.04, 0.), cube("inner", 0.02, 0.)],
            ..Default::default()
        };
        let nested = audit(&scene, &Default::default()).unwrap();
        assert_eq!(nested.unexpected_overlaps.len(), 1);
        assert_eq!(nested.minimum_clearance_mm, Some(0.));
        let reviewed = audit(
            &scene,
            &AuditOptions {
                intentional_pairs: vec![["outer".into(), "inner".into()]],
            },
        )
        .unwrap();
        assert!(!reviewed.passed);
        assert_eq!(reviewed.unexpected_overlaps.len(), 1);
        assert_eq!(reviewed.minimum_clearance_mm, Some(0.));
        assert!((nested.raw_minimum_gap_mm.unwrap() - 10.).abs() < 1e-4);
        scene.parts[1].transform.translation.x = 0.0325;
        let separate = audit(&scene, &Default::default()).unwrap();
        assert!(separate.passed);
        assert!((separate.minimum_clearance_mm.unwrap() - 2.5).abs() < 1e-4);
    }
    #[test]
    fn intentional_coincident_pairs_are_still_reported() {
        let mesh = Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
            faces: vec![vec![0, 1, 2]],
            ..Default::default()
        };
        let scene = Scene {
            parts: vec![
                Part {
                    id: "axle".into(),
                    mesh: mesh.clone(),
                    ..Default::default()
                },
                Part {
                    id: "bracket".into(),
                    mesh,
                    ..Default::default()
                },
            ],
            ..Default::default()
        };
        assert!(!audit(&scene, &Default::default()).unwrap().passed);
        let report = audit(
            &scene,
            &AuditOptions {
                intentional_pairs: vec![["bracket".into(), "axle".into()]],
            },
        )
        .unwrap();
        assert!(report.passed);
        assert_eq!(report.raw_minimum_gap_mm, Some(0.));
        assert_eq!(report.minimum_clearance_mm, None);
        assert!(report.pairs[0].intentional);
        assert!(report.pairs[0].within_contact_tolerance);
    }
}
