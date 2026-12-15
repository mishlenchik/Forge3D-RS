//! Shared, transactional authoring paths for primitive and procedural parts,
//! plus bounded scene simulations. Physics reports travel with the single
//! edit that produced them, never as mutable state on the MCP session.
use super::*;
use forge_core::{AnimationCurveBinding, ContactRole, PhysicsSimConfig, SceneBody, SceneBodyKind};

pub(super) struct PartInput {
    pub id: String,
    pub label: Option<String>,
    pub parent: Option<String>,
    pub contact_role: ContactRole,
    pub surface_attached: bool,
    pub transform: Transform,
    pub material: Option<MaterialInput>,
    pub placement: Option<Placement>,
}

/// Identical guards for read-only cost estimates and actual creation. Resolve
/// cheap references and PBR inputs before any mesh allocation.
pub(super) fn resolve_part(
    scene: &Scene,
    id: &str,
    parent: Option<&str>,
    transform: Transform,
    material: Option<MaterialInput>,
) -> preflight::Checked<(Transform, Material)> {
    use forge_core::KernelDiagnostic;
    valid_id(id).map_err(|e| {
        KernelDiagnostic::new(
            "part.invalid_id",
            "/id",
            e.to_string(),
            "Use 1–128 bytes without control characters.",
        )
    })?;
    if scene.part(id).is_some() {
        return Err(KernelDiagnostic::new(
            "part.duplicate",
            "/id",
            format!("part {id:?} already exists"),
            "Choose another id or edit the existing part.",
        ));
    }
    if let Some(p) = parent {
        scene.world_matrix(p).map_err(|e| {
            KernelDiagnostic::new(
                "part.parent",
                "/parent",
                e.to_string(),
                "Create the parent first, or omit parent for a root part.",
            )
        })?;
    }
    Ok((
        checked_transform(transform)?,
        material
            .map(MaterialInput::resolve)
            .transpose()?
            .unwrap_or_default(),
    ))
}

impl PartInput {
    pub fn create(
        self,
        scene: &mut Scene,
        generate: impl FnOnce() -> DiagnosticResult<Mesh>,
    ) -> DiagnosticResult<()> {
        let Self {
            id,
            label,
            parent,
            contact_role,
            surface_attached,
            transform,
            material,
            placement,
        } = self;
        let (transform, material) =
            resolve_part(scene, &id, parent.as_deref(), transform, material)?;
        let mesh = generate()?;
        scene.parts.push(Part {
            contact_role,
            surface_attached,
            label: label.unwrap_or_else(|| id.clone()),
            id: id.clone(),
            parent,
            transform,
            mesh,
            material,
        });
        if let Some(placement) = placement {
            placement::apply(scene, &id, placement).map_err(|e| {
                diagnostic::field(
                    "part.placement",
                    "/placement",
                    e.to_string(),
                    "Check existing targets, sockets and world-space distances.",
                )
            })?;
        }
        Ok(())
    }
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Simulation {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub parts: Option<Vec<String>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bodies: Option<Vec<SceneBody>>,
    pub steps: u32,
    #[serde(default)]
    pub config: PhysicsSimConfig,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub collider: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub bindings: Vec<AnimationCurveBinding>,
}

impl Simulation {
    /// Selection and editable-stack guards are shared by preview and execution.
    pub(super) fn selection(
        &self,
        authoring: &Authoring,
    ) -> crate::preflight::Checked<std::borrow::Cow<'_, [SceneBody]>> {
        use std::borrow::Cow;
        let bodies:Cow<'_,[SceneBody]>=match (&self.parts,&self.bodies) {
            (Some(parts),None)=>Cow::Owned(parts.iter().map(SceneBody::rigid).collect()),
            (None,Some(bodies))=>Cow::Borrowed(bodies),
            _=>return Err(forge_core::KernelDiagnostic::new("physics.selection","",
                "physics_sim needs exactly one of parts or bodies",
                "Use parts for rigid bodies or bodies for custom mass, cloth, soft bodies and pins.")),
        };
        for (i, body) in bodies.iter().enumerate() {
            if body.kind != SceneBodyKind::Rigid
                && (authoring.sculpt.contains_key(&body.part)
                    || authoring.stacks.contains_key(&body.part))
            {
                return Err(forge_core::KernelDiagnostic::new("physics.editable_stack",format!("/bodies/{i}/part"),
                    format!("bake the sculpt or modifier stack on {:?} before deforming it", body.part),
                    "Bake the evaluated mesh first, or select a rigid body that preserves the mesh."));
            }
        }
        Ok(bodies)
    }
    pub(super) fn apply(
        self,
        scene: &mut Scene,
        authoring: &Authoring,
        effect: &mut author_sculpt::EditEffect,
    ) -> DiagnosticResult<()> {
        let bodies = self.selection(authoring)?;
        let report = forge_geom::simulate_scene_motion_detailed(
            scene,
            &bodies,
            self.steps,
            &self.config,
            self.collider.as_deref(),
            &self.bindings,
        )
        .map_err(|detail| preflight::body_path(detail, self.parts.is_some()))?;
        effect.hints.push(format!("Simulated {} bodies over {} substeps. Minimum authored Z: {:.6} m; maximum strain: {:.6}.",
            report.bodies.len(),report.substeps,report.minimum_z_m,report.max_strain));
        effect.simulation = Some(report);
        Ok(())
    }
}
