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

impl PartInput {
    pub fn create(self, scene: &mut Scene, generate: impl FnOnce() -> Result<Mesh>) -> Result<()> {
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
        valid_id(&id)?;
        if scene.part(&id).is_some() {
            return Err(err(format!("part {id:?} already exists")));
        }
        if let Some(p) = &parent {
            scene.world_matrix(p)?;
        }
        let transform = checked_transform(transform)?;
        let material = match material {
            Some(m) => m.resolve()?,
            None => Material::default(),
        };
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
            placement::apply(scene, &id, placement)?;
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
    pub(super) fn apply(
        self,
        scene: &mut Scene,
        authoring: &Authoring,
        effect: &mut author_sculpt::EditEffect,
    ) -> Result<()> {
        let bodies = match (self.parts, self.bodies) {
            (Some(parts), None) => parts.into_iter().map(SceneBody::rigid).collect(),
            (None, Some(bodies)) => bodies,
            _ => return Err(err("physics_sim needs exactly one of parts or bodies")),
        };
        for body in &bodies {
            if body.kind != SceneBodyKind::Rigid
                && (authoring.sculpt.contains_key(&body.part)
                    || authoring.stacks.contains_key(&body.part))
            {
                return Err(err(format!(
                    "bake the sculpt or modifier stack on {:?} before deforming it",
                    body.part
                )));
            }
        }
        let report = forge_geom::simulate_scene_motion(
            scene,
            &bodies,
            self.steps,
            &self.config,
            self.collider.as_deref(),
            &self.bindings,
        )?;
        effect.hints.push(format!("Simulated {} bodies over {} substeps. Minimum authored Z: {:.6} m; maximum strain: {:.6}.",
            report.bodies.len(),report.substeps,report.minimum_z_m,report.max_strain));
        effect.simulation = Some(report);
        Ok(())
    }
}
