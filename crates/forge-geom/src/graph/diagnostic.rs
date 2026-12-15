//! Tags are selected by the failing operation or stage, never by matching
//! human-readable error strings. Hints are guidance, not edits to the graph.
use super::{estimate::At, BooleanOp, GeoNode, KernelDiagnostic, Primitive};
use crate::{
    boolean::{boolean_detailed, Failure},
    preflight::Forecast,
};
use forge_core::{ForgeError, Mesh};

pub(super) fn csg(at: &At, a: &Mesh, b: &Mesh, op: BooleanOp) -> Forecast<Mesh> {
    let result = boolean_detailed(a, b, op).map_err(|e| {
        let operand = |field, cause: ForgeError| {
            at.error(
                "graph.csg_operand",
                field,
                &cause.0,
                "use an outward-facing, closed solid without doubled edges; cap open profiles",
            )
        };
        match e {
            Failure::Left(cause) => operand("/left", cause),
            Failure::Right(cause) => operand("/right", cause),
            Failure::Operation(cause) => at.error(
                "graph.csg_operation",
                "/op",
                &cause.0,
                "simplify the operands and avoid point/edge tangencies or tiny slivers",
            ),
        }
    })?;
    // A standalone boolean may represent the empty set using Mesh::default.
    // A graph producer must yield an actual mesh before feeding other nodes.
    if result.faces.is_empty() {
        let hint = match op {
            BooleanOp::Intersect => intersection_hint(a, b),
            BooleanOp::Difference => {
                "shrink or move the right cutter so that some of the left solid remains".to_string()
            }
            BooleanOp::Union => {
                "check the input scale and remove sub-tolerance features".to_string()
            }
        };
        return Err(at.error(
            "graph.csg_empty",
            "/op",
            "boolean produced an empty solid",
            &hint,
        ));
    }
    Ok(result)
}

fn intersection_hint(a: &Mesh, b: &Mesh) -> String {
    let hint = "move the solids so their interiors overlap; touching faces alone are not enough";
    if let (Some(a), Some(b)) = (a.bounds(), b.bounds()) {
        let gaps = (a.min.as_dvec3() - b.max.as_dvec3()).max(b.min.as_dvec3() - a.max.as_dvec3());
        let axis = gaps.max_position();
        if gaps[axis] > 0. {
            let distance = gaps[axis];
            let gap = if (1e-5..=1e6).contains(&distance) {
                format!("{distance:.6}")
                    .trim_end_matches('0')
                    .trim_end_matches('.')
                    .to_owned()
            } else {
                format!("{distance:.4e}")
            };
            return format!(
                "bounds have a {gap} m gap on {}; {hint}",
                ["X", "Y", "Z"][axis]
            );
        }
    }
    hint.into()
}

fn primitive_failure(p: &Primitive) -> (&'static str, &'static str, &'static str) {
    match p {
        Primitive::Sweep { .. } => (
            "graph.sweep",
            "/primitive/path",
            "avoid path reversals; use a simple cross-section without repeated points",
        ),
        Primitive::Loft { .. } => (
            "graph.loft",
            "/primitive/profiles",
            "align ring winding and point order; separate adjacent rings",
        ),
        Primitive::Lathe { .. } | Primitive::LatheOpen { .. } => (
            "graph.lathe",
            "/primitive/profile",
            "remove repeated points and self-intersections from the radius/height profile",
        ),
        _ => (
            "graph.primitive",
            "/primitive",
            "avoid tiny or extreme dimensions and reduce tessellation",
        ),
    }
}

impl Primitive {
    /// Build one validated shape with diagnostics rooted at its JSON object.
    /// Preflight checks parameters and count limits; generation can still
    /// reveal a degenerate bend, a collapsed cap or a precision problem.
    pub fn evaluate_detailed(&self) -> Forecast<Mesh> {
        self.evaluate_bounded(u64::MAX)
    }

    /// Enforce an inclusive triangle limit in the same evaluation. Check
    /// the proven minimum before generating positions, then the real mesh.
    pub fn evaluate_bounded(&self, max_triangles: u64) -> Forecast<Mesh> {
        let limit = super::TriangleLimit(max_triangles);
        limit.before(self.preflight_detailed()?)?;
        let mesh = crate::shapes::after_profile_check(self).map_err(|cause| {
            let (code, path, hint) = primitive_failure(self);
            At::Primitive.error(code, path, &cause.0, hint)
        })?;
        limit.finish(mesh)
    }
}

impl GeoNode {
    pub(super) fn diagnose(&self, at: &At, cause: ForgeError) -> KernelDiagnostic {
        let (code, path, hint) = match self {
            Self::Primitive { primitive } => primitive_failure(primitive),
            Self::Modifier { .. } => (
                "graph.modifier",
                "/modifier",
                "check the input topology and modifier parameters before adding more stages",
            ),
            Self::Transform { .. } => (
                "graph.transform",
                "/transform",
                "move the mesh closer to the origin or reduce extreme scale ratios",
            ),
            Self::Boolean { .. } => (
                "graph.csg_geometry",
                "/op",
                "separate tangencies and avoid thin sub-tolerance cut surfaces",
            ),
            Self::Join { .. } => (
                "graph.join",
                "/inputs",
                "verify the source meshes and split large joins into independent outputs",
            ),
            Self::SplineSweep { .. } => (
                "graph.sweep",
                "/path",
                "avoid reversals and repeated samples; check for a simple profile",
            ),
            Self::Loft { .. } => (
                "graph.loft",
                "/profiles",
                "align ring winding and point order; separate adjacent rings",
            ),
            Self::Recursive { .. } => (
                "graph.recursion",
                "/depth",
                "decrease recursion depth or reduce extreme branch scales",
            ),
            Self::City { .. } => (
                "graph.city",
                "/spacing",
                "reduce grid extent or recenter the prototype to preserve vertex precision",
            ),
            Self::Terrain { .. } => (
                "graph.terrain",
                "/size",
                "use moderate terrain dimensions and finite height variation",
            ),
            Self::Scatter { .. } => (
                "graph.scatter_instance",
                "/instance",
                "use a centered prototype whose features remain resolvable at the target position",
            ),
        };
        at.error(code, path, &cause.0, hint)
    }
}
