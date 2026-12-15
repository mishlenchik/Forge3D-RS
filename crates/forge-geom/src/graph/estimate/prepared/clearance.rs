//! Metric offsets must preserve the direction of every traversed edge.
//! Use the same corner placements as the builder. No trial polygons, UVs,
//! output normals, or edits to the input mesh are required.
use super::{At, Forecast};
use crate::{operators, stack, HalfEdgeMesh, Modifier};
use forge_core::{KernelSuggestion, Result, SuggestedMetres, Vec3};

struct Blocked {
    face: usize,
    edge: usize,
    fraction: f64,
}

#[derive(Default)]
struct Trial(Option<Blocked>);

impl Trial {
    fn edge(&mut self, face: usize, edge: usize, before: Vec3, after: Vec3) {
        if before.dot(after) > 0. {
            return;
        }
        // Locally affine offset: a dot (a + t*(b-a)) changes sign at
        // t = |a|² / (|a|² - a dot b). Compute only a candidate, then
        // recheck the entire input with the actual f32 construction.
        let a = before.as_dvec3();
        let sq = a.length_squared();
        let denominator = sq - a.dot(after.as_dvec3());
        let fraction = if denominator.is_finite() && denominator > 0. {
            (sq / denominator).min(1.)
        } else {
            0.
        };
        if self.0.as_ref().is_none_or(|best| fraction < best.fraction) {
            self.0 = Some(Blocked {
                face,
                edge,
                fraction,
            });
        }
    }

    fn run(t: &HalfEdgeMesh, op: &Modifier, value: f32) -> Result<Option<Blocked>> {
        let mut trial = Self::default();
        let mut scratch = vec![];
        match op {
            Modifier::Bevel { .. } | Modifier::Inset { .. } => {
                let m = &t.mesh;
                let mut selected = vec![matches!(op, Modifier::Bevel { .. }); m.faces.len()];
                if let Modifier::Inset { faces, .. } = op {
                    for &i in faces {
                        selected[i] = true;
                    }
                }
                for (fi, face) in m.faces.iter().enumerate() {
                    if !selected[fi] {
                        continue;
                    }
                    scratch.clear();
                    operators::offset_face(m, face, value, &mut scratch, |i, before, after| {
                        trial.edge(fi, i, before, after);
                        Ok(())
                    })?;
                }
            }
            Modifier::BevelLimited {
                angle_degrees,
                weights,
                ..
            } => {
                if let Some(layout) = stack::limited_layout(t, value, *angle_degrees, weights)? {
                    for (i, h) in t.half_edges.iter().enumerate() {
                        let (a, b) = layout.directions(t, i);
                        trial.edge(h.face, i - t.face_heads[h.face], a, b);
                    }
                }
            }
            Modifier::Solidify { .. } => {
                stack::shell_offsets(t, value, &mut scratch, |fi, i, before, after| {
                    trial.edge(fi, i, before, after);
                    Ok(())
                })?;
            }
            _ => {}
        }
        Ok(trial.0)
    }
}

impl At {
    pub(super) fn clearance(&self, t: &HalfEdgeMesh, op: &Modifier) -> Forecast<()> {
        let (field, value) = match op {
            Modifier::ExtrudeFaces { faces, distance } => {
                return self.extrusion_distance(t, faces, *distance)
            }
            Modifier::Bevel { width } | Modifier::BevelLimited { width, .. } => {
                ("/modifier/width", *width)
            }
            Modifier::Inset { amount, .. } => ("/modifier/amount", *amount),
            Modifier::Solidify { thickness, .. } => ("/modifier/thickness", *thickness),
            _ => return Ok(()),
        };
        let Some(b) = Trial::run(t, op, value).map_err(|cause| self.output_problem(op, cause))?
        else {
            return Ok(());
        };
        let message = format!(
            "offset {value} m collapses or reverses edge {} of face {}",
            b.edge, b.face
        );
        let mut issue = self.error(
            "graph.modifier_clearance",
            field,
            &message,
            "reduce the absolute offset or enlarge the narrow face",
        );
        let smaller = (0.5 * f64::from(value) * b.fraction) as f32;
        if let Some(m) = SuggestedMetres::new(smaller).filter(|m| m.get() != 0.) {
            if matches!(Trial::run(t, op, smaller), Ok(None)) {
                issue.hint =
                    format!("try {smaller} m; local edges pass, recheck the complete mesh")
                        .into_boxed_str();
                issue = issue.suggest(self.pointer(field), KernelSuggestion::Metres(m));
            }
        }
        Err(issue)
    }
}
