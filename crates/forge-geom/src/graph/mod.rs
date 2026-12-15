//! A bounded producer-first DAG. Inputs are immutable: an edit can be replayed
//! with a different seed or modifier without baking into its source meshes.
use crate::{
    check, resample_sketch3d, shapes::after_profile_check, topology, BooleanOp, KernelDiagnostic,
    Modifier, Primitive, LIMIT,
};
use forge_core::{ForgeError, Mat4, Mesh, Result, Sketch3DStroke, Transform, Vec2, Vec3};
use serde::{Deserialize, Serialize};

mod diagnostic;
mod estimate;
pub use estimate::{CountBounds, GeoGraphEstimate, GeoGraphLimits, MeshEstimate};
mod world;

const MAX_NODES: usize = 256;
const MAX_INSTANCES: usize = 100_000;
const MAX_WORK: usize = 24 * LIMIT;

fn octaves() -> u8 {
    4
}
fn slope() -> [f32; 2] {
    [0., 90.]
}
fn curvature() -> [f32; 2] {
    [0., 180.]
}

/// Each reference is the zero-based index of an earlier producer. No script
/// execution, path resolution, expression evaluation or ambient randomness.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum GeoNode {
    Primitive {
        primitive: Primitive,
    },
    Transform {
        input: usize,
        transform: Transform,
    },
    Modifier {
        input: usize,
        modifier: Modifier,
    },
    Boolean {
        left: usize,
        right: usize,
        op: BooleanOp,
    },
    /// Concatenate shells without a solid union. UVs / normals are kept
    /// only if every operand supplies that entire channel.
    Join {
        inputs: Vec<usize>,
    },
    /// Centripetal Catmull-Rom followed by parallel-transport section frames.
    SplineSweep {
        profile: Vec<Vec2>,
        path: Vec<Vec3>,
        subdivisions: usize,
    },
    Loft {
        profiles: Vec<Vec<Vec3>>,
    },
    /// Expand the same local grammar at every level, starting from identity.
    /// By default only leaves are emitted; intermediate includes the root.
    Recursive {
        input: usize,
        branches: Vec<Transform>,
        depth: u8,
        #[serde(default)]
        include_intermediate: bool,
    },
    /// An XZ grid centered on the origin. Scale the prototype upward
    /// about its bottom for seeded heights in the inclusive floor range.
    City {
        input: usize,
        grid: [u32; 2],
        spacing: [f32; 2],
        floors: [u32; 2],
        #[serde(default)]
        seed: u32,
    },
    /// Closed Y-up fractal height field. Size and cells are X,Z. Frequency
    /// is inverse metres; the lower cap lies below the lowest sample.
    Terrain {
        size: [f32; 2],
        cells: [u32; 2],
        amplitude: f32,
        frequency: f32,
        #[serde(default = "octaves")]
        octaves: u8,
        #[serde(default)]
        seed: u32,
    },
    /// Area-weighted Poisson rejection, with slope from +Y and curvature
    /// measured as the largest adjoining polygon-normal angle, in degrees.
    /// Emits copies only; use Join to include the source surface.
    Scatter {
        surface: usize,
        instance: usize,
        count: usize,
        min_distance: f32,
        #[serde(default = "slope")]
        slope_deg: [f32; 2],
        #[serde(default = "curvature")]
        curvature_deg: [f32; 2],
        #[serde(default)]
        align_to_normal: bool,
        #[serde(default)]
        seed: u32,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct GeoNodeGraph {
    pub nodes: Vec<GeoNode>,
    pub output: usize,
}

/// A caller's allowance is separate from kernel work and mesh limits.
/// Apply it to the selected result only, never to temporary meshes.
#[derive(Clone, Copy)]
struct TriangleLimit(u64);

impl TriangleLimit {
    const NONE: Self = Self(u64::MAX);

    fn before(self, estimate: MeshEstimate) -> crate::preflight::Forecast<()> {
        self.require(estimate.triangles.min, "needs at least")
    }

    fn after(self, count: u64) -> crate::preflight::Forecast<()> {
        self.require(count, "produced")
    }

    fn require(self, count: u64, verb: &str) -> crate::preflight::Forecast<()> {
        if count > self.0 {
            return Err(KernelDiagnostic::new(
                "geometry.triangle_limit",
                "",
                format!(
                    "operation {verb} {count} triangles, more than the {} available",
                    self.0
                ),
                "reduce tessellation, subdivisions or copies, or free space elsewhere in the scene",
            )
            .budget(count, self.0));
        }
        Ok(())
    }

    fn finish(self, mesh: Mesh) -> crate::preflight::Forecast<Mesh> {
        if self.0 != u64::MAX {
            self.after(mesh.triangle_count() as u64)?;
        }
        Ok(mesh)
    }
}

impl GeoNodeGraph {
    /// Deterministic, non-destructive evaluation. Release each intermediate
    /// immediately after its last consumer; bound total work as well as
    /// per-node geometry so a long DAG cannot retain unbounded meshes.
    pub fn evaluate(&self) -> Result<Mesh> {
        self.evaluate_detailed().map_err(Into::into)
    }

    /// Run the same evaluator, preserving the code, graph-relative JSON
    /// Pointer and recovery hint for both preflight and geometric failures.
    /// A valid estimate need not have a nonempty CSG or feasible scatter.
    pub fn evaluate_detailed(&self) -> std::result::Result<Mesh, KernelDiagnostic> {
        self.evaluate_bounded(u64::MAX)
    }

    /// As [Self::evaluate_detailed], with an inclusive triangle allowance for
    /// the selected output. Reject a proven excess before any producer runs,
    /// refine deferred counts at the output and verify the actual result.
    /// Intermediate meshes still use the usual kernel limits.
    pub fn evaluate_bounded(
        &self,
        max_triangles: u64,
    ) -> std::result::Result<Mesh, KernelDiagnostic> {
        let limit = TriangleLimit(max_triangles);
        let estimate::Plan {
            mut uses,
            summary,
            mut sizes,
        } = self.plan()?;
        limit.before(summary.output)?;
        let mut values = Vec::with_capacity(self.nodes.len());
        let mut spent = 0u64;
        for (i, node) in self.nodes.iter().enumerate() {
            let at = estimate::At::Node(i);
            let inputs = node.inputs();
            // Refine uncertain forecasts (e.g. after CSG) with the actual
            // sizes of all inputs before expanding a join or instancer.
            let deferred = inputs
                .iter()
                .any(|id| summary.deferred_nodes.binary_search(id).is_ok());
            let forecast = at.forecast(
                node,
                &sizes,
                CountBounds::exact(spent),
                (!deferred).then_some(sizes[i]),
            )?;
            let output_limit = if i == self.output {
                limit
            } else {
                TriangleLimit::NONE
            };
            output_limit.before(forecast)?;
            let mesh = node.evaluate(&values, &at, output_limit)?;
            topology::check_mesh(&mesh).map_err(|cause| node.diagnose(&at, cause))?;
            sizes[i] = MeshEstimate::measured(&mesh);
            output_limit.after(sizes[i].triangles.min)?;
            spent += sizes[i].units().min;
            at.check_work(spent)?;
            for id in inputs {
                uses[id] -= 1;
                if uses[id] == 0 {
                    values[id] = None;
                }
            }
            values.push((uses[i] > 0).then_some(mesh));
        }
        values[self.output].take().ok_or_else(|| {
            KernelDiagnostic::new(
                "graph.output",
                "/output",
                "missing graph output",
                "select an existing node index",
            )
        })
    }
}

impl GeoNode {
    fn inputs(&self) -> Vec<usize> {
        match self {
            Self::Primitive { .. }
            | Self::SplineSweep { .. }
            | Self::Loft { .. }
            | Self::Terrain { .. } => vec![],
            Self::Transform { input, .. }
            | Self::Modifier { input, .. }
            | Self::Recursive { input, .. }
            | Self::City { input, .. } => vec![*input],
            Self::Boolean { left, right, .. } => vec![*left, *right],
            Self::Join { inputs } => inputs.clone(),
            Self::Scatter {
                surface, instance, ..
            } => vec![*surface, *instance],
        }
    }

    fn evaluate(
        &self,
        values: &[Option<Mesh>],
        at: &estimate::At,
        limit: TriangleLimit,
    ) -> crate::preflight::Forecast<Mesh> {
        let failure = |e| self.diagnose(at, e);
        let get = |i: usize| {
            values.get(i).and_then(Option::as_ref).ok_or_else(|| {
                at.error(
                    "graph.input",
                    "",
                    "missing geometry input",
                    "reference an earlier producer in the same graph",
                )
            })
        };
        match *self {
            Self::Primitive { ref primitive } => after_profile_check(primitive),
            Self::Modifier {
                input,
                ref modifier,
            } => return at.execute_modifier(get(input)?, modifier, limit),
            Self::Transform { input, transform } => {
                instances(get(input)?, &[matrix(transform).map_err(failure)?])
            }
            Self::Boolean { left, right, op } => {
                return diagnostic::csg(at, get(left)?, get(right)?, op)
            }
            Self::Join { ref inputs } => {
                let mut mesh = Mesh::default();
                let mut size = Budget::default();
                for &id in inputs {
                    let source = get(id)?;
                    size.add(source, 1).map_err(failure)?;
                    append(&mut mesh, source, Mat4::IDENTITY).map_err(failure)?;
                }
                Ok(mesh)
            }
            Self::SplineSweep {
                ref profile,
                ref path,
                subdivisions,
            } => {
                let stroke = Sketch3DStroke {
                    points: path.clone(),
                    radius_m: 1.,
                    radial_segments: profile.len(),
                };
                let sampled = resample_sketch3d(&stroke, subdivisions).map_err(failure)?;
                after_profile_check(&Primitive::Sweep {
                    profile: profile.clone(),
                    path: sampled.points,
                })
            }
            Self::Loft { ref profiles } => after_profile_check(&Primitive::Loft {
                profiles: profiles.clone(),
            }),
            Self::Recursive {
                input,
                ref branches,
                depth,
                include_intermediate,
            } => recursive(get(input)?, branches, depth, include_intermediate),
            Self::City {
                input,
                grid,
                spacing,
                floors,
                seed,
            } => world::city(get(input)?, grid, spacing, floors, seed),
            Self::Terrain {
                size,
                cells,
                amplitude,
                frequency,
                octaves,
                seed,
            } => world::terrain(size, cells, amplitude, frequency, octaves, seed),
            Self::Scatter {
                surface,
                instance,
                count,
                min_distance,
                slope_deg,
                curvature_deg,
                align_to_normal,
                seed,
            } => {
                return world::Scatter {
                    count,
                    min_distance,
                    slope_deg,
                    curvature_deg,
                    align_to_normal,
                    seed,
                }
                .evaluate(get(surface)?, get(instance)?, at)
            }
        }
        .map_err(failure)
    }
}

fn matrix(t: Transform) -> Result<Mat4> {
    check(
        t.translation.is_finite()
            && t.scale.is_finite()
            && t.scale.abs().min_element() > 1e-7
            && t.resolved_rotation().is_normalized(),
        "invalid graph transform",
    )?;
    Ok(t.matrix())
}

#[derive(Default)]
struct Budget {
    vertices: usize,
    faces: usize,
    corners: usize,
}

impl Budget {
    fn add(&mut self, mesh: &Mesh, copies: usize) -> Result<()> {
        check(
            (1..=MAX_INSTANCES).contains(&copies),
            "invalid instance count",
        )?;
        let corners = mesh.faces.iter().map(Vec::len).sum::<usize>();
        self.vertices = self
            .vertices
            .saturating_add(mesh.positions.len().saturating_mul(copies));
        self.faces = self
            .faces
            .saturating_add(mesh.faces.len().saturating_mul(copies));
        self.corners = self.corners.saturating_add(corners.saturating_mul(copies));
        check(
            self.vertices <= LIMIT && self.faces <= LIMIT && self.corners <= LIMIT * 6,
            "geometry instance budget exceeded",
        )
    }
}

fn append(out: &mut Mesh, source: &Mesh, transform: Mat4) -> Result<()> {
    let inverse = transform.inverse();
    check(
        transform.is_finite() && inverse.is_finite(),
        "singular or nonfinite instance",
    )?;
    let normal = inverse.transpose();
    let reverse = transform.determinant() < 0.;
    let offset = out.positions.len() as u32;
    out.positions.extend(
        source
            .positions
            .iter()
            .map(|&p| transform.transform_point3(p)),
    );
    if source.normals.is_empty() {
        out.normals.clear();
    } else if out.normals.len() == offset as usize {
        for &n in &source.normals {
            let v = normal
                .transform_vector3(n)
                .try_normalize()
                .ok_or_else(|| ForgeError("collapsed instance normal".into()))?;
            out.normals.push(v);
        }
    }
    if source.uvs.is_empty() {
        out.uvs.clear();
    } else if out.uvs.len() == offset as usize {
        out.uvs.extend_from_slice(&source.uvs);
    }
    for f in &source.faces {
        let mut copied: Vec<_> = f.iter().map(|&id| id + offset).collect();
        if reverse {
            // Retain the original fan diagonal under reflections.
            copied[1..].reverse();
        }
        out.faces.push(copied);
    }
    Ok(())
}

fn instances(source: &Mesh, transforms: &[Mat4]) -> Result<Mesh> {
    let mut size = Budget::default();
    size.add(source, transforms.len())?;
    let mut out = Mesh {
        positions: Vec::with_capacity(size.vertices),
        faces: Vec::with_capacity(size.faces),
        ..Default::default()
    };
    for &transform in transforms {
        append(&mut out, source, transform)?;
    }
    Ok(out)
}

fn grammar_size(branches: usize, depth: u8, intermediate: bool) -> u64 {
    let mut n = 1u64;
    let mut total = 1u64;
    for _ in 0..depth {
        n = n.saturating_mul(branches as u64);
        total = total.saturating_add(n);
    }
    if intermediate {
        total
    } else {
        n
    }
}

fn recursive(source: &Mesh, branches: &[Transform], depth: u8, intermediate: bool) -> Result<Mesh> {
    check(
        (1..=32).contains(&branches.len()) && depth <= 24,
        "invalid grammar size or depth",
    )?;
    let n = grammar_size(branches.len(), depth, intermediate);
    let count = usize::try_from(n).map_err(|_| ForgeError("invalid instance count".into()))?;
    Budget::default().add(source, count)?;
    let transforms = branches
        .iter()
        .copied()
        .map(matrix)
        .collect::<Result<Vec<_>>>()?;
    let mut level = vec![Mat4::IDENTITY];
    let mut out = Vec::new();
    for _ in 0..depth {
        let mut next = Vec::with_capacity(level.len() * branches.len());
        for &root in &level {
            next.extend(transforms.iter().map(|&local| root * local));
        }
        if intermediate {
            out.extend(level);
        }
        level = next;
    }
    out.extend(level);
    instances(source, &out)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn preflight_rejects_fanout_overflow_before_expansion() {
        let m = crate::primitive(&Primitive::Box { size: Vec3::ONE }).unwrap();
        assert!(recursive(&m, &[Transform::default(); 32], 24, true).is_err());
        assert!(recursive(&m, &[Transform::default(); 32], 24, false).is_err());
    }
}
