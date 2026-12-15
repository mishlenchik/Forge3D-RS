//! Arithmetic preflight, never a second mesh evaluator. Counts describe
//! successful meshes: a non-manifold join or an impossible scatter can still
//! fail at evaluation. Only an excessive *lower* bound rejects a request.
use super::{GeoNode, GeoNodeGraph, MAX_INSTANCES, MAX_NODES, MAX_WORK};
use crate::{finite, preflight::Forecast, KernelDiagnostic, LIMIT};
use forge_core::{Mesh, Result};
use serde::Serialize;
mod modifiers;
mod prepared;
mod repeats;
mod shapes;

const VERTICES: u64 = LIMIT as u64;
const FACES: u64 = LIMIT as u64;
const CORNERS: u64 = 6 * VERTICES;
const WORK: u64 = MAX_WORK as u64;

/// Inclusive interval; equal endpoints mean an exact count.
#[derive(Debug, Default, Clone, Copy, Serialize, PartialEq, Eq)]
pub struct CountBounds {
    pub min: u64,
    pub max: u64,
}

impl CountBounds {
    pub(super) const fn exact(count: u64) -> Self {
        Self {
            min: count,
            max: count,
        }
    }
    fn times(self, n: u64) -> Self {
        Self {
            min: self.min.saturating_mul(n),
            max: self.max.saturating_mul(n),
        }
    }
    fn plus(self, b: Self) -> Self {
        Self {
            min: self.min.saturating_add(b.min),
            max: self.max.saturating_add(b.max),
        }
    }
    fn bounded(self, limit: u64) -> Self {
        Self {
            min: self.min,
            max: self.max.min(limit),
        }
    }
}

/// Render vertices include UV and normal splits. A polygon with k corners
/// contributes k - 2 triangles, even if clipping splits a concave face.
#[derive(Debug, Default, Clone, Copy, Serialize, PartialEq, Eq)]
pub struct MeshEstimate {
    pub vertices: CountBounds,
    pub faces: CountBounds,
    pub corners: CountBounds,
    pub triangles: CountBounds,
}

impl MeshEstimate {
    fn exact(v: u64, f: u64, c: u64) -> Self {
        Self {
            vertices: CountBounds::exact(v),
            faces: CountBounds::exact(f),
            corners: CountBounds::exact(c),
            triangles: CountBounds::exact(c - 2 * f),
        }
    }

    pub(super) fn measured(m: &Mesh) -> Self {
        Self::exact(
            m.positions.len() as u64,
            m.faces.len() as u64,
            m.faces.iter().map(|f| f.len() as u64).sum(),
        )
    }

    fn unknown() -> Self {
        Self {
            vertices: CountBounds {
                min: 3,
                max: VERTICES,
            },
            faces: CountBounds { min: 1, max: FACES },
            corners: CountBounds {
                min: 3,
                max: CORNERS,
            },
            triangles: CountBounds {
                min: 1,
                max: CORNERS - 2,
            },
        }
    }

    /// For a topology-preserving shading pass, a seam can split every corner.
    fn shaded(self) -> Self {
        Self {
            vertices: CountBounds {
                min: 3,
                max: self.corners.max,
            },
            ..self
        }
    }

    /// A concave face can be split into triangles by ear-clipping. Triangle
    /// count is invariant; the number of editable polygons is not.
    fn clipped(self) -> Self {
        Self {
            faces: CountBounds {
                min: self.faces.min,
                max: self.triangles.max,
            },
            corners: CountBounds {
                min: self.corners.min,
                max: self.triangles.max * 3,
            },
            ..self
        }
    }

    fn times(self, n: u64) -> Self {
        Self {
            vertices: self.vertices.times(n),
            faces: self.faces.times(n),
            corners: self.corners.times(n),
            triangles: self.triangles.times(n),
        }
    }

    fn plus(self, b: Self) -> Self {
        Self {
            vertices: self.vertices.plus(b.vertices),
            faces: self.faces.plus(b.faces),
            corners: self.corners.plus(b.corners),
            triangles: self.triangles.plus(b.triangles),
        }
    }

    pub(super) fn units(self) -> CountBounds {
        self.vertices.plus(self.corners)
    }
}

/// Hard ceilings used by the evaluator. Work units count output vertices
/// plus polygon corners for every producer, including disconnected producers.
#[derive(Debug, Clone, Copy, Serialize, PartialEq, Eq)]
pub struct GeoGraphLimits {
    pub nodes: usize,
    pub instances_per_node: usize,
    pub vertices_per_mesh: u64,
    pub faces_per_mesh: u64,
    pub corners_per_mesh: u64,
    pub work_units: u64,
}

const LIMITS: GeoGraphLimits = GeoGraphLimits {
    nodes: MAX_NODES,
    instances_per_node: MAX_INSTANCES,
    vertices_per_mesh: VERTICES,
    faces_per_mesh: FACES,
    corners_per_mesh: CORNERS,
    work_units: WORK,
};

/// This is not a byte or time estimate. Peak live units include the current
/// producer before its inputs are released. Work maxima may exceed the
/// ceiling if the final topology depends on positions or normal splits.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct GeoGraphEstimate {
    pub node_count: usize,
    pub output_node: usize,
    pub output: MeshEstimate,
    pub work_units: CountBounds,
    pub peak_live_units: CountBounds,
    pub limits: GeoGraphLimits,
    /// Producers not contributing to the selected output. They still run.
    pub unused_nodes: Vec<usize>,
    /// Counts or budget checks to refine once the input geometry is known.
    pub deferred_nodes: Vec<usize>,
}

pub(super) struct Plan {
    pub uses: Vec<usize>,
    pub sizes: Vec<MeshEstimate>,
    pub summary: GeoGraphEstimate,
}

impl GeoNodeGraph {
    /// Validate dependencies and bound generated geometry without building
    /// any mesh. See [Self::preflight_detailed] for machine-readable failures.
    pub fn preflight(&self) -> Result<GeoGraphEstimate> {
        self.preflight_detailed().map_err(Into::into)
    }

    /// As [Self::preflight], with a stable code, JSON Pointer and repair hint.
    pub fn preflight_detailed(&self) -> std::result::Result<GeoGraphEstimate, KernelDiagnostic> {
        self.plan().map(|p| p.summary)
    }

    pub(super) fn plan(&self) -> Forecast<Plan> {
        let n = self.nodes.len();
        if !(1..=MAX_NODES).contains(&n) {
            let reason = KernelDiagnostic::new(
                "graph.node_count",
                "/nodes",
                "invalid geometry node count",
                "supply 1..=256 producer nodes",
            );
            return Err(if n > MAX_NODES {
                reason.budget(n as u64, MAX_NODES as u64)
            } else {
                reason
            });
        }
        if self.output >= n {
            return Err(KernelDiagnostic::new(
                "graph.output",
                "/output",
                "invalid geometry output",
                format!("select an output index from 0 to {}", n - 1),
            ));
        }
        let mut uses = vec![0; n];
        uses[self.output] = 1;
        for (i, node) in self.nodes.iter().enumerate() {
            if let GeoNode::Join { inputs } = node {
                if !(1..=MAX_NODES).contains(&inputs.len()) {
                    return Err(At::Node(i).error(
                        "graph.join_inputs",
                        "/inputs",
                        "invalid join input count",
                        "supply 1..=256 earlier node indices",
                    ));
                }
            }
            for (slot, id) in node.inputs().into_iter().enumerate() {
                if id >= i {
                    let field = match node {
                        GeoNode::Join { .. } => format!("/inputs/{slot}"),
                        GeoNode::Boolean { .. } => ["/left", "/right"][slot].to_string(),
                        GeoNode::Scatter { .. } => ["/surface", "/instance"][slot].to_string(),
                        _ => "/input".to_string(),
                    };
                    return Err(At::Node(i).error(
                        "graph.forward_reference",
                        &field,
                        &format!("node {id} must be an earlier producer"),
                        "move the producer before this node and update its zero-based index",
                    ));
                }
                uses[id] += 1;
            }
        }
        let mut reaches = vec![false; n];
        reaches[self.output] = true;
        for i in (0..=self.output).rev() {
            if reaches[i] {
                for id in self.nodes[i].inputs() {
                    reaches[id] = true;
                }
            }
        }
        let unused_nodes = (0..n).filter(|&i| !reaches[i]).collect();
        let mut deferred_nodes = vec![];
        let mut remaining = uses.clone();
        let mut sizes = Vec::with_capacity(n);
        let mut work = CountBounds::default();
        let mut live = CountBounds::default();
        let mut peak = CountBounds::default();
        for (i, node) in self.nodes.iter().enumerate() {
            let size = At::Node(i).forecast(node, &sizes, work, None)?;
            let units = size.units();
            work = work.plus(units);
            live = live.plus(units);
            peak.min = peak.min.max(live.min);
            peak.max = peak.max.max(live.max);
            if units.min != units.max {
                deferred_nodes.push(i);
            }
            sizes.push(size);
            for id in node.inputs() {
                remaining[id] -= 1;
                if remaining[id] == 0 {
                    let removed = sizes[id].units();
                    live.min -= removed.min;
                    live.max -= removed.max;
                }
            }
            if remaining[i] == 0 {
                live.min -= units.min;
                live.max -= units.max;
            }
        }
        Ok(Plan {
            uses,
            summary: GeoGraphEstimate {
                node_count: n,
                output_node: self.output,
                output: sizes[self.output],
                work_units: work,
                peak_live_units: peak,
                limits: LIMITS,
                unused_nodes,
                deferred_nodes,
            },
            sizes,
        })
    }
}
/// Geometry diagnostics use the same validators in a DAG and standalone.
/// All pointers are rooted at the object the caller actually supplied.
#[derive(Clone, Copy)]
pub(super) enum At {
    Node(usize),
    Primitive,
    Modifier,
}

impl At {
    pub(super) fn pointer(self, field: &str) -> String {
        match self {
            Self::Node(i) => format!("/nodes/{i}{field}"),
            Self::Primitive => field.strip_prefix("/primitive").unwrap_or(field).to_owned(),
            Self::Modifier => field.strip_prefix("/modifier").unwrap_or(field).to_owned(),
        }
    }
    fn message(self, detail: &str) -> String {
        match self {
            Self::Node(i) => format!("geometry node {i}: {detail}"),
            Self::Primitive | Self::Modifier => detail.to_owned(),
        }
    }
    fn code(self, code: &'static str) -> &'static str {
        match self {
            Self::Node(_) => code,
            Self::Primitive => match code {
                "graph.parameter" => "primitive.invalid",
                "graph.profile_length" => "primitive.profile_length",
                "graph.profile_duplicate" => "primitive.profile_duplicate",
                "graph.profile_intersection" => "primitive.profile_intersection",
                "graph.profile_vertex" => "primitive.profile_vertex",
                "graph.profile_budget" => "primitive.profile_budget",
                "graph.profile_limit" => "primitive.profile_limit",
                "graph.clip_limit" => "primitive.clip_limit",
                "graph.vertex_limit" => "primitive.vertex_limit",
                "graph.face_limit" => "primitive.face_limit",
                "graph.corner_limit" => "primitive.corner_limit",
                "graph.sweep" => "primitive.sweep",
                "graph.loft" => "primitive.loft",
                "graph.lathe" => "primitive.lathe",
                _ => "primitive.geometry",
            },
            Self::Modifier => match code {
                "graph.parameter" => "modifier.invalid",
                "graph.modifier_input" => "modifier.input",
                "graph.modifier_limit" => "modifier.input_limit",
                "graph.modifier_edge" => "modifier.missing_edge",
                "graph.modifier_boundary" => "modifier.boundary_edge",
                "graph.modifier_duplicate" => "modifier.duplicate_edge",
                "graph.modifier_closed" => "modifier.open_mesh",
                "graph.modifier_clearance" => "modifier.clearance",
                "graph.modifier_pinched" => "modifier.pinched_region",
                "graph.modifier_offset" => "modifier.extrusion_offset",
                "graph.modifier_distance" => "modifier.extrusion_distance",
                "graph.modifier_normals" => "modifier.extrusion_normals",
                "graph.array_limit" => "modifier.array_limit",
                "graph.array_layout" => "modifier.array_layout",
                "graph.vertex_limit" => "modifier.vertex_limit",
                "graph.face_limit" => "modifier.face_limit",
                "graph.corner_limit" => "modifier.corner_limit",
                _ => "modifier.geometry",
            },
        }
    }
    pub(super) fn error(
        &self,
        code: &'static str,
        field: &str,
        message: &str,
        hint: &str,
    ) -> KernelDiagnostic {
        KernelDiagnostic::new(
            self.code(code),
            self.pointer(field),
            self.message(message),
            hint,
        )
    }

    fn require(&self, ok: bool, field: &str, hint: &str) -> Forecast<()> {
        if !ok {
            return Err(self.error("graph.parameter", field, "invalid geometry parameter", hint));
        }
        Ok(())
    }

    pub(super) fn check_work(&self, work: u64) -> Forecast<()> {
        if work > WORK {
            return Err(self
                .error(
                    "graph.work_limit",
                    "",
                    "geometry graph work budget exceeded",
                    "remove unused producers or reduce repeats and tessellation",
                )
                .budget(work, WORK));
        }
        Ok(())
    }

    fn bounded(&self, size: MeshEstimate, field: &str) -> Forecast<MeshEstimate> {
        for (name, count, limit, code) in [
            ("vertices", size.vertices, VERTICES, "graph.vertex_limit"),
            ("faces", size.faces, FACES, "graph.face_limit"),
            ("corners", size.corners, CORNERS, "graph.corner_limit"),
        ] {
            if count.min > limit {
                return Err(self
                    .error(
                        code,
                        field,
                        &format!("geometry instance budget exceeded for {name}"),
                        "reduce the number of copies or simplify the input mesh",
                    )
                    .budget(count.min, limit));
            }
        }
        Ok(MeshEstimate {
            vertices: size.vertices.bounded(VERTICES),
            faces: size.faces.bounded(FACES),
            corners: size.corners.bounded(CORNERS),
            triangles: size.triangles.bounded(CORNERS - 2),
        })
    }

    fn instances(&self, size: MeshEstimate, n: u64, field: &str) -> Forecast<MeshEstimate> {
        self.require(n > 0, field, "produce at least one instance")?;
        if n > MAX_INSTANCES as u64 {
            return Err(self
                .error(
                    "graph.instance_limit",
                    field,
                    "invalid instance count",
                    "reduce grid dimensions, grammar depth, or scatter count",
                )
                .budget(n, MAX_INSTANCES as u64));
        }
        self.bounded(size.times(n), field)
    }

    /// Reuse the original estimate if input sizes are static. At execution
    /// the preceding work is exact, even when earlier counts were deferred.
    pub(super) fn forecast(
        &self,
        node: &GeoNode,
        sizes: &[MeshEstimate],
        spent: CountBounds,
        known: Option<MeshEstimate>,
    ) -> Forecast<MeshEstimate> {
        known
            .map_or_else(|| self.estimate(node, sizes), Ok)
            .and_then(|size| {
                self.check_work(spent.min.saturating_add(size.units().min))?;
                Ok(size)
            })
            .map_err(|err| self.budget_hint(node, sizes, spent.max, err))
    }

    fn estimate(&self, node: &GeoNode, sizes: &[MeshEstimate]) -> Forecast<MeshEstimate> {
        use GeoNode::*;
        let size = match *node {
            Primitive { ref primitive } => self.primitive(primitive)?,
            Transform { input, transform } => {
                self.require(
                    super::matrix(transform).is_ok(),
                    "/transform",
                    "use finite translation, a normalized rotation and nonzero scale",
                )?;
                sizes[input]
            }
            Modifier {
                input,
                ref modifier,
            } => self.modifier(sizes[input], modifier)?,
            Boolean { left, right, .. } => {
                for (field, id) in [("/left", left), ("/right", right)] {
                    let min = sizes[id].faces.min;
                    let limit = crate::boolean::MAX_POLYS as u64;
                    if min > limit {
                        return Err(self
                            .error(
                                "graph.csg_limit",
                                field,
                                "CSG face budget exceeded",
                                "simplify this operand before the boolean",
                            )
                            .budget(min, limit));
                    }
                }
                MeshEstimate::unknown()
            }
            Join { ref inputs } => {
                let sum = inputs
                    .iter()
                    .fold(MeshEstimate::default(), |sum, &id| sum.plus(sizes[id]));
                return self.bounded(sum, "/inputs");
            }
            SplineSweep {
                ref profile,
                ref path,
                subdivisions,
            } => {
                self.require(
                    (3..=256).contains(&profile.len()),
                    "/profile",
                    "supply 3..=256 profile points",
                )?;
                self.require(
                    (1..=128).contains(&subdivisions),
                    "/subdivisions",
                    "use 1..=128 samples per span",
                )?;
                let spaced = path.windows(2).all(|p| {
                    let d = p[0].distance_squared(p[1]);
                    d.is_finite() && d > 1e-12
                });
                self.require(
                    path.len() >= 2 && spaced,
                    "/path",
                    "supply at least two finite samples over 1 micrometre apart",
                )?;
                let rows = (path.len() as u64 - 1)
                    .saturating_mul(subdivisions as u64)
                    .saturating_add(1);
                self.sweep(profile, rows, "")?
            }
            Loft { ref profiles } => self.loft(profiles, "")?,
            Recursive {
                input,
                ref branches,
                depth,
                include_intermediate,
            } => {
                self.require(
                    (1..=32).contains(&branches.len()),
                    "/branches",
                    "supply 1..=32 branch transforms",
                )?;
                self.require(depth <= 24, "/depth", "use grammar depth 0..=24")?;
                for (i, &t) in branches.iter().enumerate() {
                    if super::matrix(t).is_err() {
                        return Err(self.error(
                            "graph.parameter",
                            &format!("/branches/{i}"),
                            "invalid graph transform",
                            "use finite components and nonzero scale",
                        ));
                    }
                }
                let n = super::grammar_size(branches.len(), depth, include_intermediate);
                return self.instances(sizes[input], n, "/depth");
            }
            City {
                input,
                grid,
                spacing,
                floors,
                ..
            } => {
                self.require(
                    spacing.into_iter().all(finite),
                    "/spacing",
                    "use positive finite X,Z spacing in metres",
                )?;
                self.require(
                    floors[0] > 0 && floors[0] <= floors[1] && floors[1] <= 4096,
                    "/floors",
                    "use an ascending floor range within 1..=4096",
                )?;
                return self.instances(
                    sizes[input],
                    u64::from(grid[0]) * u64::from(grid[1]),
                    "/grid",
                );
            }
            Terrain {
                size,
                cells,
                amplitude,
                frequency,
                octaves,
                ..
            } => {
                self.require(
                    size.into_iter().all(finite),
                    "/size",
                    "supply positive finite X,Z dimensions",
                )?;
                self.require(
                    cells.into_iter().all(|n| (1..=512).contains(&n)),
                    "/cells",
                    "use 1..=512 cells per axis",
                )?;
                self.require(
                    amplitude.is_finite() && amplitude >= 0.,
                    "/amplitude",
                    "use a finite nonnegative height",
                )?;
                self.require(
                    (1..=12).contains(&octaves),
                    "/octaves",
                    "use 1..=12 noise octaves",
                )?;
                let scale =
                    0.5 * size[0].max(size[1]) * frequency * ((1u32 << (octaves - 1)) as f32);
                self.require(
                    finite(frequency) && scale < i32::MAX as f32,
                    "/frequency",
                    "use positive frequency; lower frequency or octaves to fit lattice indices",
                )?;
                let [x, z] = cells.map(u64::from);
                let rim = 2 * (x + z);
                let mut size = MeshEstimate::exact(
                    (x + 1) * (z + 1) + rim + 1,
                    2 * x * z + 2 * rim,
                    6 * x * z + 7 * rim,
                );
                size.vertices.max = size.corners.max;
                size
            }
            Scatter {
                instance,
                count,
                min_distance,
                slope_deg,
                curvature_deg,
                ..
            } => {
                self.require(
                    finite(min_distance),
                    "/min_distance",
                    "use positive finite anchor separation in metres",
                )?;
                for (field, [a, b]) in
                    [("/slope_deg", slope_deg), ("/curvature_deg", curvature_deg)]
                {
                    self.require(
                        0. <= a && a <= b && b <= 180.,
                        field,
                        "use an ascending range in 0..=180 degrees",
                    )?;
                }
                return self.instances(sizes[instance], count as u64, "/count");
            }
        };
        self.bounded(size, "")
    }
}
