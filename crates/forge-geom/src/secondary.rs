//! SI, right-handed Z-up simulation. Inputs from forge-core meshes stay in
//! engine Y-up at API boundaries. The rigid solver is translational: orientation
//! comes from the authored animation, not simulated inertia. Proxy contact is
//! sampled at support vertices or strand particles (not full mesh-mesh CCD).
use crate::{check, sample_authored_clip_scene_with_mode, SculptBvh};
use forge_core::*;
use serde::Serialize;
use FloorContactConstraint as Frame;

#[derive(Clone, Copy, Default, Debug, Serialize, PartialEq)]
pub struct ContactStats {
    pub floor_contacts: usize,
    pub proxy_contacts: usize,
    pub minimum_z_m: f32,
    pub max_strain: f32,
}

/// An oriented one-sided surface proxy, valid also for open platforms.
/// Distances/normals are transformed along with the vertices before BVH build.
pub struct MeshCollider {
    bvh: SculptBvh,
}
impl MeshCollider {
    pub fn from_engine_mesh(mesh: &Mesh) -> Result<Self> {
        let mut m = mesh.clone();
        for p in &mut m.positions {
            *p = Frame::engine_to_authored(*p);
        }
        for n in &mut m.normals {
            *n = Frame::engine_to_authored(*n);
        }
        Ok(Self {
            bvh: SculptBvh::new(&m)?,
        })
    }

    pub(crate) fn resolve(&self, old: Vec3, p: Vec3, radius: f32) -> Option<(Vec3, Vec3)> {
        let Ok(hit) = self.resolve_metered(old, p, radius, &mut crate::bvh::Unmetered);
        hit
    }

    pub(crate) fn resolve_metered<M: crate::bvh::WorkMeter>(
        &self,
        old: Vec3,
        p: Vec3,
        radius: f32,
        meter: &mut M,
    ) -> std::result::Result<Option<(Vec3, Vec3)>, M::Error> {
        // Sweep the center to catch a fast crossing of even a zero-thickness sheet.
        let dp = p - old;
        let length = dp.length();
        if dp.length_squared() > 1e-14 {
            if let Some(direction) = dp.try_normalize() {
                if let Some(h) =
                    self.bvh
                        .nearest_limited(old, Some(direction), length + 1e-7, meter)?
                {
                    if h.normal.dot(dp) < 0. {
                        let penetration = radius - (p - h.position).dot(h.normal);
                        if penetration > 0. {
                            return Ok(Some((h.normal * penetration, h.normal)));
                        }
                    }
                }
            }
        }
        // One-sided recovery within the local contact skin; don't treat the
        // infinite extension of a triangle plane as a collider at a distance.
        let reach = radius.max(1e-5) * 2. + length;
        let Some(h) = self.bvh.nearest_limited(p, None, reach, meter)? else {
            return Ok(None);
        };
        let d = p - h.position;
        let signed = d.dot(h.normal);
        if signed < 0. && -signed >= h.distance * 0.6 {
            return Ok(Some((h.normal * (radius - signed), h.normal)));
        }
        if h.distance < radius {
            let normal = d.try_normalize().unwrap_or(h.normal);
            return Ok(Some((normal * (radius - h.distance), normal)));
        }
        Ok(None)
    }
}
fn proxy_for(cfg: &PhysicsSimConfig, proxy: Option<&MeshCollider>) -> Result<()> {
    cfg.validate()?;
    check(
        !cfg.contact.use_mesh_proxy || proxy.is_some(),
        "missing required mesh collider",
    )
}
fn respond(v: Vec3, n: Vec3, c: RigidContactConfig) -> Vec3 {
    let vn = v.dot(n);
    if vn >= 0. {
        return v;
    }
    let tangent = v - vn * n;
    let friction = c.friction * (1. + c.restitution) * (-vn);
    tangent * (1. - friction / tangent.length().max(1e-15)).max(0.) - n * (vn * c.restitution)
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Serialize)]
pub struct RigidState {
    /// Offset from the current authored pose.
    pub translation_m: Vec3,
    pub velocity_m_s: Vec3,
}
impl RigidState {
    /// Advance a translated rigid shape using each sample as a support point;
    /// floor support is the exact surface extremum, not a center-radius guess.
    pub fn advance(
        &mut self,
        local_support: &[Vec3],
        cfg: &PhysicsSimConfig,
        proxy: Option<&MeshCollider>,
    ) -> Result<ContactStats> {
        proxy_for(cfg, proxy)?;
        check(
            !local_support.is_empty()
                && local_support.iter().all(|p| p.is_finite())
                && self.translation_m.is_finite()
                && self.velocity_m_s.is_finite(),
            "invalid rigid support or state",
        )?;
        let base = local_support
            .iter()
            .map(|p| p.z)
            .fold(f32::INFINITY, f32::min);
        let mut state = *self;
        let mut stats = ContactStats::default();
        let dt = cfg.timestep_s / f32::from(cfg.substeps);
        let c = cfg.contact;
        if c.use_mesh_proxy {
            check(
                local_support
                    .len()
                    .saturating_mul(cfg.substeps as usize)
                    .saturating_mul(cfg.iterations as usize)
                    <= 2_000_000,
                "rigid contact budget exceeded",
            )?;
        }
        for _ in 0..cfg.substeps {
            let old = state.translation_m;
            state.velocity_m_s += dt * cfg.gravity_m_s2;
            state.translation_m += dt * state.velocity_m_s;
            for _ in 0..cfg.iterations {
                let mut moved = false;
                if let Some(tree) = proxy.filter(|_| c.use_mesh_proxy) {
                    let mut best = Vec3::ZERO;
                    let mut normal = Vec3::ZERO;
                    for &p in local_support {
                        if let Some((delta, n)) = tree.resolve(old + p, state.translation_m + p, 0.)
                        {
                            if delta.length_squared() > best.length_squared() {
                                best = delta;
                                normal = n;
                            }
                        }
                    }
                    if best != Vec3::ZERO {
                        state.translation_m += best;
                        state.velocity_m_s = respond(state.velocity_m_s, normal, c);
                        stats.proxy_contacts += 1;
                        moved = true;
                    }
                }
                if state.translation_m.z + base < c.floor_z_m {
                    state.translation_m.z = c.floor_z_m - base;
                    if state.translation_m.z + base < c.floor_z_m {
                        state.translation_m.z = state.translation_m.z.next_up();
                    }
                    state.velocity_m_s = respond(state.velocity_m_s, Vec3::Z, c);
                    stats.floor_contacts += 1;
                    moved = true;
                }
                if !moved {
                    break;
                }
            }
        }
        stats.minimum_z_m = state.translation_m.z + base;
        check(
            state.translation_m.is_finite()
                && state.velocity_m_s.is_finite()
                && stats.minimum_z_m >= c.floor_z_m,
            "invalid rigid integration",
        )?;
        *self = state;
        Ok(stats)
    }
}

/// F-Curves -> geodesic skinning -> rigid contact. Never clamp individual
/// vertices: solve once in world space and apply the same displacement to
/// every root, preserving all bone and inter-shell distances.
pub fn sample_secondary_clip(
    doc: &RigDocument,
    clip: &AuthoredCurveClip,
    time_s: f32,
    body: &mut RigidState,
    cfg: &PhysicsSimConfig,
    proxy: Option<&MeshCollider>,
) -> Result<(Scene, ContactStats)> {
    sample_secondary_clip_with_mode(
        doc,
        clip,
        time_s,
        body,
        cfg,
        proxy,
        SkinningMode::LinearBlend,
    )
}

/// Like [sample_secondary_clip], with explicit deformation mode. If skinning
/// rejects a nonrigid DQ matrix, the physical state is not advanced.
pub fn sample_secondary_clip_with_mode(
    doc: &RigDocument,
    clip: &AuthoredCurveClip,
    time_s: f32,
    body: &mut RigidState,
    cfg: &PhysicsSimConfig,
    proxy: Option<&MeshCollider>,
    mode: SkinningMode,
) -> Result<(Scene, ContactStats)> {
    proxy_for(cfg, proxy)?;
    let mut scene = sample_authored_clip_scene_with_mode(doc, clip, &[], time_s, mode)?;
    let mut supports = Vec::new();
    for part in &scene.parts {
        let world = scene.world_matrix(&part.id)?;
        supports.extend(
            part.mesh
                .positions
                .iter()
                .map(|&p| Frame::engine_to_authored(world.transform_point3(p))),
        );
    }
    let mut state = *body;
    let stats = state.advance(&supports, cfg, proxy)?;
    for part in &mut scene.parts {
        if part.parent.is_none() {
            part.transform.translation += Frame::authored_to_engine(state.translation_m);
        }
    }
    let b = scene
        .parts
        .iter()
        .map(|part| -> Result<f32> {
            let world = scene.world_matrix(&part.id)?;
            Ok(part
                .mesh
                .positions
                .iter()
                .map(|&p| world.transform_point3(p).y)
                .fold(f32::INFINITY, f32::min))
        })
        .collect::<Result<Vec<_>>>()?
        .into_iter()
        .fold(f32::INFINITY, f32::min);
    check(
        b >= cfg.contact.floor_z_m,
        "world transform lost floor precision",
    )?;
    *body = state;
    Ok((
        scene,
        ContactStats {
            minimum_z_m: b,
            ..stats
        },
    ))
}

/// A stable triangle pin. Bind once on the retopologized mesh and evaluate
/// barycentric position and geometric normal on its deformed topology.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct SurfacePin {
    pub triangle: [u32; 3],
    pub weights: Vec3,
    pub offset_m: f32,
}
impl SurfacePin {
    pub fn bind(mesh: &Mesh, at: Vec3, offset_m: f32) -> Result<Self> {
        check(
            at.is_finite() && offset_m.is_finite(),
            "invalid surface pin",
        )?;
        let hit = SculptBvh::new(mesh)?
            .closest(at)
            .ok_or_else(|| ForgeError("no surface pin target".into()))?;
        let triangle = mesh
            .triangles()
            .nth(hit.triangle)
            .ok_or_else(|| ForgeError("invalid surface pin target".into()))?;
        let [a, b, c] = triangle.map(|v| mesh.positions[v as usize].as_dvec3());
        let p = hit.position.as_dvec3();
        let n = (b - a).cross(c - a);
        let u = (b - p).cross(c - p).dot(n) / n.length_squared();
        let v = (c - p).cross(a - p).dot(n) / n.length_squared();
        let weights = Vec3::new(u as f32, v as f32, (1. - u - v) as f32).max(Vec3::ZERO);
        let pin = Self {
            triangle,
            weights: weights / weights.element_sum(),
            offset_m,
        };
        pin.sample(mesh)?;
        Ok(pin)
    }
    pub fn sample(&self, mesh: &Mesh) -> Result<Vec3> {
        check(
            self.triangle
                .iter()
                .all(|&v| (v as usize) < mesh.positions.len())
                && self.weights.is_finite()
                && self.weights.min_element() >= 0.
                && (self.weights.element_sum() - 1.).abs() < 1e-5,
            "invalid barycentric binding",
        )?;
        let [a, b, c] = self.triangle.map(|v| mesh.positions[v as usize]);
        let n = (b - a)
            .cross(c - a)
            .try_normalize()
            .ok_or_else(|| ForgeError("collapsed pin triangle".into()))?;
        let p = a * self.weights.x + b * self.weights.y + c * self.weights.z + self.offset_m * n;
        check(p.is_finite(), "non-finite surface pin")?;
        Ok(p)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct SpringStrap {
    points: Vec<Vec3>,
    velocity: Vec<Vec3>,
    rest: Vec<f32>,
    bends: Vec<f32>,
}
impl SpringStrap {
    /// Particle centers and pin in authored XYZ metres. Particle 0 is kinematic.
    pub fn new(points: Vec<Vec3>) -> Result<Self> {
        check(
            (2..=4096).contains(&points.len()) && points.iter().all(|p| p.is_finite()),
            "invalid spring strand",
        )?;
        let distances = |stride: usize| {
            points
                .iter()
                .zip(points.iter().skip(stride))
                .map(|(p, q)| p.distance(*q))
                .collect::<Vec<_>>()
        };
        let rest = distances(1);
        let bends = distances(2);
        check(
            rest.iter()
                .chain(&bends)
                .all(|&d| d.is_finite() && d > 1e-6),
            "collapsed spring span",
        )?;
        Ok(Self {
            velocity: vec![Vec3::ZERO; points.len()],
            points,
            rest,
            bends,
        })
    }
    pub fn points(&self) -> &[Vec3] {
        &self.points
    }
    /// Semi-implicit prediction + XPBD distance and two-hop bend constraints.
    /// Multipliers reset per substep; compliance is independent of iteration count.
    /// Contact is applied *after* elastic constraints, never during rendering.
    pub fn advance(
        &mut self,
        pin: Vec3,
        cfg: &PhysicsSimConfig,
        proxy: Option<&MeshCollider>,
    ) -> Result<ContactStats> {
        proxy_for(cfg, proxy)?;
        let c = cfg.contact;
        let s = cfg.spring;
        let n = self.points.len();
        let r = s.thickness_m * 0.5;
        check(
            pin.is_finite() && pin.z - r >= c.floor_z_m && self.points[0].z - r >= c.floor_z_m,
            "pin conflicts with floor",
        )?;
        check(
            n * cfg.substeps as usize * cfg.iterations as usize <= 2_000_000,
            "spring solver budget exceeded",
        )?;
        let dt = cfg.timestep_s / f32::from(cfg.substeps);
        let inv_mass = s.mass_kg.recip();
        let damping = (-dt * s.damping_ns_m * inv_mass).exp();
        let mut points = self.points.clone();
        let mut velocity = self.velocity.clone();
        let start = points[0];
        let mut stats = ContactStats::default();
        for sub in 1..=cfg.substeps {
            let previous = points.clone();
            points[0] = if sub == cfg.substeps {
                pin
            } else {
                start.lerp(pin, f32::from(sub) / f32::from(cfg.substeps))
            };
            for i in 1..n {
                velocity[i] = velocity[i] * damping + cfg.gravity_m_s2 * dt;
                points[i] += velocity[i] * dt;
            }
            let mut multipliers = vec![0.; 2 * n];
            let mut normals = vec![Vec3::ZERO; n];
            for _ in 0..cfg.iterations {
                for (j, (rest, stiffness)) in [
                    (&self.rest, s.stiffness_n_m),
                    (&self.bends, s.bend_stiffness_n_m),
                ]
                .into_iter()
                .enumerate()
                {
                    if stiffness == 0. {
                        continue;
                    }
                    let compliance = 1. / (stiffness * dt * dt);
                    for (i, &target) in rest.iter().enumerate() {
                        let b = i + j + 1;
                        let delta = points[b] - points[i];
                        let span = delta.length();
                        if span < 1e-12 {
                            continue;
                        }
                        let wa = if i == 0 { 0. } else { inv_mass };
                        let lambda = &mut multipliers[j * n + i];
                        let dl = (-(span - target) - compliance * *lambda)
                            / (wa + inv_mass + compliance);
                        *lambda += dl;
                        let corr = delta * (dl / span);
                        points[i] -= wa * corr;
                        points[b] += inv_mass * corr;
                    }
                }
                for i in 1..n {
                    if let Some(tree) = proxy.filter(|_| c.use_mesh_proxy) {
                        if let Some((corr, normal)) = tree.resolve(previous[i], points[i], r) {
                            points[i] += corr;
                            normals[i] = normal;
                            stats.proxy_contacts += 1;
                        }
                    }
                    if points[i].z - r < c.floor_z_m {
                        points[i].z = c.floor_z_m + r;
                        if points[i].z - r < c.floor_z_m {
                            points[i].z = points[i].z.next_up();
                        }
                        normals[i] = Vec3::Z;
                        stats.floor_contacts += 1;
                    }
                }
            }
            for i in 1..n {
                let v = (points[i] - previous[i]) / dt;
                velocity[i] = if normals[i] == Vec3::ZERO {
                    v
                } else {
                    let normal = normals[i];
                    // Preserve incoming normal momentum for restitution and friction.
                    respond(
                        v - normal * v.dot(normal) + normal * velocity[i].dot(normal).min(0.),
                        normal,
                        c,
                    )
                };
            }
        }
        stats.minimum_z_m = points.iter().map(|p| p.z - r).fold(f32::INFINITY, f32::min);
        stats.max_strain = points
            .windows(2)
            .zip(&self.rest)
            .map(|(p, l)| (p[0].distance(p[1]) / l - 1.).abs())
            .fold(0., f32::max);
        check(
            points.iter().chain(&velocity).all(|v| v.is_finite())
                && stats.minimum_z_m >= c.floor_z_m
                && stats.max_strain.is_finite(),
            "solver diverged",
        )?;
        self.points = points;
        self.velocity = velocity;
        Ok(stats)
    }
}
