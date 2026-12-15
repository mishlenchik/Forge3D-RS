//! Convex 6-DOF bodies. Collision axes are face normals plus cross products
//! of non-coplanar edges. Contact impulses use the closed hull's volume inertia,
//! not a point mass or a bounding box. All values here are authored Z-up.
use super::{
    add_report, rotation_to_engine, to_engine, BodyReport, Budget, Drive, SimulationReport,
};
use crate::{check, topology, HalfEdgeMesh, MeshCollider};
use forge_core::{Mesh, Part, PhysicsSimConfig, Result, RigidContactConfig, SceneBody, Transform};
use glam::{DMat3, DMat4, DQuat, DVec3};

mod gauss;
mod sweep;
use gauss::{EdgeArc, GaussMap};

const SKIN: f64 = 1.0e-8;

#[derive(Clone, Copy)]
struct Plane {
    normal: DVec3,
    offset: f64,
}

fn outer(v: DVec3) -> DMat3 {
    DMat3::from_cols(v * v.x, v * v.y, v * v.z)
}

/// Integrate signed tetrahedra around a nearby origin to avoid cancellation
/// for small bodies far from the scene origin. Inertia is about the true COM.
fn mass_properties(mesh: &Mesh, mass: f64) -> Result<(DVec3, DMat3)> {
    let bounds = mesh.bounds().expect("validated convex mesh");
    let origin = (bounds.min.as_dvec3() + bounds.max.as_dvec3()) * 0.5;
    let mut volume = 0.;
    let mut moment = DVec3::ZERO;
    let mut second = DMat3::ZERO;
    for tri in mesh.triangles() {
        let [a, b, c] = tri.map(|i| mesh.positions[i as usize].as_dvec3() - origin);
        let v = a.dot(b.cross(c)) / 6.;
        let sum = a + b + c;
        volume += v;
        moment += v * sum / 4.;
        second += (outer(a) + outer(b) + outer(c) + outer(sum)) * (v / 20.);
    }
    check(
        volume.is_finite() && volume > 1e-18,
        "rigid body requires positive volume and exterior winding",
    )?;
    let center = moment / volume;
    let covariance = (second * volume.recip() - outer(center)) * mass;
    let trace = covariance.x_axis.x + covariance.y_axis.y + covariance.z_axis.z;
    let inertia = DMat3::IDENTITY * trace - covariance;
    check(
        inertia.determinant() > 0. && inertia.inverse().is_finite(),
        "singular rigid inertia",
    )?;
    Ok((center + origin, inertia.inverse()))
}

#[derive(Clone, Copy)]
struct Pose {
    center: DVec3,
    rotation: DQuat,
}

impl Pose {
    fn point(self, local: DVec3) -> DVec3 {
        self.center + self.rotation * local
    }
}

pub(super) struct Rigid {
    pub slot: usize,
    pub driver: Drive,
    origin: DVec3,
    shape: Vec<DVec3>,
    planes: Vec<Plane>,
    edges: Vec<DVec3>,
    gauss: GaussMap,
    inverse_mass: f64,
    inverse_inertia: DMat3,
    pose: Pose,
    old: Pose,
    velocity: DVec3,
    omega: DVec3,
    radius: f64,
    inner_radius: f64,
}

#[derive(Clone, Copy)]
struct Contact {
    normal: DVec3, // from A to B, or static support to dynamic body
    point: DVec3,
    depth: f64,
    patch: bool,
}

impl Rigid {
    pub fn new(
        slot: usize,
        spec: &SceneBody,
        top: &HalfEdgeMesh,
        driver: Drive,
        position: DVec3,
    ) -> Result<Self> {
        let mesh = &top.mesh;
        check(
            top.closed()
                && mesh.positions.len() <= super::estimate::RIGID_VERTICES
                && mesh.faces.len() <= super::estimate::RIGID_FACES,
            "expected closed convex body (at most 2048 welded vertices and 4096 faces)",
        )?;
        let (origin, inverse_inertia) = mass_properties(mesh, f64::from(spec.mass_kg))?;
        let shape: Vec<_> = mesh
            .positions
            .iter()
            .map(|v| v.as_dvec3() - origin)
            .collect();
        let radius = shape.iter().map(|v| v.length()).fold(0f64, f64::max);
        let epsilon = radius * 4e-6;
        let mut planes: Vec<Plane> = vec![];
        let mut normals = Vec::with_capacity(mesh.faces.len());
        for face in &mesh.faces {
            let normal = topology::area_vector(mesh, face).normalize();
            let offset = normal.dot(shape[face[0] as usize]);
            check(
                offset > 0. && shape.iter().all(|p| normal.dot(*p) <= offset + epsilon),
                "nonconvex rigid body: supply a convex proxy instead",
            )?;
            normals.push(normal);
            if !planes
                .iter()
                .any(|p| p.normal.dot(normal) > 1. - 1e-12 && (p.offset - offset).abs() <= epsilon)
            {
                planes.push(Plane { normal, offset });
            }
        }
        let mut edges: Vec<DVec3> = vec![];
        let mut arcs = vec![];
        for (i, h) in top.half_edges.iter().enumerate() {
            let Some(twin) = h.twin else { continue };
            let other = &top.half_edges[twin];
            if i >= twin || normals[h.face].dot(normals[other.face]) >= 1. - 1e-12 {
                continue;
            }
            let axis = (shape[h.origin as usize] - shape[other.origin as usize]).normalize();
            arcs.push(EdgeArc::new(i, axis, normals[h.face], normals[other.face]));
            if !edges.iter().any(|n| n.dot(axis).abs() >= 1. - 1e-12) {
                edges.push(axis);
            }
        }
        // A sphere fully inside every actual fan triangle gives a lower
        // bound on directional support, even on slightly nonplanar faces.
        let inner_radius = mesh
            .triangles()
            .map(|indices| {
                let [a, b, c] = indices.map(|j| shape[j as usize]);
                (b - a).cross(c - a).normalize_or_zero().dot(a)
            })
            .fold(radius, f64::min);
        let origin = origin + position;
        let pose = Pose {
            center: origin,
            rotation: DQuat::IDENTITY,
        };
        let kinematic = driver.active();
        check(
            !kinematic || spec.velocity_m_s == forge_core::Vec3::ZERO,
            "driven rigid bodies cannot specify initial velocity",
        )?;
        Ok(Self {
            slot,
            driver,
            origin,
            shape,
            inner_radius: (inner_radius - epsilon).max(0.),
            planes,
            edges,
            gauss: GaussMap::new(arcs),
            inverse_mass: if kinematic {
                0.
            } else {
                f64::from(spec.mass_kg).recip()
            },
            inverse_inertia: if kinematic {
                DMat3::ZERO
            } else {
                inverse_inertia
            },
            pose,
            old: pose,
            velocity: spec.velocity_m_s.as_dvec3(),
            omega: DVec3::ZERO,
            radius,
        })
    }

    pub fn predict(&mut self, dt: f64, gravity: DVec3, motion: Option<(DVec3, DQuat)>) {
        self.old = self.pose;
        if let Some((delta, rotation)) = motion {
            self.pose = Pose {
                center: self.origin + delta,
                rotation,
            };
            self.velocity = (self.pose.center - self.old.center) / dt;
            let mut change = self.pose.rotation * self.old.rotation.conjugate();
            if change.w < 0. {
                change = -change;
            }
            self.omega = change.to_scaled_axis() / dt;
        } else {
            self.velocity += gravity * dt;
            self.pose.center += self.velocity * dt;
            self.pose.rotation =
                (DQuat::from_scaled_axis(self.omega * dt) * self.pose.rotation).normalize();
        }
    }

    fn angular_response(&self, torque: DVec3) -> DVec3 {
        let q = self.pose.rotation;
        q * (self.inverse_inertia * (q.conjugate() * torque))
    }

    fn velocity_at(&self, p: DVec3) -> DVec3 {
        self.velocity + self.omega.cross(p - self.pose.center)
    }

    fn response(&self, p: DVec3, n: DVec3) -> f64 {
        let lever = (p - self.pose.center).cross(n);
        self.inverse_mass + lever.dot(self.angular_response(lever))
    }

    // A symmetric face impact has zero torque. Ignore round-off when the
    // line of action passes through the COM, rather than accumulating the
    // sign of the last bit into a spurious tipping moment.
    fn contact_torque(&self, p: DVec3, impulse: DVec3) -> DVec3 {
        let torque = (p - self.pose.center).cross(impulse);
        if torque.length_squared() <= 1e-24 * self.radius.powi(2) * impulse.length_squared() {
            DVec3::ZERO
        } else {
            torque
        }
    }

    fn project(&mut self, p: DVec3, impulse: DVec3) {
        if self.inverse_mass == 0. {
            return;
        }
        let angular = self.angular_response(self.contact_torque(p, impulse));
        self.pose.center += impulse * self.inverse_mass;
        self.pose.rotation = (DQuat::from_scaled_axis(angular.clamp_length_max(0.25))
            * self.pose.rotation)
            .normalize();
    }

    fn kick(&mut self, p: DVec3, impulse: DVec3) {
        self.velocity += impulse * self.inverse_mass;
        self.omega += self.angular_response(self.contact_torque(p, impulse));
    }

    fn support(&self, axis: DVec3) -> (f64, f64) {
        let local = self.pose.rotation.conjugate() * axis;
        let mut low = f64::INFINITY;
        let mut high = f64::NEG_INFINITY;
        for &p in &self.shape {
            let d = p.dot(local);
            low = low.min(d);
            high = high.max(d);
        }
        let offset = self.pose.center.dot(axis);
        (low + offset, high + offset)
    }

    /// Extremal support points projected onto the contact plane. Use the
    /// footprint overlap rather than choosing an arbitrary vertex on a flat
    /// face, which would inject torque into a stationary stack.
    fn support_patch(&self, axis: DVec3, at: f64, u: DVec3, v: DVec3) -> [f64; 4] {
        let mut bounds = [
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        let margin = SKIN.max((self.radius * 2e-4).min(5e-4));
        for &p in &self.shape {
            let p = self.pose.point(p);
            if (p.dot(axis) - at).abs() <= margin {
                let x = p.dot(u);
                let y = p.dot(v);
                bounds[0] = bounds[0].min(x);
                bounds[1] = bounds[1].max(x);
                bounds[2] = bounds[2].min(y);
                bounds[3] = bounds[3].max(y);
            }
        }
        bounds
    }

    /// Verify the pressure point against the actual convex support face,
    /// not just its bounding rectangle in the contact plane.
    fn supports(&self, point: DVec3, outward: DVec3) -> bool {
        let local = self.pose.rotation.conjugate();
        let direction = local * outward;
        let Some(face) = self
            .planes
            .iter()
            .find(|f| f.normal.dot(direction) > 1. - 1e-8)
        else {
            return false;
        };
        let p = local * (point - self.pose.center);
        let projected =
            p + direction * ((face.offset - face.normal.dot(p)) / face.normal.dot(direction));
        self.planes
            .iter()
            .all(|f| f.normal.dot(projected) <= f.offset + 2e-6 * self.radius)
    }

    fn wrench_response(&self, p: DVec3, n: DVec3, u: DVec3, v: DVec3, force: DVec3) -> DVec3 {
        let lever = (p - self.pose.center).cross(n);
        let angular = self.angular_response(lever * force.x + u * force.y + v * force.z);
        DVec3::new(
            self.inverse_mass * force.x + lever.dot(angular),
            u.dot(angular),
            v.dot(angular),
        )
    }

    /// Precondition resting stacks bottom-up. A vertical load line must pass
    /// through the *actual* upper and lower faces of every stationary hull
    /// beneath the new body. Convexity then guarantees a complete compressive
    /// support column. A tilted, sliding, rotating, driven or overhanging body
    /// takes the ordinary two-body impulse path instead. No lateral damping.
    pub fn settle_columns(
        bodies: &mut [Self],
        cfg: &PhysicsSimConfig,
        proxy: Option<&MeshCollider>,
        budget: &mut Budget,
        report: &mut SimulationReport,
    ) -> Result<()> {
        struct Support {
            id: usize,
            parent: Option<usize>,
            top: f64,
        }
        let mut columns = Vec::<Support>::new();
        let mut order: Vec<_> = (0..bodies.len()).collect();
        order.sort_by(|&i, &j| bodies[i].pose.center.z.total_cmp(&bodies[j].pose.center.z));
        for i in order {
            let b = &bodies[i];
            if b.inverse_mass == 0.
                || b.velocity.z > 0.
                || b.velocity.truncate().length_squared() > 1e-18
                || b.omega.length_squared() > 1e-18
                || !b.supports(b.pose.center, -DVec3::Z)
            {
                continue;
            }
            let (bottom, top) = b.support(DVec3::Z);
            let old_bottom = bottom + b.old.center.z - b.pose.center.z;
            let mut level = f64::from(cfg.contact.floor_z_m);
            let mut parent = None;
            'candidate: for (j, other) in columns.iter().enumerate() {
                if other.top <= level || other.top < bottom - SKIN || other.top > old_bottom + SKIN
                {
                    continue;
                }
                let mut ancestor = Some(j);
                while let Some(k) = ancestor {
                    let lower = &bodies[columns[k].id];
                    budget.charge(2 * lower.planes.len())?;
                    if !lower.supports(b.pose.center, DVec3::Z)
                        || !lower.supports(b.pose.center, -DVec3::Z)
                    {
                        continue 'candidate;
                    }
                    ancestor = columns[k].parent;
                }
                level = other.top;
                parent = Some(j);
            }
            if level < bottom - SKIN || level > old_bottom + SKIN {
                continue;
            }
            let b = &mut bodies[i];
            // A triangle platform along the sweep takes precedence over the floor.
            if let Some(collider) = proxy {
                if b.sweep_proxy(cfg, collider, budget, report)? {
                    continue;
                }
            }
            b.pose.center.z += level - bottom;
            b.velocity.z = if b.velocity.z < -0.15 {
                -b.velocity.z * f64::from(cfg.contact.restitution)
            } else {
                0.
            };
            if parent.is_some() {
                report.body_contacts += 1;
            } else {
                report.floor_contacts += 1;
            }
            if b.velocity.z == 0. {
                columns.push(Support {
                    id: i,
                    parent,
                    top: level + (top - bottom),
                });
            }
        }
        Ok(())
    }

    fn contact(&self, b: &Self, budget: &mut Budget) -> Result<Option<Contact>> {
        if self.pose.center.distance_squared(b.pose.center)
            > (self.radius + b.radius + SKIN).powi(2)
        {
            return Ok(None);
        }
        let mut depth = f64::INFINITY;
        let mut axis = DVec3::ZERO;
        let inner = self.inner_radius + b.inner_radius;
        let delta = b.pose.center - self.pose.center;
        let overlapping = self.visit_axes(b, budget, |n, budget| {
            // The projected inner spheres overlap by at least this much.
            // A direction unable to improve the minimum cannot separate.
            if inner - delta.dot(n).abs() > depth {
                return Ok(true);
            }

            budget.charge(self.shape.len() + b.shape.len())?;
            let (lo, hi) = self.support(n);
            let (min, max) = b.support(n);
            let forward = hi - min;
            let backward = max - lo;
            if forward.min(backward) < -SKIN {
                return Ok(false);
            }
            if forward.min(backward) < depth {
                if forward <= backward {
                    axis = n;
                    depth = forward;
                } else {
                    axis = -n;
                    depth = backward;
                }
            }
            Ok(true)
        })?;
        if !overlapping {
            return Ok(None);
        }
        self.manifold(b, axis, depth).map(Some)
    }

    fn manifold(&self, b: &Self, axis: DVec3, depth: f64) -> Result<Contact> {
        let a_max = self.support(axis).1;
        let b_min = b.support(axis).0;
        let u = axis.any_orthonormal_vector();
        let v = axis.cross(u);
        let a = self.support_patch(axis, a_max, u, v);
        let b = b.support_patch(axis, b_min, u, v);
        let center = |k: usize| (a[k].max(b[k]) + a[k + 1].min(b[k + 1])) * 0.5;
        let point = axis * ((a_max + b_min) * 0.5) + u * center(0) + v * center(2);
        check(
            point.is_finite() && depth.is_finite(),
            "invalid contact manifold",
        )?;
        Ok(Contact {
            normal: axis,
            point,
            depth: depth.max(0.),
            patch: true,
        })
    }

    pub fn collide(
        &mut self,
        b: &mut Self,
        cfg: &PhysicsSimConfig,
        budget: &mut Budget,
    ) -> Result<bool> {
        let Some(hit) = self.contact(b, budget)? else {
            return Ok(false);
        };
        check(
            self.inverse_mass + b.inverse_mass > 0. || hit.depth <= SKIN,
            "two prescribed rigid motions conflict",
        )?;
        if self.inverse_mass + b.inverse_mass > 0. {
            resolve(Some(self), b, hit, cfg.contact);
        }
        Ok(true)
    }

    /// Resolve a particle against the convex half-spaces. The weighted
    /// correction and opposing impulse provide two-way coupling.
    pub fn particle(
        &mut self,
        p: &mut DVec3,
        previous: DVec3,
        inverse_mass: f64,
        radius: f64,
        dt: f64,
        budget: &mut Budget,
    ) -> Result<bool> {
        if p.distance_squared(self.pose.center) > (self.radius + radius).powi(2) {
            return Ok(false);
        }
        budget.charge(self.planes.len())?;
        let local = self.pose.rotation.conjugate() * (*p - self.pose.center);
        let mut depth = f64::INFINITY;
        let mut n = DVec3::ZERO;
        for plane in &self.planes {
            let d = radius + plane.offset - plane.normal.dot(local);
            if d <= 0. {
                return Ok(false);
            }
            if d < depth {
                depth = d;
                n = self.pose.rotation * plane.normal;
            }
        }
        let at = *p - n * radius;
        let total = self.response(at, n) + inverse_mass;
        check(total > 0., "pinned vertex conflicts with kinematic body")?;
        let impulse = n * (depth / total);
        let speed = ((*p - previous) / dt - self.velocity_at(at)).dot(n);
        self.project(at, -impulse);
        *p += impulse * inverse_mass;
        if speed < 0. {
            self.kick(at, n * (speed / total));
        }
        Ok(true)
    }

    fn sweep_proxy(
        &mut self,
        cfg: &PhysicsSimConfig,
        collider: &MeshCollider,
        budget: &mut Budget,
        report: &mut SimulationReport,
    ) -> Result<bool> {
        let mut best = 0.;
        let mut sum = DVec3::ZERO;
        let mut normal = DVec3::ZERO;
        let mut count = 0.;
        for &x in &self.shape {
            let p = self.pose.point(x);
            if let Some((delta, n)) =
                collider.resolve_metered(self.old.point(x).as_vec3(), p.as_vec3(), 0., budget)?
            {
                let d = f64::from(delta.length());
                if d > best + SKIN {
                    (sum, normal, count) = (DVec3::ZERO, n.as_dvec3(), 0.);
                    best = d;
                }
                if d >= best - SKIN && normal.dot(n.as_dvec3()) > 0.9999 {
                    sum += p;
                    count += 1.;
                }
            }
        }
        if count > 0. {
            check(
                self.inverse_mass > 0.,
                "prescribed rigid motion conflicts with proxy",
            )?;
            let hit = Contact {
                normal: normal.normalize(),
                point: sum / count,
                depth: best,
                patch: false,
            };
            resolve(None, self, hit, cfg.contact);
            report.proxy_contacts += 1;
        }

        Ok(count > 0.)
    }

    pub fn environment(
        &mut self,
        cfg: &PhysicsSimConfig,
        proxy: Option<&MeshCollider>,
        budget: &mut Budget,
        report: &mut SimulationReport,
    ) -> Result<()> {
        if let Some(collider) = proxy {
            self.sweep_proxy(cfg, collider, budget, report)?;
        }
        let low = self.support(DVec3::Z).0;
        let penetration = f64::from(cfg.contact.floor_z_m) - low;
        if penetration >= -SKIN {
            check(
                self.inverse_mass > 0. || penetration <= SKIN,
                "prescribed rigid motion conflicts with floor",
            )?;
            if self.inverse_mass > 0. {
                let [x0, x1, y0, y1] = self.support_patch(DVec3::Z, low, DVec3::X, DVec3::Y);
                let hit = Contact {
                    normal: DVec3::Z,
                    point: DVec3::new((x0 + x1) * 0.5, (y0 + y1) * 0.5, low),
                    depth: penetration.max(0.),
                    patch: true,
                };
                resolve(None, self, hit, cfg.contact);
                report.floor_contacts += 1;
            }
        }
        Ok(())
    }

    pub fn finish(&mut self, floor: f64) -> Result<()> {
        let low = self.support(DVec3::Z).0;
        self.pose.center.z += (floor - low).max(0.);
        check(
            self.pose.center.is_finite()
                && self.pose.rotation.is_finite()
                && self.velocity.is_finite()
                && self.omega.is_finite(),
            "rigid simulation diverged",
        )
    }

    pub fn publish(
        &self,
        part: &mut Part,
        parent: DMat4,
        spec: &SceneBody,
        frame: super::SolverFrame,
    ) -> Result<BodyReport> {
        let q = rotation_to_engine(self.pose.rotation);
        let origin = to_engine(self.origin);
        let center = to_engine(self.pose.center);
        let inv = parent.inverse();
        let current = part.transform.resolved();
        // Preserve the original TRS (including reflected scales) when the
        // motion is translational. For a rotating child verify that its local
        // matrix still has a TRS representation rather than silently shearing.
        if q == DQuat::IDENTITY {
            part.transform.translation = (part.transform.translation.as_dvec3()
                + inv.transform_vector3(center - origin))
            .as_vec3();
        } else {
            let delta = DMat4::from_rotation_translation(q, center - q * origin);
            let local = (inv * delta * parent * current.matrix().as_dmat4()).as_mat4();
            let (scale, rotation, translation) = local.to_scale_rotation_translation();
            let next = Transform {
                translation,
                rotation: rotation.normalize(),
                rotation_deg: None,
                scale,
            };
            let tolerance = 5e-5 * scale.abs().max_element().max(1.);
            check(
                next.matrix().abs_diff_eq(local, tolerance),
                "rigid motion would shear a non-uniformly scaled parent",
            )?;
            part.transform = next;
        }
        let mut report = add_report(spec, frame.absolute(self.pose.center), self.velocity)?;
        report.angular_velocity_rad_s = self.omega.as_vec3();
        check(
            report.angular_velocity_rad_s.is_finite(),
            "angular velocity overflow",
        )?;
        Ok(report)
    }
}

/// A finite face can transfer a normal impulse and two tilt moments. Solve
/// their coupled response, then express the wrench as a *single* normal
/// impulse at its center of pressure. An overhanging support cannot pull:
/// if that point is outside either convex face, keep the point contact.
fn face_impulse(
    a: Option<&Rigid>,
    b: &Rigid,
    hit: Contact,
    speed_change: f64,
    angular_change: DVec3,
) -> Option<(DVec3, f64)> {
    if !hit.patch {
        return None;
    }
    let p = hit.point;
    let n = hit.normal;
    let u = n.any_orthonormal_vector();
    let v = n.cross(u);
    let response = |force: DVec3| {
        b.wrench_response(p, n, u, v, force)
            + a.map_or(DVec3::ZERO, |body| body.wrench_response(p, n, u, v, force))
    };
    let matrix = DMat3::from_cols(response(DVec3::X), response(DVec3::Y), response(DVec3::Z));
    let target = DVec3::new(speed_change, u.dot(angular_change), v.dot(angular_change));
    let force = matrix.inverse() * target;
    if !force.is_finite() || force.x <= 0. {
        return None;
    }
    let center = p + (u * -force.z + v * force.y) / force.x;
    if !b.supports(center, -n) || a.is_some_and(|body| !body.supports(center, n)) {
        return None;
    }
    Some((center, force.x))
}

fn resolve(mut a: Option<&mut Rigid>, b: &mut Rigid, hit: Contact, cfg: RigidContactConfig) {
    let Contact {
        normal: n,
        point: p,
        depth,
        ..
    } = hit;
    let response = |a: Option<&Rigid>, b: &Rigid, at: DVec3, dir: DVec3| {
        b.response(at, dir) + a.map_or(0., |body| body.response(at, dir))
    };
    if depth > 0. && face_impulse(a.as_deref(), b, hit, depth, DVec3::ZERO).is_some() {
        // Split position projection should not itself tilt two flush faces.
        let inv = a.as_deref().map_or(0., |body| body.inverse_mass);
        let translation = n * (depth / (inv + b.inverse_mass));
        if let Some(body) = a.as_deref_mut() {
            body.pose.center -= translation * inv;
        }
        b.pose.center += translation * b.inverse_mass;
    } else if depth > 0. {
        let correction = n * (depth / response(a.as_deref(), b, p, n));
        if let Some(body) = a.as_deref_mut() {
            body.project(p, -correction);
        }
        b.project(p, correction);
    }
    let relative = |a: Option<&Rigid>, b: &Rigid, at: DVec3| {
        b.velocity_at(at) - a.map_or(DVec3::ZERO, |body| body.velocity_at(at))
    };
    let speed = relative(a.as_deref(), b, p).dot(n);
    if speed >= 0. {
        return;
    }
    let bounce = if speed < -0.15 {
        f64::from(cfg.restitution)
    } else {
        0.
    };
    let delta = -(1. + bounce) * speed;
    let align = a.as_deref().map_or(DVec3::ZERO, |body| body.omega) - b.omega;
    let (point, impulse) = face_impulse(a.as_deref(), b, hit, delta, align)
        .unwrap_or_else(|| (p, delta / response(a.as_deref(), b, p, n)));
    if let Some(body) = a.as_deref_mut() {
        body.kick(point, -n * impulse);
    }
    b.kick(point, n * impulse);
    let v = relative(a.as_deref(), b, point);
    let tangent = v - n * v.dot(n);
    if let Some(t) = tangent.try_normalize() {
        let friction = (tangent.length() / response(a.as_deref(), b, point, t))
            .min(f64::from(cfg.friction) * impulse);
        if let Some(body) = a {
            body.kick(point, t * friction);
        }
        b.kick(point, -t * friction);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{primitive, Primitive};
    use forge_core::Vec3;
    #[test]
    fn box_inertia_is_independent_of_render_seams_and_world_offset() {
        let mut mesh = primitive(&Primitive::Box {
            size: Vec3::new(2., 4., 6.),
        })
        .unwrap();
        let offset = Vec3::new(-10_000., 40_000., -2_000.);
        for p in &mut mesh.positions {
            *p += offset;
        }
        let (center, inverse) = mass_properties(&mesh, 12.).unwrap();
        assert!(center.abs_diff_eq(offset.as_dvec3(), 1e-10));
        let reference = DMat3::from_diagonal(DVec3::new(52., 40., 20.));
        assert!(inverse.inverse().abs_diff_eq(reference, 1e-10));
    }
}
