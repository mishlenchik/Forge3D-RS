//! Welded surface particles. Structural, diagonal and opposite-face links
//! are XPBD distance constraints; each closed soft shell also has its own
//! volume constraint. UV splits map back to the same particle on publication.
pub(super) mod surface;
use super::rigid::Rigid;
use super::{add_report, to_engine, BodyReport, Budget, Drive, SimulationReport};
use crate::{check, pair, topology, HalfEdgeMesh, MeshCollider};
use forge_core::{ForgeError, Part, PhysicsSimConfig, Result, SceneBody, SceneBodyKind};
use glam::{DMat4, DQuat, DVec3};
use std::collections::{BTreeMap, HashMap};

struct Link {
    a: usize,
    b: usize,
    rest: f64,
    bend: bool,
    lambda: f64,
}

type Tri = [usize; 3];

struct Volume {
    vertices: Vec<usize>,
    triangles: Vec<Tri>,
    rest: f64,
}

fn volume(points: &[DVec3], triangles: &[Tri]) -> f64 {
    let origin = points[triangles[0][0]];
    triangles
        .iter()
        .map(|&f| {
            let [a, b, c] = f.map(|i| points[i] - origin);
            a.dot(b.cross(c))
        })
        .sum::<f64>()
        / 6.
}

impl Volume {
    /// The gradient sum vanishes on a closed surface; translating the
    /// reference origin near the body therefore preserves the derivative.
    fn project(
        &self,
        points: &mut [DVec3],
        weights: &[f64],
        gradients: &mut [DVec3],
    ) -> Result<()> {
        let origin = points[self.triangles[0][0]];
        let mut six_volume = 0.;
        for &[i, j, k] in &self.triangles {
            let [a, b, c] = [i, j, k].map(|id| points[id] - origin);
            gradients[i] += b.cross(c);
            gradients[j] += c.cross(a);
            gradients[k] += a.cross(b);
            six_volume += a.dot(b.cross(c));
        }
        // The shell list contains each free or pinned vertex exactly once.
        let mut denominator = 0.;
        for &i in &self.vertices {
            denominator += weights[i] * gradients[i].length_squared();
        }
        let error = six_volume - 6. * self.rest;
        if denominator > 0. {
            for &i in &self.vertices {
                points[i] -= gradients[i] * (weights[i] * error / denominator);
            }
        } else {
            check(
                error.abs() <= self.rest * 1e-5,
                "unsatisfiable soft volume constraint",
            )?;
        }
        for &i in &self.vertices {
            gradients[i] = DVec3::ZERO;
        }
        Ok(())
    }
}

fn volumes(top: &HalfEdgeMesh, points: &[DVec3]) -> Result<Vec<Volume>> {
    check(top.closed(), "soft bodies require watertight shells")?;
    let mut result = Vec::new();
    let mut seen = vec![false; top.mesh.faces.len()];
    let mut used = vec![false; points.len()];
    for seed in 0..seen.len() {
        if seen[seed] {
            continue;
        }
        let mut stack = vec![seed];
        let mut triangles = Vec::new();
        let mut vertices = Vec::new();
        seen[seed] = true;
        while let Some(i) = stack.pop() {
            let face = &top.mesh.faces[i];
            for j in 1..face.len() - 1 {
                triangles.push([face[0] as usize, face[j] as usize, face[j + 1] as usize]);
            }
            for (j, &id) in face.iter().enumerate() {
                if !used[id as usize] {
                    used[id as usize] = true;
                    vertices.push(id as usize);
                }
                if let Some(twin) = top.half_edges[top.face_heads[i] + j].twin {
                    let other = top.half_edges[twin].face;
                    if !seen[other] {
                        seen[other] = true;
                        stack.push(other);
                    }
                }
            }
        }
        let rest = volume(points, &triangles);
        check(
            rest.is_finite() && rest > 1e-18,
            "soft shell requires positive volume and exterior winding",
        )?;
        result.push(Volume {
            vertices,
            triangles,
            rest,
        });
    }
    Ok(result)
}

fn links(top: &HalfEdgeMesh, points: &[DVec3]) -> Result<Vec<Link>> {
    let mut opposite = BTreeMap::new();
    let mut edges = BTreeMap::new();
    for [a, b, c] in top.mesh.triangles() {
        for (i, j, k) in [(a, b, c), (b, c, a), (c, a, b)] {
            let edge = pair(i, j);
            edges.insert(edge, false);
            if let Some(other) = opposite.insert(edge, k) {
                if k != other {
                    edges.entry(pair(k, other)).or_insert(true);
                }
            }
        }
    }
    for face in &top.mesh.faces {
        if let [_, b, _, d] = face.as_slice() {
            // Both diagonals of a quad resist in-plane shear symmetrically.
            edges.insert(pair(*b, *d), false);
        }
    }
    edges
        .into_iter()
        .map(|((a, b), bend)| {
            let (a, b) = (a as usize, b as usize);
            let rest = points[a].distance(points[b]);
            check(
                rest > 1e-10 && rest.is_finite(),
                "collapsed deformable spring",
            )?;
            Ok(Link {
                a,
                b,
                rest,
                bend,
                lambda: 0.,
            })
        })
        .collect()
}

pub(super) struct Elastic {
    pub slot: usize,
    pub driver: Drive,
    origin: DVec3,
    bind: Vec<DVec3>,
    points: Vec<DVec3>,
    previous: Vec<DVec3>,
    velocity: Vec<DVec3>,
    normals: Vec<DVec3>,
    weights: Vec<f64>,
    links: Vec<Link>,
    triangles: Vec<Tri>,
    neighbors: Vec<Vec<usize>>,
    volumes: Vec<Volume>,
    gradients: Vec<DVec3>,
    source: Vec<u32>,
    radius: f64,
}

impl Elastic {
    pub fn new(
        slot: usize,
        spec: &SceneBody,
        top: HalfEdgeMesh,
        driver: Drive,
        cfg: &PhysicsSimConfig,
        position: DVec3,
    ) -> Result<Self> {
        let mut points: Vec<_> = top.mesh.positions.iter().map(|p| p.as_dvec3()).collect();
        let n = points.len();
        check(
            !driver.active() || !spec.pinned_vertices.is_empty(),
            "driven cloth or soft bodies require pins",
        )?;
        let mut weights = vec![n as f64 / f64::from(spec.mass_kg); n];
        for &i in &spec.pinned_vertices {
            weights[top.source_vertices[i as usize] as usize] = 0.;
        }
        check(
            weights.iter().any(|&w| w > 0.),
            "deformable body must have a free particle",
        )?;
        let links = links(&top, &points)?;
        let triangles = top
            .mesh
            .triangles()
            .map(|f| f.map(|i| i as usize))
            .collect();
        let mut neighbors = vec![vec![]; n];
        for link in &links {
            neighbors[link.a].push(link.b);
            neighbors[link.b].push(link.a);
        }
        for ring in &mut neighbors {
            ring.sort_unstable();
        }
        let volumes = if spec.kind == SceneBodyKind::SoftBody {
            volumes(&top, &points)?
        } else {
            vec![]
        };
        for p in &mut points {
            *p += position;
        }
        Ok(Self {
            slot,
            driver,
            origin: points.iter().sum::<DVec3>() / n as f64,
            bind: points.clone(),
            previous: points.clone(),
            points,
            weights,
            velocity: vec![spec.velocity_m_s.as_dvec3(); n],
            normals: vec![DVec3::ZERO; n],
            links,
            triangles,
            neighbors,
            volumes,
            gradients: vec![DVec3::ZERO; n],
            source: top.source_vertices,
            radius: 0.5 * f64::from(cfg.spring.thickness_m),
        })
    }

    pub fn predict(&mut self, dt: f64, cfg: &PhysicsSimConfig, motion: Option<(DVec3, DQuat)>) {
        self.previous.copy_from_slice(&self.points);
        self.normals.fill(DVec3::ZERO);
        for c in &mut self.links {
            c.lambda = 0.;
        }
        for (i, p) in self.points.iter_mut().enumerate() {
            if self.weights[i] == 0. {
                if let Some((offset, rotation)) = motion {
                    *p = self.origin + offset + rotation * (self.bind[i] - self.origin);
                }
            } else {
                let damping = (-dt * f64::from(cfg.spring.damping_ns_m) * self.weights[i]).exp();
                self.velocity[i] = self.velocity[i] * damping + cfg.gravity_m_s2.as_dvec3() * dt;
                *p += self.velocity[i] * dt;
            }
        }
    }

    pub fn project(&mut self, dt: f64, cfg: &PhysicsSimConfig) -> Result<()> {
        for link in &mut self.links {
            let stiffness = if link.bend {
                cfg.spring.bend_stiffness_n_m
            } else {
                cfg.spring.stiffness_n_m
            };
            if stiffness == 0. {
                continue;
            }
            let (i, j) = (link.a, link.b);
            let (wi, wj) = (self.weights[i], self.weights[j]);
            if wi + wj == 0. {
                continue;
            }
            let d = self.points[j] - self.points[i];
            let length = d.length();
            let axis = d
                .try_normalize()
                .unwrap_or_else(|| (self.bind[j] - self.bind[i]) / link.rest);
            let alpha = (f64::from(stiffness) * dt * dt).recip();
            let lambda = (-(length - link.rest) - alpha * link.lambda) / (wi + wj + alpha);
            link.lambda += lambda;
            self.points[i] -= wi * lambda * axis;
            self.points[j] += wj * lambda * axis;
        }
        for shell in &self.volumes {
            shell.project(&mut self.points, &self.weights, &mut self.gradients)?;
        }
        Ok(())
    }

    pub fn rigid(
        &mut self,
        body: &mut Rigid,
        dt: f64,
        budget: &mut Budget,
        report: &mut SimulationReport,
    ) -> Result<()> {
        budget.charge(self.points.len())?;
        for (i, p) in self.points.iter_mut().enumerate() {
            if body.particle(
                p,
                self.previous[i],
                self.weights[i],
                self.radius,
                dt,
                budget,
            )? {
                report.body_contacts += 1;
            }
        }
        Ok(())
    }

    /// Cross-body particle contact uses a deterministic cell walk near
    /// corners. Swept vertex/triangle contacts are solved separately.
    pub fn couple(
        &mut self,
        b: &mut Self,
        budget: &mut Budget,
        report: &mut SimulationReport,
    ) -> Result<()> {
        let distance = self.radius + b.radius;
        if distance == 0. {
            return Ok(());
        }
        budget.charge(self.points.len().saturating_mul(27) + b.points.len())?;
        let mut bins: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
        let cell = |p: DVec3| -> Result<[i64; 3]> {
            let k = (p / distance).floor();
            check(k.abs().max_element() < 1e15, "particle grid exceeded")?;
            Ok(k.as_i64vec3().to_array())
        };
        for (i, &p) in b.points.iter().enumerate() {
            bins.entry(cell(p)?).or_default().push(i);
        }
        for (i, p) in self.points.iter_mut().enumerate() {
            let [x, y, z] = cell(*p)?;
            for u in x - 1..=x + 1 {
                for v in y - 1..=y + 1 {
                    for w in z - 1..=z + 1 {
                        let Some(ids) = bins.get(&[u, v, w]) else {
                            continue;
                        };
                        budget.charge(ids.len())?;
                        for &j in ids {
                            let delta = *p - b.points[j];
                            let length = delta.length();
                            if length >= distance {
                                continue;
                            }
                            let normal = delta.try_normalize().unwrap_or(DVec3::Z);
                            let sum = self.weights[i] + b.weights[j];
                            check(sum > 0., "overlapping fixed cloth pins")?;
                            let correction = (distance - length) * normal / sum;
                            *p += self.weights[i] * correction;
                            b.points[j] -= b.weights[j] * correction;
                            report.body_contacts += 1;
                        }
                    }
                }
            }
        }
        Ok(())
    }

    pub fn environment(
        &mut self,
        cfg: &PhysicsSimConfig,
        proxy: Option<&MeshCollider>,
        budget: &mut Budget,
        report: &mut SimulationReport,
    ) -> Result<()> {
        let floor = f64::from(cfg.contact.floor_z_m) + self.radius;
        for (i, p) in self.points.iter_mut().enumerate() {
            let contact = match proxy {
                Some(tree) => tree.resolve_metered(
                    self.previous[i].as_vec3(),
                    p.as_vec3(),
                    self.radius as f32,
                    budget,
                )?,
                None => None,
            };
            if let Some((delta, n)) = contact {
                if self.weights[i] == 0. {
                    check(
                        delta.length() < 1e-6,
                        "pinned particle conflicts with proxy",
                    )?;
                } else {
                    *p += delta.as_dvec3();
                    self.normals[i] = n.as_dvec3();
                    report.proxy_contacts += 1;
                }
            }
            if p.z < floor {
                check(
                    self.weights[i] > 0.,
                    "pinned particle conflicts with floor or contact thickness",
                )?;
                p.z = floor;
                self.normals[i] = DVec3::Z;
                report.floor_contacts += 1;
            }
        }
        Ok(())
    }

    pub fn finish(&mut self, dt: f64, cfg: &PhysicsSimConfig) -> Result<()> {
        for (i, &p) in self.points.iter().enumerate() {
            let mut v = (p - self.previous[i]) / dt;
            let n = self.normals[i];
            if n != DVec3::ZERO {
                let normal_speed = self.velocity[i].dot(n).min(0.);
                let tangent = v - n * v.dot(n);
                let friction = (-normal_speed) * f64::from(cfg.contact.friction);
                let bounce = if normal_speed < -0.15 {
                    f64::from(cfg.contact.restitution)
                } else {
                    0.
                };
                v = tangent * (1. - friction / tangent.length().max(1e-15)).max(0.)
                    - n * normal_speed * bounce;
            }
            check(
                p.is_finite() && v.is_finite(),
                "nonfinite deformable trajectory",
            )?;
            self.velocity[i] = v;
        }
        Ok(())
    }

    pub fn publish(
        &self,
        part: &mut Part,
        parent: DMat4,
        spec: &SceneBody,
        frame: super::SolverFrame,
    ) -> Result<BodyReport> {
        let inverse = (parent * part.transform.matrix().as_dmat4()).inverse();
        let mesh = &mut part.mesh;
        for (dst, &i) in mesh.positions.iter_mut().zip(&self.source) {
            *dst = inverse
                .transform_point3(to_engine(self.points[i as usize]))
                .as_vec3();
        }
        topology::check_mesh(mesh)?;
        if !mesh.normals.is_empty() {
            // Preserve the source vertex order, seams and UVs. Rebuild area
            // normals per render vertex rather than welding a hard edge.
            let mut normals = vec![DVec3::ZERO; mesh.positions.len()];
            for face in &mesh.faces {
                let n = topology::area_vector(mesh, face);
                for &id in face {
                    normals[id as usize] += n;
                }
            }
            for (destination, n) in mesh.normals.iter_mut().zip(normals) {
                *destination = n
                    .try_normalize()
                    .ok_or_else(|| ForgeError("degenerate deformed normal".into()))?
                    .as_vec3();
            }
        }
        let n = self.points.len() as f64;
        let mut report = add_report(
            spec,
            frame.absolute(self.points.iter().sum::<DVec3>() / n),
            self.velocity.iter().sum::<DVec3>() / n,
        )?;
        report.max_strain = self
            .links
            .iter()
            .filter(|c| !c.bend)
            .map(|c| (self.points[c.a].distance(self.points[c.b]) / c.rest - 1.).abs())
            .fold(0., f64::max) as f32;
        check(report.max_strain.is_finite(), "nonfinite strain")?;
        if !self.volumes.is_empty() {
            let mut current = 0.;
            let mut rest = 0.;
            for shell in &self.volumes {
                let v = volume(&self.points, &shell.triangles);
                check(v.is_finite() && v > 0., "inverted soft shell")?;
                current += v;
                rest += shell.rest;
            }
            report.volume_ratio = Some(current / rest);
        }
        Ok(report)
    }
}
