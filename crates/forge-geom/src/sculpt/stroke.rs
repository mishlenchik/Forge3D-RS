use super::*;
use bvh::Index;
use glam::DVec3;
const MAX_DABS: usize = 16_384;
const MAX_HITS: usize = 6_000_000;
const MAX_PATH: usize = 1024;

fn uv_point(m: &Mesh, p: Vec2) -> Result<Vec3> {
    check(
        p.is_finite() && m.uvs.len() == m.positions.len(),
        "UV stroke requires finite UV coordinates and an unwrapped mesh",
    )?;
    for f in m.triangles() {
        let [a, b, c] = f.map(|i| m.uvs[i as usize].as_dvec2());
        let (u, v, w) = (b - a, c - a, p.as_dvec2() - a);
        let d = u.perp_dot(v);
        if d.abs() < 1e-20 {
            continue;
        }
        let (s, t) = (w.perp_dot(v) / d, u.perp_dot(w) / d);
        if s >= -1e-6 && t >= -1e-6 && s + t <= 1. + 1e-6 {
            let [x, y, z] = f.map(|i| point(m, i));
            return Ok(x + (y - x) * s as f32 + (z - x) * t as f32);
        }
    }
    Err(ForgeError("no UV chart under stroke point".into()))
}
fn samples(m: &Mesh, path: &StrokePath3D, spacing: f32) -> Result<Vec<Vec3>> {
    let controls = match path {
        StrokePath3D::Polyline { points } | StrokePath3D::Spline { points } => {
            check(points.len() <= MAX_PATH, "too many control points")?;
            points.clone()
        }
        StrokePath3D::Rays { rays } => {
            check(rays.len() <= MAX_PATH, "too many rays")?;
            let bvh = SculptBvh::new(m)?;
            rays.iter()
                .map(|r| {
                    bvh.raycast(r.origin, r.direction)
                        .map(|hit| hit.position)
                        .ok_or_else(|| ForgeError("stroke ray missed surface".into()))
                })
                .collect::<Result<_>>()?
        }
        StrokePath3D::Uv { points } => {
            check(
                points.len() <= MAX_PATH
                    && points.len().saturating_mul(m.triangle_count()) <= 32_000_000,
                "UV projection budget exceeded",
            )?;
            points
                .iter()
                .map(|&p| uv_point(m, p))
                .collect::<Result<_>>()?
        }
    };
    check(
        !controls.is_empty()
            && controls
                .iter()
                .all(|p| p.is_finite() && p.abs().max_element() < 1e10),
        "empty path or invalid control points",
    )?;
    let mut out = vec![controls[0]];
    for i in 0..controls.len() - 1 {
        let a = controls[i.saturating_sub(1)];
        let (b, c, d) = (
            controls[i],
            controls[i + 1],
            controls[(i + 2).min(controls.len() - 1)],
        );
        let n = (c.distance(b) / spacing).ceil().max(1.) as usize;
        check(
            n <= MAX_DABS - out.len(),
            "stroke exceeds dab budget; increase radius or shorten path",
        )?;
        for j in 1..=n {
            let t = j as f32 / n as f32;
            let point = if matches!(path, StrokePath3D::Spline { .. }) {
                b + 0.5
                    * t
                    * (c - a + t * (2. * a - 5. * b + 4. * c - d + t * (3. * (b - c) + d - a)))
            } else {
                b.lerp(c, t)
            };
            if point.distance_squared(*out.last().unwrap()) > spacing * spacing * 1e-8 {
                out.push(point)
            }
        }
    }
    Ok(out)
}
fn copies(samples: &[Vec3], sym: &SymmetryConfig, radius: f32) -> Result<Vec<Vec<Vec3>>> {
    check(
        sym.origin.is_finite() && sym.origin.abs().max_element() <= 1e10,
        "invalid symmetry origin",
    )?;
    let mut signs = vec![Vec3::ONE];
    for (k, enabled) in [sym.mirror_x, sym.mirror_y, sym.mirror_z]
        .iter()
        .enumerate()
    {
        if *enabled {
            for i in 0..signs.len() {
                let mut v = signs[i];
                v[k] = -1.;
                signs.push(v)
            }
        }
    }
    let radial = sym.radial_count.clamp(1, 24);
    check(
        samples.len() * signs.len() * radial as usize <= MAX_DABS,
        "symmetry exceeds dab budget",
    )?;
    let mut paths: Vec<Vec<Vec3>> = vec![];
    for sign in signs {
        for i in 0..radial {
            let q = Quat::from_axis_angle(
                sym.radial_axis.vector(),
                std::f32::consts::TAU * i as f32 / radial as f32,
            );
            let p: Vec<_> = samples
                .iter()
                .map(|&v| sym.origin + q * ((v - sym.origin) * sign))
                .collect();
            if !paths.iter().any(|path| {
                path.iter()
                    .zip(&p)
                    .all(|(a, b)| a.distance_squared(*b) < radius * radius * 1e-10)
            }) {
                paths.push(p)
            }
        }
    }
    Ok(paths)
}
pub fn brush_falloff(curve: FalloffCurve, t: f32) -> f32 {
    if !t.is_finite() || t > 1. {
        return 0.;
    }
    let x = t.max(0.);
    match curve {
        FalloffCurve::Smooth => 1. - x * x * (3. - 2. * x),
        FalloffCurve::Spherical => (1. - x * x).sqrt(),
        FalloffCurve::SharpTip => (1. - x).powi(3),
        FalloffCurve::Constant => 1.,
    }
}

struct Editor {
    p: Vec<Vec3>,
    f: Vec<[usize; 3]>,
    n: Vec<Vec3>,
    index: Index,
    incident: Vec<Vec<usize>>,
    adj: Vec<Vec<usize>>,
    allowed: Vec<bool>,
    mask: Vec<f32>,
    delta: Vec<Vec3>,
    weight: Vec<f32>,
    count: Vec<u32>,
    touched: Vec<usize>,
    painted: Vec<bool>,
    hits: usize,
    closed: bool,
    clamped: bool,
}
impl Editor {
    fn new(t: &HalfEdgeMesh, s: &SculptState, config: &SculptBrushConfig) -> Result<Self> {
        let p = t.mesh.positions.clone();
        let f = triangles(&t.mesh);
        let n = normals(&p, &f)?;
        let index = Index::vertices(&p);
        let len = p.len();
        let mut incident = vec![vec![]; len];
        for (i, face) in f.iter().enumerate() {
            for &v in face {
                incident[v].push(i)
            }
        }
        let adj = neighbors(len, &f);
        let mut mask = vec![0f32; len];
        for (i, &w) in s.mask.iter().enumerate() {
            let j = t.source_vertices[i] as usize;
            mask[j] = mask[j].max(w)
        }
        let mut allowed = vec![true; len];
        if let Some(name) = config.region.as_ref() {
            check(name_ok(name), "invalid region name")?;
            if config.kind != SculptBrushKind::Mask {
                let region = s
                    .regions
                    .get(name)
                    .ok_or_else(|| ForgeError(format!("unknown region {name}")))?;
                allowed.fill(false);
                for &i in &region.vertex_indices {
                    allowed[t.source_vertices[i as usize] as usize] = true
                }
            }
        }
        Ok(Self {
            p,
            f,
            n,
            index,
            incident,
            adj,
            mask,
            allowed,
            delta: vec![Vec3::ZERO; len],
            weight: vec![0.; len],
            count: vec![0; len],
            touched: vec![],
            painted: vec![false; len],
            hits: 0,
            closed: t.closed(),
            clamped: false,
        })
    }

    fn dab(&mut self, center: Vec3, motion: Vec3, c: &SculptBrushConfig) -> Result<()> {
        use SculptBrushKind::*;
        let ids = self.index.local(&self.p, center, c.radius);
        self.hits += ids.len();
        check(
            self.hits <= MAX_HITS,
            "stroke work budget exceeded; use fewer samples",
        )?;
        if ids.is_empty() {
            return Ok(());
        }
        let mut normal = Vec3::ZERO;
        let mut centroid = Vec3::ZERO;
        let mut total = 0.;
        for &i in &ids {
            let w = 1. - (self.p[i] - center).length_squared() / (c.radius * c.radius);
            normal += w * self.n[i];
            centroid += w * self.p[i];
            total += w;
        }
        let normal = normal.try_normalize().unwrap_or(self.n[ids[0]]);
        let mean = if total > 0. { centroid / total } else { center };
        let tangent = (motion - normal * normal.dot(motion))
            .try_normalize()
            .unwrap_or_else(|| normal.any_orthonormal_vector());
        let side = normal.cross(tangent);
        for i in ids {
            if !self.allowed[i] {
                continue;
            }
            let v = self.p[i];
            let d = v - center;
            let dist = d.length() / c.radius;
            let radial = d - self.n[i] * self.n[i].dot(d);
            let w = brush_falloff(c.falloff, dist)
                * (if c.kind == Mask {
                    1.
                } else {
                    1. - self.mask[i]
                });
            if w <= 0. {
                continue;
            }
            let h = c.radius;
            let disp = match c.kind {
                ClayStrips => {
                    let across = (d.dot(side) / h).abs();
                    let profile = 1. - across.powi(4);
                    let cut = (0.12 * h + 0.45 * (mean - v).dot(normal)).clamp(0., 0.25 * h);
                    normal * profile * cut
                }
                DrawSharp => -normal * h * 0.17 * (1. - (d.dot(side) / h).abs() * 2.5).max(0.),
                Crease => -radial * 0.24 - normal * h * 0.10 * (1. - dist).max(0.),
                Inflate => self.n[i] * h * 0.12,
                Deflate => -self.n[i] * h * 0.12,
                Grab => motion,
                SnakeHook => motion + 0.09 * motion.length() * self.n[i] - radial * 0.04,
                SmoothLaplacian => {
                    let ring = &self.adj[i];
                    let mean = ring.iter().map(|&j| self.p[j]).sum::<Vec3>() / (ring.len() as f32);
                    (mean - v) * 0.51
                }
                FlattenScrape => normal * (mean - v).dot(normal) * 0.75,
                Pinch => -radial * 0.42,
                Mask => Vec3::ZERO,
            };
            if self.count[i] == 0 {
                self.touched.push(i)
            }
            self.count[i] += 1;
            self.delta[i] += disp * w;
            self.weight[i] += w;
        }
        Ok(())
    }
    fn complete(&mut self, c: &SculptBrushConfig) -> Result<()> {
        let strength = c.strength;
        let smoothing = c.kind == SculptBrushKind::SmoothLaplacian;
        for &i in &self.touched {
            self.delta[i] /= self.count[i] as f32;
            self.weight[i] /= self.count[i] as f32;
            self.delta[i] *= if smoothing { strength.abs() } else { strength };
        }
        if c.kind == SculptBrushKind::Mask {
            for &i in &self.touched {
                self.mask[i] = (self.mask[i] + strength * self.weight[i]).clamp(0., 1.);
                self.painted[i] = true;
            }
        } else if !self.touched.is_empty() {
            let mut faces = vec![];
            for &i in &self.touched {
                faces.extend_from_slice(&self.incident[i])
            }
            faces.sort_unstable();
            faces.dedup();
            if smoothing {
                // Taubin's negative pass counters first-order Laplacian shrink.
                let adjustments: Vec<_> = self
                    .touched
                    .iter()
                    .map(|&i| {
                        let ring = &self.adj[i];
                        let mean = ring
                            .iter()
                            .map(|&j| self.p[j] + self.delta[j])
                            .sum::<Vec3>()
                            / ring.len() as f32;
                        -0.53 * strength.abs() * self.weight[i] * (mean - self.p[i] - self.delta[i])
                    })
                    .collect();
                for (&i, a) in self.touched.iter().zip(adjustments) {
                    self.delta[i] += a
                }
                if self.closed {
                    self.preserve_volume(&faces)
                }
            }
            // Backtrack a dab rather than accepting flipped or degenerate faces.
            let mut scale = 1.;
            let safe = |gain: f32| {
                faces.iter().all(|&i| {
                    let f = self.f[i];
                    let [a, b, d] = f.map(|j| self.p[j] + self.delta[j] * gain);
                    let old = face_normal(&self.p, f);
                    let next = (b - a).cross(d - a);
                    next.is_finite() && old.dot(next) > 0.03 * old.length_squared()
                })
            };
            while scale > 1. / 1024. && !safe(scale) {
                scale *= 0.5;
                self.clamped = true
            }
            check(
                safe(scale),
                "deformation would invert triangles; reduce strength",
            )?;
            for &i in &self.touched {
                self.p[i] += self.delta[i] * scale
            }
            self.index.refit(&self.p, &self.touched);
            let mut dirty: Vec<_> = faces.iter().flat_map(|&fi| self.f[fi]).collect();
            dirty.sort_unstable();
            dirty.dedup();
            for v in dirty {
                self.n[v] = self.incident[v]
                    .iter()
                    .map(|&j| face_normal(&self.p, self.f[j]))
                    .sum::<Vec3>()
                    .try_normalize()
                    .unwrap_or(self.n[v]);
            }
        }
        for i in self.touched.drain(..) {
            self.delta[i] = Vec3::ZERO;
            self.count[i] = 0;
            self.weight[i] = 0.
        }
        Ok(())
    }
    fn preserve_volume(&mut self, faces: &[usize]) {
        // Newton correction along the weighted local normal field. Only
        // incident triangles contribute to the signed volume difference.
        let anchor = self.p[self.touched[0]].as_dvec3();
        let term = |[a, b, c]: [DVec3; 3]| a.dot(b.cross(c));
        let target: f64 = faces
            .iter()
            .map(|&i| term(self.f[i].map(|j| self.p[j].as_dvec3() - anchor)))
            .sum();
        for _ in 0..3 {
            let mut current = 0.;
            let mut derivative = 0.;
            for &i in faces {
                let f = self.f[i];
                let [a, b, c] = f.map(|j| (self.p[j] + self.delta[j]).as_dvec3() - anchor);
                let [u, v, w] = f.map(|j| (self.n[j] * self.weight[j]).as_dvec3());
                current += term([a, b, c]);
                derivative += term([u, b, c]) + term([a, v, c]) + term([a, b, w]);
            }
            if derivative.abs() < 1e-16 {
                break;
            }
            let correction = ((target - current) / derivative) as f32;
            if !correction.is_finite() {
                break;
            }
            for &i in &self.touched {
                self.delta[i] += self.n[i] * self.weight[i] * correction
            }
        }
    }
}
fn constrain(
    m: &Mesh,
    c: &SculptBrushConfig,
    warnings: &mut Vec<String>,
) -> Result<SculptBrushConfig> {
    check(
        c.radius.is_finite()
            && c.strength.is_finite()
            && c.dyntopo_edge_length.is_none_or(|v| v.is_finite()),
        "non-finite brush settings",
    )?;
    let dim = m.bounds().unwrap().size().max_element();
    check(finite(dim) && dim < 1e10, "unsupported sculpt scale")?;
    let mut limited = c.clone();
    limited.radius = c.radius.clamp((dim * 0.001).max(1e-6), dim.max(1e-5));
    limited.strength = c.strength.clamp(-1., 1.);
    limited.symmetry.radial_count = c.symmetry.radial_count.min(24);
    limited.dyntopo_edge_length = c
        .dyntopo_edge_length
        .map(|d| d.clamp((dim * 0.004).max(1e-6), (dim * 0.35).max(1e-6)));
    if limited != *c {
        warnings.push("Clamped brush settings to a finite mesh-relative range.".into())
    }
    Ok(limited)
}

pub fn sculpt_stroke(
    state: &mut SculptState,
    path: &StrokePath3D,
    brush: &SculptBrushConfig,
    layer: Option<&str>,
) -> Result<SculptStrokeResult> {
    use SculptBrushKind::*;
    let before = evaluate_sculpt(state)?;
    let mut report = SculptStrokeResult {
        before_bounds: before.bounds(),
        ..Default::default()
    };
    let c = constrain(&before, brush, &mut report.warnings)?;
    let points = samples(&before, path, c.radius * 0.28)?;
    if matches!(c.kind, Grab | SnakeHook) {
        check(
            points.len() > 1,
            "grab and snake hook need an anchor and destination",
        )?
    }
    let paths = copies(&points, &c.symmetry, c.radius)?;
    let centers: Vec<_> = paths.iter().flatten().copied().collect();
    report.samples = centers.len();
    let dynamic = c
        .dyntopo_edge_length
        .filter(|_| c.kind != Mask && c.strength != 0.);
    let mut s = if let Some(length) = dynamic {
        if !before.uvs.is_empty() {
            report
                .warnings
                .push("Dyntopo changed the index domain. Unwrap UVs again after sculpting.".into())
        }
        remesh::retopologize(state, length, Some((&centers, c.radius * 1.15)))?
    } else {
        state.clone()
    };
    let current = evaluate_sculpt(&s)?;
    let t = HalfEdgeMesh::new(&current)?;
    let mut editor = Editor::new(&t, &s, &c)?;
    let steps = match c.kind {
        Grab => 1,
        SnakeHook => points.len() - 1,
        _ => points.len(),
    };
    for i in 0..steps {
        for samples in &paths {
            let movement = if c.kind == Grab {
                samples[samples.len() - 1] - samples[0]
            } else {
                samples[(i + 1).min(samples.len() - 1)] - samples[i.saturating_sub(1)]
            };
            let movement = if c.kind == SnakeHook {
                samples[i + 1] - samples[i]
            } else {
                movement
            };
            editor.dab(samples[i], movement, &c)?;
        }
        editor.complete(&c)?;
    }
    if editor.hits == 0 || c.strength == 0. {
        report.after_bounds = report.before_bounds;
        report.warnings.retain(|w| !w.starts_with("Dyntopo"));
        report.warnings.push(
            "No surface within reach or zero strength; the original topology was preserved.".into(),
        );
        return Ok(report);
    }
    if editor.clamped {
        report
            .warnings
            .push("Limited a dab to prevent triangle inversion.".into())
    }
    let mut changed = vec![];
    if c.kind == Mask {
        let mut ids = BTreeSet::new();
        if let Some(name) = &c.region {
            if let Some(previous) = s.regions.get(name) {
                ids.extend(previous.vertex_indices.iter().copied())
            }
        }
        s.mask.resize(current.positions.len(), 0.);
        for (i, &raw) in t.source_vertices.iter().enumerate() {
            let v = raw as usize;
            s.mask[i] = editor.mask[v];
            if editor.painted[v] {
                changed.push(editor.p[v]);
                if editor.mask[v] > 0. {
                    ids.insert(i as u32);
                } else {
                    ids.remove(&(i as u32));
                }
            }
        }
        if let Some(name) = &c.region {
            s.regions.insert(
                name.clone(),
                VertexRegion {
                    name: name.clone(),
                    vertex_indices: ids.into_iter().collect(),
                },
            );
        }
    } else {
        let layer_id = if let Some(name) = layer {
            Some(match s.layers.iter().position(|l| l.name == name) {
                Some(i) => i,
                None => create_layer(&mut s, name)?,
            })
        } else {
            None
        };
        let factor = layer_id.map_or(1., |i| {
            if s.layers[i].muted {
                0.
            } else {
                s.layers[i].weight
            }
        });
        for (i, &raw) in t.source_vertices.iter().enumerate() {
            let j = raw as usize;
            let d = editor.p[j] - t.mesh.positions[j];
            if d == Vec3::ZERO {
                continue;
            }
            if let Some(k) = layer_id {
                s.layers[k].deltas[i] += d
            } else {
                s.reference.positions[i] += d
            }
            if factor != 0. {
                changed.extend([t.mesh.positions[j], t.mesh.positions[j] + d * factor]);
                report.displaced_vertices += 1;
            }
        }
        if layer_id.is_none() {
            refresh(&mut s.reference)?
        }
        if let Some(length) = dynamic {
            s = remesh::retopologize(&s, length, Some((&centers, c.radius * 1.15)))?;
        }
    }
    let out = evaluate_sculpt(&s)?;
    let out_top = HalfEdgeMesh::new(&out)?;
    check(
        !t.closed() || out_top.closed(),
        "stroke would open the mesh",
    )?;
    if t.closed() {
        let (a, b) = (signed_volume(&current), signed_volume(&out));
        check(
            a * b > 0. && b.abs() > a.abs() * 1e-5,
            "stroke would invert or collapse the solid",
        )?;
    }
    report.stroke_bounds = Aabb::from_points(changed);
    report.after_bounds = out.bounds();
    *state = s;
    Ok(report)
}
