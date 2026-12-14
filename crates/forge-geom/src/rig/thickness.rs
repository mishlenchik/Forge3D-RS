use super::*;
use forge_core::Aabb;
struct Surface {
    id: String,
    mesh: Mesh,
    areas: Vec<f64>,
    total: f64,
}
fn surfaces(scene: &Scene) -> Result<Vec<Surface>> {
    let mut out = vec![];
    for part in &scene.parts {
        if part.mesh.positions.is_empty() {
            continue;
        }
        topology::check_mesh(&part.mesh)?;
        let world = scene.world_matrix(&part.id)?;
        let mut mesh = part.mesh.clone();
        for p in &mut mesh.positions {
            *p = world.transform_point3(*p)
        }
        if world.determinant() < 0. {
            for f in &mut mesh.faces {
                f.reverse()
            }
        }
        let areas: Vec<_> = mesh
            .triangles()
            .map(|f| {
                let [a, b, c] = f.map(|i| point(&mesh, i).as_dvec3());
                (b - a).cross(c - a).length() * 0.5
            })
            .collect();
        check(
            areas.iter().all(|a| a.is_finite() && *a > 0.),
            "degenerate triangle in thickness audit",
        )?;
        let total = areas.iter().sum();
        out.push(Surface {
            id: part.id.clone(),
            mesh,
            areas,
            total,
        });
    }
    check(!out.is_empty(), "no surfaces to sample")?;
    Ok(out)
}
fn radical(mut i: usize, base: usize) -> f32 {
    let mut x = 0.;
    let mut f = 1.;
    while i > 0 {
        f /= base as f64;
        x += f * (i % base) as f64;
        i /= base
    }
    x as f32
}
/// Area-stratified interior normal chords, at least one trial per part.
/// sampled_surface_fraction is the area of distinct originating triangles.
pub fn global_thickness(
    scene: &Scene,
    rays: usize,
    threshold: f32,
) -> Result<GlobalThicknessReport> {
    audit(scene, Some(rays), threshold)
}
/// One non-rejected interior normal ray per triangle. This describes the full
/// discrete triangle domain, not a continuum guarantee between sample points.
pub fn full_surface_thickness(scene: &Scene, threshold: f32) -> Result<GlobalThicknessReport> {
    audit(scene, None, threshold)
}
fn audit(scene: &Scene, count: Option<usize>, threshold: f32) -> Result<GlobalThicknessReport> {
    check(
        finite(threshold) && scene.triangle_count() <= 2_000_000,
        "invalid threshold or thickness budget exceeded",
    )?;
    let all = surfaces(scene)?;
    let total = all.iter().map(|s| s.total).sum::<f64>();
    let mut report = GlobalThicknessReport {
        surface_area_m2: total,
        threshold_m: threshold,
        ..Default::default()
    };
    let mut area = 0.;
    let mut trials = 0;
    let n = all.len();
    let extras = count.unwrap_or(0).max(2500).max(n) - n;
    check(extras <= 2_000_000, "ray budget exceeded")?;
    let mut sampled = 0.;
    for s in all {
        let f: Vec<_> = s.mesh.triangles().collect();
        let bvh = SculptBvh::new(&s.mesh)?;
        let bounds: Aabb = s.mesh.bounds().unwrap();
        let shift = (bounds
            .size()
            .max_element()
            .max(bounds.center().abs().max_element())
            * 5e-7)
            .max(1e-9);
        area += s.total;
        let until = ((extras as f64 * area / total).round() as usize).min(extras);
        let samples = if count.is_some() {
            1 + until - trials
        } else {
            f.len()
        };
        trials = until;
        let mut last = None;
        let mut sum = s.areas[0];
        let mut i = 0;
        for j in 0..samples {
            if count.is_none() {
                i = j
            } else {
                let want = s.total * (j as f64 + 0.5) / samples as f64;
                while i + 1 < f.len() && want > sum {
                    i += 1;
                    sum += s.areas[i]
                }
            }
            if last != Some(i) {
                sampled += s.areas[i];
                last = Some(i)
            }
            let [a, b, c] = f[i].map(|v| point(&s.mesh, v));
            let n = (b - a).cross(c - a).normalize();
            report.attempted_rays += 1;
            let r = radical(report.attempted_rays, 2).sqrt();
            let t = radical(report.attempted_rays, 3);
            let p = (1. - r) * a + r * ((1. - t) * b + t * c);
            let hit = bvh.raycast(p - n * shift, -n);
            if let Some(h) = hit.filter(|h| h.triangle != i && h.normal.dot(n) < 0.) {
                report.valid_rays += 1;
                let chord = h.distance + shift;
                if report.min_thickness_m.is_none_or(|m| chord < m) {
                    report.min_thickness_m = Some(chord);
                    report.minimum_part = Some(s.id.clone());
                }
                if chord < threshold {
                    report.sub_threshold_hits += 1
                }
            } else {
                *report.misses_by_part.entry(s.id.clone()).or_default() += 1
            }
        }
    }
    report.valid_fraction = report.valid_rays as f64 / report.attempted_rays as f64;
    report.sampled_surface_fraction = (sampled / total).min(1.);
    Ok(report)
}
