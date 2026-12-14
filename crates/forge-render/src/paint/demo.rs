//! HELIO: hand-authored paths in the camera's tangent plane, unprojected
//! to actual helmet intersections. Strokes never see the packed UV charts.
use super::*;
mod satin;
use crate::{raster::Camera, RenderOptions};
use forge_core::{PaintBrush3D, PaintSample3D};
use std::path::Path;
fn eye() -> Vec3 {
    Vec3::new(-0.26, 0.16, 1.).normalize()
}
fn helmet(scene: &Scene) -> Result<(&forge_core::Part, Aabb)> {
    let p = scene
        .parts
        .iter()
        .filter(|p| !p.mesh.uvs.is_empty() && !p.mesh.faces.is_empty())
        .max_by_key(|p| {
            let a = p.mesh.bounds().unwrap_or(Aabb {
                min: Vec3::ZERO,
                max: Vec3::ZERO,
            });
            (
                usize::from(a.center().y > 0.3 && a.size().x > 0.18),
                p.mesh.triangle_count(),
            )
        })
        .ok_or_else(|| ForgeError("expected UV textured helmet".into()))?;
    let b = scene
        .part_world_bounds(&p.id)?
        .ok_or_else(|| ForgeError("empty paint target".into()))?;
    Ok((p, b))
}
pub fn stage6_demo_strokes(scene: &Scene) -> Result<(Vec<PaintLayer3D>, Vec<PaintStroke3D>)> {
    let (part, b) = helmet(scene)?;
    let matrix = scene.world_matrix(&part.id)?;
    let right = Vec3::Y.cross(eye()).normalize();
    let up = eye().cross(right);
    let center = b.center();
    let unit = b.size().x / 268.;
    let pts = part
        .mesh
        .positions
        .iter()
        .map(|&p| {
            let v = (matrix.transform_point3(p) - center) / unit;
            Vec3::new(right.dot(v), up.dot(v), eye().dot(v))
        })
        .collect::<Vec<_>>();
    let faces = part
        .mesh
        .triangles()
        .map(|f| f.map(|i| pts[i as usize]))
        .collect::<Vec<_>>();
    let project = |x: f32, y: f32, pressure: f32| {
        let q = Vec2::new(x, y);
        let mut depth = f32::NEG_INFINITY;
        for &[a, b, c] in &faces {
            let e = (b - a).truncate();
            let f = (c - a).truncate();
            let d = e.perp_dot(f);
            if d.abs() < 1e-7 {
                continue;
            }
            let r = q - a.truncate();
            let u = r.perp_dot(f) / d;
            let v = e.perp_dot(r) / d;
            if u >= 0. && v >= 0. && u + v <= 1. {
                depth = depth.max(a.z + (b.z - a.z) * u + (c.z - a.z) * v);
            }
        }
        let p = if depth.is_finite() {
            right * x + up * y + eye() * depth
        } else {
            let v = *pts
                .iter()
                .min_by(|a, b| {
                    a.truncate()
                        .distance_squared(q)
                        .total_cmp(&b.truncate().distance_squared(q))
                })
                .unwrap();
            right * v.x + up * v.y + eye() * v.z
        };
        PaintSample3D {
            position_m: center + unit * p,
            pressure,
            normal: Some(eye()),
        }
    };
    let layers = [
        "Azurite ground",
        "Vermilion flight",
        "Split bristles",
        "Cavity patina",
    ]
    .into_iter()
    .map(|name| PaintLayer3D {
        id: name.into(),
        ..Default::default()
    })
    .collect::<Vec<_>>();
    let mut strokes = vec![];
    let mut add = |l: usize,
                   mode: PaintBrushMode,
                   color: [f32; 3],
                   r: f32,
                   opacity: f32,
                   points: &[(f32, f32, f32)]| {
        let [x, y, z] = color;
        strokes.push(PaintStroke3D {
            brush: PaintBrush3D {
                mode,
                color: [x, y, z, 1.],
                radius_m: r * unit,
                opacity,
                hardness: if l == 0 { 0.46 } else { 0.70 },
                variation: 0.43,
                seed: 753 + strokes.len() as u64 * 41,
            },
            samples: points.iter().map(|&(x, y, p)| project(x, y, p)).collect(),
            layer: layers[l].id.clone(),
        });
    };
    use PaintBrushMode::*;
    let dry = Bristle { density: 0.68 };
    let ochre = [1., 0.39, 0.018];
    let red = [0.89, 0.038, 0.009];
    let navy = [0.004, 0.013, 0.066];
    let cyan = [0.008, 0.29, 0.68];
    let ground = ColorRamp {
        end_color: [0.003, 0.009, 0.065, 1.],
    };
    // Ground and cool underpainting. A broken tip extends over the crown.
    add(
        0,
        ground,
        [0.003, 0.05, 0.18],
        46.,
        0.96,
        &[
            (-106., -30., 0.82),
            (-77., -15., 1.),
            (-49., -8., 1.),
            (-22., -20., 0.82),
        ],
    );
    add(
        0,
        ground,
        navy,
        43.,
        0.97,
        &[
            (-104., 14., 0.82),
            (-78., 23., 1.),
            (-52., 29., 1.),
            (-24., 44., 0.77),
            (0., 52., 0.37),
        ],
    );
    add(
        0,
        dry,
        [0.005, 0.10, 0.37],
        14.,
        0.87,
        &[
            (-109., 0., 0.65),
            (-82., 30., 1.),
            (-51., 40., 0.91),
            (-20., 51., 0.22),
        ],
    );
    add(
        0,
        dry,
        cyan,
        5.2,
        0.9,
        &[
            (-104., 16., 0.44),
            (-79., 45., 0.91),
            (-54., 54., 0.62),
            (-33., 60., 0.22),
        ],
    );
    add(
        0,
        dry,
        cyan,
        6.,
        0.75,
        &[
            (-97., -34., 0.25),
            (-76., -47., 1.),
            (-43., -51., 0.77),
            (-8., -48., 0.21),
        ],
    );
    // Feather fan. Pressure tapers toward the outer ends.
    for i in 0..6 {
        let f = i as f32;
        let x = -19. - 5. * f;
        let y = -26. + 6.4 * f;
        let tx = -75. - 6.3 * f;
        let ty = -34. + 14. * f;
        let bend = y + (ty - y) * 0.45 - 6.;
        add(
            1,
            dry,
            navy,
            9.6,
            0.90,
            &[
                (x, y - 3., 0.33),
                (x - 15., bend, 1.),
                (tx + 16., ty - 7., 0.94),
                (tx - 3., ty - 2., 0.19),
            ],
        );
        add(
            1,
            ColorRamp {
                end_color: [0.62, 0.012, 0.005, 1.],
            },
            if i % 2 == 0 { ochre } else { red },
            7.2,
            0.96,
            &[
                (x, y, 0.33),
                (x - 15., bend + 2., 1.),
                (tx + 16., ty - 5., 0.82),
                (tx, ty, 0.13),
            ],
        );
        add(
            1,
            dry,
            red,
            4.9,
            0.97,
            &[
                (x - 2., y, 0.21),
                (x - 18., bend, 0.95),
                (tx + 13., ty - 6., 1.),
                (tx, ty, 0.28),
            ],
        );
        add(
            2,
            dry,
            ochre,
            2.3,
            0.98,
            &[
                (x - 7., y + 1., 0.38),
                (x - 17., bend + 5., 1.),
                (tx + 14., ty - 2., 0.84),
                (tx - 3., ty + 3., 0.16),
            ],
        );
    }
    add(
        2,
        dry,
        [1., 0.66, 0.12],
        3.8,
        0.92,
        &[
            (-8., -28., 0.41),
            (-29., -17., 1.),
            (-48., 5., 0.93),
            (-69., 31., 0.33),
            (-82., 39., 0.10),
        ],
    );
    for i in 0..4 {
        let f = i as f32;
        add(
            2,
            dry,
            cyan,
            2.2,
            0.85,
            &[
                (-43. - f * 6., 13. + f * 5., 0.36),
                (-35. - f * 6., 27. + f * 5., 1.),
                (-17. - f * 7., 39. + f * 5., 0.22),
            ],
        );
    }
    add(
        2,
        dry,
        [0.012, 0.035, 0.22],
        3.7,
        0.98,
        &[
            (-10., -33., 0.32),
            (-35., -22., 1.),
            (-52., 0., 0.6),
            (-61., 17., 0.12),
        ],
    );
    add(
        3,
        CavityWear {
            cavity: 1.,
            curvature: 1.,
        },
        [1., 0.53, 0.12],
        59.,
        0.48,
        &[(-95., 8., 0.83), (-54., -5., 1.), (-16., 13., 0.7)],
    );
    Ok((layers, strokes))
}
pub fn checkpoint_paint(
    scene: &Scene,
    maps: &mut BakedPbr,
    tangents: &[Vec<[f32; 4]>],
    path: &Path,
    strict_rtx: bool,
) -> Result<PaintReport> {
    let (layers, strokes) = stage6_demo_strokes(scene)?;
    let mut report = paint_stroke_3d(scene, maps, &layers, &strokes, strict_rtx)?;
    let (shell, b) = helmet(scene)?;
    let finish_start = Instant::now();
    satin::coat(shell, scene, tangents, maps, &strokes, &report.layer_pixels)?;
    report.total_ms += finish_start.elapsed().as_secs_f64() * 1000.;
    let model = Model::new(scene)?;
    let opts = RenderOptions {
        width: 1440,
        height: 960,
    };
    let right = Vec3::Y.cross(eye()).normalize();
    let center = b.center() - right * b.size().x * 0.135;
    let scale = b.size().x * 0.96;
    let (cam, _, _) = Camera::fit_points(
        [-0.5, 0.5]
            .into_iter()
            .map(|t| model.normalize(center + right * scale * t)),
        eye(),
        0.16,
        Vec2::new(opts.width as f32, opts.height as f32),
        1.,
        0.50,
    );
    #[cfg(feature = "gpu")]
    if report.adapter.backend != "CPU" {
        let info = crate::textured::run(
            Some(cam),
            scene,
            tangents,
            maps,
            path,
            &opts,
            strict_rtx.then_some((0x10de, "RTX 4060")),
        )?;
        if strict_rtx && info != report.adapter {
            return Err(ForgeError("macro rendered on a different device".into()));
        }
        return Ok(report);
    }
    let _ = tangents;
    let frame = raster::fixed_frame(
        &model,
        cam,
        opts.width as usize,
        opts.height as usize,
        &mut crate::studio::Studio::new(),
        Some(maps),
    );
    crate::save_png(path, &opts, &frame.rgb)?;
    Ok(report)
}
