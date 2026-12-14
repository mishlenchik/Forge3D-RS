//! HELIO v2: a sculpted nocturnal survey automaton. Authoring dimensions
//! below are millimetres; parts are baked to world bind coordinates in metres.
use super::*;
use forge_core::{
    SculptBrushConfig, SculptBrushKind, SculptState, StrokePath3D, SurfaceRay, SymmetryConfig,
};
use std::f32::consts::{PI, TAU};

#[derive(Clone, Copy)]
enum Finish {
    Slate,
    Graphite,
    Brass,
    Bronze,
    Black,
    Amber,
    Steel,
    Feather,
}
impl Finish {
    fn material(self) -> Material {
        let (name, rgb, metallic, roughness) = match self {
            Self::Slate => ("Night blue · phosphate", [0.054, 0.093, 0.125], 0.31, 0.59),
            Self::Graphite => ("Graphite · blasted", [0.032, 0.039, 0.052], 0.48, 0.54),
            Self::Brass => ("Satin brass", [0.68, 0.328, 0.091], 0.78, 0.31),
            Self::Bronze => ("Oxidized bronze", [0.345, 0.137, 0.043], 0.68, 0.41),
            Self::Black => ("Smoked obsidian", [0.008, 0.014, 0.019], 0.24, 0.155),
            Self::Amber => ("Amber optical glass", [0.94, 0.253, 0.016], 0.24, 0.23),
            Self::Steel => ("Titanium", [0.236, 0.268, 0.29], 0.78, 0.34),
            Self::Feather => ("Pewter vanes", [0.123, 0.168, 0.193], 0.32, 0.59),
        };
        Material {
            name: name.into(),
            base_color: [rgb[0], rgb[1], rgb[2], 1.],
            metallic,
            roughness,
            emissive: if matches!(self, Self::Amber) {
                [0.44, 0.117, 0.007]
            } else {
                [0.; 3]
            },
            transmission: 0.,
        }
    }
}
use Finish::*;

fn frame(axis: Axis, h: f32, u: f32, v: f32) -> Vec3 {
    match axis {
        Axis::X => Vec3::new(h, u, v),
        Axis::Y => Vec3::new(u, h, -v),
        Axis::Z => Vec3::new(u, v, h),
    }
}
fn solid(rings: Vec<Vec<Vec3>>, closed: bool) -> Mesh {
    let m = rings.len();
    let n = rings[0].len();
    let mut mesh = Mesh {
        positions: rings.into_iter().flatten().collect(),
        ..Default::default()
    };
    let id = |i: usize, j: usize| ((i % m) * n + j % n) as u32;
    if !closed {
        // Mid-cap fans tolerate a run of collinear points at a machined
        // flat (journal/shoulder) and remain well-conditioned when posed.
        for i in [0, m - 1] {
            let c = (0..n)
                .map(|j| point(&mesh, id(i, j)).as_dvec3())
                .sum::<glam::DVec3>()
                / n as f64;
            let c = vertex(&mut mesh, c.as_vec3());
            for j in 0..n {
                let (a, b) = (id(i, j), id(i, j + 1));
                mesh.faces
                    .push(if i == 0 { vec![c, b, a] } else { vec![c, a, b] });
            }
        }
    }
    for i in 0..if closed { m } else { m - 1 } {
        for j in 0..n {
            mesh.faces
                .push(vec![id(i, j), id(i, j + 1), id(i + 1, j + 1), id(i + 1, j)]);
        }
    }
    mesh
}
fn power(x: f32, p: f32) -> f32 {
    if x.abs() < 1e-6 {
        0.
    } else {
        x.abs().powf(p) * x.signum()
    }
}
/// Parallel sections: [axial height, lateral center U, lateral center V, radii U,V].
fn profile(axis: Axis, sections: &[[f32; 5]], n: usize, exponent: f32) -> Mesh {
    let rings = sections
        .iter()
        .map(|&[h, u, v, a, b]| {
            (0..n)
                .map(|j| {
                    let t = TAU * j as f32 / n as f32;
                    let (x, y) = (power(t.cos(), exponent), power(t.sin(), exponent));
                    frame(axis, h, u + x * a, v + y * b)
                })
                .collect()
        })
        .collect();
    solid(rings, false)
}
fn turned(axis: Axis, center: Vec3, sections: &[[f32; 2]], n: usize, ring: bool) -> Mesh {
    let rings = sections
        .iter()
        .map(|&[h, r]| {
            (0..n)
                .map(|j| {
                    let t = TAU * j as f32 / n as f32;
                    center + frame(axis, h, t.cos() * r, t.sin() * r)
                })
                .collect()
        })
        .collect();
    solid(rings, ring)
}
fn place(mut mesh: Mesh, sign: f32) -> Mesh {
    if sign < 0. {
        for p in &mut mesh.positions {
            p.x = -p.x
        }
        for f in &mut mesh.faces {
            f.reverse()
        }
    }
    mesh
}
fn metric(mut m: Mesh) -> Mesh {
    for p in &mut m.positions {
        *p *= 0.001
    }
    m
}
fn mount(doc: &mut RigDocument, id: &str, bone: &str, material: Finish, m: Mesh) -> Result<()> {
    let mut m = metric(m);
    m.normals.clear();
    let mut mesh = if id == "cranium" {
        weighted_normals(&m, 69.)
    } else {
        auto_smooth(&m, 46.)
    }
    .map_err(|e| ForgeError(format!("{id}: {e}")))?;
    if id == "cranium" {
        // Diffuse the area/angle-weighted shading field only inside smooth
        // fans. Never move mating vertices or bridge a split optical rim.
        for _ in 0..3 {
            let mut sums: Vec<_> = mesh.normals.iter().map(|n| *n * 5.).collect();
            for f in &mesh.faces {
                for (a, b) in edges(f) {
                    let (a, b) = (a as usize, b as usize);
                    if mesh.normals[a].dot(mesh.normals[b]) > 0.8 {
                        sums[a] += mesh.normals[b];
                        sums[b] += mesh.normals[a];
                    }
                }
            }
            mesh.normals = sums.iter().map(|n| n.normalize()).collect();
        }
    }
    check(
        is_watertight(&mesh) && signed_volume(&mesh) > 0.,
        &format!("invalid HELIO solid: {id}"),
    )?;
    let j = doc
        .skeleton
        .bone_index(bone)
        .ok_or_else(|| ForgeError(format!("unknown HELIO bone {bone}")))?;
    doc.skins.insert(
        id.into(),
        vec![VertexSkinWeights::rigid(j as u16); mesh.positions.len()],
    );
    doc.scene.parts.push(Part {
        id: id.into(),
        label: id.replace('_', " "),
        material: material.material(),
        mesh,
        ..Default::default()
    });
    Ok(())
}
fn skeleton() -> Skeleton {
    let mut bones = vec![];
    let mut origins = vec![];
    let mut push =
        |name: &str, parent: Option<usize>, origin: [f32; 3], limits: Option<JointLimits>| {
            let p = Vec3::from_array(origin) * 0.001;
            let translation = p - parent.map_or(Vec3::ZERO, |i| origins[i]);
            origins.push(p);
            bones.push(Bone {
                name: name.into(),
                parent,
                bind: Transform {
                    translation,
                    ..Default::default()
                },
                limits,
            });
        };
    let hinge = |axis, max| {
        Some(JointLimits::SwingTwist {
            axis,
            max_swing_degrees: 0.,
            min_twist_degrees: 0.,
            max_twist_degrees: max,
        })
    };
    push("root", None, [0., 0., 0.], None);
    push("pelvis", Some(0), [0., 112., 0.], None);
    push("spine", Some(1), [0., 217., 0.], None);
    push("neck", Some(2), [0., 293., 0.], None);
    push(
        "head",
        Some(3),
        [0., 362., 0.],
        Some(JointLimits::Euler {
            min_degrees: Vec3::new(0., -25., 0.),
            max_degrees: Vec3::new(0., 25., 0.),
        }),
    );
    push("jaw", Some(4), [0., 347., 109.], hinge(Vec3::X, 24.));
    push("lens_L", Some(4), [57., 419., 113.], None);
    push("lens_R", Some(4), [-57., 419., 113.], None);
    for (side, s, i) in [("L", 1., 8), ("R", -1., 10)] {
        push(
            &format!("wing_{side}_upper"),
            Some(2),
            [140. * s, 240., 0.],
            hinge(s * Vec3::Z, 45.),
        );
        push(
            &format!("wing_{side}_lower"),
            Some(i),
            [145. * s, 193., 32.],
            hinge(s * Vec3::Z, 45.),
        );
    }
    for (side, s, i) in [("L", 1., 12), ("R", -1., 14)] {
        push(&format!("leg_{side}"), Some(1), [46. * s, 96., 0.], None);
        push(&format!("claw_{side}"), Some(i), [46. * s, 49., 6.], None);
    }
    Skeleton { bones }
}
fn base_and_feet(doc: &mut RigDocument) -> Result<()> {
    let tray = |rows: &[[f32; 3]]| {
        profile(
            Axis::Y,
            &rows
                .iter()
                .map(|&[h, x, z]| [h, 0., 0., x, z])
                .collect::<Vec<_>>(),
            56,
            0.79,
        )
    };
    mount(
        doc,
        "base",
        "root",
        Graphite,
        tray(&[
            [0., 162., 115.],
            [3., 168., 121.],
            [10., 168., 121.],
            [13., 164., 117.],
        ]),
    )?;
    mount(
        doc,
        "datum",
        "root",
        Brass,
        tray(&[[13., 162., 115.], [17., 162., 115.]]),
    )?;
    mount(
        doc,
        "deck",
        "root",
        Slate,
        tray(&[[17., 164., 117.], [21., 164., 117.], [25., 159., 112.]]),
    )?;
    for (side, s) in [("L", 1.), ("R", -1.)] {
        let leg = format!("leg_{side}");
        let claw = format!("claw_{side}");
        let pos = Vec3::new(46. * s, 0., 0.);
        mount(
            doc,
            &format!("ankle_{side}"),
            &leg,
            Bronze,
            turned(
                Axis::Y,
                pos,
                &[[49., 17.], [51., 20.], [57., 20.], [59., 17.]],
                24,
                false,
            ),
        )?;
        mount(
            doc,
            &leg,
            &leg,
            Steel,
            turned(
                Axis::Y,
                pos,
                &[[59., 12.], [67., 13.], [81., 17.], [85., 16.]],
                16,
                false,
            ),
        )?;
        mount(
            doc,
            &format!("haunch_{side}"),
            &leg,
            Graphite,
            turned(
                Axis::Y,
                pos,
                &[[85., 17.], [88., 21.], [96., 21.]],
                28,
                false,
            ),
        )?;
        let foot = profile(
            Axis::Z,
            &[
                [-27., 46., 35., 17., 7.],
                [-22., 46., 36., 22., 11.],
                [0., 46., 37., 27., 12.],
                [16., 46., 37., 29., 12.],
                [27., 46., 37., 28., 11.],
            ],
            28,
            0.56,
        );
        let mut foot = foot;
        for v in &mut foot.positions {
            v.y = (37. + (v.y - 37.) * 1.08).clamp(25., 49.)
        }
        mount(doc, &claw, &claw, Graphite, place(foot, s))?;
        for j in -1..=1 {
            let k = j as f32;
            let x = 46. + 18. * k;
            let length = if j == 0 { 84. } else { 73. };
            let toe = profile(
                Axis::Z,
                &[
                    [27., x, 37., 7., 7.],
                    [33., x, 38., 8., 8.5],
                    [43., x + k, 39., 8.25, 9.],
                    [53., x + 2. * k, 38., 6.2, 6.4],
                ],
                16,
                0.79,
            );
            let nail = profile(
                Axis::Z,
                &[
                    [53., x + 3. * k, 37., 5.8, 5.9],
                    [59., x + 4. * k, 37., 7.5, 6.8],
                    [length - 6., x + 7. * k, 31., 6., 6.],
                    [length - 2., x + 8. * k, 29., 4.4, 4.],
                    [length, x + 8. * k, 28.5, 3., 3.],
                ],
                16,
                0.86,
            );
            mount(
                doc,
                &format!("digit_{side}_{}", j + 2),
                &claw,
                Bronze,
                place(toe, s),
            )?;
            mount(
                doc,
                &format!("talon_{side}_{}", j + 2),
                &claw,
                Brass,
                place(nail, s),
            )?;
        }
    }
    Ok(())
}
fn grid(rows: &[[f32; 3]], n: usize, depth: f32) -> Mesh {
    let mut slices = vec![];
    // Shape-preserving cubic section radii avoid horizontal tangent breaks.
    let tangent = |i: usize, k: usize| {
        let slope = |j: usize| (rows[j + 1][k] - rows[j][k]) / (rows[j + 1][0] - rows[j][0]);
        if i == 0 {
            return slope(0);
        }
        if i + 1 == rows.len() {
            return slope(i - 1);
        }
        let (a, b) = (slope(i - 1), slope(i));
        if a * b <= 0. {
            0.
        } else {
            2. * a * b / (a + b)
        }
    };
    for (index, pair) in rows.windows(2).enumerate() {
        let (a, b) = (pair[0], pair[1]);
        let steps = ((b[0] - a[0]) / depth).ceil() as usize;
        for i in 0..steps {
            let t = i as f32 / steps as f32;
            let value = |k: usize| {
                let d = b[0] - a[0];
                let u = 1. - t;
                u * u * (1. + 2. * t) * a[k]
                    + t * t * (3. - 2. * t) * b[k]
                    + d * u * t * (u * tangent(index, k) - t * tangent(index + 1, k))
            };
            slices.push([a[0] + t * (b[0] - a[0]), 0., 0., value(1), value(2)]);
        }
    }
    let [y, x, z] = rows[rows.len() - 1];
    slices.push([y, 0., 0., x, z]);
    profile(Axis::Y, &slices, n, 1.)
}
/// Shingled breast: the root of each curved vane sits on the common
/// breastplate datum and the lip stands clear of the next staggered row.
fn coverts(doc: &mut RigDocument) -> Result<()> {
    for (row, count) in [5i32, 6, 5, 6, 5, 4].into_iter().enumerate() {
        let spacing = if row >= 4 { 29.0 } else { 31.5 };
        let top = 270. - 28. * row as f32;
        for j in 0..count {
            let x = (j as f32 - 0.5 * (count - 1) as f32) * spacing;
            let w = 0.486 * spacing;
            let mut sections = vec![];
            for (q, width, depth, z) in [
                (37., 0.24, 2.8, 69.),
                (33., 0.54, 3.8, 69.),
                (26., 0.82, 4.1, 65.8),
                (17., 0.96, 4.4, 61.2),
                (9., 1., 4.5, 57.1),
                (4., 0.99, 4.5, 55.6),
                (0., 0.81, 3.1, 55.6),
            ] {
                sections.push([top - q, x, -z, w * width, depth]);
            }
            let mut vane = profile(Axis::Y, &sections, 20, 0.76);
            for p in &mut vane.positions {
                p.z = p.z.max(52.);
                p.y += 4. * (p.x / 85.).powi(2);
            }
            let finish = if (row == 0 && j == 2) || (row == 1 && (j == 2 || j == 3)) {
                Bronze
            } else if (j - (count - 1) / 2).abs() % 2 == 0 && count % 2 == 1 {
                Feather
            } else {
                Slate
            };
            mount(doc, &format!("covert_{row}_{j}"), "spine", finish, vane)?;
        }
    }
    Ok(())
}
fn torso(doc: &mut RigDocument) -> Result<()> {
    let mut body = grid(
        &[
            [96., 76., 46.],
            [104., 83., 54.],
            [124., 90., 65.],
            [153., 99., 78.],
            [188., 108., 85.],
            [218., 114., 88.],
            [250., 113., 84.],
            [272., 94., 72.],
            [292., 68., 52.],
        ],
        140,
        2.8,
    );
    for p in &mut body.positions {
        let t = p.x.atan2(p.z);
        let u = (p.y - 115.) / 24.;
        let v = t * 13. / TAU;
        let mut relief = 0.;
        // Staggered rows of soft scalloped covert feathers. Each vane has
        // a dark recessed root, raised lip and a subtle central rachis.
        for j in -1..=1 {
            let row = u.floor() + j as f32;
            let x = (v + 0.5 * row + 0.5).rem_euclid(1.) - 0.5;
            let d = u - row - 0.34 * (1. - (x * TAU).cos()) * 0.5;
            let edge =
                (-((d - 0.14) / 0.245).powi(2)).exp() - 0.42 * (-((d + 0.12) / 0.14).powi(2)).exp();
            relief += edge * 2.3 + 0.7 * (-(x / 0.105).powi(2) - (d / 0.43).powi(2)).exp();
        }
        relief *= ((p.y - 96.) / 24.).min((292. - p.y) / 29.).clamp(0., 1.);
        p.z += relief * t.cos();
        p.x += relief * t.sin();
        p.x = p.x.clamp(-101., 101.);
        p.z = p.z.min(52.);
    }
    mount(doc, "torso", "spine", Slate, body)?;
    let body = doc.scene.part("torso").unwrap();
    // The ribcage diffuses heat only from the three vertebrae. Appendages
    // use explicit rigid couplings at their machined mounting surfaces.
    let bones = [
        (1, Vec3::Y * 0.098, Vec3::Y * 0.130),
        (2, Vec3::Y * 0.174, Vec3::Y * 0.238),
        (3, Vec3::Y * 0.274, Vec3::Y * 0.292),
    ];
    doc.skins.insert(
        "torso".into(),
        diffuse(&body.mesh, Mat4::IDENTITY, &bones, 10)?,
    );
    mount(
        doc,
        "cervical_ring",
        "neck",
        Graphite,
        turned(
            Axis::Y,
            Vec3::ZERO,
            &[[292., 57.], [295., 62.], [299., 62.]],
            48,
            false,
        ),
    )?;
    mount(
        doc,
        "neck",
        "neck",
        Bronze,
        turned(
            Axis::Y,
            Vec3::ZERO,
            &[[299., 54.], [303., 54.], [305., 60.], [308., 60.]],
            48,
            false,
        ),
    )
}
fn wings(doc: &mut RigDocument) -> Result<()> {
    for (side, s) in [("L", 1.), ("R", -1.)] {
        let upper = format!("wing_{side}_upper");
        let lower = format!("wing_{side}_lower");
        let mut bearing = profile(
            Axis::X,
            &[
                [101., 240., -29., 14., 8.],
                [111., 240., -29., 17., 8.],
                [134., 240., -29., 18., 9.],
                [148., 240., -29., 11., 8.],
            ],
            28,
            0.66,
        );
        for v in &mut bearing.positions {
            v.z = v.z.min(-22.)
        }
        mount(
            doc,
            &format!("wing_{side}_mount"),
            "spine",
            Bronze,
            place(bearing, s),
        )?;
        let knuckle = profile(
            Axis::X,
            &[
                [101., 240., 2., 14., 18.],
                [104., 240., 2., 16., 20.],
                [109., 240., 2., 16., 20.],
                [111., 240., 2., 14., 17.],
            ],
            24,
            0.76,
        );
        mount(
            doc,
            &format!("wing_{side}_link"),
            "spine",
            Bronze,
            place(knuckle, s),
        )?;
        let mut cap = profile(
            Axis::Z,
            &[
                [-22., 148., 227., 27., 42.],
                [-17., 148., 227., 30., 46.],
                [0., 148., 227., 31., 46.],
                [10., 148., 227., 30., 43.],
                [16., 148., 227., 26., 38.],
            ],
            40,
            0.91,
        );
        for v in &mut cap.positions {
            v.x += (227. - v.y) * 0.07;
        }
        mount(doc, &upper, &upper, Slate, place(cap, s))?;
        let p = Vec3::new(140., 240., 0.);
        mount(
            doc,
            &format!("shoulder_{side}"),
            &upper,
            Brass,
            place(
                turned(
                    Axis::Z,
                    p,
                    &[[16., 15.], [19., 18.], [23., 18.], [26., 15.]],
                    32,
                    false,
                ),
                s,
            ),
        )?;
        mount(
            doc,
            &format!("shoulder_pin_{side}"),
            &upper,
            Graphite,
            place(
                turned(Axis::Z, p, &[[26., 10.], [30., 10.], [32., 8.]], 8, false),
                s,
            ),
        )?;
        // Reinforced swept pauldron over the shoulder bearing. Inner radius
        // clears its fastener, while the rear lip lands on the upper casing.
        let mut rows = vec![];
        for i in 0..=28 {
            let u = i as f32 / 28.;
            let theta = -0.43 + 2.62 * u;
            let arc = (PI * u).sin();
            let tip = (1. - arc * 5.).max(0.);
            let center = 25.4 + 2.9 * arc;
            let radius = 4. + 3. * arc - 0.85 * tip;
            rows.push(
                (0..20)
                    .map(|k| {
                        let v = TAU * k as f32 / 20.;
                        let r = center + power(v.cos(), 0.76) * radius;
                        let z = 16. + (5.3 + 4.7 * arc)
                            - (5.3 + 4.7 * arc - 1.6 * tip) * power(v.sin(), 0.74);
                        Vec3::new(140. + r * theta.cos(), 240. + r * theta.sin(), z)
                    })
                    .collect(),
            )
        }
        mount(
            doc,
            &format!("wing_{side}_guard"),
            &upper,
            Feather,
            place(solid(rows, false), s),
        )?;
        let mut hinge = profile(
            Axis::Z,
            &[
                [16., 145., 193., 21., 15.],
                [20., 145., 193., 23., 18.],
                [57., 145., 193., 23., 18.],
                [61., 145., 193., 20., 15.],
            ],
            32,
            0.79,
        );
        for p in &mut hinge.positions {
            p.y = p.y.max(179.)
        }
        mount(doc, &lower, &lower, Graphite, place(hinge, s))?;
        mount(
            doc,
            &format!("elbow_{side}"),
            &lower,
            Bronze,
            place(
                turned(
                    Axis::Z,
                    Vec3::new(145., 193., 0.),
                    &[[61., 11.], [65., 12.], [68., 10.]],
                    24,
                    false,
                ),
                s,
            ),
        )?;
        for (j, (z, end, length, finish)) in [
            (23.5, 171., 105., Feather),
            (38.5, 140., 120., Bronze),
            (53.5, 109., 99., Slate),
        ]
        .into_iter()
        .enumerate()
        {
            let start = 145. + (1. - j as f32) * 9.;
            let sections: [[f32; 5]; 9] = std::array::from_fn(|i| {
                let (t, rx, rz) = [
                    (0., 3.4, 3.),
                    (0.035, 6., 5.),
                    (0.15, 13., 6.),
                    (0.32, 18., 7.),
                    (0.58, 22., 7.45),
                    (0.79, 21., 7.45),
                    (0.91, 16., 7.),
                    (0.975, 13., 6.),
                    (1., 11., 5.),
                ][i];
                [
                    179. - length * (1. - t),
                    end * (1. - t) + start * t + 7. * (t * PI).sin(),
                    -z,
                    rx,
                    rz,
                ]
            });
            let mut feather = profile(Axis::Y, &sections, 24, 0.74);
            for p in &mut feather.positions {
                let t = (179. - p.y) / length;
                p.x += 2. * (t * PI).sin().powi(2);
            }
            mount(
                doc,
                &format!("remex_{side}_{}", j + 1),
                &lower,
                finish,
                place(feather, s),
            )?;
        }
    }
    Ok(())
}

/// A broad orbital plateau, a heart-shaped facial ruff and an inset pocket
/// per optic. Carve the bridge and cheek undercuts on the actual triangles.
fn face(doc: &mut RigDocument) -> Result<()> {
    let mut skull = grid(
        &[
            [308., 68., 61.],
            [315., 84., 85.],
            [332., 104., 106.],
            [357., 125., 114.],
            [390., 135., 117.],
            [422., 137., 115.],
            [449., 130., 108.],
            [466., 117., 96.],
            [475., 103., 82.],
            [480., 86., 65.],
        ],
        140,
        2.7,
    );
    for p in &mut skull.positions {
        let eye = Vec2::new(p.x.abs() - 57., p.y - 419.);
        let radius = eye.length();
        let taper = ((p.y - 308.) / 23.).min((480. - p.y) / 16.).clamp(0., 1.);
        if p.z > 0. {
            let theta = eye.y.atan2(eye.x);
            let outer = ((radius - 50.) / 18.).clamp(0., 1.);
            let grooves = (0.5 + 0.5 * (theta * 18. + 0.13 * radius).cos()).powi(2);
            let falloff = (-((radius - 63.) / 18.).powi(2)).exp();
            p.z += taper * falloff * outer * (2.5 + grooves * 1.8);
            p.z = p.z.min(90. + (radius - 50.).max(0.) * 0.8);
        }
    }
    let mut state = SculptState {
        reference: metric(skull),
        ..Default::default()
    };
    let mut mark =
        |kind: SculptBrushKind, points: &[[f32; 2]], radius: f32, strength: f32, dyntopo: bool| {
            let path = StrokePath3D::Rays {
                rays: points
                    .iter()
                    .map(|&[x, y]| SurfaceRay {
                        origin: Vec3::new(x, y, 250.) * 0.001,
                        direction: -Vec3::Z,
                    })
                    .collect(),
            };
            let cfg = SculptBrushConfig {
                kind,
                radius: radius * 0.001,
                strength,
                dyntopo_edge_length: dyntopo.then_some(0.0046),
                symmetry: SymmetryConfig {
                    mirror_x: true,
                    ..Default::default()
                },
                ..Default::default()
            };
            sculpt_stroke(&mut state, &path, &cfg, None)
        };
    let crest = [
        [12., 447.],
        [28., 459.],
        [50., 466.],
        [76., 467.],
        [98., 458.],
    ];
    let cheek = [[41., 363.], [66., 360.], [89., 368.], [105., 382.]];
    mark(SculptBrushKind::ClayStrips, &crest, 16., 0.52, true)?;
    mark(SculptBrushKind::Crease, &cheek, 11., 0.35, false)?;
    mark(SculptBrushKind::SmoothLaplacian, &crest, 16., 0.35, false)?;
    let mut mesh = evaluate_sculpt(&state)?;
    for p in &mut mesh.positions {
        *p *= 1000.;
        if p.z <= 0. {
            continue;
        }
        let r = Vec2::new(p.x.abs() - 57., p.y - 419.).length();
        let clamp = 90. + (r - 50.).max(0.) * 0.8;
        let bridge = 96. + (p.x.abs() - 47.).max(0.) * 0.66 + (p.y - 398.).max(0.) * 0.38;
        p.z = p.z.min(clamp.min(bridge));
    }
    mount(doc, "cranium", "head", Feather, mesh)?;
    for (side, s) in [("L", 1.), ("R", -1.)] {
        let tuft = profile(
            Axis::Y,
            &[
                [480., 61., 6., 19., 18.],
                [484., 62., 6., 20., 20.],
                [490., 68., 7., 18., 17.],
                [497., 79., 10., 14., 14.],
                [503., 92., 12., 9., 10.],
                [508., 95., 13., 4., 6.],
            ],
            24,
            0.88,
        );
        mount(doc, &format!("crest_{side}"), "head", Slate, place(tuft, s))?;
        let optic = format!("lens_{side}");
        let center = Vec3::new(57., 419., 0.);
        let disk =
            |profile: &[[f32; 2]], ring: bool| place(turned(Axis::Z, center, profile, 56, ring), s);
        mount(
            doc,
            &format!("orbit_{side}"),
            "head",
            Graphite,
            disk(
                &[
                    [90., 36.],
                    [92., 39.],
                    [95., 41.],
                    [102., 43.],
                    [108., 48.],
                    [111., 49.],
                    [114., 47.],
                ],
                false,
            ),
        )?;
        mount(
            doc,
            &format!("bezel_{side}"),
            &optic,
            Bronze,
            disk(
                &[
                    [114., 44.],
                    [116., 47.],
                    [120., 47.],
                    [122., 44.],
                    [122., 38.],
                    [119., 36.],
                    [114., 36.],
                ],
                true,
            ),
        )?;
        mount(
            doc,
            &optic,
            &optic,
            Amber,
            disk(
                &[[114., 33.], [118., 35.], [122., 34.5], [125., 32.]],
                false,
            ),
        )?;
        mount(
            doc,
            &format!("iris_{side}"),
            &optic,
            Brass,
            disk(
                &[
                    [125., 30.],
                    [128., 30.],
                    [129., 28.],
                    [129., 25.],
                    [127., 24.],
                    [125., 24.],
                ],
                true,
            ),
        )?;
        mount(
            doc,
            &format!("pupil_{side}"),
            &optic,
            Black,
            disk(
                &[
                    [125., 20.],
                    [127., 22.],
                    [130., 21.],
                    [133., 16.],
                    [135., 9.],
                    [135.7, 3.5],
                ],
                false,
            ),
        )?;
        // A swept upper eyelid follows the optical bezel. A low inner edge
        // and raised temporal ridge create the owl's oblique gaze.
        let mut rings = vec![];
        for i in 0..=27 {
            let t = i as f32 / 27.;
            let theta = (0.12 + 0.84 * t) * PI;
            let width = 4. + 3. * (t * PI).sin();
            let eye_r = 44. - 2. * t;
            rings.push(
                (0..16)
                    .map(|k| {
                        let a = TAU * k as f32 / 16.;
                        let r = eye_r + width * power(a.cos(), 0.7);
                        let z = 126. - 4. * power(a.sin(), 0.68);
                        center + Vec3::new(r * theta.cos(), r * theta.sin(), z)
                    })
                    .collect(),
            );
        }
        let hood = solid(rings, false);
        mount(doc, &format!("brow_{side}"), "head", Slate, place(hood, s))?;
    }
    Ok(())
}
fn mandible(doc: &mut RigDocument) -> Result<()> {
    let pivot = Vec3::new(0., 347., 109.);
    for (side, s) in [("L", 1.), ("R", -1.)] {
        let mut part = profile(
            Axis::X,
            &[
                [22., 347., 108., 11., 13.],
                [24., 347., 108., 13., 15.],
                [32., 347., 108., 13., 15.],
                [35., 347., 108., 11., 13.],
            ],
            32,
            0.76,
        );
        for v in &mut part.positions {
            v.z = v.z.max(96.)
        }
        mount(
            doc,
            &format!("jaw_bracket_{side}"),
            "head",
            Bronze,
            place(part, s),
        )?;
        mount(
            doc,
            &format!("journal_{side}"),
            "jaw",
            Steel,
            place(
                turned(
                    Axis::X,
                    pivot,
                    &[[35., 8.], [37., 10.], [41., 9.]],
                    24,
                    false,
                ),
                s,
            ),
        )?;
        mount(
            doc,
            &format!("journal_lock_{side}"),
            "jaw",
            Graphite,
            place(turned(Axis::X, pivot, &[[41., 5.], [45., 5.]], 6, false), s),
        )?;
    }
    let mut shaft = turned(
        Axis::X,
        pivot,
        &[[-22., 9.], [-19., 10.], [19., 10.], [22., 9.]],
        32,
        false,
    );
    for v in &mut shaft.positions {
        v.z = v.z.min(116.)
    }
    mount(doc, "jaw_axle", "jaw", Steel, shaft)?;
    let jaw = profile(
        Axis::Z,
        &[
            [116., 0., 347., 18., 6.],
            [125., 0., 349., 20., 8.],
            [143., 0., 350., 18., 8.],
            [155., 0., 351., 13., 7.],
            [164., 0., 352.4, 8., 5.],
            [168., 0., 352., 5., 4.],
        ],
        24,
        0.76,
    );
    mount(doc, "jaw", "jaw", Graphite, jaw)?;
    let mut beak = profile(
        Axis::Z,
        &[
            [96., 0., 375., 13., 13.],
            [111., 0., 378., 17., 16.],
            [129., 0., 379., 21., 20.],
            [141., 0., 376., 20., 17.],
            [152., 0., 373., 16., 13.],
            [162., 0., 368., 11., 9.],
            [168., 0., 362., 6., 6.],
            [170., 0., 359., 3.5, 3.],
        ],
        32,
        0.83,
    );
    for p in &mut beak.positions {
        p.x *= 1. - 0.26 * ((p.y - 373.) / 21.).clamp(0., 1.);
    }
    mount(doc, "beak", "head", Brass, beak)?;
    Ok(())
}

pub fn helio_v2() -> Result<RigDocument> {
    let mut doc = RigDocument {
        skeleton: skeleton(),
        scene: Scene {
            name: "HELIO v2 · Nocturnal survey automaton".into(),
            parts: vec![],
            ..Default::default()
        },
        ..Default::default()
    };
    base_and_feet(&mut doc)?;
    torso(&mut doc)?;
    coverts(&mut doc)?;
    wings(&mut doc)?;
    face(&mut doc)?;
    mandible(&mut doc)?;
    doc.clips.push(RigClip {
        name: "idle_and_scan".into(),
        frames: [
            (0., 0., 0., 0.),
            (0.7, -15., 4., 7.),
            (1.65, 25., 24., 35.),
            (2.4, 25., 14., 25.),
            (3.6, 0., 0., 0.),
        ]
        .into_iter()
        .map(|(time_seconds, h, j, w)| RigFrame {
            time_seconds,
            pose: helio_pose(h, j, w),
        })
        .collect(),
    });
    Ok(doc)
}
