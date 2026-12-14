use forge_core::{Mesh, UvAtlas, UvUnwrapParams, Vec3};
use forge_geom::{helio_v2, is_watertight, primitive, uv_atlas_metrics, uv_unwrap, Primitive};
use glam::DVec2;

fn cube() -> Mesh {
    primitive(&Primitive::Box {
        size: Vec3::splat(2.),
    })
    .unwrap()
}

// Independent all-pairs test: clip one triangle by the three edge half
// planes of the other, reject nonzero intersection area. Shared edges OK.
fn no_overlap(atlas: &UvAtlas) {
    let m = &atlas.mesh;
    let tris: Vec<_> = m
        .triangles()
        .map(|t| t.map(|i| m.uvs[i as usize].as_dvec2()))
        .collect();
    let cross = |a: DVec2, b: DVec2, c: DVec2| (b - a).perp_dot(c - a);
    for (i, &[a, b, c]) in tris.iter().enumerate() {
        assert!(cross(a, b, c) > 0.);
        for t in &tris[..i] {
            let [d, e, f] = *t;
            if a.max(b).max(c).cmple(d.min(e).min(f)).any()
                || a.min(b).min(c).cmpge(d.max(e).max(f)).any()
            {
                continue;
            }
            let mut poly = t.to_vec();
            for (start, end) in [(a, b), (b, c), (c, a)] {
                let input = std::mem::take(&mut poly);
                for (&p, &q) in input.iter().zip(input.iter().cycle().skip(1)) {
                    let dp = cross(start, end, p);
                    let dq = cross(start, end, q);
                    if dp >= 0. {
                        poly.push(p);
                    }
                    if (dp > 0. && dq < 0.) || (dp < 0. && dq > 0.) {
                        poly.push(p.lerp(q, dp / (dp - dq)));
                    }
                }
            }
            let sum = poly
                .iter()
                .zip(poly.iter().cycle().skip(1))
                .map(|(p, q)| p.perp_dot(*q))
                .sum::<f64>();
            assert!(sum.abs() < 1e-12, "overlap at {i}: {sum}");
        }
    }
}

#[test]
fn rectangular_atlas_preserves_normals_mapping_and_density() {
    let m = cube();
    for (width, height) in [(512, 256), (256, 512)] {
        let opts = UvUnwrapParams {
            width,
            height,
            padding: 3,
            texels_per_unit: Some(32.),
        };
        let a = uv_unwrap(&m, &opts).unwrap();
        assert_eq!(a, uv_unwrap(&m, &opts).unwrap());
        assert_eq!(a.islands.len(), 6);
        assert!(is_watertight(&a.mesh));
        no_overlap(&a);
        let qc = uv_atlas_metrics(&a).unwrap();
        assert!((qc.coverage - 24. * 32. * 32. / (width * height) as f64).abs() < 1e-6);
        assert!((qc.min_density - 32.).abs() < 1e-4 && (qc.max_density - 32.).abs() < 1e-4);
        for (s, t) in m.triangles().zip(a.mesh.triangles()) {
            for (i, j) in s.into_iter().zip(t) {
                assert_eq!(a.source_vertices[j as usize], i);
                assert_eq!(a.mesh.normals[j as usize], m.normals[i as usize]);
                assert_eq!(a.mesh.positions[j as usize], m.positions[i as usize]);
            }
        }
        let mut b = a.clone();
        let src = b.mesh.faces[0].clone();
        let dst = b.mesh.faces[10].clone();
        for (i, j) in src.into_iter().zip(dst) {
            b.mesh.uvs[j as usize] = b.mesh.uvs[i as usize];
        }
        assert!(uv_atlas_metrics(&b).is_err());
    }
}

#[test]
fn organic_charts_and_overlapping_projection_are_split() {
    let m = primitive(&Primitive::Torus {
        major_radius: 1.,
        minor_radius: 0.37,
        segments: 32,
        sides: 16,
    })
    .unwrap();
    let opts = UvUnwrapParams::default();
    let atlas = uv_unwrap(&m, &opts).unwrap();
    no_overlap(&atlas);
    let qc = uv_atlas_metrics(&atlas).unwrap();
    assert!(qc.coverage > 0.35, "{qc:?}");
    assert!(qc.seam_vertices > 0 && qc.max_density / qc.min_density < 1.5);
    assert!(atlas.islands.len() < atlas.mesh.triangle_count() / 5);
    // Spiral ramp: adjacent normals agree, but whole-chart projection folds
    // over the previous turn. An angle-only projection is not sufficient.
    let mut ramp = Mesh::default();
    for k in 0..=64 {
        let t = k as f32 * std::f32::consts::TAU / 32.;
        for r in [1., 2.] {
            ramp.positions
                .push(Vec3::new(t.cos() * r, t.sin() * r, t * 0.015));
        }
        if k > 0 {
            let i = k * 2;
            ramp.faces.push(vec![i - 2, i - 1, i + 1, i]);
        }
    }
    let atlas = uv_unwrap(&ramp, &opts).unwrap();
    assert!(atlas.islands.len() >= 2 && atlas.islands.len() < 16);
    no_overlap(&atlas);
}

#[test]
fn fail_instead_of_overpacking_or_emitting_invalid_uvs() {
    let m = cube();
    for d in [f32::NAN, 0., -1., f32::INFINITY, 1e9] {
        let params = UvUnwrapParams {
            texels_per_unit: Some(d),
            ..Default::default()
        };
        assert!(uv_unwrap(&m, &params).is_err());
    }
    for (width, height, padding) in [(8, 8, 3), (0, 1, 0), (8193, 4096, 4), (32, 32, u32::MAX)] {
        assert!(uv_unwrap(
            &m,
            &UvUnwrapParams {
                width,
                height,
                padding,
                texels_per_unit: None
            }
        )
        .is_err());
    }
    let broken = Mesh {
        positions: vec![Vec3::ZERO, Vec3::X, Vec3::X * 2.],
        faces: vec![vec![0, 1, 2]],
        ..Default::default()
    };
    assert!(uv_unwrap(&broken, &Default::default()).is_err());
}

#[test]
#[ignore = "full 73k-triangle hero atlas and metrics"]
fn whole_helio_atlas() {
    let scene = helio_v2().unwrap().scene;
    let mut mesh = Mesh::default();
    for part in &scene.parts {
        let transform = scene.world_matrix(&part.id).unwrap();
        let off = mesh.positions.len() as u32;
        mesh.positions.extend(
            part.mesh
                .positions
                .iter()
                .map(|&p| transform.transform_point3(p)),
        );
        mesh.faces.extend(
            part.mesh
                .faces
                .iter()
                .map(|f| f.iter().map(|&i| i + off).collect::<Vec<_>>()),
        );
    }
    for width in [2048, 4096] {
        let t = std::time::Instant::now();
        let a = uv_unwrap(
            &mesh,
            &UvUnwrapParams {
                width,
                height: width,
                ..Default::default()
            },
        )
        .unwrap();
        let elapsed = t.elapsed();
        let qc = uv_atlas_metrics(&a).unwrap();
        println!(
            "{}²: {} triangles, {} islands, {:?}, {:?}",
            width,
            a.mesh.triangle_count(),
            a.islands.len(),
            elapsed,
            qc
        );
        let tri_uv: Vec<f64> = a
            .mesh
            .triangles()
            .map(|t| {
                let [p, q, r] = t.map(|v| a.mesh.uvs[v as usize].as_dvec2());
                (q - p).perp_dot(r - p) * 0.5 * (width * width) as f64
            })
            .collect();
        let tri_world: Vec<f64> = a
            .mesh
            .triangles()
            .map(|t| {
                let [p, q, r] = t.map(|v| a.mesh.positions[v as usize].as_dvec3());
                (q - p).cross(r - p).length() * 0.5
            })
            .collect();
        let mut densities: Vec<f64> = tri_uv
            .iter()
            .zip(&tri_world)
            .map(|(u, w)| (u / w).sqrt())
            .collect();
        let mut chart_sizes: Vec<f64> = a
            .islands
            .iter()
            .map(|c| c.triangles.iter().map(|&i| tri_uv[i as usize]).sum())
            .collect();
        densities.sort_unstable_by(f64::total_cmp);
        chart_sizes.sort_unstable_by(f64::total_cmp);
        let limits = |v: &[f64]| [0, 1, 5, 50, 95, 99, 100].map(|p| v[(v.len() - 1) * p / 100]);
        let counts =
            [4., 16., 64., 256.].map(|area| chart_sizes.iter().filter(|&&a| a < area).count());
        println!(
            "island px² [min,p01,p05,median,p95,p99,max] {:?}; <4/16/64/256 px² {:?}; density {:?}",
            limits(&chart_sizes),
            counts,
            limits(&densities)
        );
        if width == 2048 && std::env::var_os("ATLAS_PARTS").is_some() {
            let mut offset = 0usize;
            for part in &scene.parts {
                let end = offset + part.mesh.triangle_count();
                let islands: Vec<_> = a
                    .islands
                    .iter()
                    .filter(|c| (offset..end).contains(&(c.triangles[0] as usize)))
                    .collect();
                let min_px = islands
                    .iter()
                    .map(|c| c.triangles.iter().map(|&i| tri_uv[i as usize]).sum::<f64>())
                    .fold(f64::INFINITY, f64::min);
                println!(
                    "{} {} tris {} islands {:.2} min",
                    part.id,
                    end - offset,
                    islands.len(),
                    min_px
                );
                offset = end;
            }
        }
        assert!(a.islands.len() <= 660);
        assert!(qc.coverage > 0.54 && qc.max_density / qc.min_density < 1.19);
        assert!(chart_sizes[0] > 32. * (width as f64 / 2048.).powi(2));
        if let Some(dir) = std::env::var_os("FORGE_ATLAS_AUDIT_DIR") {
            let path = std::path::Path::new(&dir).join(format!("helio-{width}.json"));
            let tmp = path.with_extension("json.tmp");
            std::fs::write(&tmp, serde_json::to_vec(&a).unwrap()).unwrap();
            std::fs::rename(tmp, path).unwrap();
        }
    }
}
