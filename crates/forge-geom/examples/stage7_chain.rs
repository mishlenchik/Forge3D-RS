//! End-to-end geometry gate; input is the unedited Scene decoded by forge-io.
use forge_core::*;
use forge_geom::*;
use serde::Serialize;
use serde_json::json;
use std::{collections::BTreeMap, env, fs, path::Path};
type Any<T> = std::result::Result<T, Box<dyn std::error::Error>>;
fn save(path: impl AsRef<Path>, value: &impl Serialize) -> Any<()> {
    fs::write(path, serde_json::to_vec(value)?)?;
    Ok(())
}
fn scene(parts: Vec<Part>, sha: &str) -> Scene {
    Scene {
        name: format!("Barramundi / {sha}"),
        parts,
        ..Default::default()
    }
}
fn uv_band(m: &Mesh, offset: u32, height: u32) -> Any<(Mesh, usize)> {
    let mut a = uv_unwrap(
        m,
        &UvUnwrapParams {
            width: 2048,
            height,
            padding: 4,
            texels_per_unit: None,
        },
    )?;
    let stats = uv_atlas_metrics(&a)?;
    println!(
        "atlas {}..{} px, {} charts, {:?}",
        offset,
        offset + height,
        a.islands.len(),
        stats
    );
    for uv in &mut a.mesh.uvs {
        uv.y = (uv.y * height as f32 + offset as f32) / 2048.;
    }
    Ok((a.mesh, a.islands.len()))
}
fn guide(b: Aabb, points: &[(f32, f32)]) -> Any<Sketch3DStroke> {
    let s = Sketch3DStroke {
        points: points
            .iter()
            .map(|(u, v)| {
                Vec3::new(
                    b.max.x + b.size().x,
                    b.min.y + v * b.size().y,
                    b.max.z - u * b.size().z,
                )
            })
            .collect(),
        radius_m: b.size().z * 0.0024,
        radial_segments: 10,
    };
    Ok(resample_sketch3d(&s, 6)?)
}
fn verify_rings(m: &Mesh, z: &[f32]) -> Vec<usize> {
    let h = HalfEdgeMesh::new(m).unwrap();
    z.iter()
        .map(|&q| {
            let mut degree = BTreeMap::<u32, usize>::new();
            for edge in &h.half_edges {
                let (a, b) = (edge.origin, h.half_edges[edge.next].origin);
                if (h.mesh.positions[a as usize].z - q).abs() < 1e-6
                    && (h.mesh.positions[b as usize].z - q).abs() < 1e-6
                {
                    *degree.entry(a).or_default() += 1;
                }
            }
            assert!(
                degree.len() >= 3 && degree.values().all(|&d| d == 2),
                "open or missing joint ring at {}: {:?}",
                q,
                degree
            );
            degree.len()
        })
        .collect()
}
fn main() -> Any<()> {
    let args: Vec<String> = env::args().collect();
    let out = Path::new(&args[1]);
    let sha = &args[2];
    assert_eq!(sha.len(), 64);
    let input: Scene = serde_json::from_slice(&fs::read(out.join("dirty.json"))?)?;
    let report = analyze_imported_mesh(&input, None)?;
    save(out.join("ImportedAssetReport.json"), &report)?;
    let (mut body, repair, offset) = prepare_imported_body(&input)?;
    body.id = "body".into();
    let b = body.mesh.bounds().unwrap();
    println!("input_sha256={sha} imported={} vertices, {} triangles. repair={repair:?}; auto offset={offset:?} bounds={b:?}",report.facts.vertex_count,report.facts.triangle_count);
    assert_eq!(repair.closed_shells, 3);
    assert_eq!(repair.flipped_faces, 352);
    assert!(repair.opposed_normals > 2100);
    assert!(is_watertight(&body.mesh));
    assert_eq!(b.min.y, 0.);
    let (skeleton, joints) = auto_axial_skeleton(&body.mesh)?;
    println!(
        "detected={joints:?}; autogen bones={}",
        skeleton.bones.len()
    );
    let controls: [&[(f32, f32)]; 3] = [
        &[
            (0.205, 0.604),
            (0.258, 0.586),
            (0.306, 0.525),
            (0.320, 0.435),
            (0.287, 0.323),
            (0.245, 0.269),
        ],
        &[
            (0.314, 0.6),
            (0.402, 0.627),
            (0.539, 0.61),
            (0.65, 0.547),
            (0.733, 0.487),
            (0.813, 0.448),
        ],
        &[
            (0.43, 0.31),
            (0.50, 0.30),
            (0.579, 0.31),
            (0.651, 0.349),
            (0.715, 0.406),
        ],
    ];
    let source_tree = SculptBvh::new(&body.mesh)?;
    let mut sketches = vec![body.clone()];
    let mut residual = 0f32;
    let mut samples = vec![];
    for (i, path) in controls.iter().enumerate() {
        let stroke = guide(b, path)?;
        let (snapped, hits) = snap_sketch3d(
            &stroke,
            &source_tree,
            SketchProjection::Ray(-Vec3::X),
            b.size().x * 3.,
            stroke.radius_m * 0.65,
        )?;
        for hit in &hits {
            residual = residual.max(source_tree.closest(hit.position).unwrap().distance);
        }
        let m = sketch_to_mesh(&snapped)?;
        assert!(is_watertight(&m));
        println!(
            "guide {i}: {} snapped points {} triangles; closed; residual={} m",
            hits.len(),
            m.triangle_count(),
            residual
        );
        samples.push(hits);
        sketches.push(Part {
            id: format!("guide_{i}"),
            label: format!("Sketch3D {i}"),
            mesh: m,
            material: Material {
                name: "electric-blue titanium".into(),
                base_color: [0.02, 0.38, 0.94, 1.],
                metallic: 0.58,
                roughness: 0.31,
                ..Default::default()
            },
            ..Default::default()
        });
    }
    save(out.join("guides.json"), &scene(sketches, sha))?;
    save(out.join("snap_hits.json"), &samples)?;
    assert!(residual < 1e-6);
    let cfg = RetopoConfig {
        target_faces: body.mesh.faces.len() * 3 / 4,
        ..Default::default()
    };
    let vol = signed_volume(&body.mesh);
    let cage = auto_retopology(&body.mesh, &joints, &cfg)?;
    let mut levels: Vec<_> = joints
        .iter()
        .flat_map(|p| [-1., 0., 1.].map(|a| p.z + a * cfg.joint_loop_spacing_m))
        .collect();
    levels.sort_by(f32::total_cmp);
    let loops = verify_rings(&cage, &levels);
    let q = cage.faces.iter().filter(|f| f.len() == 4).count();
    let ratio = signed_volume(&cage) / vol;
    let quad_fraction = q as f64 / cage.faces.len() as f64;
    println!("retopo polygons={} quads={q} ratio={quad_fraction:.6} volume_ratio={ratio:.8} watertight={} rings_z_m={levels:?} ring_vertices={loops:?}",cage.faces.len(),is_watertight(&cage));
    assert!(is_watertight(&cage) && (0.99..=1.01).contains(&ratio) && quad_fraction > 0.75);
    body.mesh = cage.clone();
    save(
        out.join("retopo_cage.json"),
        &scene(vec![body.clone()], sha),
    )?;
    let (unwrapped, body_charts) = uv_band(&body.mesh, 0, 1900)?;
    body.mesh = unwrapped;
    let weights = auto_skin_mesh(
        &body.mesh,
        &skeleton,
        &SkinningConfig {
            method: SkinningMethod::Geodesic,
            ..Default::default()
        },
    )?;
    let mixed = weights.iter().filter(|w| w.weights[1] > 0.001).count();
    let norm_error = weights
        .iter()
        .map(|w| (w.weights.iter().sum::<f32>() - 1.).abs())
        .fold(0f32, f32::max);
    println!(
        "auto_skin vertices={}, mixed={}, max_weight_error={}",
        weights.len(),
        mixed,
        norm_error
    );
    assert!(mixed > 0 && norm_error < 1e-6);
    let rig = RigDocument {
        scene: scene(vec![body.clone()], sha),
        skeleton,
        skins: BTreeMap::from([("body".into(), weights)]),
        ..Default::default()
    };
    save(out.join("rig.json"), &rig)?;
    let metrics = json!({"source_sha256":"ecc3bafb6b00f2c8b810863c388e3768a7b7ea0d0335e8cb8c574c266e571f4a","dirty_sha256":sha,"dirty_node":input.parts[0].transform,"input_triangles":report.facts.triangle_count,"repair":repair,"automated_world_offset_m":offset,"engine_bounds_m":b,"snap_max_residual_m":residual,"guide_samples":samples.iter().map(Vec::len).sum::<usize>(),"retopo_faces":cage.faces.len(),"quads":q,"quad_fraction":quad_fraction,"volume_ratio":ratio,"closed":is_watertight(&cage),"body_charts":body_charts,"joint_z_m":levels,"loop_vertices":loops,"inferred_joints_m":joints,"skeleton_bones":rig.skeleton.bones.len(),"skin_vertices":rig.skins["body"].len(),"mixed_vertices":mixed,"max_weight_error":norm_error});
    save(out.join("mesh_metrics.json"), &metrics)?;
    animation(
        out,
        &rig,
        samples[1].last().unwrap().position,
        metrics.clone(),
    )?;
    println!("{metrics}");
    Ok(())
}

fn motion() -> Any<(AuthoredCurveClip, AuthoredCurveClip)> {
    let mut blocked = AuthoredCurveClip {
        name: "Tag / Stepped".into(),
        duration_s: 2.,
        bindings: Vec::new(),
    };
    let mut curved = AuthoredCurveClip {
        name: "Tag / Bezier".into(),
        duration_s: 2.,
        bindings: Vec::new(),
    };
    for (bone, axis, amplitude, delay) in [
        ("spine_1", Axis3::X, 0.122, 0.),
        ("spine_1", Axis3::Y, 0.118, 0.),
        ("spine_2", Axis3::X, 0.236, 0.08),
        ("spine_2", Axis3::Y, 0.194, 0.08),
    ] {
        let curve = AnimationCurve {
            keys: [0., 0.86, -0.63, 1., -0.68, 0.8, -0.59, 0.35, 0.]
                .iter()
                .enumerate()
                .map(|(i, a)| CurveKey {
                    time_s: i as f32 * 0.24,
                    value: a * amplitude,
                    interpolation: CurveInterpolation::Stepped,
                    in_handle: None,
                    out_handle: None,
                })
                .collect(),
            modifiers: vec![],
        };
        curve.validate()?;
        let spline = spline_blocking(&curve, delay)?;
        let binding = AnimationCurveBinding {
            target: bone.into(),
            channel: AnimationCurveChannel::Rotation { axis },
            curve,
        };
        curved.bindings.push(AnimationCurveBinding {
            curve: spline,
            ..binding.clone()
        });
        blocked.bindings.push(binding);
    }
    Ok((blocked, curved))
}

fn ribbon(state: &SpringStrap) -> Any<Mesh> {
    let points = state
        .points()
        .iter()
        .copied()
        .map(FloorContactConstraint::authored_to_engine)
        .collect::<Vec<_>>();
    let width = Vec3::X.cross(points[1] - points[0]).normalize();
    let stroke = Sketch3DStroke {
        points,
        radius_m: 0.0055,
        radial_segments: 8,
    };
    let raw = sketch_ribbon(&stroke, 0.0014, width)?;
    let canonical = HalfEdgeMesh::new(&raw)?.mesh;
    Ok(recalculate_normals(&canonical, NormalMode::AngleWeighted)?)
}
fn animation(
    out: &Path,
    rig: &RigDocument,
    pin_at: Vec3,
    mut metrics: serde_json::Value,
) -> Any<()> {
    let (block, clip) = motion()?;
    save(out.join("stepped.json"), &block)?;
    save(out.join("bezier.json"), &clip)?;
    let mut rigid_cfg = PhysicsSimConfig {
        timestep_s: 1. / 24.,
        substeps: 8,
        iterations: 8,
        ..Default::default()
    };
    rigid_cfg.contact.restitution = 0.;
    let mut strap_cfg = rigid_cfg;
    strap_cfg.contact.use_mesh_proxy = true;
    strap_cfg.spring = SpringMassConfig {
        mass_kg: 0.0015,
        stiffness_n_m: 1800.,
        bend_stiffness_n_m: 135.,
        damping_ns_m: 0.006,
        thickness_m: 0.012,
    };
    let mut body = RigidState {
        translation_m: Vec3::Z * 0.054,
        ..Default::default()
    };
    let pin = SurfacePin::bind(&rig.scene.parts[0].mesh, pin_at, 0.0065)?;
    let initial = FloorContactConstraint::engine_to_authored(pin.sample(&rig.scene.parts[0].mesh)?)
        + body.translation_m;
    let mut strap = SpringStrap::new(
        (0..=11)
            .map(|i| initial + Vec3::new(0.29, 0.93, -0.38).normalize() * 0.015 * (i as f32))
            .collect(),
    )?;
    let mut trace = vec![];
    let mut template: Option<(UvAtlas, Mesh)> = None;
    let mut min_height = f32::INFINITY;
    let mut max_strain = 0f32;
    let mut min_gap = f32::INFINITY;
    let mut proxy_contacts = 0;
    let mut grounded = 0;
    let mut floor_steps = 0;
    let mut smallest_cloth_z = f32::INFINITY;
    fs::create_dir_all(out.join("frames"))?;
    for f in 0..48 {
        let t = f as f32 / 24.;
        let (mut scene, rigid) = sample_secondary_clip(rig, &clip, t, &mut body, &rigid_cfg, None)?;
        let part = &mut scene.parts[0];
        for p in &mut part.mesh.positions {
            *p += part.transform.translation;
        }
        part.transform = Transform::default();
        let proxy = MeshCollider::from_engine_mesh(&part.mesh)?;
        let pin_point = FloorContactConstraint::engine_to_authored(pin.sample(&part.mesh)?);
        let cloth = strap.advance(pin_point, &strap_cfg, Some(&proxy))?;
        assert_eq!(strap.points()[0], pin_point);
        let current = ribbon(&strap).map_err(|e| format!("ribbon at frame {f}: {e}"))?;
        if template.is_none() {
            let mut a = uv_unwrap(
                &current,
                &UvUnwrapParams {
                    width: 2048,
                    height: 148,
                    padding: 4,
                    texels_per_unit: None,
                },
            )?;
            uv_atlas_metrics(&a)?;
            for uv in &mut a.mesh.uvs {
                uv.y = (1900. + 148. * uv.y) / 2048.;
            }
            template = Some((a, current.clone()));
        }
        let (atlas, rest) = template.as_ref().unwrap();
        assert_eq!(
            rest.faces, current.faces,
            "unstable ribbon topology at frame {f}"
        );
        let mut ribbon_mesh = atlas.mesh.clone();
        for (i, &v) in atlas.source_vertices.iter().enumerate() {
            ribbon_mesh.positions[i] = current.positions[v as usize];
            ribbon_mesh.normals[i] = current.normals[v as usize];
        }
        assert!(is_watertight(&ribbon_mesh));
        let gap = SculptBvh::new(&part.mesh)?.surface_clearance(&SculptBvh::new(&ribbon_mesh)?);
        min_gap = min_gap.min(gap);
        smallest_cloth_z = smallest_cloth_z.min(ribbon_mesh.bounds().unwrap().min.y);
        scene.parts.push(Part {
            id: "strap".into(),
            label: "Sketch3D / flexible tracking tag".into(),
            mesh: ribbon_mesh,
            material: Material {
                name: "signal vermilion weave".into(),
                base_color: [0.88, 0.044, 0.018, 1.],
                roughness: 0.78,
                ..Default::default()
            },
            ..Default::default()
        });
        let min_z = scene
            .parts
            .iter()
            .flat_map(|p| &p.mesh.positions)
            .map(|&p| FloorContactConstraint::engine_to_authored(p).z)
            .fold(f32::INFINITY, f32::min);
        min_height = min_height.min(min_z);
        max_strain = max_strain.max(cloth.max_strain);
        proxy_contacts += cloth.proxy_contacts;
        floor_steps += cloth.floor_contacts;
        grounded += usize::from(min_z == 0.);
        println!("frame={f:02} t={t:.6} surface_min_z_mm={:.7} strap_proxy_hits={} strap_floor_hits={} strain={:.5} strap_surface_gap_mm={:.6}",min_z*1000.,cloth.proxy_contacts,cloth.floor_contacts,cloth.max_strain,gap*1000.);
        assert!(min_z >= 0. && rigid.minimum_z_m == scene.parts[0].mesh.bounds().unwrap().min.y);
        trace.push(json!({"frame":f,"time_s":t,"surface_min_z_m":min_z,"rigid":rigid,"strap":cloth,"point_chain_z_up_m":strap.points(),"strap_surface_gap_m":gap}));
        save(out.join(format!("frames/{f:03}.json")), &scene)?;
        if f == 0 {
            let mut bind = scene.clone();
            bind.parts[0] = rig.scene.parts[0].clone();
            let delta = body.translation_m;
            for p in &mut bind.parts[1].mesh.positions {
                *p -= FloorContactConstraint::authored_to_engine(delta);
            }
            save(out.join("retopo.json"), &bind)?;
        }
        if f == 30 {
            assert_eq!(min_z, 0.);
            save(out.join("contact.json"), &scene)?;
        }
    }
    save(out.join("physics_trace.json"), &trace)?;
    metrics["physics"] = json!({"units":"SI, +Z authored; +Y engine","frames":48,"fps":24,"contact_frame":30,"grounded_frames":grounded,"min_surface_z_m":min_height,"min_strap_surface_z_m":smallest_cloth_z,"min_strap_body_gap_m":min_gap,"max_absolute_strain":max_strain,"strap_mesh_proxy_corrections":proxy_contacts,"strap_floor_corrections":floor_steps,"pin":pin,"rigid_cfg":rigid_cfg,"strap_cfg":strap_cfg});
    println!("{metrics}");
    assert!(
        grounded >= 24
            && min_height == 0.
            && smallest_cloth_z >= 0.
            && proxy_contacts > 0
            && floor_steps > 0
            && min_gap > 0.
            && max_strain < 0.2
    );
    save(out.join("metrics.json"), &metrics)?;
    Ok(())
}
