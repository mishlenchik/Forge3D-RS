use forge_core::{BooleanOp, Mesh, Quat, Vec3, VoxelRemeshParams};
use forge_geom::{
    is_watertight, primitive, signed_volume, uv_unwrap, voxel_boolean, voxel_remesh, HalfEdgeMesh,
    Primitive,
};

fn options(voxel_size: f32) -> VoxelRemeshParams {
    VoxelRemeshParams {
        voxel_size,
        max_cells: 1_000_000,
    }
}
fn box_at(size: f32, center: Vec3) -> Mesh {
    let mut m = primitive(&Primitive::Box {
        size: Vec3::splat(size),
    })
    .unwrap();
    for p in &mut m.positions {
        *p += center;
    }
    m
}
fn combine(a: &Mesh, b: &Mesh) -> Mesh {
    let mut m = Mesh {
        positions: a.positions.clone(),
        faces: a.faces.clone(),
        ..Default::default()
    };
    let offset = m.positions.len() as u32;
    m.positions.extend_from_slice(&b.positions);
    m.faces.extend(
        b.faces
            .iter()
            .map(|f| f.iter().map(|k| k + offset).collect::<Vec<_>>()),
    );
    m
}
fn closed(mesh: &Mesh) {
    assert!(is_watertight(mesh));
    assert!(signed_volume(mesh) > 0.);
    assert!(mesh.uvs.is_empty());
    assert_eq!(mesh.normals.len(), mesh.positions.len());
    assert!(mesh.positions.iter().all(|v| v.is_finite()));
    assert!(mesh.normals.iter().all(|n| n.is_normalized()));
}
fn near_volume(out: &Mesh, target: f64, tolerance: f64) {
    closed(out);
    let vol = signed_volume(out);
    println!(
        "volume {vol:.6} vs {target:.6} ({} triangles)",
        out.faces.len()
    );
    assert!(
        (vol - target).abs() / target < tolerance,
        "{vol} vs {target}"
    );
}

#[test]
fn voxels_match_analytic_csg_and_avoid_internal_walls() {
    let a = box_at(2., Vec3::ZERO);
    let b = box_at(2., Vec3::X);
    let opt = options(0.2);
    for (op, expected) in [
        (BooleanOp::Union, 12.),
        (BooleanOp::Difference, 4.),
        (BooleanOp::Intersection, 4.),
    ] {
        let out = voxel_boolean(&a, &b, op, &opt).unwrap();
        near_volume(&out, expected, 0.05);
        assert_eq!(out, voxel_boolean(&a, &b, op, &opt).unwrap());
    }
    let shared = combine(&a, &b);
    near_volume(&voxel_remesh(&shared, &opt).unwrap(), 12., 0.05);
    let touching = combine(&a, &box_at(2., Vec3::X * 2.));
    let out = voxel_remesh(&touching, &opt).unwrap();
    near_volume(&out, 16., 0.05);
    assert!(!out
        .positions
        .iter()
        .any(|p| (p.x - 1.).abs() < 0.1 && p.y.abs() < 0.7 && p.z.abs() < 0.7));
    assert_eq!(
        voxel_boolean(&a, &a, BooleanOp::Difference, &opt).unwrap(),
        Mesh::default()
    );
    assert_eq!(
        voxel_boolean(&a, &box_at(2., Vec3::X * 3.), BooleanOp::Intersection, &opt).unwrap(),
        Mesh::default()
    );
}

#[test]
fn cavity_signed_winding_and_resolution_convergence() {
    let a = box_at(2., Vec3::ZERO);
    let mut hole = box_at(1., Vec3::ZERO);
    for f in &mut hole.faces {
        f.reverse();
    }
    let shell = combine(&a, &hole);
    let out = voxel_remesh(&shell, &options(0.125)).unwrap();
    near_volume(&out, 7., 0.03);
    let inner = out
        .positions
        .iter()
        .zip(&out.normals)
        .filter(|(p, _)| p.abs().max_element() < 0.6);
    let mut count = 0;
    for (p, n) in inner {
        assert!(p.dot(*n) < 0.);
        count += 1;
    }
    assert!(count > 100);
    let coarse = voxel_remesh(&a, &options(0.35)).unwrap();
    let fine = voxel_remesh(&a, &options(0.14)).unwrap();
    assert!((signed_volume(&fine) - 8.).abs() < (signed_volume(&coarse) - 8.).abs());
}

#[test]
fn curved_hard_surface_joint_and_genus_preservation() {
    let mut torus = primitive(&Primitive::Torus {
        major_radius: 1.,
        minor_radius: 0.30,
        segments: 40,
        sides: 14,
    })
    .unwrap();
    for v in &mut torus.positions {
        *v = Quat::from_rotation_z(0.42) * (*v);
    }
    let opt = options(0.13);
    let result = voxel_remesh(&torus, &opt).unwrap();
    near_volume(&result, signed_volume(&torus), 0.10);
    let hm = HalfEdgeMesh::new(&result).unwrap();
    assert_eq!(
        hm.mesh.positions.len() + hm.mesh.faces.len(),
        hm.half_edges.len() / 2,
        "Euler characteristic must remain 0 for a torus"
    );
    let block = box_at(0.85, Vec3::new(0.95, 0.4, 0.));
    let joint = voxel_boolean(&torus, &block, BooleanOp::Union, &opt).unwrap();
    closed(&joint);
    let joint_volume = signed_volume(&joint);
    assert!(joint_volume > signed_volume(&result));
    assert!(joint_volume < signed_volume(&result) + signed_volume(&block));
    let atlas = uv_unwrap(&joint, &Default::default()).unwrap();
    assert!(is_watertight(&atlas.mesh));
    println!(
        "angle joint {joint_volume:.6}, {} atlas triangles, {} islands",
        atlas.mesh.triangle_count(),
        atlas.islands.len()
    );
}

#[test]
fn invalid_grid_and_open_input_are_rejected() {
    let mut m = box_at(2., Vec3::ZERO);
    for step in [-1., 0., f32::NAN, f32::INFINITY, f32::MIN_POSITIVE, 10.] {
        assert!(voxel_remesh(&m, &options(step)).is_err());
    }
    let tiny = VoxelRemeshParams {
        voxel_size: 0.125,
        max_cells: 1000,
    };
    let msg = voxel_remesh(&m, &tiny).unwrap_err().0;
    assert!(
        msg.contains("20x20x20") && msg.contains("8000") && msg.contains("1000"),
        "{msg}"
    );
    m.faces.pop();
    assert!(voxel_remesh(&m, &options(0.2)).is_err());
    m.faces[0][0] = u32::MAX;
    assert!(voxel_remesh(&m, &options(0.2)).is_err());
}

#[test]
#[ignore = "exact CLI gimbal seat; two dense voxel operations"]
fn polish_preserves_chamfers_and_bore_orientation() {
    use forge_geom::{apply_modifier, finish_bore, Modifier};
    let plate = primitive(&Primitive::Box {
        size: Vec3::new(0.8, 0.15, 0.58),
    })
    .unwrap();
    let plate = apply_modifier(&plate, &Modifier::Bevel { width: 0.037 }).unwrap();
    let mut seat = primitive(&Primitive::UvSphere {
        radius: 1.,
        segments: 48,
        rings: 24,
    })
    .unwrap();
    let center = Vec3::Y * 0.025;
    let radii = Vec3::new(0.291, 0.23, 0.225);
    for p in &mut seat.positions {
        *p = *p * radii + center;
    }
    let grid = options(0.009);
    let shell = voxel_boolean(&plate, &seat, BooleanOp::Union, &grid).unwrap();
    let mut bore = primitive(&Primitive::Cylinder {
        radius: 0.124,
        height: 0.61,
        segments: 64,
    })
    .unwrap();
    let origin = Vec3::new(0.04, 0.07, 0.);
    for p in &mut bore.positions {
        *p += origin;
    }
    let raw = voxel_boolean(&shell, &bore, BooleanOp::Difference, &grid).unwrap();
    let mesh = finish_bore(&raw, grid.voxel_size, origin, 0.124, center, radii, 0.075).unwrap();
    closed(&mesh);
    // New supports are local to the curved lip; untouched triangles keep
    // their old vertex IDs and orientation, including all perimeter facets.
    assert!(mesh.faces.len() > raw.faces.len() && mesh.faces.len() < raw.faces.len() * 105 / 100);
    let tris = mesh.triangles().collect::<std::collections::HashSet<_>>();
    for tri in raw.triangles() {
        if tri.iter().any(|&v| {
            let p = raw.positions[v as usize];
            p.x.abs() > 0.32 || p.z.abs() > 0.235
        }) {
            assert!(tris.contains(&tri));
        }
    }
    for p in &mesh.positions[raw.positions.len()..] {
        assert!(p.x > origin.x && p.z > 0. && p.y > 0.15);
    }
    let mut peak = [0f32; 2];
    for tri in mesh.triangles() {
        for i in 0..3 {
            let p =
                (mesh.positions[tri[i] as usize] + mesh.positions[tri[(i + 1) % 3] as usize]) * 0.5;
            for (j, focus) in [
                Vec3::new(0.076, 0.200, 0.122),
                Vec3::new(0.1146, 0.200, 0.1053),
            ]
            .into_iter()
            .enumerate()
            {
                if p.distance(focus) > 0.011 {
                    continue;
                }
                let q = (p - center) / radii;
                let shell = (q.length() - 1.) * q.length() / (q / radii).length();
                let wall = 0.124 - (p.x - origin.x).hypot(p.z);
                let k = 1.65 * grid.voxel_size;
                let h = (0.5 + 0.5 * (shell - wall) / k).clamp(0., 1.);
                let gap = -(wall + (shell - wall) * h + k * h * (1. - h));
                peak[j] = peak[j].max(gap);
            }
        }
    }
    assert!(peak.iter().all(|&d| d > 0. && d < 0.00025));
    println!("Peak midpoint field errors: {peak:?} m");
    assert!((signed_volume(&mesh) / signed_volume(&raw) - 1.).abs() < 0.004);
    let mut guard = 0;
    for (i, &p) in raw.positions.iter().enumerate() {
        if p.x.abs() > 0.32 || p.z.abs() > 0.235 {
            guard += 1;
            assert_eq!(p, mesh.positions[i]);
            assert_eq!(raw.normals[i], mesh.normals[i]);
        }
        assert!(mesh.positions[i].distance(p) <= grid.voxel_size + 1e-7);
    }
    assert!(guard > 30_000);
    let mut minimum = 1f32;
    for face in mesh.triangles() {
        let [a, b, c] = face.map(|id| mesh.positions[id as usize]);
        let n = (b - a).cross(c - a).normalize();
        for id in face {
            minimum = minimum.min(n.dot(mesh.normals[id as usize]));
        }
    }
    assert!(minimum > 0.18);
    println!(
        "{} tris, {guard} untouched plate vertices, min dot {minimum}, volume {:.12} -> {:.12}",
        mesh.triangle_count(),
        signed_volume(&raw),
        signed_volume(&mesh)
    );
    if let Some(dir) = std::env::var_os("FORGE_BORE_AUDIT_DIR") {
        let path = std::path::Path::new(&dir).join("bore_mesh.json");
        std::fs::write(path, serde_json::to_vec(&mesh).unwrap()).unwrap();
    }
}
