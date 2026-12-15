use forge_core::{Mat4, Mesh, Vec2, Vec3};
use forge_geom::{LodView, MeshletConfig, MeshletHierarchy};
use std::collections::{BTreeMap, BTreeSet};

fn grid(n: u32) -> Mesh {
    let mut m = Mesh::default();
    for z in 0..=n {
        for x in 0..=n {
            m.positions.push(Vec3::new(x as f32, 0., z as f32));
            m.uvs.push(Vec2::new(x as f32, z as f32) / n as f32);
            m.normals.push(Vec3::Y);
            if z < n && x < n {
                let a = z * (n + 1) + x;
                m.faces.push(vec![a, a + n + 1, a + n + 2, a + 1]);
            }
        }
    }
    m
}

fn view(eye: Vec3, max_error_px: f32) -> LodView {
    LodView {
        eye,
        vertical_fov_deg: 60.,
        viewport_height_px: 720,
        max_error_px,
    }
}

fn source_ids(tree: &MeshletHierarchy, cut: &[usize]) -> BTreeSet<u32> {
    cut.iter()
        .flat_map(|&i| tree.meshlets()[i].vertices.iter().copied())
        .collect()
}

fn check_grid_cut(mesh: &Mesh, n: u32) {
    let mut edges = BTreeMap::new();
    for [a, b, c] in mesh.triangles() {
        let [p, q, r] = [a, b, c].map(|i| mesh.positions[i as usize]);
        assert!((q - p).cross(r - p).y > 0.);
        for (u, v) in [(a, b), (b, c), (c, a)] {
            *edges.entry((u.min(v), u.max(v))).or_insert(0) += 1;
        }
    }
    let mut boundary = 0;
    for ((u, v), count) in edges {
        if count == 1 {
            let [a, b] = [u, v].map(|i| mesh.positions[i as usize]);
            assert!(
                (a.x == b.x && (a.x == 0. || a.x == n as f32))
                    || (a.z == b.z && (a.z == 0. || a.z == n as f32)),
                "crack {a:?}..{b:?}"
            );
            boundary += 1;
        } else {
            assert_eq!(count, 2);
        }
    }
    assert_eq!(boundary, n * 4);
    for (i, v) in mesh.positions.iter().enumerate() {
        assert_eq!(mesh.uvs[i], Vec2::new(v.x, v.z) / n as f32);
        assert_eq!(mesh.normals[i], Vec3::Y);
    }
}

#[test]
fn bounded_clusters_cover_fans_once_and_enclose_every_vertex_and_normal() {
    let mut m = grid(23);
    for v in &mut m.positions {
        v.y = 0.2 * (v.x * 0.5).sin() * (v.z * 0.4).cos();
        *v += Vec3::new(100_000., 2_000., -10_000.);
    }
    let config = MeshletConfig {
        max_vertices: 31,
        max_triangles: 42,
        ..Default::default()
    };
    let tree = MeshletHierarchy::build(&m, config).unwrap();
    assert_eq!(tree, MeshletHierarchy::build(&m, config).unwrap());
    let mut order: Vec<_> = m.triangles().collect();
    let mut leaves: Vec<_> = tree.meshlets()[..tree.leaf_count()]
        .iter()
        .flat_map(|c| c.global_triangles())
        .collect();
    order.sort_unstable();
    leaves.sort_unstable();
    assert_eq!(order, leaves);
    for cluster in tree.meshlets() {
        assert!((3..=31).contains(&cluster.vertices.len()));
        assert!((1..=42).contains(&cluster.triangles.len()));
        for t in cluster.global_triangles() {
            let [a, b, c] = t.map(|v| m.positions[v as usize].as_dvec3());
            let normal = (b - a).cross(c - a).normalize();
            let axis = cluster.cone.axis.as_dvec3().normalize();
            assert!(axis.dot(normal) >= f64::from(cluster.cone.cutoff_cos));
            for p in [a, b, c] {
                assert!(
                    p.distance(cluster.sphere.center.as_dvec3())
                        <= f64::from(cluster.sphere.radius)
                );
            }
        }
    }
    for (i, node) in tree.nodes().iter().enumerate() {
        for &child in &node.children {
            assert!(child < i);
            let fine = &tree.nodes()[child];
            assert!(fine.error_m <= node.error_m && fine.level < node.level);
        }
    }
}

#[test]
fn near_far_and_mixed_resolution_cuts_do_not_crack() {
    let n = 48;
    let mesh = grid(n);
    let tree = MeshletHierarchy::new(&mesh).unwrap();
    let near = tree.select_lod(view(Vec3::Y, 0.)).unwrap();
    assert_eq!(near, (0..tree.leaf_count()).collect::<Vec<_>>());
    let far = tree.select_lod(view(Vec3::Y * 1e6, 1.)).unwrap();
    let reduced = tree.materialize(&mesh, &far).unwrap();
    assert!(reduced.triangle_count() < mesh.triangle_count() / 2);
    check_grid_cut(&reduced, n);
    let mixed = tree.select_lod(view(Vec3::Y, 128.)).unwrap();
    assert!(mixed.iter().any(|&i| i < tree.leaf_count()));
    assert!(mixed.iter().any(|&i| i >= tree.leaf_count()));
    let mid = tree.materialize(&mesh, &mixed).unwrap();
    assert!(
        mid.triangle_count() > reduced.triangle_count()
            && mid.triangle_count() < mesh.triangle_count()
    );
    check_grid_cut(&mid, n);
}

#[test]
fn sharp_crease_vertices_are_not_lost_in_later_levels() {
    let n = 32;
    let mut mesh = grid(n);
    for p in &mut mesh.positions {
        if p.x > 16. {
            p.y = p.x - 16.;
            p.x = 16.;
        }
    }
    let tree = MeshletHierarchy::new(&mesh).unwrap();
    let far = tree.select_lod(view(Vec3::Y * 1e6, 1.)).unwrap();
    let ids = source_ids(&tree, &far);
    assert!(ids.len() < mesh.positions.len());
    for row in 0..=n {
        assert!(ids.contains(&(row * (n + 1) + 16)));
    }
}

#[test]
fn coincident_render_seams_keep_both_uv_islands() {
    let n = 20;
    let mut mesh = grid(n);
    let second = grid(n);
    let offset = mesh.positions.len() as u32;
    mesh.positions
        .extend(second.positions.iter().map(|p| *p + n as f32 * Vec3::X));
    mesh.uvs.extend(second.uvs);
    mesh.normals.extend(second.normals);
    mesh.faces.extend(
        second
            .faces
            .into_iter()
            .map(|f| f.into_iter().map(|v| v + offset).collect::<Vec<_>>()),
    );
    let tree = MeshletHierarchy::new(&mesh).unwrap();
    let far = tree.select_lod(view(Vec3::Y * 1e6, 1.)).unwrap();
    let ids = source_ids(&tree, &far);
    assert!(ids.len() < mesh.positions.len());
    for row in 0..=n {
        let left = row * (n + 1) + n;
        let right = row * (n + 1) + offset;
        assert!(ids.contains(&left) && ids.contains(&right));
        assert_ne!(mesh.uvs[left as usize], mesh.uvs[right as usize]);
        assert_eq!(
            mesh.positions[left as usize],
            mesh.positions[right as usize]
        );
    }
}

#[test]
fn frustum_and_cone_culling_are_optional_and_conservative() {
    let tree = MeshletHierarchy::new(&grid(8)).unwrap();
    let center = Vec3::new(4., 0., 4.);
    let camera = |eye: Vec3, aim: Vec3| {
        Mat4::perspective_rh(60f32.to_radians(), 1., 0.1, 100.)
            * Mat4::look_at_rh(eye, aim, Vec3::Z)
    };
    let above = center + Vec3::Y * 32.;
    let below = center - Vec3::Y * 32.;
    let visible = tree
        .select_visible(view(above, 0.), camera(above, center), true)
        .unwrap();
    assert_eq!(visible.len(), tree.leaf_count());
    assert!(tree
        .select_visible(view(above, 0.), camera(above, above + Vec3::Y), false)
        .unwrap()
        .is_empty());
    assert!(tree
        .select_visible(view(below, 0.), camera(below, center), true)
        .unwrap()
        .is_empty());
    assert_eq!(
        tree.select_visible(view(below, 0.), camera(below, center), false)
            .unwrap(),
        visible
    );
    assert!(tree
        .select_visible(view(above, 1.), Mat4::ZERO, false)
        .is_err());
}

#[test]
fn limits_and_invalid_source_are_rejected_without_mutation() {
    let mesh = grid(4);
    let tiny = MeshletConfig {
        max_vertices: 3,
        max_triangles: 1,
        max_levels: 1,
        ..Default::default()
    };
    let tree = MeshletHierarchy::build(&mesh, tiny).unwrap();
    assert_eq!(tree.leaf_count(), mesh.triangle_count());
    assert_eq!(tree.meshlets().len(), tree.leaf_count());
    for c in [
        MeshletConfig {
            max_vertices: 257,
            ..tiny
        },
        MeshletConfig {
            max_triangles: 0,
            ..tiny
        },
        MeshletConfig {
            max_levels: 0,
            ..tiny
        },
        MeshletConfig {
            crease_angle_deg: f32::NAN,
            ..tiny
        },
    ] {
        assert!(MeshletHierarchy::build(&mesh, c).is_err());
    }
    for bad in [
        view(Vec3::NAN, 1.),
        view(Vec3::ZERO, -1.),
        LodView {
            vertical_fov_deg: 180.,
            ..view(Vec3::ZERO, 0.)
        },
    ] {
        assert!(tree.select_lod(bad).is_err());
    }
    assert!(tree.materialize(&mesh, &[0, 0]).is_err());
    assert!(tree.materialize(&mesh, &[usize::MAX]).is_err());
    let mut bad = mesh.clone();
    bad.faces[0] = vec![1, 1, 1];
    assert!(MeshletHierarchy::new(&bad).is_err());
    bad.faces[0] = vec![1, 2, 500];
    assert!(MeshletHierarchy::new(&bad).is_err());
    bad.faces[0] = vec![];
    assert!(MeshletHierarchy::new(&bad).is_err());
    bad = mesh.clone();
    bad.uvs.pop();
    assert!(MeshletHierarchy::new(&bad).is_err());
    bad = mesh.clone();
    bad.positions[1] = Vec3::NAN;
    assert!(MeshletHierarchy::new(&bad).is_err());
    assert_eq!(mesh, grid(4));
}

#[test]
fn worker_count_does_not_change_cluster_bytes_or_visibility() {
    let mut mesh = grid(48);
    for p in &mut mesh.positions {
        p.y = (p.x * p.z * 0.02).sin() * 0.05;
    }
    let cfg = MeshletConfig {
        max_vertices: 32,
        max_triangles: 64,
        ..Default::default()
    };
    let reference = MeshletHierarchy::build_with_workers(&mesh, cfg, 1).unwrap();
    let bytes = serde_json::to_vec(&reference).unwrap();
    for workers in [2, 4, 8] {
        let result = MeshletHierarchy::build_with_workers(&mesh, cfg, workers).unwrap();
        assert!(serde_json::to_vec(&result).unwrap() == bytes);
        let camera = view(Vec3::Y * 48., 32.);
        assert_eq!(
            reference.select_lod(camera).unwrap(),
            result.select_lod(camera).unwrap()
        );
    }
    for workers in [0, 9] {
        assert!(MeshletHierarchy::build_with_workers(&mesh, cfg, workers).is_err());
    }
}

#[test]
fn cpu_extraction_rejects_stale_sources_even_when_vertex_count_is_unchanged() {
    let source = grid(16);
    let tree = MeshletHierarchy::new(&source).unwrap();
    let ids = [0];
    let valid = tree.materialize(&source, &ids).unwrap();
    assert_eq!(tree.materialize(&source.clone(), &ids).unwrap(), valid);
    for mutate in [
        (|m: &mut Mesh| m.positions[1].x += 0.01) as fn(&mut Mesh),
        |m| m.positions[2].x = f32::NAN,
        |m| m.uvs[1].y += 0.1,
        |m| m.uvs.clear(),
        |m| m.normals[2] = Vec3::X,
        |m| m.normals[3].y = f32::INFINITY,
        |m| m.faces[0].swap(1, 2),
        |m| m.faces.swap(0, 2),
        |m| m.faces[0][0] = u32::MAX,
    ] {
        let mut changed = source.clone();
        mutate(&mut changed);
        assert!(tree.materialize(&changed, &ids).is_err());
        assert!(tree.materializer(&changed).is_err());
    }
    assert_eq!(tree.materialize(&source, &ids).unwrap(), valid);
}

#[test]
fn reusable_extraction_rejects_overlapping_levels_and_recovers_after_errors() {
    let source = grid(48);
    let tree = MeshletHierarchy::new(&source).unwrap();
    let parent = tree
        .nodes()
        .iter()
        .rev()
        .find(|n| !n.children.is_empty() && !n.meshlets.is_empty())
        .unwrap();
    let mut leaf = parent.children[0];
    while let Some(&child) = tree.nodes()[leaf].children.first() {
        leaf = child;
    }
    let coarse = parent.meshlets.start;
    let fine = tree.nodes()[leaf].meshlets.start;
    let mut bound = tree.materializer(&source).unwrap();
    let reference = tree.materialize(&source, &[fine]).unwrap();
    for ids in [
        [fine, coarse],
        [coarse, fine],
        [fine, fine],
        [coarse, usize::MAX],
    ] {
        assert!(bound.materialize(&ids).is_err());
        assert_eq!(bound.materialize(&[fine]).unwrap(), reference);
        assert_eq!(bound.materialize(&[]).unwrap(), Mesh::default());
    }
    for height in [1., 20000., 30., 1000., 5.] {
        let cut = tree.select_lod(view(Vec3::Y * height, 3.)).unwrap();
        let result = bound.materialize(&cut).unwrap();
        assert_eq!(result, tree.materialize(&source, &cut).unwrap());
        check_grid_cut(&result, 48);
        let visible: Vec<_> = cut.into_iter().step_by(2).collect();
        assert_eq!(
            bound.materialize(&visible).unwrap(),
            tree.materialize(&source, &visible).unwrap()
        );
    }
}

#[path = "meshlet/budget.rs"]
mod budget;
