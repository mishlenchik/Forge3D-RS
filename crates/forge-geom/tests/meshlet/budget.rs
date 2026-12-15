use super::{check_grid_cut, grid, view, MeshletConfig, MeshletHierarchy, Vec3};
use forge_geom::MeshletSelector;

fn count(tree: &MeshletHierarchy, cut: &[usize]) -> usize {
    cut.iter()
        .map(|&id| tree.meshlets()[id].triangles.len())
        .sum()
}

#[test]
fn unreachable_and_partial_budgets_cover_the_grid_without_cracks() {
    let n = 64;
    let mesh = grid(n);
    let tree = MeshletHierarchy::new(&mesh).unwrap();
    let mut cpu = tree.materializer(&mesh).unwrap();
    let mut selector = MeshletSelector::default();
    let close = view(Vec3::new(10., 2., 10.), 0.);
    let distant = view(Vec3::Y * 1e7, 1e5);
    let fine = tree.select_lod(close).unwrap();
    let coarse = tree.select_lod(distant).unwrap();
    let minimum = tree.minimum_triangles();
    let total = mesh.triangle_count();
    assert_eq!(count(&tree, &coarse), minimum);
    assert!(minimum > 0 && minimum < total);
    for limit in [
        0,
        minimum - 1,
        minimum,
        minimum + 1,
        (total + minimum) / 2,
        total - 1,
        total,
        usize::MAX,
    ] {
        let cut = selector.select_lod(&tree, close, limit).unwrap();
        assert_eq!(cut.minimum_triangles, minimum);
        assert_eq!(cut.triangle_count, count(&tree, cut.meshlets));
        assert_eq!(cut.target_met, limit >= total);
        assert_eq!(cut.within_budget, limit >= minimum);
        assert!((minimum..=limit.max(minimum)).contains(&cut.triangle_count));
        if limit <= minimum {
            assert_eq!(cut.meshlets, coarse);
        }
        if limit >= total {
            assert_eq!(cut.meshlets, fine);
        }
        let out = cpu.materialize(cut.meshlets).unwrap();
        assert_eq!(out.triangle_count(), cut.triangle_count);
        check_grid_cut(&out, n);
    }
    // "Requested detail" and "fits" are different questions.
    let cut = selector.select_lod(&tree, distant, 0).unwrap();
    assert_eq!(cut.meshlets, coarse);
    assert!(cut.target_met && !cut.within_budget);
}

#[test]
fn moving_the_eye_moves_detail_not_the_mesh_boundary() {
    let mesh = grid(80);
    let tree = MeshletHierarchy::new(&mesh).unwrap();
    let limit = (mesh.triangle_count() + tree.minimum_triangles()) / 2;
    let mut selector = MeshletSelector::default();
    let mut at = |x: f32| {
        let camera = view(Vec3::new(x, 5., 40.), 0.);
        let cut = selector.select_lod(&tree, camera, limit).unwrap();
        assert!(cut.within_budget && !cut.target_met);
        let x_sum = cut
            .meshlets
            .iter()
            .flat_map(|&i| tree.meshlets()[i].global_triangles())
            .flatten()
            .map(|i| mesh.positions[i as usize].x as f64)
            .sum::<f64>();
        (
            x_sum / (3 * cut.triangle_count) as f64,
            cut.meshlets.to_vec(),
        )
    };
    let left = at(0.);
    let right = at(80.);
    assert!(left.0 < 39. && right.0 > 41., "{:?}", (left.0, right.0));
    assert_ne!(left.1, right.1);
    assert_eq!(at(0.), left);
    for ids in [left.1, right.1] {
        check_grid_cut(&tree.materialize(&mesh, &ids).unwrap(), 80);
    }
}

#[test]
fn errors_tree_switches_and_a_disabled_lod_cannot_leak_old_splits() {
    let mesh = grid(48);
    let main = MeshletHierarchy::new(&mesh).unwrap();
    let fixed = MeshletHierarchy::build(
        &grid(8),
        MeshletConfig {
            max_levels: 1,
            ..Default::default()
        },
    )
    .unwrap();
    let mut selector = MeshletSelector::default();
    let close = view(Vec3::new(5., 5., 5.), 0.);
    let limit = (main.minimum_triangles() + mesh.triangle_count()) / 2;
    let original = selector
        .select_lod(&main, close, limit)
        .unwrap()
        .meshlets
        .to_vec();
    assert!(selector.select_lod(&main, view(Vec3::NAN, 0.), 0).is_err());
    let minimal = selector.select_lod(&fixed, close, 1).unwrap();
    assert_eq!(minimal.triangle_count, 128);
    assert_eq!(minimal.minimum_triangles, 128);
    assert!(minimal.target_met && !minimal.within_budget);
    assert_eq!(
        selector.select_lod(&main, close, limit).unwrap().meshlets,
        original
    );
    for pixels in [0., 0.2, 2., 4., 100.] {
        let camera = view(Vec3::new(25., 200., 25.), pixels);
        let expected = main.select_lod(camera).unwrap();
        let fit = selector
            .select_lod(&main, camera, count(&main, &expected))
            .unwrap();
        assert!(fit.target_met && fit.within_budget);
        assert_eq!(fit.meshlets, expected);
    }
}

#[test]
fn parallel_publication_keeps_the_same_budget_priorities() {
    let source = grid(96);
    let a = MeshletHierarchy::build_with_workers(&source, MeshletConfig::default(), 1).unwrap();
    let b = MeshletHierarchy::build_with_workers(&source, MeshletConfig::default(), 4).unwrap();
    let mut one = MeshletSelector::default();
    let mut many = MeshletSelector::default();
    for camera in [view(Vec3::ZERO, 0.), view(Vec3::new(60., 10., 50.), 2.)] {
        for cap in [1, a.minimum_triangles(), 9000, 18000, 30000] {
            assert_eq!(
                one.select_lod(&a, camera, cap).unwrap(),
                many.select_lod(&b, camera, cap).unwrap()
            );
        }
    }
}
