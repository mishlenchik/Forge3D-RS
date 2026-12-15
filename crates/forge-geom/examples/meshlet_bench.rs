//! cargo run --release -p forge-geom --example meshlet_bench -- 1024
//! Source generation is not included in build or selection timings.
use forge_core::{Mesh, Vec2, Vec3};
use forge_geom::{LodView, MeshletConfig, MeshletHierarchy, MeshletSelector};
use std::{hint::black_box, time::Instant};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cells: u32 = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "1024".into())
        .parse()?;
    if !(1..=2048).contains(&cells) {
        return Err("choose a side length in 1..=2048".into());
    }
    let mut mesh = Mesh::default();
    for z in 0..=cells {
        for x in 0..=cells {
            let uv = Vec2::new(x as f32, z as f32) / cells as f32;
            let y = 5. * (uv.x * 26.).sin() * (uv.y * 16.).cos();
            mesh.positions.push(Vec3::new(x as f32, y, z as f32));
            mesh.uvs.push(uv);
            if x < cells && z < cells {
                let i = z * (cells + 1) + x;
                mesh.faces
                    .push(vec![i, i + cells + 1, i + cells + 2, i + 1]);
            }
        }
    }
    let workers = std::env::args()
        .nth(2)
        .map(|s| s.parse::<usize>())
        .transpose()?;
    let start = Instant::now();
    let tree = match workers {
        Some(count) => {
            MeshletHierarchy::build_with_workers(&mesh, MeshletConfig::default(), count)?
        }
        None => MeshletHierarchy::new(&mesh)?,
    };
    let build = start.elapsed();
    let start = Instant::now();
    let mut cpu = tree.materializer(&mesh)?;
    let bind = start.elapsed();
    let leaves = tree.leaf_count();
    let clusters = tree.meshlets().len();
    let levels = tree
        .nodes()
        .iter()
        .map(|n| n.level + 1)
        .max()
        .unwrap_or_default();
    println!(
        "input={} leaves={leaves} clusters={clusters} levels={levels} roots={} build={build:?} cpu_bind={bind:?}",
        mesh.triangle_count(),
        tree.roots().len()
    );
    for (label, height, pixels) in [
        ("exact", 0., 0.),
        ("near", 100., 2.),
        ("mid", 2000., 2.),
        ("far", 50000., 2.),
    ] {
        let view = LodView {
            eye: Vec3::new(cells as f32 * 0.5, height, cells as f32 * 0.5),
            vertical_fov_deg: 60.,
            viewport_height_px: 1080,
            max_error_px: pixels,
        };
        let cut = tree.select_lod(view)?;
        let triangles: usize = cut
            .iter()
            .map(|&i| tree.meshlets()[i].triangles.len())
            .sum();
        let start = Instant::now();
        for _ in 0..100 {
            black_box(tree.select_lod(black_box(view))?);
        }
        println!(
            "{label}: triangles={triangles} clusters={} select_mean={:?}",
            cut.len(),
            start.elapsed() / 100
        );
        if label == "far" || cells <= 256 {
            for sample in ["first", "reuse"] {
                let start = Instant::now();
                let expanded = cpu.materialize(black_box(&cut))?;
                let elapsed = start.elapsed();
                assert_eq!(expanded.triangle_count(), triangles);
                println!(
                    "{label}: CPU expand {sample} {elapsed:?}, vertices={}",
                    expanded.positions.len()
                );
            }
        }
    }
    // Measure moving-camera selection without building a replacement mesh.
    let minimum = tree.minimum_triangles();
    let budget = (mesh.triangle_count() / 8).max(minimum);
    let mut selector = MeshletSelector::default();
    let mut low = usize::MAX;
    let mut high = 0;
    let side = cells as f32;
    let mut times = Vec::new();
    for frame in 0..128 {
        let view = LodView {
            eye: Vec3::new(side * frame as f32 / 127., 20., side * 0.5),
            vertical_fov_deg: 60.,
            viewport_height_px: 1080,
            max_error_px: 0.,
        };
        let start = Instant::now();
        let cut = selector.select_lod(&tree, black_box(view), budget)?;
        times.push(start.elapsed());
        assert!(cut.within_budget);
        assert_eq!(
            cut.triangle_count,
            cut.meshlets
                .iter()
                .map(|&id| tree.meshlets()[id].triangles.len())
                .sum::<usize>()
        );
        low = low.min(cut.triangle_count);
        high = high.max(cut.triangle_count);
    }
    times.sort_unstable();
    println!(
        "moving preview: minimum={minimum} budget={budget} selected={low}..={high} median={:?} p95={:?}",
        times[64],times[121]
    );
    Ok(())
}
