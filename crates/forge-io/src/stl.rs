use crate::{error, file_label, triangle_normal};
use forge_core::{Mesh, Part, Result, Scene, Vec3};
use std::{
    collections::HashMap,
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};

fn f32_at(bytes: &[u8], offset: usize) -> f32 {
    f32::from_le_bytes(
        bytes[offset..offset + 4]
            .try_into()
            .expect("fixed STL field width"),
    )
}
fn key(p: Vec3) -> [u32; 3] {
    p.to_array().map(|v| if v == 0.0 { 0 } else { v.to_bits() })
}
fn read_triangle(slice: &[u8]) -> [Vec3; 3] {
    [12, 24, 36].map(|n| Vec3::new(f32_at(slice, n), f32_at(slice, n + 4), f32_at(slice, n + 8)))
}
fn pack(triangles: impl IntoIterator<Item = [Vec3; 3]>) -> Result<Mesh> {
    let mut points = HashMap::<[u32; 3], u32>::new();
    let mut mesh = Mesh::default();
    for triangle in triangles {
        if triangle.iter().any(|p| !p.is_finite()) {
            return Err(error("nonfinite STL position"));
        }
        let ids = triangle.map(|p| {
            *points.entry(key(p)).or_insert_with(|| {
                let i = mesh.positions.len() as u32;
                mesh.positions.push(p);
                i
            })
        });
        mesh.faces.push(ids.to_vec());
    }
    if mesh.faces.is_empty() {
        return Err(error("STL contains no triangles"));
    }
    Ok(mesh)
}
fn text_mesh(bytes: &[u8]) -> Result<Mesh> {
    let t = std::str::from_utf8(bytes).map_err(|_| error("truncated binary STL"))?;
    if !t.trim_start().starts_with("solid") {
        return Err(error("invalid binary STL byte count"));
    }
    let p = t
        .lines()
        .filter_map(|l| {
            let mut w = l.split_whitespace();
            (w.next() == Some("vertex")).then_some(w)
        })
        .map(|mut w| {
            let mut p = [0.0; 3];
            for n in &mut p {
                *n = w
                    .next()
                    .and_then(|s| s.parse::<f32>().ok())
                    .ok_or_else(|| error("invalid ASCII STL vertex"))?;
            }
            Ok(Vec3::from(p))
        })
        .collect::<Result<Vec<_>>>()?;
    if !p.len().is_multiple_of(3) {
        return Err(error("incomplete ASCII STL facet"));
    }
    pack(p.as_chunks::<3>().0.iter().copied())
}
pub fn load(path: &Path, bytes: &[u8]) -> Result<Scene> {
    let label = file_label(path);
    let mesh = if bytes.len() >= 84 {
        let n = u32::from_le_bytes(
            bytes[80..84]
                .try_into()
                .map_err(|_| error("invalid STL header"))?,
        ) as usize;
        if n.checked_mul(50).and_then(|n| n.checked_add(84)) == Some(bytes.len()) {
            pack(
                bytes[84..]
                    .as_chunks::<50>()
                    .0
                    .iter()
                    .map(|p| read_triangle(p)),
            )?
        } else {
            text_mesh(bytes)?
        }
    } else {
        text_mesh(bytes)?
    };
    Ok(Scene {
        name: label.clone(),
        parts: vec![Part {
            id: "stl-0".into(),
            label,
            mesh,
            ..Part::default()
        }],
        ..Default::default()
    })
}
fn print_mesh(scene: &Scene) -> Result<Mesh> {
    let count = scene.triangle_count();
    if count == 0 {
        return Err(error("STL pre-flight: scene contains no triangles"));
    }
    if count > u32::MAX as usize || 84u64 + (count as u64) * 50 > crate::MAX_BYTES {
        return Err(error("STL pre-flight: triangle data exceeds export limit"));
    }
    let mut soup = Vec::with_capacity(count);
    for part in &scene.parts {
        let tr = scene.world_matrix(&part.id)?;
        let flip = tr.determinant() < 0.0;
        for mut ids in part.mesh.triangles() {
            if flip {
                ids.swap(1, 2);
            }
            let q = ids.map(|i| tr.transform_point3(part.mesh.positions[i as usize]));
            if q.iter().any(|p| !p.is_finite())
                || (q[1] - q[0])
                    .as_dvec3()
                    .cross((q[2] - q[0]).as_dvec3())
                    .length_squared()
                    == 0.0
            {
                return Err(error(format!(
                    "STL pre-flight: part '{}' has a collapsed or non-finite output triangle",
                    part.id
                )));
            }
            soup.push(q);
        }
    }
    let merged = pack(soup)?;
    let topo = forge_geom::HalfEdgeMesh::new(&merged).map_err(|why| {
        error(format!(
            "STL pre-flight: non-manifold, degenerate or inconsistently oriented output: {why}"
        ))
    })?;
    let boundaries = topo
        .half_edges
        .iter()
        .filter(|edge| edge.twin.is_none())
        .count();
    if boundaries != 0 {
        return Err(error(format!(
            "STL pre-flight: mesh is not watertight ({boundaries} open edges)"
        )));
    }
    let volume = forge_geom::signed_volume(&topo.mesh);
    if !volume.is_finite() || volume <= 0.0 {
        return Err(error(
            "STL pre-flight: no positive enclosed volume; check shell orientation",
        ));
    }
    Ok(merged)
}

/// Check the exact transformed triangles that would be emitted, before touching an STL file.
pub fn preflight(scene: &Scene) -> Result<()> {
    crate::validate_scene(scene)?;
    print_mesh(scene).map(|_| ())
}

pub fn save(scene: &Scene, path: &Path) -> Result<()> {
    let mesh = print_mesh(scene)?;
    let count = u32::try_from(mesh.triangle_count())
        .map_err(|_| error("STL triangle count exceeds u32"))?;
    let mut f = BufWriter::new(File::create(path)?);
    let mut header = [0u8; 80];
    let label = b"Forge3D-RS binary STL (world transforms baked)";
    header[..label.len()].copy_from_slice(label);
    f.write_all(&header)?;
    f.write_all(&count.to_le_bytes())?;
    for ids in mesh.triangles() {
        let q = ids.map(|i| mesh.positions[i as usize]);
        let n = triangle_normal(q[0], q[1], q[2]);
        for v in [n, q[0], q[1], q[2]] {
            for axis in v.to_array() {
                f.write_all(&axis.to_le_bytes())?;
            }
        }
        f.write_all(&[0, 0])?;
    }
    f.flush()?;
    Ok(())
}
