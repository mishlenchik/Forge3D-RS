//! Independent oracles: editable half-edges for vertex fans and a map of
//! actual coordinate pairs for diagnostic edge counts.
use super::{
    cube, diagnostics, is_watertight, signed_volume, validation_diagnostics, HalfEdgeMesh, Mesh,
    Part, Scene, Vec3,
};
use std::collections::BTreeMap;

fn pair(a: &Mesh, by: Vec3) -> Mesh {
    let mut out = a.clone();
    let off = a.positions.len() as u32;
    out.positions.extend(a.positions.iter().map(|v| *v + by));
    out.faces
        .extend(a.faces.iter().map(|f| f.iter().map(|v| v + off).collect()));
    out.normals.clear();
    out.uvs.clear();
    out
}

fn isolated(mesh: Mesh) -> Scene {
    Scene {
        parts: vec![Part {
            id: "model".into(),
            mesh,
            ..Default::default()
        }],
        ..Default::default()
    }
}

fn edge_count(m: &Mesh) -> usize {
    let key = |v: u32| {
        m.positions[v as usize]
            .to_array()
            .map(|x| if x == 0. { 0 } else { x.to_bits() })
    };
    let mut bins = BTreeMap::new();
    for face in &m.faces {
        for i in 0..face.len() {
            let a = key(face[i]);
            let b = key(face[(i + 1) % face.len()]);
            let count = bins.entry((a.min(b), a.max(b))).or_insert([0u32; 2]);
            count[usize::from(a < b)] += 1;
        }
    }
    bins.values().filter(|&&n| n != [1, 1]).count()
}

#[test]
fn closed_edges_cannot_hide_a_split_fan_or_cancellation() {
    let source = HalfEdgeMesh::new(&cube(1.)).unwrap().mesh;
    let mut together = pair(&source, Vec3::splat(2.));
    assert!(is_watertight(&together));
    let corner = pair(&source, Vec3::ONE);
    assert_eq!(edge_count(&corner), 0);
    assert!(!is_watertight(&corner));
    assert_eq!(
        diagnostics(&isolated(corner), 1e-6)
            .unwrap()
            .non_manifold_edges,
        0
    );
    for f in &mut together.faces[source.faces.len()..] {
        f.reverse();
    }
    assert_eq!(edge_count(&together), 0);
    assert_eq!(signed_volume(&together), 0.);
    assert!(!is_watertight(&together));
    let mut stacked = pair(&source, Vec3::ZERO);
    for f in &mut stacked.faces[source.faces.len()..] {
        f.reverse();
    }
    assert_eq!(edge_count(&stacked), 12);
    assert_eq!(
        diagnostics(&isolated(stacked.clone()), 1e-6)
            .unwrap()
            .non_manifold_edges,
        12
    );
    assert!(!is_watertight(&stacked));
}

#[test]
fn compact_census_matches_editable_topology_on_damaged_inputs() {
    let split = cube(1.);
    let welded = HalfEdgeMesh::new(&split).unwrap().mesh;
    let mut checks = 0;
    for source in [
        split,
        welded.clone(),
        pair(&welded, Vec3::ONE),
        pair(&welded, Vec3::splat(2.)),
    ] {
        for i in 0..180 {
            let mut m = source.clone();
            let f = (i * 19 + 7) % m.faces.len();
            let c = (i / 3) % m.faces[f].len();
            let v = (i * 13 + 3) % m.positions.len();
            match i % 12 {
                0 => {}
                1 => {
                    m.faces.remove(f);
                }
                2 => m.faces[f].reverse(),
                3 => m.faces.push(m.faces[f].clone()),
                4 => m.faces[f][c] = v as u32,
                5 => m.positions[v].x = f32::NAN,
                6 => {
                    m.positions.push(Vec3::splat(7.));
                    m.normals.clear();
                    m.uvs.clear();
                }
                7 => {
                    let j = (v + 1) % m.positions.len();
                    m.positions[v] = m.positions[j];
                }
                8 => m.faces[f][c] = u32::MAX,
                9 => m.faces.iter_mut().for_each(|face| face.reverse()),
                10 => m.faces[f].rotate_left(c),
                _ => m.positions[v] = Vec3::new(-0., 0., 0.),
            }
            let reference = HalfEdgeMesh::new(&m)
                .is_ok_and(|t| t.closed() && signed_volume(&t.mesh).abs() > 0.);
            assert_eq!(is_watertight(&m), reference, "case {i}");
            let scene = isolated(m);
            if let Ok(d) = diagnostics(&scene, 1e-6) {
                assert_eq!(
                    d.non_manifold_edges,
                    edge_count(&scene.parts[0].mesh),
                    "case {i}"
                );
                checks += 1;
            }
        }
    }
    assert!(checks > 400);
}

#[test]
fn isolated_parts_still_validate_meshes_world_transforms_and_parent_links() {
    let mut s = isolated(cube(1.));
    s.parts[0].transform.translation = Vec3::splat(1e20);
    assert!(diagnostics(&s, 1e-6).unwrap_err().0.contains("collapsed"));
    s.parts[0].transform.translation = Vec3::splat(f32::INFINITY);
    assert!(validation_diagnostics(&s, 1e-6).is_err());
    s.parts[0].transform = Default::default();
    s.parts[0].parent = Some("model".into());
    assert!(diagnostics(&s, 1e-6).is_err());
    s.parts[0].parent = None;
    s.parts[0].mesh.faces[0][0] = u32::MAX;
    assert!(diagnostics(&s, 1e-6).is_err());
}

#[test]
fn a_single_index_resolves_multiple_neighbors_and_nested_disconnected_shells() {
    let mut s = isolated(pair(&cube(2.), Vec3::X * 5.));
    for (i, x) in [0., 5., 2.5].into_iter().enumerate() {
        let mut p = Part {
            id: format!("small{i}"),
            mesh: cube(0.5),
            ..Default::default()
        };
        p.transform.translation = Vec3::X * x;
        p.transform.scale.z = -1.;
        s.parts.push(p);
    }
    let d = diagnostics(&s, 1e-6).unwrap();
    assert_eq!(d.intersections, 2);
    assert_eq!(d.report.floating, ["small2"]);
    s.parts.reverse();
    assert_eq!(diagnostics(&s, 1e-6).unwrap(), d);
    assert_eq!(validation_diagnostics(&s, 1e-6).unwrap().intersections, 2);
}

#[test]
fn inner_shell_winding_still_cancels_a_solid_around_an_empty_cavity() {
    let mut shell = cube(4.);
    let inside = cube(2.);
    let offset = shell.positions.len() as u32;
    shell.positions.extend(inside.positions);
    shell.faces.extend(
        inside
            .faces
            .iter()
            .map(|f| f.iter().rev().map(|i| i + offset).collect()),
    );
    shell.normals.clear();
    shell.uvs.clear();
    assert!(is_watertight(&shell));
    let mut s = isolated(shell);
    s.parts.push(Part {
        id: "probe".into(),
        mesh: cube(0.1),
        ..Default::default()
    });
    let empty = diagnostics(&s, 1e-6).unwrap();
    assert_eq!((empty.intersections, empty.floating_parts), (0, 2));
    s.parts[1].transform.translation = Vec3::X * 1.5;
    assert_eq!(diagnostics(&s, 1e-6).unwrap().intersections, 1);
}
