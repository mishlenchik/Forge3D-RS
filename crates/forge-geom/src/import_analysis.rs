//! Geometry stage of import: no format decoder, guessing units or mutating the source.
//! glTF is already metres, Y up. Bake node scale, shear and reflection into
//! vertices, keeping center pivots as relative translations in the same graph.
use crate::{check, edges, global_thickness, topology, vertex, SculptBvh};
use forge_core::*;
use std::collections::{BTreeMap, HashMap};

pub fn normalize_imported_scene(scene: &Scene) -> Result<Scene> {
    check(
        !scene.parts.is_empty() && scene.parts.len() <= 4096,
        "empty scene or part budget exceeded",
    )?;
    let mut normalized = scene.clone();
    let mut pivots = HashMap::new();
    for part in &mut normalized.parts {
        let world = scene.world_matrix(&part.id)?;
        check(
            world.is_finite() && world.inverse().is_finite(),
            "singular imported transform",
        )?;
        let m = &mut part.mesh;
        let pivot = if m.positions.is_empty() && m.faces.is_empty() {
            world.w_axis.truncate()
        } else {
            topology::check_mesh(m)?;
            for p in &mut m.positions {
                *p = world.transform_point3(*p);
            }
            let matrix = world.inverse().transpose();
            for n in &mut m.normals {
                *n = matrix.transform_vector3(*n).normalize_or_zero();
            }
            if world.determinant() < 0. {
                for f in &mut m.faces {
                    f.reverse()
                }
            }
            let center = m
                .bounds()
                .ok_or_else(|| ForgeError("invalid imported bounds".into()))?
                .center();
            for p in &mut m.positions {
                *p -= center;
            }
            topology::check_mesh(m)?;
            center
        };
        check(
            pivots.insert(part.id.clone(), pivot).is_none(),
            "duplicate part id",
        )?;
    }
    for part in &mut normalized.parts {
        let parent = part.parent.as_ref().map_or(Vec3::ZERO, |id| pivots[id]);
        part.transform = Transform {
            translation: pivots[&part.id] - parent,
            ..Default::default()
        };
    }
    Ok(normalized)
}

/// Exact-position seam weld; face connectivity is by shared *edges*, not by
/// incidental point contact. This is independent of the renderer's UV splits.
pub(crate) fn shells(m: &Mesh) -> Result<Vec<Mesh>> {
    topology::check_mesh(m)?;
    let mut points = HashMap::new();
    let mut vertices = Vec::new();
    let weld: Vec<_> = m
        .positions
        .iter()
        .map(|&p| {
            let k = p.to_array().map(|v| if v == 0. { 0 } else { v.to_bits() });
            *points.entry(k).or_insert_with(|| {
                vertices.push(p);
                (vertices.len() - 1) as u32
            })
        })
        .collect();
    fn find(ids: &mut [usize], mut i: usize) -> usize {
        while ids[i] != i {
            ids[i] = ids[ids[i]];
            i = ids[i]
        }
        i
    }
    let mut components: Vec<_> = (0..m.faces.len()).collect();
    let mut owners = HashMap::new();
    for (i, f) in m.faces.iter().enumerate() {
        for (u, v) in edges(f) {
            let (a, b) = (weld[u as usize], weld[v as usize]);
            if let Some(j) = owners.insert((a.min(b), a.max(b)), i) {
                let left = find(&mut components, i);
                let right = find(&mut components, j);
                components[left.max(right)] = left.min(right);
            }
        }
    }
    let mut out = BTreeMap::<usize, (Mesh, HashMap<u32, u32>)>::new();
    for (i, f) in m.faces.iter().enumerate() {
        let (shell, map) = out.entry(find(&mut components, i)).or_default();
        let ids = f
            .iter()
            .map(|&v| {
                let j = weld[v as usize];
                *map.entry(j)
                    .or_insert_with(|| vertex(shell, vertices[j as usize]))
            })
            .collect();
        shell.faces.push(ids);
    }
    Ok(out.into_values().map(|(m, _)| m).collect())
}

// Fraction of the union on a deterministic 512² center-sampled UV lattice.
// Scanline intervals have a half-open convention so chart borders never sum twice.
const N: usize = 512;
fn raster_uv(m: &Mesh, union: &mut [u64]) -> Option<f32> {
    if m.uvs.is_empty() || m.faces.is_empty() {
        return None;
    }
    let index = |x: f32| (x - 0.5).ceil().clamp(0., N as f32) as usize;
    let mut bits = vec![0u64; N * N / 64];
    for f in m.triangles() {
        let [a, b, c] = f.map(|i| m.uvs[i as usize] * N as f32);
        for y in index(a.y.min(b.y).min(c.y))..index(a.y.max(b.y).max(c.y)) {
            let h = y as f32 + 0.5;
            let (mut lo, mut hi) = (N, 0);
            for (p, q) in [(a, b), (b, c), (c, a)] {
                if (p.y > h) != (q.y > h) {
                    let x = index(p.x + (q.x - p.x) * ((h - p.y) / (q.y - p.y)));
                    lo = lo.min(x);
                    hi = hi.max(x);
                }
            }
            if lo >= hi {
                continue;
            }
            for w in lo / 64..=(hi - 1) / 64 {
                let begin = lo.saturating_sub(w * 64);
                let end = (hi - w * 64).min(64);
                bits[y * N / 64 + w] |= (u64::MAX << begin) & (u64::MAX >> (64 - end));
            }
        }
    }
    for (total, &mask) in union.iter_mut().zip(&bits) {
        *total |= mask;
    }
    Some(fraction(&bits))
}
fn fraction(bits: &[u64]) -> f32 {
    bits.iter().map(|x| x.count_ones()).sum::<u32>() as f32 / (N * N) as f32
}

fn tags(part: &Part, bounds: Aabb) -> Vec<SemanticTag> {
    let mut out = vec![];
    let mut add = |label: &str, confidence: f32, reason: &str| {
        out.push(SemanticTag {
            part_id: part.id.clone(),
            label: label.to_owned(),
            confidence,
            reason: reason.to_owned(),
        })
    };
    let text = format!("{} {}", part.label, part.id).to_lowercase();
    for (label, words) in [
        (
            "joint_candidate",
            &["hinge", "pivot", "joint", "socket", "elbow", "knee", "jaw"][..],
        ),
        ("optical_element_candidate", &["eye", "lens", "visor"]),
        ("limb_candidate", &["wing", "arm", "leg", "fin"]),
        ("body_candidate", &["body", "torso", "head", "skull"]),
    ] {
        if let Some(word) = words
            .iter()
            .find(|&&s| text.split(|c: char| !c.is_alphabetic()).any(|x| x == s))
        {
            add(
                label,
                0.78,
                &format!("source node token '{word}', not an authored constraint"),
            );
        }
    }
    let mut span = bounds.size().to_array();
    span.sort_by(f32::total_cmp);
    if span[2] > 2.0 * span[1] {
        add(
            "elongated_part_candidate",
            0.6,
            "largest extent is over twice the middle extent",
        );
    } else if span[0] > 0.82 * span[2] {
        add(
            "compact_part_candidate",
            0.47,
            "three comparable extents do not prove a ball joint",
        );
    } else if span[0] < 0.15 * span[1] {
        add(
            "panel_candidate",
            0.53,
            "thin relative to both transverse extents",
        );
    } else {
        add(
            "body_candidate",
            0.33,
            "broad shell without a reliable lexical label",
        );
    }
    out
}

/// Analyze a decoded mesh graph. Clearances are unsigned surface distances;
/// threshold for the sampled wall audit is 2 mm. No skeleton is inferred
/// from suggestive asset names. Supplied rig must refer to this scene.
pub fn analyze_imported_mesh(
    scene: &Scene,
    rig: Option<&RigDocument>,
) -> Result<ImportedAssetReport> {
    let normalized = normalize_imported_scene(scene)?;
    let mut report = ImportedAssetReport::default();
    let facts = &mut report.facts;
    let mut domain = vec![0u64; N * N / 64];
    let mut audit = Scene::default();
    let mut parts: Vec<(String, Vec<SculptBvh>)> = vec![];
    let mut shell_total = 0usize;
    for part in &scene.parts {
        let m = &part.mesh;
        let world = scene.world_matrix(&part.id)?;
        let bounds = Aabb::from_points(m.positions.iter().map(|p| world.transform_point3(*p)));
        let mut f = ImportedPartFacts {
            id: part.id.clone(),
            parent: part.parent.clone(),
            aabb_m: bounds,
            vertex_count: m.positions.len(),
            uv_coverage: raster_uv(m, &mut domain),
            ..Default::default()
        };
        if let Some(b) = bounds {
            facts.aabb_m = Some(facts.aabb_m.map_or(b, |a| a.union(b)));
            report.semantic_tags.extend(tags(part, b));
            // Keep source counts, node extents and UV facts unchanged; the
            // body used for thickness rays needs coherent face winding.
            let repaired = crate::repair_imported_mesh(m).ok();
            if let Some((_, r)) = &repaired {
                if r.flipped_faces > 0 || r.opposed_normals > 0 {
                    report.semantic_tags.push(SemanticTag{
                 part_id:part.id.clone(),label:"orientation_anomaly".into(),
                 confidence:0.95,
                 reason:format!("Independent shells: {} faces need reorientation, {} normals oppose rebuilt normals; nested cavities may be intentional",r.flipped_faces,r.opposed_normals)
                });
                }
            }
            let mut components = shells(
                repaired
                    .as_ref()
                    .filter(|(_, r)| r.flipped_faces > 0)
                    .map_or(m, |(fixed, _)| fixed),
            )?;
            f.connected_shells = components.len();
            shell_total += components.len();
            check(
                shell_total <= 512,
                "clearance audit budget exceeded (512 shells)",
            )?;
            let mut bvh = vec![];
            for (i, s) in components.iter_mut().enumerate() {
                for p in &mut s.positions {
                    *p = world.transform_point3(*p);
                }
                if world.determinant() < 0. {
                    for face in &mut s.faces {
                        face.reverse();
                    }
                }
                let id = if f.connected_shells > 1 {
                    format!("{}#shell{}", part.id, i)
                } else {
                    part.id.clone()
                };
                // The same local-neck detector used by automatic retopology.
                // These candidates are NOT imported joints or skin bindings.
                for center in crate::detect_joint_centers(s)? {
                    let [x, y, z] = center.to_array();
                    report.semantic_tags.push(SemanticTag {
                        part_id: part.id.clone(), label: "joint_candidate".into(),
                        confidence: 0.51,
                        reason: format!("{id}: axial perimeter minimum near ({x:.6}, {y:.6}, {z:.6}) m in world coordinates; not an authored joint"),
                    });
                }
                bvh.push(SculptBvh::new(s)?);
                audit.parts.push(Part {
                    id,
                    mesh: std::mem::take(s),
                    ..Default::default()
                });
            }
            parts.push((part.id.clone(), bvh));
        }
        for face in &m.faces {
            match face.len() {
                3 => f.triangle_count += 1,
                4 => f.quad_count += 1,
                _ => f.other_polygon_count += 1,
            }
        }
        facts.vertex_count += f.vertex_count;
        facts.triangle_count += f.triangle_count;
        facts.quad_count += f.quad_count;
        facts.other_polygon_count += f.other_polygon_count;
        facts.connected_shells += f.connected_shells;
        facts.parts.push(f);
    }
    if facts.parts.iter().any(|f| f.uv_coverage.is_some()) {
        facts.uv_coverage = Some(fraction(&domain));
    }
    if !audit.parts.is_empty() {
        facts.wall_thickness = Some(global_thickness(&audit, 4096, 0.002)?);
    }
    for (i, (a, sa)) in parts.iter().enumerate() {
        for (j, x) in sa.iter().enumerate() {
            for (k, y) in sa.iter().enumerate().skip(j + 1) {
                facts.clearances.push(ImportedClearance {
                    part_a: format!("{a}#shell{j}"),
                    part_b: format!("{a}#shell{k}"),
                    distance_m: x.surface_clearance(y),
                });
            }
        }
        for (b, sb) in &parts[i + 1..] {
            let mut dist = f32::INFINITY;
            for x in sa {
                for y in sb {
                    dist = dist.min(x.surface_clearance(y));
                }
            }
            facts.clearances.push(ImportedClearance {
                part_a: a.clone(),
                part_b: b.clone(),
                distance_m: dist,
            });
        }
    }
    if let Some(doc) = rig {
        doc.skeleton.world_bind_matrices()?;
        check(
            doc.scene.parts.len() == normalized.parts.len()
                && doc
                    .scene
                    .parts
                    .iter()
                    .zip(&scene.parts)
                    .all(|(a, b)| a.id == b.id && a.mesh.positions.len() == b.mesh.positions.len()),
            "rig belongs to a different asset",
        )?;
        if !doc.skeleton.bones.is_empty() {
            facts.skeleton = Some(doc.skeleton.clone());
        }
        for clip in &doc.clips {
            check(
                clip.frames
                    .iter()
                    .all(|x| x.time_seconds.is_finite() && x.time_seconds >= 0.),
                "invalid clip times",
            )?;
            facts.clips.push(ImportedClipFacts {
                name: clip.name.clone(),
                duration_s: clip
                    .frames
                    .iter()
                    .map(|k| k.time_seconds)
                    .fold(0f32, f32::max),
                key_count: clip.frames.len(),
            });
        }
    }
    Ok(report)
}
