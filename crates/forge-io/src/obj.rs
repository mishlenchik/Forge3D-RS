use crate::{asset_directory, companion, error, file_label};
use forge_core::{Material, Mesh, Part, Result, Scene, Vec2, Vec3};
use std::{
    collections::HashMap,
    fs::File,
    io::{BufWriter, Write},
    path::Path,
};

type FacePoint = (usize, Option<usize>, Option<usize>);
#[derive(Default)]
struct Group {
    name: String,
    mat: String,
    faces: Vec<Vec<FacePoint>>,
}

fn number(s: Option<&str>) -> Result<f32> {
    s.and_then(|s| s.parse::<f32>().ok())
        .filter(|x| x.is_finite())
        .ok_or_else(|| error("invalid OBJ numeric field"))
}
fn index(s: &str, count: usize) -> Result<usize> {
    let n = s.parse::<i64>().map_err(|_| error("invalid OBJ index"))?;
    let i = if n < 0 { count as i64 + n } else { n - 1 };
    if i < 0 || i as usize >= count {
        return Err(error("OBJ index outside defined vertex attributes"));
    }
    Ok(i as usize)
}
fn vertex(s: &str, counts: (usize, usize, usize)) -> Result<FacePoint> {
    let mut fields = s.split('/');
    let p = index(fields.next().unwrap_or_default(), counts.0)?;
    let t = fields
        .next()
        .filter(|s| !s.is_empty())
        .map(|s| index(s, counts.1))
        .transpose()?;
    let n = fields
        .next()
        .filter(|s| !s.is_empty())
        .map(|s| index(s, counts.2))
        .transpose()?;
    if fields.next().is_some() {
        return Err(error("invalid OBJ face vertex"));
    }
    Ok((p, t, n))
}
fn mtl(bytes: &[u8]) -> Result<HashMap<String, Material>> {
    let content =
        std::str::from_utf8(bytes).map_err(|_| error("OBJ material file is not UTF-8"))?;
    let mut materials = HashMap::new();
    let mut current = Material::default();
    let mut active = false;
    for raw in content.lines() {
        let line = raw.split('#').next().unwrap_or_default().trim();
        let mut words = line.split_whitespace();
        match words.next() {
            Some("newmtl") => {
                if active {
                    materials.insert(current.name.clone(), current);
                }
                current = Material {
                    name: words.collect::<Vec<_>>().join(" "),
                    ..Material::default()
                };
                active = true;
            }
            Some("Kd") if active => {
                for channel in &mut current.base_color[..3] {
                    *channel = number(words.next())?.clamp(0.0, 1.0);
                }
            }
            Some("Ke") if active => {
                for channel in &mut current.emissive {
                    *channel = number(words.next())?.max(0.0);
                }
            }
            Some("d") if active => {
                current.base_color[3] = number(words.next())?.clamp(0.0, 1.0);
            }
            Some("Tr") if active => {
                current.base_color[3] = 1.0 - number(words.next())?.clamp(0.0, 1.0);
            }
            Some("Pm") if active => {
                current.metallic = number(words.next())?.clamp(0.0, 1.0);
            }
            Some("Pr") if active => {
                current.roughness = number(words.next())?.clamp(0.0, 1.0);
            }
            Some("Ns") if active => {
                current.roughness = (2.0 / (number(words.next())?.max(0.0) + 2.0)).sqrt();
            }
            _ => {}
        }
    }
    if active {
        materials.insert(current.name.clone(), current);
    }
    Ok(materials)
}
fn triangulate_concave(face: Vec<u32>, vertices: &[Vec3]) -> Result<Vec<Vec<u32>>> {
    if face.len() < 4 {
        return Ok(vec![face]);
    }
    let get = |i: u32| vertices[i as usize];
    let origin = get(face[0]);
    let normal = face
        .iter()
        .zip(face.iter().cycle().skip(1))
        .map(|(&a, &b)| (get(a) - origin).cross(get(b) - origin))
        .sum::<Vec3>()
        .abs();
    let project = |p: Vec3| {
        if normal.x >= normal.y && normal.x >= normal.z {
            Vec2::new(p.y, p.z)
        } else if normal.y >= normal.z {
            Vec2::new(p.z, p.x)
        } else {
            Vec2::new(p.x, p.y)
        }
    };
    let points: Vec<_> = face.iter().map(|&i| project(get(i) - origin)).collect();
    let magnitude = points
        .iter()
        .map(|p| p.length_squared())
        .fold(0.0, f32::max);
    let epsilon = (magnitude * 1e-7).max(1e-18);
    let area = points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .map(|(a, b)| a.perp_dot(*b))
        .sum::<f32>();
    if area.abs() <= epsilon {
        return Err(error("OBJ face has zero projected area"));
    }
    let orientation = area.signum();
    let side = |a: Vec2, b: Vec2, c: Vec2| (b - a).perp_dot(c - a) * orientation;
    let n = points.len();
    if (0..n).all(|i| side(points[(i + n - 1) % n], points[i], points[(i + 1) % n]) >= -epsilon) {
        return Ok(vec![face]);
    }
    let mut polygon: Vec<_> = (0..n).collect();
    let mut triangles = Vec::new();
    while polygon.len() > 3 {
        let count = polygon.len();
        let ear=(0..count).find(|&i|{
            let a=polygon[(i+count-1)%count]; let b=polygon[i]; let c=polygon[(i+1)%count];
            let (pa,pb,pc)=(points[a],points[b],points[c]);
            side(pa,pb,pc)>epsilon && !polygon.iter().any(|&m|{
                if m==a||m==b||m==c { return false; }
                let p=points[m];
                side(pa,pb,p)>=-epsilon&&side(pb,pc,p)>=-epsilon&&side(pc,pa,p)>=-epsilon
            })
        }).ok_or_else(||error("OBJ concave face could not be triangulated; check for self-intersections or duplicate corners"))?;
        triangles.push(vec![
            face[polygon[(ear + count - 1) % count]],
            face[polygon[ear]],
            face[polygon[(ear + 1) % count]],
        ]);
        polygon.remove(ear);
    }
    triangles.push(polygon.into_iter().map(|i| face[i]).collect());
    Ok(triangles)
}
fn build_group(
    g: Group,
    i: usize,
    positions: &[Vec3],
    uvs: &[Vec2],
    normals: &[Vec3],
    mats: &HashMap<String, Material>,
) -> Result<Part> {
    let have_t = g.faces.iter().flatten().all(|v| v.1.is_some());
    let have_n = g.faces.iter().flatten().all(|v| v.2.is_some());
    let mut map = HashMap::new();
    let mut out = Mesh::default();
    for f in g.faces {
        let mut face = Vec::with_capacity(f.len());
        for k in f {
            let key = (
                k.0,
                if have_t { k.1 } else { None },
                if have_n { k.2 } else { None },
            );
            let idx = *map.entry(key).or_insert_with(|| {
                let idx = out.positions.len() as u32;
                out.positions.push(positions[k.0]);
                if let Some(t) = key.1 {
                    out.uvs.push(uvs[t]);
                }
                if let Some(n) = key.2 {
                    out.normals.push(normals[n]);
                }
                idx
            });
            face.push(idx);
        }
        out.faces.extend(triangulate_concave(face, &out.positions)?);
    }
    Ok(Part {
        id: format!("obj-{i}"),
        label: g.name,
        mesh: out,
        material: mats.get(&g.mat).cloned().unwrap_or_default(),
        ..Part::default()
    })
}
pub fn load(path: &Path, bytes: &[u8]) -> Result<Scene> {
    let content = std::str::from_utf8(bytes).map_err(|_| error("OBJ text is not UTF-8"))?;
    let label = file_label(path);
    let (mut points, mut uvs, mut normals) = (Vec::new(), Vec::new(), Vec::new());
    let mut groups = Vec::new();
    let mut g = Group {
        name: label.clone(),
        ..Group::default()
    };
    let mut materials = HashMap::new();
    let mut logical = String::new();
    for (line_number, raw) in content.lines().enumerate() {
        let line = raw.trim_end();
        if let Some(prefix) = line.strip_suffix('\\') {
            logical.push_str(prefix);
            logical.push(' ');
            continue;
        }
        logical.push_str(line);
        let line = logical.split('#').next().unwrap_or_default().trim();
        let mut words = line.split_whitespace();
        let op = words.next();
        match op {
            Some("v") => {
                let p = Vec3::new(
                    number(words.next())?,
                    number(words.next())?,
                    number(words.next())?,
                );
                // Homogeneous w is accepted only on the standard four-field form.
                let tail: Vec<_> = words.collect();
                let w = if tail.len() == 1 {
                    number(tail.first().copied())?
                } else {
                    1.0
                };
                if w.abs() < 1e-12 {
                    return Err(error("OBJ homogeneous coordinate is zero"));
                }
                points.push(p / w);
            }
            Some("vt") => {
                let u = number(words.next())?;
                let v = words
                    .next()
                    .map(|word| number(Some(word)))
                    .transpose()?
                    .unwrap_or(0.0);
                uvs.push(Vec2::new(u, v));
            }
            Some("vn") => normals.push(
                Vec3::new(
                    number(words.next())?,
                    number(words.next())?,
                    number(words.next())?,
                )
                .normalize_or_zero(),
            ),
            Some("f") => {
                let face = words
                    .map(|s| vertex(s, (points.len(), uvs.len(), normals.len())))
                    .collect::<Result<Vec<_>>>()?;
                if face.len() < 3 {
                    return Err(error(format!(
                        "OBJ face has fewer than three points at line {}",
                        line_number + 1
                    )));
                }
                g.faces.push(face);
            }
            Some("o" | "g" | "usemtl") => {
                let name = words.collect::<Vec<_>>().join(" ");
                if !g.faces.is_empty() {
                    let next = Group {
                        name: g.name.clone(),
                        mat: g.mat.clone(),
                        faces: Vec::new(),
                    };
                    groups.push(std::mem::replace(&mut g, next));
                }
                if op == Some("usemtl") {
                    g.mat = name;
                } else if !name.is_empty() {
                    g.name = name;
                }
            }
            Some("mtllib") => {
                let names: Vec<_> = words.collect();
                let combined = names.join(" ");
                if !combined.is_empty() {
                    // Prefer a single filename with spaces when it resolves; otherwise treat the fields
                    // as multiple library files. Missing companions are surfaced rather than ignored.
                    match companion(path, &combined) {
                        Ok(bytes) => materials.extend(mtl(&bytes)?),
                        Err(_) if names.len() > 1 => {
                            for name in names {
                                materials.extend(mtl(&companion(path, name)?)?);
                            }
                        }
                        Err(e) => return Err(e),
                    }
                }
            }
            _ => {}
        }
        logical.clear();
    }
    if !logical.is_empty() {
        return Err(error("unterminated OBJ line continuation"));
    }
    if !g.faces.is_empty() {
        groups.push(g);
    }
    if groups.is_empty() {
        return Err(error("OBJ contains no polygon faces"));
    }
    let parts = groups
        .into_iter()
        .enumerate()
        .map(|(i, g)| build_group(g, i, &points, &uvs, &normals, &materials))
        .collect::<Result<_>>()?;
    Ok(Scene {
        name: label,
        parts,
        ..Default::default()
    })
}

fn clean(s: &str) -> String {
    let v: String = s
        .chars()
        .map(|c| if c.is_control() || c == '#' { '_' } else { c })
        .collect();
    if v.trim().is_empty() {
        "part".into()
    } else {
        v
    }
}
pub fn save(scene: &Scene, path: &Path) -> Result<()> {
    let mtl_name = format!(
        "{}.mtl",
        file_label(path).replace(['#', '?', ':', '\\'], "_")
    );
    let mut file = BufWriter::new(File::create(path)?);
    let mut mats = BufWriter::new(File::create(asset_directory(path).join(&mtl_name))?);
    writeln!(file, "# Forge3D-RS\nmtllib {}", clean(&mtl_name))?;
    let (mut off, mut off_t, mut off_n) = (1usize, 1usize, 1usize);
    for (i, p) in scene.parts.iter().enumerate() {
        if p.mesh.faces.is_empty() {
            continue;
        }
        let world = scene.world_matrix(&p.id)?;
        let determinant = world.determinant();
        if !p.mesh.normals.is_empty() && determinant.abs() < 1e-12 {
            return Err(error("cannot export normals under singular transform"));
        }
        let normal_matrix = world.inverse().transpose();
        writeln!(
            file,
            "o {}\nusemtl forge_{i}",
            clean(if p.label.is_empty() { &p.id } else { &p.label })
        )?;
        let m = &p.material;
        writeln!(
            mats,
            "newmtl forge_{i}\nKd {} {} {}\nd {}\nPm {}\nPr {}\nKe {} {} {}\n",
            m.base_color[0],
            m.base_color[1],
            m.base_color[2],
            m.base_color[3],
            m.metallic,
            m.roughness,
            m.emissive[0],
            m.emissive[1],
            m.emissive[2]
        )?;
        for v in &p.mesh.positions {
            let v = world.transform_point3(*v);
            writeln!(file, "v {} {} {}", v.x, v.y, v.z)?;
        }
        for v in &p.mesh.uvs {
            writeln!(file, "vt {} {}", v.x, v.y)?;
        }
        for n in &p.mesh.normals {
            let n = normal_matrix.transform_vector3(*n).normalize_or_zero();
            writeln!(file, "vn {} {} {}", n.x, n.y, n.z)?;
        }
        let have_t = !p.mesh.uvs.is_empty();
        let have_n = !p.mesh.normals.is_empty();
        for f in &p.mesh.faces {
            write!(file, "f")?;
            for j in 0..f.len() {
                let k = f[if determinant < 0.0 {
                    f.len() - 1 - j
                } else {
                    j
                }] as usize;
                match (have_t, have_n) {
                    (true, true) => write!(file, " {}/{}/{}", off + k, off_t + k, off_n + k)?,
                    (true, false) => write!(file, " {}/{}", off + k, off_t + k)?,
                    (false, true) => write!(file, " {}//{}", off + k, off_n + k)?,
                    (false, false) => write!(file, " {}", off + k)?,
                }
            }
            writeln!(file)?;
        }
        off += p.mesh.positions.len();
        off_t += p.mesh.uvs.len();
        off_n += p.mesh.normals.len();
    }
    file.flush()?;
    mats.flush()?;
    Ok(())
}
