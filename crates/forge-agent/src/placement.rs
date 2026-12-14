use crate::{checked_transform, err};
use forge_core::{Aabb, Mat4, Result, Scene, Transform, Vec3};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Axis {
    X,
    #[default]
    Y,
    Z,
}
impl Axis {
    fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }
    fn vector(self) -> Vec3 {
        match self {
            Self::X => Vec3::X,
            Self::Y => Vec3::Y,
            Self::Z => Vec3::Z,
        }
    }
}
#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    Negative,
    #[default]
    Positive,
}
impl Side {
    fn sign(self) -> f32 {
        if matches!(self, Self::Positive) {
            1.0
        } else {
            -1.0
        }
    }
}
fn all_axes() -> Vec<Axis> {
    vec![Axis::X, Axis::Y, Axis::Z]
}
fn true_default() -> bool {
    true
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Placement {
    PlaceOnTopOf {
        target: String,
        #[serde(default)]
        gap: f32,
        #[serde(default = "true_default")]
        center: bool,
    },
    FlushWith {
        target: String,
        #[serde(default)]
        axis: Axis,
        #[serde(default)]
        side: Side,
        #[serde(default)]
        gap: f32,
        #[serde(default)]
        center: bool,
    },
    AlignCenter {
        target: String,
        #[serde(default = "all_axes")]
        axes: Vec<Axis>,
    },
    /// Cast to the actual target triangles along the indicated axis; do not use its AABB height.
    SnapToSurface {
        target: String,
        #[serde(default)]
        axis: Axis,
        #[serde(default)]
        side: Side,
        #[serde(default)]
        gap: f32,
        #[serde(default)]
        center: bool,
    },
    /// Reflect this part's entire transform about a world axis plane; coordinate defaults
    /// to the target's center if given, otherwise zero.
    MirrorAcross {
        #[serde(default)]
        target: Option<String>,
        #[serde(default)]
        axis: Axis,
        #[serde(default)]
        coordinate: Option<f32>,
    },
}

pub(crate) fn apply(scene: &mut Scene, id: &str, p: Placement) -> Result<()> {
    match p {
        Placement::PlaceOnTopOf {
            target,
            gap,
            center,
        } => flush(
            scene,
            id,
            &target,
            Axis::Y,
            Side::Positive,
            gap,
            center,
            false,
        ),
        Placement::FlushWith {
            target,
            axis,
            side,
            gap,
            center,
        } => flush(scene, id, &target, axis, side, gap, center, false),
        Placement::SnapToSurface {
            target,
            axis,
            side,
            gap,
            center,
        } => flush(scene, id, &target, axis, side, gap, center, true),
        Placement::AlignCenter { target, axes } => {
            target_check(scene, id, &target)?;
            if axes.is_empty() {
                return Err(err("align_center needs at least one axis"));
            }
            let own = bounds(scene, id)?;
            let dst = bounds(scene, &target)?;
            let mut delta = Vec3::ZERO;
            for axis in axes {
                let k = axis.index();
                delta[k] = dst.center()[k] - own.center()[k];
            }
            translate_world(scene, id, delta)
        }
        Placement::MirrorAcross {
            target,
            axis,
            coordinate,
        } => {
            let mut plane = 0.0;
            if let Some(target) = target {
                target_check(scene, id, &target)?;
                plane = bounds(scene, &target)?.center()[axis.index()];
            }
            plane = coordinate.unwrap_or(plane);
            if !plane.is_finite() {
                return Err(err("mirror plane must be finite"));
            }
            let mut flip = Vec3::ONE;
            flip[axis.index()] = -1.0;
            let refl =
                Mat4::from_translation(axis.vector() * (2.0 * plane)) * Mat4::from_scale(flip);
            let result = parent_inverse(scene, id)? * refl * scene.world_matrix(id)?;
            let (scale, rotation, translation) = result.to_scale_rotation_translation();
            let t = checked_transform(Transform {
                translation,
                rotation,
                rotation_deg: None,
                scale,
            })?;
            let reconstructed = t.matrix().to_cols_array();
            if result
                .to_cols_array()
                .into_iter()
                .zip(reconstructed)
                .any(|(a, b)| (a - b).abs() > 1.0e-4 * a.abs().max(1.0))
            {
                return Err(err("mirror produces a shear under this parent; use uniform parent scale or mirror the parent"));
            }
            scene
                .part_mut(id)
                .ok_or_else(|| err("unknown reflected part"))?
                .transform = t;
            Ok(())
        }
    }
}
fn target_check(scene: &Scene, id: &str, target: &str) -> Result<()> {
    scene.world_matrix(target)?;
    let mut p = Some(target);
    while let Some(t) = p {
        if t == id {
            return Err(err(
                "placement target cannot be the part itself or its child",
            ));
        }
        p = scene.part(t).and_then(|p| p.parent.as_deref());
    }
    Ok(())
}
fn bounds(scene: &Scene, id: &str) -> Result<Aabb> {
    scene
        .part_world_bounds(id)?
        .ok_or_else(|| err(format!("part {id:?} has no geometric bounds")))
}
fn parent_inverse(scene: &Scene, id: &str) -> Result<Mat4> {
    let part = scene
        .part(id)
        .ok_or_else(|| err(format!("unknown part {id:?}")))?;
    Ok(match &part.parent {
        None => Mat4::IDENTITY,
        Some(parent) => scene.world_matrix(parent)?.inverse(),
    })
}
fn translate_world(scene: &mut Scene, id: &str, delta: Vec3) -> Result<()> {
    let delta = parent_inverse(scene, id)?.transform_vector3(delta);
    let p = scene
        .part_mut(id)
        .ok_or_else(|| err(format!("unknown part {id:?}")))?;
    p.transform = checked_transform(Transform {
        translation: p.transform.translation + delta,
        ..p.transform
    })?;
    Ok(())
}
#[allow(clippy::too_many_arguments)]
fn flush(
    scene: &mut Scene,
    id: &str,
    target: &str,
    axis: Axis,
    side: Side,
    gap: f32,
    center: bool,
    snap: bool,
) -> Result<()> {
    if !gap.is_finite() || gap < 0.0 {
        return Err(err("surface gap must be nonnegative and finite"));
    }
    if !snap {
        let axis = match axis {
            Axis::X => forge_geom::Axis::X,
            Axis::Y => forge_geom::Axis::Y,
            Axis::Z => forge_geom::Axis::Z,
        };
        return forge_geom::place_flush(
            scene,
            id,
            target,
            axis,
            matches!(side, Side::Positive),
            center,
            gap,
        );
    }
    target_check(scene, id, target)?;
    let a = bounds(scene, id)?;
    let b = bounds(scene, target)?;
    let k = axis.index();
    let sign = side.sign();
    let mut delta = if center {
        b.center() - a.center()
    } else {
        Vec3::ZERO
    };
    delta[k] = 0.0;
    let surface = {
        let mut hits = Vec::with_capacity(5);
        let center = a.center() + delta;
        let tangents: Vec<_> = (0..3).filter(|&i| i != k).collect();
        let mut samples = vec![center];
        for u in [a.min[tangents[0]], a.max[tangents[0]]] {
            for v in [a.min[tangents[1]], a.max[tangents[1]]] {
                let mut point = center;
                point[tangents[0]] = u + delta[tangents[0]];
                point[tangents[1]] = v + delta[tangents[1]];
                samples.push(point);
            }
        }
        for point in samples {
            if let Some(surface) = snap_pos(scene, target, axis, side, point, b)? {
                hits.push(surface);
            }
        }
        hits.into_iter().max_by(|a,b| (sign * *a).total_cmp(&(sign * *b)))
            .ok_or_else(|| err("snap rays missed the target geometry; move into its footprint or center the placement"))?
    };
    let contact = if sign > 0.0 { a.min[k] } else { a.max[k] };
    delta[k] = surface - contact + sign * gap;
    translate_world(scene, id, delta)
}
fn snap_pos(
    scene: &Scene,
    target: &str,
    axis: Axis,
    side: Side,
    mut origin: Vec3,
    bounds: Aabb,
) -> Result<Option<f32>> {
    let p = scene.part(target).ok_or_else(|| err("unknown surface"))?;
    let mat = scene.world_matrix(target)?;
    let index = axis.index();
    let sign = side.sign();
    origin[index] = if sign > 0.0 {
        bounds.max[index] + 1.0
    } else {
        bounds.min[index] - 1.0
    };
    let ray = -sign * axis.vector();
    let mut nearest = f32::INFINITY;
    for [a, b, c] in p.mesh.triangles() {
        let get = |i: u32| {
            p.mesh
                .positions
                .get(i as usize)
                .map(|&v| mat.transform_point3(v))
        };
        if let (Some(a), Some(b), Some(c)) = (get(a), get(b), get(c)) {
            if let Some(t) = ray_triangle(origin, ray, a, b, c) {
                nearest = nearest.min(t);
            }
        }
    }
    Ok(nearest
        .is_finite()
        .then_some((origin + ray * nearest)[index]))
}
fn ray_triangle(o: Vec3, d: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<f32> {
    let e1 = b - a;
    let e2 = c - a;
    let p = d.cross(e2);
    let determinant = e1.dot(p);
    if determinant.abs() < 1e-10 {
        return None;
    }
    let k = determinant.recip();
    let s = o - a;
    let u = k * s.dot(p);
    if !(-1e-6..=1.0 + 1e-6).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = k * d.dot(q);
    let t = k * e2.dot(q);
    if v >= -1e-6 && u + v <= 1.0 + 1e-6 && t >= 0.0 {
        Some(t)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_core::{Mesh, Part, Quat};
    #[test]
    fn snaps_to_sloped_surface_not_aabb_top() {
        let mut scene = Scene {
            parts: vec![
                Part {
                    id: "slope".into(),
                    mesh: Mesh {
                        positions: vec![
                            Vec3::ZERO,
                            Vec3::new(2.0, 2.0, 0.0),
                            Vec3::new(0.0, 0.0, 2.0),
                        ],
                        faces: vec![vec![0, 1, 2]],
                        ..Mesh::default()
                    },
                    ..Part::default()
                },
                Part {
                    id: "source".into(),
                    transform: Transform {
                        translation: Vec3::new(0.5, 3.0, 0.5),
                        ..Transform::default()
                    },
                    mesh: Mesh {
                        positions: vec![Vec3::ZERO],
                        ..Mesh::default()
                    },
                    ..Part::default()
                },
            ],
            ..Scene::default()
        };
        apply(
            &mut scene,
            "source",
            Placement::SnapToSurface {
                target: "slope".into(),
                axis: Axis::Y,
                side: Side::Positive,
                gap: 0.01,
                center: false,
            },
        )
        .unwrap();
        assert!((scene.parts[1].transform.translation.y - 0.51).abs() < 1e-5);
    }
    #[test]
    fn parent_space_translation_and_reflection() {
        let parent = Part {
            id: "parent".into(),
            transform: Transform {
                rotation: Quat::from_rotation_z(0.7),
                ..Transform::default()
            },
            ..Part::default()
        };
        let child = Part {
            id: "child".into(),
            parent: Some("parent".into()),
            ..Part::default()
        };
        let mut scene = Scene {
            parts: vec![parent, child],
            ..Scene::default()
        };
        translate_world(&mut scene, "child", Vec3::new(1.0, 2.0, 3.0)).unwrap();
        let p = scene
            .world_matrix("child")
            .unwrap()
            .transform_point3(Vec3::ZERO);
        assert!(p.abs_diff_eq(Vec3::new(1.0, 2.0, 3.0), 1e-5));
        apply(
            &mut scene,
            "child",
            Placement::MirrorAcross {
                target: None,
                axis: Axis::X,
                coordinate: Some(2.0),
            },
        )
        .unwrap();
        let p = scene
            .world_matrix("child")
            .unwrap()
            .transform_point3(Vec3::ZERO);
        assert!(p.abs_diff_eq(Vec3::new(3.0, 2.0, 3.0), 1e-5));
    }
}
