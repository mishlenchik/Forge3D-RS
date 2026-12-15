//! Punctual lights and perspective cameras use ordinary glTF nodes. Their
//! local viewing axis is -Z, up is +Y. Extras carry only properties with no
//! portable glTF equivalent; a local HDRI filename is never portable.
use super::*;
use forge_core::{LightKind, SceneCamera, SceneEnvironment, SceneLight};

pub(super) fn encode(
    scene: &Scene,
    nodes: &mut Vec<Value>,
    roots: &mut Vec<usize>,
    doc: &mut Value,
) -> Result<()> {
    if let Some(env) = &scene.environment {
        let mut portable = json!(env);
        if let Some(map) = portable.as_object_mut() {
            map.remove("hdri_path");
        }
        doc["scenes"][0]["extras"]["forge_environment"] = portable;
    }
    if scene.cameras.is_empty() {
        return Ok(());
    }
    let mut cameras = Vec::with_capacity(scene.cameras.len());
    for lens in &scene.cameras {
        let relative = lens.position - lens.target;
        let distance = relative.length();
        let eye = relative.normalize();
        let pole = if eye.y.abs() > 0.999 {
            Vec3::Z
        } else {
            Vec3::Y
        };
        // Derive the same pole-safe basis as the software rasterizer. Do
        // not construct a look-at matrix from two nearly equal points.
        let right = pole.cross(eye).normalize();
        let up = eye.cross(right);
        let basis = Mat4::from_cols(right.extend(0.), up.extend(0.), eye.extend(0.), Vec4::W);
        let rotation = Quat::from_mat4(&basis).normalize();
        let yfov = f64::from(lens.fov_deg).to_radians();
        if !rotation.is_finite() || !distance.is_finite() || distance <= 0. {
            return Err(error("camera pose is not representable in glTF"));
        }
        let mut extras = json!({"forge_target_distance_m":distance});
        if let Some(f) = lens.focal_distance {
            extras["forge_focal_distance_m"] = json!(f);
        }
        if let Some(a) = lens.aperture {
            extras["forge_aperture"] = json!(a);
        }
        let index = cameras.len();
        cameras.push(json!({"type":"perspective","name":lens.name,
            "perspective":{"yfov":yfov,"znear":(distance*0.001).clamp(1e-6,0.1)},"extras":extras}));
        roots.push(nodes.len());
        nodes.push(json!({"name":lens.name,"camera":index,"translation":lens.position,"rotation":rotation}));
    }
    doc["cameras"] = Value::Array(cameras);
    Ok(())
}

fn fields(raw: &gltf::json::Extras) -> Option<Value> {
    serde_json::from_str(raw.as_ref()?.get()).ok()
}
fn number(extras: &Value, key: &str) -> Option<f32> {
    extras[key]
        .as_f64()
        .map(|x| x as f32)
        .filter(|x| x.is_finite())
}
fn unique_name(
    requested: Option<&str>,
    prefix: &str,
    idx: usize,
    used: &mut HashSet<String>,
) -> String {
    let default = format!("{prefix}-{idx}");
    let name = requested
        .filter(|s| !s.trim().is_empty() && s.len() <= 256 && !s.chars().any(char::is_control))
        .unwrap_or(&default);
    if used.insert(name.to_owned()) {
        return name.to_owned();
    }
    // Instanced optics may legitimately share the same source name.
    unique_id(default, used)
}

#[derive(Default)]
pub(crate) struct Views {
    camera_names: HashSet<String>,
    light_names: HashSet<String>,
    pub cameras: Vec<SceneCamera>,
    pub lights: Vec<SceneLight>,
}

impl Views {
    pub(crate) fn environment(s: gltf::Scene<'_>) -> Result<Option<SceneEnvironment>> {
        let Some(mut data) =
            fields(s.extras()).and_then(|mut e| e.get_mut("forge_environment").map(Value::take))
        else {
            return Ok(None);
        };
        // Even malicious extras cannot grant access to a local asset.
        if let Some(map) = data.as_object_mut() {
            map.remove("hdri_path");
        }
        let env: SceneEnvironment = serde_json::from_value(data)
            .map_err(|e| error(format!("invalid glTF environment: {e}")))?;
        env.validate()?;
        Ok(Some(env))
    }

    /// A mesh or an actual hierarchy anchor remains in the geometry tree;
    /// pure optical leaf nodes must not become empty duplicate scene parts.
    pub(crate) fn read(&mut self, node: &gltf::Node<'_>, world: Mat4) -> Result<bool> {
        let mut optical = false;
        let position = world.transform_point3(Vec3::ZERO);
        let direction = world.transform_vector3(Vec3::NEG_Z).normalize_or_zero();
        if let Some(source) = node.camera() {
            if let gltf::camera::Projection::Perspective(p) = source.projection() {
                let extra = fields(source.extras()).unwrap_or(Value::Null);
                let distance = number(&extra, "forge_target_distance_m")
                    .filter(|x| *x > 0.)
                    .unwrap_or(1.);
                let camera = SceneCamera {
                    name: unique_name(
                        source.name().or(node.name()),
                        "camera",
                        node.index(),
                        &mut self.camera_names,
                    ),
                    position,
                    target: position + direction * distance,
                    fov_deg: p.yfov().to_degrees(),
                    focal_distance: number(&extra, "forge_focal_distance_m"),
                    aperture: number(&extra, "forge_aperture"),
                };
                camera.validate()?;
                self.cameras.push(camera);
                optical = true;
            }
        }
        if let Some(source) = node.light() {
            use gltf::khr_lights_punctual::Kind;
            let extra = fields(source.extras()).unwrap_or(Value::Null);
            let mut light = SceneLight {
                name: unique_name(
                    source.name().or(node.name()),
                    "light",
                    node.index(),
                    &mut self.light_names,
                ),
                position,
                direction,
                color: source.color(),
                intensity: source.intensity(),
                range: source.range().unwrap_or(0.),
                ..Default::default()
            };
            if let Some(radius) = number(&extra, "radius") {
                light.radius = radius;
            }
            if let Some(soft) = extra["softShadows"].as_bool() {
                light.soft_shadows = soft;
            }
            light.kind = match source.kind() {
                Kind::Point => LightKind::Point,
                Kind::Directional => LightKind::Directional,
                Kind::Spot {
                    inner_cone_angle,
                    outer_cone_angle,
                } => {
                    light.inner_cone_deg = inner_cone_angle.to_degrees();
                    light.outer_cone_deg = outer_cone_angle.to_degrees().min(90.);
                    LightKind::Spot
                }
            };
            light.validate()?;
            self.lights.push(light);
            optical = true;
        }
        Ok(optical)
    }
}
