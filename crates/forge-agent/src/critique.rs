//! Bounded, read-only critique of authored scenes. The optical tests use
//! projected world bounds and an incident-light estimate, not a claim about
//! rendered pixels. Structural QA still has veto power over every repair.
use super::*;
use forge_core::{LightKind, SceneCamera, SceneLight};
use serde_json::{json, Value};

const WALL_PARTS: usize = 12;
const RAYS: usize = 16;
const MAX_WALL_TRIANGLES: usize = 32_768;

#[derive(Default, Clone, Copy)]
pub(crate) struct Options<'a> {
    pub focus: Option<&'a str>,
    pub part: Option<&'a str>,
    pub camera: Option<&'a str>,
    pub aspect_ratio: Option<f32>,
    pub min_wall_m: Option<f32>,
    pub protect_surfaces: bool,
}

#[derive(Serialize)]
struct Finding {
    code: &'static str,
    reason: String,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    commands: Vec<Value>,
    #[serde(skip_serializing_if = "Option::is_none")]
    inspect_part: Option<String>,
}

#[derive(Serialize)]
pub(crate) struct Review {
    method: &'static str,
    aspect_ratio: f32,
    min_wall_m: f32,
    wall_parts_sampled: usize,
    wall_rays_per_part: usize,
    global_minimum_proven: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    gray_card_estimate: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    projected_bounds: Option<Value>,
    findings: Vec<Finding>,
}
impl Review {
    pub fn adjustments(&self) -> Vec<Value> {
        self.findings
            .iter()
            .flat_map(|f| f.commands.iter().cloned())
            .collect()
    }
    /// A single exact, preview-only tool call. No exporter paths, pending
    /// token or asset contents are exposed in an automatic recommendation.
    pub fn next(&self) -> Option<(&'static str, Value, String)> {
        let commands = self.adjustments();
        if !commands.is_empty() {
            let reason = self
                .findings
                .iter()
                .filter(|f| !f.commands.is_empty())
                .map(|f| f.reason.as_str())
                .collect::<Vec<_>>()
                .join(" ");
            return Some((
                "plan_scene_edit",
                json!({"commands":commands,"aspect_ratio":self.aspect_ratio,"min_wall_m":self.min_wall_m}),
                reason,
            ));
        }
        self.findings.iter().find_map(|f| {
            f.inspect_part.as_ref().map(|part| {
                (
                    "inspect_spatial",
                    json!({"query":{"type":"measure_clearance","part":part}}),
                    f.reason.clone(),
                )
            })
        })
    }
    fn propose(&mut self, code: &'static str, reason: String, commands: Vec<Value>) {
        self.findings.push(Finding {
            code,
            reason,
            commands,
            inspect_part: None,
        });
    }

    fn framing(&mut self, scene: &Scene, bounds: Aabb, params: Options) -> Result<()> {
        let selected = match params.camera {
            Some(name) => Some(
                scene
                    .cameras
                    .iter()
                    .find(|c| c.name == name)
                    .ok_or_else(|| err("unknown review camera"))?,
            ),
            None => scene.cameras.first(),
        };
        let explicit = matches!(params.focus, Some("framing" | "composition" | "visual"));
        if selected.is_none() && !explicit {
            return Ok(());
        }
        let mut lens = selected.cloned().unwrap_or_else(|| SceneCamera {
            name: "review".into(),
            position: Vec3::new(0.73, 0.43, 1.),
            target: Vec3::ZERO,
            ..Default::default()
        });
        let eye = (lens.position - lens.target).normalize();
        let reference = if eye.y.abs() > 0.999 {
            Vec3::Z
        } else {
            Vec3::Y
        };
        let right = reference.cross(eye).normalize();
        let up = eye.cross(right);
        let tan = (lens.fov_deg.to_radians() * 0.5).tan();
        let center = bounds.center();
        let mut lo = Vec2::splat(f32::INFINITY);
        let mut hi = -lo;
        let mut behind = false;
        let mut distance = 0.01_f32;
        for corner in bounds.corners() {
            let rel = corner - center;
            let dx = rel.dot(right).abs() / (self.aspect_ratio * tan);
            let dy = rel.dot(up).abs() / tan;
            distance = distance.max(rel.dot(eye) + (dx.max(dy) / 0.80).max(0.001));
            let view = corner - lens.position;
            let depth = -eye.dot(view);
            if depth <= 1e-5 {
                behind = true;
                continue;
            }
            let p = Vec2::new(view.dot(right) / self.aspect_ratio, view.dot(up)) / (depth * tan);
            lo = lo.min(p);
            hi = hi.max(p);
        }
        let clipped = behind || lo.min_element() < -0.98 || hi.max_element() > 0.98;
        let fill = (hi - lo).max_element() * 0.5;
        let offcenter = ((lo + hi) * 0.5).abs().max_element();
        if selected.is_some() {
            self.projected_bounds = Some(json!({"camera":lens.name,"behind_camera":behind,
                "min_ndc":lo.is_finite().then_some(lo),"max_ndc":hi.is_finite().then_some(hi),
                "clipped_or_at_edge":clipped}));
        }
        let (code, reason) = if selected.is_none() {
            (
                "missing_camera",
                "Preserve the subject framing in an explicit camera.",
            )
        } else if clipped {
            (
                "framing",
                "The projected subject bounds cross a frame edge or the camera plane.",
            )
        } else if fill < 0.20 {
            (
                "coverage",
                "The subject occupies under a fifth of both frame dimensions.",
            )
        } else if offcenter > 0.32 {
            (
                "composition",
                "The projected bounds are strongly off-center; preview a centered alternative.",
            )
        } else {
            return Ok(());
        };
        lens.target = center;
        lens.position = center + eye * distance;
        if lens.focal_distance.is_some() {
            lens.focal_distance = Some(distance);
        }
        if lens.validate().is_ok() {
            self.propose(
                code,
                reason.into(),
                vec![json!({"op":"set_camera","camera":omit_nulls(json!(lens))})],
            );
        }
        Ok(())
    }

    fn lighting(&mut self, scene: &Scene, center: Vec3, explicit: bool) {
        let mut env = scene.environment.clone().unwrap_or_default();
        // Neither load nor echo a host path. The light in an HDR panorama
        // is unknown to this geometric review; do not override it.
        if env.hdri_path.is_some() || env.hdri_preset.is_some() {
            return;
        }
        let y = |rgb: [f32; 3]| Vec3::from_array(rgb).dot(Vec3::new(0.2126, 0.7152, 0.0722));
        let sky = 0.18 * (y(env.sky_color) + y(env.sky_top.unwrap_or(env.sky_color)));
        let mut key = 0.;
        for light in &scene.lights {
            let mut energy = y(light.color) * light.intensity;
            if light.kind != LightKind::Directional {
                let to = center - light.position;
                let d2 = to.length_squared();
                if light.range > 0. {
                    let ratio = d2 / (light.range * light.range);
                    if ratio >= 1. {
                        continue;
                    }
                    energy *= (1. - ratio.powi(2)).powi(2);
                }
                if light.kind == LightKind::Spot
                    && to.normalize_or_zero().dot(light.direction.normalize())
                        < light.outer_cone_deg.to_radians().cos()
                {
                    continue;
                }
                energy /= (d2 + light.radius.powi(2)).max(1e-6);
            }
            key += energy * std::f32::consts::FRAC_1_PI;
        }
        let fallback = if scene.lights.is_empty() { 0.30 } else { 0. };
        let signal = (sky + key + fallback) * 0.18;
        let proxy = signal * env.exposure.exp2();
        if !proxy.is_finite() {
            return;
        }
        self.gray_card_estimate = Some(proxy);
        let mut commands = Vec::new();
        let missing = key < 1e-5 && (explicit || (!scene.lights.is_empty() && proxy < 0.018));
        if missing {
            let mut name = "review_key".to_string();
            let mut suffix = 1;
            while scene.lights.iter().any(|l| l.name == name) {
                suffix += 1;
                name = format!("review_key_{suffix}");
            }
            let light = SceneLight {
                name,
                kind: LightKind::Directional,
                direction: Vec3::new(0.42, -0.85, -0.48).normalize(),
                intensity: 2.3,
                color: [1., 0.94, 0.85],
                radius: 0.18,
                ..Default::default()
            };
            commands.push(json!({"op":"add_light","light":light}));
        }
        let corrected_signal = if missing { (sky + 0.69) * 0.18 } else { signal };
        let level = corrected_signal * env.exposure.exp2();
        if corrected_signal > 0. && !(0.018..=1.3).contains(&level) {
            let exposure = (0.16 / corrected_signal).log2().clamp(-32., 32.);
            if (env.exposure - exposure).abs() > 0.1 {
                env.exposure = exposure;
                commands.push(json!({"op":"set_environment","environment":omit_nulls(json!(env))}));
            }
        }
        if !commands.is_empty() {
            let reason = if missing {
                "No effective authored key reaches the subject center; preview a soft directional key."
            } else if proxy < 0.018 {
                "The incident-light estimate puts a gray card in deep shadow; preview higher exposure."
            } else {
                "A gray card at the subject center is likely to clip; preview lower exposure."
            };
            self.propose("lighting", reason.into(), commands);
        }
    }

    fn walls(&mut self, s: &Session, selected: Option<&str>, protect: bool) -> Result<()> {
        let mut candidates = s
            .scene()
            .parts
            .iter()
            .filter(|p| {
                selected.is_none_or(|id| p.id == id)
                    && !p.mesh.faces.is_empty()
                    && p.contact_role == forge_core::ContactRole::Structural
                    && !p.surface_attached
            })
            .filter(|p| p.mesh.triangle_count() <= MAX_WALL_TRIANGLES)
            .filter_map(|p| {
                p.mesh
                    .bounds()
                    .map(|b| ((b.size() * p.transform.scale.abs()).min_element(), p))
            })
            .collect::<Vec<_>>();
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.id.cmp(&b.1.id)));
        for (_, part) in candidates.into_iter().take(WALL_PARTS) {
            let mesh = spatial::part_mesh(s.scene(), &part.id)?;
            self.wall_parts_sampled += 1;
            let Some(thickness) = spatial::wall_min(&mesh, RAYS) else {
                continue;
            };
            if thickness >= self.min_wall_m {
                continue;
            }
            let reason=format!("{} has a sampled wall of {:.4} mm, below {:.4} mm. This is a sampled estimate, not a proven global minimum.",
                part.id,thickness*1000.,self.min_wall_m*1000.);
            let fix = if protect {
                None
            } else {
                box_fix(s, part, thickness, self.min_wall_m)
            };
            self.findings.push(Finding {
                code: "wall_thickness",
                reason,
                inspect_part: fix.is_none().then(|| part.id.clone()),
                commands: fix.into_iter().collect(),
            });
            // At most one independent thickness edit per review. The next
            // preview recomputes clearances before a second wall is moved.
            break;
        }
        Ok(())
    }
}

fn omit_nulls(mut value: Value) -> Value {
    if let Some(obj) = value.as_object_mut() {
        obj.retain(|_, v| !v.is_null());
    }
    value
}

/// Only a standalone axis-aligned local box can be safely thickened by TRS.
/// Anything rigged, joined, parented, sculpted or carrying live modifiers is
/// routed to a higher coverage clearance query instead.
fn box_fix(s: &Session, p: &Part, measured: f32, wanted: f32) -> Option<Value> {
    if s.active_rig.is_some()
        || p.parent.is_some()
        || !s.modifiers(&p.id).is_empty()
        || s.sculpt_state(&p.id).is_some()
        || s.authoring.joints.contains_key(&p.id)
        || s.scene()
            .parts
            .iter()
            .any(|child| child.parent.as_deref() == Some(&p.id))
        || p.mesh.faces.len() != 6
        || p.mesh.faces.iter().any(|f| f.len() != 4)
    {
        return None;
    }
    let b = p.mesh.bounds()?;
    let mut corners = [false; 8];
    for point in &p.mesh.positions {
        let mut mask = 0;
        for axis in 0..3 {
            if point[axis] == b.max[axis] {
                mask |= 1 << axis;
            } else if point[axis] != b.min[axis] {
                return None;
            }
        }
        corners[mask] = true;
    }
    if !corners.into_iter().all(|x| x) {
        return None;
    }
    let mut tr = p.transform.resolved();
    let width = b.size() * tr.scale.abs();
    let axis = (0..3).min_by(|&a, &b| width[a].total_cmp(&width[b]))?;
    if width[axis] <= 0.
        || (measured - width[axis]).abs() > width[axis] * 0.05
        || wanted > width[axis] * 12.
    {
        return None;
    }
    let old = b.transformed(tr.matrix());
    let center = tr.matrix().transform_point3(b.center());
    tr.scale[axis] *= 1.02 * wanted / width[axis];
    tr.translation += center - tr.matrix().transform_point3(b.center());
    tr.translation.y += old.min.y - b.transformed(tr.matrix()).min.y;
    let transform = checked_transform(tr).ok()?;
    Some(json!({"op":"transform_part","id":p.id,"transform":omit_nulls(json!(transform))}))
}

pub(crate) fn inspect(s: &Session, options: Options) -> Result<Review> {
    let aspect_ratio = options.aspect_ratio.unwrap_or(4. / 3.);
    let min_wall_m = options.min_wall_m.unwrap_or(0.001);
    if !(0.1..=10.).contains(&aspect_ratio) || !(1e-6..=1.).contains(&min_wall_m) {
        return Err(err(
            "aspect_ratio must be in 0.1..=10 and min_wall_m in 0.000001..=1",
        ));
    }
    let mut review = Review {
        method: "projected world bounds, incident gray-card estimate, sampled inward rays",
        aspect_ratio,
        min_wall_m,
        wall_parts_sampled: 0,
        wall_rays_per_part: RAYS,
        global_minimum_proven: false,
        gray_card_estimate: None,
        projected_bounds: None,
        findings: Vec::new(),
    };
    let scene = s.scene();
    let bounds = match options.part {
        Some(id) => scene.part_world_bounds(id)?,
        None => scene.bounds()?,
    };
    let Some(bounds) = bounds else {
        return Ok(review);
    };
    let all = matches!(options.focus, None | Some("visual"));
    if all || matches!(options.focus, Some("framing" | "composition")) {
        review.framing(scene, bounds, options)?;
    }
    if all || options.focus == Some("lighting") {
        review.lighting(scene, bounds.center(), options.focus.is_some());
    }
    if all || matches!(options.focus, Some("wall_thickness" | "geometry")) {
        review.walls(s, options.part, options.protect_surfaces)?;
    }
    Ok(review)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{studio::propose, transaction::execute};

    fn box_edit(size: [f32; 3], position: [f32; 3]) -> Value {
        json!({"op":"create_part","id":"panel","primitive":{"type":"box","size":size},"transform":{"translation":position}})
    }
    fn add(s: &mut Session, v: Value) {
        s.execute(serde_json::from_value(v).unwrap()).unwrap();
    }
    fn camera() -> Value {
        json!({"op":"set_camera","camera":{
        "name":"hero","position":[2.,0.5,5.],"target":[2.,0.5,0.],
        "fov_deg":60,"focal_distance":5.,"aperture":0.02}})
    }
    fn solid() -> Session {
        let mut s = Session::new("studio");
        add(&mut s, box_edit([1., 1., 1.], [0., 0.5, 0.]));
        s
    }

    #[test]
    fn auto_fix_previews_exact_batch_and_keeps_floor_contact_on_commit() {
        let mut s = Session::new("thin floor");
        let thin = box_edit([1., 0.0004, 1.], [0., 0.0002, 0.]);
        let preview = execute(
            json!({"commands":[thin],"auto_fix":true,"aspect_ratio":1.6}),
            &mut s,
        )
        .unwrap();
        assert_eq!(
            preview["planned_adjustments"].as_array().unwrap().len(),
            3,
            "{preview}"
        );
        assert_eq!(preview["command_count"], 4);
        assert_eq!(preview["published"], false);
        assert_eq!(preview["critique"]["global_minimum_proven"], false);
        assert!(
            preview["critique"]["findings"]
                .as_array()
                .unwrap()
                .is_empty(),
            "{preview}"
        );
        assert!(s.scene().parts.is_empty());
        let hash = &preview["planHash"];
        assert!(execute(json!({"planHash":hash,"auto_fix":false}), &mut s).is_err());
        assert_eq!(s.revision(), 0);
        execute(json!({"planHash":hash}), &mut s).unwrap();
        let bounds = s.scene().bounds().unwrap().unwrap();
        assert!(bounds.min.y.abs() < 1e-6 && bounds.size().y >= 0.001);
        assert_eq!(s.scene().lights.len(), 1);
        assert_eq!(s.scene().cameras.len(), 1);
        assert!(execute(json!({"planHash":hash}), &mut s).is_err());
    }

    #[test]
    fn preview_only_explains_a_thin_wall_and_qa_vetoes_a_colliding_fix() {
        let mut s = Session::new("clearance");
        let panel = box_edit([0.02, 1., 1.], [0., 0.5, 0.]);
        let mut other = box_edit([0.05, 1., 1.], [0.06, 0.5, 0.]);
        other["id"] = "adjacent".into();
        let batch = json!({"commands":[panel,other],"min_wall_m":0.12});
        let nonmutating = execute(batch.clone(), &mut s).unwrap();
        assert_eq!(nonmutating["command_count"], 2);
        assert_eq!(nonmutating["planned_adjustments"], json!([]));
        assert_eq!(
            nonmutating["critique"]["findings"][0]["code"],
            "wall_thickness"
        );
        let mut fix = batch;
        fix["auto_fix"] = true.into();
        let error = execute(fix, &mut s).unwrap_err().to_string();
        assert!(error.contains("preview refused"), "{error}");
        assert!(s.scene().parts.is_empty());
        assert!(execute(json!({"planHash":nonmutating["planHash"]}), &mut s).is_err());
    }

    #[test]
    fn off_center_and_behind_lens_corrections_are_exact_and_keep_the_named_optics() {
        for behind in [false, true] {
            let mut s = solid();
            let mut lens = camera();
            if behind {
                lens["camera"]["target"] = json!([2, 0.5, 6]);
            }
            add(&mut s, lens);
            let request = json!({"focus":"composition","camera":"hero","aspect_ratio":1.});
            let proposal = propose(request.clone(), &s).unwrap();
            assert_eq!(proposal, propose(request, &s).unwrap());
            assert_eq!(s.revision(), 2);
            assert_eq!(proposal["tool"], "plan_scene_edit");
            let args = &proposal["arguments"];
            assert_eq!(args["commands"][0]["op"], "set_camera");
            assert_eq!(args["commands"][0]["camera"]["name"], "hero");
            let p = execute(args.clone(), &mut s).unwrap();
            assert_eq!(
                p["critique"]["projected_bounds"]["clipped_or_at_edge"],
                false
            );
            execute(json!({"planHash":p["planHash"]}), &mut s).unwrap();
            let camera = &s.scene().cameras[0];
            assert_eq!(camera.target, Vec3::Y * 0.5);
            assert_eq!(camera.aperture, Some(0.02));
            assert_eq!(camera.fov_deg, 60.);
            assert!(
                (camera.focal_distance.unwrap() - camera.target.distance(camera.position)).abs()
                    < 1e-5
            );
        }
    }

    #[test]
    fn exposure_correction_and_asset_privacy_are_independent_of_file_access() {
        let mut s = solid();
        add(
            &mut s,
            json!({"op":"add_light","light":{"name":"bright","kind":"directional","intensity":1000}}),
        );
        let args = json!({"focus":"lighting"});
        let proposal = propose(args.clone(), &s).unwrap();
        let change = &proposal["arguments"]["commands"][0];
        assert_eq!(change["op"], "set_environment");
        assert!(change["environment"]["exposure"].as_f64().unwrap() < 0.);
        assert!(change["environment"].get("hdri_path").is_none());
        let preview = execute(proposal["arguments"].clone(), &mut s).unwrap();
        assert!(preview["critique"]["findings"]
            .as_array()
            .unwrap()
            .is_empty());
        add(
            &mut s,
            json!({"op":"set_environment","environment":{"hdri_path":"private/scene.hdr","exposure":10}}),
        );
        let next = propose(args, &s).unwrap();
        assert_eq!(next["tool"], "inspect_scene");
        assert!(!next.to_string().contains("private/scene"));
        assert!(propose(json!({"focus":"framing","aspect_ratio":0}), &s).is_err());
        assert!(propose(json!({"focus":"composition","camera":"absent"}), &s).is_err());
    }
}
