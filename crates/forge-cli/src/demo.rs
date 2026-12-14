//! A reproducible pure-Rust MCP client used to author the Helio owl.
use forge_agent::{mcp, Session};
use forge_core::{ForgeError, Result, SpatialQuery, SurfaceRay, Vec3};
use serde_json::{json, Value};
use std::{fs, io::Cursor, path::Path};

struct Client<'a> {
    s: Session,
    dir: &'a Path,
    next_id: u64,
    recipe: Vec<Value>,
    records: Vec<Value>,
}
fn e(x: impl Into<String>) -> ForgeError {
    ForgeError(x.into())
}
impl Client<'_> {
    fn request(&mut self, method: &str, params: Value) -> Result<Value> {
        self.next_id += 1;
        let msg = json!({"jsonrpc":"2.0","id":self.next_id,"method":method,"params":params});
        let mut output = Vec::new();
        mcp::serve(
            Cursor::new(msg.to_string()),
            &mut output,
            &mut self.s,
            self.dir,
        )?;
        let value: Value = serde_json::from_slice(&output).map_err(|x| e(x.to_string()))?;
        if let Some(error) = value.get("error") {
            return Err(e(error.to_string()));
        }
        Ok(value["result"].clone())
    }
    fn call(&mut self, name: &str, args: Value) -> Result<Value> {
        let response = self.request("tools/call", json!({"name":name,"arguments":args}))?;
        let v = &response["structuredContent"];
        if v["ok"] != true {
            return Err(e(format!("{name} {args}: {}", v["error"])));
        }
        if matches!(
            name,
            "inspect_spatial" | "get_changes_since" | "inspect_scene"
        ) {
            self.records
                .push(json!({"tool":name,"arguments":args,"result":v["result"]}));
        }
        Ok(v.clone())
    }
    fn edit(&mut self, name: &str, args: Value) -> Result<Value> {
        let result = self.call(name, args.clone())?;
        let mut args = args
            .as_object()
            .cloned()
            .ok_or_else(|| e("edit arguments must be object"))?;
        args.insert("op".into(), json!(name));
        self.recipe.push(Value::Object(args));
        Ok(result["state_delta"].clone())
    }
    fn query(&mut self, query: Value) -> Result<Value> {
        Ok(self.call("inspect_spatial", json!({"query":query}))?["result"].clone())
    }
    fn guide(&mut self) -> Result<()> {
        let result=self.request("initialize",json!({"protocolVersion":"2025-11-25","capabilities":{},"clientInfo":{"name":"helio-owl","version":"1.0"}}))?;
        if !result["instructions"].is_string() {
            return Err(e("server did not expose the workflow guide"));
        }
        let guide = self.request("prompts/get", json!({"name":forge_agent::workflow::NAME}))?;
        if guide["messages"].as_array().is_none_or(Vec::is_empty) {
            return Err(e("missing Forge3D workflow prompt"));
        }
        Ok(())
    }
    fn projection(&mut self, part: &str, rays: &[([f32; 3], [f32; 3])]) -> Result<Vec<Vec3>> {
        let rays = rays
            .iter()
            .map(|(o, d)| json!({"origin":o,"direction":d}))
            .collect::<Vec<_>>();
        let n = rays.len();
        let data = self.query(json!({"type":"sample_surface","part":part,"rays":rays}))?;
        let samples = data["samples"]
            .as_array()
            .ok_or_else(|| e("missing surface readings"))?;
        if samples.len() != n {
            return Err(e(format!(
                "surface projections hit {} of {n} rays for {part}",
                samples.len()
            )));
        }
        samples
            .iter()
            .map(|p| serde_json::from_value(p["point"].clone()).map_err(|x| e(x.to_string())))
            .collect()
    }
}
fn box_(xyz: [f32; 3]) -> Value {
    json!({"type":"box","size":xyz})
}
fn pivot(r: f32, h: f32) -> Value {
    json!({"type":"cylinder","radius":r,"height":h,"segments":48})
}
fn lathe(profile: &[[f32; 2]]) -> Value {
    json!({"type":"lathe","profile":profile,"segments":64})
}
fn material(name: &str, c: [f32; 3], metal: f32, rough: f32) -> Value {
    json!({"name":name,"base_color":[c[0],c[1],c[2],1.0],"metallic":metal,"roughness":rough})
}
#[allow(clippy::too_many_arguments)]
fn part(
    c: &mut Client,
    id: &str,
    label: &str,
    primitive: Value,
    material: Value,
    offset: [f32; 3],
    rotation: Option<[f32; 4]>,
    parent: Option<&str>,
) -> Result<()> {
    let mut a = json!({"id":id,"label":label,"primitive":primitive,"material":material,"transform":{"translation":offset}});
    if let Some(q) = rotation {
        a["transform"]["rotation"] = json!(q);
    }
    if let Some(p) = parent {
        a["parent"] = json!(p);
    }
    c.edit("create_part", a)?;
    Ok(())
}
fn place(
    c: &mut Client,
    id: &str,
    target: &str,
    axis: &str,
    side: &str,
    center: bool,
) -> Result<()> {
    c.edit("transform_part",json!({"id":id,"placement":{"type":"flush_with","target":target,"axis":axis,"side":side,"center":center}}))?;
    Ok(())
}
fn socket(c: &mut Client, id: &str, name: &str, pos: [f32; 3], normal: [f32; 3]) -> Result<()> {
    c.edit(
        "set_socket",
        json!({"id":id,"name":name,"socket":{"position":pos,"normal":normal}}),
    )?;
    Ok(())
}
fn attach(c: &mut Client, child: &str, cs: &str, parent: &str, ps: &str) -> Result<()> {
    c.edit(
        "attach_part",
        json!({"child":child,"child_socket":cs,"parent":parent,"parent_socket":ps}),
    )?;
    Ok(())
}
fn mod_(c: &mut Client, id: &str, modifier: Value) -> Result<()> {
    c.edit("add_modifier", json!({"id":id,"modifier":modifier}))?;
    Ok(())
}
fn brush(kind: &str, radius: f32, strength: f32, origin: Vec3, dyntopo: Option<f32>) -> Value {
    let mut q = json!({"kind":kind,"radius":radius,"strength":strength,"symmetry":{"mirror_x":true,"origin":origin}});
    if let Some(edge) = dyntopo {
        q["dyntopo_edge_length"] = json!(edge);
    }
    q
}
fn stroke(c: &mut Client, points: &[Vec3], brush: Value, layer: &str) -> Result<Value> {
    c.edit("sculpt_stroke",json!({"part":"cranium","path":{"type":"polyline","points":points},"brush":brush,"layer":layer}))
}

/// Measure one named part at an authoring seat, not the gap to its neighbour.
/// Re-entry starts 10 μm inside each exact first hit. The explicitly reported
/// samples are directional material chords, not a global minimum proof.
fn socket_wall(
    session: &mut Session,
    part: &str,
    seat: Vec3,
    outward: Vec3,
    radius: f32,
) -> Result<Value> {
    const LIMIT: f32 = 0.002;
    const EPS: f32 = 0.00001;
    let scene = session.scene();
    let bounds = scene
        .part_world_bounds(part)?
        .ok_or_else(|| e(format!("wall audit: no geometry for {part}")))?;
    let outward = outward.normalize();
    let u = outward.any_orthonormal_vector();
    let v = outward.cross(u).normalize();
    let direction = -outward;
    let offsets = std::iter::once(Vec3::ZERO)
        .chain([0.5_f32, 1.0].into_iter().flat_map(|scale| {
            (0..8).map(move |i| {
                let a = i as f32 * std::f32::consts::TAU / 8.;
                (u * a.cos() + v * a.sin()) * (radius * scale)
            })
        }))
        .collect::<Vec<_>>();
    let reach = bounds.size().length() + 0.01;
    let entries = offsets
        .iter()
        .map(|p| SurfaceRay {
            origin: seat + *p + outward * reach,
            direction,
        })
        .collect::<Vec<_>>();
    let mut sample = |rays| {
        session.inspect_spatial(SpatialQuery::SampleSurface {
            part: part.to_owned(),
            region: None,
            rays,
            count: 0,
        })
    };
    let first = sample(entries.clone())?;
    let mut window = Vec::new();
    let mut rejected_entry = 0;
    for hit in first["samples"].as_array().into_iter().flatten() {
        let point = as_vec3(&hit["point"])?;
        let normal = as_vec3(&hit["normal"])?;
        let index = hit["ray_index"].as_u64().unwrap_or_default() as usize;
        if (point - seat).dot(outward).abs() > radius + 0.001 || normal.dot(direction) >= -0.10 {
            rejected_entry += 1;
            continue;
        }
        window.push((index, point, normal, hit["triangle"].clone()));
    }
    let second = if window.is_empty() {
        json!({"samples":[],"hits":0})
    } else {
        sample(
            window
                .iter()
                .map(|(_, point, _, _)| SurfaceRay {
                    origin: *point + direction * EPS,
                    direction,
                })
                .collect(),
        )?
    };
    let mut rows = Vec::new();
    let mut minimum = None::<f32>;
    let mut thin = 0;
    let mut rejected_exit = 0;
    for hit in second["samples"].as_array().into_iter().flatten() {
        let idx = hit["ray_index"].as_u64().unwrap_or_default() as usize;
        let (index, front, from, triangle) = &window[idx];
        let back = as_vec3(&hit["point"])?;
        let to = as_vec3(&hit["normal"])?;
        if to.dot(direction) <= 0.10 || to.dot(*from) >= -0.05 || triangle == &hit["triangle"] {
            rejected_exit += 1;
            continue;
        }
        let thickness = front.distance(back);
        minimum = Some(minimum.map_or(thickness, |r| r.min(thickness)));
        thin += usize::from(thickness < LIMIT);
        rows.push(json!({"ray_index":index,"entry_m":front,"exit_m":back,"material_chord_mm":1000.*thickness,"below_2mm":thickness < LIMIT}));
    }
    let total = entries.len();
    let sufficient = rows.len() * 2 >= total;
    Ok(json!({
        "part":part,"seat_point_m":seat,"probe_outward_axis":outward,"sample_radius_mm":1000.*radius,
        "method":"named_part_only_exact_entry_and_opposing_exit_triangles",
        "entry_ray_origins_m":entries.iter().map(|r|r.origin).collect::<Vec<_>>(),"ray_direction":direction,
        "requested":total,"valid":rows.len(),"entry_misses":total-first["hits"].as_u64().unwrap_or_default() as usize,
        "entry_off_seat_or_grazing":rejected_entry,"exit_misses":window.len()-second["hits"].as_u64().unwrap_or_default() as usize,
        "exit_non_opposing_or_grazing":rejected_exit,"minimum_sampled_wall_mm":minimum.map(|r|r * 1000.),
        "thin_samples_below_2mm":thin,"coverage_fraction":rows.len() as f32 / total as f32,
        "status": if thin>0 {"thin_detected"} else if !sufficient {"insufficient_coverage"} else {"no_thin_sample"},
        "coverage_sufficient":sufficient,"global_minimum_proven":false,"valid_samples":rows,
    }))
}

fn as_vec3(v: &Value) -> Result<Vec3> {
    serde_json::from_value(v.clone()).map_err(|x| e(x.to_string()))
}

fn seating_side(
    session: &mut Session,
    part: &str,
    witness: Vec3,
    normal: Vec3,
    radius: f32,
) -> Result<Value> {
    let first = socket_wall(session, part, witness, normal, radius)?;
    if first["coverage_sufficient"] == true {
        return Ok(first);
    }
    let bounds = session
        .scene()
        .part_world_bounds(part)?
        .ok_or_else(|| e("seat part missing"))?;
    let n = normal.normalize();
    let toward_center = bounds.center() - witness;
    let in_footprint = toward_center - n * toward_center.dot(n);
    let projected = in_footprint.clamp_length_max(radius);
    let cut_radius = radius * 0.75;
    let mut attempts = vec![
        first,
        socket_wall(session, part, witness + projected, n, cut_radius)?,
    ];
    if attempts.iter().all(|a| a["coverage_sufficient"] != true) {
        let radial = -toward_center.normalize_or_zero();
        if radial.length_squared() > 0.5 && radial.dot(n) < 0.95 {
            attempts.push(socket_wall(session, part, witness, radial, cut_radius)?);
        }
    }
    let count = |key| {
        attempts
            .iter()
            .map(|a| a[key].as_u64().unwrap_or_default())
            .sum::<u64>()
    };
    let valid = count("valid");
    let requested = count("requested");
    let thin = count("thin_samples_below_2mm");
    let enough = attempts.iter().any(|a| a["coverage_sufficient"] == true);
    let min = attempts
        .iter()
        .filter_map(|a| a["minimum_sampled_wall_mm"].as_f64())
        .min_by(f64::total_cmp);
    Ok(
        json!({"part":part,"seat_point_m":witness,"minimum_sampled_wall_mm":min,
        "requested":requested,"valid":valid,"coverage_fraction":valid as f64 / requested as f64,
        "thin_samples_below_2mm":thin,"coverage_sufficient":enough,"global_minimum_proven":false,
        "status": if thin>0 {"thin_detected"} else if !enough {"insufficient_coverage"} else {"no_thin_sample"},
        "coverage_rule":"At least half the ray bundle valid on at least one aimed probe; failed probes retained.","probe_attempts":attempts}),
    )
}

fn seating_report(session: &mut Session) -> Result<Value> {
    let mut interfaces = Vec::<(String, String, Vec3, Vec3, f32)>::new();
    let mut pair = |a: &str, b: &str, normal: Vec3, radius: f32| {
        interfaces.push((a.to_owned(), b.to_owned(), normal, -normal, radius))
    };
    pair("torso", "neck", Vec3::Y, 0.004);
    pair("neck", "cranium", Vec3::Y, 0.004);
    pair("cranium", "jaw-hinge", Vec3::Z, 0.004);
    pair("cranium", "upper-beak", Vec3::Z, 0.004);
    for (side, sign) in [("l", -1.), ("r", 1.)] {
        pair("cranium", &format!("housing-{side}"), Vec3::Z, 0.006);
        pair(
            &format!("housing-{side}"),
            &format!("lens-{side}"),
            Vec3::Z,
            0.006,
        );
        pair(
            &format!("lens-{side}"),
            &format!("pupil-{side}"),
            Vec3::Z,
            0.004,
        );
        pair("cranium", &format!("crest-ferrule-{side}"), Vec3::Y, 0.003);
        pair(
            &format!("crest-ferrule-{side}"),
            &format!("crest-{side}"),
            Vec3::Y,
            0.003,
        );
        pair("torso", &format!("shoulder-{side}"), Vec3::X * sign, 0.004);
        pair(
            &format!("shoulder-{side}"),
            &format!("wing-{side}"),
            Vec3::X * sign,
            0.004,
        );
        pair("torso", &format!("heel-{side}"), Vec3::Z, 0.004);
        pair(
            &format!("heel-{side}"),
            &format!("talon-{side}"),
            Vec3::Z,
            0.004,
        );
    }
    let jaw_back = session
        .scene()
        .world_matrix("jaw")?
        .transform_vector3(-Vec3::Z);
    interfaces.push(("jaw-hinge".into(), "jaw".into(), Vec3::Z, jaw_back, 0.004));
    let mut rows = Vec::new();
    let mut thin = 0;
    let mut insufficient = 0;
    let mut accepted = 0;
    let mut total = 0;
    for (a, b, na, nb, radius) in interfaces {
        let fit = session.inspect_spatial(SpatialQuery::MeasureClearance {
            part: a.clone(),
            other: Some(b.clone()),
        })?;
        let pa = as_vec3(&fit["points_m"][0])?;
        let pb = as_vec3(&fit["points_m"][1])?;
        let sides = [
            seating_side(session, &a, pa, na, radius)?,
            seating_side(session, &b, pb, nb, radius)?,
        ];
        for side in &sides {
            thin += side["thin_samples_below_2mm"].as_u64().unwrap_or_default();
            insufficient += usize::from(side["coverage_sufficient"] != true);
            accepted += side["valid"].as_u64().unwrap_or_default();
            total += side["requested"].as_u64().unwrap_or_default();
        }
        rows.push(json!({"interface":[a,b],"surface_separation_m":fit["minimum_surface_distance_m"],"sides":sides}));
    }
    Ok(json!({
        "threshold_mm":2,"minimum_coverage_fraction_per_side":0.5,
        "interpretation":"Directional material chords near the contact witness, not the gap between parts, and not a global wall bound.",
        "thin_samples_below_2mm":thin,"sides_with_insufficient_coverage":insufficient,
        "valid_rays":accepted,"requested_rays":total,"seats":rows,
    }))
}

pub fn run(dir: &Path, no_render: bool) -> Result<()> {
    fs::create_dir_all(dir)?;
    let name = "HELIO | Biomechanical Night Owl";
    let mut c = Client {
        s: Session::new(name),
        dir,
        next_id: 0,
        recipe: Vec::new(),
        records: Vec::new(),
    };
    c.guide()?;
    let body = material("Oxide clay", [0.155, 0.066, 0.047], 0.06, 0.72);
    let head = material("Burnished oxide clay", [0.21, 0.083, 0.053], 0.08, 0.68);
    let dark = material("Obsidian enamel", [0.028, 0.048, 0.062], 0.34, 0.29);
    let amber = material(
        "Smoked amber optical resin",
        [0.145, 0.050, 0.015],
        0.42,
        0.23,
    );
    let positive_z = Some([
        std::f32::consts::FRAC_1_SQRT_2,
        0.,
        0.,
        std::f32::consts::FRAC_1_SQRT_2,
    ]);
    part(
        &mut c,
        "plinth",
        "Beveled graphite plinth",
        pivot(0.18, 0.022),
        json!("matte_powdercoat"),
        [0., 0.011, 0.],
        None,
        None,
    )?;
    mod_(
        &mut c,
        "plinth",
        json!({"type":"bevel_limited","width":0.005,"angle_degrees":25}),
    )?;
    mod_(
        &mut c,
        "plinth",
        json!({"type":"weighted_normals","angle_degrees":42}),
    )?;
    part(
        &mut c,
        "torso",
        "Organic torso",
        lathe(&[
            [0., 0.],
            [0.048, 0.],
            [0.088, 0.014],
            [0.100, 0.038],
            [0.107, 0.078],
            [0.103, 0.114],
            [0.084, 0.153],
            [0.059, 0.180],
            [0.047, 0.184],
            [0., 0.184],
        ]),
        body.clone(),
        [0.; 3],
        None,
        None,
    )?;
    attach(&mut c, "torso", "bottom", "plinth", "top")?;
    part(
        &mut c,
        "neck",
        "Anodized neck collar",
        pivot(0.050, 0.015),
        json!("warm_brass"),
        [0.; 3],
        None,
        None,
    )?;
    attach(&mut c, "neck", "bottom", "torso", "top")?;
    part(
        &mut c,
        "cranium",
        "Symmetrically sculpted cranium",
        lathe(&[
            [0., 0.],
            [0.045, 0.],
            [0.085, 0.011],
            [0.112, 0.036],
            [0.130, 0.069],
            [0.137, 0.099],
            [0.136, 0.123],
            [0.127, 0.151],
            [0.109, 0.172],
            [0.079, 0.191],
            [0.044, 0.203],
            [0., 0.209],
        ]),
        head.clone(),
        [0.; 3],
        None,
        None,
    )?;
    mod_(
        &mut c,
        "cranium",
        json!({"type":"catmull_clark","levels":1}),
    )?;
    attach(&mut c, "cranium", "bottom", "neck", "top")?;

    let headbox =
        c.s.scene()
            .part_world_bounds("cranium")?
            .ok_or_else(|| e("cranium bounds missing"))?;
    let f = |y| headbox.min.y + headbox.size().y * y;
    let rays = |profile: &[[f32; 2]]| {
        profile
            .iter()
            .map(|&[x, y]| ([x, f(y), 0.35], [0., 0., -1.]))
            .collect::<Vec<_>>()
    };
    c.edit("checkpoint", json!({"name":"organic-blockout"}))?;
    c.edit(
        "manage_sculpt_layer",
        json!({"part":"cranium","name":"brow-volume","operation":{"type":"create"}}),
    )?;
    let brow = c.projection(
        "cranium",
        &rays(&[[0.035, 0.62], [0.056, 0.70], [0.081, 0.77], [0.101, 0.78]]),
    )?;
    stroke(
        &mut c,
        &brow,
        brush("clay_strips", 0.033, 0.31, Vec3::ZERO, Some(0.013)),
        "brow-volume",
    )?;
    c.edit(
        "remesh_isotropic",
        json!({"part":"cranium","edge_length":0.012}),
    )?;
    c.edit("manage_mask_region",json!({"part":"cranium","name":"face","operation":{"type":"define_bounds","min":[-0.15,f(0.25),0.055],"max":[0.15,f(0.93),0.20]}}))?;
    c.edit(
        "manage_sculpt_layer",
        json!({"part":"cranium","name":"carved-details","operation":{"type":"create"}}),
    )?;
    let crease = c.projection(
        "cranium",
        &rays(&[[0.024, 0.62], [0.039, 0.67], [0.054, 0.71], [0.071, 0.73]]),
    )?;
    stroke(
        &mut c,
        &crease,
        brush("draw_sharp", 0.014, 0.17, Vec3::ZERO, None),
        "carved-details",
    )?;
    let folds = c.projection(
        "cranium",
        &rays(&[[0.081, 0.72], [0.097, 0.70], [0.108, 0.65]]),
    )?;
    stroke(
        &mut c,
        &folds,
        brush("crease", 0.017, 0.18, Vec3::ZERO, None),
        "carved-details",
    )?;
    let brow = c.projection(
        "cranium",
        &rays(&[[0.039, 0.75], [0.065, 0.81], [0.092, 0.78]]),
    )?;
    stroke(
        &mut c,
        &brow,
        brush("smooth_laplacian", 0.021, 0.30, Vec3::ZERO, None),
        "carved-details",
    )?;
    let top = c.projection("cranium", &rays(&[[0.070, 0.89], [0.089, 0.87]]))?;
    stroke(
        &mut c,
        &top,
        brush("inflate", 0.024, 0.25, Vec3::ZERO, None),
        "brow-volume",
    )?;

    for (side, sgn) in [("r", 1.), ("l", -1.)] {
        let shoulder = format!("shoulder-{side}");
        let side_name = if sgn > 0. { "positive" } else { "negative" };
        part(
            &mut c,
            &shoulder,
            "Load-bearing shoulder mount",
            box_([0.027, 0.060, 0.064]),
            dark.clone(),
            [sgn * 0.10, 0.118, -0.008],
            None,
            None,
        )?;
        mod_(
            &mut c,
            &shoulder,
            json!({"type":"bevel_limited","width":0.007,"angle_degrees":25}),
        )?;
        place(&mut c, &shoulder, "torso", "x", side_name, false)?;
        let wing = format!("wing-{side}");
        part(
            &mut c,
            &wing,
            "Beveled wing armor",
            box_([0.029, 0.145, 0.092]),
            json!("anodized_aluminum"),
            [sgn * 0.07, 0.118, -0.008],
            None,
            None,
        )?;
        mod_(
            &mut c,
            &wing,
            json!({"type":"bevel_limited","width":0.010,"angle_degrees":25}),
        )?;
        mod_(
            &mut c,
            &wing,
            json!({"type":"weighted_normals","angle_degrees":42}),
        )?;
        place(&mut c, &wing, &shoulder, "x", side_name, false)?;
        let heel = format!("heel-{side}");
        part(
            &mut c,
            &heel,
            "Dark steel heel block",
            box_([0.039, 0.035, 0.043]),
            dark.clone(),
            [sgn * 0.051, 0.0395, 0.098],
            None,
            None,
        )?;
        mod_(
            &mut c,
            &heel,
            json!({"type":"bevel_limited","width":0.005,"angle_degrees":25}),
        )?;
        place(&mut c, &heel, "torso", "z", "positive", false)?;
        let talon = format!("talon-{side}");
        part(
            &mut c,
            &talon,
            "Beveled standoff claw",
            box_([0.039, 0.024, 0.039]),
            json!("warm_brass"),
            [sgn * 0.051, 0.034, 0.127],
            None,
            None,
        )?;
        mod_(
            &mut c,
            &talon,
            json!({"type":"bevel_limited","width":0.008,"angle_degrees":25}),
        )?;
        place(&mut c, &talon, &heel, "z", "positive", false)?;
        let ferrule = format!("crest-ferrule-{side}");
        part(
            &mut c,
            &ferrule,
            "Bronze crest ferrule",
            lathe(&[
                [0., 0.],
                [0.015, 0.],
                [0.022, 0.005],
                [0.018, 0.014],
                [0., 0.014],
            ]),
            json!("warm_brass"),
            [sgn * 0.066, 0.40, 0.009],
            None,
            None,
        )?;
        place(&mut c, &ferrule, "cranium", "y", "positive", false)?;
        let crest = format!("crest-{side}");
        part(
            &mut c,
            &crest,
            "Molded crest fin",
            lathe(&[
                [0., 0.],
                [0.016, 0.],
                [0.024, 0.004],
                [0.031, 0.012],
                [0.026, 0.031],
                [0.016, 0.046],
                [0.006, 0.063],
                [0., 0.065],
            ]),
            head.clone(),
            [sgn * 0.066, 0.40, 0.009],
            Some([0., 0., -sgn * 0.10, 0.994987]),
            None,
        )?;
        place(&mut c, &crest, &ferrule, "y", "positive", false)?;
        let housing = format!("housing-{side}");
        part(
            &mut c,
            &housing,
            "Turned brass optical socket",
            lathe(&[
                [0., 0.],
                [0.027, 0.],
                [0.038, 0.006],
                [0.055, 0.015],
                [0.066, 0.022],
                [0.068, 0.030],
                [0.065, 0.035],
                [0.061, 0.039],
                [0., 0.039],
            ]),
            json!("warm_brass"),
            [sgn * 0.072, f(0.59), 0.13],
            positive_z,
            None,
        )?;
        place(&mut c, &housing, "cranium", "z", "positive", false)?;
        let lens = format!("lens-{side}");
        part(
            &mut c,
            &lens,
            "Smoked amber lens",
            lathe(&[
                [0., 0.],
                [0.057, 0.],
                [0.059, 0.005],
                [0.055, 0.010],
                [0.044, 0.015],
                [0.029, 0.018],
                [0.020, 0.020],
                [0., 0.020],
            ]),
            amber.clone(),
            [0.; 3],
            None,
            Some(&housing),
        )?;
        attach(&mut c, &lens, "bottom", &housing, "top")?;
        let pupil = format!("pupil-{side}");
        part(
            &mut c,
            &pupil,
            "Obsidian iris aperture",
            lathe(&[
                [0., 0.],
                [0.020, 0.],
                [0.0215, 0.004],
                [0.018, 0.008],
                [0., 0.008],
            ]),
            dark.clone(),
            [0.; 3],
            None,
            Some(&lens),
        )?;
        attach(&mut c, &pupil, "bottom", &lens, "top")?;
    }

    // Offset the beak downward enough to keep the lens assemblies distinct.
    part(
        &mut c,
        "upper-beak",
        "Sculpted bronze upper beak",
        lathe(&[
            [0., 0.],
            [0.025, 0.],
            [0.028, 0.014],
            [0.019, 0.036],
            [0.008, 0.052],
            [0., 0.056],
        ]),
        json!("warm_brass"),
        [0., f(0.215), 0.10],
        positive_z,
        None,
    )?;
    place(&mut c, "upper-beak", "cranium", "z", "positive", false)?;
    let beak =
        c.s.scene()
            .part_world_bounds("upper-beak")?
            .ok_or_else(|| e("beak bounds missing"))?;
    part(
        &mut c,
        "jaw-hinge",
        "Dark jaw trunnion",
        pivot(0.020, 0.035),
        dark,
        [0., beak.min.y - 0.018, 0.086],
        None,
        None,
    )?;
    place(&mut c, "jaw-hinge", "cranium", "z", "positive", false)?;
    socket(
        &mut c,
        "jaw-hinge",
        "jaw-axis",
        [0., -0.0175, 0.020],
        [0., 0., 1.],
    )?;
    part(
        &mut c,
        "jaw",
        "Articulated lower bill",
        box_([0.045, 0.024, 0.047]),
        json!("warm_brass"),
        [0.; 3],
        None,
        Some("jaw-hinge"),
    )?;
    mod_(
        &mut c,
        "jaw",
        json!({"type":"bevel_limited","width":0.008,"angle_degrees":25}),
    )?;
    socket(
        &mut c,
        "jaw",
        "jaw-axis",
        [0., 0.004, -0.0235],
        [0., 0., -1.],
    )?;
    attach(&mut c, "jaw", "jaw-axis", "jaw-hinge", "jaw-axis")?;
    c.edit("pose_joint",json!({"id":"jaw-hinge-joint","definition":{"id":"jaw-hinge-joint","kind":"revolute","parent":"jaw-hinge","child":"jaw","parent_socket":"jaw-axis","child_socket":"jaw-axis","axis":[1,0,0],"min_degrees":0,"max_degrees":45},"angles_degrees":[24,0,0]}))?;

    // This late, isolated refinement has a true paired macro: all hardware is
    // already present on both sides and only the brow stroke changes.
    let top_brow = c.projection(
        "cranium",
        &rays(&[
            [0.018, 0.935],
            [0.034, 0.922],
            [0.051, 0.887],
            [0.067, 0.848],
        ]),
    )?;
    stroke(
        &mut c,
        &top_brow,
        brush("clay_strips", 0.024, 0.48, Vec3::ZERO, None),
        "brow-volume",
    )?;
    let clearance =
        c.query(json!({"type":"measure_clearance","part":"jaw","other":"upper-beak"}))?;
    if clearance["intersecting"] == true {
        return Err(e("demo jaw clips the upper bill"));
    }
    let section =
        c.query(json!({"type":"slice_cross_section","part":"cranium","axis":"x","offset":0.0}))?;
    if section["area_reliable"] != true || section["closed"] != json!([true]) {
        return Err(e("central cranium slice should be a single closed contour"));
    }
    c.edit("manage_mask_region",json!({"part":"cranium","name":"optical-seat-macro","operation":{"type":"define_bounds","min":[0.019,f(0.64),0.071],"max":[0.122,f(0.97),0.157]}}))?;
    let socket_wall_qa = seating_report(&mut c.s)?;
    c.call("get_changes_since", json!({"revision":0}))?;
    let scene_result = c.call("inspect_scene", json!({}))?;
    fs::write(
        dir.join("hybrid_hero_recipe.json"),
        serde_json::to_vec_pretty(&json!({"name":name,"commands":c.recipe}))
            .map_err(|x| e(x.to_string()))?,
    )?;
    let mut report = json!({"observations":c.records,"final_telemetry":scene_result["telemetry"],"final_qa":scene_result["qa_diagnostics"],"socket_wall_qa":socket_wall_qa});
    let write_report = |report: &Value| -> Result<()> {
        fs::write(
            dir.join("hybrid_spatial_report.json"),
            serde_json::to_vec_pretty(report).map_err(|x| e(x.to_string()))?,
        )?;
        Ok(())
    };
    write_report(&report)?;
    c.call("export_model", json!({"path":"hybrid_hero.glb"}))?;
    if !no_render {
        c.call("render_preview",json!({"path":"hybrid_diagnostic_4view.png","width":1800,"height":1300,"use_last_section":true,"overlays":{"symmetry_axis":"x","symmetry_offset":0}}))?;
        let target = json!({"type":"region","part":"cranium","name":"optical-seat-macro"});
        let matcap=c.call("render_closeup",json!({"path":"hybrid_sculpt_closeup.png","width":1500,"height":1050,"target":target,"style":"matcap_terracotta_clay"}))?;
        let heatmap=c.call("render_closeup",json!({"path":"hybrid_sculpt_thickness.png","width":1500,"height":1050,"target":target,"style":"curvature_thickness_heatmap"}))?;
        let bounds = &matcap["result"]["aabb_world_m"];
        if !bounds.is_object() || *bounds != heatmap["result"]["aabb_world_m"] {
            return Err(e("MatCap and Heatmap macro framing did not match"));
        }
        report["matched_optical_seat_macro"] = json!({"matcap":matcap["result"],"curvature_thickness":heatmap["result"],"same_world_bounds_and_dimensions":true,"target":target});
        write_report(&report)?;
        c.call("render_closeup",json!({"path":"hybrid_sculpt_closeup_agx.png","width":1500,"height":1050,"target":{"type":"part","id":"cranium"},"style":"agx_pbr"}))?;
        c.call("render_closeup",json!({"path":"hybrid_sculpt_stroke_comparison.png","width":1500,"height":950,"target":{"type":"last_stroke"},"style":"matcap_terracotta_clay","compare_before":true}))?;
    }
    println!(
        "{}",
        serde_json::to_string_pretty(&scene_result["telemetry"]).map_err(|x| e(x.to_string()))?
    );
    Ok(())
}
