//! Identify a rejected scene edit, without cloning the command, reading
//! images, or repeating graph validation on successful edits. The core
//! validator is authoritative; these hints only decorate a failed candidate.
use super::{field, EditDiagnostic};
use crate::mcp::catalog::closest;
use forge_core::{
    DecalPattern, ForgeError, LightKind, Scene, SceneCamera, SceneEnvironment, SceneLight,
    ShaderGraphBinding, SurfaceDecal,
};

pub(crate) enum Declaration {
    Other,
    Environment,
    Light,
    Camera,
    Decal,
    Binding,
}

impl Declaration {
    pub(crate) fn explain(self, scene: &Scene, cause: ForgeError) -> EditDiagnostic {
        let message = cause.to_string();
        let issue = match self {
            Self::Environment => scene.environment.as_ref().map(|e| environment(e, &message)),
            Self::Light => scene.lights.last().map(|l| light(l, &message)),
            Self::Camera => scene
                .cameras
                .iter()
                .find(|c| c.validate().is_err())
                .map(|c| camera(c, &message)),
            Self::Decal => scene.decals.last().map(|d| decal(scene, d, &message)),
            Self::Binding => scene
                .shader_bindings
                .iter()
                .find_map(|b| binding(scene, b, &message)),
            Self::Other => None,
        };
        issue.unwrap_or_else(|| cause.into())
    }
}

const NAME: &str = "Use a nonblank name of at most 256 UTF-8 bytes without control characters.";
fn invalid_name(s: &str) -> bool {
    s.trim().is_empty() || s.len() > 256 || s.chars().any(char::is_control)
}
fn negative(x: f32) -> bool {
    !x.is_finite() || x < 0.
}

fn environment(env: &SceneEnvironment, message: &str) -> EditDiagnostic {
    let problem = |path: &str, hint: &str| {
        field(
            "environment.invalid",
            format!("/environment/{path}"),
            message,
            hint,
        )
    };
    for (name, rgb) in [
        ("sky_color", Some(env.sky_color)),
        ("sky_top", env.sky_top),
        ("fog_color", env.fog_color),
    ] {
        if let Some(i) = rgb.and_then(|color| color.into_iter().position(negative)) {
            return problem(
                &format!("{name}/{i}"),
                "Use a nonnegative finite linear RGB channel.",
            );
        }
    }
    if !(-32.0..=32.0).contains(&env.exposure) {
        return problem(
            "exposure",
            "Exposure is in stops from -32 through 32. Omit it for neutral exposure.",
        );
    }
    for (name, value) in [
        ("fog_density", env.fog_density),
        ("fog_height_falloff", env.fog_height_falloff),
    ] {
        if negative(value) {
            return problem(
                name,
                "Use a finite nonnegative coefficient in inverse metres; 0 disables this term.",
            );
        }
    }
    if !env.fog_base_height.is_finite() {
        return problem(
            "fog_base_height",
            "Use a finite world Y coordinate in metres.",
        );
    }
    if env.hdri_path.is_some() && env.hdri_preset.is_some() {
        return problem("hdri_preset", "Choose hdri_preset or hdri_path, not both.");
    }
    if env.hdri_path.as_deref().is_some_and(invalid_name) {
        return problem("hdri_path", NAME);
    }
    problem("hdri_preset", NAME)
}

fn light(l: &SceneLight, message: &str) -> EditDiagnostic {
    let problem =
        |path: &str, hint: &str| field("light.invalid", format!("/light/{path}"), message, hint);
    if invalid_name(&l.name) {
        return problem("name", NAME);
    }
    if !l.position.is_finite() {
        return problem("position", "Supply three finite coordinates in metres.");
    }
    if !l.direction.is_finite()
        || (l.kind != LightKind::Point && l.direction.try_normalize().is_none())
    {
        return problem(
            "direction",
            "Use a nonzero direction of travel, e.g. [0, -1, 0] for a downward light.",
        );
    }
    if let Some(i) = l.color.into_iter().position(negative) {
        return problem(
            &format!("color/{i}"),
            "Use a finite nonnegative linear RGB channel.",
        );
    }
    for (name, value) in [
        ("intensity", l.intensity),
        ("range", l.range),
        ("radius", l.radius),
    ] {
        if negative(value) {
            return problem(
                name,
                "Use a finite nonnegative value. Range and radius are in metres.",
            );
        }
    }
    if !(0.0..90.0).contains(&l.inner_cone_deg) {
        return problem(
            "inner_cone_deg",
            "Use an inner half-angle of at least 0 degrees, strictly below the outer angle.",
        );
    }
    if !(l.outer_cone_deg > l.inner_cone_deg && l.outer_cone_deg <= 90.) {
        return problem(
            "outer_cone_deg",
            "Set 0 <= inner_cone_deg < outer_cone_deg <= 90. The defaults are 20 and 35 degrees.",
        );
    }
    field(
        "light.duplicate",
        "/light/name",
        message,
        "Choose a different light name. Omitting name reuses the default 'light'.",
    )
}

fn camera(c: &SceneCamera, message: &str) -> EditDiagnostic {
    let problem =
        |path: &str, hint: &str| field("camera.invalid", format!("/camera/{path}"), message, hint);
    if invalid_name(&c.name) {
        return problem("name", NAME);
    }
    if !c.position.is_finite() {
        return problem("position", "Use three finite coordinates in metres.");
    }
    if (c.target - c.position).try_normalize().is_none() {
        return problem(
            "target",
            "Choose a finite target distinct from the camera position.",
        );
    }
    if !(c.fov_deg > 0. && c.fov_deg < 180.) {
        return problem(
            "fov_deg",
            "Use a field of view strictly between 0 and 180 degrees. Omit for 45 degrees.",
        );
    }
    if c.focal_distance.is_some_and(|x| negative(x) || x == 0.) {
        return problem(
            "focal_distance",
            "Use a strictly positive focus distance in metres or omit it.",
        );
    }
    problem(
        "aperture",
        "Use a nonnegative diameter in metres, or omit it to disable lens blur.",
    )
}

fn target<'a>(
    path: &str,
    value: &str,
    names: impl Iterator<Item = &'a str>,
    message: &str,
) -> EditDiagnostic {
    let mut hint =
        "Choose an existing target, or create it first. Check inspect_scene for names.".to_string();
    if let Some(name) = closest(value, names.take(256)) {
        hint = format!("Did you mean {name:?}? {hint}");
    }
    field("scene.unknown_target", path, message, hint)
}

fn decal(scene: &Scene, d: &SurfaceDecal, message: &str) -> EditDiagnostic {
    let problem =
        |path: &str, hint: &str| field("decal.invalid", format!("/decal/{path}"), message, hint);
    if invalid_name(&d.target) {
        return problem("target", NAME);
    }
    for (name, data) in [
        ("center", d.center.as_slice()),
        ("color", d.color.as_slice()),
    ] {
        if let Some(i) = data.iter().position(|x| !(0.0..=1.0).contains(x)) {
            return problem(
                &format!("{name}/{i}"),
                "Use a normalized value from 0 through 1.",
            );
        }
    }
    if let Some(i) = d.size.into_iter().position(|x| !(x > 0. && x <= 1.)) {
        return problem(
            &format!("size/{i}"),
            "Specify a positive fraction of the selected face, at most 1.",
        );
    }
    if !d.rotation_deg.is_finite() {
        return problem("rotation_deg", "Use a finite rotation in degrees.");
    }
    if d.pattern.is_some() == d.image.is_some() {
        return problem(
            "pattern",
            "Supply exactly one pattern (rings, stripes, snowflakes, stencil) or one PNG image.",
        );
    }
    if d.image.as_deref().is_some_and(invalid_name) {
        return problem(
            "image",
            "Use a nonblank local PNG path no longer than 256 UTF-8 bytes.",
        );
    }
    if d.pattern == Some(DecalPattern::Stencil) {
        if !(1..=256).contains(&d.stencil.len()) {
            return problem(
                "stencil",
                "Supply a rectangular array of 1 to 256 stencil rows.",
            );
        }
        let width = d.stencil[0].len();
        for (i, row) in d.stencil.iter().enumerate() {
            if row.len() != width
                || !(1..=256).contains(&width)
                || !row.bytes().all(|c| matches!(c, b'.' | b'#'))
            {
                return problem(&format!("stencil/{i}"), "Make every row the same width (1 to 256 characters), using only '#' for ink and '.' for clear pixels.");
            }
        }
    } else if !d.stencil.is_empty() {
        return problem("stencil", "Remove stencil rows or set pattern to stencil.");
    }
    target(
        "/decal/target",
        &d.target,
        scene.parts.iter().map(|p| p.id.as_str()),
        message,
    )
}

fn binding(scene: &Scene, b: &ShaderGraphBinding, message: &str) -> Option<EditDiagnostic> {
    let (name, path) = match (&b.part, &b.material) {
        (Some(s), None) => (s, "/binding/part"),
        (None, Some(s)) => (s, "/binding/material"),
        _ => {
            return Some(field(
                "binding.target",
                "/binding",
                message,
                "Choose exactly one target: part or material.",
            ))
        }
    };
    if invalid_name(name) {
        return Some(field("binding.target", path, message, NAME));
    }
    if b.graph.validate().is_err() {
        return Some(field(
            "binding.graph",
            "/binding/graph",
            message,
            "Check socket types and node order, then select a principled_bsdf as surface.",
        ));
    }
    let names = scene.parts.iter().map(|p| {
        if b.part.is_some() {
            p.id.as_str()
        } else {
            p.material.name.as_str()
        }
    });
    if names.clone().any(|v| v == name) {
        return None;
    }
    Some(target(path, name, names, message))
}
