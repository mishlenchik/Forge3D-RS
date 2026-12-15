use forge_core::*;
#[test]
fn xyz_fixed_axes_consume_degrees_without_double_application() {
    let t: Transform = serde_json::from_str(r#"{"rotation_deg":[30,60,90]}"#).unwrap();
    let expected = Quat::from_rotation_z(90f32.to_radians())
        * Quat::from_rotation_y(60f32.to_radians())
        * Quat::from_rotation_x(30f32.to_radians());
    assert!(t.rotation.abs_diff_eq(expected, 1e-6));
    assert!(t.rotation_deg.is_none());
    let serialized = serde_json::to_string(&t).unwrap();
    assert!(!serialized.contains("rotation_deg"));
    assert_eq!(serde_json::from_str::<Transform>(&serialized).unwrap(), t);
    assert!(serde_json::from_str::<Transform>(
        r#"{"rotation_deg":[30,60,90],"rotation":[0,0,0,1]}"#
    )
    .is_err());
}
#[test]
fn yaml_and_json_authoring_roundtrip() {
    let text = r###"
parts:
  - id: mural
    contact_role: surface_attached
    transform: {rotation_deg: [0, 90, 0]}
environment: {sky_color: [0.2, 0.3, 0.4], sky_top: [0.1, 0.2, 0.3], world_light_path: true}
lights:
  - {name: moon, kind: directional}
  - {name: lantern, kind: point, intensity: 8}
  - {name: accent, kind: spot, soft_shadows: false}
cameras: [{name: studio, position: [1, 2, 3], target: [0, 0, 0]}]
decals:
  - {target: mural, pattern: stencil, stencil: ["##.", ".##"]}
  - {target: mural, image: art.png, face: uv}
shader_bindings:
  - part: mural
    graph:
      nodes:
        - type: principled_bsdf
          base_color: {constant: [1, 1, 1]}
          roughness: {constant: 0.8}
          metallic: {constant: 0}
          subsurface: {weight: {constant: 0}, radius_m: [0,0,0]}
          transmission: {weight: {constant: 0}, ior: 1}
      surface: 0
      world: {hdri_key: night, lighting_strength: 1, camera_backdrop: {constant: [0,0,0]}}
"###;
    let mut s: Scene = serde_yaml::from_str(text).unwrap();
    s.validate_declarative().unwrap();
    assert!(s.parts[0].is_surface_attached());
    assert!(s.shader_for(&s.parts[0]).is_some());
    assert!((s.parts[0].transform.rotation * Vec3::Z).abs_diff_eq(Vec3::X, 1e-6));
    let json = serde_json::to_value(&s).unwrap();
    assert_eq!(s, serde_json::from_value::<Scene>(json).unwrap());
    s.shader_bindings[0].material = Some("matte_clay".into());
    assert!(s.validate_declarative().is_err());
}
#[test]
fn reject_ambiguous_or_invalid_scene_inputs() {
    assert!(SceneEnvironment {
        hdri_path: Some("a".into()),
        hdri_preset: Some("b".into()),
        ..Default::default()
    }
    .validate()
    .is_err());
    assert!(SceneCamera {
        position: Vec3::ZERO,
        ..Default::default()
    }
    .validate()
    .is_err());
    assert!(SceneLight {
        kind: LightKind::Spot,
        outer_cone_deg: 10.,
        ..Default::default()
    }
    .validate()
    .is_err());
    let mut decal = SurfaceDecal {
        target: "wall".into(),
        pattern: Some(DecalPattern::Rings),
        ..Default::default()
    };
    decal.validate().unwrap();
    decal.image = Some("art.png".into());
    assert!(decal.validate().is_err());
    decal.image = None;
    assert!(Scene {
        decals: vec![decal],
        ..Default::default()
    }
    .validate_declarative()
    .is_err());
}
#[test]
fn decal_png_has_predictable_rgba_channel_layout() {
    let mut bytes = Vec::new();
    let mut encoder = png::Encoder::new(&mut bytes, 2, 1);
    encoder.set_color(png::ColorType::GrayscaleAlpha);
    encoder.set_depth(png::BitDepth::Eight);
    encoder
        .write_header()
        .unwrap()
        .write_image_data(&[47, 128, 159, 255])
        .unwrap();
    let img = DecalImage::from_png(&bytes).unwrap();
    assert_eq!(img.rgba, [47, 47, 47, 128, 159, 159, 159, 255]);
    assert!(DecalImage::from_png(&bytes[..20]).is_err());
}

#[test]
fn height_fog_is_opt_in_and_integrates_the_same_in_both_directions() {
    let mut env: SceneEnvironment = serde_yaml::from_str("fog_density: 0.25").unwrap();
    let wire = serde_json::to_value(&env).unwrap();
    assert!(wire.get("fog_height_falloff").is_none());
    assert!(wire.get("fog_base_height").is_none());
    let a = Vec3::new(0., 1., 0.);
    let b = Vec3::new(3., 5., 0.);
    assert_eq!(env.fog_optical_depth(a, b), 1.25);
    env.fog_height_falloff = 0.5;
    env.fog_base_height = 1.;
    let expected = 1.25 * (1. - (-2f32).exp()) / 2.;
    env.validate().unwrap();
    assert!((env.fog_optical_depth(a, b) - expected).abs() < 1e-6);
    assert_eq!(env.fog_optical_depth(a, b), env.fog_optical_depth(b, a));
    assert_eq!(env.fog_optical_depth(a, a), 0.);
    assert_eq!(env.fog_optical_depth(a, a + Vec3::X), 0.25);
    let middle = (a + b) * 0.5;
    assert!(
        (env.fog_optical_depth(a, middle) + env.fog_optical_depth(middle, b) - expected).abs()
            < 1e-6
    );
    assert_eq!(env.fog_optical_depth(a, Vec3::Y * -1e6), 80.);
    env.fog_height_falloff = -0.01;
    assert!(env.validate().is_err());
    env.fog_height_falloff = 0.;
    env.fog_base_height = f32::NAN;
    assert!(env.validate().is_err());
}

#[test]
fn scene_body_and_partial_physics_config_have_stable_wire_defaults() {
    let body: SceneBody = serde_yaml::from_str("part: panel").unwrap();
    assert_eq!(body, SceneBody::rigid("panel"));
    let cloth: SceneBody =
        serde_yaml::from_str("part: sheet\nkind: cloth\npinned_vertices: [0, 1]").unwrap();
    cloth.validate(3).unwrap();
    assert_eq!(cloth.kind, SceneBodyKind::Cloth);
    assert_eq!(
        serde_json::from_value::<SceneBody>(serde_json::to_value(&cloth).unwrap()).unwrap(),
        cloth
    );
    let config: PhysicsSimConfig = serde_yaml::from_str(
        "iterations: 2\nspring: {thickness_m: 0.01}\ncontact: {restitution: 0}",
    )
    .unwrap();
    config.validate().unwrap();
    assert_eq!(config.iterations, 2);
    assert_eq!(config.spring.thickness_m, 0.01);
    assert_eq!(
        config.spring.stiffness_n_m,
        SpringMassConfig::default().stiffness_n_m
    );
    assert_eq!(
        config.contact.friction,
        RigidContactConfig::default().friction
    );
    assert!(serde_yaml::from_str::<SceneBody>("part: layer\npins: [1]").is_err());
    assert!(serde_yaml::from_str::<PhysicsSimConfig>("spring: {stifness: 10}").is_err());
    assert!(serde_yaml::from_str::<PhysicsSimConfig>("contact: {bounce: 1}").is_err());
}

#[test]
fn brick_is_a_typed_scalar_with_metric_mortar_and_default_seed() {
    let node: ShaderNode =
        serde_yaml::from_str("type: brick\nsize_m: [0.2, 0.1]\nmortar_m: 0.005").unwrap();
    assert_eq!(
        node,
        ShaderNode::Brick {
            size_m: [0.2, 0.1],
            mortar_m: 0.005,
            seed: 0
        }
    );
    let value = serde_json::json!({
        "nodes":[node,{"type":"principled_bsdf","base_color":{"constant":[0.8,0.3,0.2]},
            "roughness":{"node":0},"metallic":{"constant":0.},
            "subsurface":{"weight":{"constant":0.},"radius_m":[0.,0.,0.]},
            "transmission":{"weight":{"constant":0.},"ior":1.}
        }],
        "surface":1,"world":{"hdri_key":"winter","lighting_strength":1.,"camera_backdrop":{"constant":[0.,0.,0.]}}
    });
    let mut graph: ShaderNodeGraph = serde_json::from_value(value).unwrap();
    graph.validate().unwrap();
    for (size_m, mortar_m) in [
        ([0., 0.1], 0.),
        ([-1., 0.1], 0.),
        ([0.2, f32::NAN], 0.),
        ([f32::INFINITY, 0.1], 0.),
        ([0.2, 0.1], -0.001),
        ([0.2, 0.1], 0.05),
        ([0.1, 0.2], 0.06),
        ([0.1, 0.2], f32::NAN),
    ] {
        graph.nodes[0] = ShaderNode::Brick {
            size_m,
            mortar_m,
            seed: 42,
        };
        assert!(graph.validate().is_err());
    }
    graph.nodes[0] = ShaderNode::Brick {
        size_m: [0.2, 0.1],
        mortar_m: 0.,
        seed: 42,
    };
    graph.validate().unwrap();
    graph.world.camera_backdrop = ColorSocket::Node(ShaderNodeId(0));
    assert!(graph.validate().is_err());
}

#[test]
fn physics_field_diagnostics_are_stable_and_match_existing_validation() {
    let config = serde_json::to_value(PhysicsSimConfig::default()).unwrap();
    for (path, bad) in [
        ("/timestep_s", serde_json::json!(0)),
        ("/substeps", serde_json::json!(65)),
        ("/iterations", serde_json::json!(0)),
        ("/gravity_m_s2", serde_json::json!([0, 0, 10001])),
        ("/spring/mass_kg", serde_json::json!(0)),
        ("/spring/stiffness_n_m", serde_json::json!(0)),
        ("/spring/bend_stiffness_n_m", serde_json::json!(-1)),
        ("/spring/damping_ns_m", serde_json::json!(-1)),
        ("/spring/thickness_m", serde_json::json!(11)),
        ("/contact/floor_z_m", serde_json::json!(-1)),
        ("/contact/friction", serde_json::json!(1.1)),
        ("/contact/restitution", serde_json::json!(-0.1)),
    ] {
        let mut wire = config.clone();
        *wire.pointer_mut(path).unwrap() = bad;
        let c: PhysicsSimConfig = serde_json::from_value(wire).unwrap();
        let issue = c.validate_detailed().unwrap_err();
        assert_eq!(issue.path, path);
        assert_eq!(issue.code, "simulation.config");
        assert_eq!(issue.message, c.validate().unwrap_err().0);
        let request = issue.under("/config");
        assert_eq!(request.path, format!("/config{path}"));
        assert!(serde_json::to_value(request)
            .unwrap()
            .get("requested")
            .is_none());
    }
    let mut panel = SceneBody {
        kind: SceneBodyKind::Cloth,
        ..SceneBody::rigid("panel")
    };
    for pins in [vec![2, 2], vec![0, 4]] {
        panel.pinned_vertices = pins;
        let issue = panel.validate_detailed(4).unwrap_err().under("/bodies/8");
        assert_eq!(issue.path, "/bodies/8/pinned_vertices/1");
        assert_eq!(issue.message, panel.validate(4).unwrap_err().0);
    }
}
