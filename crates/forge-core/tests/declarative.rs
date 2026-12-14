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
