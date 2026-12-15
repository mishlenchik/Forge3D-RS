use forge_core::{Material, Mesh, Part, Quat, Scene, Transform, Vec2, Vec3};
use forge_io::{export_scene, import_scene};
use std::{
    fs,
    path::PathBuf,
    sync::atomic::{AtomicUsize, Ordering},
};

static ID: AtomicUsize = AtomicUsize::new(0);
struct Fixtures(PathBuf);
impl Fixtures {
    fn new() -> Self {
        let p = std::env::temp_dir().join(format!(
            "forge-io-{}-{}",
            std::process::id(),
            ID.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&p).unwrap();
        Self(p)
    }
}
impl Drop for Fixtures {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
fn fixture() -> Scene {
    Scene {
        name: "Studio Kit".into(),
        parts: vec![
            Part {
                id: "group".into(),
                label: "Fixture".into(),
                transform: Transform {
                    translation: Vec3::new(1.0, 0.5, 2.0),
                    ..Default::default()
                },
                ..Default::default()
            },
            Part {
                id: "plate".into(),
                label: "Plate".into(),
                parent: Some("group".into()),
                transform: Transform {
                    rotation: Quat::from_rotation_y(0.4),
                    scale: Vec3::new(2.0, 1.0, 0.6),
                    ..Default::default()
                },
                mesh: Mesh {
                    positions: vec![Vec3::ZERO, Vec3::Z, Vec3::X],
                    faces: vec![vec![0, 1, 2]],
                    normals: vec![Vec3::Y; 3],
                    uvs: vec![Vec2::ZERO, Vec2::Y, Vec2::X],
                },
                material: Material {
                    name: "Translucent".into(),
                    base_color: [0.23, 0.44, 0.9, 0.8],
                    metallic: 0.25,
                    roughness: 0.44,
                    emissive: [0.12, 1.7, 0.2],
                    transmission: 0.6,
                },
                ..Default::default()
            },
        ],
        ..Default::default()
    }
}
#[test]
fn glb_and_gltf_round_trip_hierarchy_and_pbr() {
    let f = Fixtures::new();
    let original = fixture();
    for extension in ["glb", "gltf"] {
        let path = f.0.join(format!("object with space.{extension}"));
        export_scene(&original, &path).unwrap();
        let bytes = fs::read(&path).unwrap();
        let parsed = gltf::Gltf::from_slice(&bytes).unwrap();
        assert_eq!(parsed.document.as_json().asset.version, "2.0");
        if extension == "glb" {
            assert_eq!(bytes[0..4], *b"glTF");
            assert!(parsed.blob.is_some());
        }
        let restored = import_scene(&path).unwrap();
        let (in_memory, generated) =
            forge_io::roundtrip_gltf_in_memory(&original, extension == "glb").unwrap();
        assert_eq!(in_memory, restored);
        if extension == "glb" {
            assert_eq!(generated, bytes);
        } else {
            let mut disk_json: serde_json::Value = serde_json::from_slice(&bytes).unwrap();
            let memory_json: serde_json::Value = serde_json::from_slice(&generated).unwrap();
            assert_eq!(memory_json["buffers"][0]["uri"], "model.bin");
            disk_json["buffers"][0]["uri"] = memory_json["buffers"][0]["uri"].clone();
            assert_eq!(disk_json, memory_json);
        }
        let p = restored.part("plate").unwrap();
        let o = original.part("plate").unwrap();
        assert_eq!(p.parent, o.parent);
        assert_eq!(p.mesh, o.mesh);
        assert!(p.transform.rotation.abs_diff_eq(o.transform.rotation, 1e-6));
        assert!(p.transform.scale.abs_diff_eq(o.transform.scale, 1e-6));
        assert_eq!(p.material.base_color, o.material.base_color);
        assert_eq!(p.material.metallic, o.material.metallic);
        assert_eq!(p.material.roughness, o.material.roughness);
        assert_eq!(p.material.transmission, o.material.transmission);
        assert!(Vec3::from(p.material.emissive).abs_diff_eq(o.material.emissive.into(), 1e-6));
        assert!(restored
            .bounds()
            .unwrap()
            .unwrap()
            .max
            .abs_diff_eq(original.bounds().unwrap().unwrap().max, 1e-5));
    }
}

#[test]
fn obj_bakes_world_space() {
    let f = Fixtures::new();
    let path = f.0.join("object with space.obj");
    let original = fixture();
    export_scene(&original, &path).unwrap();
    let restored = import_scene(&path).unwrap();
    assert_eq!(restored.triangle_count(), 1);
    assert!(restored
        .bounds()
        .unwrap()
        .unwrap()
        .max
        .abs_diff_eq(original.bounds().unwrap().unwrap().max, 1e-5));
    let p = &restored.parts[0];
    assert_eq!(p.mesh.uvs.len(), 3);
    assert_eq!(p.mesh.normals, vec![Vec3::Y; 3]);
    assert_eq!(p.material.base_color, original.parts[1].material.base_color);
}

#[test]
fn binary_stl_checks_watertightness_before_writing() {
    let f = Fixtures::new();
    let path = f.0.join("solid.stl");
    fs::write(&path, b"keep existing").unwrap();
    let mut original = fixture();
    assert!(export_scene(&original, &path)
        .unwrap_err()
        .to_string()
        .contains("watertight"));
    assert_eq!(fs::read(&path).unwrap(), b"keep existing");
    original.parts[1].mesh = Mesh {
        positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
        faces: vec![vec![0, 2, 1], vec![0, 1, 3], vec![0, 3, 2], vec![1, 2, 3]],
        ..Mesh::default()
    };
    forge_io::preflight_stl(&original).unwrap();
    export_scene(&original, &path).unwrap();
    assert_eq!(fs::metadata(&path).unwrap().len(), 84 + 50 * 4);
    let restored = import_scene(&path).unwrap();
    assert_eq!(restored.triangle_count(), 4);
    assert!(restored
        .bounds()
        .unwrap()
        .unwrap()
        .max
        .abs_diff_eq(original.bounds().unwrap().unwrap().max, 1e-5));
    let mut duplicate = original.parts[1].clone();
    duplicate.id = "duplicate".into();
    original.parts.push(duplicate);
    assert!(forge_io::preflight_stl(&original)
        .unwrap_err()
        .to_string()
        .contains("non-manifold"));
}

#[test]
fn sculpt_roundtrip_uses_real_baked_geometry_colors_and_joint_metadata() {
    use forge_core::{JointKind, KinematicJoint, SculptDocument, SculptLayer, SculptState};
    let f = Fixtures::new();
    let mut doc = SculptDocument {
        scene: fixture(),
        ..SculptDocument::default()
    };
    doc.scene.parts[1].material.base_color[3] = 1.0;
    doc.sculpt.insert(
        "plate".into(),
        SculptState {
            reference: doc.scene.parts[1].mesh.clone(),
            layers: vec![SculptLayer {
                name: "Uneven edge".into(),
                weight: 0.75,
                muted: false,
                deltas: vec![Vec3::ZERO, Vec3::Y * 0.25, Vec3::ZERO],
            }],
            ..SculptState::default()
        },
    );
    doc.joints.insert(
        "hinge".into(),
        KinematicJoint {
            id: "hinge".into(),
            kind: JointKind::Revolute,
            parent: "group".into(),
            child: "plate".into(),
            parent_socket: "anchor".into(),
            child_socket: "rail".into(),
            axis: Vec3::Y,
            min_degrees: 0.0,
            max_degrees: 30.0,
            angles_degrees: Vec3::ZERO,
        },
    );
    for ext in ["glb", "gltf", "json"] {
        let path = f.0.join(format!("sculpt.{ext}"));
        forge_io::export_document(&doc, &path).unwrap();
        let read = forge_io::import_document(&path).unwrap();
        assert_eq!(read.sculpt, doc.sculpt);
        assert_eq!(read.joints, doc.joints);
        let plate = read.scene.part("plate").unwrap();
        assert_eq!(plate.parent.as_deref(), Some("group"));
        assert_eq!(plate.mesh.positions[1], Vec3::new(0.0, 0.1875, 1.0));
        if ext != "json" {
            let bytes = fs::read(&path).unwrap();
            let parsed = gltf::Gltf::from_slice(&bytes).unwrap();
            let mat = parsed.meshes().next().unwrap();
            assert!(mat
                .primitives()
                .next()
                .unwrap()
                .attributes()
                .any(|(attr, accessor)| attr == gltf::Semantic::Colors(0)
                    && accessor.normalized()
                    && accessor.count() == 3));
            if let Ok(dir) = std::env::var("FORGE_IO_QA_DIR") {
                forge_io::export_document(
                    &doc,
                    &PathBuf::from(dir).join(format!("forge-io-strict.{ext}")),
                )
                .unwrap();
            }
        }
    }
}

#[test]
fn rejects_escape_and_out_of_range_indices() {
    let f = Fixtures::new();
    let path = f.0.join("malformed.obj");
    fs::write(&path, "v 0 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 8\n").unwrap();
    assert!(import_scene(&path).is_err());
    fs::write(
        &path,
        "mtllib ../outside.mtl\nv 0 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\n",
    )
    .unwrap();
    assert!(import_scene(&path)
        .unwrap_err()
        .to_string()
        .contains("escapes"));
}

#[test]
fn triangulates_concave_obj_outline() {
    let f = Fixtures::new();
    let path = f.0.join("outline.obj");
    fs::write(
        &path,
        "v 0 0 0\nv 2 0 0\nv 2 2 0\nv 1 1 0\nv 0 2 0\nf -5 -4 -3 -2 -1\n",
    )
    .unwrap();
    let model = import_scene(&path).unwrap();
    let mesh = &model.parts[0].mesh;
    assert_eq!(mesh.faces.len(), 3);
    let area: f32 = mesh
        .triangles()
        .map(|f| {
            let p = f.map(|i| mesh.positions[i as usize]);
            (p[1] - p[0]).cross(p[2] - p[0]).z * 0.5
        })
        .sum();
    assert!((area - 3.0).abs() < 1e-6);
}

#[test]
fn rig_export_reconstructs_transformed_bind_and_animates_local_joints() {
    use forge_core::{Bone, Mat4, RigClip, RigDocument, RigFrame, Skeleton, VertexSkinWeights};
    let f = Fixtures::new();
    let path = f.0.join("weighted.glb");
    let bind = Transform {
        translation: Vec3::new(0.2, 0.4, -0.3),
        rotation: Quat::from_rotation_z(0.2),
        ..Default::default()
    };
    let jaw_turn = Quat::from_rotation_x(24f32.to_radians());
    let r = RigDocument {
        scene: fixture(),
        skeleton: Skeleton {
            bones: vec![
                Bone {
                    name: "root".into(),
                    parent: None,
                    bind: Transform {
                        translation: Vec3::Y,
                        ..Default::default()
                    },
                    limits: None,
                },
                Bone {
                    name: "jaw".into(),
                    parent: Some(0),
                    bind,
                    limits: None,
                },
            ],
        },
        skins: [(
            "plate".into(),
            vec![
                VertexSkinWeights::rigid(1),
                VertexSkinWeights {
                    joints: [0, 1, 1, 100],
                    weights: [0.2, 0.4, 0.4, 0.0],
                },
                VertexSkinWeights::rigid(0),
            ],
        )]
        .into(),
        clips: vec![RigClip {
            name: "idle_and_scan".into(),
            frames: vec![
                RigFrame {
                    time_seconds: 0.0,
                    pose: Default::default(),
                },
                RigFrame {
                    time_seconds: 1.0,
                    pose: [("jaw".into(), jaw_turn)].into(),
                },
                RigFrame {
                    time_seconds: 2.0,
                    pose: Default::default(),
                },
            ],
        }],
    };
    forge_io::export_rig(&r, &path).unwrap();
    if let Some(validation_glb) = std::env::var_os("FORGE_RIG_TEST_VALIDATOR_OUTPUT") {
        fs::copy(&path, validation_glb).unwrap();
    }
    let parsed = gltf::Gltf::open(&path).unwrap();
    let blob = parsed.blob.as_deref().unwrap();
    let skin = parsed.skins().next().unwrap();
    assert_eq!(skin.skeleton().unwrap().name(), Some("root"));
    assert_eq!(
        skin.joints().map(|j| j.name().unwrap()).collect::<Vec<_>>(),
        ["root", "jaw"]
    );
    let matrices: Vec<_> = skin
        .reader(|_| Some(blob))
        .read_inverse_bind_matrices()
        .unwrap()
        .map(|m| Mat4::from_cols_array_2d(&m))
        .collect();
    for (w, inv) in r
        .skeleton
        .world_bind_matrices()
        .unwrap()
        .into_iter()
        .zip(matrices)
    {
        assert!((w * inv).abs_diff_eq(Mat4::IDENTITY, 1e-5));
    }
    let root_mesh = parsed
        .default_scene()
        .unwrap()
        .nodes()
        .find(|n| n.skin().is_some())
        .unwrap();
    assert_eq!(
        root_mesh.transform().matrix(),
        Mat4::IDENTITY.to_cols_array_2d()
    );
    let primitive = root_mesh.mesh().unwrap().primitives().next().unwrap();
    let reader = primitive.reader(|_| Some(blob));
    let joint_rows: Vec<_> = reader.read_joints(0).unwrap().into_u16().collect();
    let weight_rows: Vec<_> = reader.read_weights(0).unwrap().into_f32().collect();
    assert_eq!(joint_rows[1], [1, 0, 0, 0]);
    assert!((weight_rows[1][0] - 0.8).abs() < 1e-7);
    assert!((weight_rows[1][1] - 0.2).abs() < 1e-7);
    assert_ne!(weight_rows[1], weight_rows[0]);
    assert!(weight_rows
        .iter()
        .all(|r| (r.iter().sum::<f32>() - 1.0).abs() < 1e-7));
    let world = r.scene.world_matrix("plate").unwrap();
    for (got, original) in reader
        .read_positions()
        .unwrap()
        .zip(&r.scene.part("plate").unwrap().mesh.positions)
    {
        assert!(Vec3::from_array(got).abs_diff_eq(world.transform_point3(*original), 1e-6));
    }
    let clip = parsed.animations().next().unwrap();
    assert_eq!(clip.name(), Some("idle_and_scan"));
    let jaw_channel = clip.channels().next().unwrap();
    assert_eq!(jaw_channel.target().node().name(), Some("jaw"));
    let reader = jaw_channel.reader(|_| Some(blob));
    assert_eq!(
        reader.read_inputs().unwrap().collect::<Vec<_>>(),
        [0.0, 1.0, 2.0]
    );
    let gltf::animation::util::ReadOutputs::Rotations(rotations) = reader.read_outputs().unwrap()
    else {
        panic!("animation used wrong channel");
    };
    let keys: Vec<_> = rotations.into_f32().map(Quat::from_array).collect();
    assert!(keys[1].abs_diff_eq(bind.rotation * jaw_turn, 1e-6));
    assert!(keys[2].abs_diff_eq(keys[0], 1e-6));

    // Invalid active indices and malformed times must fail before touching the file.
    let original = fs::read(&path).unwrap();
    let mut invalid = r.clone();
    invalid.skins.get_mut("plate").unwrap()[0].joints[0] = 2;
    assert!(forge_io::export_rig(&invalid, &path).is_err());
    invalid = r;
    invalid.clips[0].frames[1].time_seconds = 0.0;
    assert!(forge_io::export_rig(&invalid, &path).is_err());
    assert_eq!(fs::read(&path).unwrap(), original);
}

#[test]
fn baked_glb_embeds_srgb_and_linear_pngs_with_exact_orm_and_tangent_handedness() {
    use forge_core::{BakedPbr, UvAtlas};
    fn read_png(doc: &gltf::Gltf, image: gltf::Image<'_>) -> (Vec<u8>, bool) {
        let gltf::image::Source::View { view, mime_type } = image.source() else {
            panic!("image not embedded");
        };
        assert_eq!(mime_type, "image/png");
        assert!(view.offset().is_multiple_of(4));
        let blob = doc.blob.as_ref().unwrap();
        let bytes = &blob[view.offset()..view.offset() + view.length()];
        let mut png = png::Decoder::new(std::io::Cursor::new(bytes))
            .read_info()
            .unwrap();
        let tagged = png.info().srgb.is_some();
        let mut decoded = vec![0; png.output_buffer_size().unwrap()];
        let data = png.next_frame(&mut decoded).unwrap();
        assert_eq!((data.width, data.height), (2, 2));
        (decoded, tagged)
    }

    let f = Fixtures::new();
    let dest = f.0.join("textured.glb");
    let atlas = UvAtlas {
        mesh: Mesh {
            positions: vec![
                Vec3::ZERO,
                Vec3::X,
                Vec3::Y,
                Vec3::X,
                Vec3::new(2.0, 0.0, 0.0),
                Vec3::new(1.0, 1.0, 0.0),
            ],
            faces: vec![vec![0, 1, 2], vec![3, 4, 5]],
            normals: vec![Vec3::Z; 6],
            uvs: vec![
                Vec2::ZERO,
                Vec2::new(0.4, 0.0),
                Vec2::new(0.0, 0.4),
                Vec2::new(0.9, 0.9),
                Vec2::new(0.6, 0.9),
                Vec2::new(0.9, 1.0),
            ],
        },
        width: 2,
        height: 2,
        ..Default::default()
    };
    let material = Material {
        base_color: [0.14, 0.23, 0.29, 0.8],
        roughness: 0.5,
        metallic: 0.45,
        ..Material::default()
    };
    let baked = BakedPbr {
        width: 2,
        height: 2,
        base_color: [
            43, 63, 71, 204, 53, 73, 81, 204, 28, 33, 41, 204, 55, 45, 54, 204,
        ]
        .to_vec(),
        normal: [128, 128, 255, 255].repeat(4),
        metallic_roughness: [12, 66, 211, 255].repeat(4),
        ao: [201, 225, 225, 255].repeat(4),
        curvature: [96, 96, 96, 255].repeat(4),
        ..Default::default()
    };
    forge_io::export_baked_pbr_glb(&atlas, &material, &baked, &dest).unwrap();
    if let Some(out) = std::env::var_os("FORGE_BAKED_TEST_VALIDATOR_OUTPUT") {
        fs::copy(&dest, out).unwrap();
    }
    let doc = gltf::Gltf::open(&dest).unwrap();
    let material = doc.materials().next().unwrap();
    let pbr = material.pbr_metallic_roughness();
    assert_eq!(pbr.base_color_factor(), [1.0; 4]);
    assert_eq!(pbr.metallic_factor(), 1.0);
    assert_eq!(pbr.roughness_factor(), 1.0);
    assert_eq!(material.alpha_mode(), gltf::material::AlphaMode::Blend);
    assert_eq!(doc.images().count(), 4);
    assert_eq!(doc.textures().count(), 3);
    let ism = |image| read_png(&doc, image);
    assert_eq!(
        ism(pbr.base_color_texture().unwrap().texture().source()),
        (baked.base_color.clone(), true)
    );
    let mr = pbr.metallic_roughness_texture().unwrap().texture();
    assert_eq!(
        material.occlusion_texture().unwrap().texture().index(),
        mr.index()
    );
    assert_eq!(ism(mr.source()), ([201, 66, 211, 255].repeat(4), false));
    assert_eq!(
        ism(material.normal_texture().unwrap().texture().source()),
        (baked.normal.clone(), false)
    );
    let curvature = doc
        .images()
        .find(|i| i.name() == Some("Curvature"))
        .unwrap();
    assert_eq!(ism(curvature), (baked.curvature.clone(), false));
    let primitive = doc.meshes().next().unwrap().primitives().next().unwrap();
    assert!(primitive.get(&gltf::Semantic::Colors(0)).is_none());
    let reader = primitive.reader(|_| doc.blob.as_deref());
    assert_eq!(
        reader
            .read_tex_coords(0)
            .unwrap()
            .into_f32()
            .collect::<Vec<_>>(),
        atlas
            .mesh
            .uvs
            .iter()
            .map(|uv| uv.to_array())
            .collect::<Vec<_>>()
    );
    let t: Vec<_> = reader.read_tangents().unwrap().collect();
    for (index, [x, y, z, w]) in t.into_iter().enumerate() {
        let sign = if index < 3 { 1.0 } else { -1.0 };
        assert!(Vec3::new(x, y, z).abs_diff_eq(Vec3::X * sign, 1e-6));
        assert_eq!(w, sign);
    }

    let snapshot = fs::read(&dest).unwrap();
    let mut invalid = baked.clone();
    invalid.normal.pop();
    assert!(forge_io::export_baked_pbr_glb(&atlas, &Material::default(), &invalid, &dest).is_err());
    assert_eq!(fs::read(&dest).unwrap(), snapshot);

    let mut partial = baked;
    partial.normal.clear();
    partial.base_color.clear();
    partial.curvature.clear();
    partial.metallic_roughness.clear();
    let dir_png = f.0.join("ao.png");
    forge_io::write_baked_png(&dir_png, 2, 2, &partial.ao, false).unwrap();
    assert_eq!(&fs::read(dir_png).unwrap()[..8], b"\x89PNG\r\n\x1a\n");
    forge_io::export_baked_pbr_glb(&atlas, &Material::default(), &partial, &dest).unwrap();
    let doc = gltf::Gltf::open(&dest).unwrap();
    let mat = doc.materials().next().unwrap();
    assert!(mat.normal_texture().is_none());
    assert!(mat.pbr_metallic_roughness().base_color_texture().is_none());
    assert!(mat
        .pbr_metallic_roughness()
        .metallic_roughness_texture()
        .is_none());
    assert_eq!(
        read_png(&doc, mat.occlusion_texture().unwrap().texture().source()).0,
        partial.ao
    );
}

#[test]
fn textured_rig_roundtrip_decodes_exact_embedded_maps_materials_and_animated_pose() {
    use forge_core::{
        BakedPbr, Bone, RigClip, RigDocument, RigFrame, Skeleton, UvAtlas, VertexSkinWeights,
    };
    let triangle = |x| Mesh {
        positions: vec![
            Vec3::new(x, 0., 0.),
            Vec3::new(x + 1., 0., 0.),
            Vec3::new(x, 1., 0.),
        ],
        faces: vec![vec![0, 1, 2]],
        normals: vec![Vec3::Z; 3],
        uvs: vec![],
    };
    let (head, stand) = (triangle(0.), triangle(2.));
    let rotation = Quat::from_rotation_z(0.5);
    let rig = RigDocument {
        scene: Scene {
            name: "textured rig test".into(),
            parts: vec![
                Part {
                    id: "head-part".into(),
                    mesh: head.clone(),
                    ..Default::default()
                },
                Part {
                    id: "stand".into(),
                    mesh: stand.clone(),
                    ..Default::default()
                },
            ],
            ..Default::default()
        },
        skeleton: Skeleton {
            bones: vec![
                Bone {
                    name: "root".into(),
                    parent: None,
                    bind: Transform::default(),
                    limits: None,
                },
                Bone {
                    name: "head".into(),
                    parent: Some(0),
                    bind: Transform::default(),
                    limits: None,
                },
            ],
        },
        skins: [("head-part".into(), vec![VertexSkinWeights::rigid(1); 3])].into(),
        clips: vec![RigClip {
            name: "idle_and_scan".into(),
            frames: vec![
                RigFrame {
                    time_seconds: 0.,
                    pose: Default::default(),
                },
                RigFrame {
                    time_seconds: 1.65,
                    pose: [("head".into(), rotation)].into(),
                },
                RigFrame {
                    time_seconds: 3.3,
                    pose: Default::default(),
                },
            ],
        }],
    };
    let atlas = UvAtlas {
        mesh: Mesh {
            positions: head.positions.into_iter().chain(stand.positions).collect(),
            faces: vec![vec![0, 1, 2], vec![3, 4, 5]],
            normals: vec![Vec3::Z; 6],
            uvs: vec![
                Vec2::ZERO,
                Vec2::new(0.4, 0.0),
                Vec2::new(0.0, 0.4),
                Vec2::new(0.55, 0.55),
                Vec2::new(0.85, 0.55),
                Vec2::new(0.55, 0.85),
            ],
        },
        source_vertices: (0..6).collect(),
        width: 2,
        height: 2,
        ..Default::default()
    };
    let mats = [
        Material {
            name: "Lens".into(),
            emissive: [0.8, 0.25, 0.01],
            ..Default::default()
        },
        Material {
            name: "Stand".into(),
            ..Default::default()
        },
    ];
    let baked = BakedPbr {
        width: 2,
        height: 2,
        base_color: [60, 80, 104, 255].repeat(4),
        normal: [130, 125, 255, 255].repeat(4),
        metallic_roughness: [18, 122, 188, 255].repeat(4),
        ao: [201, 201, 201, 255].repeat(4),
        curvature: [124, 124, 124, 255].repeat(4),
        ..Default::default()
    };
    let tmp = Fixtures::new();
    let f = tmp.0.join("textured-rig.glb");
    forge_io::export_baked_rig_glb(&atlas, &rig, &mats, &[0, 1], &baked, &f).unwrap();
    live_projection_checks(&f);
    if let Some(out) = std::env::var_os("FORGE_TEXTURED_RIG_TEST_OUTPUT") {
        fs::copy(&f, out).unwrap();
    }
    let bytes = fs::read(f).unwrap();
    let doc = gltf::Gltf::from_slice(&bytes).unwrap();
    assert_eq!(doc.skins().next().unwrap().joints().count(), 2);
    assert_eq!(
        doc.animations().next().unwrap().name(),
        Some("idle_and_scan")
    );
    assert_eq!(doc.images().count(), 4);
    assert_eq!(doc.materials().count(), 2);
    let decoded = forge_io::decode_textured_glb(&bytes).unwrap();
    assert_eq!(decoded.pose.unwrap().time_seconds, 1.65);
    assert_eq!(decoded.baked.base_color, baked.base_color);
    assert_eq!(decoded.baked.ao, baked.ao);
    assert_eq!(decoded.baked.normal, baked.normal);
    assert_eq!(
        decoded.baked.metallic_roughness,
        [201, 122, 188, 255].repeat(4)
    );
    let lens = &decoded.scene.parts[0];
    let base = &decoded.scene.parts[1];
    assert_eq!(lens.material.emissive, mats[0].emissive);
    assert_eq!(base.material.emissive, [0.; 3]);
    assert_eq!(lens.material.base_color, [1.; 4]);
    assert!(lens.mesh.positions[1].abs_diff_eq(rotation * Vec3::X, 1e-5));
    assert_eq!(base.mesh.positions[0], Vec3::new(2., 0., 0.));
    let t = decoded.tangents[0][1];
    assert!(Vec3::from_array([t[0], t[1], t[2]]).abs_diff_eq(rotation * Vec3::X, 1e-5));
    assert!(forge_io::decode_textured_glb(&bytes[..24]).is_err());

    use forge_core::{
        AnimationCurve, AnimationCurveBinding, AnimationCurveChannel, AuthoredCurveClip, Axis3,
        CurveInterpolation, CurveKey, CurveModifier, PaintLayer3D,
    };
    let mut archive = forge_io::decode_animated_glb(&bytes).unwrap();
    assert_eq!(archive.clips()[0].key_count, 3);
    let (_, imported_rig) = archive.scene_and_rig().unwrap();
    let imported_rig = imported_rig.unwrap();
    assert_eq!(imported_rig.skeleton.bones.len(), 2);
    assert_eq!(
        imported_rig.skins.values().next().unwrap(),
        &vec![VertexSkinWeights::rigid(1); 3]
    );
    let key = |time_s, value, interpolation| CurveKey {
        time_s,
        value,
        interpolation,
        in_handle: None,
        out_handle: None,
    };
    let clip = AuthoredCurveClip {
        name: "painted_approach".into(),
        duration_s: 2.,
        bindings: vec![
            AnimationCurveBinding {
                target: "head".into(),
                channel: AnimationCurveChannel::Rotation { axis: Axis3::Z },
                curve: AnimationCurve {
                    keys: vec![
                        key(0., 0., CurveInterpolation::Bezier),
                        key(1., 0.5, CurveInterpolation::Bezier),
                        key(2., 0., CurveInterpolation::Bezier),
                    ],
                    modifiers: vec![CurveModifier::Noise {
                        amplitude: 0.002,
                        frequency_hz: 1.,
                        seed: 17,
                    }],
                },
            },
            AnimationCurveBinding {
                target: "head".into(),
                channel: AnimationCurveChannel::Translation { axis: Axis3::Y },
                curve: AnimationCurve {
                    keys: vec![
                        key(0., 0., CurveInterpolation::Stepped),
                        key(1., 1., CurveInterpolation::Stepped),
                        key(2., 0., CurveInterpolation::Stepped),
                    ],
                    modifiers: vec![],
                },
            },
        ],
    };
    archive.add_authored_clip(clip.clone()).unwrap();
    assert!(archive.add_authored_clip(clip.clone()).is_err());
    let paint = forge_io::PaintLayerImage {
        layer: PaintLayer3D {
            id: "highlight".into(),
            ..PaintLayer3D::default()
        },
        rgba: [210, 93, 63, 247].repeat(4),
    };
    let base = baked.base_color.clone();
    let editable = forge_io::EditablePaint {
        width: 2,
        height: 2,
        base_rgba: base.clone(),
        layers: vec![paint.clone()],
    };
    let composited = forge_io::composite_paint_layers(&editable, None).unwrap();
    assert_eq!(
        forge_io::composite_paint_layers(&editable, Some(&[false])).unwrap(),
        base
    );
    assert_ne!(&composited, &base);
    let mut painted = baked.clone();
    painted.base_color = composited;
    archive
        .set_paint_layers(base, vec![paint], &painted)
        .unwrap();
    let stage6 = tmp.0.join("textured-animated-painted.glb");
    forge_io::export_animated_glb(&archive, &stage6).unwrap();
    let reopened = forge_io::import_animated_glb(&stage6).unwrap();
    assert_eq!(reopened.authored_curves(), &[clip]);
    assert_eq!(reopened.paint_layers().unwrap().unwrap(), editable);
    assert_eq!(reopened.joint_count(), 2);
    let posed = |t| {
        reopened
            .render_frame(Some(&forge_io::TexturedPbrPose {
                clip: "painted_approach".into(),
                time_seconds: t,
            }))
            .unwrap()
    };
    assert!(posed(0.99).scene.parts[0].mesh.positions[0].length() < 1e-4);
    let current = posed(1.);
    assert!(current.scene.parts[0].mesh.positions[0].abs_diff_eq(Vec3::Y, 1e-4));
    assert_eq!(current.baked.base_color, painted.base_color);
    assert_eq!(current.baked.ao, baked.ao);
    assert_eq!(current.baked.normal, baked.normal);
    assert_eq!(current.baked.curvature, baked.curvature);
    let stock = gltf::Gltf::open(&stage6).unwrap();
    let track = stock
        .animations()
        .find(|a| a.name() == Some("painted_approach"))
        .unwrap();
    assert!(track
        .samplers()
        .any(|s| s.interpolation() == gltf::animation::Interpolation::Step));
    assert!(track
        .samplers()
        .any(|s| s.interpolation() == gltf::animation::Interpolation::Linear));
    if let Some(out) = std::env::var_os("FORGE_STAGE6_TEST_OUTPUT") {
        fs::copy(&stage6, out).unwrap();
    }
}

// Exercise actual skinning, pixel edits and atomicity on the tiny embedded rig fixture.
fn live_projection_checks(path: &std::path::Path) {
    use forge_core::{
        HumanOverride, LiveBoneId, LiveLayerId, LiveLockId, LiveRevision, LiveSceneId,
        LiveSceneSyncDelta, PaintRect, PinnedBonePose, ProtectedPaintMask, SyncEdit, SyncOrigin::*,
    };
    let mut asset = forge_io::LiveAsset::open(path).unwrap();
    assert_eq!(asset.bone_count(), 2);
    assert_eq!(asset.atlas_size(), Some([2, 2]));
    let packet = |n, origin, edit| LiveSceneSyncDelta {
        scene: LiveSceneId(1),
        base: LiveRevision(n),
        revision: LiveRevision(n + 1),
        origin,
        edit,
    };
    let bone = LiveBoneId(1);
    let pose = Transform {
        rotation: Quat::from_rotation_z(-0.2),
        ..Default::default()
    };
    let pin = packet(
        0,
        StudioViewport,
        SyncEdit::Protect {
            value: HumanOverride::PinnedBonePose(PinnedBonePose {
                lock: LiveLockId(1),
                bone,
                pose,
            }),
        },
    );
    let before = asset.scene().parts[0].mesh.positions.clone();
    assert!(asset.apply(AiCore, &pin).is_err());
    asset.apply(StudioViewport, &pin).unwrap();
    assert_ne!(asset.scene().parts[0].mesh.positions, before);
    asset.scrub(0, 0.3).unwrap();
    assert_eq!(asset.local_pose(bone).unwrap(), pose);
    assert!(asset.bone_world(bone).unwrap().is_finite());
    assert!(asset
        .apply(AiCore, &packet(1, AiCore, SyncEdit::SetBone { bone, pose }))
        .is_err());
    let layer = LiveLayerId(0);
    let rect = PaintRect {
        min: [0; 2],
        max: [1; 2],
    };
    asset
        .apply(
            StudioViewport,
            &packet(
                1,
                StudioViewport,
                SyncEdit::Protect {
                    value: HumanOverride::ProtectedPaintMask(ProtectedPaintMask {
                        lock: LiveLockId(2),
                        layer,
                        rect,
                    }),
                },
            ),
        )
        .unwrap();
    let paint = |r| {
        packet(
            2,
            AiCore,
            SyncEdit::Paint {
                layer,
                rect: r,
                linear_rgba: [1., 0., 0., 1.],
            },
        )
    };
    let old = asset.atlas().unwrap();
    assert!(asset.apply(AiCore, &paint(rect)).is_err());
    assert!(asset
        .apply(
            AiCore,
            &paint(PaintRect {
                min: [1; 2],
                max: [3; 2]
            })
        )
        .is_err());
    assert_eq!(asset.state().revision(), LiveRevision(2));
    asset
        .apply(
            AiCore,
            &paint(PaintRect {
                min: [1; 2],
                max: [2; 2],
            }),
        )
        .unwrap();
    let map = asset.atlas().unwrap();
    assert_eq!(&old.base_color[..12], &map.base_color[..12]);
    assert_eq!(&map.base_color[12..], &[255, 0, 0, 255]);
    asset
        .apply(
            StudioViewport,
            &packet(
                3,
                StudioViewport,
                SyncEdit::Unlock {
                    lock: LiveLockId(1),
                },
            ),
        )
        .unwrap();
    assert_ne!(asset.local_pose(bone).unwrap(), pose);
}

#[test]
fn declarative_punctual_lights_decals_and_graph_bake_to_standard_glb() {
    use forge_core::{
        DecalFace, DecalPattern, LightKind, SceneLight, ShaderGraphBinding, SurfaceDecal,
    };
    let mut s = fixture();
    s.decals.push(SurfaceDecal {
        target: "plate".into(),
        face: DecalFace::PosY,
        pattern: Some(DecalPattern::Rings),
        color: [1., 0., 0., 1.],
        ..Default::default()
    });
    s.shader_bindings.push(ShaderGraphBinding {
        part: Some("plate".into()),
        material: None,
        graph: forge_render::stage7::gauntlet_graph(),
    });
    for kind in [LightKind::Point, LightKind::Spot, LightKind::Directional] {
        s.lights.push(SceneLight {
            kind,
            name: format!("{kind:?}"),
            ..Default::default()
        });
    }
    let f = Fixtures::new();
    let p = f.0.join("stage8.glb");
    export_scene(&s, &p).unwrap();
    let raw = fs::read(&p).unwrap();
    let parsed = gltf::Gltf::from_slice(&raw).unwrap();
    let len = u32::from_le_bytes(raw[12..16].try_into().unwrap()) as usize;
    let doc: serde_json::Value = serde_json::from_slice(&raw[20..20 + len]).unwrap();
    let lights = &doc["extensions"]["KHR_lights_punctual"]["lights"];
    assert_eq!(lights[0]["type"], "point");
    assert_eq!(lights[1]["type"], "spot");
    assert_eq!(lights[2]["type"], "directional");
    assert_eq!(
        doc["nodes"][4]["extensions"]["KHR_lights_punctual"]["light"],
        2
    );
    let mat = &doc["materials"][0];
    assert!(
        mat["extensions"]["KHR_materials_emissive_strength"]["emissiveStrength"]
            .as_f64()
            .unwrap()
            > 1.
    );
    assert_eq!(mat["pbrMetallicRoughness"]["baseColorTexture"]["index"], 0);
    assert_eq!(
        mat["pbrMetallicRoughness"]["metallicRoughnessTexture"]["index"],
        1
    );
    let view = &doc["bufferViews"][doc["images"][0]["bufferView"].as_u64().unwrap() as usize];
    let off = view["byteOffset"].as_u64().unwrap() as usize;
    let len = view["byteLength"].as_u64().unwrap() as usize;
    let img = forge_core::DecalImage::from_png(&parsed.blob.unwrap()[off..off + len]).unwrap();
    assert!(img
        .rgba
        .as_chunks::<4>()
        .0
        .iter()
        .any(|p| p[0] > 250 && p[1] < 5 && p[2] < 5));
    assert!(img.rgba.as_chunks::<4>().0.iter().any(|p| p[1] > 15));
}

#[test]
fn perspective_and_punctual_roundtrip_keeps_optics_separate_from_mesh_parts() {
    use forge_core::{ContactRole, LightKind, SceneCamera, SceneEnvironment, SceneLight};
    let mut s = fixture();
    s.parts[1].contact_role = ContactRole::SurfaceAttached;
    s.parts[1].surface_attached = true;
    s.environment = Some(SceneEnvironment {
        fog_base_height: 2.,
        fog_height_falloff: 0.8,
        fog_density: 0.15,
        hdri_path: Some("private/never-copy.hdr".into()),
        ..Default::default()
    });
    for (name, position) in [
        ("rooftop", Vec3::new(0., 6., 0.)),
        ("street", Vec3::new(1., 2., 4.)),
    ] {
        s.cameras.push(SceneCamera {
            name: name.into(),
            position,
            target: Vec3::ZERO,
            fov_deg: 39.,
            focal_distance: Some(3.75),
            aperture: Some(0.035),
        });
    }
    s.lights.push(SceneLight {
        name: "shop".into(),
        kind: LightKind::Spot,
        position: Vec3::new(1., 2., 3.),
        direction: Vec3::new(0.2, -0.8, 0.1),
        radius: 0.15,
        soft_shadows: false,
        color: [1.2, 0.4, 0.1],
        intensity: 2.,
        range: 8.,
        ..Default::default()
    });
    let files = Fixtures::new();
    for ext in ["glb", "gltf"] {
        let path = files.0.join(format!("view.{ext}"));
        export_scene(&s, &path).unwrap();
        let raw = fs::read(&path).unwrap();
        assert!(!String::from_utf8_lossy(&raw).contains("never-copy.hdr"));
        let parsed = gltf::Gltf::from_slice(&raw).unwrap();
        assert_eq!(parsed.cameras().count(), 2);
        assert_eq!(parsed.nodes().filter(|n| n.camera().is_some()).count(), 2);
        let view = import_scene(&path).unwrap();
        assert_eq!(view.parts.len(), s.parts.len());
        assert_eq!(view.parts[1].contact_role, ContactRole::SurfaceAttached);
        assert!(view.parts[1].surface_attached);
        let env = view.environment.as_ref().unwrap();
        assert!(env.hdri_path.is_none());
        assert_eq!(env.fog_height_falloff, 0.8);
        for (c, o) in view.cameras.iter().zip(&s.cameras) {
            assert_eq!(c.name, o.name);
            assert!(c.target.distance(o.target) < 1e-5 && c.position.distance(o.position) < 1e-5);
            assert!((c.fov_deg - o.fov_deg).abs() < 1e-5);
            assert_eq!(c.aperture, o.aperture);
            assert_eq!(c.focal_distance, o.focal_distance);
        }
        assert_eq!(view.cameras.len(), 2);
        assert_eq!(view.lights.len(), 1);
        let lamp = &view.lights[0];
        assert_eq!(lamp.kind, LightKind::Spot);
        assert!(lamp.direction.distance(s.lights[0].direction.normalize()) < 1e-5);
        assert_eq!(lamp.radius, 0.15);
        assert!(!lamp.soft_shadows);
        for k in 0..3 {
            assert!(
                (lamp.intensity * lamp.color[k] - s.lights[0].intensity * s.lights[0].color[k])
                    .abs()
                    < 1e-5
            );
        }
        let path2 = files.0.join(format!("copy.{ext}"));
        export_scene(&view, &path2).unwrap();
        let scene = import_scene(&path2).unwrap();
        assert_eq!(scene.parts.len(), s.parts.len());
        assert_eq!(scene.lights.len(), 1);
        assert_eq!(scene.cameras.len(), 2);
    }
}

#[test]
fn parent_transforms_and_instanced_cameras_import_without_resolving_hdr_paths() {
    let files = Fixtures::new();
    let path = files.0.join("instanced.gltf");
    let doc = serde_json::json!({
        "asset":{"version":"2.0"},"scene":0,
        "scenes":[{"nodes":[0],"extras":{"forge_environment":{"hdri_path":"../../private/untrusted.hdr","exposure":1.5}}}],
        "cameras":[{"type":"perspective","name":"hero","perspective":{"yfov":1.1,"znear":0.01}}],
        "nodes":[{"translation":[0,2,0],"rotation":[0,1,0,0],"children":[1,2]},
                 {"translation":[1,0,-1],"camera":0},{"translation":[0,0,2],"camera":0}]
    });
    fs::write(&path, serde_json::to_vec(&doc).unwrap()).unwrap();
    let s = import_scene(&path).unwrap();
    assert_eq!(s.parts.len(), 1);
    assert_eq!(s.cameras.len(), 2);
    assert_ne!(s.cameras[0].name, s.cameras[1].name);
    assert_eq!(s.cameras[0].position, Vec3::new(-1., 2., 1.));
    assert_eq!(s.cameras[0].target, Vec3::new(-1., 2., 2.));
    assert!(s.environment.unwrap().hdri_path.is_none());
}
