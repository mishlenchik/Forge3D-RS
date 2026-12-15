//! Deterministic visible-surface rasterization, dynamic deferred WGSL and
//! independently selectable Rust fallback. Camera is on +X; world is Y-up.
mod graph;
mod video;
mod viewport;
pub use crate::paint::{paint_studio, LayerFx, Stencil};
use forge_core::*;
pub use graph::*;
pub use video::export_video;
pub use viewport::{gauntlet_rgb, render_gauntlet_textured_frame, render_sketch3d, Shot};

/// Procedural pearlescence over authored pigment (linear color).
pub fn gauntlet_graph() -> ShaderNodeGraph {
    use ShaderNode::*;
    let scalar = |i| ScalarSocket::Node(ShaderNodeId(i));
    ShaderNodeGraph {
        nodes: vec![
            Noise {
                scale: 72.,
                octaves: 3,
                seed: 11,
            },
            Voronoi {
                scale: 86.,
                jitter: 0.86,
                seed: 27,
            },
            CurvaturePointiness { gain: 1.25 },
            ColorRamp {
                factor: scalar(1),
                stops: vec![
                    RampStop {
                        at: 0.,
                        linear_rgb: [0.50, 0.59, 0.7],
                    },
                    RampStop {
                        at: 0.48,
                        linear_rgb: [0.80, 0.9, 1.],
                    },
                    RampStop {
                        at: 0.71,
                        linear_rgb: [1., 1., 1.],
                    },
                ],
            },
            PrincipledBSDF {
                base_color: ColorSocket::Node(ShaderNodeId(3)),
                roughness: scalar(0),
                metallic: ScalarSocket::Constant(0.31),
                subsurface: SubsurfaceScattering {
                    weight: scalar(2),
                    radius_m: [0.003, 0.0012, 0.0007],
                },
                transmission: Transmission {
                    weight: ScalarSocket::Constant(0.),
                    ior: 1.36,
                },
            },
        ],
        surface: ShaderNodeId(4),
        world: WorldLightPath {
            hdri_key: "studio7".into(),
            lighting_strength: 0.58,
            camera_backdrop: ColorSocket::Constant([0.008, 0.012, 0.022]),
        },
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::studio;
    #[test]
    fn brick_graph_executes_both_sides_of_the_origin() -> Result<()> {
        let mut g = gauntlet_graph();
        g.nodes[1] = ShaderNode::Brick {
            size_m: [0.4, 0.2],
            mortar_m: 0.02,
            seed: 411,
        };
        let src = compile_wgsl(&g)?;
        let module = naga::front::wgsl::parse_str(&src)
            .unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        )
        .validate(&module)
        .unwrap();
        let samples = [(0., 0.1), (-0.2, 0.1), (0.2, 0.1), (-0.2, -0.1), (0., -0.1)];
        let packets = samples.map(|(x, y)| {
            studio::surface(
                &Material::default(),
                Vec3::new(x, y, 0.),
                Vec3::Z,
                Vec3::Z,
                0.,
                1.,
            )
        });
        let cpu = GraphProgram::new(g.clone(), Hdri::studio(), DevicePolicy::Cpu)?;
        let red = packets.map(|p| cpu.evaluate_packet(&p).0[3][0]);
        assert!(red[0] < red[1] && red[0] < red[2] && red[3] < red[4]);
        assert_eq!(red[0], red[3]);
        if cfg!(feature = "gpu") && std::env::var("FORGE_RENDER_BACKEND").as_deref() == Ok("wgpu") {
            let device = GraphProgram::new(g, Hdri::studio(), DevicePolicy::RequireWgpu)?;
            for (a, b) in cpu
                .shade(&packets)?
                .into_iter()
                .zip(device.shade(&packets)?)
            {
                assert!(a
                    .to_le_bytes()
                    .into_iter()
                    .zip(b.to_le_bytes())
                    .all(|(x, y)| x.abs_diff(y) <= 4));
            }
        }
        Ok(())
    }
    #[test]
    fn graph_guard_and_liveness() -> Result<()> {
        let mut g = gauntlet_graph();
        g.nodes.push(ShaderNode::Noise {
            scale: 9.,
            seed: 3,
            octaves: 1,
        });
        let src = compile_wgsl(&g)?;
        assert!(!src.contains("let out5"));
        let module = naga::front::wgsl::parse_str(&src)
            .unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        )
        .validate(&module)
        .unwrap();
        g.nodes.push(ShaderNode::Noise {
            scale: f32::NAN,
            seed: 3,
            octaves: 1,
        });
        assert!(compile_wgsl(&g).is_err());
        Ok(())
    }
    #[test]
    fn physical_graph_response_and_camera_ray_split() -> Result<()> {
        let mut g = gauntlet_graph();
        let mut a = studio::surface(
            &Material {
                base_color: [0.4, 0.2, 0.1, 1.],
                roughness: 0.82,
                ..Default::default()
            },
            Vec3::new(0.03, 0.01, 0.08),
            Vec3::new(0.5, 0.22, 0.8).normalize(),
            Vec3::Z,
            0.2,
            1.,
        );
        let mut bg = a;
        bg[5][2] = 7.;
        let mut previous: Option<[u32; 2]> = None;
        for k in 0..4 {
            if let ShaderNode::PrincipledBSDF {
                transmission,
                subsurface,
                ..
            } = &mut g.nodes[4]
            {
                match k {
                    1 => subsurface.weight = ScalarSocket::Constant(0.),
                    2 => transmission.weight = ScalarSocket::Constant(0.93),
                    3 => g.world.lighting_strength = 0.,
                    _ => {}
                }
            }
            let data = [a, bg];
            let reference =
                GraphProgram::new(g.clone(), Hdri::studio(), DevicePolicy::Cpu)?.shade(&data)?;
            let policy = if cfg!(feature = "gpu")
                && std::env::var("FORGE_RENDER_BACKEND").as_deref() == Ok("wgpu")
            {
                DevicePolicy::RequireWgpu
            } else {
                DevicePolicy::Auto
            };
            let prog = GraphProgram::new(g.clone(), Hdri::studio(), policy)?;
            let got = prog.shade(&data)?;
            eprintln!(
                "graph variation={k} adapter={:?} gpu_or_auto={got:?} reference={reference:?}",
                prog.adapter()
            );
            for (x, y) in got.iter().zip(reference) {
                assert!(x
                    .to_le_bytes()
                    .into_iter()
                    .zip(y.to_le_bytes())
                    .all(|(a, b)| a.abs_diff(b) <= 4));
            }
            if let Some([x, y]) = previous {
                assert_ne!(got[0], x);
                assert_eq!(got[1], y)
            }
            previous = Some([got[0], got[1]]);
        }
        a[0][0] = f32::NAN;
        assert!(GraphProgram::new(g, Hdri::studio(), DevicePolicy::Cpu)?
            .shade(&[a])
            .is_err());
        Ok(())
    }
}
pub use crate::drawing::gauntlet::gauntlet_sheet;
mod source;
pub use source::project_seed;

/// Bounded, validated graph parser. Compilers still validate in-memory graphs.
pub fn parse_graph(payload: &[u8]) -> Result<ShaderNodeGraph> {
    if payload.len() > 1_048_576 {
        return Err(ForgeError("shader graph over 1 MiB".into()));
    }
    let g: ShaderNodeGraph =
        serde_json::from_slice(payload).map_err(|e| ForgeError(e.to_string()))?;
    g.validate()?;
    Ok(g)
}
