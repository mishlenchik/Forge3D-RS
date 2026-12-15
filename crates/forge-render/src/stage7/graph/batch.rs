//! Batch by binding, not by object. Preserve the original visibility order
//! for decals, contact illumination, fog, bloom and the final colour pass.
use super::*;

/// Borrow the same Studio for surface graphs, indirect lighting and display
/// shading. A prepared graph never opens a nested device or owns a GPU lock.
pub(crate) struct SceneGraphs<'a> {
    programs: &'a [GraphProgram],
    indices: Vec<Vec<usize>>,
    touched: Vec<usize>,
    #[cfg(feature = "gpu")]
    stream: Vec<[f32; 4]>,
    pub(crate) studio: &'a mut studio::Studio,
}

impl<'a> SceneGraphs<'a> {
    pub(crate) fn new(programs: &'a [GraphProgram], studio: &'a mut studio::Studio) -> Self {
        #[cfg(feature = "gpu")]
        if let Some(k) = studio.graph_kernel() {
            k.begin_graphs(programs.len());
        }
        Self {
            programs,
            indices: vec![Vec::new(); programs.len()],
            touched: Vec::new(),
            #[cfg(feature = "gpu")]
            stream: Vec::new(),
            studio,
        }
    }
    pub(crate) fn assign(&mut self, slot: usize, graph: Option<usize>) {
        if let Some(id) = graph {
            if self.indices[id].is_empty() {
                self.touched.push(id);
            }
            self.indices[id].push(slot);
        }
    }
    pub(crate) fn resolve(&mut self, batch: &mut [Packet]) -> Result<()> {
        for id in self.touched.drain(..) {
            let program = &self.programs[id];
            let indices = &mut self.indices[id];
            #[cfg(feature = "gpu")]
            if let Some(kernel) = self.studio.graph_kernel() {
                for slots in indices.chunks(65536) {
                    self.stream.clear();
                    self.stream.extend(
                        program
                            .hdr
                            .linear_rgb
                            .iter()
                            .map(|v| v.extend(0.).to_array()),
                    );
                    for &slot in slots {
                        self.stream.extend_from_slice(&batch[slot]);
                    }
                    let result = kernel.linear_materials(
                        id,
                        || linear_wgsl(&program.g),
                        &self.stream,
                        slots.len(),
                    );
                    let attrs = match result {
                        Ok(attrs) => attrs,
                        Err(e) => {
                            // Abort, not a per-material fallback. The caller
                            // may retry the entire frame on the CPU.
                            self.studio.discard_failed_device();
                            return Err(e);
                        }
                    };
                    for (&slot, [base, emission, params]) in slots.iter().zip(attrs) {
                        let q = &mut batch[slot];
                        if q[5][2] == 7. {
                            backdrop(q, emission);
                        } else {
                            q[3] = base;
                            q[4] = emission;
                            q[0][3] = params[0];
                            q[1][3] = params[1];
                        }
                    }
                }
                indices.clear();
                continue;
            }
            for i in indices.drain(..) {
                let packet = &mut batch[i];
                let (surface, sky) = program.evaluate_packet(packet);
                if packet[5][2] == 7. {
                    backdrop(packet, sky.extend(0.).to_array());
                } else {
                    *packet = surface;
                }
            }
        }
        Ok(())
    }
}

fn backdrop(packet: &mut Packet, emission: [f32; 4]) {
    let exposure = packet[5][1];
    *packet = [[0.; 4]; 6];
    packet[4] = emission;
    packet[5] = [0., exposure, 8., 0.];
}

#[cfg(test)]
mod tests {
    use super::*;
    fn programs() -> Result<[GraphProgram; 2]> {
        let graph = crate::stage7::gauntlet_graph();
        let mut masonry = graph.clone();
        masonry.nodes[1] = ShaderNode::Brick {
            size_m: [0.4, 0.2],
            mortar_m: 0.02,
            seed: 411,
        };
        Ok([
            GraphProgram::for_scene(graph, Hdri::studio())?,
            GraphProgram::for_scene(masonry, Hdri::studio())?,
        ])
    }
    #[test]
    fn linear_graphs_validate_without_a_device() -> Result<()> {
        for program in programs()? {
            let src = linear_wgsl(&program.g)?;
            let module = naga::front::wgsl::parse_str(&src)
                .unwrap_or_else(|e| panic!("{}", e.emit_to_string(&src)));
            naga::valid::Validator::new(
                naga::valid::ValidationFlags::all(),
                naga::valid::Capabilities::empty(),
            )
            .validate(&module)
            .unwrap();
        }
        Ok(())
    }
    fn raw(i: usize) -> Packet {
        let p = Vec3::new(-0.37 + 0.01 * (i % 73) as f32, 0.147, 0.283);
        studio::surface(&Material::default(), p, Vec3::Z, Vec3::Z, 0.021, 0.91)
    }
    #[test]
    fn external_radiance_matches_linear_materials_across_the_longitude_seam() -> Result<()> {
        let mut graph = crate::stage7::gauntlet_graph();
        if let ShaderNode::PrincipledBSDF {
            base_color,
            subsurface,
            transmission,
            ..
        } = &mut graph.nodes[4]
        {
            *base_color = ColorSocket::Constant([1.; 3]);
            subsurface.weight = ScalarSocket::Constant(0.);
            transmission.weight = ScalarSocket::Constant(0.33);
        }
        let map = Hdri::from_latlong(3, 2, |x, y| Vec3::new(x as f32 * 1.5, y as f32 * 2., 0.25));
        let programs = [GraphProgram::for_scene(graph, map)?];
        let mut device = studio::Studio::new();
        #[cfg(feature = "gpu")]
        if std::env::var("FORGE_RENDER_BACKEND").as_deref() == Ok("wgpu") {
            assert!(device.graph_kernel().is_some());
        }
        let mut pass = SceneGraphs::new(&programs, &mut device);
        let mut packets = vec![];
        for normal in [
            Vec3::Y,
            -Vec3::Y,
            -Vec3::X,
            Vec3::new(-1., 0., 1e-5),
            Vec3::new(-1., 0., -1e-5),
            Vec3::new(1., 0.25, -0.48).normalize(),
        ] {
            pass.assign(packets.len(), Some(0));
            packets.push(studio::surface(
                &Material::default(),
                Vec3::ZERO,
                normal,
                normal,
                0.,
                1.,
            ));
        }
        let reference = packets
            .iter()
            .map(|p| programs[0].evaluate_packet(p).0[4])
            .collect::<Vec<_>>();
        pass.resolve(&mut packets)?;
        for (p, wanted) in packets.iter().zip(reference) {
            let actual = Vec4::from_array(p[4]);
            assert!(
                actual.abs_diff_eq(Vec4::from_array(wanted), 1e-3),
                "{actual} vs {wanted:?}"
            );
        }
        assert!(Vec4::from_array(packets[3][4]).abs_diff_eq(Vec4::from_array(packets[4][4]), 1e-4));
        Ok(())
    }
    #[test]
    fn interleaved_visible_graphs_restore_pixel_order_and_hdr_backdrop() -> Result<()> {
        let programs = programs()?;
        let mut device = studio::Studio::new();
        #[cfg(feature = "gpu")]
        if std::env::var("FORGE_RENDER_BACKEND").as_deref() == Ok("wgpu") {
            assert!(
                device.graph_kernel().is_some(),
                "explicit WGSL test requires an adapter"
            );
            eprintln!("Linear material dispatch: {:?}", device.backend());
        }
        let mut pass = SceneGraphs::new(&programs, &mut device);
        for round in 0..2 {
            let mut packets = (0..131).map(raw).collect::<Vec<_>>();
            packets[1][5] = [0., 1.5, 7., 0.];
            let mut reference = packets.clone();
            for (i, p) in reference.iter_mut().enumerate() {
                let id = match (i + round) % 3 {
                    0 => None,
                    1 => Some(0),
                    _ => Some(1),
                };
                pass.assign(i, id);
                if let Some(id) = id {
                    let (surface, sky) = programs[id].evaluate_packet(p);
                    if i == 1 {
                        backdrop(p, sky.extend(0.).to_array());
                    } else {
                        *p = surface;
                    }
                }
            }
            pass.resolve(&mut packets)?;
            assert!(pass.indices.iter().all(Vec::is_empty));
            assert_eq!(packets[1][5], [0., 1.5, 8., 0.]);
            for (i, (actual, expected)) in packets.iter().zip(&reference).enumerate() {
                for (a, e) in actual.iter().flatten().zip(expected.iter().flatten()) {
                    assert!(
                        (a - e).abs() < 0.001,
                        "slot {i}: actual={actual:?} expected={expected:?}"
                    );
                }
            }
        }
        Ok(())
    }
}
