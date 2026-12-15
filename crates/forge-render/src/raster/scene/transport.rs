//! Hybrid single-bounce transport. Rust and the optional WGSL compute
//! kernel consume the same world positions, linear light and voxel field.
//! All distances here use one normalized longest model dimension.
use super::*;
mod volume;

const MAX_CELLS: usize = 98_304;
const OFFSETS: [[i32; 2]; 12] = [
    [-2, 0],
    [2, 0],
    [0, -2],
    [0, 2],
    [-4, -4],
    [4, -4],
    [-4, 4],
    [4, 4],
    [-9, 3],
    [3, 9],
    [9, -3],
    [-3, -9],
];
type ResultPixel = [[f32; 4]; 2];

#[derive(Clone, Copy, Default)]
struct Cell {
    pos: Vec3,
    normal: Vec3,
    radiance: Vec3,
    roughness: f32,
    key: Vec4,
}

struct Grid {
    camera: Camera,
    width: usize,
    height: usize,
    cells: Vec<Cell>,
}

impl Grid {
    /// Resolve rough screen reflections in linear, premultiplied space so a
    /// missed ray fades toward the sky rather than toward an opaque black.
    /// The geometric test stops a nearby wall bleeding into the foreground.
    fn filter_reflections(&self, output: &mut [ResultPixel]) {
        let original: Vec<_> = output
            .iter()
            .map(|pair| Vec4::from_array(pair[1]))
            .collect();
        for (i, pixel) in output.iter_mut().enumerate() {
            let c = self.cells[i];
            if c.normal == Vec3::ZERO || !(0.12..0.7).contains(&c.roughness) {
                continue;
            }
            let radius: i32 = if c.roughness < 0.36 { 1 } else { 2 };
            let x = (i % self.width) as i32;
            let y = (i / self.width) as i32;
            let footprint = self.pixel_size(c.pos);
            let mut accum = Vec4::ZERO;
            let mut total = 0.;
            for dy in -radius..=radius {
                for dx in -radius..=radius {
                    let Some(neighbor) = self.at(x + dx, y + dy) else {
                        continue;
                    };
                    let facing = c.normal.dot(neighbor.normal);
                    let separation = neighbor.pos - c.pos;
                    if facing < 0.94
                        || separation.dot(c.normal).abs() > footprint * 1.4
                        || (c.roughness - neighbor.roughness).abs() > 0.14
                    {
                        continue;
                    }
                    let w = facing / (1. + (dx * dx + dy * dy) as f32);
                    let ray = original[(y + dy) as usize * self.width + (x + dx) as usize];
                    accum += ray.truncate().extend(1.) * (ray.w * w);
                    total += w;
                }
            }
            if accum.w > 1e-8 {
                pixel[1] = (accum.truncate() / accum.w)
                    .extend(accum.w / total)
                    .to_array();
            }
        }
    }
    fn pixel_size(&self, p: Vec3) -> f32 {
        let c = &self.camera;
        ((1. - c.eye.dot(p - c.offset) * c.perspective) / c.scale).max(1e-6)
    }
    fn at(&self, x: i32, y: i32) -> Option<&Cell> {
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            return None;
        }
        let cell = &self.cells[y as usize * self.width + x as usize];
        (cell.normal != Vec3::ZERO).then_some(cell)
    }

    /// Gather nearby, mutually facing surfels using their projected areas
    /// and two cosines. Parallel walls cannot illuminate themselves.
    fn screen_bounce(&self, i: usize, radius: f32) -> Vec3 {
        let center = self.cells[i];
        let (x, y) = ((i % self.width) as i32, (i / self.width) as i32);
        let mut indirect = Vec3::ZERO;
        for [dx, dy] in OFFSETS {
            let Some(neighbor) = self.at(x + dx, y + dy) else {
                continue;
            };
            let delta = neighbor.pos - center.pos;
            let dist2 = delta.length_squared().max(1e-10);
            let cosine =
                center.normal.dot(delta).max(0.) * (-neighbor.normal.dot(delta)).max(0.) / dist2;
            let area = radius * radius * (dx * dx + dy * dy) as f32;
            let form = cosine * area / (dist2 + area);
            indirect += neighbor.radiance * form;
        }
        indirect * (1. / OFFSETS.len() as f32)
    }

    /// First surface just in front of the ray. Empty or off-screen pixels
    /// never count as blockers. Thickness grows with the step size.
    fn ray(&self, c: Cell, dir: Vec3, radius: f32, contact: bool) -> Vec4 {
        let cam = self.camera;
        let origin = c.pos + c.normal * (radius * 0.70);
        for j in 1..=if contact { 7 } else { 22 } {
            let t = j as f32;
            let distance = radius * (0.85 * t + 0.18 * t * t);
            if distance > if contact { 0.075 } else { 0.9 } {
                break;
            }
            let p = origin + dir * distance;
            if 1. - cam.eye.dot(p - cam.offset) * cam.perspective <= 0.0001 {
                break;
            }
            let xy = cam.project(p).truncate().floor();
            if xy.x < 0. || xy.y < 0. || xy.x >= self.width as f32 || xy.y >= self.height as f32 {
                break;
            }
            let Some(hit) = self.at(xy.x as i32, xy.y as i32) else {
                continue;
            };
            let gap = (hit.pos - p).dot(cam.eye);
            if gap < 0. || gap > radius * (1.45 + t * 0.36) {
                continue;
            }
            if c.normal.dot(hit.pos - c.pos) < radius * 0.35 || hit.normal.dot(dir) >= -0.02 {
                continue;
            }
            let confidence = 1. - distance / if contact { 0.075 } else { 0.9 };
            return hit.radiance.extend(confidence);
        }
        Vec4::ZERO
    }

    fn solve(&self, i: usize, voxels: &[Vec4]) -> ResultPixel {
        let c = self.cells[i];
        let n = c.normal;
        if n == Vec3::ZERO {
            return [[0.; 4]; 2];
        }
        let radius = self.pixel_size(c.pos);
        let tangent = if n.y.abs() < 0.95 {
            n.cross(Vec3::Y)
        } else {
            n.cross(Vec3::X)
        }
        .normalize();
        let bitangent = n.cross(tangent);
        let origin = c.pos + n * (0.35 / volume::SIDE as f32);
        let mut bounce = volume::trace(voxels, origin, n).truncate();
        for axis in [tangent, -tangent, bitangent, -bitangent] {
            bounce += volume::trace(voxels, origin, (n + axis * 1.2).normalize()).truncate();
        }
        let diffuse = self.screen_bounce(i, radius) * 0.62 + bounce * 0.036;
        let contact = if c.key.w > 0. {
            self.ray(c, c.key.truncate(), radius, true).w * c.key.w
        } else {
            0.
        };
        let mut specular = Vec4::ZERO;
        if c.roughness < 0.7 {
            let v = (self.camera.eye - (c.pos - self.camera.offset) * self.camera.perspective)
                .normalize_or_zero();
            let reflected = (-v).reflect(n);
            specular = self.ray(c, reflected, radius, false);
            if specular.w == 0. {
                let fallback = volume::trace(voxels, origin, reflected);
                if fallback.w > 0.01 {
                    specular = (fallback.truncate() / fallback.w).extend(0.44 * fallback.w);
                }
            }
            specular.w *= (1. - c.roughness / 0.7).powi(2);
        }
        [diffuse.extend(contact).to_array(), specular.to_array()]
    }

    #[cfg(feature = "gpu")]
    fn packed(&self, volume: &[Vec4]) -> Vec<[f32; 4]> {
        let c = self.camera;
        let mut data = Vec::with_capacity(5 + self.cells.len() * 4 + volume.len());
        data.extend([
            [
                self.width as f32,
                self.height as f32,
                volume::SIDE as f32,
                0.,
            ],
            c.offset.extend(c.perspective).to_array(),
            c.right.extend(c.scale).to_array(),
            c.up.extend(c.center.x).to_array(),
            c.eye.extend(c.center.y).to_array(),
        ]);
        for s in &self.cells {
            data.extend([
                s.pos.extend(self.pixel_size(s.pos)).to_array(),
                s.normal.extend(s.roughness).to_array(),
                s.radiance.extend(0.).to_array(),
                s.key.to_array(),
            ]);
        }
        data.extend(volume.iter().map(|v| v.to_array()));
        data
    }
}

pub(super) struct Transport {
    grid: Grid,
    stride: f32,
    output: Vec<ResultPixel>,
}

impl Transport {
    /// Use one actual visibility sample per cell so radiance retains decals
    /// and shader graphs. This pass never reads back a tone-mapped image.
    pub(super) fn new(
        lighting: &Lighting,
        model: &Model,
        surfaces: &[Surface],
        g: &[Sample],
        hits: &[Hit],
        size: [usize; 2],
        graphs: &mut SceneGraphs<'_>,
    ) -> Result<Self> {
        let [w, h] = size;
        let step = ((w * h) as f32 / MAX_CELLS as f32).sqrt().ceil().max(1.) as usize;
        let stride = step as f32;
        let width = w.div_ceil(step);
        let height = h.div_ceil(step);
        let camera = Camera {
            scale: lighting.cam.scale / stride,
            center: lighting.cam.center / stride,
            ..lighting.cam
        };
        // The indirect buffer sees the same graph-resolved radiance as
        // the full-resolution pass, not a proxy material or an LDR colour.
        let sample_index = |i: usize| {
            let x = ((i % width) * step + step / 2).min(w - 1);
            let y = ((i / width) * step + step / 2).min(h - 1);
            y * w + x
        };
        let mut raw = Vec::with_capacity(width * height);
        for i in 0..width * height {
            let s = &g[sample_index(i)];
            if s.part == u32::MAX {
                raw.push([[0.; 4]; 6]);
            } else {
                let part = &surfaces[s.part as usize];
                graphs.assign(i, part.graph);
                raw.push(lighting.raw_surface(s, part, s.curvature, 1.));
            }
        }
        graphs.resolve(&mut raw)?;
        let mut cells = Vec::with_capacity(width * height);
        for (i, material) in raw.into_iter().enumerate() {
            let index = sample_index(i);
            let s = &g[index];
            if s.part == u32::MAX {
                cells.push(Cell::default());
                continue;
            }
            let part = s.part as usize;
            let hit = hits[index];
            let face = model.parts[part].faces[hit.tri as usize];
            let packet = lighting.light_surface(s, &surfaces[part], face, hit.wt, material);
            let radiance = studio::scene_radiance(&packet)
                + glare::excess(model.parts[part].material.emissive) * 0.25;
            // Only the strongest incident light drives short screen contact rays.
            let p = s.pos * lighting.scale + lighting.origin;
            let mut key = Vec4::ZERO;
            let mut total = 0.2;
            for light in &lighting.maps {
                if let Some((to, energy)) = light.incident(p) {
                    let power = energy.max_element() * s.normal.dot(to).max(0.);
                    if power > key.w {
                        key = to.extend(power);
                    }
                    total += power;
                }
            }
            key.w *= 0.52 / total;
            cells.push(Cell {
                pos: s.pos,
                normal: s.normal,
                radiance: radiance.clamp(Vec3::ZERO, Vec3::splat(64.)),
                roughness: packet[0][3],
                key,
            });
        }
        let grid = Grid {
            camera,
            width,
            height,
            cells,
        };
        let voxels = volume::voxelize(model, lighting);
        #[cfg(feature = "gpu")]
        if let Some(mut output) = graphs
            .studio
            .indirect(|| grid.packed(&voxels), grid.cells.len())?
        {
            grid.filter_reflections(&mut output);
            return Ok(Self {
                grid,
                stride,
                output,
            });
        }
        let mut output: Vec<_> = (0..grid.cells.len())
            .map(|i| grid.solve(i, &voxels))
            .collect();
        grid.filter_reflections(&mut output);
        Ok(Self {
            grid,
            stride,
            output,
        })
    }

    /// Four-tap upsample with a geometric rejection test. A lamp must not
    /// paint its reflection on the silhouette of a foreground tree.
    pub(super) fn apply(&self, sample: &Sample, xy: Vec2, packet: &mut studio::Packet) {
        let p = (xy / self.stride - Vec2::splat(0.5)).max(Vec2::ZERO);
        let x = p.x as usize;
        let y = p.y as usize;
        let dx = p.x.fract();
        let dy = p.y.fract();
        let radius = self.grid.pixel_size(sample.pos);
        let mut total = 0.;
        let mut diffuse = Vec4::ZERO;
        let mut reflection = Vec4::ZERO;
        for (a, b, weight) in [
            (x, y, (1. - dx) * (1. - dy)),
            (x + 1, y, dx * (1. - dy)),
            (x, y + 1, (1. - dx) * dy),
            (x + 1, y + 1, dx * dy),
        ] {
            if a >= self.grid.width || b >= self.grid.height || weight <= 0. {
                continue;
            }
            let index = b * self.grid.width + a;
            let cell = self.grid.cells[index];
            let facing = cell.normal.dot(sample.normal);
            let separation = (sample.pos - cell.pos).dot(sample.normal).abs();
            if facing < 0.8 || separation > radius * 1.4 {
                continue;
            }
            let w = weight * facing / (1. + separation / radius);
            let [gi, spec] = self.output[index];
            diffuse += Vec4::from_array(gi) * w;
            reflection += Vec4::from_array(spec).truncate().extend(1.) * (w * spec[3]);
            total += w;
        }
        if total <= 1e-6 {
            return;
        }
        diffuse /= total;
        if reflection.w > 0. {
            reflection = (reflection.truncate() / reflection.w).extend(reflection.w / total);
        }
        let shadow = (1. - diffuse.w).clamp(0., 1.);
        let roughness = packet[0][3];
        let sky = rgb(packet[2]);
        let gloss = 1. - roughness * 0.7;
        let specular = (rgb(packet[1]) - sky * gloss).max(Vec3::ZERO) * shadow
            + sky.lerp(reflection.truncate(), reflection.w.clamp(0., 1.)) * gloss;
        packet[0] = (rgb(packet[0]) * shadow + diffuse.truncate())
            .extend(roughness)
            .to_array();
        packet[1] = specular.extend(packet[1][3]).to_array();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn scene() -> Grid {
        let camera = Camera {
            offset: Vec3::ZERO,
            eye: Vec3::Z,
            right: Vec3::X,
            up: Vec3::Y,
            perspective: 0.,
            center: Vec2::splat(6.5),
            scale: 100.,
        };
        let mut cells = vec![Cell::default(); 13 * 13];
        cells[84] = Cell {
            pos: Vec3::ZERO,
            normal: Vec3::X,
            roughness: 0.2,
            key: Vec3::X.extend(0.5),
            ..Default::default()
        };
        cells[86] = Cell {
            pos: Vec3::new(0.02, 0., 0.01),
            normal: Vec3::NEG_X,
            radiance: Vec3::X,
            roughness: 0.95,
            ..Default::default()
        };
        Grid {
            camera,
            width: 13,
            height: 13,
            cells,
        }
    }

    #[test]
    fn rough_reflections_filter_confidence_without_bleeding_through_a_silhouette() {
        let mut grid = scene();
        grid.cells[85] = Cell {
            pos: Vec3::Y * 0.01,
            ..grid.cells[84]
        };
        let mut output = vec![[[0.; 4]; 2]; grid.cells.len()];
        output[84][0] = [0.1, 0.2, 0.3, 0.4];
        output[85][1] = [3., 0., 0., 0.6];
        output[86][1] = [0., 20., 0., 1.];
        let mut filtered = output.clone();
        grid.filter_reflections(&mut filtered);
        assert_eq!(filtered[84][0], output[84][0]);
        assert!((filtered[84][1][0] - 3.).abs() < 1e-5);
        assert!((filtered[84][1][3] - 0.2).abs() < 1e-5);
        assert_eq!(filtered[85][1][1], 0.);
        grid.cells[85].pos = Vec3::X * 0.07;
        grid.filter_reflections(&mut output);
        assert_eq!(output[84][1], [0.; 4]);
    }
    #[test]
    fn screen_gather_contact_and_reflection_require_facing_geometry() {
        let mut grid = scene();
        let radius = grid.pixel_size(Vec3::ZERO);
        let mut cell = grid.cells[84];
        let indirect = grid.screen_bounce(84, radius);
        assert!(indirect.x > 0.01 && indirect.y == 0. && indirect.z == 0.);
        assert!(grid.ray(cell, Vec3::X, radius, true).w > 0.);
        assert_eq!(grid.ray(cell, Vec3::NEG_X, radius, true), Vec4::ZERO);
        cell.normal = (Vec3::X + Vec3::Z).normalize();
        grid.cells[84] = cell;
        let field = vec![Vec4::ZERO; volume::SIDE.pow(3)];
        let [bounce, mirror] = grid.solve(84, &field);
        assert!(bounce[0] > 0. && mirror[0] > 0. && mirror[3] > 0.);
        grid.cells[86].normal = Vec3::X;
        assert_eq!(grid.screen_bounce(84, radius), Vec3::ZERO);
        assert_eq!(grid.ray(cell, Vec3::X, radius, false), Vec4::ZERO);
    }
    #[test]
    fn off_screen_emitter_reaches_the_receiver_without_screen_neighbors() {
        let mut grid = scene();
        grid.cells[86] = Cell::default();
        let mut field = vec![Vec4::ZERO; volume::SIDE.pow(3)];
        let i = volume::index(Vec3::X * 0.1).unwrap();
        field[i] = Vec4::new(0., 2., 0., 1.);
        let [bounce, _] = grid.solve(84, &field);
        assert!(bounce[1] > 0.05 && bounce[0] == 0. && bounce[2] == 0.);
    }
    #[test]
    fn transport_shader_validates() {
        let src = include_str!("transport.wgsl");
        let module = naga::front::wgsl::parse_str(src)
            .unwrap_or_else(|e| panic!("{}", e.emit_to_string(src)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        )
        .validate(&module)
        .unwrap();
    }

    #[cfg(feature = "gpu")]
    #[test]
    fn transport_device_matches_the_reference_when_available() {
        let Some(kernel) = crate::gpu::Kernel::new() else {
            assert_ne!(
                std::env::var("FORGE_RENDER_BACKEND").as_deref(),
                Ok("wgpu"),
                "FORGE_RENDER_BACKEND=wgpu requested but no compute device opened"
            );
            return;
        };
        eprintln!("Transport dispatch adapter: {}", kernel.name);
        let mut grid = scene();
        grid.cells[84].normal = (Vec3::X + Vec3::Z).normalize();
        let mut field = vec![Vec4::ZERO; volume::SIDE.pow(3)];
        field[volume::index(grid.cells[84].normal * 0.1).unwrap()] = Vec4::new(0., 1., 0., 1.);
        let actual = kernel
            .transport(&grid.packed(&field), grid.cells.len())
            .expect("WGSL illumination readback");
        assert_eq!(actual.len(), grid.cells.len());
        for (i, result) in actual.iter().enumerate() {
            let expected = grid.solve(i, &field);
            for (a, b) in result.iter().flatten().zip(expected.iter().flatten()) {
                assert!((a - b).abs() < 2e-5, "cell {i}: {result:?} vs {expected:?}");
            }
        }
        assert!(actual[84][0][0] > 0. && actual[84][1][3] > 0.);
    }
}
