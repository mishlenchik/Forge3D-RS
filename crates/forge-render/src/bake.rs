//! Surface-space AO and curvature pass, followed by full-resolution texel
//! synthesis on the same device. Coverage is rasterized on the CPU; no maps
//! are shaded on the CPU, even when a hardware adapter is unavailable.
mod geometry;
use crate::gpu::Kernel;
use forge_core::{BakeConfig, BakeMap, BakedPbr, ForgeError, Material, Result, UvAtlas};
use wgpu::{util::DeviceExt, *};

const SURFACE: &str = include_str!("bake/surface.wgsl");
const MAPS: &str = include_str!("bake/maps.wgsl");
const DENOISE: &str = include_str!("bake/denoise.wgsl");
const RADIUS: usize = 3;
const BATCH: usize = 262_144; // 4 MiB RGBA bundles, including at 4K

pub(super) fn run(atlas: &UvAtlas, m: &Material, c: &BakeConfig) -> Result<BakedPbr> {
    run_palette(atlas, std::slice::from_ref(m), None, c)
}
pub(super) fn run_palette(
    atlas: &UvAtlas,
    palette: &[Material],
    indices: Option<&[u32]>,
    c: &BakeConfig,
) -> Result<BakedPbr> {
    if palette.is_empty()
        || palette.len() > 220000
        || indices.is_some_and(|ids| {
            ids.len() != atlas.mesh.faces.len() || ids.iter().any(|&i| i as usize >= palette.len())
        })
    {
        return Err(ForgeError(
            "invalid atlas material palette or face lookup".into(),
        ));
    }
    if !(64..=4096).contains(&c.resolution)
        || c.maps.is_empty()
        || !(1..=64).contains(&c.ao_samples)
        || !c.ao_distance.is_finite()
        || c.ao_distance <= 0.
        || !(0.0..=8.).contains(&c.normal_strength)
        || palette.iter().any(|m| {
            m.base_color
                .iter()
                .chain([&m.metallic, &m.roughness])
                .any(|v| !(0.0..=1.).contains(v))
        })
    {
        return Err(ForgeError("invalid bake: resolution 64..4096, nonempty maps, AO 1..64 and positive distance, strength 0..8, material channels 0..1".into()));
    }
    let mut data = geometry::prepare(atlas, c)?;
    for (id, tri) in data.triangles.iter_mut().enumerate() {
        let m = &palette[indices.map_or(0, |ids| ids[id] as usize)];
        tri[9] = m.base_color;
        tri[10] = [
            m.roughness,
            m.metallic,
            c.normal_strength,
            if m.name == "brushed_steel" { 1. } else { 0. },
        ];
    }
    let device = Kernel::baker().ok_or_else(|| {
        ForgeError("bake needs a wgpu compute adapter (hardware or software)".into())
    })?;
    bake(&device, data, &palette[0], c)
}

fn storage<T: bytemuck::Pod>(d: &Device, values: &[T], name: &str) -> Buffer {
    d.create_buffer_init(&util::BufferInitDescriptor {
        label: Some(name),
        contents: bytemuck::cast_slice(values),
        usage: BufferUsages::STORAGE,
    })
}
fn buffer(d: &Device, size: u64, usage: BufferUsages) -> Buffer {
    d.create_buffer(&BufferDescriptor {
        label: None,
        size,
        usage,
        mapped_at_creation: false,
    })
}
fn pipeline(d: &Device, text: &str, name: &str) -> ComputePipeline {
    let module = d.create_shader_module(ShaderModuleDescriptor {
        label: Some(name),
        source: ShaderSource::Wgsl(text.into()),
    });
    d.create_compute_pipeline(&ComputePipelineDescriptor {
        label: Some(name),
        layout: None,
        module: &module,
        entry_point: "main",
    })
}

fn dispatch(
    d: &Device,
    e: &mut CommandEncoder,
    p: &ComputePipeline,
    buffers: [&Buffer; 5],
    count: usize,
) {
    let entries: Vec<_> = buffers
        .iter()
        .enumerate()
        .map(|(i, b)| BindGroupEntry {
            binding: i as u32,
            resource: b.as_entire_binding(),
        })
        .collect();
    let group = d.create_bind_group(&BindGroupDescriptor {
        label: None,
        layout: &p.get_bind_group_layout(0),
        entries: &entries,
    });
    let mut pass = e.begin_compute_pass(&ComputePassDescriptor::default());
    pass.set_pipeline(p);
    pass.set_bind_group(0, &group, &[]);
    pass.dispatch_workgroups(count.div_ceil(64) as u32, 1, 1);
}
fn push(d: &Device) {
    d.push_error_scope(ErrorFilter::OutOfMemory);
    d.push_error_scope(ErrorFilter::Validation);
}
fn check(d: &Device) -> Result<()> {
    let validation = pollster::block_on(d.pop_error_scope());
    let memory = pollster::block_on(d.pop_error_scope());
    if let Some(e) = validation.or(memory) {
        return Err(ForgeError(format!("wgpu bake failed: {e}")));
    }
    Ok(())
}

fn bake(device: &Kernel, data: geometry::Data, m: &Material, c: &BakeConfig) -> Result<BakedPbr> {
    use BakeMap::*;
    let d = &device.device;
    let wants = |kind| c.maps.contains(&kind);
    let actual_distance = (c.ao_distance / data.scale).min(4.);
    let params = [
        m.base_color,
        [
            m.roughness,
            m.metallic,
            c.normal_strength,
            if m.name == "brushed_steel" { 1. } else { 0. },
        ],
        [
            if wants(Ao) { c.ao_samples as f32 } else { 0. },
            actual_distance,
            if wants(Roughness) { 1. } else { 0. },
            if wants(Metallic) { 1. } else { 0. },
        ],
        [c.resolution as f32, RADIUS as f32, 0., 0.],
    ];
    push(d);
    let visibility = pipeline(d, SURFACE, "forge surface AO / curvature");
    let material = pipeline(d, MAPS, "forge UV material synthesis");
    let denoise = wants(Ao).then(|| pipeline(d, DENOISE, "forge AO chart-aware resolve"));
    check(d)?;
    push(d);
    let uniform = d.create_buffer_init(&util::BufferInitDescriptor {
        label: Some("material + sampling"),
        usage: BufferUsages::UNIFORM,
        contents: bytemuck::cast_slice(&params),
    });
    let samples = buffer(d, data.queries.len() as u64 * 8, BufferUsages::STORAGE);
    let tris = storage(d, &data.triangles, "atlas derivatives");
    {
        let q = storage(d, &data.queries, "barycentric surface sites");
        let rings = storage(d, &data.rings, "angle-weighted one-rings");
        let bvh = storage(d, &data.bvh, "stackless triangle BVH");
        let mut e = d.create_command_encoder(&Default::default());
        dispatch(
            d,
            &mut e,
            &visibility,
            [&q, &rings, &bvh, &samples, &uniform],
            data.queries.len(),
        );
        device.queue.submit([e.finish()]);
    }
    check(d)?;
    drop((data.queries, data.rings, data.bvh, data.triangles));
    let bytes = data.coverage.len() * 4;
    let allocate = |enabled| {
        if enabled {
            Vec::with_capacity(bytes)
        } else {
            Vec::new()
        }
    };
    let orm = wants(Roughness) || wants(Metallic);
    let mut out = BakedPbr {
        width: c.resolution,
        height: c.resolution,
        adapter: device.info.clone(),
        base_color: allocate(wants(Albedo)),
        metallic_roughness: allocate(orm),
        normal: allocate(wants(Normal)),
        ao: allocate(wants(Ao)),
        curvature: allocate(wants(Curvature)),
    };
    let [color, normal, ao, curvature] = [Albedo, Normal, Ao, Curvature].map(wants);
    let r = c.resolution as usize;
    let rows = BATCH / r;
    let halo = if ao { RADIUS } else { 0 };
    for row in (0..r).step_by(rows) {
        let first = row.saturating_sub(halo);
        let last = (row + rows).min(r);
        let span = &data.coverage[first * r..((last + halo).min(r)) * r];
        let size = span.len() as u64 * 16;
        let size_out = ((last - row) * r * 16) as u64;
        let offset = ((row - first) * r * 16) as u64;
        push(d);
        let uv = storage(d, span, "UV coverage and barycentrics");
        let pixels = buffer(d, size, BufferUsages::STORAGE | BufferUsages::COPY_SRC);
        let cpu = buffer(d, size_out, BufferUsages::COPY_DST | BufferUsages::MAP_READ);
        let mut e = d.create_command_encoder(&Default::default());
        dispatch(
            d,
            &mut e,
            &material,
            [&uv, &tris, &samples, &pixels, &uniform],
            span.len(),
        );
        let filtered;
        let output = if let Some(resolve) = &denoise {
            filtered = buffer(d, size, BufferUsages::STORAGE | BufferUsages::COPY_SRC);
            dispatch(
                d,
                &mut e,
                resolve,
                [&uv, &tris, &pixels, &filtered, &uniform],
                span.len(),
            );
            &filtered
        } else {
            &pixels
        };
        e.copy_buffer_to_buffer(output, offset, &cpu, 0, size_out);
        device.queue.submit([e.finish()]);
        check(d)?;
        let view = cpu.slice(..);
        let (tx, rx) = std::sync::mpsc::sync_channel(1);
        view.map_async(MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        d.poll(Maintain::Wait);
        rx.recv()
            .map_err(|_| ForgeError("bake readback disconnected".into()))?
            .map_err(|e| ForgeError(format!("bake readback failed: {e}")))?;
        {
            let data = view.get_mapped_range();
            for p in data.as_chunks::<16>().0 {
                if color {
                    out.base_color.extend_from_slice(&p[0..4]);
                }
                if orm {
                    out.metallic_roughness.extend_from_slice(&p[4..8]);
                }
                if normal {
                    out.normal.extend_from_slice(&p[8..12]);
                }
                if ao {
                    out.ao.extend_from_slice(&[p[4], p[4], p[4], 255]);
                }
                if curvature {
                    out.curvature.extend_from_slice(&p[12..16]);
                }
            }
        }
        cpu.unmap();
    }
    Ok(out)
}

#[cfg(test)]
mod tests;
