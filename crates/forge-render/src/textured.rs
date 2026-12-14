//! Real GPU depth + textured triangle rasterization. CPU prepares deformed
//! vertices/camera, shadow catcher and PNG, never supplies PBR pixels.
use crate::{
    gpu::Kernel,
    mesh::Model,
    raster::{self, Camera},
    studio::KEY,
    RenderOptions,
};
use forge_core::{BakedPbr, ForgeError, GpuAdapterInfo, Result, Scene, Vec2, Vec3};
use std::path::Path;
use wgpu::{util::DeviceExt, *};

type Vertex = [[f32; 4]; 8];
const SIDE: u32 = 2048;
const FORMAT: TextureFormat = TextureFormat::Rgba8Unorm;
const DEPTH: TextureFormat = TextureFormat::Depth32Float;
const SOURCE: &str = include_str!("textured.wgsl");
#[test]
fn validate_textured_shader() {
    let module = naga::front::wgsl::parse_str(SOURCE)
        .unwrap_or_else(|e| panic!("{}", e.emit_to_string(SOURCE)));
    naga::valid::Validator::new(
        naga::valid::ValidationFlags::all(),
        naga::valid::Capabilities::empty(),
    )
    .validate(&module)
    .unwrap();
}
const ATTRS: [VertexAttribute; 8] = vertex_attr_array![0=>Float32x4,1=>Float32x4,2=>Float32x4,3=>Float32x4,4=>Float32x4,5=>Float32x4,6=>Float32x4,7=>Float32x4];

fn clip(cam: Camera, p: Vec3, size: Vec2, perspective: f32) -> [f32; 4] {
    let screen = cam.project(p);
    let w = 1. - screen.z * perspective;
    let xy = (screen.truncate() / size * 2. - 1.) * w;
    [xy.x, -xy.y, (0.92 - screen.z) * 0.5, w]
}
fn build(
    model: &Model,
    ts: &[Vec<[f32; 4]>],
    cam: Camera,
    size: Vec2,
) -> Result<(Vec<Vertex>, Vec<u32>)> {
    if model.scene.parts.len() != ts.len() || model.parts.len() != ts.len() {
        return Err(ForgeError(
            "expected one tangent array per visible part".into(),
        ));
    }
    let (light, _, _) = Camera::fit_points(
        model.parts.iter().flat_map(|s| s.pos.iter().copied()),
        KEY,
        1. / KEY.length(),
        Vec2::splat(SIDE as f32),
        0.96,
        0.5,
    );
    let mut vertices = vec![];
    let mut indices = vec![];
    for ((part, surface), tangents) in model.scene.parts.iter().zip(&model.parts).zip(ts) {
        let count = surface.pos.len();
        if tangents.len() != count
            || part.mesh.uvs.len() != count
            || part.mesh.normals.len() != count
            || vertices.len() + count > 1_000_000
            || indices.len() + surface.faces.len() * 3 > 6_000_000
        {
            return Err(ForgeError(
                "textured mesh needs matching UV/tangent/normal counts and bounded geometry".into(),
            ));
        }
        let matrix = model.scene.world_matrix(&part.id)?;
        let m = surface.material;
        let base = vertices.len() as u32;
        for (i, &[x, y, z, w]) in tangents.iter().enumerate() {
            let uv = part.mesh.uvs[i];
            let p = surface.pos[i];
            let n = surface.normal[i];
            let t = matrix
                .transform_vector3(Vec3::new(x, y, z))
                .normalize_or_zero();
            if !uv.is_finite()
                || !n.is_finite()
                || !t.is_finite()
                || t.cross(n).length_squared() < 1e-10
                || !w.is_finite()
                || w.abs() < 0.5
            {
                return Err(ForgeError(format!(
                    "invalid tangent frame at {}:{i}",
                    part.id
                )));
            }
            let sign = if surface.mirrored { -w } else { w };
            vertices.push([
                clip(cam, p, size, 0.16),
                clip(light, p, Vec2::splat(SIDE as f32), 1. / KEY.length()),
                p.extend(m.roughness).to_array(),
                n.extend(m.metallic).to_array(),
                t.extend(sign).to_array(),
                [uv.x, uv.y, 0., 0.],
                m.base_color,
                [m.emissive[0], m.emissive[1], m.emissive[2], 0.],
            ]);
        }
        for face in &surface.faces {
            indices.extend(face.map(|i| base + i as u32));
        }
    }
    Ok((vertices, indices))
}
fn extent(w: u32, h: u32) -> Extent3d {
    Extent3d {
        width: w,
        height: h,
        depth_or_array_layers: 1,
    }
}
fn texture(
    d: &Device,
    size: Extent3d,
    format: TextureFormat,
    sample_count: u32,
    usage: TextureUsages,
) -> Texture {
    d.create_texture(&TextureDescriptor {
        label: Some("glTF offscreen"),
        size,
        mip_level_count: 1,
        sample_count,
        dimension: TextureDimension::D2,
        format,
        usage,
        view_formats: &[],
    })
}
fn pipeline(d: &Device, shader: &ShaderModule, depth_only: bool, samples: u32) -> RenderPipeline {
    let targets = [Some(ColorTargetState {
        format: FORMAT,
        blend: None,
        write_mask: ColorWrites::ALL,
    })];
    d.create_render_pipeline(&RenderPipelineDescriptor {
        label: Some(if depth_only {
            "posed key depth"
        } else {
            "embedded glTF maps / GGX"
        }),
        layout: None,
        vertex: VertexState {
            module: shader,
            entry_point: if depth_only { "shadow" } else { "geometry" },
            buffers: &[VertexBufferLayout {
                array_stride: std::mem::size_of::<Vertex>() as u64,
                step_mode: VertexStepMode::Vertex,
                attributes: &ATTRS,
            }],
        },
        fragment: (!depth_only).then_some(FragmentState {
            module: shader,
            entry_point: "shade",
            targets: &targets,
        }),
        primitive: PrimitiveState {
            cull_mode: Some(Face::Back),
            ..Default::default()
        },
        depth_stencil: Some(DepthStencilState {
            format: DEPTH,
            depth_write_enabled: true,
            depth_compare: CompareFunction::Less,
            stencil: Default::default(),
            bias: Default::default(),
        }),
        multisample: MultisampleState {
            count: samples,
            ..Default::default()
        },
        multiview: None,
    })
}
fn push(d: &Device) {
    d.push_error_scope(ErrorFilter::OutOfMemory);
    d.push_error_scope(ErrorFilter::Validation);
}
fn check(d: &Device) -> Result<()> {
    let a = pollster::block_on(d.pop_error_scope());
    let b = pollster::block_on(d.pop_error_scope());
    if let Some(e) = a.or(b) {
        return Err(ForgeError(format!("textured wgpu frame: {e}")));
    }
    Ok(())
}
fn draw(
    k: &Kernel,
    vertices: &[Vertex],
    indices: &[u32],
    maps: &BakedPbr,
    size: Extent3d,
) -> Result<Vec<u8>> {
    let d = &k.device;
    let q = &k.queue;
    let samples = if size.width * size.height <= 4_200_000 {
        4
    } else {
        1
    };
    push(d);
    let shader = d.create_shader_module(ShaderModuleDescriptor {
        label: Some("textured studio"),
        source: ShaderSource::Wgsl(SOURCE.into()),
    });
    let shadow = pipeline(d, &shader, true, 1);
    let hero = pipeline(d, &shader, false, samples);
    check(d)?;
    push(d);
    let vertex = d.create_buffer_init(&util::BufferInitDescriptor {
        label: Some("posed GLB positions, UV, TBN"),
        contents: bytemuck::cast_slice(vertices),
        usage: BufferUsages::VERTEX,
    });
    let index = d.create_buffer_init(&util::BufferInitDescriptor {
        label: Some("GLB triangles"),
        contents: bytemuck::cast_slice(indices),
        usage: BufferUsages::INDEX,
    });
    let target = TextureUsages::RENDER_ATTACHMENT;
    let sampled = TextureUsages::TEXTURE_BINDING;
    let depth =
        texture(d, extent(SIDE, SIDE), DEPTH, 1, target | sampled).create_view(&Default::default());
    let z = texture(d, size, DEPTH, samples, target).create_view(&Default::default());
    let out = texture(d, size, FORMAT, 1, target | TextureUsages::COPY_SRC);
    let output = out.create_view(&Default::default());
    let msaa = (samples > 1)
        .then(|| texture(d, size, FORMAT, samples, target).create_view(&Default::default()));
    let upload = |bytes: &[u8], format| {
        let size = extent(maps.width, maps.height);
        let image = texture(d, size, format, 1, sampled | TextureUsages::COPY_DST);
        q.write_texture(
            image.as_image_copy(),
            bytes,
            ImageDataLayout {
                offset: 0,
                bytes_per_row: Some(4 * maps.width),
                rows_per_image: Some(maps.height),
            },
            size,
        );
        image.create_view(&Default::default())
    };
    let base = upload(&maps.base_color, TextureFormat::Rgba8UnormSrgb);
    let mr = upload(&maps.metallic_roughness, FORMAT);
    let normal = upload(&maps.normal, FORMAT);
    let ao = upload(&maps.ao, FORMAT);
    let sampler = |compare| {
        d.create_sampler(&SamplerDescriptor {
            min_filter: FilterMode::Linear,
            mag_filter: FilterMode::Linear,
            compare,
            ..Default::default()
        })
    };
    let colors = sampler(None);
    let compare = sampler(Some(CompareFunction::LessEqual));
    use BindingResource::{Sampler, TextureView};
    let resources = [
        Sampler(&colors),
        TextureView(&base),
        TextureView(&mr),
        TextureView(&normal),
        TextureView(&ao),
        TextureView(&depth),
        Sampler(&compare),
    ];
    let entries: Vec<_> = resources
        .into_iter()
        .enumerate()
        .map(|(i, resource)| BindGroupEntry {
            binding: i as u32,
            resource,
        })
        .collect();
    let group = d.create_bind_group(&BindGroupDescriptor {
        label: Some("embedded PBR images"),
        layout: &hero.get_bind_group_layout(0),
        entries: &entries,
    });
    let row_bytes = (size.width * 4).div_ceil(256) * 256;
    let readback = d.create_buffer(&BufferDescriptor {
        label: None,
        size: u64::from(row_bytes) * u64::from(size.height),
        usage: BufferUsages::COPY_DST | BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    check(d)?;
    push(d);
    let mut encoder = d.create_command_encoder(&Default::default());
    let attachments = [Some(RenderPassColorAttachment {
        view: msaa.as_ref().unwrap_or(&output),
        resolve_target: msaa.as_ref().map(|_| &output),
        ops: Operations {
            load: LoadOp::Clear(Color::TRANSPARENT),
            store: StoreOp::Store,
        },
    })];
    for is_shadow in [true, false] {
        let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
            label: Some(if is_shadow { "key light" } else { "PBR beauty" }),
            color_attachments: if is_shadow { &[] } else { &attachments },
            depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                view: if is_shadow { &depth } else { &z },
                depth_ops: Some(Operations {
                    load: LoadOp::Clear(1.),
                    store: StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        pass.set_pipeline(if is_shadow { &shadow } else { &hero });
        if !is_shadow {
            pass.set_bind_group(0, &group, &[]);
        }
        pass.set_vertex_buffer(0, vertex.slice(..));
        pass.set_index_buffer(index.slice(..), IndexFormat::Uint32);
        pass.draw_indexed(0..indices.len() as u32, 0, 0..1);
    }
    encoder.copy_texture_to_buffer(
        out.as_image_copy(),
        ImageCopyBuffer {
            buffer: &readback,
            layout: ImageDataLayout {
                offset: 0,
                bytes_per_row: Some(row_bytes),
                rows_per_image: Some(size.height),
            },
        },
        size,
    );
    q.submit([encoder.finish()]);
    check(d)?;
    let view = readback.slice(..);
    let (tx, rx) = std::sync::mpsc::sync_channel(1);
    view.map_async(MapMode::Read, move |v| {
        let _ = tx.send(v);
    });
    d.poll(Maintain::Wait);
    rx.recv()
        .map_err(|_| ForgeError("textured readback disconnected".into()))?
        .map_err(|e| ForgeError(format!("textured readback: {e}")))?;
    let mut rgba = Vec::with_capacity((size.width * size.height * 4) as usize);
    for row in view.get_mapped_range().chunks_exact(row_bytes as usize) {
        rgba.extend_from_slice(&row[..(size.width * 4) as usize]);
    }
    readback.unmap();
    if !rgba.as_chunks::<4>().0.iter().any(|p| p[3] > 0) {
        return Err(ForgeError("textured GLB had no visible pixels".into()));
    }
    Ok(rgba)
}
pub(super) fn run(
    camera: Option<Camera>,
    scene: &Scene,
    tangents: &[Vec<[f32; 4]>],
    maps: &BakedPbr,
    path: &Path,
    opts: &RenderOptions,
    selector: Option<(u32, &str)>,
) -> Result<GpuAdapterInfo> {
    if !(1..=4096).contains(&maps.width)
        || !(1..=4096).contains(&maps.height)
        || [
            &maps.base_color,
            &maps.metallic_roughness,
            &maps.normal,
            &maps.ao,
        ]
        .iter()
        .any(|v| v.len() != (maps.width * maps.height * 4) as usize)
    {
        return Err(ForgeError(
            "albedo/MR/normal/AO must be matching RGBA8 maps".into(),
        ));
    }
    let model = Model::new(scene)?;
    let (w, h) = (opts.width, opts.height);
    let size = Vec2::new(w as f32, h as f32);
    let (cam, _, _) = Camera::fit_points(
        model.parts.iter().flat_map(|s| s.pos.iter().copied()),
        Vec3::new(-0.26, 0.16, 1.),
        0.16,
        size,
        0.84,
        0.48,
    );
    let cam = camera.unwrap_or(cam);
    let (vertices, indices) = build(&model, tangents, cam, size)?;
    let k = match selector {
        Some((vendor, name)) => Kernel::hardware(selector).ok_or_else(|| {
            ForgeError(format!(
                "no physical discrete GPU matching {vendor:#06x} / {name} on Vulkan or DX12"
            ))
        })?,
        None => Kernel::baker()
            .ok_or_else(|| ForgeError("textured frame needs a wgpu adapter".into()))?,
    };
    let pixels = draw(&k, &vertices, &indices, maps, extent(w, h))?;
    let catcher = raster::shadows(&model, &cam, w as usize, h as usize);
    let mut color = Vec::with_capacity((w * h * 3) as usize);
    for (i, (p, s)) in pixels.as_chunks::<4>().0.iter().zip(catcher).enumerate() {
        let y = (i / (w as usize)) as f32 / h as f32;
        let t = ((y - 0.05) / 0.87).clamp(0., 1.);
        let floor = Vec3::new(25., 33., 44.).lerp(Vec3::new(78., 87., 97.), t * t * (3. - 2. * t));
        let mask = (1. - s) * (1. - p[3] as f32 / 255.);
        for (&v, b) in p[..3].iter().zip(floor.to_array()) {
            color.push((v as f32 + b * mask).round() as u8);
        }
    }
    crate::save_png(path, opts, &color)?;
    Ok(k.info.clone())
}
