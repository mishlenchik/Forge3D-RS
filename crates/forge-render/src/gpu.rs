use crate::studio::Packet;
use forge_core::GpuAdapterInfo;
use std::sync::{Mutex, MutexGuard};
use wgpu::{util::DeviceExt, *};

// wgpu 0.19's EGL implementation uses a process-wide display. Creating a
// second headless context while a parallel doctor finishes can invalidate
// that display on Mesa. Keep the GL-enabled path exclusive until teardown;
// the normal Vulkan/Metal/DX12 selection needs no such serialization.
static EGL_LIFETIME: Mutex<()> = Mutex::new(());

fn matches_model(name: &str, model: &str) -> bool {
    let name = name.to_ascii_lowercase();
    let model = model.to_ascii_lowercase();
    let name: Vec<_> = name.split_whitespace().collect();
    let model: Vec<_> = model.split_whitespace().collect();
    !model.is_empty()
        && name.windows(model.len()).enumerate().any(|(i, tokens)| {
            tokens == model
                && matches!(
                    &name[i + model.len()..],
                    [] | ["gpu"] | ["laptop"] | ["laptop", "gpu"]
                )
        })
}

#[test]
fn explicit_device_uses_whole_model() {
    assert!(matches_model(
        "NVIDIA GeForce RTX 4060 Laptop GPU",
        "rtx 4060"
    ));
    assert!(matches_model("NVIDIA GeForce  RTX 4060", "RTX 4060"));
    assert!(!matches_model("NVIDIA GeForce RTX 4060 Ti", "RTX 4060"));
    assert!(!matches_model("NVIDIA GeForce RTX 40600", "RTX 4060"));
    assert!(!matches_model("NVIDIA GeForce RTX 4060", " "));
}

pub struct Kernel {
    pub(crate) device: Device,
    pub(crate) queue: Queue,
    pipeline: ComputePipeline,
    scene_graphs: Vec<Option<ComputePipeline>>,
    pub name: String,
    pub info: GpuAdapterInfo,
    // Last field: release only after the actual GPU objects have dropped.
    _egl_guard: Option<MutexGuard<'static, ()>>,
}

impl Kernel {
    pub fn new() -> Option<Self> {
        // A broken graphics loader can panic rather than returning
        // RequestDeviceError. Keep the independent CPU path available.
        let request = std::env::var("FORGE_RENDER_BACKEND").unwrap_or_default();
        if request == "cpu" {
            return None;
        }
        Self::create(request == "wgpu", false)
    }
    pub fn rtx_vulkan() -> Option<Self> {
        Self::named(0x10de, "RTX 4060", Backends::VULKAN)
    }
    pub fn hardware(selector: Option<(u32, &str)>) -> Option<Self> {
        let Some((vendor, model)) = selector else {
            return Self::create(false, true);
        };
        Self::named(vendor, model, Backends::DX12 | Backends::VULKAN)
    }
    fn named(vendor: u32, model: &str, backends: Backends) -> Option<Self> {
        std::panic::catch_unwind(|| {
            let instance = Instance::new(InstanceDescriptor {
                backends,
                ..Default::default()
            });
            instance
                .enumerate_adapters(backends)
                .into_iter()
                .filter(|a| {
                    let info = a.get_info();
                    info.vendor == vendor
                        && info.device_type == DeviceType::DiscreteGpu
                        && matches!(info.backend, Backend::Dx12 | Backend::Vulkan)
                        && matches_model(&info.name, model)
                })
                .find_map(|a| Self::open(a, None))
        })
        .ok()
        .flatten()
    }
    pub fn baker() -> Option<Self> {
        Self::create(true, false)
    }
    fn create(allow_software: bool, strict: bool) -> Option<Self> {
        std::panic::catch_unwind(|| Self::connect(allow_software, strict))
            .ok()
            .flatten()
    }
    fn connect(allow_software: bool, strict: bool) -> Option<Self> {
        let backends = if allow_software {
            Backends::all()
        } else {
            Backends::PRIMARY
        };
        let egl_guard = backends
            .contains(Backends::GL)
            .then(|| EGL_LIFETIME.lock().unwrap_or_else(|p| p.into_inner()));
        let instance = Instance::new(InstanceDescriptor {
            backends,
            ..Default::default()
        });
        let adapter = pollster::block_on(instance.request_adapter(&RequestAdapterOptions {
            power_preference: PowerPreference::HighPerformance,
            compatible_surface: None,
            force_fallback_adapter: false,
        }))?;
        let info = adapter.get_info();
        if info.device_type == DeviceType::Cpu && !allow_software {
            return None;
        }
        if strict
            && !matches!(
                info.device_type,
                DeviceType::DiscreteGpu | DeviceType::IntegratedGpu
            )
        {
            return None;
        }
        Self::open(adapter, egl_guard)
    }
    fn open(adapter: Adapter, egl_guard: Option<MutexGuard<'static, ()>>) -> Option<Self> {
        let info = adapter.get_info();
        if !adapter
            .get_downlevel_capabilities()
            .flags
            .contains(DownlevelFlags::COMPUTE_SHADERS)
        {
            return None;
        }
        let (device, queue) = pollster::block_on(adapter.request_device(
            &DeviceDescriptor {
                label: Some("forge studio"),
                required_features: Features::empty(),
                required_limits: Limits::downlevel_defaults().using_resolution(adapter.limits()),
            },
            None,
        ))
        .ok()?;
        device.push_error_scope(ErrorFilter::Validation);
        let module = device.create_shader_module(include_wgsl!("studio.wgsl"));
        let pipeline = device.create_compute_pipeline(&ComputePipelineDescriptor {
            label: Some("studio GGX"),
            layout: None,
            module: &module,
            entry_point: "main",
        });
        if let Some(err) = pollster::block_on(device.pop_error_scope()) {
            eprintln!("forge-render: WGSL unavailable: {err}");
            return None;
        }
        Some(Self {
            device,
            queue,
            pipeline,
            scene_graphs: Vec::new(),
            name: format!("{} ({:?})", info.name, info.backend),
            info: GpuAdapterInfo {
                name: info.name,
                backend: format!("{:?}", info.backend),
                device_type: format!("{:?}", info.device_type),
                vendor: info.vendor,
                device: info.device,
                driver: info.driver,
                driver_info: info.driver_info,
            },
            _egl_guard: egl_guard,
        })
    }
    pub(crate) fn graph_pipeline(&self, source: &str) -> forge_core::Result<ComputePipeline> {
        let d = &self.device;
        d.push_error_scope(ErrorFilter::OutOfMemory);
        d.push_error_scope(ErrorFilter::Validation);
        let shader = d.create_shader_module(ShaderModuleDescriptor {
            label: Some("typed surface graph"),
            source: ShaderSource::Wgsl(source.into()),
        });
        let pipeline = d.create_compute_pipeline(&ComputePipelineDescriptor {
            label: Some("surface graph"),
            module: &shader,
            layout: None,
            entry_point: "main",
        });
        let invalid = pollster::block_on(d.pop_error_scope());
        let memory = pollster::block_on(d.pop_error_scope());
        if let Some(err) = invalid.or(memory) {
            return Err(forge_core::ForgeError(err.to_string()));
        }
        Ok(pipeline)
    }

    /// The cache belongs to this adapter only and lasts for one view.
    /// Compile lazily so an occluded material never creates a pipeline.
    pub(crate) fn begin_graphs(&mut self, count: usize) {
        self.scene_graphs.clear();
        self.scene_graphs.resize_with(count, || None);
    }

    /// Return three linear vec4s per visible sample before any tone mapping.
    pub(crate) fn linear_materials(
        &mut self,
        id: usize,
        source: impl FnOnce() -> forge_core::Result<String>,
        stream: &[[f32; 4]],
        count: usize,
    ) -> forge_core::Result<Vec<[[f32; 4]; 3]>> {
        use forge_core::ForgeError;
        if !(1..=65536).contains(&count)
            || stream.len() != 8192 + count * 6
            || id >= self.scene_graphs.len()
        {
            return Err(ForgeError("invalid linear graph dispatch shape".into()));
        }
        if self.scene_graphs[id].is_none() {
            self.scene_graphs[id] = Some(self.graph_pipeline(&source()?)?);
        }
        let pipeline = self.scene_graphs[id]
            .as_ref()
            .expect("graph pipeline prepared");
        let words = self
            .dispatch_words(pipeline, bytemuck::cast_slice(stream), count, 12)
            .ok_or_else(|| ForgeError("linear graph readback failed".into()))?;
        let data: &[[[f32; 4]; 3]] = bytemuck::cast_slice(&words);
        if data.len() != count || data.iter().flatten().flatten().any(|v| !v.is_finite()) {
            return Err(ForgeError(
                "incomplete or non-finite graph parameters".into(),
            ));
        }
        Ok(data.to_vec())
    }
    /// The caller batches only visible pixels, keeping the storage binding
    /// well below the WebGPU downlevel limit, even for a 24 MP sheet.
    pub fn shade(&self, packets: &[Packet]) -> Option<Vec<u32>> {
        self.dispatch(&self.pipeline, bytemuck::cast_slice(packets), packets.len())
    }
    /// Shared bounded synchronous dispatch: one packed RGBA word per invocation.
    pub(crate) fn dispatch(
        &self,
        pipeline: &ComputePipeline,
        bytes: &[u8],
        count: usize,
    ) -> Option<Vec<u32>> {
        self.dispatch_words(pipeline, bytes, count, 1)
    }
    /// Exactly one invocation per transport cell. Two vec4s are written by
    /// each invocation (diffuse RGB + contact, reflection RGB + confidence).
    pub(crate) fn transport(&self, cells: &[[f32; 4]], count: usize) -> Option<Vec<[[f32; 4]; 2]>> {
        let device = &self.device;
        device.push_error_scope(ErrorFilter::Validation);
        let module = device.create_shader_module(include_wgsl!("raster/scene/transport.wgsl"));
        let pipeline = device.create_compute_pipeline(&ComputePipelineDescriptor {
            label: Some("world-space bounce and screen-space contact"),
            layout: None,
            module: &module,
            entry_point: "main",
        });
        if pollster::block_on(device.pop_error_scope()).is_some() {
            return None;
        }
        let words = self.dispatch_words(&pipeline, bytemuck::cast_slice(cells), count, 8)?;
        let data: &[[[f32; 4]; 2]] = bytemuck::cast_slice(&words);
        if data.iter().flatten().flatten().any(|x| !x.is_finite()) {
            return None;
        }
        Some(data.to_vec())
    }
    fn dispatch_words(
        &self,
        pipeline: &ComputePipeline,
        bytes: &[u8],
        count: usize,
        words: usize,
    ) -> Option<Vec<u32>> {
        let size = count.checked_mul(words)?.checked_mul(4)? as u64;
        let d = &self.device;
        d.push_error_scope(ErrorFilter::OutOfMemory);
        d.push_error_scope(ErrorFilter::Validation);
        let input = d.create_buffer_init(&util::BufferInitDescriptor {
            label: Some("surface packets"),
            contents: bytes,
            usage: BufferUsages::STORAGE,
        });
        let make = |usage| {
            d.create_buffer(&BufferDescriptor {
                label: None,
                size,
                usage,
                mapped_at_creation: false,
            })
        };
        let output = make(BufferUsages::STORAGE | BufferUsages::COPY_SRC);
        let readback = make(BufferUsages::COPY_DST | BufferUsages::MAP_READ);
        let bind = d.create_bind_group(&BindGroupDescriptor {
            label: None,
            layout: &pipeline.get_bind_group_layout(0),
            entries: &[
                BindGroupEntry {
                    binding: 0,
                    resource: input.as_entire_binding(),
                },
                BindGroupEntry {
                    binding: 1,
                    resource: output.as_entire_binding(),
                },
            ],
        });
        let mut encoder = d.create_command_encoder(&Default::default());
        {
            let mut pass = encoder.begin_compute_pass(&Default::default());
            pass.set_pipeline(pipeline);
            pass.set_bind_group(0, &bind, &[]);
            pass.dispatch_workgroups((count as u32).div_ceil(64), 1, 1);
        }
        encoder.copy_buffer_to_buffer(&output, 0, &readback, 0, size);
        self.queue.submit([encoder.finish()]);
        let validation = pollster::block_on(d.pop_error_scope());
        let memory = pollster::block_on(d.pop_error_scope());
        if validation.or(memory).is_some() {
            return None;
        }
        let slice = readback.slice(..);
        let (tx, rx) = std::sync::mpsc::sync_channel(1);
        slice.map_async(MapMode::Read, move |v| {
            let _ = tx.send(v);
        });
        d.poll(Maintain::Wait);
        rx.recv().ok()?.ok()?;
        let rgb = bytemuck::cast_slice(&slice.get_mapped_range()).to_vec();
        readback.unmap();
        Some(rgb)
    }
}
