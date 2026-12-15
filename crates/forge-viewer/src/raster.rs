//! Bounded viewport rasterization, independent from the high-resolution renderer.
use eframe::egui::{Color32, ColorImage};
use forge_core::{Aabb, BakedPbr, Material, Result, Scene, Vec2, Vec3, Vec4};
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Mode {
    Studio,
    Clay,
    Curvature,
    Wire,
    Aov(Aov),
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Aov {
    Albedo,
    WorldNormal,
    Depth,
    Roughness,
    Metallic,
    Occlusion,
    Emission,
}
impl Aov {
    pub(crate) const ALL: [Self; 7] = [
        Self::Albedo,
        Self::WorldNormal,
        Self::Depth,
        Self::Roughness,
        Self::Metallic,
        Self::Occlusion,
        Self::Emission,
    ];
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Albedo => "Albedo",
            Self::WorldNormal => "World normal",
            Self::Depth => "Depth",
            Self::Roughness => "Roughness",
            Self::Metallic => "Metallic",
            Self::Occlusion => "Occlusion",
            Self::Emission => "Emission",
        }
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Camera {
    pub(crate) target: Vec3,
    pub(crate) yaw: f32,
    pub(crate) pitch: f32,
    pub(crate) distance: f32,
    /// Vertical focal length measured in viewport heights.
    pub(crate) focal: f32,
}
impl Camera {
    pub(crate) fn select_lod(
        self,
        hierarchy: &mut forge_io::ViewportMeshlets,
        height: u32,
        budget: usize,
    ) -> Result<forge_io::ViewportCut<'_>> {
        // Exact detail is the target; only a binding budget may coarsen it.
        let vertical = 2. * (0.5 / self.focal).atan().to_degrees();
        hierarchy.select(self.axes().0, vertical, height, 0., budget)
    }
    pub(crate) fn from_lens(lens: &forge_core::SceneCamera) -> Option<Self> {
        lens.validate().ok()?;
        let eye = lens.position - lens.target;
        let distance = eye.length();
        let horiz = eye.x.hypot(eye.z);
        let yaw = if horiz > 0. {
            eye.x.atan2(eye.z)
        } else if eye.y > 0. {
            std::f32::consts::PI
        } else {
            0.
        };
        let focal = 0.5 / (lens.fov_deg.to_radians() * 0.5).tan();
        (focal.is_finite() && focal > 0. && distance.is_finite() && distance > 0.).then(|| Self {
            target: lens.target,
            yaw,
            pitch: eye.y.atan2(horiz),
            distance,
            focal,
        })
    }
    pub(crate) fn fit(bounds: Aabb) -> Self {
        Self {
            target: bounds.center(),
            yaw: 0.7,
            pitch: 0.38,
            distance: bounds.size().length().max(0.02) * 1.22,
            focal: 1.10,
        }
    }
    pub(crate) fn axes(self) -> (Vec3, Vec3, Vec3, Vec3) {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        let forward = -Vec3::new(sy * cp, sp, cy * cp);
        // Derive the horizontal axis from yaw, including a straight-down
        // bookmark where crossing the forward vector with Y degenerates.
        let right = Vec3::new(cy, 0., -sy);
        let up = right.cross(forward);
        (self.target - forward * self.distance, right, up, forward)
    }
}
#[derive(Clone, Copy)]
struct Point {
    pos: Vec3,
    n: Vec3,
    curvature: f32,
    uv: Vec2,
    tangent: Vec4,
}
#[derive(Clone, Copy)]
struct Surface {
    base: Vec3,
    metal: f32,
    rough: f32,
    emit: Vec3,
    alpha: f32,
    transmit: f32,
}
impl From<&Material> for Surface {
    fn from(m: &Material) -> Self {
        Self {
            base: Vec3::from_array([m.base_color[0], m.base_color[1], m.base_color[2]])
                .clamp(Vec3::ZERO, Vec3::ONE),
            metal: m.metallic.clamp(0.0, 1.0),
            rough: m.roughness.clamp(0.05, 1.0),
            emit: m.emissive.into(),
            alpha: m.base_color[3].clamp(0.0, 1.0),
            transmit: m.transmission.clamp(0.0, 1.0),
        }
    }
}
#[derive(Clone, Copy)]
struct Triangle {
    v: [Point; 3],
    surf: Surface,
    normal: Vec3,
    part: usize,
}
#[derive(Clone, Copy)]
struct Projected {
    x: f32,
    y: f32,
    z: f32,
}
pub(crate) struct World {
    triangles: Vec<Triangle>,
    pub(crate) bounds: Aabb,
    pub(crate) atlas: Option<Arc<Atlas>>,
    part_atlases: Vec<Option<Atlas>>,
    detail: Option<Box<Refinement>>,
    fast: bool,
}

#[derive(Clone)]
pub(crate) struct Atlas {
    pub(crate) maps: Arc<BakedPbr>,
    pub(crate) color_override: Option<Arc<Vec<u8>>>,
}
impl Atlas {
    fn sample(&self, bytes: &[u8], uv: Vec2) -> Vec4 {
        // Baked shared atlas uses CLAMP_TO_EDGE in stock glTF. Preserve
        // bilinear seam padding in the interactive viewer as well.
        let w = self.maps.width as usize;
        let h = self.maps.height as usize;
        if w == 0 || h == 0 || bytes.len() != w * h * 4 {
            return Vec4::ONE;
        }
        let p = uv.clamp(Vec2::ZERO, Vec2::ONE) * Vec2::new(w as f32, h as f32) - Vec2::splat(0.5);
        let ix = p.x.floor();
        let iy = p.y.floor();
        let span = |n: f32, m: usize| (n as isize).clamp(0, m as isize - 1) as usize;
        let at = |x, y| {
            let k = (span(y, h) * w + span(x, w)) * 4;
            Vec4::from_array(
                bytes[k..k + 4]
                    .try_into()
                    .map_or([1.; 4], |a: [u8; 4]| a.map(|v| v as f32 / 255.)),
            )
        };
        at(ix, iy).lerp(at(ix + 1., iy), p.x - ix).lerp(
            at(ix, iy + 1.).lerp(at(ix + 1., iy + 1.), p.x - ix),
            p.y - iy,
        )
    }
}
impl World {
    pub(crate) fn bind_materials(&mut self, scene: &Scene, bindings: &forge_io::ViewportMaterials) {
        self.part_atlases = scene
            .parts
            .iter()
            .map(|part| {
                bindings.get(&part.id).map(|maps| Atlas {
                    maps: Arc::clone(maps),
                    color_override: None,
                })
            })
            .collect();
    }

    pub(crate) fn from_scene(scene: &Scene) -> Result<Self> {
        Self::with_atlas(scene, None, None, false)
    }
    pub(crate) fn with_atlas(
        scene: &Scene,
        tangents: Option<&[Vec<[f32; 4]>]>,
        atlas: Option<Arc<Atlas>>,
        fast: bool,
    ) -> Result<Self> {
        Self::from_cut(
            scene,
            tangents,
            atlas,
            fast,
            Self::scene_bounds(scene)?,
            None,
            None,
        )
    }
    pub(crate) fn scene_bounds(scene: &Scene) -> Result<Aabb> {
        Ok(scene.bounds()?.unwrap_or(Aabb {
            min: Vec3::splat(-0.5),
            max: Vec3::splat(0.5),
        }))
    }

    // Bind selected triangles directly to original vertices. No reconstructed
    // mesh, tangent remap or simplified bounding box enters the renderer.
    pub(crate) fn from_cut(
        scene: &Scene,
        tangents: Option<&[Vec<[f32; 4]>]>,
        atlas: Option<Arc<Atlas>>,
        fast: bool,
        bounds: Aabb,
        cut: Option<&forge_io::ViewportCut<'_>>,
        cache: Option<&[Vec<f32>]>,
    ) -> Result<Self> {
        let mut triangles =
            Vec::with_capacity(cut.map_or(0, |v| v.report.selected_triangles.min(262_144)));
        for (part, p) in scene.parts.iter().enumerate() {
            let matrix = scene.world_matrix(&p.id)?;
            let determinant = matrix.determinant();
            let normals = matrix.inverse().transpose();
            let surf = Surface::from(&p.material);
            let fresh;
            let curvature: &[f32] = if fast {
                &[]
            } else if let Some(stored) = cache {
                &stored[part]
            } else {
                fresh = forge_io::surface_curvature(&p.mesh);
                &fresh
            };
            let reduced = cut.and_then(|c| c.reduced_indices(part));
            let source = p
                .mesh
                .triangles()
                .take(if reduced.is_some() { 0 } else { usize::MAX });
            for ids in reduced.unwrap_or_default().iter().copied().chain(source) {
                if ids.iter().any(|&i| i as usize >= p.mesh.positions.len()) {
                    continue;
                }
                let pos = ids.map(|i| matrix.transform_point3(p.mesh.positions[i as usize]));
                let mut normal = (pos[1] - pos[0]).cross(pos[2] - pos[0]).normalize_or_zero();
                if determinant < 0.0 {
                    normal = -normal;
                }
                if normal == Vec3::ZERO || !normal.is_finite() {
                    continue;
                }
                let v = std::array::from_fn(|i| {
                    let n = p
                        .mesh
                        .normals
                        .get(ids[i] as usize)
                        .map(|&n| normals.transform_vector3(n).normalize_or_zero())
                        .filter(|n| n.is_finite() && n.length_squared() > 0.1)
                        .unwrap_or(normal);
                    Point {
                        pos: pos[i],
                        n,
                        curvature: curvature.get(ids[i] as usize).copied().unwrap_or(0.0),
                        uv: p
                            .mesh
                            .uvs
                            .get(ids[i] as usize)
                            .copied()
                            .unwrap_or(Vec2::ZERO),
                        tangent: tangents
                            .and_then(|x| x.get(part))
                            .and_then(|x| x.get(ids[i] as usize))
                            .map(|v| {
                                matrix
                                    .transform_vector3(Vec3::new(v[0], v[1], v[2]))
                                    .normalize_or_zero()
                                    .extend(v[3] * determinant.signum())
                            })
                            .unwrap_or(Vec4::ZERO),
                    }
                });
                triangles.push(Triangle {
                    v,
                    surf,
                    normal,
                    part,
                });
            }
        }
        Ok(Self {
            triangles,
            bounds,
            atlas,
            part_atlases: Vec::new(),
            detail: None,
            fast,
        })
    }
}
/// A transient camera cut never outlives this raster world. Every source
/// replacement (reload, sculpt update or accepted live delta) drops its
/// hierarchy and all vertex-domain caches together.
struct Refinement {
    meshlets: forge_io::ViewportMeshlets,
    tangents: Vec<Vec<[f32; 4]>>,
    curvature: Vec<Vec<f32>>,
}

impl World {
    pub(crate) fn release_detail(&mut self) {
        self.detail = None;
    }

    pub(crate) fn preview_detail(
        &mut self,
        scene: &Scene,
        camera: Camera,
        height: u32,
        budget: usize,
        tangents: impl FnOnce() -> Result<Vec<Vec<[f32; 4]>>>,
    ) -> Result<(Option<Self>, forge_io::ViewportBudget)> {
        if self.detail.is_none() {
            let meshlets = forge_io::ViewportMeshlets::new(scene)?;
            let tangents = tangents()?;
            let curvature = if self.fast {
                Vec::new()
            } else {
                scene
                    .parts
                    .iter()
                    .map(|p| forge_io::surface_curvature(&p.mesh))
                    .collect()
            };
            self.detail = Some(Box::new(Refinement {
                meshlets,
                tangents,
                curvature,
            }));
        }
        let source = self.detail.as_mut().expect("detail initialized above");
        let cut = camera.select_lod(&mut source.meshlets, height, budget)?;
        if cut.report.reduced_parts == 0 {
            return Ok((None, cut.report));
        }
        let mut proxy = Self::from_cut(
            scene,
            Some(&source.tangents),
            self.atlas.clone(),
            self.fast,
            self.bounds,
            Some(&cut),
            Some(&source.curvature),
        )?;
        proxy.part_atlases.clone_from(&self.part_atlases);
        Ok((Some(proxy), cut.report))
    }
}

fn edge(a: Projected, b: Projected, x: f32, y: f32) -> f32 {
    (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x)
}

// AgX data path: the same inset and analytic log contrast fitted in forge-render.
fn agx(x: Vec3) -> Vec3 {
    let inset = Vec3::new(
        x.dot(Vec3::new(0.54481477, 0.37378737, 0.08139788)),
        x.dot(Vec3::new(0.14041695, 0.7541376, 0.10544549)),
        x.dot(Vec3::new(0.08881039, 0.17887175, 0.73231786)),
    );
    let v = Vec3::from(inset.to_array().map(|x| {
        let d = ((x.max(1e-8) / 0.18).log2() * 1.12).clamp(-10.0, 6.5) * (2.4 / 16.5);
        let k = if d < 0.0 { 2.350438 } else { 1.6533328 };
        (0.4894371 + d / (1.0 + k * d.abs().powf(1.5)).powf(2.0 / 3.0))
            .max(0.0)
            .powf(2.4)
    }));
    let out = Vec3::new(
        v.dot(Vec3::new(1.9648863, -0.8559882, -0.10889895)),
        v.dot(Vec3::new(-0.29931286, 1.326398, -0.02708461)),
        v.dot(Vec3::new(-0.16435191, -0.23818421, 1.4025371)),
    );
    Vec3::splat(out.dot(Vec3::new(0.2126, 0.7152, 0.0722)))
        .lerp(out, 1.10)
        .clamp(Vec3::ZERO, Vec3::ONE)
}
fn pixel(c: Vec3) -> Color32 {
    let [r, g, b] = c
        .clamp(Vec3::ZERO, Vec3::ONE)
        .to_array()
        .map(|v| (v * 255.0 + 0.5) as u8);
    Color32::from_rgb(r, g, b)
}
fn display(c: Vec3) -> Color32 {
    pixel(agx(c).powf(1.0 / 2.2))
}

#[derive(Clone, Copy)]
struct ViewShade {
    eye: Vec3,
    right: Vec3,
    up: Vec3,
    mode: Mode,
    forward: Vec3,
    target_depth: f32,
}
fn shade(
    t: &Triangle,
    pos: Vec3,
    normal: Vec3,
    curvature: f32,
    view: ViewShade,
    selected: bool,
    painted: Option<(Surface, f32)>,
) -> Color32 {
    if let Mode::Aov(pass) = view.mode {
        let (s, ao) = painted.unwrap_or((t.surf, 1.));
        return match pass {
            Aov::Albedo => pixel(Vec3::from_array(s.base.to_array().map(|x| {
                if x <= 0.0031308 {
                    12.92 * x
                } else {
                    1.055 * x.powf(1. / 2.4) - 0.055
                }
            }))),
            Aov::WorldNormal => pixel(normal * 0.5 + Vec3::splat(0.5)),
            Aov::Depth => pixel(Vec3::splat(
                1. - (pos - view.eye).dot(view.forward) / (2. * view.target_depth),
            )),
            Aov::Roughness => pixel(Vec3::splat(s.rough)),
            Aov::Metallic => pixel(Vec3::splat(s.metal)),
            Aov::Occlusion => pixel(Vec3::splat(ao)),
            Aov::Emission => display(s.emit),
        };
    }
    let v = (view.eye - pos).normalize_or_zero();
    let normal = if normal.dot(v) < 0.0 { -normal } else { normal };
    let mode = view.mode;
    if mode == Mode::Curvature {
        let relaxed = Vec3::new(0.48, 0.51, 0.53);
        let color = if curvature < 0.0 {
            relaxed.lerp(
                Vec3::new(0.25, 0.38, 0.70),
                (-curvature * 2.7).clamp(0.0, 1.0),
            )
        } else {
            relaxed.lerp(
                Vec3::new(0.89, 0.44, 0.25),
                (curvature * 2.7).clamp(0.0, 1.0),
            )
        };
        let diffuse = 0.68
            + normal
                .dot(Vec3::new(-0.42, 0.78, 0.46).normalize())
                .max(0.0)
                * 0.31;
        return pixel(color * diffuse);
    }
    if mode == Mode::Clay {
        let camera_normal = Vec3::new(
            normal.dot(view.right),
            normal.dot(view.up),
            normal.dot(v).max(0.0),
        );
        let area_key = camera_normal
            .dot(Vec3::new(-0.37, 0.63, 0.68).normalize())
            .max(0.0);
        let rim = camera_normal
            .dot(Vec3::new(0.78, 0.52, 0.15).normalize())
            .max(0.0)
            .powi(3);
        let small_highlight = camera_normal
            .dot(Vec3::new(-0.25, 0.45, 0.86).normalize())
            .max(0.0)
            .powi(16);
        let cave = 1.0 - (-curvature).clamp(0.0, 1.0) * 0.54;
        let terracotta = Vec3::new(0.61, 0.31, 0.22) * (0.55 + 0.34 * area_key) * cave;
        return pixel(
            terracotta + Vec3::new(0.24, 0.18, 0.14) * (0.32 * rim + 0.22 * small_highlight),
        );
    }
    let (mut surf, ao) = painted.unwrap_or((t.surf, 1.));
    if mode == Mode::Wire {
        surf = Surface {
            base: Vec3::new(0.035, 0.044, 0.057),
            metal: 0.0,
            rough: 0.74,
            emit: Vec3::ZERO,
            alpha: 1.0,
            transmit: 0.0,
        };
    }
    let noise = (pos.dot(Vec3::new(87.1, 147.3, 204.6)).sin() * 734.37).sin() * 0.5 + 0.5;
    let rough = (surf.rough + (noise - 0.5) * 0.09).clamp(0.07, 1.0);
    let coarseness = (1.0 - t.normal.dot(normal).abs()).clamp(0.0, 1.0);
    let ambient = (0.12 + 0.13 * normal.y.max(0.0))
        * (1.0 - coarseness * 0.40)
        * (1.0 - (-curvature).clamp(0.0, 1.0) * 0.42)
        * ao;
    let mut color = surf.base * ambient;
    let f0 = Vec3::splat(0.04).lerp(surf.base, surf.metal);
    let lights = [
        (
            Vec3::new(-0.62, 0.88, 0.44).normalize(),
            Vec3::new(1.0, 0.84, 0.68) * 1.55,
        ),
        (
            Vec3::new(0.78, 0.38, 0.58).normalize(),
            Vec3::new(0.66, 0.81, 1.0) * 0.64,
        ),
        (
            Vec3::new(0.24, 0.67, -0.89).normalize(),
            Vec3::new(0.81, 0.90, 1.0) * 1.12,
        ),
    ];
    for (l, irr) in lights {
        let nl = normal.dot(l).max(0.0);
        if nl <= 0.0 {
            continue;
        }
        let h = (l + v).normalize_or_zero();
        let nh = normal.dot(h).max(0.0);
        let vh = v.dot(h).max(0.0);
        let nv = normal.dot(v).max(0.001);
        let a2 = rough.powi(4);
        let denom = nh * nh * (a2 - 1.0) + 1.0;
        let d = a2 / (std::f32::consts::PI * denom * denom).max(1e-6);
        let k = (rough + 1.0).powi(2) * 0.125;
        let g = (nv / (nv * (1.0 - k) + k)) * (nl / (nl * (1.0 - k) + k));
        let f = f0 + (Vec3::ONE - f0) * (1.0 - vh).powi(5);
        let spec = f * (d * g / (4.0 * nv * nl).max(0.001));
        let diff = surf.base
            * (1.0 - surf.metal)
            * (1.0 - surf.transmit * 0.6)
            * std::f32::consts::FRAC_1_PI;
        color += (diff + spec) * irr * nl;
    }
    let fresnel = (1.0 - normal.dot(v).max(0.0)).powi(4);
    color +=
        Vec3::new(0.25, 0.32, 0.43) * fresnel * (0.1 + surf.metal * 0.45 + surf.transmit * 0.35);
    color += surf.emit;
    if selected {
        color += Vec3::new(0.14, 0.070, 0.022) * (0.25 + fresnel * 0.75);
    }
    if surf.alpha < 1.0 {
        color = color.lerp(Vec3::new(0.035, 0.044, 0.057), 1.0 - surf.alpha);
    }
    display(color)
}

pub(crate) fn draw(
    world: &World,
    camera: Camera,
    mode: Mode,
    selected: Option<usize>,
    w: usize,
    h: usize,
) -> ColorImage {
    // Small first-frame textures are normally faster without spawning workers.
    let workers = if w * h >= 180_000 {
        std::thread::available_parallelism()
            .map_or(1, usize::from)
            .min(4)
    } else {
        1
    };
    draw_with_workers(world, camera, mode, selected, [w, h], workers)
}

fn draw_with_workers(
    world: &World,
    camera: Camera,
    mode: Mode,
    selected: Option<usize>,
    [w, h]: [usize; 2],
    workers: usize,
) -> ColorImage {
    let mut out = ColorImage::new([w, h], Color32::from_rgb(24, 26, 30));
    let mut depth = vec![f32::INFINITY; w * h];
    let (eye, right, up, forward) = camera.axes();
    let view = ViewShade {
        eye,
        right,
        up,
        mode,
        forward,
        target_depth: camera.distance,
    };
    let focal = h as f32 * camera.focal;
    let center = Vec2::new(w as f32 * 0.5, h as f32 * 0.5);
    let near = (camera.distance * 0.002).max(1e-5);
    let project = |p: Vec3| -> Option<Projected> {
        let p = p - eye;
        let z = p.dot(forward);
        (z > near).then(|| Projected {
            x: center.x + p.dot(right) * focal / z,
            y: center.y - p.dot(up) * focal / z,
            z,
        })
    };
    let bounds = world.bounds;
    let ext = bounds.size().max(Vec3::splat(0.01));
    let ground_y = bounds.min.y - ext.length() * 0.009;
    let floor_scale = ext.x.max(ext.z).max(0.01);
    let pad = (floor_scale * 0.16).max(0.002);
    let floor_center = bounds.center();
    let shadow_x = ext.x * 0.50 + pad;
    let shadow_z = ext.z * 0.50 + pad;
    let grid = floor_scale * 0.22;
    let floor_cutoff = (floor_scale / 0.14).powi(2);
    let columns: Vec<_> = (0..w)
        .map(|x| {
            let delta = x as f32 - center.x;
            (right * (delta / focal), (delta / w as f32).abs() * 0.032)
        })
        .collect();
    let render_floor_row = |y: usize, pixels: &mut [Color32], depth: &mut [f32]| {
        let yv = (center.y - y as f32) / focal;
        let gradient = (1.0 - y as f32 / h as f32).max(0.0);
        let up_ray = up * yv;
        // The horizontal camera axis lies in the ground plane, so depth at
        // the floor/row intersection is invariant across every column.
        let y_ray = forward.y + up_ray.y;
        let floor_depth = if y_ray < -0.0001 {
            (ground_y - eye.y) / y_ray
        } else {
            f32::NEG_INFINITY
        };
        if floor_depth > near {
            depth.fill(floor_depth);
        }
        for (x, &(right_ray, radial)) in columns.iter().enumerate() {
            let mut color = Vec3::new(0.080, 0.087, 0.102) + Vec3::splat(gradient * 0.046 - radial);
            if floor_depth > near {
                let p = eye + (forward + right_ray + up_ray) * floor_depth - floor_center;
                let distance_squared = p.x * p.x + p.z * p.z;
                if distance_squared < floor_cutoff {
                    let shadow = (-((p.x / shadow_x).powi(2) + (p.z / shadow_z).powi(2))).exp();
                    let distance = distance_squared.sqrt() / floor_scale;
                    let fade = (1.0 - distance * 0.14).clamp(0.0, 1.0);
                    let gx = p.x / grid;
                    let gz = p.z / grid;
                    let dx = (gx - gx.round()).abs();
                    let dz = (gz - gz.round()).abs();
                    let line =
                        ((0.024 - dx.min(dz)) * 28.0).clamp(0.0, 0.34) / (1.0 + distance * 0.27);
                    color = color.lerp(
                        Vec3::new(0.164, 0.173, 0.194) * (1.0 - 0.55 * shadow)
                            + Vec3::splat(line * 0.099),
                        fade,
                    );
                }
            }
            pixels[x] = pixel(color);
        }
    };
    // Near-camera clipping is unnecessary at normal orbit distance and rejected here to avoid
    // numerical blow-ups if the user pans inside the mesh.
    // Project geometry once. Independent row ranges share this read-only list
    // and keep a private disjoint color/depth slice, so their ordering and
    // visibility are identical to the single-threaded raster.
    let mut projected = Vec::with_capacity(world.triangles.len());
    for tri in &world.triangles {
        let [Some(a), Some(b), Some(c)] = tri.v.map(|p| project(p.pos)) else {
            continue;
        };
        let area = edge(a, b, c.x, c.y);
        if area.abs() < 0.05 {
            continue;
        }
        let left = a.x.min(b.x.min(c.x)).floor().max(0.0) as usize;
        let right = a.x.max(b.x.max(c.x)).ceil().min(w as f32 - 1.0);
        let top = a.y.min(b.y.min(c.y)).floor().max(0.0) as usize;
        let bottom = a.y.max(b.y.max(c.y)).ceil().min(h as f32 - 1.0);
        if right < left as f32 || bottom < top as f32 {
            continue;
        }
        let chosen = selected == Some(tri.part);
        let reciprocal = [a.z.recip(), b.z.recip(), c.z.recip()];
        projected.push((
            tri,
            [a, b, c],
            area,
            [left, right as usize, top, bottom as usize],
            chosen,
            reciprocal,
        ));
    }
    let render_rows = |start: usize, pixels: &mut [Color32], depth: &mut [f32]| {
        let end = start + pixels.len() / w;
        for (y, (pixels, depth)) in pixels
            .chunks_exact_mut(w)
            .zip(depth.chunks_exact_mut(w))
            .enumerate()
        {
            if matches!(mode, Mode::Aov(_)) {
                pixels.fill(Color32::BLACK);
            } else {
                render_floor_row(start + y, pixels, depth);
            }
        }
        for &(tri, [a, b, c], area, [left, right, top, bottom], chosen, reciprocal) in &projected {
            let y0 = top.max(start);
            let y1 = (bottom + 1).min(end);
            for y in y0..y1 {
                for x in left..=right {
                    let px = x as f32 + 0.5;
                    let py = y as f32 + 0.5;
                    let wa = edge(b, c, px, py) / area;
                    let wb = edge(c, a, px, py) / area;
                    let wc = 1.0 - wa - wb;
                    if wa < 0.0 || wb < 0.0 || wc < 0.0 {
                        continue;
                    }
                    let weights = [wa * reciprocal[0], wb * reciprocal[1], wc * reciprocal[2]];
                    let z = (weights[0] + weights[1] + weights[2]).recip();
                    let i = (y - start) * w + x;
                    if z >= depth[i] {
                        continue;
                    }
                    depth[i] = z;
                    let pos = (tri.v[0].pos * weights[0]
                        + tri.v[1].pos * weights[1]
                        + tri.v[2].pos * weights[2])
                        * z;
                    let mut normal = (tri.v[0].n * weights[0]
                        + tri.v[1].n * weights[1]
                        + tri.v[2].n * weights[2])
                        .normalize_or_zero();
                    let mut bend = (tri.v[0].curvature * weights[0]
                        + tri.v[1].curvature * weights[1]
                        + tri.v[2].curvature * weights[2])
                        * z;
                    let maps = world
                        .atlas
                        .as_deref()
                        .or_else(|| world.part_atlases.get(tri.part).and_then(Option::as_ref));
                    let painted = if let Some(a) = maps {
                        let uv = (tri.v[0].uv * weights[0]
                            + tri.v[1].uv * weights[1]
                            + tri.v[2].uv * weights[2])
                            * z;
                        if mode == Mode::Curvature && !a.maps.curvature.is_empty() {
                            bend = a.sample(&a.maps.curvature, uv).x * 2. - 1.;
                        }
                        if matches!(mode, Mode::Studio | Mode::Aov(_)) {
                            let mut f = tri.surf;
                            let color = a.sample(
                                a.color_override.as_deref().unwrap_or(&a.maps.base_color),
                                uv,
                            );
                            let linear = |x: f32| {
                                if x <= 0.04045 {
                                    x / 12.92
                                } else {
                                    ((x + 0.055) / 1.055).powf(2.4)
                                }
                            };
                            f.base = Vec3::new(linear(color.x), linear(color.y), linear(color.z))
                                * f.base;
                            f.alpha *= color.w;
                            let orm = a.sample(&a.maps.metallic_roughness, uv);
                            f.rough = (orm.y * f.rough).clamp(0.05, 1.);
                            f.metal *= orm.z;
                            let tangent = (tri.v[0].tangent * weights[0]
                                + tri.v[1].tangent * weights[1]
                                + tri.v[2].tangent * weights[2])
                                * z;
                            let t = (tangent.truncate() - normal * tangent.truncate().dot(normal))
                                .normalize_or_zero();
                            if t != Vec3::ZERO && !a.maps.normal.is_empty() {
                                let b = normal.cross(t) * tangent.w.signum();
                                let nm = a.sample(&a.maps.normal, uv).truncate() * 2. - Vec3::ONE;
                                normal = (t * nm.x + b * nm.y + normal * nm.z).normalize_or_zero();
                            }
                            Some((f, a.sample(&a.maps.ao, uv).x))
                        } else {
                            None
                        }
                    } else {
                        None
                    };
                    pixels[i] = shade(tri, pos, normal, bend, view, chosen, painted);
                }
            }
        }
    };
    if workers == 1 {
        render_rows(0, &mut out.pixels, &mut depth);
    } else {
        let stripe_rows = h.div_ceil(workers);
        let stripe = stripe_rows * w;
        let end = stripe.min(depth.len());
        let (first_pixels, remaining_pixels) = out.pixels.split_at_mut(end);
        let (first_depth, remaining_depth) = depth.split_at_mut(end);
        // Render one stripe here too, so the caller's CPU is not left waiting.
        std::thread::scope(|scope| {
            for (i, (pixels, depth)) in remaining_pixels
                .chunks_mut(stripe)
                .zip(remaining_depth.chunks_mut(stripe))
                .enumerate()
            {
                let render_rows = &render_rows;
                scope.spawn(move || render_rows((i + 1) * stripe_rows, pixels, depth));
            }
            render_rows(0, first_pixels, first_depth);
        });
    }
    for &(_, t, _, _, chosen, _) in projected.iter().filter(|_| mode == Mode::Wire) {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let steps =
                ((b.x - a.x).abs().max((b.y - a.y).abs()).ceil() as usize).clamp(1, w.max(h) * 4);
            for i in 0..=steps {
                let t = i as f32 / steps as f32;
                let x = (a.x * (1.0 - t) + b.x * t).round();
                let y = (a.y * (1.0 - t) + b.y * t).round();
                if x < 0.0 || y < 0.0 || x >= w as f32 || y >= h as f32 {
                    continue;
                }
                let z = (a.z.recip() * (1.0 - t) + b.z.recip() * t).recip();
                let i = y as usize * w + x as usize;
                if z <= depth[i] + z * 0.006 {
                    out.pixels[i] = if chosen {
                        Color32::from_rgb(225, 164, 92)
                    } else {
                        Color32::from_rgb(152, 165, 177)
                    };
                }
            }
        }
    }
    out
}

impl World {
    /// First visible triangle under the actual perspective projection, independent of display DPI.
    pub(crate) fn pick_uv(
        &self,
        camera: Camera,
        delta: eframe::egui::Vec2,
        height: f32,
    ) -> Option<Vec2> {
        let (eye, right, up, forward) = camera.axes();
        let ray = forward + (right * delta.x - up * delta.y) / (camera.focal * height);
        let mut distance = f32::INFINITY;
        let mut hit = None;
        for t in &self.triangles {
            let [a, b, c] = t.v;
            let e1 = b.pos - a.pos;
            let e2 = c.pos - a.pos;
            let p = ray.cross(e2);
            let det = e1.dot(p);
            if det.abs() < 1e-14 {
                continue;
            }
            let s = eye - a.pos;
            let u = s.dot(p) / det;
            let q = s.cross(e1);
            let v = ray.dot(q) / det;
            let d = e2.dot(q) / det;
            if u >= 0.0 && v >= 0.0 && u + v <= 1.0 && d > camera.distance * 0.002 && d < distance {
                distance = d;
                hit = Some(a.uv * (1. - u - v) + b.uv * u + c.uv * v);
            }
        }
        hit
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_core::{Mesh, Part};
    #[test]
    fn camera_bookmarks_preserve_lens_and_overhead_basis() {
        for position in [Vec3::new(-4., 2., 7.), Vec3::Y * 6., Vec3::NEG_Y * 3.] {
            let lens = forge_core::SceneCamera {
                position,
                target: Vec3::ZERO,
                fov_deg: 60.,
                ..Default::default()
            };
            let camera = Camera::from_lens(&lens).unwrap();
            assert!((camera.focal - 0.8660254).abs() < 1e-5);
            let (eye, right, up, forward) = camera.axes();
            assert!(eye.distance(position) < 1e-5);
            assert!((right.length() - 1.).abs() < 1e-5 && (up.length() - 1.).abs() < 1e-5);
            assert!(forward.dot(right).abs() < 1e-5 && forward.dot(up).abs() < 1e-5);
        }
        assert!(Camera::from_lens(&forge_core::SceneCamera {
            position: Vec3::ZERO,
            ..Default::default()
        })
        .is_none());
    }
    #[test]
    fn renders_real_geometry_and_shading_modes() {
        let s = Scene {
            name: "raster fixture".into(),
            parts: vec![Part {
                id: "sample".into(),
                mesh: Mesh {
                    positions: vec![
                        Vec3::new(-1.0, -1.0, 0.0),
                        Vec3::new(1.0, -1.0, 0.0),
                        Vec3::Y,
                    ],
                    faces: vec![vec![0, 1, 2]],
                    normals: vec![Vec3::Z; 3],
                    uvs: vec![],
                },
                ..Part::default()
            }],
            ..Default::default()
        };
        let world = World::from_scene(&s).unwrap();
        let camera = Camera::fit(world.bounds);
        let studio = draw(&world, camera, Mode::Studio, None, 128, 96);
        let clay = draw(&world, camera, Mode::Clay, None, 128, 96);
        let wire = draw(&world, camera, Mode::Wire, Some(0), 128, 96);
        let heat = draw(&world, camera, Mode::Curvature, None, 128, 96);
        // Fragment ordering, floor depth and wire occlusion are independent
        // of stripe boundaries, including non-divisible framebuffer heights.
        for mode in [Mode::Studio, Mode::Clay, Mode::Curvature, Mode::Wire]
            .into_iter()
            .chain(Aov::ALL.map(Mode::Aov))
        {
            let render =
                |workers| draw_with_workers(&world, camera, mode, Some(0), [127, 97], workers);
            assert_eq!(render(1).pixels, render(4).pixels);
        }
        assert_ne!(heat.pixels, clay.pixels);
        assert!(
            studio
                .pixels
                .iter()
                .zip(&clay.pixels)
                .filter(|(a, b)| a != b)
                .count()
                > 100
        );
        assert!(wire.pixels.contains(&Color32::from_rgb(225, 164, 92)));
    }
}
