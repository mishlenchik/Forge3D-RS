//! Shared-camera motion proof. Only the contact sheet gets the annotations;
//! individual frame sequences are unmodified AgX studio renders.
use super::*;
use crate::{save_png, RenderOptions};
use forge_core::{Aabb, GpuAdapterInfo, Scene};
use std::{path::Path, time::Instant};
mod jumper;
pub struct StripReport {
    pub adapter: GpuAdapterInfo,
    /// CPU model assembly, geometry rasterization, studio shading and blocking
    /// readback. PNG writes, annotations and device initialization in total_ms.
    pub frame_ms: Vec<f64>,
    pub total_ms: f64,
}
pub fn checkpoint_strip(path: &Path, strict_rtx: bool) -> Result<StripReport> {
    let poses = jumper::poses()?;
    render_animation_strip(&poses, path, 560, 496, strict_rtx)
}
pub fn render_animation_strip(
    frames: &[Scene],
    path: &Path,
    width: u32,
    height: u32,
    strict_rtx: bool,
) -> Result<StripReport> {
    let start = Instant::now();
    if !(1..=48).contains(&frames.len())
        || !(96..=2048).contains(&width)
        || !(96..=2048).contains(&height)
        || width * height * frames.len() as u32 > 30_000_000
    {
        return Err(ForgeError(
            "strip requires 1..48 samples of 96..2048px, 30 megapixels maximum".into(),
        ));
    }
    let bounds = frames
        .iter()
        .map(|f| f.bounds()?.ok_or_else(|| ForgeError("empty pose".into())))
        .collect::<Result<Vec<_>>>()?;
    let all = bounds.iter().copied().reduce(Aabb::union).unwrap();
    let scale = all.size().max_element();
    if !scale.is_finite() || scale <= 0. {
        return Err(ForgeError("empty pose bounds".into()));
    }
    let normalized = Aabb {
        min: (all.min - all.center()) / scale,
        max: (all.max - all.center()) / scale,
    };
    let (cam, _, _) = raster::Camera::fit_points(
        normalized.corners().into_iter(),
        Vec3::new(-0.34, 0.17, 1.),
        0.,
        Vec2::new(width as f32, height as f32),
        0.83,
        0.50,
    );
    let mut studio = if strict_rtx {
        #[cfg(feature = "gpu")]
        {
            Studio::hardware(Some((0x10de, "RTX 4060")))?
        }
        #[cfg(not(feature = "gpu"))]
        {
            return Err(ForgeError("RTX 4060 requires gpu feature".into()));
        }
    } else {
        Studio::new()
    };
    let dir = path.with_extension("frames");
    std::fs::create_dir_all(&dir)?;
    let (w, h) = (width as usize, height as usize);
    let cols = if frames.len() == 6 {
        3
    } else if frames.len() == 12 {
        4
    } else {
        (frames.len() as f64).sqrt().ceil() as usize
    };
    let rows = frames.len().div_ceil(cols);
    let u = (w as f32 / 560.).clamp(0.55, 1.8);
    let gap = (12. * u) as usize;
    let label = (50. * u) as usize;
    let headline = (89. * u) as usize;
    let mut canvas = Canvas {
        font: FontRef::try_from_slice(include_bytes!("../../assets/LiberationSans-Bold.ttf"))
            .map_err(|_| ForgeError("missing font".into()))?,
        width: cols * (w + gap) + gap,
        height: headline + rows * (h + label + gap) + gap,
        pixels: vec![],
    };
    canvas.pixels = [12, 16, 22].repeat(canvas.width * canvas.height);
    let proof = frames.len() == 6 && frames.iter().all(|s| s.name.starts_with("KESTREL / "));
    let title = if proof {
        "KESTREL    /    LANDING STUDY"
    } else {
        "MOTION    /    SEQUENCE"
    };
    let text = canvas.fit(title, 32. * u, canvas.width as f32 * 0.6);
    canvas.label(Vec2::new(26., 53.) * u, &text, 32. * u, WHITE);
    if canvas.width as f32 > 900. * u {
        let note = if proof {
            "STEPPED    /    BEZIER                      24 FPS       +       SOLE TRACK"
        } else {
            "SHARED CAMERA       /       LOWER BOUND TRACK"
        };
        canvas.label(
            Vec2::new(
                canvas.width as f32 - canvas.measure(note, 20. * u) - 24. * u,
                51. * u,
            ),
            note,
            20. * u,
            GREY,
        );
    }
    let soles = frames
        .iter()
        .zip(&bounds)
        .map(|(s, b)| {
            let a = s
                .part("sole-1")
                .map(|part| s.part_world_bounds(&part.id))
                .transpose()?
                .flatten()
                .unwrap_or(*b);
            Ok(Vec3::new(a.center().x, a.min.y, a.center().z))
        })
        .collect::<Result<Vec<_>>>()?;
    let floor = soles.iter().map(|p| p.y).fold(f32::INFINITY, f32::min);
    let track = soles
        .iter()
        .map(|&p| cam.project((p - all.center()) / scale).truncate())
        .collect::<Vec<_>>();
    let trail = if proof {
        (24..=68)
            .map(|f| {
                jumper::sole(f as f32 * 0.25, -1)
                    .map(|p| cam.project((p - all.center()) / scale).truncate())
            })
            .collect::<Result<Vec<_>>>()?
    } else {
        track.clone()
    };
    let mut times = Vec::new();
    for (i, scene) in frames.iter().enumerate() {
        let mark = Instant::now();
        let mut model = Model::in_space(scene, Some(all))?;
        model.min_z = normalized.min.y;
        let frame = raster::fixed_frame(&model, cam, w, h, &mut studio, None);
        #[cfg(feature = "gpu")]
        if strict_rtx {
            studio.verified_hardware()?;
        }
        times.push(mark.elapsed().as_secs_f64() * 1000.);
        save_png(
            &dir.join(format!("frame_{:02}.png", i + 1)),
            &RenderOptions { width, height },
            &frame.rgb,
        )?;
        let x = gap + (i % cols) * (gap + w);
        let y = headline + (i / cols) * (gap + h + label);
        let origin = Vec2::new(x as f32, y as f32);
        for r in 0..h {
            let off = ((y + r) * canvas.width + x) * 3;
            canvas.pixels[off..off + 3 * w].copy_from_slice(&frame.rgb[3 * r * w..3 * (r + 1) * w]);
        }
        let lift = soles[i].y - floor;
        let planted = lift.abs() < 1e-4;
        let cyan = [64, 197, 255];
        let ink = if planted { cyan } else { ACCENT };
        for pair in trail.windows(2) {
            let d = pair[1] - pair[0];
            let n = if proof {
                1
            } else {
                (d.length() / (8. * u)).ceil() as usize
            };
            for j in 0..n {
                canvas.dot(origin + pair[0] + d * (j as f32 / n as f32), u * 1.38, GREY)
            }
        }
        for &p in &track {
            canvas.dot(origin + p, 2.6 * u, GREY)
        }
        let at = origin + track[i];
        canvas.dot(at, 7. * u, BLACK);
        canvas.dot(at, 4.6 * u, ink);
        if planted {
            canvas.line(at - Vec2::X * u * 34., at + Vec2::X * u * 34., 2. * u, ink);
        }
        let strip = origin + Vec2::Y * h as f32;
        canvas.rect(strip, Vec2::new(w as f32, label as f32), [28, 35, 45]);
        canvas.rect(strip, Vec2::new(5. * u, label as f32), ink);
        let note = if planted && proof {
            "LOCK   0 mm".to_string()
        } else {
            format!("+{:.0} mm", lift * 1000.)
        };
        let heading = if proof {
            scene.name.trim_start_matches("KESTREL / ").to_string()
        } else {
            format!("FRAME   {:02}", i + 1)
        };
        let note_w = canvas.measure(&note, 20. * u);
        let trimmed = canvas.fit(&heading, 22. * u, w as f32 - note_w - u * 60.);
        canvas.label(strip + Vec2::new(20., 32.) * u, &trimmed, 22. * u, WHITE);
        canvas.label(
            strip + Vec2::new(w as f32 - 16. * u - note_w, 32. * u),
            &note,
            20. * u,
            ink,
        );
    }
    save_png(
        path,
        &RenderOptions {
            width: canvas.width as u32,
            height: canvas.height as u32,
        },
        &canvas.pixels,
    )?;
    Ok(StripReport {
        adapter: studio.adapter(),
        frame_ms: times,
        total_ms: start.elapsed().as_secs_f64() * 1000.,
    })
}
