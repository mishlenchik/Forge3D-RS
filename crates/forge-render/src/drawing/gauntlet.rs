use super::*;
use crate::stage7::*;
use forge_core::{BakedPbr, Scene};
use std::path::Path;
pub fn gauntlet_sheet(
    path: &Path,
    program: &GraphProgram,
    [guides, cage, rest, pose]: [&Scene; 4],
    maps: &BakedPbr,
    loops: &[f32],
    digest: &str,
) -> Result<()> {
    let fingerprint = digest
        .get(..12)
        .filter(|x| x.bytes().all(|v| v.is_ascii_hexdigit()))
        .ok_or_else(|| ForgeError("bad fingerprint".into()))?;
    let font = FontRef::try_from_slice(include_bytes!("../../assets/LiberationSans-Bold.ttf"))
        .map_err(|_| ForgeError("font".into()))?;
    const W: usize = 1110;
    const H: usize = 514;
    let (width, height) = (W * 2 + 104, H * 2 + 354);
    let mut out = Canvas {
        pixels: [12, 16, 24].repeat(width * height),
        width,
        height,
        font,
    };
    let p = Vec2::new;
    let orange = [255, 133, 72];
    let ice = [128, 193, 245];
    out.label(p(46., 66.), "BARRAMUNDI", 63., WHITE);
    out.label(p(456., 65.), " /   DIRTY GLB GAUNTLET", 38., ice);
    let credit = format!(
        "FORGE3D     /     STAGE 07          •          INPUT   {}",
        fingerprint.to_ascii_uppercase()
    );
    out.label(
        p(width as f32 - 49. - out.measure(&credit, 27.), 63.),
        &credit,
        27.,
        GREY,
    );
    let faces = &cage.parts[0].mesh.faces;
    let frac = faces.iter().filter(|f| f.len() == 4).count() as f32 / faces.len() as f32 * 100.;
    let floor = pose
        .bounds()?
        .ok_or_else(|| ForgeError("missing ground sample".into()))?
        .min
        .y;
    if floor.abs() > 0.0000005 {
        return Err(ForgeError(format!("floor contact not locked: {floor}")));
    }
    let titles = [
        "IMPORT   /   SKETCH 3D",
        "RETOPOLOGY   /   JOINT LOOPS",
        "PAINT STUDIO   /   SURFACE",
        "RIG   /   CLOTH CONTACT",
    ];
    let data = [
        format!(
            "{} TRI   •   {} GUIDES",
            guides.parts[0].mesh.triangle_count(),
            guides.parts.len() - 1
        ),
        format!("{frac:.2}% QUADS   •   {} CUT PLANES", loops.len()),
        "SMUDGE   +   STENCILS   •   WGSL / SSS".into(),
        format!("SPRING STRAP   •   {:.0} MM FLOOR", floor.abs() * 1000.),
    ];
    let shots = [
        (guides, Shot::Guides),
        (cage, Shot::Wire(loops)),
        (rest, Shot::Paint(maps)),
        (pose, Shot::Paint(maps)),
    ];
    for (idx, (scene, shot)) in shots.into_iter().enumerate() {
        let x = 44 + (idx % 2) * (W + 16);
        let y = 104 + (idx / 2) * (H + 90);
        let img = gauntlet_rgb(scene, shot, program, W, H, None)?;
        for row in 0..H {
            let off = ((y + row) * width + x) * 3;
            out.pixels[off..off + 3 * W].copy_from_slice(&img[row * 3 * W..(row + 1) * 3 * W]);
        }
        let (x, y) = (x as f32, (y + H) as f32);
        out.rect(p(x, y), p(W as f32, 69.), [25, 32, 43]);
        out.rect(p(x, y), p(6., 69.), if idx < 2 { ice } else { orange });
        out.label(
            p(x + 24., y + 45.),
            &format!("0{}", idx + 1),
            34.,
            if idx < 2 { ice } else { orange },
        );
        out.label(p(x + 83., y + 44.), titles[idx], 29., WHITE);
        out.label(
            p(x + W as f32 - out.measure(&data[idx], 23.) - 23., y + 44.),
            &data[idx],
            23.,
            GREY,
        );
    }
    let footer="SOURCE   /   MICROSOFT • KHRONOS SAMPLE ASSETS     /     CC0     +     CONTROLLED IMPORT FAULTS";
    out.label(p(44., height as f32 - 38.), footer, 23., GREY);
    let backend = format!(
        "SHADED ON   /   {} • {}",
        program.adapter().name,
        program.adapter().backend
    );
    out.label(
        p(
            width as f32 - out.measure(&backend, 22.) - 44.,
            height as f32 - 38.,
        ),
        &backend,
        22.,
        ice,
    );
    crate::save_png(
        path,
        &crate::RenderOptions {
            width: width as u32,
            height: height as u32,
        },
        &out.pixels,
    )
}
