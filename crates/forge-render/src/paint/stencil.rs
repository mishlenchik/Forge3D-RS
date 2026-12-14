use forge_core::{ForgeError, Result, Vec3};
/// L8, top down, or procedural staggered scale crescents. Both repeat.
#[derive(Clone, Debug)]
pub enum Stencil {
    Image {
        pixels: Vec<u8>,
        width: usize,
        height: usize,
    },
    Crescents,
    Stripes,
}
#[derive(Clone, Debug, Default)]
pub struct LayerFx {
    pub soft_light: bool,
    pub stencil: Option<Stencil>,
    /// World-space projection vectors in cycles / metre.
    pub u: Vec3,
    pub v: Vec3,
}
impl LayerFx {
    pub(super) fn validate(&self) -> Result<()> {
        if self.stencil.is_some()
            && (!self.u.is_finite()
                || !self.v.is_finite()
                || self.u.cross(self.v).length_squared() < 1e-14)
        {
            return Err(ForgeError("degenerate stencil projection".into()));
        }
        if let Some(Stencil::Image {
            pixels,
            width,
            height,
        }) = &self.stencil
        {
            if !(1..=8192).contains(width)
                || !(1..=8192).contains(height)
                || *width * *height != pixels.len()
            {
                return Err(ForgeError("invalid linear stencil mask".into()));
            }
        }
        Ok(())
    }
    pub(super) fn sample(&self, p: Vec3) -> f32 {
        let u = p.dot(self.u);
        let v = p.dot(self.v);
        let fract = |x: f32| x - x.floor();
        match &self.stencil {
            None => 1.,
            Some(Stencil::Image {
                pixels,
                width,
                height,
            }) => {
                let x = ((fract(u) * *width as f32) as usize).min(width - 1);
                let y = ((fract(v) * *height as f32) as usize).min(height - 1);
                pixels[y * width + x] as f32 / 255.
            }
            Some(Stencil::Crescents) => {
                let x = fract(u + v.floor() * 0.5) - 0.5;
                let y = fract(v);
                let distance = (y - 0.68 + 1.4 * x * x).abs();
                (1.1 - 5.4 * distance).clamp(0., 1.)
            }
            Some(Stencil::Stripes) => ((fract(u + v * 0.24) - 0.5).abs() * 5. - 0.75).clamp(0., 1.),
        }
    }
}
/// W3C Soft Light compositing on straight linear color.
pub fn soft_light(base: Vec3, ink: Vec3) -> Vec3 {
    let d = Vec3::select(
        base.cmple(Vec3::splat(0.25)),
        ((16. * base - 12.) * base + 4.) * base,
        base.powf(0.5),
    );
    Vec3::select(
        ink.cmple(Vec3::splat(0.5)),
        base - (1. - 2. * ink) * base * (1. - base),
        base + (2. * ink - 1.) * (d - base),
    )
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mask_repeat_and_softlight() {
        let fx = LayerFx {
            soft_light: true,
            u: Vec3::X,
            v: Vec3::Y,
            stencil: Some(Stencil::Image {
                pixels: vec![0, 255],
                width: 2,
                height: 1,
            }),
        };
        assert_eq!(fx.sample(Vec3::new(-0.1, 0., 0.)), 1.);
        assert_eq!(fx.sample(Vec3::new(0.1, 0., 0.)), 0.);
        let b = Vec3::splat(0.3);
        assert_eq!(soft_light(b, Vec3::splat(0.5)), b);
        assert!(soft_light(b, Vec3::ONE).x > 0.5 && soft_light(b, Vec3::ZERO).x < 0.1);
    }
}
