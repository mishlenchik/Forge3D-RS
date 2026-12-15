//! Scene diagnostics use the same local transforms as rendering, but do not
//! round each parent-child composition or each transformed vertex back to
//! f32. At kilometre offsets, that would discard sub-millimetre contacts.
use super::{check, ForgeError, Result, Scene};
use forge_core::Part;
use glam::{DMat4, DVec3};
use std::collections::BTreeMap;

/// Resolve paths lazily, including non-geometric ancestors. Siblings reuse
/// the exact same parent matrix even when the parent follows them on disk.
pub(crate) struct Worlds<'a> {
    parts: BTreeMap<&'a str, (&'a Part, Option<DMat4>)>,
    path: Vec<&'a Part>,
}
impl<'a> Worlds<'a> {
    pub fn new(scene: &'a Scene) -> Self {
        let mut parts = BTreeMap::new();
        for p in &scene.parts {
            parts.entry(p.id.as_str()).or_insert((p, None));
        }
        Self {
            parts,
            path: Vec::new(),
        }
    }
    pub fn matrix(&mut self, mut id: &'a str) -> Result<DMat4> {
        self.path.clear();
        let mut world = loop {
            let &(part, cached) = self
                .parts
                .get(id)
                .ok_or_else(|| ForgeError(format!("unknown part {id}")))?;
            if let Some(m) = cached {
                break m;
            }
            if self.path.len() >= self.parts.len() {
                return Err(ForgeError(format!("scene graph cycle at {id}")));
            }
            self.path.push(part);
            let Some(parent) = part.parent.as_deref() else {
                break DMat4::IDENTITY;
            };
            id = parent;
        };
        for p in self.path.iter().rev() {
            world *= p.transform.matrix().as_dmat4();
            check(world.as_mat4().is_finite(), "non-finite world transform")?;
            self.parts
                .get_mut(p.id.as_str())
                .expect("ancestor came from this scene")
                .1 = Some(world);
        }
        Ok(world)
    }
}

/// Conservative world and oriented bounds for both scene report paths.
/// Public Obb values remain f32; never round-trip through them before the
/// triangle narrow phase.
#[derive(Clone, Copy)]
pub(crate) struct Bounds64 {
    pub min: DVec3,
    pub max: DVec3,
    center: DVec3,
    axes: [DVec3; 3],
    half: DVec3,
}
impl Bounds64 {
    pub fn fit(world: DMat4, mut points: impl Iterator<Item = DVec3>) -> Result<Self> {
        let unit = |v: DVec3| {
            v.try_normalize()
                .ok_or_else(|| ForgeError("singular transform".into()))
        };
        let x = unit(world.x_axis.truncate())?;
        let z = unit(x.cross(world.y_axis.truncate()))?;
        let y = z.cross(x);
        let origin = points
            .next()
            .ok_or_else(|| ForgeError("empty bounds".into()))?;
        let (mut min, mut max) = (origin, origin);
        let (mut lo, mut hi) = (DVec3::ZERO, DVec3::ZERO);
        check(origin.as_vec3().is_finite(), "non-finite world transform")?;
        for p in points {
            check(p.as_vec3().is_finite(), "non-finite world transform")?;
            min = min.min(p);
            max = max.max(p);
            let d = p - origin;
            let local = DVec3::new(d.dot(x), d.dot(y), d.dot(z));
            lo = lo.min(local);
            hi = hi.max(local);
        }
        let mid = (lo + hi) * 0.5;
        Ok(Self {
            min,
            max,
            center: origin + x * mid.x + y * mid.y + z * mid.z,
            axes: [x, y, z],
            half: (hi - lo) * 0.5,
        })
    }
    fn radius(&self, n: DVec3) -> f64 {
        self.half
            .dot(DVec3::from_array(self.axes.map(|v| v.dot(n).abs())))
    }
    pub fn penetration(&self, b: &Self) -> f64 {
        let delta = b.center - self.center;
        let cross = self
            .axes
            .into_iter()
            .flat_map(|a| b.axes.map(|v| a.cross(v)));
        let depth = self
            .axes
            .into_iter()
            .chain(b.axes)
            .chain(cross)
            .filter(|v| v.length_squared() > 1e-24)
            .map(|v| {
                let n = v.normalize();
                self.radius(n) + b.radius(n) - delta.dot(n).abs()
            })
            .fold(f64::INFINITY, f64::min);
        // A shared point may differ by a few f64 ulps after projection.
        // Keep exact contact as a candidate, even at zero user tolerance.
        let scale = (self.center.abs() + b.center.abs() + self.half + b.half).max_element();
        if depth.abs() <= 16. * f64::EPSILON * scale {
            0.
        } else {
            depth
        }
    }
}
