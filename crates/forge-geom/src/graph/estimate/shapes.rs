//! Analytic counts for ring bridges, UV spheres, sweeps and lofts.
use super::{At, Forecast, MeshEstimate, VERTICES};
use crate::{finite, Primitive};
impl At {
    fn profile_check(&self, result: Forecast<()>, field: &str) -> Forecast<()> {
        result.map_err(|mut issue| {
            issue.message = format!("geometry node {}: {}", self.0, issue.message);
            issue.under(&format!("/nodes/{}{field}", self.0))
        })
    }

    fn grid(&self, rows: u64, columns: u64, field: &str) -> Forecast<()> {
        let points = rows.saturating_mul(columns);
        let limit = VERTICES / 2;
        if points > limit {
            return Err(self
                .error(
                    "graph.profile_limit",
                    field,
                    "primitive exceeds mesh budget",
                    "reduce the number of profile points, segments or path samples",
                )
                .budget(points, limit));
        }
        Ok(())
    }

    pub(super) fn loft(
        &self,
        profiles: &[Vec<forge_core::Vec3>],
        prefix: &str,
    ) -> Forecast<MeshEstimate> {
        let path = format!("{prefix}/profiles");
        self.require(
            profiles.len() >= 2 && profiles[0].len() >= 3,
            &path,
            "provide at least two rings of three or more points",
        )?;
        let rows = profiles.len() as u64;
        let cols = profiles[0].len() as u64;
        self.grid(rows, cols, &path)?;
        if let Some(i) = profiles.iter().position(|p| p.len() as u64 != cols) {
            return Err(self.error(
                "graph.profile_length",
                &format!("{path}/{i}"),
                &format!(
                    "ring {i} has {} samples, expected {cols}",
                    profiles[i].len()
                ),
                "use the same number of corresponding points on each ring",
            ));
        }
        self.profile_check(crate::profile::loft(profiles), &path)?;
        Ok(Self::rings(rows, cols, 0, 2).shaded())
    }

    pub(super) fn sweep(
        &self,
        profile: &[forge_core::Vec2],
        rows: u64,
        prefix: &str,
    ) -> Forecast<MeshEstimate> {
        let path = format!("{prefix}/profile");
        let cols = profile.len() as u64;
        self.grid(rows, cols, &path)?;
        self.require(
            cols >= 3,
            &path,
            "use at least three finite cross-section points",
        )?;
        self.profile_check(crate::profile::sweep(profile), &path)?;
        Ok(Self::rings(rows, cols, 0, 2).shaded())
    }

    // Each bridge is a quad, except for one triangular band per pole.
    fn rings(rows: u64, cols: u64, poles: u64, caps: u64) -> MeshEstimate {
        MeshEstimate::exact(
            (rows - poles) * cols + poles,
            (rows - 1) * cols + caps,
            (4 * (rows - 1) - poles + caps) * cols,
        )
        .clipped()
    }

    pub(super) fn primitive(&self, p: &Primitive) -> Forecast<MeshEstimate> {
        use Primitive::*;
        let radial = |segments: u32| {
            self.require(
                (3..=4096).contains(&segments),
                "/primitive/segments",
                "use 3..=4096 radial segments",
            )
        };
        let radius = |r| {
            self.require(
                finite(r),
                "/primitive/radius",
                "use a finite, positive radius",
            )
        };
        Ok(match *p {
            Box { size } => {
                self.require(
                    size.is_finite() && size.min_element() > 0.,
                    "/primitive/size",
                    "use three positive box dimensions",
                )?;
                MeshEstimate::exact(24, 6, 24)
            }
            Icosphere {
                radius: r,
                subdivisions,
            } => {
                radius(r)?;
                self.require(
                    subdivisions <= 7,
                    "/primitive/subdivisions",
                    "use 0..=7 icosphere subdivisions",
                )?;
                let n = 4u64.pow(subdivisions);
                MeshEstimate::exact(10 * n + 2, 20 * n, 60 * n)
            }
            UvSphere {
                radius: r,
                segments,
                rings,
            } => {
                radius(r)?;
                radial(segments)?;
                self.require(
                    (2..=4096).contains(&rings),
                    "/primitive/rings",
                    "use 2..=4096 sphere rings",
                )?;
                let rows = u64::from(rings) + 1;
                let cols = u64::from(segments);
                self.grid(rows, cols, "/primitive/rings")?;
                Self::rings(rows, cols, 2, 0)
            }
            Cylinder {
                radius: r,
                height,
                segments,
            }
            | Cone {
                radius: r,
                height,
                segments,
                ..
            } => {
                radius(r)?;
                radial(segments)?;
                self.require(
                    finite(height),
                    "/primitive/height",
                    "use a finite positive height",
                )?;
                let poles = if let Cone { top_radius, .. } = *p {
                    self.require(
                        top_radius.is_finite() && top_radius >= 0.,
                        "/primitive/top_radius",
                        "use a finite nonnegative top radius",
                    )?;
                    u64::from(top_radius == 0.)
                } else {
                    0
                };
                Self::rings(2, u64::from(segments), poles, 2 - poles).shaded()
            }
            Torus {
                major_radius,
                minor_radius,
                segments,
                sides,
            } => {
                radial(segments)?;
                self.require(
                    (3..=4096).contains(&sides),
                    "/primitive/sides",
                    "use 3..=4096 torus sides",
                )?;
                self.require(
                    finite(minor_radius) && finite(major_radius) && major_radius > minor_radius,
                    "/primitive/major_radius",
                    "use major radius > minor radius > 0",
                )?;
                self.grid(u64::from(segments), u64::from(sides), "/primitive/sides")?;
                let n = u64::from(segments) * u64::from(sides);
                MeshEstimate::exact(n, n, 4 * n).clipped()
            }
            Lathe {
                ref profile,
                segments,
            }
            | LatheOpen {
                ref profile,
                segments,
            } => {
                radial(segments)?;
                let path = "/primitive/profile";
                let rows = profile.len() as u64;
                let cols = u64::from(segments);
                self.grid(rows, cols, path)?;
                self.require(rows >= 2, path, "supply at least two [radius, Y] samples")?;
                let open = matches!(p, LatheOpen { .. });
                for (i, v) in profile.iter().enumerate() {
                    let interior = i > 0 && i + 1 < profile.len();
                    if !v.x.is_finite() || v.x < 0. || (v.x == 0. && (interior || open)) {
                        return Err(self.error(
                            "graph.parameter",
                            &format!("{path}/{i}/0"),
                            "invalid lathe radius",
                            "use positive radii; zero is allowed only at capped endpoints",
                        ));
                    }
                }
                self.profile_check(crate::profile::lathe(profile, !open), path)?;
                let first = profile[0];
                let last = profile[profile.len() - 1];
                let poles = u64::from(first.x == 0.) + u64::from(last.x == 0.);
                self.require(
                    poles < rows && (!open || (poles == 0 && first.y < last.y)),
                    path,
                    "use a positive radius; open lathes require positive radii from bottom to top",
                )?;
                Self::rings(rows, cols, poles, if open { 0 } else { 2 - poles }).shaded()
            }
            Sweep {
                ref profile,
                ref path,
            } => {
                self.require(
                    path.len() >= 2
                        && path.iter().all(|p| p.is_finite())
                        && path.windows(2).all(|w| w[0] != w[1]),
                    "/primitive/path",
                    "provide at least two finite, distinct adjacent points",
                )?;
                self.sweep(profile, path.len() as u64, "/primitive")?
            }
            Loft { ref profiles } => self.loft(profiles, "/primitive")?,
        })
    }
}
