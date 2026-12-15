//! Analytic counts for ring bridges, UV spheres, sweeps and lofts.
use super::{At, Forecast, MeshEstimate, VERTICES};
use crate::{finite, shapes, topology, Primitive};
use forge_core::KernelSuggestion;

impl Primitive {
    /// Estimate a standalone primitive before generating vertices. The
    /// returned bounds cover successful results and use the same render
    /// vertex, polygon, corner and triangle counts as a graph preflight.
    /// Diagnostics are JSON Pointers into this primitive, not a virtual graph.
    pub fn preflight_detailed(&self) -> Forecast<MeshEstimate> {
        let at = At::Primitive;
        at.bounded(at.primitive(self)?, "")
    }
}

impl At {
    fn profile_check(&self, result: Forecast<()>, field: &str) -> Forecast<()> {
        result.map_err(|mut issue| {
            issue.message = self.message(&issue.message);
            issue.code = self.code(issue.code);
            issue.under(&self.pointer(field))
        })
    }

    fn samples(&self, value: u32, min: u32, max: u32, field: &str) -> Forecast<()> {
        if (min..=max).contains(&value) {
            return Ok(());
        }
        let target = value.clamp(min, max);
        let mut issue = self
            .error(
                "graph.parameter",
                field,
                "invalid tessellation count",
                &format!("use {min}..={max} samples; try {target} and recheck mesh size"),
            )
            .suggest(
                self.pointer(field),
                KernelSuggestion::Integer(u64::from(target)),
            );
        if value > max {
            issue = issue.budget(u64::from(value), u64::from(max));
        }
        Err(issue)
    }

    /// Recover an adjustable axis while keeping the other input unchanged.
    /// The UV sphere allocates one more row than its ring parameter.
    fn adjustable_grid(&self, rows: u64, cols: u64, extra: u64, field: &str) -> Forecast<()> {
        self.grid(rows + extra, cols, field).map_err(|mut issue| {
            let limit = (VERTICES / 2 / cols).saturating_sub(extra);
            let key = field.rsplit('/').next().unwrap_or("samples");
            issue.hint = format!(
                "try {key} = {limit} with the other axis unchanged; recheck downstream geometry"
            )
            .into_boxed_str();
            issue.suggest(self.pointer(field), KernelSuggestion::Integer(limit))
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

    fn cap_limit(&self, field: &str, n: usize, loft: bool) -> super::KernelDiagnostic {
        let hint = if loft {
            "simplify all loft profiles together; preserve ring sizes and point correspondence"
        } else {
            "simplify the sweep profile or remove collinear points; changing path length will not help"
        };
        self.error(
            "graph.clip_limit",
            field,
            "end cap is not strictly convex and exceeds the ear-clipping budget",
            hint,
        )
        .budget(n as u64, topology::MAX_CLIP_CORNERS as u64)
    }

    pub(super) fn loft(
        &self,
        profiles: &[Vec<forge_core::Vec3>],
        prefix: &str,
    ) -> Forecast<MeshEstimate> {
        let path = format!("{prefix}/profiles");
        self.require(profiles.len() >= 2, &path, "provide at least two rings")?;
        self.require(
            profiles[0].len() >= 3,
            &format!("{path}/0"),
            "supply at least three points per ring",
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
        for i in [0, profiles.len() - 1] {
            let p = &profiles[i];
            if topology::exceeds_cap_budget(p.len(), i == 0, |j| p[j]) {
                return Err(self.cap_limit(&format!("{path}/{i}"), p.len(), true));
            }
        }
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
        let radial = |n| self.samples(n, 3, 4096, "/primitive/segments");
        let radius = |r| {
            self.require(
                finite(r),
                "/primitive/radius",
                "use a finite, positive radius",
            )
        };
        Ok(match *p {
            Box { size } => {
                if let Some(i) = size.to_array().into_iter().position(|x| !finite(x)) {
                    return Err(self.error(
                        "graph.parameter",
                        &format!("/primitive/size/{i}"),
                        "invalid box dimension",
                        "use a positive finite size in metres on this axis",
                    ));
                }
                MeshEstimate::exact(24, 6, 24)
            }
            Icosphere {
                radius: r,
                subdivisions,
            } => {
                radius(r)?;
                self.samples(subdivisions, 0, 7, "/primitive/subdivisions")?;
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
                self.samples(rings, 2, 4096, "/primitive/rings")?;
                let rows = u64::from(rings) + 1;
                let cols = u64::from(segments);
                self.adjustable_grid(u64::from(rings), cols, 1, "/primitive/rings")?;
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
                self.samples(sides, 3, 4096, "/primitive/sides")?;
                self.require(
                    finite(minor_radius),
                    "/primitive/minor_radius",
                    "use a positive minor radius smaller than the major radius",
                )?;
                self.require(
                    finite(major_radius) && major_radius > minor_radius,
                    "/primitive/major_radius",
                    "use a major radius greater than the minor radius",
                )?;
                self.adjustable_grid(u64::from(sides), u64::from(segments), 0, "/primitive/sides")?;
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
                    path.len() >= 2,
                    "/primitive/path",
                    "supply at least two path points",
                )?;
                for (i, p) in path.iter().enumerate() {
                    if !p.is_finite() || (i > 0 && *p == path[i - 1]) {
                        return Err(self.error(
                            "graph.parameter",
                            &format!("/primitive/path/{i}"),
                            "invalid sweep sample",
                            "use a finite point distinct from its predecessor",
                        ));
                    }
                }
                let estimate = self.sweep(profile, path.len() as u64, "/primitive")?;
                if shapes::exceeds_sweep_budget(profile, path) {
                    return Err(self.cap_limit("/primitive/profile", profile.len(), false));
                }
                estimate
            }
            Loft { ref profiles } => self.loft(profiles, "/primitive")?,
        })
    }
}
