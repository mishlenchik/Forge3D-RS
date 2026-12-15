//! Resolve coincident caps before emitting any array polygons. The caller
//! can check the surviving triangle count, then consume the same placement
//! and mask for construction. Original face order and UV seams are retained.
use super::*;
use forge_core::Quat;
use std::hash::{DefaultHasher, Hash, Hasher};

type PointBits = [u32; 3];

fn bits(x: f32) -> u32 {
    if x == 0. {
        0
    } else {
        x.to_bits()
    }
}

pub(crate) struct ArrayLayout {
    // Positions only until the caller accepts this layout.
    out: Mesh,
    rotations: Vec<Quat>,
    keep: Vec<bool>,
    pub faces: u64,
    pub corners: u64,
}

impl ArrayLayout {
    pub fn prepare(m: &Mesh, op: &Modifier) -> Result<Option<Self>> {
        let Modifier::Array {
            count,
            offset,
            axis,
            angle_degrees: angle,
            center,
        } = *op
        else {
            return Ok(None);
        };
        let n = count as usize;
        let corners = m.faces.iter().map(Vec::len).sum::<usize>();
        check(
            (1..=10000).contains(&count)
                && m.positions.len().saturating_mul(n) <= LIMIT
                && m.faces.len().saturating_mul(n) <= LIMIT
                && corners.saturating_mul(n) <= 6 * LIMIT,
            "invalid array count or exceeded mesh budget",
        )?;
        check(
            angle.is_finite() && offset.is_finite() && center.is_finite(),
            "invalid array parameters",
        )?;
        check(
            count == 1 || offset != Vec3::ZERO || (axis.is_some() && angle != 0.),
            "all array copies coincide",
        )?;
        let mut out = Mesh {
            positions: Vec::with_capacity(m.positions.len() * n),
            ..Default::default()
        };
        let mut rotations = Vec::with_capacity(n);
        let step = angle.to_radians() / count as f32;
        for i in 0..count {
            let q = axis
                .map(|a| Quat::from_axis_angle(a.vector(), step * i as f32))
                .unwrap_or(Quat::IDENTITY);
            rotations.push(q);
            for &p in &m.positions {
                let v = if axis.is_some() && i != 0 {
                    q * (p - center) + center
                } else {
                    p
                };
                let position = v + i as f32 * offset;
                check(position.is_finite(), "non-finite array position")?;
                out.positions.push(position)
            }
        }
        let faces = m.faces.len() * n;
        let mut layout = Self {
            out,
            rotations,
            keep: vec![true; faces],
            faces: faces as u64,
            corners: (corners * n) as u64,
        };
        // A translated source with no duplicated face and no coincident
        // positions across copies cannot have a removable cap.
        let separated = n >= 4
            && axis.is_none()
            && Self::separated(m, offset, count)
            && layout
                .candidates(m, m.faces.len())
                .windows(2)
                .all(|p| p[0].0 != p[1].0);
        if !separated {
            let candidates = layout.candidates(m, faces);
            layout.resolve_caps(m, &candidates)?;
        }
        check(layout.faces > 0, "array removed every face")?;
        Ok(Some(layout))
    }

    fn indices(m: &Mesh, index: usize) -> impl Iterator<Item = u32> + '_ {
        let start = ((index / m.faces.len()) * m.positions.len()) as u32;
        m.faces[index % m.faces.len()]
            .iter()
            .map(move |v| v + start)
    }

    fn key(&self, m: &Mesh, id: usize, key: &mut Vec<PointBits>) {
        key.clear();
        key.extend(Self::indices(m, id).map(|v| point(&self.out, v).to_array().map(bits)));
        key.sort_unstable();
    }

    /// For one-axis translations, only positions sharing the other two
    /// coordinates can become equal. Prove strict separation of adjacent
    /// boxes and preserve each column's order using the same f32 additions
    /// as placement. Distant copies can otherwise round distinct points
    /// onto each other. Everything else uses the general exact matcher.
    fn separated(m: &Mesh, offset: Vec3, count: u32) -> bool {
        let Some(k) = (0..3).find(|&i| offset[i] != 0.) else {
            return false;
        };
        let (u, v) = ((k + 1) % 3, (k + 2) % 3);
        if offset[u] != 0. || offset[v] != 0. {
            return false;
        }
        let Some(bounds) = m.bounds() else {
            return false;
        };
        let lo = bounds.min[k];
        let hi = bounds.max[k];
        let mut previous = 0.;
        for i in 1..count {
            let shift = i as f32 * offset[k];
            let (left, right) = if offset[k] > 0. {
                (previous, shift)
            } else {
                (shift, previous)
            };
            if hi + left >= lo + right {
                return false;
            }
            previous = shift;
        }
        let mut points: Vec<_> = m
            .positions
            .iter()
            .map(|p| ([bits(p[u]), bits(p[v])], p[k]))
            .collect();
        points.sort_unstable_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
        points.dedup();
        for pair in points.windows(2).filter(|p| p[0].0 == p[1].0) {
            let (a, b) = (pair[0].1, pair[1].1);
            if (1..count).any(|i| {
                let shift = i as f32 * offset[k];
                a + shift >= b + shift
            }) {
                return false;
            }
        }
        true
    }

    /// Keep a compact candidate list, not a heap-allocated coordinate
    /// vector for every face. Fingerprints only filter pairs: equal hashes
    /// must still pass exact boundary and opposite winding checks.
    fn candidates(&self, m: &Mesh, faces: usize) -> Vec<(u64, u32)> {
        let mut candidates = Vec::with_capacity(faces);
        let mut key = vec![];
        for id in 0..faces {
            self.key(m, id, &mut key);
            let mut hash = DefaultHasher::new();
            key.hash(&mut hash);
            candidates.push((hash.finish(), id as u32));
        }
        candidates.sort_unstable();
        candidates
    }

    fn resolve_caps(&mut self, m: &Mesh, candidates: &[(u64, u32)]) -> Result<()> {
        let mut key = vec![];
        let mut pairs: HashMap<Vec<PointBits>, usize> = HashMap::new();
        let direction = |id| normal(&self.out, &Self::indices(m, id).collect::<Vec<_>>());
        for group in candidates
            .chunk_by(|a, b| a.0 == b.0)
            .filter(|g| g.len() > 1)
        {
            pairs.clear();
            // The index tie-break retains the original traversal order
            // even when several copies meet at exactly the same boundary.
            for &(_, index) in group {
                let id = index as usize;
                self.key(m, id, &mut key);
                if let Some(other) = pairs.remove(&key) {
                    check(
                        direction(id).dot(direction(other)) < -0.99999,
                        "array surfaces overlap",
                    )?;
                    self.keep[id] = false;
                    self.keep[other] = false;
                    self.faces -= 2;
                    self.corners -= 2 * key.len() as u64;
                } else {
                    pairs.insert(key.clone(), id);
                }
            }
        }
        Ok(())
    }

    pub fn uncut(&self) -> bool {
        self.keep.len() as u64 == self.faces
    }
    pub fn build(mut self, m: &Mesh) -> Mesh {
        let uncut = self.uncut();
        self.out.faces.reserve(self.faces as usize);
        for (id, keep) in self.keep.into_iter().enumerate() {
            if keep {
                self.out.faces.push(Self::indices(m, id).collect());
            }
        }
        if uncut {
            for q in self.rotations {
                self.out.normals.extend(m.normals.iter().map(|&n| q * n));
                self.out.uvs.extend_from_slice(&m.uvs);
            }
        } else {
            crate::operators::compact(&mut self.out);
        }
        self.out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_hash_collision_never_pairs_distinct_boundaries() {
        let m = Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            faces: vec![vec![0, 1, 2], vec![0, 1, 3], vec![2, 1, 0]],
            ..Default::default()
        };
        let mut layout = ArrayLayout {
            out: Mesh {
                positions: m.positions.clone(),
                ..Default::default()
            },
            rotations: vec![Quat::IDENTITY],
            keep: vec![true; 3],
            faces: 3,
            corners: 9,
        };
        layout.resolve_caps(&m, &[(0, 0), (0, 1), (0, 2)]).unwrap();
        assert_eq!(layout.keep, [false, true, false]);
        assert_eq!((layout.faces, layout.corners), (1, 3));
    }

    #[test]
    fn strict_box_separation_alone_is_not_enough_at_large_translations() {
        let m = Mesh {
            positions: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
            ..Default::default()
        };
        assert!(ArrayLayout::separated(&m, Vec3::X * 2., 10000));
        assert!(ArrayLayout::separated(&m, Vec3::X * (-2.), 10000));
        assert!(!ArrayLayout::separated(&m, Vec3::X, 10000));
        assert!(!ArrayLayout::separated(&m, Vec3::X * 1e9, 4));
        assert!(!ArrayLayout::separated(&m, Vec3::new(2., 3., 0.), 4));
    }
}
