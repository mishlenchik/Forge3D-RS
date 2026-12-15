//! Read-only manifold checks need neither render attributes nor an editable
//! half-edge copy. Keep one sorted record per corner and reuse the same
//! exact seam policy as the editing topology, including signed zero.
use super::*;

const VERTEX_BITS: u32 = 20;
const CORNER_BITS: u32 = 23;
const CORNER_MASK: u64 = (1 << CORNER_BITS) - 1;
const _: () = assert!(
    LIMIT <= 1 << VERTEX_BITS
        && LIMIT * 6 <= 1 << CORNER_BITS
        && 2 * VERTEX_BITS + 1 + CORNER_BITS <= 64
);

pub(crate) struct Weld {
    pub ids: Vec<u32>,
    pub count: usize,
}

impl Weld {
    /// Internal numbers only. No authored index or editable mesh is reordered.
    pub fn new(mesh: &Mesh) -> Self {
        let mut points: Vec<_> = mesh
            .positions
            .iter()
            .enumerate()
            .map(|(i, p)| {
                (
                    p.to_array().map(|v| if v == 0. { 0 } else { v.to_bits() }),
                    i as u32,
                )
            })
            .collect();
        points.sort_unstable_by_key(|p| p.0);
        let mut ids = vec![0; points.len()];
        let mut count = 0;
        for group in points.chunk_by(|a, b| a.0 == b.0) {
            for &(_, index) in group {
                ids[index as usize] = count as u32;
            }
            count += 1;
        }
        Self { ids, count }
    }

    /// High bits group an undirected edge, one bit records orientation,
    /// low bits name the originating face corner.
    fn record(&self, a: u32, b: u32, corner: usize) -> u64 {
        let (i, j) = (self.ids[a as usize], self.ids[b as usize]);
        let pair = ((i.min(j) as u64) << VERTEX_BITS) | u64::from(i.max(j));
        ((pair * 2 + u64::from(i < j)) << CORNER_BITS) | corner as u64
    }

    /// One warning per undirected boundary, inconsistent or non-manifold
    /// edge. Isolated vertices and disconnected fans are separate tests.
    pub fn bad_edges(&self, mesh: &Mesh) -> usize {
        let mut records = Vec::with_capacity(mesh.faces.iter().map(Vec::len).sum());
        for face in &mesh.faces {
            records.extend(edges(face).map(|(a, b)| self.record(a, b, 0)))
        }
        records.sort_unstable();
        records
            .chunk_by(|a, b| (a >> (CORNER_BITS + 1)) == (b >> (CORNER_BITS + 1)))
            .filter(|pair| pair.len() != 2 || !opposite(pair[0], pair[1]))
            .count()
    }

    fn closed(&self, mesh: &Mesh) -> bool {
        const NONE: u32 = u32::MAX;
        let corners = mesh.faces.iter().map(Vec::len).sum::<usize>();
        if !corners.is_multiple_of(2) {
            return false;
        }
        let mut records = Vec::with_capacity(corners);
        let mut next = Vec::with_capacity(corners);
        let mut seen = vec![NONE; self.count];
        for (index, face) in mesh.faces.iter().enumerate() {
            let start = records.len();
            for (a, b) in edges(face) {
                let id = self.ids[a as usize] as usize;
                if seen[id] == index as u32 {
                    return false;
                }
                seen[id] = index as u32;
                records.push(self.record(a, b, records.len()));
                next.push(records.len() as u32);
            }
            next[records.len() - 1] = start as u32;
        }
        if seen.contains(&NONE) {
            return false;
        }
        records.sort_unstable();
        // Every pair must have the same endpoints and opposite winding.
        // A repeated direction sorts next to itself, so four incidents
        // cannot masquerade as two valid pairs.
        for &[a, b] in records.as_chunks::<2>().0 {
            if !opposite(a, b) {
                return false;
            }
            next.swap((a & CORNER_MASK) as usize, (b & CORNER_MASK) as usize);
        }
        // next now means twin.next: a permutation of the corners around
        // each vertex. Every vertex is used, so one cycle per welded
        // vertex is necessary and sufficient to exclude bow-ties.
        let mut fans = 0;
        for start in 0..next.len() {
            if next[start] == NONE {
                continue;
            }
            fans += 1;
            if fans > self.count {
                return false;
            }
            let mut i = start;
            while next[i] != NONE {
                i = std::mem::replace(&mut next[i], NONE) as usize;
            }
        }
        fans == self.count
    }
}

fn opposite(a: u64, b: u64) -> bool {
    (a ^ b) >> CORNER_BITS == 1
}

pub(super) fn watertight(m: &Mesh) -> bool {
    check_mesh(m).is_ok() && Weld::new(m).closed(m) && signed_volume(m).abs() > 0.
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn highest_budgeted_corner_does_not_alias_winding_or_endpoint_bits() {
        let n = LIMIT as u32;
        let weld = Weld {
            ids: vec![n - 1, n - 2, n - 3],
            count: LIMIT,
        };
        let high = 6 * LIMIT - 1;
        let a = weld.record(0, 1, high);
        assert_eq!(a & CORNER_MASK, high as u64);
        assert!(opposite(a, weld.record(1, 0, 0)));
        assert!(!opposite(a, weld.record(0, 1, 0)));
        assert!(!opposite(a, weld.record(2, 0, 0)));
    }
}
