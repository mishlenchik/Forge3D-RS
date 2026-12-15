//! A deterministic median BVH in double precision. Swept triangle bounds are
//! refitted each substep; rigid normal-map arcs and profile edges stay local.
use glam::DVec3;
use std::ops::Range;

/// Queries and self-pairs use their caller's work meter and error domain.
pub(super) trait WorkMeter {
    type Error;
    fn charge(&mut self, operations: usize) -> Result<(), Self::Error>;
}

/// Legacy sculpt and single-body callers do not impose a solver budget.
pub(super) struct Unmetered;

impl WorkMeter for Unmetered {
    type Error = std::convert::Infallible;

    #[inline]
    fn charge(&mut self, _: usize) -> Result<(), Self::Error> {
        Ok(())
    }
}

#[derive(Clone, Copy)]
pub(super) struct Bounds {
    pub low: DVec3,
    pub high: DVec3,
}

impl Bounds {
    pub fn union(self, other: Self) -> Self {
        Self {
            low: self.low.min(other.low),
            high: self.high.max(other.high),
        }
    }

    pub(super) fn overlaps(self, other: Self) -> bool {
        self.low.cmple(other.high).all() && other.low.cmple(self.high).all()
    }
}

pub(super) trait Bounded {
    type Key: Ord;
    fn bounds(&self) -> Bounds;
    fn tie(&self) -> Self::Key;
}
const LEAF: usize = 8;
enum Region {
    Branch(Box<[Tree; 2]>),
    Leaf(Range<usize>),
}

pub(super) struct Tree {
    bounds: Bounds,
    region: Region,
}

impl Tree {
    fn envelope(items: &[impl Bounded]) -> Bounds {
        items
            .iter()
            .map(Bounded::bounds)
            .reduce(Bounds::union)
            .expect("nonempty BVH region")
    }

    pub fn build(items: &mut [impl Bounded], start: usize) -> Self {
        let bounds = Self::envelope(items);
        let region = if items.len() <= LEAF {
            Region::Leaf(start..start + items.len())
        } else {
            let axis = (bounds.high - bounds.low).max_position();
            let mid = items.len() / 2;
            let key = |b: Bounds| b.low[axis] + b.high[axis];
            items.select_nth_unstable_by(mid, |a, b| {
                key(a.bounds())
                    .total_cmp(&key(b.bounds()))
                    .then_with(|| a.tie().cmp(&b.tie()))
            });
            let (left, right) = items.split_at_mut(mid);
            Region::Branch(Box::new([
                Self::build(left, start),
                Self::build(right, start + mid),
            ]))
        };
        Self { bounds, region }
    }

    pub fn refit(&mut self, items: &[impl Bounded]) -> Bounds {
        self.bounds = match &mut self.region {
            Region::Branch(nodes) => nodes[0].refit(items).union(nodes[1].refit(items)),
            Region::Leaf(ids) => Self::envelope(&items[ids.clone()]),
        };
        self.bounds
    }

    /// Short-circuit a read-only search with caller-defined pruning.
    /// A false region predicate must exclude every item in the region.
    pub fn find(
        &self,
        region: &impl Fn(Bounds) -> bool,
        hit: &impl Fn(usize) -> bool,
    ) -> Option<usize> {
        if !region(self.bounds) {
            return None;
        }
        match &self.region {
            Region::Branch(nodes) => nodes.iter().find_map(|node| node.find(region, hit)),
            Region::Leaf(ids) => ids.clone().find(|&i| hit(i)),
        }
    }

    pub fn query<B: WorkMeter>(
        &self,
        path: Bounds,
        items: &[impl Bounded],
        hits: &mut Vec<usize>,
        budget: &mut B,
    ) -> Result<(), B::Error> {
        budget.charge(1)?;
        if self.bounds.overlaps(path) {
            match &self.region {
                Region::Branch(nodes) => {
                    for node in nodes.iter() {
                        node.query(path, items, hits, budget)?;
                    }
                }
                Region::Leaf(ids) => {
                    budget.charge(ids.len())?;
                    for i in ids.clone() {
                        if items[i].bounds().overlaps(path) {
                            hits.push(i);
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

// A self-query visits the diagonal of the BVH product exactly once. Only
// siblings can be pruned: entries sharing a leaf still need pairwise bounds
// checks. Compare against `minimum_pair_work` in simulation preflight.
impl Tree {
    pub fn minimum_pair_work(n: usize) -> u64 {
        match n {
            0 => 0,
            1..=LEAF => 1 + (n * (n - 1) / 2) as u64,
            _ => 2 + Self::minimum_pair_work(n / 2) + Self::minimum_pair_work(n - n / 2),
        }
    }

    pub fn pairs<T: Bounded, B: WorkMeter>(
        &self,
        items: &[T],
        budget: &mut B,
        mut visit: impl FnMut(&T, &T, &mut B) -> Result<(), B::Error>,
    ) -> Result<(), B::Error> {
        self.walk_pairs(self, items, budget, &mut visit)
    }

    fn walk_pairs<T: Bounded, B: WorkMeter>(
        &self,
        rhs: &Self,
        items: &[T],
        budget: &mut B,
        visit: &mut impl FnMut(&T, &T, &mut B) -> Result<(), B::Error>,
    ) -> Result<(), B::Error> {
        budget.charge(1)?;
        let same = std::ptr::eq(self, rhs);
        if !same && !self.bounds.overlaps(rhs.bounds) {
            return Ok(());
        }
        match (&self.region, &rhs.region) {
            (Region::Branch(a), Region::Branch(b)) => {
                for (index, left) in a.iter().enumerate() {
                    let begin = if same { index } else { 0 };
                    for right in &b[begin..] {
                        left.walk_pairs(right, items, budget, visit)?;
                    }
                }
            }
            (Region::Branch(nodes), _) => {
                for node in nodes.iter() {
                    node.walk_pairs(rhs, items, budget, visit)?;
                }
            }
            (_, Region::Branch(nodes)) => {
                for node in nodes.iter() {
                    self.walk_pairs(node, items, budget, visit)?;
                }
            }
            (Region::Leaf(a), Region::Leaf(b)) => {
                let cost = if same {
                    a.len() * (a.len() - 1) / 2
                } else {
                    a.len() * b.len()
                };
                budget.charge(cost)?;
                for i in a.clone() {
                    let first = if same { i + 1 } else { b.start };
                    let p = &items[i];
                    for q in &items[first..b.end] {
                        if p.bounds().overlaps(q.bounds()) {
                            visit(p, q, budget)?;
                        }
                    }
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod pair_tests {
    use super::*;
    use std::collections::BTreeSet;
    struct Counter(usize);
    impl WorkMeter for Counter {
        type Error = std::convert::Infallible;
        fn charge(&mut self, operations: usize) -> Result<(), Self::Error> {
            self.0 += operations;
            Ok(())
        }
    }
    struct Entry(usize, Bounds);
    impl Bounded for Entry {
        type Key = usize;
        fn bounds(&self) -> Bounds {
            self.1
        }
        fn tie(&self) -> usize {
            self.0
        }
    }

    #[test]
    fn bvhs_enumerate_each_overlapping_pair_once_and_charge_mandatory_work() {
        for n in [1, 7, 8, 9, 16, 17, 33, 108, 219] {
            let mut items: Vec<_> = (0..n)
                .map(|id| {
                    let x = (id * 137 % n) as f64;
                    Entry(
                        id,
                        Bounds {
                            low: DVec3::splat(x),
                            high: DVec3::splat(x + 0.1),
                        },
                    )
                })
                .collect();
            let mut tree = Tree::build(&mut items, 0);
            for width in [0.1, 7.5, 250.] {
                for item in &mut items {
                    item.1.high = item.1.low + DVec3::splat(width);
                }
                tree.refit(&items);
                let mut expected = BTreeSet::new();
                for (i, a) in items.iter().enumerate() {
                    for b in &items[i + 1..] {
                        if a.1.overlaps(b.1) {
                            expected.insert((a.0, b.0));
                        }
                    }
                }
                let mut actual = BTreeSet::new();
                let mut budget = Counter(0);
                tree.pairs(&items, &mut budget, |a, b, _| {
                    assert!(actual.insert((a.0, b.0)));
                    Ok(())
                })
                .unwrap();
                assert_eq!(actual, expected);
                let charged = budget.0 as u64;
                assert!(charged >= Tree::minimum_pair_work(n));
                if width == 0.1 {
                    assert_eq!(charged, Tree::minimum_pair_work(n));
                }
            }
        }
    }
}
