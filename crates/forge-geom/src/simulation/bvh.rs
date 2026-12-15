//! A deterministic median BVH in double precision. Swept triangle bounds are
//! refitted each substep; rigid normal-map arcs stay in body-local space.
use super::Budget;
use forge_core::Result;
use glam::DVec3;
use std::ops::Range;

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

    fn overlaps(self, other: Self) -> bool {
        self.low.cmple(other.high).all() && other.low.cmple(self.high).all()
    }
}

pub(super) trait Bounded {
    type Key: Ord;
    fn bounds(&self) -> Bounds;
    fn tie(&self) -> Self::Key;
}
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
        let region = if items.len() <= 8 {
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

    pub fn query(
        &self,
        path: Bounds,
        items: &[impl Bounded],
        hits: &mut Vec<usize>,
        budget: &mut Budget,
    ) -> Result<()> {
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
