use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::collections::VecDeque;
use truck_base::cgmath64::*;
use truck_meshalgo::prelude::PolylineCurve;

/// Joins the segments of a mesh interference, given as `(start, end)` pairs in any order, into
/// polylines.
///
/// Segment ends are identified on a grid `2 precision` wide. Neighbouring triangle pairs
/// compute the same endpoint independently; the identity must resolve their roundoff without
/// merging distinct intersections bounding a thin region.
pub fn construct_polylines(
    lines: &[(Point3, Point3)],
    precision: f64,
    join_roundoff: bool,
) -> Vec<PolylineCurve<Point3>> {
    let mut graph = Graph(HashMap::default(), precision, join_roundoff);
    for &line in lines {
        graph.add_edge(line);
    }
    let mut res = Vec::new();
    while !graph.is_empty() {
        let (mut idx, node) = graph.get_one();
        let mut wire: VecDeque<_> = vec![node.coord].into();
        while let Some((idx0, pt)) = graph.get_a_next_node(idx) {
            idx = idx0;
            wire.push_back(pt);
        }
        let mut idx = PointIndex::new(wire[0], precision);
        while let Some((idx0, pt)) = graph.get_a_next_node(idx) {
            idx = idx0;
            wire.push_front(pt);
        }
        res.push(PolylineCurve(wire.into()));
    }
    res
}

/// Cell of the snapping grid that contains a point.
#[derive(Clone, Debug, Copy, Hash, PartialEq, Eq)]
struct PointIndex([i64; 3]);

impl PointIndex {
    #[inline(always)]
    fn new(pt: Point3, precision: f64) -> PointIndex {
        let idx = pt.add_element_wise(precision) / (2.0 * precision);
        PointIndex(idx.cast::<i64>().unwrap().into())
    }
}

struct Node {
    coord: Point3,
    adjacency: HashSet<PointIndex>,
}

impl Node {
    #[inline(always)]
    fn new(coord: Point3, adjacency: HashSet<PointIndex>) -> Node { Node { coord, adjacency } }

    fn pop_one_adjacency(&mut self) -> PointIndex {
        let idx = *self.adjacency.iter().next().unwrap();
        self.adjacency.remove(&idx);
        idx
    }
}

struct Graph(HashMap<PointIndex, Node>, f64, bool);

impl std::ops::Deref for Graph {
    type Target = HashMap<PointIndex, Node>;
    #[inline(always)]
    fn deref(&self) -> &Self::Target { &self.0 }
}

impl std::ops::DerefMut for Graph {
    #[inline(always)]
    fn deref_mut(&mut self) -> &mut Self::Target { &mut self.0 }
}

impl Graph {
    fn point_index(&mut self, point: Point3) -> PointIndex {
        let index = PointIndex::new(point, self.1);
        if self.contains_key(&index) {
            return index;
        }
        // Independently rounded endpoints can straddle a grid-cell boundary.
        if self.2 {
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let nearby =
                            PointIndex([index.0[0] + dx, index.0[1] + dy, index.0[2] + dz]);
                        if self
                            .get(&nearby)
                            .is_some_and(|node| node.coord.distance2(point) <= self.1 * self.1)
                        {
                            return nearby;
                        }
                    }
                }
            }
        }
        self.insert(index, Node::new(point, HashSet::default()));
        index
    }
    fn add_edge(&mut self, line: (Point3, Point3)) {
        if line.0.distance2(line.1) <= self.1 * self.1 {
            return;
        }
        let idx0 = self.point_index(line.0);
        let idx1 = self.point_index(line.1);
        if idx0 != idx1 {
            self.get_mut(&idx0).unwrap().adjacency.insert(idx1);
            self.get_mut(&idx1).unwrap().adjacency.insert(idx0);
        } else if self[&idx0].adjacency.is_empty() {
            self.remove(&idx0);
        }
    }

    #[inline(always)]
    fn get_one(&self) -> (PointIndex, &Node) {
        let (idx, node) = self.iter().next().unwrap();
        (*idx, node)
    }

    fn get_a_next_node(&mut self, idx: PointIndex) -> Option<(PointIndex, Point3)> {
        let node = self.get_mut(&idx)?;
        let idx0 = node.pop_one_adjacency();
        if node.adjacency.is_empty() {
            self.remove(&idx);
        }
        let node = self.get_mut(&idx0)?;
        node.adjacency.remove(&idx);
        let pt = node.coord;
        if node.adjacency.is_empty() {
            self.remove(&idx0);
        }
        Some((idx0, pt))
    }
}

#[cfg(test)]
mod tests;
