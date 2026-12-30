//! Exact intersections for supports with closed-form sections.
use super::{spherical_pocket, through_hole, HashMap, SubtractionResult};
use truck_modeling::*;
mod convex;
mod cylinders;
mod frustum;
mod prisms;
mod tangent;
mod turned;
type Solution = SubtractionResult<Curve, Surface>;

#[derive(Clone, Copy, PartialEq)]
enum Op {
    Common,
    Union,
    Cut,
}

#[derive(Clone, Copy, PartialEq)]
pub(super) enum Region {
    Common,
    Union,
    StockMinusBall,
    BallMinusStock,
}

pub(super) fn solve(
    a: &Solid,
    b: &Solid,
    intersection: bool,
    tol: f64,
    fallback: bool,
) -> Option<Solution> {
    let [a] = a.boundaries().as_slice() else {
        return None;
    };
    let [b] = b.boundaries().as_slice() else {
        return None;
    };
    let region = if intersection {
        Region::Common
    } else {
        Region::Union
    };
    if fallback {
        return convex::corner(a, b, region, tol)
            .or_else(|| convex::corner(b, a, region, tol))
            .or_else(|| {
                if !intersection {
                    return None;
                }
                convex::planar(a, b)
                    .or_else(|| convex::post(a, b))
                    .or_else(|| convex::post(b, a))
            });
    }
    let op = if intersection { Op::Common } else { Op::Union };
    cylinders::solve(a, b, op, tol)
        .or_else(|| frustum::solve(a, b, op, false))
        .or_else(|| frustum::solve(b, a, op, false))
        .or_else(|| tangent::solve(a, b, op, tol))
        .or_else(|| prisms::solve(a, b, op))
        .or_else(|| spherical_pocket::solve(a, b, region, tol))
        .or_else(|| spherical_pocket::solve(b, a, region, tol))
}

#[derive(Default)]
struct Assembly {
    vertices: Vec<Vertex>,
    edges: Vec<Edge>,
    shell: Shell,
    sources: HashMap<FaceID, FaceID>,
}
impl Assembly {
    fn vertex(&mut self, p: Point3) -> Vertex {
        if let Some(v) = self.vertices.iter().find(|v| v.point().distance(p) < 1e-8) {
            return v.clone();
        }
        let v = builder::vertex(p);
        self.vertices.push(v.clone());
        v
    }
    fn edge(&mut self, c: Curve) -> Option<Edge> {
        let a = self.vertex(c.front());
        let b = self.vertex(c.back());
        if a == b {
            return None;
        }
        let middle = |c: &Curve| {
            let (a, b) = c.range_tuple();
            c.subs((a + b) / 2.)
        };
        for e in &self.edges {
            if ((e.front() == &a && e.back() == &b) || (e.front() == &b && e.back() == &a))
                && middle(&e.curve()).distance(middle(&c)) < 1e-8
            {
                return Some(if e.front() == &a {
                    e.clone()
                } else {
                    e.inverse()
                });
            }
        }
        let edge = Edge::try_new(&a, &b, c).ok()?;
        self.edges.push(edge.clone());
        Some(edge)
    }
    fn line(&mut self, a: Point3, b: Point3) -> Option<Edge> { self.edge(Curve::Line(Line(a, b))) }
    fn add(&mut self, wire: Wire, surface: Surface, source: Option<FaceID>) -> Option<()> {
        let face = Face::try_new(vec![wire], surface).ok()?;
        if let Some(id) = source {
            self.sources.insert(face.id(), id);
        }
        self.shell.push(face);
        Some(())
    }
    fn finish(self) -> Option<Solution> {
        if self.shell.is_empty() {
            return None;
        }
        let solid = Solid::try_new(vec![self.shell]).ok()?;
        solid
            .is_geometric_consistent()
            .then_some(SubtractionResult {
                solid,
                removed_material: true,
                face_sources: self.sources,
            })
    }
}

pub(super) fn subtract(a: &Solid, b: &Solid, tol: f64) -> Option<Solution> {
    let [a] = a.boundaries().as_slice() else {
        return None;
    };
    let [b] = b.boundaries().as_slice() else {
        return None;
    };
    let result = spherical_pocket::solve(a, b, Region::StockMinusBall, tol)
        .or_else(|| turned::drill(a, b))
        .or_else(|| turned::pockets(a, b))
        .or_else(|| frustum::solve(a, b, Op::Cut, false))
        .or_else(|| frustum::solve(b, a, Op::Cut, true))
        .or_else(|| turned::groove(a, b, false))
        .or_else(|| turned::groove(b, a, true))
        .or_else(|| spherical_pocket::solve(b, a, Region::BallMinusStock, tol))
        .or_else(|| cylinders::solve(a, b, Op::Cut, tol))
        .or_else(|| tangent::solve(a, b, Op::Cut, tol))
        .or_else(|| prisms::solve(a, b, Op::Cut))
        .or_else(|| prisms::adjacent_pockets(a, b))
        .or_else(|| convex::corner(a, b, Region::StockMinusBall, tol))
        .or_else(|| convex::corner(b, a, Region::BallMinusStock, tol))?;
    Solid::try_new(vec![a.clone()]).ok()?;
    Solid::try_new(vec![b.clone()]).ok()?;
    Some(result)
}
