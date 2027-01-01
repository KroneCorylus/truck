//! The guide of a chamfer along several edges of an open shell, and its normal sections.
use super::chamfer::{bevel_direction, contact_parameter, DistanceMode};
use truck_modeling::*;

/// The edges of a chain in order, directed along it.
#[derive(Clone)]
pub(super) struct ChainGuide {
    pub(super) edges: Vec<GuideEdge>,
    pub(super) closed: bool,
}

#[derive(Clone)]
pub(super) struct GuideEdge {
    pub(super) curve: Curve,
    /// Of the curve at both ends.
    pub(super) speeds: [f64; 2],
    /// Normals of the sections at both ends, shared with the next edge.
    pub(super) normals: [Vector3; 2],
    pub(super) ends: [GuideEnd; 2],
}

#[derive(Clone, Copy)]
pub(super) enum GuideEnd {
    /// The chain ends here, and its guide continues this far with the shape it has there.
    Open(f64),
    /// The parameter of the section shared with the next edge, at the end of the curve or near it.
    /// Past the end the guide continues on the next edge at the same speed.
    Joint(f64),
}

/// What the contacts of one edge of the chain run on.
pub(super) struct Supports {
    pub(super) surfaces: [Surface; 2],
    /// On each side the edges next to this one, directed away from its front and its back.
    pub(super) leaving: [[Edge; 2]; 2],
}

/// The sizes of a chamfer on both sides, or on the reference side.
pub(super) type Size = ((f64, f64), DistanceMode);

impl ChainGuide {
    /// The edge next to edge `k` at its front (0) or back (1).
    fn next(&self, k: usize, end: usize) -> Option<usize> {
        let n = self.edges.len();
        let step = [n - 1, 1][end];
        let inside = [k > 0, k + 1 < n][end];
        (self.closed || inside).then_some((k + step) % n)
    }

    /// The speed of edge `k` at its end relative to that of the next edge there, if both move.
    fn relative_speed(&self, k: usize, end: usize, next: usize) -> Option<f64> {
        let ratio = self.edges[k].speeds[end] / self.edges[next].speeds[1 - end];
        (ratio.is_finite() && ratio > 0.).then_some(ratio)
    }

    /// The edge at the parameter `t` of edge `k`, its parameter there and its relative speed.
    fn place(&self, mut k: usize, mut t: f64) -> Option<(usize, f64, f64)> {
        let mut speed = 1.;
        for _ in 0..self.edges.len() {
            let (a, b) = self.edges[k].curve.range_tuple();
            if (a..=b).contains(&t) {
                break;
            }
            let end = usize::from(t > b);
            let Some(next) = self.next(k, end) else {
                break;
            };
            let (c, d) = self.edges[next].curve.range_tuple();
            let relative = self.relative_speed(k, end, next)?;
            t = [d, c][end] + (t - [a, b][end]) * relative;
            speed *= relative;
            k = next;
        }
        t.is_finite().then_some((k, t, speed))
    }

    /// The point of the guide at the parameter `t` of edge `k` and the normal of the section there,
    /// which reaches the given normals at the ends of each edge. Past the end of the chain the guide
    /// is a cubic with the edge's derivatives, close to how OCCT extends it.
    pub(super) fn station(&self, k: usize, t: f64) -> Option<(Point3, Vector3)> {
        let (k, t, _) = self.place(k, t)?;
        let GuideEdge { curve, normals, .. } = &self.edges[k];
        let (a, b) = curve.range_tuple();
        let end = t.clamp(a, b);
        let origin = curve.try_subs(end)?;
        let [d1, d2, d3] = [1, 2, 3].map(|n| curve.der_n(n, end));
        let s = t - end;
        let point = origin + d1 * s + d2 * (s * s / 2.) + d3 * (s * s * s / 6.);
        let tangent = (d1 + d2 * s + d3 * (s * s / 2.)).normalize();
        let [turn0, turn1] =
            [(a, normals[0]), (b, normals[1])].map(|(t, n)| n - curve.der(t).normalize());
        let w = (end - a) / (b - a);
        let normal = (tangent + turn0 * (1. - w) + turn1 * w).normalize();
        (point.is_finite() && normal.is_finite()).then_some((point, normal))
    }

    /// The parameter near `t` of the section through `point`, within the chain.
    fn section_through(&self, k: usize, point: Point3, mut t: f64) -> Option<f64> {
        for _ in 0..32 {
            let (guide, normal) = self.station(k, t)?;
            let (place, own, speed) = self.place(k, t)?;
            let curve = &self.edges[place].curve;
            let (a, b) = curve.range_tuple();
            if !(a..=b).contains(&own) {
                return None;
            }
            let (d1, d2) = (curve.der(own) * speed, curve.der2(own) * speed * speed);
            let turn = (d2 - normal * normal.dot(d2)) / d1.magnitude();
            let delta = point - guide;
            let slope = delta.dot(turn) - d1.dot(normal);
            // Beyond the center of curvature the sections run backwards.
            if !slope.is_finite() || slope >= 0. {
                return None;
            }
            let step = delta.dot(normal) / slope;
            t -= step;
            if (step * d1.magnitude()).abs() <= TOLERANCE * 1e-4 {
                return Some(t);
            }
        }
        None
    }

    /// Moves the sections that two edges share to where a contact crosses the seam between its two
    /// faces there. A seam that leaves the chain obliquely crosses it beside the vertex.
    pub(super) fn meet_seams(&mut self, supports: &[Supports], size: Size) {
        // The contact on the reference side determines the other one.
        let first = match size.1 {
            DistanceMode::NormalSectionAngle { reference_side, .. } => usize::from(reference_side),
            _ => 0,
        };
        for k in 0..self.edges.len() {
            let Some(before) = self.next(k, 0) else {
                continue;
            };
            let beside = [&supports[before], &supports[k]];
            let vertex = self.edges[k].curve.range_tuple().0;
            let crossing = self.crossing(k, first, beside, vertex, size);
            let reached = crossing.unwrap_or(vertex);
            let crossing = crossing.or_else(|| self.crossing(k, 1 - first, beside, reached, size));
            if let (Some(t), Some(speed)) = (crossing, self.relative_speed(k, 0, before)) {
                let own = self.edges[before].curve.range_tuple().1 + (t - vertex) * speed;
                self.edges[before].ends[1] = GuideEnd::Joint(own);
                self.edges[k].ends[0] = GuideEnd::Joint(t);
            }
        }
    }

    /// The parameter of edge `k` where the contact on `side` crosses the seam at its front, unless
    /// that is the front itself. The faces are those `beside` the edge before and edge `k`. The
    /// contact on the other side changes from one to the other at the parameter `reached`.
    fn crossing(
        &self,
        k: usize,
        side: usize,
        beside: [&Supports; 2],
        reached: f64,
        ((d0, d1), mode): Size,
    ) -> Option<f64> {
        let seam = &beside[1].leaving[side][0];
        if seam.id() != beside[0].leaving[side][1].id() {
            return None;
        }
        let seam = seam.oriented_curve();
        let (from, to) = seam.range_tuple();
        let vertex = self.edges[k].curve.range_tuple().0;
        // How far a point of the seam in the section at `t` lies past the contact.
        let excess = |point: Point3, t: f64| {
            let section @ (guide, normal) = self.station(k, t)?;
            let DistanceMode::NormalSectionAngle {
                reference_side,
                radians,
            } = mode
            else {
                return Some(point.distance(guide) - [d0, d1][side]);
            };
            if side == usize::from(reference_side) {
                return Some(point.distance(guide) - d0);
            }
            let sign = if reference_side { -1. } else { 1. };
            let reference = &beside[usize::from(t >= reached)].surfaces[1 - side];
            let other = &beside[usize::from(t >= vertex)].surfaces[side];
            let locate = |surface: &Surface| {
                let found = surface.search_parameter(guide, None, 100);
                found.or_else(|| surface.search_nearest_parameter(guide, None, 100))
            };
            let uv = contact_parameter(reference, locate(reference)?, section, d0, sign, mode)?;
            let contact = reference.subs(uv.0, uv.1);
            let (u, v) = locate(other)?;
            let normals = [other.normal(u, v), reference.normal(uv.0, uv.1)];
            let across = normal.cross(bevel_direction(normals, normal, sign, radians));
            let across = across * (guide - contact).dot(across).signum();
            Some((contact - point).dot(across))
        };
        let at = |s: f64, t: f64| {
            let point = seam.try_subs(s)?;
            let t = self.section_through(k, point, t)?;
            Some((t, excess(point, t)?))
        };
        const DIVISIONS: usize = 64;
        let (mut inner, mut t) = (from, vertex);
        for i in 1..=DIVISIONS {
            let mut outer = from + (to - from) * i as f64 / DIVISIONS as f64;
            let (next, past) = at(outer, t)?;
            if past < 0. {
                (inner, t) = (outer, next);
                continue;
            }
            for _ in 0..48 {
                let middle = inner + (outer - inner) / 2.;
                let (next, past) = at(middle, t)?;
                if past < 0. {
                    (inner, t) = (middle, next);
                } else {
                    outer = middle;
                }
            }
            let moved = (t - vertex).abs() * self.edges[k].speeds[0];
            return (moved > TOLERANCE).then_some(t);
        }
        None
    }
}
