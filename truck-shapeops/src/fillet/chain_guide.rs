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
    /// The parameters of [`continued_from`] at both ends.
    pub(super) continued: [f64; 2],
    /// On each side the edge beside whose face the contact of this one runs. In a closed chain of
    /// `n` edges those before the first count down from -1 and those after the last up from `n`.
    pub(super) beside: [isize; 2],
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

/// Where to take the higher derivatives that continue `curve` past its `end` by `reach`: there,
/// unless the rounding of the poles beside a short last span bends the continuation by more than
/// the tolerance. Then just inside the next span that is long enough.
pub(super) fn continued_from(curve: &Curve, end: f64, reach: f64) -> f64 {
    let mut knots = match curve {
        Curve::BSplineCurve(curve) => curve.knot_vec().to_vec(),
        Curve::NurbsCurve(curve) => curve.knot_vec().to_vec(),
        _ => return end,
    };
    knots.sort_by(|a, b| (a - end).abs().total_cmp(&(b - end).abs()));
    let rounding = f64::EPSILON * curve.subs(end).to_vec().magnitude();
    let steady = |knots: &&[f64]| {
        let span = (knots[1] - knots[0]).abs();
        span > 0. && rounding * (reach / span).powi(3) < TOLERANCE
    };
    match knots.windows(2).find(steady) {
        Some(knots) if knots[0] != end => knots[0] + (knots[1] - knots[0]) * 1e-3,
        _ => end,
    }
}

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

    /// The parameter `t` of edge `k` in terms of the next edge at that end.
    fn shift(&self, k: usize, end: usize, t: f64) -> Option<(usize, f64)> {
        let next = self.next(k, end)?;
        let [own, other] = [k, next].map(|k| <[f64; 2]>::from(self.edges[k].curve.range_tuple()));
        let speed = self.relative_speed(k, end, next)?;
        Some((next, other[1 - end] + (t - own[end]) * speed))
    }

    /// The parameters of edge `k` well between `from` and `to` where the guide passes a vertex.
    pub(super) fn vertices(&self, k: usize, (from, to): (f64, f64)) -> Vec<f64> {
        let (a, b) = self.edges[k].curve.range_tuple();
        let mut found = Vec::new();
        for (end, mut t) in [a, b].into_iter().enumerate() {
            let (mut edge, mut speed) = (k, 1.);
            for _ in 0..self.edges.len() {
                let next = self.next(edge, end);
                let relative = next.and_then(|next| self.relative_speed(edge, end, next));
                let (Some(next), Some(relative)) = (next, relative) else {
                    break;
                };
                found.push(t);
                speed *= relative;
                let (c, d) = self.edges[next].curve.range_tuple();
                t += [c - d, d - c][end] / speed;
                edge = next;
            }
        }
        let speed = self.edges[k].speeds[0].min(self.edges[k].speeds[1]);
        found.retain(|t| (t - from).min(to - t) * speed > TOLERANCE);
        found.sort_by(f64::total_cmp);
        found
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
    /// is a cubic with the derivatives beside that end, close to how OCCT extends it.
    pub(super) fn station(&self, k: usize, t: f64) -> Option<(Point3, Vector3)> {
        let (k, t, _) = self.place(k, t)?;
        let GuideEdge {
            curve,
            normals,
            continued,
            ..
        } = &self.edges[k];
        let (a, b) = curve.range_tuple();
        let end = t.clamp(a, b);
        let origin = curve.try_subs(end)?;
        let s = t - end;
        let from = continued[usize::from(s > 0.)];
        let (d1, d3) = (curve.der(end), curve.der_n(3, from));
        let d2 = curve.der2(from) + d3 * (end - from);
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
        let n = self.edges.len();
        let fronts: Vec<_> = self.edges.iter().map(|e| e.curve.range_tuple().0).collect();
        let cross = |side: usize, reached: &[f64]| -> Vec<_> {
            let crossing = |k| self.crossing(k, side, supports, reached, size);
            (0..n).map(crossing).collect()
        };
        let crossings = cross(first, &fronts);
        let reached: Vec<_> = (0..n).map(|k| crossings[k].unwrap_or(fronts[k])).collect();
        let others = cross(1 - first, &reached);
        for k in 0..n {
            let Some(t) = crossings[k].or(others[k]) else {
                continue;
            };
            if let Some((before, own)) = self.shift(k, 0, t) {
                self.edges[before].ends[1] = GuideEnd::Joint(own);
                self.edges[k].ends[0] = GuideEnd::Joint(t);
            }
        }
        self.sort_sections(supports);
    }

    /// Puts the sections that edges share in the order in which the contacts reach them. If two
    /// seams on different sides change places, the contacts of the edge between them run on the
    /// face before it on one side and on the face after it on the other.
    fn sort_sections(&mut self, supports: &[Supports]) {
        let n = self.edges.len();
        let mut seams: Vec<_> = (0..n)
            .map(|k| [0, 1].map(|side| self.seam(k, side, supports).is_some()))
            .collect();
        // A closed chain has no first section, so that alone does not end the exchanges.
        for _ in 0..n * n {
            let reversed = (0..n).find_map(|k| match self.edges[k].ends {
                [GuideEnd::Joint(to), GuideEnd::Joint(from)] if from < to => Some((
                    k,
                    [from, to],
                    self.shift(k, 0, from)?,
                    self.shift(k, 1, to)?,
                )),
                _ => None,
            });
            let Some((k, ends, (before, back), (after, front))) = reversed else {
                return;
            };
            // The face between two seams on one side ends before the contact.
            if (0..2).any(|side| seams[k][side] && seams[after][side]) {
                return;
            }
            let turn = |past_end: bool| if past_end { n as isize } else { 0 };
            let [at_back, at_front] = [before, after].map(|k| self.edges[k].beside);
            for (side, beside) in self.edges[k].beside.iter_mut().enumerate() {
                if seams[k][side] {
                    *beside = at_back[side] - turn(k == 0);
                } else if seams[after][side] {
                    *beside = at_front[side] + turn(k + 1 == n);
                }
            }
            seams.swap(k, after);
            self.edges[before].ends[1] = GuideEnd::Joint(back);
            self.edges[k].ends = ends.map(GuideEnd::Joint);
            self.edges[after].ends[0] = GuideEnd::Joint(front);
        }
    }

    /// The seam at the front of edge `k` between the two faces on `side`, directed away from it.
    fn seam(&self, k: usize, side: usize, supports: &[Supports]) -> Option<Edge> {
        let before = self.next(k, 0)?;
        let seam = &supports[k].leaving[side][0];
        (seam.id() == supports[before].leaving[side][1].id()).then(|| seam.clone())
    }

    /// The edge beside whose face on one side the section at the parameter `t` of edge `k` meets
    /// the contact, which passes the front of each edge at the parameter `reached` there.
    fn face_beside(&self, mut k: usize, mut t: f64, reached: &[f64]) -> usize {
        for _ in 0..reached.len() {
            match self.shift(k, 0, t) {
                Some(before) if t < reached[k] => (k, t) = before,
                _ => break,
            }
        }
        for _ in 0..reached.len() {
            match self.shift(k, 1, t) {
                Some((next, t1)) if t1 >= reached[next] => (k, t) = (next, t1),
                _ => break,
            }
        }
        k
    }

    /// The parameter of edge `k` where the contact on `side` crosses the seam at its front, unless
    /// that is the front itself. The contact on the other side passes the front of each edge at the
    /// parameter `reached` there.
    fn crossing(
        &self,
        k: usize,
        side: usize,
        supports: &[Supports],
        reached: &[f64],
        ((d0, d1), mode): Size,
    ) -> Option<f64> {
        let before = self.next(k, 0)?;
        let seam = self.seam(k, side, supports)?.oriented_curve();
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
            let reference = &supports[self.face_beside(k, t, reached)].surfaces[1 - side];
            let other = &supports[if t >= vertex { k } else { before }].surfaces[side];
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

#[cfg(test)]
mod tests {
    use super::*;

    /// The largest gap between the guide past the end of an edge and the curve it should follow.
    /// The edge is a line that bends in its last span, of which rounding moves a pole.
    fn gap(span: f64, bend: f64, rounding: f64) -> f64 {
        let (start, reach) = (1. - span, 0.03);
        let exact = |t: f64| {
            let past = (t - start).max(0.);
            Point3::new(1. + bend * past * past, -4. * t, 3.)
        };
        let knots = [0., 0., 0., 0., start, start, start, 1., 1., 1., 1.];
        let line = |t: f64| Point3::new(1., -4. * t, 3.);
        let poles = (0..4).map(|i| line(start * i as f64 / 3.));
        let last = (1..4).map(|i| line(start + span * i as f64 / 3.));
        let mut poles: Vec<_> = poles.chain(last).collect();
        poles[5] += Vector3::new(bend * span * span / 3., 0., rounding);
        poles[6].x += bend * span * span;
        let curve: Curve = BSplineCurve::new(KnotVec::from(knots.to_vec()), poles).into();
        let tangents = [0., 1.].map(|t| curve.der(t));
        let guide = ChainGuide {
            edges: vec![GuideEdge {
                speeds: tangents.map(|tangent| tangent.magnitude()),
                normals: tangents.map(|tangent| tangent.normalize()),
                ends: [GuideEnd::Open(reach); 2],
                continued: [0., 1.].map(|end| continued_from(&curve, end, reach)),
                beside: [0; 2],
                curve,
            }],
            closed: false,
        };
        let gap = |i: i32| {
            let t = 1. + reach * i as f64 / 8.;
            guide.station(0, t).unwrap().0.distance(exact(t))
        };
        (1..=8).map(gap).fold(0., f64::max)
    }

    #[test]
    fn a_bend_in_a_short_last_span_continues() {
        for span in [0.1, 1e-2, 1e-3, 3e-4] {
            assert!(gap(span, 40., 0.) < 1e-8, "{span:e}");
        }
    }

    #[test]
    fn rounding_in_a_short_last_span_does_not_continue() {
        for span in [1e-2, 1e-3, 3e-4, 1e-5, 1.6e-6, 3e-7] {
            assert!(gap(span, 0., 4. * f64::EPSILON) < 1e-8, "{span:e}");
        }
    }
}
