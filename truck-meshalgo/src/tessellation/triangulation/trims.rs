//! Which side of its boundaries a face lies on.

use super::*;

/// Whether the boundaries of `face` agree on where its inside is. A hole that runs the same way
/// round as the boundary around it does not. Returns `None` if this cannot be told, for example
/// because a boundary is not on the surface. Faces with one boundary are not checked.
///
/// The edges are divided within `tol`, which must be finite and positive. Nothing is meshed, so it
/// can be smaller than the `TOLERANCE` that [`MeshableShape`](super::MeshableShape) requires.
pub fn boundaries_agree<C, S>(face: &Face<Point3, C, S>, tol: f64) -> Option<bool>
where
    C: PolylineableCurve,
    S: MeshableSurface, {
    let boundaries = face.absolute_boundaries();
    if boundaries.len() < 2 {
        return Some(true);
    }
    let surface = face.surface();
    let pieces = boundaries.iter().map(|wire| {
        let polylines = wire.iter().map(|edge| {
            let [front, back] = [edge.absolute_front(), edge.absolute_back()].map(|v| v.point());
            let polyline = edge_polyline(&edge.curve(), front, back, tol);
            match edge.orientation() {
                true => polyline,
                false => polyline.inverse(),
            }
        });
        PolyBoundaryPiece::try_new(&surface, polylines, by_search_parameter)
    });
    agree(&pieces.collect::<Option<Vec<_>>>()?, &surface)
}

/// A step from one sample to the next along a boundary, in the parameters of the surface.
#[derive(Clone, Copy)]
struct Step {
    from: Point2,
    along: Vector2,
}

fn cross(a: Vector2, b: Vector2) -> f64 { a.x * b.y - a.y * b.x }

/// Whether a walk from the inner side of one boundary to the inner side of any other enters and
/// leaves the face equally often. This needs neither an outer boundary nor a cut through a
/// periodic surface.
pub(super) fn agree(
    pieces: &[PolyBoundaryPiece],
    surface: &impl PreMeshableSurface,
) -> Option<bool> {
    if pieces.len() < 2 {
        return Some(true);
    }
    let periods = [surface.u_period(), surface.v_period()];
    let mut boundaries = Vec::with_capacity(pieces.len());
    for PolyBoundaryPiece(points) in pieces {
        let step = |from: Point2, to: Point2| Step {
            from,
            along: to - from,
        };
        let steps = points.windows(2).map(|p| step(p[0].uv, p[1].uv));
        let mut steps: Vec<_> = steps.collect();
        // A search that lost track of a periodic or folded surface jumps across it.
        let follows = |(step, p): (&Step, &[SurfacePoint])| {
            let middle = step.from + step.along / 2.;
            let chord = p[0].point.distance(p[1].point);
            let middle = surface.try_subs(middle.x, middle.y);
            let off = |q: Point3| q.distance(p[0].point.midpoint(p[1].point));
            chord.so_small() || middle.is_some_and(|q| off(q) <= chord)
        };
        if !steps.iter().zip(points.windows(2)).all(follows) {
            return None;
        }
        if closes(points) {
            steps.extend(points.last().map(|last| step(last.uv, points[0].uv)));
        }
        let anchors = points.windows(2).enumerate();
        let anchors = anchors.filter(|(_, p)| !p[0].point.near2(&p[1].point));
        let anchors: Vec<_> = anchors.map(|(i, _)| i).collect();
        let bounds: BoundingBox<Point2> = points.iter().map(|p| p.uv).collect();
        boundaries.push((steps, anchors, bounds));
    }
    if periods == [None; 2] {
        if !pieces.iter().all(|piece| closes(&piece.0)) {
            return None;
        }
        let areas = pieces.iter().map(|piece| signed_area(&piece.0));
        let (area, roundoff) = areas.fold((0., 0.), |(a, b), (c, d)| (a + c, b + d));
        if area < -roundoff {
            return Some(false);
        }
    }
    let mut known = true;
    for j in 1..boundaries.len() {
        // A walk may meet a corner or run along an edge. Then another one decides.
        let walks = (0..8).filter_map(|k| {
            let anchor = |i: usize| {
                let (steps, anchors, _) = &boundaries[i];
                let index = anchors.get((2 * k + 1) * anchors.len() / 16)?;
                Some((i, index, steps[index]))
            };
            entries(&boundaries, periods, anchor(0)?, anchor(j)?)
        });
        let (mut walked, mut agrees) = (false, false);
        for entries in walks.take(3) {
            walked = true;
            agrees = entries == 0;
            if agrees {
                break;
            }
        }
        if walked && !agrees {
            return Some(false);
        }
        known &= agrees;
    }
    known.then_some(true)
}

type Boundary = (Vec<Step>, Vec<usize>, BoundingBox<Point2>);

/// How much more often a straight walk in the parameters enters the face than it leaves it, from
/// the left of the middle of one step to the left of the middle of another. Returns `None` if it
/// comes too close to the end of a step to tell.
fn entries(
    boundaries: &[Boundary],
    periods: [Option<f64>; 2],
    (i, start, first): (usize, usize, Step),
    (j, end, last): (usize, usize, Step),
) -> Option<i32> {
    const CLOSE: f64 = 1e-9;
    let from = first.from + first.along / 2.;
    let mut walk = last.from + last.along / 2. - from;
    let mut shift = Vector2::zero();
    for axis in 0..2 {
        if let Some(period) = periods[axis] {
            shift[axis] = -(walk[axis] / period).round() * period;
        }
    }
    walk += shift;
    let sine = |step: Step| cross(step.along, walk) / (step.along.magnitude() * walk.magnitude());
    let [leaving, arriving] = [sine(first), sine(last)];
    if !(leaving.abs() > CLOSE && arriving.abs() > CLOSE) {
        return None;
    }
    let mut entries = i32::from(arriving > 0.) - i32::from(leaving < 0.);
    let bounds = BoundingBox::from_iter([from, from + walk]);
    for (k, (steps, _, extent)) in boundaries.iter().enumerate() {
        let copies = |axis: usize| {
            let Some(period) = periods[axis] else {
                return 0..=0;
            };
            let low = (bounds.min()[axis] - extent.max()[axis]) / period;
            let high = (bounds.max()[axis] - extent.min()[axis]) / period;
            low.ceil() as i32..=high.floor() as i32
        };
        for (u, v) in copies(0).cartesian_product(copies(1)) {
            let copy = Vector2::new(
                periods[0].map_or(0., |period| f64::from(u) * period),
                periods[1].map_or(0., |period| f64::from(v) * period),
            );
            if (0..2).any(|axis| {
                bounds.min()[axis] > extent.max()[axis] + copy[axis]
                    || bounds.max()[axis] < extent.min()[axis] + copy[axis]
            }) {
                continue;
            }
            for (index, step) in steps.iter().enumerate() {
                if (k, index) == (i, start) && copy == Vector2::zero()
                    || (k, index) == (j, end) && copy == shift
                {
                    continue;
                }
                let to = step.from + copy - from;
                let sides = [cross(walk, to), cross(walk, to + step.along)];
                if (sides[0] >= 0.) == (sides[1] >= 0.) {
                    continue;
                }
                let turn = cross(walk, step.along);
                let reached = cross(to, step.along) / turn;
                if reached.abs() < CLOSE || (reached - 1.).abs() < CLOSE {
                    return None;
                }
                if 0. < reached && reached < 1. {
                    entries += if turn < 0. { 1 } else { -1 };
                }
            }
        }
    }
    Some(entries)
}

/// Moves every hole by whole periods into the boundary around it. Their samples start anywhere
/// on a periodic surface.
pub(super) fn move_holes_inside(closed: &mut [Vec<SurfacePoint>], periods: [Option<f64>; 2]) {
    if periods == [None; 2] || closed.len() < 2 {
        return;
    }
    let (mut around, mut holes) = (Vec::new(), Vec::new());
    for points in closed {
        match loop_orientation(points) {
            Some(true) => around.push(PolyBoundary::from_loops(vec![points.clone()])),
            _ => holes.push(points),
        }
    }
    // A hole in an island lies inside the boundaries around the island too.
    around.sort_by(|a, b| {
        let [a, b] = [a, b].map(|boundary| boundary.bounds[0].size());
        a.total_cmp(&b)
    });
    for hole in holes {
        let point = hole[0].uv;
        let shift = around.iter().find_map(|boundary| {
            let bounds = boundary.bounds[0];
            let shifts = |axis: usize| {
                let period = periods[axis];
                let count = |t: f64| ((t - point[axis]) / period.unwrap_or(1.)) as i32;
                let range = match period {
                    Some(_) => count(bounds.min()[axis]) - 1..=count(bounds.max()[axis]) + 1,
                    None => 0..=0,
                };
                range.map(move |k| f64::from(k) * period.unwrap_or(0.))
            };
            let shifts = shifts(0).cartesian_product(shifts(1).collect::<Vec<_>>());
            let mut shifts = shifts.map(|(u, v)| Vector2::new(u, v));
            shifts.find(|&shift| boundary.include(point + shift))
        });
        if let Some(shift) = shift {
            hole.iter_mut().for_each(|p| p.uv += shift);
        }
    }
}

/// Where to cut a periodic surface open without cutting one of the closed boundaries.
pub(super) struct Cut {
    axis: usize,
    period: Option<f64>,
    /// Start and length of the part of the period that each closed boundary covers.
    covered: Vec<(f64, f64)>,
}

impl Cut {
    pub(super) fn new(closed: &[Vec<SurfacePoint>], axis: usize, period: Option<f64>) -> Self {
        let covered = closed.iter().map(|points| {
            let bounds: BoundingBox<Point2> = points.iter().map(|p| p.uv).collect();
            (bounds.min()[axis], bounds.diagonal()[axis])
        });
        Self {
            axis,
            period,
            covered: covered.collect(),
        }
    }

    /// Whether `cut` stays `margin` away from the closed boundaries.
    pub(super) fn is_clear(&self, cut: f64, margin: f64) -> bool {
        self.period.is_none_or(|period| {
            self.covered
                .iter()
                .all(|(start, length)| (cut - start + margin).rem_euclid(period) > length + margin)
        })
    }

    /// A range of one period, `default` if it does not start in a closed boundary. Returns `None`
    /// if every straight cut meets one. The samples of the `open` boundaries are where the cut
    /// can end.
    pub(super) fn choose(
        &self,
        default: (f64, f64),
        open: &[&Vec<SurfacePoint>],
    ) -> Option<(f64, f64)> {
        let Some(period) = self.period.filter(|p| p.near(&(default.1 - default.0))) else {
            return Some(default);
        };
        let steps = open.iter().flat_map(|points| points.windows(2));
        let steps = steps.map(|p| (p[1].uv[self.axis] - p[0].uv[self.axis]).abs());
        let margin = steps.fold(TOLERANCE, f64::max);
        if self.is_clear(default.0, margin) {
            return Some(default);
        }
        // The widest gap starts at the end of a boundary.
        let gap = |&(start, length): &(f64, f64)| {
            let end = start + length;
            let others = self.covered.iter();
            let gaps = others.map(|(start, _)| (start - end).rem_euclid(period));
            (end, gaps.fold(period, f64::min))
        };
        let gaps = self.covered.iter().map(gap);
        let (end, width) = gaps.max_by(|a, b| a.1.total_cmp(&b.1))?;
        let cut = end + width / 2.;
        let start = default.0 + (cut - default.0).rem_euclid(period);
        self.is_clear(cut, margin)
            .then_some((start, start + default.1 - default.0))
    }

    /// Moves every closed boundary by whole periods into `range`.
    pub(super) fn apply(&self, closed: &mut [Vec<SurfacePoint>], range: (f64, f64)) {
        let Some(period) = self.period else { return };
        for (points, (start, length)) in closed.iter_mut().zip(&self.covered) {
            let turns = ((start + length / 2. - range.0) / period).floor();
            points
                .iter_mut()
                .for_each(|p| p.uv[self.axis] -= turns * period);
        }
    }
}
