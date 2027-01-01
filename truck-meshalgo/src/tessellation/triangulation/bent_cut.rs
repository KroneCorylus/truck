//! Cuts a periodic surface open along a bent line, where the holes of a face leave no straight one.

use super::*;
use std::collections::BTreeMap;

/// Whole periods in both parameters.
type Turns = [i32; 2];

fn add(a: Turns, b: Turns) -> Turns { [a[0] + b[0], a[1] + b[1]] }

fn sub(a: Turns, b: Turns) -> Turns { [a[0] - b[0], a[1] - b[1]] }

/// A point, and how far it is moved.
type Place = (usize, Turns);

fn moved(places: impl Iterator<Item = Place>, by: Turns) -> impl Iterator<Item = Place> {
    places.map(move |(point, turns)| (point, add(turns, by)))
}

/// A way along boundaries and bridges with the face on its left. It starts again `turns` away from
/// its first place.
struct Walk {
    places: Vec<Place>,
    turns: Turns,
}

impl Walk {
    /// The place at `start` and the next `steps` ones.
    fn way(&self, start: usize, steps: usize) -> impl Iterator<Item = Place> + '_ {
        let len = self.places.len();
        (start..=start + steps).map(move |i| {
            let (point, turns) = self.places[i % len];
            let rounds = (i / len) as i32;
            (point, add(turns, self.turns.map(|turn| rounds * turn)))
        })
    }

    /// Once round from `start` to its next copy.
    fn round(&self, start: usize) -> impl Iterator<Item = Place> + '_ {
        self.way(start, self.places.len())
    }
}

/// The points that walks lead through, on a surface that closes after `periods`.
struct Points {
    points: Vec<SurfacePoint>,
    periods: [Option<f64>; 2],
}

impl Points {
    fn at(&self, (point, turns): Place) -> SurfacePoint {
        let by = |axis: usize| f64::from(turns[axis]) * self.periods[axis].unwrap_or(0.);
        let mut found = self.points[point];
        found.uv += Vector2::new(by(0), by(1));
        found
    }

    /// Where `walk` passes `point` with the face in the direction `to`. A walk passes a point with
    /// several bridges more than once.
    fn position(&self, walk: &Walk, point: usize, to: Vector2) -> Option<usize> {
        let opens = |i: usize| {
            let len = walk.places.len();
            let around: Vec<_> = walk.way((i + len - 1) % len, 2).collect();
            let [before, here, after] = [0, 1, 2].map(|i| self.at(around[i]).uv);
            let after = after - here;
            let angle = |way: Vector2| after.perp_dot(way).atan2(after.dot(way));
            let left = |way: Vector2| match angle(way) {
                angle if angle > 0. => angle,
                angle => angle + std::f64::consts::TAU,
            };
            left(to) < left(before - here)
        };
        let mut passes = walk.places.iter().positions(|place| place.0 == point);
        passes.find(|&i| opens(i))
    }

    /// The edges of a triangulation between all boundaries, the shortest first. Each leads from a
    /// point to a place. None of them crosses a boundary, and together they connect all of them.
    /// Returns `None` if boundaries cross each other.
    fn edges(&self, walks: &[Walk], metric: &MeshMetric) -> Option<Vec<(usize, Place)>> {
        const SLACK: f64 = 1e-6;
        let first = self.points[0].uv;
        // How many periods a parameter lies behind the first point.
        let turns = |uv: Point2, axis: usize| {
            self.periods[axis].map_or(0., |period| (uv[axis] - first[axis]) / period)
        };
        let mut triangulation = Cdt::new();
        let mut places = HashMap::<FixedVertexHandle, Place>::default();
        for walk in walks {
            let bounds: BoundingBox<_> = walk.round(0).map(|place| self.at(place).uv).collect();
            // Edges that start in the first period can end in the ones beside it.
            let copies = |axis: usize| match self.periods[axis] {
                Some(_) => {
                    let [low, high] = [bounds.min(), bounds.max()].map(|uv| turns(uv, axis));
                    (-1. - high).ceil() as i32..=(2. - low).floor() as i32
                }
                None => 0..=0,
            };
            for (u, v) in copies(0).cartesian_product(copies(1)) {
                let round = moved(walk.round(0), [u, v]).map(|place| {
                    let uv = self.at(place).uv;
                    let vertex = triangulation.insert(metric.vertex(uv.x, uv.y)).ok()?;
                    places.insert(vertex, place);
                    Some(vertex)
                });
                let round = round.collect::<Option<Vec<_>>>()?;
                for (a, b) in round.into_iter().tuple_windows() {
                    if a != b && triangulation.try_add_constraint(a, b).is_empty() {
                        return None;
                    }
                }
            }
        }
        let mut edges = BTreeMap::new();
        for edge in triangulation.undirected_edges() {
            let mut ends = edge.vertices().map(|vertex| places[&vertex.fix()]);
            let uvs = ends.map(|place| self.at(place).uv);
            let within = |uv: &Point2, low: f64, high: f64| {
                let mut turns = (0..2).map(|axis| turns(*uv, axis));
                turns.all(|turn| low - SLACK < turn && turn < high + SLACK)
            };
            if edge.is_constraint_edge()
                || !uvs.iter().any(|uv| within(uv, 0., 1.))
                || !uvs.iter().all(|uv| within(uv, -1., 2.))
            {
                continue;
            }
            // Copies of an edge differ in where they start.
            ends.sort();
            let [(from, start), (to, end)] = ends;
            edges.insert((from, (to, sub(end, start))), edge.length_2());
        }
        let mut edges: Vec<_> = edges.into_iter().collect();
        edges.sort_by(|a, b| a.1.total_cmp(&b.1));
        Some(edges.into_iter().map(|(edge, _)| edge).collect())
    }

    /// Adds the points between two places, and returns where they lie.
    fn bridge(
        &mut self,
        surface: &impl PreMeshableSurface,
        (from, to): (usize, Place),
        tol: f64,
    ) -> Option<Vec<Place>> {
        let between = polyline_on_surface(surface, self.points[from], self.at(to), tol)?;
        let first = self.points.len();
        let inner = between.len().saturating_sub(2);
        self.points.extend(between.into_iter().skip(1).take(inner));
        Some((first..self.points.len()).map(|i| (i, [0; 2])).collect())
    }
}

/// The line around an end of a surface that closes along `axis`, in the direction of `turn`.
fn end_line(
    surface: &impl PreMeshableSurface,
    (axis, period): (usize, f64),
    from: f64,
    turn: i32,
    tol: f64,
) -> Option<Vec<SurfacePoint>> {
    let mut ranges: [Option<(f64, f64)>; 2] = surface.try_range_tuple().into();
    let (start, end) = ranges[1 - axis]?;
    // The left of a way along u is above it, and that of a way along v below.
    let height = if (turn > 0) == (axis == 0) {
        start
    } else {
        end
    };
    ranges[axis] = Some((from, from + period));
    let (udiv, vdiv) = surface.try_parameter_division((ranges[0]?, ranges[1]?), tol)?;
    let division = if axis == 0 { udiv } else { vdiv };
    let line = division.into_iter().map(|t| {
        let mut uv = Point2::new(height, height);
        uv[axis] = t;
        Some((uv, surface.try_subs(uv.x, uv.y)?).into())
    });
    let mut line = line.collect::<Option<Vec<_>>>()?;
    if turn < 0 {
        line.reverse();
    }
    Some(line)
}

/// Joins the boundaries of a face into one that closes in the parameters. It follows all of them,
/// and passes every bridge between two of them once in each direction. The `open` boundaries go
/// round a period, and the `closed` ones do not repeat their first point. Returns `None` if they
/// do not bound one face.
pub(super) fn join_boundaries(
    closed: Vec<Vec<SurfacePoint>>,
    mut open: Vec<Vec<SurfacePoint>>,
    surface: &impl PreMeshableSurface,
    tol: f64,
) -> Option<Vec<SurfacePoint>> {
    let periods = trims::closing_periods(surface);
    let round = |points: &Vec<SurfacePoint>| -> Option<Turns> {
        let along = points.last()?.uv - points[0].uv;
        let turns = [0, 1].map(|axis| periods[axis].map_or(0., |p| (along[axis] / p).round()));
        let whole = (0..2).map(|axis| turns[axis] * periods[axis].unwrap_or(0.) - along[axis]);
        let whole = whole.into_iter().all(|rest| rest.abs() < 1.0e-3);
        whole.then_some(turns.map(|turn| turn as i32))
    };
    // A surface that closes one way ends where no rim does.
    let axis = match periods {
        [Some(period), None] => Some((0, period)),
        [None, Some(period)] => Some((1, period)),
        _ => None,
    };
    if let Some((axis, period)) = axis {
        let from = open.iter().chain(&closed).find_map(|points| points.first());
        let from = from?.uv[axis];
        let ends = match open.len() {
            0 => vec![1, -1],
            1 => vec![-round(&open[0])?[axis]],
            _ => Vec::new(),
        };
        for turn in ends {
            open.push(end_line(surface, (axis, period), from, turn, tol)?);
        }
    }

    let mut points = Vec::new();
    let mut walks = Vec::new();
    // Joined boundaries have the same number.
    let mut groups = Vec::new();
    let closed = closed.into_iter().map(|points| Some(([0; 2], points)));
    let open = open.into_iter().map(|mut points| {
        let turns = round(&points)?;
        points.pop();
        Some((turns, points))
    });
    for boundary in closed.chain(open) {
        let (turns, mut boundary) = boundary?;
        boundary.dedup_by(|a, b| a.uv == b.uv);
        let places = (points.len()..).zip(&boundary);
        let places: Vec<_> = places.map(|(i, _)| (i, [0; 2])).collect();
        groups.resize(points.len() + boundary.len(), walks.len());
        points.append(&mut boundary);
        walks.push(Walk { places, turns });
    }
    let speed = points.iter().fold(Vector2::zero(), |speed, p| {
        speed
            + Vector2::new(
                surface.uder(p.x, p.y).magnitude(),
                surface.vder(p.x, p.y).magnitude(),
            )
    });
    let metric = MeshMetric {
        origin: points.first()?.uv,
        scale: speed / speed.x.max(speed.y),
    };
    let mut points = Points { points, periods };
    // Holes alone leave a surface closed that closes both ways. It has to be cut twice.
    let mut is_closed = walks.iter().all(|walk| walk.turns == [0; 2]);
    for (from, to) in points.edges(&walks, &metric)? {
        let is_joined = groups[from] == groups[to.0];
        if is_joined && !is_closed {
            continue;
        }
        let along = points.at(to).uv - points.points[from].uv;
        let pass = |point: usize, to: Vector2| {
            let mut walks = walks.iter().enumerate();
            walks.find_map(|(i, walk)| Some((i, points.position(walk, point, to)?)))
        };
        let (Some((x, i)), Some((y, j))) = (pass(from, along), pass(to.0, -along)) else {
            continue;
        };
        let start = walks[x].places[i].1;
        // Moves the second walk to where the edge meets it.
        let by = sub(add(start, to.1), walks[y].places[j].1);
        let is_open = walks.iter().any(|walk| walk.turns != [0; 2]);
        if x == y && (is_open || by == [0; 2] || i == j) {
            continue;
        }
        let bridge = points.bridge(surface, (from, to), tol)?;
        let there = |by: Turns| moved(bridge.iter().copied(), add(start, by));
        let back = |by: Turns| moved(bridge.iter().rev().copied(), add(start, by));
        if x == y {
            // The first edge round a period opens the boundary into two, one on each side.
            let walk = walks.swap_remove(x);
            let len = walk.places.len();
            let way = |from: usize, to: usize| walk.way(from, (to + len - from) % len);
            let against = sub([0; 2], by);
            walks.push(Walk {
                places: way(j, i).chain(there([0; 2])).collect(),
                turns: by,
            });
            walks.push(Walk {
                places: way(i, j).chain(back(against)).collect(),
                turns: against,
            });
        } else {
            let (first, turns) = (walks[x].turns, add(walks[x].turns, walks[y].turns));
            let second = moved(walks[y].round(j), add(by, first));
            let places = walks[x].round(i).chain(there(first)).chain(second);
            let places = places.chain(back(turns)).collect();
            walks[x] = Walk { places, turns };
            walks.swap_remove(y);
            is_closed &= !is_joined;
            let (group, joined) = (groups[from], groups[to.0]);
            let joined = groups.iter_mut().filter(|other| **other == joined);
            joined.for_each(|other| *other = group);
        }
    }
    let [walk] = &walks[..] else { return None };
    let boundary: Vec<_> = walk.places.iter().map(|&place| points.at(place)).collect();
    (walk.turns == [0; 2] && loop_orientation(&boundary) == Some(true)).then_some(boundary)
}
