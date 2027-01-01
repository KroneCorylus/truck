//! How far the contacts of a chamfer continue past the ends of its edge.
use super::chamfer::{contact_pair, station, ContactExtent, DistanceMode};
use truck_modeling::*;

/// Points on each edge of an outline.
const DIVISIONS: usize = 32;

/// The loop of `face` through `edge` in the parameters of its surface.
fn outline(face: &Face, edge: &Edge) -> Option<Vec<Point2>> {
    let surface = face.oriented_surface();
    let boundaries = face.boundaries();
    let boundary = boundaries
        .iter()
        .find(|wire| wire.iter().any(|e| e.id() == edge.id()))?;
    let mut points: Vec<Point2> = Vec::new();
    for e in boundary {
        let curve = e.oriented_curve();
        let (a, b) = curve.range_tuple();
        for i in 0..DIVISIONS {
            let point = curve.try_subs(a + (b - a) * i as f64 / DIVISIONS as f64)?;
            let hint = points.last().map(|uv| (uv.x, uv.y));
            points.push(surface.search_nearest_parameter(point, hint, 100)?.into());
        }
    }
    Some(points)
}

fn contains(outline: &[Point2], uv: Point2) -> bool {
    let next = outline.iter().cycle().skip(1);
    let crossings = outline.iter().zip(next).filter(|(p, q)| {
        (p.y > uv.y) != (q.y > uv.y) && uv.x < p.x + (q.x - p.x) * (uv.y - p.y) / (q.y - p.y)
    });
    crossings.count() % 2 == 1
}

/// The length past each end of `edge` after which both contacts have left their faces. Returns
/// `None` if a contact ends before that.
pub(super) fn contact_reach(
    shell: &Shell,
    edge: &Edge,
    distances: (f64, f64),
    mode: DistanceMode,
) -> Option<[f64; 2]> {
    let mut supports = [None, None];
    for face in shell {
        if let Some(found) = face.edge_iter().find(|e| e.id() == edge.id()) {
            let side = usize::from(found.front() != edge.front());
            supports[side] = Some((face.oriented_surface(), outline(face, edge)?));
        }
    }
    let [Some((s0, outline0)), Some((s1, outline1))] = supports else {
        return None;
    };
    let (surfaces, outlines) = ([&s0, &s1], [outline0, outline1]);
    let guide = edge.oriented_curve();
    let (a, b) = guide.range_tuple();
    let step = distances.0.max(distances.1) / 8.;
    let extent = ContactExtent::Supports {
        knots: &[],
        joints: None,
        reach: [0.; 2],
    };
    let reach = |(end, sign): (f64, f64)| {
        let speed = guide.der(end).magnitude();
        let mut seeds = [None; 2];
        for i in 1..=256 {
            let length = step * i as f64;
            let t = end + sign * length / speed;
            let section = station(&guide, surfaces, t, extent, &mut seeds)?;
            let hints = &mut seeds.clone();
            let contacts = contact_pair(surfaces, section, distances, hints, extent, mode)?;
            if (0..2).all(|side| !contains(&outlines[side], contacts[side].0)) {
                return Some(length);
            }
        }
        None
    };
    Some([reach((a, -1.))?, reach((b, 1.))?])
}
