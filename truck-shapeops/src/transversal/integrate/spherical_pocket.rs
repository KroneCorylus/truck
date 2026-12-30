use super::{through_hole::disk_inside, HashMap, SubtractionResult, BOOLEAN_IDENTITY};
use rustc_hash::FxHashSet;
use std::f64::consts::{PI, TAU};
use truck_modeling::*;

pub(super) fn sphere(shell: &Shell) -> Option<(Point3, f64)> {
    let mut patches = shell.iter().map(|face| {
        let surface = face.surface();
        if !matches!(surface, Surface::Sphere(_) | Surface::RevolutedCurve(_)) {
            return None;
        }
        let (Elementary::Sphere { center, radius }, outward) = surface.elementary()? else {
            return None;
        };
        (outward == face.orientation() && center.to_vec().is_finite() && radius.is_finite())
            .then_some((center, radius))
    });
    let (center, radius) = patches.next()??;
    for patch in patches {
        let (c, r) = patch?;
        if c.distance(center) > BOOLEAN_IDENTITY || (r - radius).abs() > BOOLEAN_IDENTITY {
            return None;
        }
    }
    Some((center, radius))
}

// Require clearance from every other support. An inward coaxial bore may
// touch the equator where it shares the floor's circular boundary.
fn opening(shell: &Shell, center: Point3, radius: f64) -> Option<(usize, Plane)> {
    let (index, plane) = shell.iter().enumerate().find_map(|(i, face)| {
        let Surface::Plane(plane) = face.oriented_surface() else {
            return None;
        };
        ((center - plane.origin()).dot(plane.normal()).abs() <= BOOLEAN_IDENTITY)
            .then_some((i, plane))
    })?;
    let limit = radius + TOLERANCE;
    let mut wall_edges = FxHashSet::default();
    let mut mouth = None;
    for (i, face) in shell.iter().enumerate() {
        if i == index {
            continue;
        }
        match face.surface().elementary()? {
            (Elementary::Plane(p), forward) => {
                let normal = if forward == face.orientation() {
                    p.normal()
                } else {
                    -p.normal()
                };
                let height = (p.origin() - center).dot(normal);
                if height.abs() > limit {
                    continue;
                }
                if height <= TOLERANCE
                    || (normal - plane.normal()).magnitude() > BOOLEAN_IDENTITY
                    || mouth.replace(face).is_some()
                {
                    return None;
                }
            }
            (
                Elementary::Sphere {
                    center: c,
                    radius: r,
                },
                _,
            ) if center.distance(c) > r + limit => (),
            (
                Elementary::Cylinder {
                    origin,
                    axis,
                    radius: r,
                },
                outward,
            ) => {
                let offset = (center - origin).cross(axis).magnitude();
                if (offset - r).abs() > limit {
                    continue;
                }
                if outward == face.orientation()
                    || (r - radius).abs() > BOOLEAN_IDENTITY
                    || offset > BOOLEAN_IDENTITY
                    || axis.cross(plane.normal()).magnitude() > BOOLEAN_IDENTITY
                    || !face
                        .edge_iter()
                        .any(|e| shell[index].edge_iter().any(|a| a.id() == e.id()))
                {
                    return None;
                }
                wall_edges.extend(face.edge_iter().map(|edge| edge.id()));
            }
            _ => return None,
        }
    }
    // A shallow bore's top plane crosses the ball in empty space. Its entire
    // inner loop must belong to the same walls that meet the floor.
    if let Some(face) = mouth {
        let loops = face.absolute_boundaries();
        if loops.len() < 2
            || !loops
                .iter()
                .any(|wire| wire.iter().all(|edge| wall_edges.contains(&edge.id())))
        {
            return None;
        }
    }
    Some((index, plane))
}

fn floor_rim(face: &Face, center: Point3, normal: Vector3, radius: f64) -> Option<Wire> {
    let mut wires = face.boundaries();
    if wires.len() != 1 {
        return None;
    }
    let rim = wires.pop()?;
    let mut turn = 0.;
    for edge in &rim {
        let Curve::Conic(arc) = edge.oriented_curve() else {
            return None;
        };
        let (c, r, axis) = round_circle(&arc)?;
        let (a, b) = arc.range_tuple();
        if center.distance(c) > BOOLEAN_IDENTITY
            || (radius - r).abs() > BOOLEAN_IDENTITY
            || axis.cross(normal).magnitude() > BOOLEAN_IDENTITY
            || (axis.dot(normal) > 0.) != arc.orientation()
            || b <= a
            || b - a > PI + BOOLEAN_IDENTITY
        {
            return None;
        }
        turn += b - a;
    }
    ((turn - TAU).abs() <= BOOLEAN_IDENTITY).then_some(rim)
}

fn hemisphere(rim: &Wire, center: Point3, normal: Vector3, radius: f64) -> Option<Shell> {
    let pole = builder::vertex(center - radius * normal);
    let meridians: Vec<Edge> = rim
        .iter()
        .map(|e| builder::circle_arc(&pole, e.front(), e.front().point() - center))
        .collect();
    rim.iter()
        .enumerate()
        .map(|(i, edge)| {
            let wire = vec![
                meridians[i].clone(),
                edge.clone(),
                meridians[(i + 1) % rim.len()].inverse(),
            ]
            .into();
            let surface = RevolutedCurve::by_revolution(meridians[i].curve(), center, normal);
            Face::try_new(vec![wire], Processor::new(surface).into()).ok()
        })
        .collect()
}

pub(super) fn subtract(
    target: &Solid,
    tool: &Solid,
    tol: f64,
) -> Option<SubtractionResult<Curve, Surface>> {
    let [ball] = tool.boundaries().as_slice() else {
        return None;
    };
    let [stock] = target.boundaries().as_slice() else {
        return None;
    };
    let (center, radius) = sphere(ball)?;
    if radius <= tol.max(TOLERANCE) {
        return None;
    }
    let (index, plane) = opening(stock, center, radius)?;
    let normal = plane.normal();
    Solid::try_new(tool.boundaries().clone()).ok()?;
    Solid::try_new(target.boundaries().clone()).ok()?;
    let mut shell = stock.clone();
    let original = &stock[index];
    let mut face_sources: HashMap<_, _> = stock.iter().map(|f| (f.id(), f.id())).collect();
    face_sources.remove(&original.id());
    let rim = if let Some(rim) = floor_rim(original, center, normal, radius) {
        shell.remove(index);
        rim
    } else {
        if !disk_inside(original, center, normal, radius)? {
            return None;
        }
        let start = builder::vertex(center + radius * plane.u_axis().normalize());
        let rim: Wire = builder::rsweep(&start, center, normal, Rad(TAU), 4);
        shell[index].try_add_boundary(rim.inverse()).ok()?;
        face_sources.insert(shell[index].id(), original.id());
        rim
    };
    shell.extend(hemisphere(&rim, center, normal, radius)?);
    Some(SubtractionResult {
        solid: Solid::try_new(vec![shell]).ok()?,
        removed_material: true,
        face_sources,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_isolated_equators_take_the_analytic_path() {
        let block = primitive::cuboid(BoundingBox::from_iter([
            Point3::new(-3., -3., -2.),
            Point3::new(3., 3., 0.),
        ]));
        let center = Point3::origin();
        let start = builder::vertex(center + Vector3::unit_y());
        let arc: Wire = builder::rsweep(&start, center, Vector3::unit_x(), Rad(PI), 3);
        let mut ball = Solid::new(vec![builder::cone(&arc, Vector3::unit_y(), Rad(TAU), 4)]);
        let cut = |tool: &Solid| subtract(&block, tool, 0.01);
        let pocket = cut(&ball).unwrap();
        for offset in [
            Vector3::new(0., 0., 0.0001),
            Vector3::new(2., 0., 0.),
            Vector3::new(2.5, 0., 0.),
            Vector3::new(5., 0., 0.),
        ] {
            assert!(cut(&builder::translated(&ball, offset)).is_none());
        }
        assert!(cut(&builder::scaled(&ball, center, Vector3::new(1., 1., 1.1))).is_none());
        assert!(cut(&builder::scaled(&ball, center, Vector3::new(2., 2., 2.))).is_none());
        assert!(subtract(&pocket.solid, &ball, 0.01).is_none());
        ball.not();
        assert!(cut(&ball).is_none());
    }
}
