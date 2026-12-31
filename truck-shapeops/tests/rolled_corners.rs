//! Rounds that meet at corners between curved supports.
mod common;
use common::blend::{assert_step, edge_through};
use std::f64::consts::PI;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::{fillet::*, SplitClosedEdgesAndFaces};
use truck_stepio::r#in::Table;

/// Two discs whose centers are `2 * A` apart, extruded by `HEIGHT`.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Discs {
    /// The common part, with two convex corners.
    Lens,
    /// The union, with two reflex corners.
    Union,
}

const DISC: f64 = 5.;
const A: f64 = 3.;
const HEIGHT: f64 = 4.;

impl Discs {
    fn solid(self) -> Solid {
        let y = (DISC * DISC - A * A).sqrt();
        let x = match self {
            Self::Lens => DISC - A,
            Self::Union => DISC + A,
        };
        let v = builder::vertices([Point3::new(0., -y, 0.), Point3::new(0., y, 0.)]);
        let wire = wire![
            builder::circle_arc(&v[0], &v[1], Point3::new(x, 0., 0.)),
            builder::circle_arc(&v[1], &v[0], Point3::new(-x, 0., 0.)),
        ];
        let base = builder::try_attach_plane(&[wire]).unwrap();
        builder::tsweep(&base, HEIGHT * Vector3::unit_z())
    }

    /// The half of positive y, whose wall at `y = 0` is perpendicular to both others, and a point on
    /// either curved edge of its base.
    fn half(self) -> (Solid, [Point3; 2]) {
        let side = if self == Self::Lens { -1. } else { 1. };
        let corner = (DISC * DISC - A * A).sqrt().atan2(-side * A);
        let [start, middle, end] = [0., corner / 2., corner].map(|t: f64| {
            [1., -1.].map(|x| Point3::new(x * (side * A + DISC * t.cos()), DISC * t.sin(), 0.))
        });
        let v = builder::vertices([start[0], end[0], start[1]]);
        let wire = wire![
            builder::circle_arc(&v[0], &v[1], middle[0]),
            builder::circle_arc(&v[1], &v[2], middle[1]),
            builder::line(&v[2], &v[0]),
        ];
        let base = builder::try_attach_plane(&[wire]).unwrap();
        (builder::tsweep(&base, HEIGHT * Vector3::unit_z()), middle)
    }

    fn area(self, radius: f64) -> f64 {
        let common =
            2. * radius * radius * (A / radius).acos() - 2. * A * (radius * radius - A * A).sqrt();
        match self {
            Self::Lens => common,
            Self::Union => 2. * PI * radius * radius - common,
        }
    }

    /// The area inside a rounded rim where the ball touches the wall `offset` further out.
    fn section(self, offset: f64, radius: f64, rounded: usize) -> f64 {
        let sharp = self.area(DISC - offset);
        // Rounding both corners of the lens leaves the discs that fit into it.
        let core = DISC - radius;
        let left = radius - offset;
        let perimeter = 4. * core * (A / core).acos();
        let round = self.area(core) + perimeter * left + PI * left * left;
        (sharp * (2 - rounded) as f64 + round * rounded as f64) / 2.
    }

    fn volume(self, radius: f64, rims: usize, rounded: usize) -> f64 {
        let n = 4000;
        let quarter: f64 = (0..n)
            .map(|i| {
                let angle = (i as f64 + 0.5) / n as f64 * PI / 2.;
                let area = self.section(radius * (1. - angle.cos()), radius, rounded);
                area * radius * angle.cos() * PI / 2. / n as f64
            })
            .sum();
        self.section(0., radius, rounded) * (HEIGHT - rims as f64 * radius) + quarter * rims as f64
    }
}

/// Points on the walls' edges at the rim of height `z`, and on the vertical edges.
fn rim(discs: Discs, z: f64) -> [Point3; 2] {
    let x = if discs == Discs::Lens {
        DISC - A
    } else {
        DISC + A
    };
    [Point3::new(x, 0., z), Point3::new(-x, 0., z)]
}

fn vertical(count: usize) -> Vec<Point3> {
    let y = (DISC * DISC - A * A).sqrt();
    [y, -y][..count]
        .iter()
        .map(|&y| Point3::new(0., y, HEIGHT / 2.))
        .collect()
}

#[test]
fn rims_of_curved_walls_meet_at_corners() {
    let mut cases = Vec::new();
    for (radius, both) in [(0.2, 1), (0.7, 2)] {
        for rims in 1..=both {
            cases.push((Discs::Union, radius, rims, 0));
            for rounded in 0..=2 {
                cases.push((Discs::Lens, radius, rims, rounded));
            }
        }
    }
    let transform = Matrix4::from_translation(Vector3::new(7., -11., 13.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for (discs, radius, rims, rounded) in cases {
        let mut points: Vec<_> = [HEIGHT, 0.][..rims]
            .iter()
            .flat_map(|&z| rim(discs, z))
            .collect();
        points.extend(vertical(rounded));
        let expected = discs.volume(radius, rims, rounded);
        for (matrix, reverse) in [(Matrix4::identity(), false), (transform, true)] {
            let solid = builder::transformed(&discs.solid(), matrix);
            let shell = &solid.boundaries()[0];
            let mut edges: Vec<_> = points
                .iter()
                .map(|&p| edge_through(shell, matrix.transform_point(p)).id())
                .collect();
            if reverse {
                edges.reverse();
            }
            let case = (discs, radius, rims, rounded, reverse);
            let result = try_fillet_solid_edges(&solid, &edges, radius, 1e-4)
                .unwrap_or_else(|e| panic!("{case:?}: {e}"));
            assert!(result.solid.is_geometric_consistent(), "{case:?}");
            common::assert_solid(&result.solid, expected, &[0], 2e-3);
            assert_step(&result.solid, expected, 2e-3);
        }
    }
}

/// The rounds of both curved walls crease at their corner and end on the third wall.
#[test]
fn an_open_chain_of_rims_creases_at_its_corner() {
    let transform = Matrix4::from_translation(Vector3::new(7., -11., 13.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for discs in [Discs::Lens, Discs::Union] {
        let (half, middle) = discs.half();
        for (radius, rims, matrix) in [(0.7, 1, Matrix4::identity()), (0.4, 2, transform)] {
            let solid = builder::transformed(&half, matrix);
            let ids: Vec<_> = [HEIGHT, 0.][..rims]
                .iter()
                .flat_map(|&z| middle.map(|p| p + z * Vector3::unit_z()))
                .map(|p| edge_through(&solid.boundaries()[0], matrix.transform_point(p)).id())
                .collect();
            let result = try_fillet_solid_edges(&solid, &ids, radius, 1e-4)
                .unwrap_or_else(|e| panic!("{discs:?} {radius}: {e}"));
            assert!(result.solid.is_geometric_consistent());
            let expected = discs.volume(radius, rims, 0) / 2.;
            common::assert_solid(&result.solid, expected, &[0], 1e-3);
            assert_step(&result.solid, expected, 1e-3);
        }
    }
}

#[test]
fn rims_without_room_for_the_ball_are_rejected() {
    // No ball of radius 2.1 fits between the walls of the lens, and none of 2.1 between the caps.
    for (discs, rims, rounded) in [
        (Discs::Lens, 1, 0),
        (Discs::Lens, 1, 2),
        (Discs::Union, 2, 0),
    ] {
        let solid = discs.solid();
        let edges: Vec<_> = [HEIGHT, 0.][..rims]
            .iter()
            .flat_map(|&z| rim(discs, z))
            .chain(vertical(rounded))
            .map(|p| edge_through(&solid.boundaries()[0], p).id())
            .collect();
        assert!(
            try_fillet_solid_edges(&solid, &edges, 2.1, 1e-4).is_err(),
            "{discs:?} {rims} {rounded}"
        );
    }
}

/// A polygon in the plane `y = 0`, given counterclockwise by radius and height, revolved about the
/// z axis from there to `angle`.
struct Sector {
    profile: Vec<(f64, f64)>,
    angle: f64,
}

/// A distance into the material from one support.
type Depth = Box<dyn Fn(Point3) -> f64>;

impl Sector {
    fn solid(&self) -> Solid {
        let n = self.profile.len();
        let on_axis = |i: usize| self.profile[i % n].0 == 0.;
        let turn = Matrix4::from_angle_z(Rad(self.angle));
        let start: Vec<_> = (0..n)
            .map(|i| builder::vertex(Point3::new(self.profile[i].0, 0., self.profile[i].1)))
            .collect();
        let end: Vec<_> = (0..n)
            .map(|i| match on_axis(i) {
                true => start[i].clone(),
                false => builder::transformed(&start[i], turn),
            })
            .collect();
        let slopes: Vec<_> = (0..n)
            .map(|i| {
                let j = (i + 1) % n;
                let slope = builder::line(&start[i], &start[j]);
                match on_axis(i) && on_axis(j) {
                    true => [slope.clone(), slope],
                    false => [slope, builder::line(&end[i], &end[j])],
                }
            })
            .collect();
        let rims: Vec<_> = (0..n)
            .map(|i| (!on_axis(i)).then(|| builder::circle_arc(&start[i], &end[i], self.rim(i))))
            .collect();
        let plane = |wire: Wire| builder::try_attach_plane(&[wire]).unwrap();
        let mut shell: Shell = vec![
            plane(slopes.iter().map(|[slope, _]| slope.clone()).collect()),
            plane(
                slopes
                    .iter()
                    .rev()
                    .map(|[_, slope]| slope.inverse())
                    .collect(),
            ),
        ]
        .into();
        for i in (0..n).filter(|&i| !on_axis(i) || !on_axis(i + 1)) {
            let mut wire = wire![slopes[i][0].inverse()];
            wire.extend(rims[i].clone());
            wire.push_back(slopes[i][1].clone());
            wire.extend(rims[(i + 1) % n].as_ref().map(Edge::inverse));
            shell.push(if self.profile[i].1 == self.profile[(i + 1) % n].1 {
                plane(wire)
            } else {
                let slope = slopes[i][0].curve();
                let side =
                    RevolutedCurve::by_revolution(slope, Point3::origin(), Vector3::unit_z());
                let side: Surface = Processor::new(side).into();
                Face::new(vec![wire], side.inverse())
            });
        }
        Solid::new(vec![shell])
    }

    fn cap(&self) -> Depth { Box::new(|p| p.y) }

    /// The face swept by the side of the profile that starts at vertex `i`.
    fn side(&self, i: usize) -> Depth {
        let (a, b) = (self.profile[i], self.profile[(i + 1) % self.profile.len()]);
        let (x, z) = (b.0 - a.0, b.1 - a.1);
        let length = x.hypot(z);
        Box::new(move |p| ((p.z - a.1) * x - (p.x.hypot(p.y) - a.0) * z) / length)
    }

    /// The middle of the edge swept by vertex `i`.
    fn rim(&self, i: usize) -> Point3 {
        let ((x, z), t) = (self.profile[i], self.angle / 2.);
        Point3::new(x * t.cos(), x * t.sin(), z)
    }

    /// The middle of the edge of the cap at the side that starts at vertex `i`.
    fn slope(&self, i: usize) -> Point3 {
        let (a, b) = (self.profile[i], self.profile[(i + 1) % self.profile.len()]);
        Point3::new((a.0 + b.0) / 2., 0., (a.1 + b.1) / 2.)
    }
}

/// The distance from `p` to the ball that touches the supports and has its center in the normal
/// plane through `p` of the path along two of them. The ball is outside for a negative `radius`.
fn gap(supports: &[&Depth], radius: f64, p: Point3) -> f64 {
    let gradient = |f: &Depth, p: Point3| {
        let axes = [Vector3::unit_x(), Vector3::unit_y(), Vector3::unit_z()];
        let [x, y, z] = axes.map(|e| (f(p + e * 1e-5) - f(p - e * 1e-5)) / 2e-5);
        Vector3::new(x, y, z)
    };
    let solve = |start: Point3| {
        let mut c = start;
        for _ in 0..100 {
            let (a, b) = (gradient(supports[0], c), gradient(supports[1], c));
            let along = a.cross(b);
            let (third, rest) = match supports.get(2) {
                Some(f) => (gradient(f, c), radius - f(c)),
                None => (along, along.dot(p - c)),
            };
            let step = Matrix3::from_cols(a, b, third).transpose().invert()?
                * Vector3::new(radius - supports[0](c), radius - supports[1](c), rest);
            // Whole steps can alternate about a center where its path is as curved as the ball.
            c += step / 2.;
            if step.magnitude() < 1e-10 {
                return Some(c);
            }
        }
        None
    };
    let inside = supports.iter().map(|f| p + radius * gradient(f, p));
    inside
        .filter_map(solve)
        .map(|c| (c.distance(p) - radius.abs()).abs())
        .fold(f64::INFINITY, f64::min)
}

/// The supports that a ball touches, and its radius as in [`gap`].
type Roll<'a> = (&'a [usize], f64);

/// Checks every generated face against the ball of one of the `rolls`. `inverse` leads from the
/// result to the supports.
fn assert_rolled(result: &BlendResult, supports: &[Depth], rolls: &[Roll<'_>], inverse: Matrix4) {
    assert!(result.solid.is_geometric_consistent());
    common::assert_topology(&result.solid, &[0]);
    common::assert_mesh_closed(&result.solid, 5e-3);
    for (i, face) in result.generated_faces.iter().enumerate() {
        let mesh = Shell::from(vec![face.clone()])
            .triangulation(1e-3)
            .to_polygon();
        let points = mesh.positions().iter().map(|&p| inverse.transform_point(p));
        let points: Vec<_> = points.collect();
        // The largest gap to the ball, or distance on the wrong side of the supports it touches.
        let worst = |&(touched, radius): &Roll<'_>| {
            let touched: Vec<_> = touched.iter().map(|&i| &supports[i]).collect();
            let error = |&p: &Point3| {
                let passed = touched.iter().map(|f| -f(p) * radius.signum());
                passed.fold(gap(&touched, radius, p), f64::max)
            };
            points.iter().map(error).fold(0., f64::max)
        };
        let error = rolls.iter().map(worst).fold(f64::INFINITY, f64::min);
        assert!(error < 2e-5, "generated face {i} is {error} from its ball");
    }
}

#[test]
fn a_ball_stands_still_where_three_rounds_meet_on_a_cone() {
    // Each corner is on the cap at `y = 0`, at the vertex between two sides of the profile.
    let cases = [
        // The hollow side of a cone against its base.
        (vec![(2., 0.), (3., 0.), (2.5, 0.5)], 2.0, 0, 0.1),
        (vec![(2., 0.), (3., 0.), (2.5, 0.5)], 2.0, 0, 0.05),
        // A cone above a shaft. The caps meet in a concave edge along the axis, so the round of
        // the slope ends beyond the apex, and the one of the shoulder inside the shaft.
        (
            vec![(0., -1.), (0.5, -1.), (0.5, 0.), (2., 0.), (0., 2.)],
            1.5 * PI,
            3,
            0.1,
        ),
        (
            vec![(0., -1.), (0.5, -1.), (0.5, 0.), (2., 0.), (0., 1.2)],
            1.5 * PI,
            3,
            0.07,
        ),
    ];
    let transform = Matrix4::from_translation(Vector3::new(7., -11., 13.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for (profile, angle, corner, radius) in cases {
        let sector = Sector { profile, angle };
        let n = sector.profile.len();
        let before = (corner + n - 1) % n;
        let points = [
            sector.rim(corner),
            sector.slope(before),
            sector.slope(corner),
        ];
        let supports = [sector.cap(), sector.side(before), sector.side(corner)];
        for (matrix, turn) in [(Matrix4::identity(), 0), (transform, 1), (transform, 2)] {
            let solid = builder::transformed(&sector.solid(), matrix);
            let shell = &solid.boundaries()[0];
            let mut edges = points.map(|p| edge_through(shell, matrix.transform_point(p)).id());
            edges.rotate_left(turn);
            let result = try_fillet_solid_edges(&solid, &edges, radius, 1e-4)
                .unwrap_or_else(|e| panic!("{:?} {radius} {turn}: {e}", sector.profile));
            assert_eq!(result.generated_faces.len(), 4);
            let touched: [&[usize]; 4] = [&[1, 2], &[0, 1], &[0, 2], &[0, 1, 2]];
            let rolls = touched.map(|touched| (touched, radius));
            assert_rolled(&result, &supports, &rolls, matrix.invert().unwrap());
        }
    }
}

/// The end faces of a shoulder are split by seams that lead to the ends of its edge, and have to
/// reach on to the round there.
#[test]
fn a_round_ends_on_the_seam_of_a_split_face() {
    let profile = [(1., 0.), (3., 0.), (3., 1.), (2., 1.), (2., 2.), (1., 2.)];
    let sector = Sector {
        profile: profile.to_vec(),
        angle: 2.5,
    };
    let corner = 3;
    let transform = Matrix4::from_translation(Vector3::new(7., -11., 13.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for (s, matrix) in [(0.3, Matrix4::identity()), (0.6, transform)] {
        // Pappus: the profile, and the square beside the shoulder without the quarter of the ball.
        let moment =
            4. + 1.5 + s * s * (2. + s / 2.) - PI * s * s / 4. * (2. + s - 4. * s / (3. * PI));
        let expected = sector.angle * moment;
        let mut shell = sector.solid().into_boundaries().pop().unwrap();
        for end in 0..2 {
            let at = |i: usize| {
                let (x, z) = sector.profile[i];
                let turn = Matrix4::from_angle_z(Rad(sector.angle * end as f64));
                let p = turn.transform_point(Point3::new(x, 0., z));
                shell[end]
                    .vertex_iter()
                    .find(|v| v.point().near(&p))
                    .unwrap()
            };
            let seam = builder::line(&at(corner), &at(0));
            let (a, b) = shell[end].cut_by_edge(seam).unwrap();
            shell[end] = a;
            shell.push(b);
        }
        let solid = builder::transformed(&Solid::new(vec![shell]), matrix);
        let rim = matrix.transform_point(sector.rim(corner));
        let edge = edge_through(&solid.boundaries()[0], rim);
        let result = try_fillet_solid_along_wire(&solid, &wire![edge], s, 1e-4)
            .unwrap_or_else(|e| panic!("{s}: {e}"));
        assert!(result.solid.is_geometric_consistent());
        common::assert_solid(&result.solid, expected, &[0], 1e-3);
        assert_step(&result.solid, expected, 1e-3);
    }
}

/// The solid of OCCT's `blend/simple` H cases at a hundredth of its size: a cone under half an
/// ellipsoid with semiaxes 1.5 and 1, without the quadrant of positive x and negative y.
fn ellipsoid_sector() -> Solid {
    let step = include_str!("fixtures/ellipsoid-sectors/H2.step");
    let table = Table::from_step(step).unwrap();
    let brep = table.manifold_solid_brep.values().next().unwrap();
    let (mut raw, skipped) = table.to_compressed_solid(brep).unwrap();
    assert!(skipped.is_empty());
    raw.split_closed_edges_and_faces(1e-5);
    let mapped = raw.try_mapped(
        |p| Some(*p),
        |c| Curve::try_from(c).ok(),
        |s| Surface::try_from(s).ok(),
    );
    let solid = Solid::extract(mapped.unwrap()).unwrap();
    builder::transformed(&solid, Matrix4::from_scale(0.01))
}

/// The distance into the upper half of an ellipsoid of revolution.
fn ellipsoid(a: f64, b: f64) -> Depth {
    Box::new(move |p| {
        let (x, z) = (p.x.hypot(p.y), p.z);
        let mut t = (z * a).atan2(x * b);
        for _ in 0..8 {
            let (sin, cos) = t.sin_cos();
            let slope = (a * a - b * b) * sin * cos - x * a * sin + z * b * cos;
            let bend = (a * a - b * b) * (cos * cos - sin * sin) - x * a * cos - z * b * sin;
            t -= slope / bend;
        }
        let (sin, cos) = t.sin_cos();
        let normal = Vector2::new(b * cos, a * sin).normalize();
        normal.dot(Vector2::new(a * cos - x, b * sin - z))
    })
}

#[test]
fn rounds_meet_at_and_around_the_pole_of_an_ellipsoid() {
    const RADIUS: f64 = 0.1;
    let tube = |x: f64, z: f64| -> Depth {
        Box::new(move |p| (p.x.hypot(p.y) - x).hypot(p.z - z) - RADIUS)
    };
    // The ball in the concave rim touches the ellipse and the cone from outside.
    let ellipse = ellipsoid(1.5, 1.);
    let on_cone = |z: f64| Point3::new(1.5 + RADIUS * 2_f64.sqrt() - z, 0., z);
    let (mut low, mut high) = (0., 0.5);
    for _ in 0..60 {
        let z = (low + high) / 2.;
        if ellipse(on_cone(z)) < -RADIUS {
            low = z;
        } else {
            high = z;
        }
    }
    let rim = on_cone(low);
    let supports: [Depth; 6] = [
        Box::new(|p| p.y),
        Box::new(|p| -p.x),
        ellipse,
        Box::new(|p| (1.5 - p.z - p.x.hypot(p.y)) / 2_f64.sqrt()),
        Box::new(|p| (p.x - RADIUS).hypot(p.y + RADIUS) - RADIUS),
        tube(rim.x, rim.z),
    ];
    let (sin, cos) = 0.7_f64.sin_cos();
    let meridians = [
        Point3::new(1.5 * cos, 0., sin),
        Point3::new(0., -1.5 * cos, sin),
    ];
    let transform = Matrix4::from_translation(Vector3::new(7., -11., 13.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    // Both meridians and the concave axis between them, then one meridian on from the concave rim.
    let axis = Point3::origin();
    let cases: [([Point3; 3], [Roll<'_>; 4]); 2] = [
        (
            [axis, meridians[0], meridians[1]],
            [
                (&[0, 1], -RADIUS),
                (&[0, 2], RADIUS),
                (&[1, 2], RADIUS),
                (&[4, 2], RADIUS),
            ],
        ),
        (
            [
                Point3::new(-1.5, 0., 0.),
                meridians[1],
                Point3::new(0., -2., -0.5),
            ],
            [
                (&[2, 3], -RADIUS),
                (&[1, 2], RADIUS),
                (&[1, 3], RADIUS),
                (&[1, 5], RADIUS),
            ],
        ),
    ];
    for (points, rolls) in cases {
        for (matrix, turn) in [(Matrix4::identity(), 0), (transform, 1)] {
            let solid = builder::transformed(&ellipsoid_sector(), matrix);
            let shell = &solid.boundaries()[0];
            let mut edges = points.map(|p| edge_through(shell, matrix.transform_point(p)).id());
            edges.rotate_left(turn);
            let result = try_fillet_solid_edges(&solid, &edges, RADIUS, 1e-3)
                .unwrap_or_else(|e| panic!("{points:?}: {e}"));
            assert_eq!(result.generated_faces.len(), 4);
            assert_rolled(&result, &supports, &rolls, matrix.invert().unwrap());
        }
    }
}

/// A prism over a closed quartic with one reflex corner, at the origin. Both walls are halves of
/// one surface, whose seam is the edge there.
struct Heart(BSplineCurve<Point3>);

impl Heart {
    fn new() -> Self {
        let points = [(0., 0.), (0., -10.), (50., 50.), (-10., 0.), (0., 0.)];
        let points = points.map(|(x, y)| Point3::new(x, y, 0.));
        Self(BSplineCurve::new(KnotVec::bezier_knot(4), points.into()))
    }

    fn solid(&self) -> Solid {
        let up = HEIGHT * Vector3::unit_z();
        let ends = [0., 0.5].map(|t| builder::vertex(self.0.subs(t)));
        let tops = ends.each_ref().map(|v| builder::translated(v, up));
        let mut first = self.0.clone();
        let second = first.cut(0.5);
        let base = [
            Edge::new(&ends[0], &ends[1], Curve::BSplineCurve(first)),
            Edge::new(&ends[1], &ends[0], Curve::BSplineCurve(second)),
        ];
        let top = [0, 1].map(|i| {
            let curve = base[i].curve();
            let curve = curve.transformed(Matrix4::from_translation(up));
            Edge::new(&tops[i], &tops[1 - i], curve)
        });
        let sides = [0, 1].map(|i| builder::line(&ends[i], &tops[i]));
        let wall = Surface::Extruded(ExtrudedCurve::by_extrusion(
            Curve::BSplineCurve(self.0.clone()),
            up,
        ));
        let mut shell: Shell = (0..2)
            .map(|i| {
                let (next, side) = (&sides[1 - i], sides[i].inverse());
                let wire = wire![base[i].clone(), next.clone(), top[i].inverse(), side];
                Face::new(vec![wire], wall.clone())
            })
            .collect();
        shell.push(builder::try_attach_plane(&[wire![top[0].clone(), top[1].clone()]]).unwrap());
        shell.push(
            builder::try_attach_plane(&[wire![base[1].inverse(), base[0].inverse()]]).unwrap(),
        );
        Solid::new(vec![shell])
    }

    /// The volume with the reflex edge and some rims rounded.
    fn volume(&self, radius: f64, rims: usize) -> f64 {
        // By symmetry, the ball in the reflex corner has its center on the diagonal.
        let center = |t: f64| {
            let tangent = self.0.der(t).normalize();
            self.0.subs(t) + radius * Vector3::new(tangent.y, -tangent.x, 0.)
        };
        let (mut low, mut high) = (0., 0.1);
        for _ in 0..60 {
            let t = (low + high) / 2.;
            let c = center(t);
            if c.x < c.y {
                low = t;
            } else {
                high = t;
            }
        }
        let (start, c) = (low, center(low));
        let n = 20_000;
        let step = (1. - 2. * start) / n as f64;
        let (mut area, mut perimeter) = (0., 0.);
        for i in 0..n {
            let t = start + (i as f64 + 0.5) * step;
            let (p, d) = (self.0.subs(t), self.0.der(t));
            area += (p.x * d.y - p.y * d.x) / 2. * step;
            perimeter += d.magnitude() * step;
        }
        // Close the profile along the arc from the last contact back to the first.
        let from = self.0.subs(1. - start) - c;
        let to = self.0.subs(start) - c;
        let turn = from.angle(to).0;
        area += c.to_vec().cross(to - from).z / 2. - radius * radius * turn / 2.;
        perimeter += radius * turn;
        // Inner parallels at depth d lose P d - pi d^2, integrated over the quarter turn.
        let rim =
            perimeter * radius.powi(2) * (1. - PI / 4.) - PI * radius.powi(3) * (5. / 3. - PI / 2.);
        area * HEIGHT - rims as f64 * rim
    }
}

#[test]
fn rounds_meet_on_the_seam_of_a_closed_wall() {
    let heart = Heart::new();
    let transform = Matrix4::from_translation(Vector3::new(7., -11., 13.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73));
    for (matrix, reverse) in [(Matrix4::identity(), false), (transform, true)] {
        let solid = builder::transformed(&heart.solid(), matrix);
        let edge = |p| edge_through(&solid.boundaries()[0], matrix.transform_point(p));
        let seam = edge(Point3::new(0., 0., HEIGHT / 2.));
        let check = |result: BlendResult, expected: f64| {
            assert!(result.solid.is_geometric_consistent());
            common::assert_solid(&result.solid, expected, &[0], 1e-3);
            assert_step(&result.solid, expected, 1e-3);
        };
        let wire = Wire::from(vec![seam.clone()]);
        let result = try_fillet_solid_along_wire(&solid, &wire, 0.4, 1e-3).unwrap();
        check(result, heart.volume(0.4, 0));
        let fillet = |radius: f64, rims: usize| {
            let halves = [HEIGHT, 0.][..rims].iter().flat_map(|&z| {
                [0.25, 0.75].map(|t| edge(heart.0.subs(t) + z * Vector3::unit_z()).id())
            });
            let mut edges: Vec<_> = [seam.id()].into_iter().chain(halves).collect();
            if reverse {
                edges.reverse();
            }
            try_fillet_solid_edges(&solid, &edges, radius, 1e-3)
        };
        for (radius, rims) in [(0.1, 2), (0.4, 1), (0.4, 2)] {
            let result = fillet(radius, rims).unwrap_or_else(|e| panic!("{radius} {rims}: {e}"));
            check(result, heart.volume(radius, rims));
        }
        // The far end of the profile turns with a radius of 0.4714.
        assert!(fillet(0.5, 1).is_err());
    }
}
