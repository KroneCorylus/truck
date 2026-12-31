//! A ball rolling around the floor of a round pocket whose radius it nearly or exactly fills.
//! Its center then stays close to the axis, where the offset of the wall is singular.

use truck_geometry::prelude::*;

type Rim = Processor<TrimmedCurve<Processor<UnitCircle<Point3>, Matrix4>>, Matrix4>;
type Wall = Processor<RevolutedCurve<Line<Point3>>, Matrix4>;

const START: f64 = -1.;
const END: f64 = 2.;

struct Pocket {
    radius: f64,
    placement: Matrix4,
}

impl Pocket {
    /// The point of the wall at this angle and height.
    fn wall_at(&self, angle: f64, height: f64) -> Point3 {
        let (sin, cos) = angle.sin_cos();
        self.placement
            .transform_point(Point3::new(self.radius * cos, self.radius * sin, height))
    }

    fn edge(&self, angle: f64) -> Line<Point3> {
        Line(
            self.wall_at(angle, 0.),
            self.wall_at(angle, 2. * self.radius),
        )
    }

    fn rolling(&self, ball: f64) -> RbfSurface<Rim, Processor<Plane, Matrix4>, Wall, f64> {
        let rim = Processor::with_transform(UnitCircle::new(), Matrix4::from_scale(self.radius));
        let rim = Processor::with_transform(TrimmedCurve::new(rim, (START, END)), self.placement);
        let foot = Point3::new(self.radius, 0., 0.);
        let line = Line(foot, foot + Vector3::unit_z());
        let turned = RevolutedCurve::by_revolution(line, Point3::origin(), Vector3::unit_z());
        let mut wall = Wall::new(turned);
        wall.transform_by(self.placement);
        let inward = self.placement.transform_vector(-Vector3::unit_x());
        if wall.normal(0., 0.).dot(inward) < 0. {
            wall.invert();
        }
        let floor = Processor::with_transform(Plane::xy(), self.placement);
        RbfSurface::new(rim, floor, wall, ball)
    }
}

fn turned() -> Matrix4 {
    Matrix4::from_translation(Vector3::new(4., -3., 7.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.7))
}

const RADII: [f64; 3] = [2., 37.5, 3000.];
/// Angles of a wall edge, and the station of the rim where the search starts.
const EDGES: [(f64, f64); 5] = [(0.7, 0.7), (0.7, 0.5), (0., 0.), (1.9, 1.9), (-0.5, -0.5)];

#[test]
fn a_ball_that_nearly_fills_a_pocket_still_meets_an_edge_of_the_wall() {
    let placement = Matrix4::identity();
    for pocket in RADII.map(|radius| Pocket { radius, placement }) {
        for gap in [-1e-2, -1e-6, -1e-8, -1e-9, 1e-9, 1e-8] {
            let ball = pocket.radius * (1. + gap);
            let rolling = pocket.rolling(ball);
            for (angle, hint) in EDGES {
                let case = format!("R = {}, gap {gap:e}, {angle} from {hint}", pocket.radius);
                let edge = pocket.edge(angle);
                let (_, contact, t, s) = rolling
                    .search_contact_curve1_cross_point_with_adjacent_edge(hint, edge, 0., 100)
                    .unwrap_or_else(|| panic!("no contact: {case}"));
                assert!((t - angle).abs() < 1e-6, "{case}: {t}");
                assert_near!(contact.point, pocket.wall_at(angle, ball), "{case}");
                assert_near!(edge.subs(s), contact.point, "{case}");
            }
        }
    }
}

/// Rounding decides whether these searches find anything. They must not panic, and what they find
/// must lie on the wall at the height of the ball.
#[test]
fn a_ball_that_fills_a_pocket_has_no_wrong_contact() {
    for placement in [Matrix4::identity(), turned()] {
        for pocket in RADII.map(|radius| Pocket { radius, placement }) {
            for gap in [-1e-8, -1e-10, -1e-12, 0., 1e-12, 1e-10, 1e-8] {
                let ball = pocket.radius * (1. + gap);
                let rolling = pocket.rolling(ball);
                for (angle, hint) in EDGES {
                    let crossing = rolling.search_contact_curve1_cross_point_with_adjacent_edge(
                        hint,
                        pocket.edge(angle),
                        0.,
                        100,
                    );
                    if let Some((_, contact, ..)) = crossing {
                        assert_near!(contact.point, pocket.wall_at(angle, ball));
                    }
                    let between = pocket.wall_at(angle, ball / 2.);
                    let _ = rolling.search_parameter(between, None, 20);
                }
            }
        }
    }
}
