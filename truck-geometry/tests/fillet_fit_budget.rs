//! Rounds between a floor and a cylindrical wall only `gap` wider than the ball. The floor
//! contact is an arc of radius `gap`, so its direction drowns in rounding as `gap` shrinks.
use std::f64::consts::TAU;
use truck_geometry::prelude::*;

const RADIUS: f64 = 10.;
const RANGE: (f64, f64) = (0.3, 1.7);
type Wall = RevolutedCurve<Line<Point3>>;

struct Rim {
    gap: f64,
    center: Point3,
}

impl Rim {
    fn new(gap: f64, offset: f64) -> Self {
        let center = Point3::new(offset, offset / 2., 5.);
        Self { gap, center }
    }

    fn supports(&self) -> (Plane, Wall) {
        let c = self.center;
        let side = c + Vector3::unit_x() * (RADIUS + self.gap);
        (
            Plane::new(c, c + Vector3::unit_x(), c + Vector3::unit_y()),
            RevolutedCurve::by_revolution(
                Line(side, side + Vector3::unit_z() * 25.),
                c,
                Vector3::unit_z(),
            ),
        )
    }

    /// Fits the round. Panics before a runaway refinement can exhaust memory.
    fn fit(&self, range: (f64, f64), tol: f64) -> Option<ApproxFilletSurface<Plane, Wall>> {
        let (floor, wall) = self.supports();
        let edge = Processor::with_transform(
            UnitCircle::<Point3>::new(),
            Matrix4::from_translation(self.center.to_vec())
                * Matrix4::from_scale(RADIUS + self.gap),
        );
        let exact = RbfSurface::new(edge, floor, wall, RADIUS);
        let mut solved = 0;
        ApproxFilletSurface::approx_contact_circles(&floor, &wall, range, tol, |t| {
            solved += 1;
            assert!(solved <= 8192, "runaway fit: {self:?} {range:?} {tol:e}");
            exact.contact_circle(t)
        })
    }

    fn ball(&self, t: f64) -> Point3 {
        self.center + Vector3::new(t.cos() * self.gap, t.sin() * self.gap, RADIUS)
    }
}

impl std::fmt::Debug for Rim {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "gap {:e} at {:?}", self.gap, self.center)
    }
}

#[test]
fn contacts_lost_in_rounding_fail_beside_neighbors_that_fit() {
    for (offset, tol, gap, fits) in [
        (0., 1e-3, 1e-10, true),
        (0., 1e-5, 1e-8, true),
        (0., 1e-7, 1e-6, true),
        (0., 1e-7, 1e-10, false),
        (1000., 1e-3, 1e-8, true),
        (1000., 1e-5, 1e-6, true),
        (1000., 1e-5, 1e-9, false),
        (1000., 1e-7, 1e-2, true),
        (1000., 1e-7, 1e-7, false),
    ] {
        let rim = Rim::new(gap, offset);
        let Some(surface) = rim.fit(RANGE, tol) else {
            assert!(!fits, "{rim:?} must fit within {tol:e}");
            continue;
        };
        assert!(fits, "{rim:?} cannot resolve {tol:e}");
        for i in 0..=64 {
            let t = RANGE.0 + (RANGE.1 - RANGE.0) * i as f64 / 64.;
            let ball = rim.ball(t);
            for j in 0..=8 {
                let error = surface.subs(j as f64 / 8., t).distance(ball) - RADIUS;
                assert!(error.abs() < 2. * tol, "{rim:?} is {error:e} off the ball");
            }
        }
    }
}

#[test]
fn a_tolerance_below_rounding_fails() {
    for tol in [1e-16, 1e-300] {
        assert!(Rim::new(1., 0.).fit(RANGE, tol).is_none(), "{tol:e}");
    }
    assert!(Rim::new(1., 0.).fit(RANGE, 1e-11).is_some());
}

#[test]
fn a_range_without_room_for_samples_fails_without_panicking() {
    for ulps in 1..=2 {
        let end = 1. + ulps as f64 * f64::EPSILON;
        assert!(Rim::new(1., 0.).fit((1., end), 1e-3).is_none(), "{ulps}");
    }
    assert!(Rim::new(1., 0.).fit((1., 1. + 1e-11), 1e-3).is_some());
}

/// Coarse samples alias these waves, so the error stalls and rises before more than a thousand
/// sections resolve them.
#[test]
fn a_finely_waved_wall_still_fits() {
    const WAVES: usize = 32;
    let knots = KnotVec::uniform_knot(4, WAVES * 16);
    let points = knots[1..knots.len() - 1]
        .windows(4)
        .map(|k| {
            let x = k.iter().sum::<f64>() / 4. * WAVES as f64;
            Point3::new(x, 0.05 * (TAU * x).sin(), 0.)
        })
        .collect();
    let edge = BSplineCurve::new(knots, points);
    let wall = ExtrudedCurve::by_extrusion(edge.clone(), Vector3::unit_z() * -5.);
    let exact = RbfSurface::new(edge, Plane::xy(), wall, 0.1);
    let tol = 1e-6;
    let surface = ApproxFilletSurface::approx_rolling_ball_fillet(&exact, (0., 1.), tol).unwrap();
    assert!(surface.vknot_vec().len() > 1000);
    for i in 0..=2000 {
        let t = i as f64 / 2000.;
        let ball = exact.contact_circle(t).unwrap();
        for u in [0., 0.5, 1.] {
            let error = surface.subs(u, t).distance(ball.subs(u));
            assert!(error < 2. * tol, "error {error:e} at {u}, {t}");
        }
        for u in [0.25, 0.75] {
            let error = surface.subs(u, t).distance(ball.center()) - 0.1;
            assert!(error.abs() < 2. * tol, "{error:e} off the ball at {u}, {t}");
        }
    }
}
