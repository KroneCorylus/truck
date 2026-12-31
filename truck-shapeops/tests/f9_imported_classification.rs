//! Material membership beside the positive termination of the F9 fillet, in capture units.
//!
//! `audits/fillet-chamfer/oracles/f9_classifier.py` reports 28 wrong sides here for OCCT, on the
//! `[0, 1]` chart only. These tests hold Truck to the same witnesses on every chart.

mod common;
use std::f64::consts::{FRAC_PI_2, PI};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::{fillet::try_fillet_solid_edges_with_radii, try_and};
use truck_stepio::r#in::{repair::RepairBudget, Table};
use truck_topology::shell::ShellCondition;

const FILLETED: &str =
    include_str!("../../audits/fillet-chamfer/oracles/fixtures/f9-classification/truck.step");
const SOURCE: &str =
    include_str!("../../audits/fillet-chamfer/oracles/fixtures/f9-classification/source.step");
/// `f9_material.py` at radius 1, scaled by the capture factor 10.
const VOLUME: f64 = 130_745_066.758_572_9;
/// Upper knot of the parabola's chart; the archived file has 1.
const CHARTS: [&str; 4] = ["1.0", "10.0", "1000.0", "1.0E-3"];
/// Below the least distance from a witness to a support, 1.38e-5.
const WITNESS_TOL: f64 = 1.3e-5;

/// The retained material `a(d) <= y <= b(d)`, `low - 5d <= u <= h(d)` of `f9_material.py`,
/// in original units.
struct Material {
    k: f64,
    ruling_axis: f64,
    ruling_end: f64,
    cap_axis: f64,
    cap_end: f64,
}

impl Material {
    fn new() -> Self {
        let k = 26_f64.sqrt();
        let (mut lo, mut hi) = (-100., 0.);
        for _ in 0..64 {
            let t = (lo + hi) / 2.;
            let slope = -t / (100. * k);
            match (50. - t * t / 200.) / k - 1. / slope.hypot(1.) - 1. > 0. {
                true => hi = t,
                false => lo = t,
            }
        }
        let t = (lo + hi) / 2.;
        let slope = -t / (100. * k);
        Self {
            k,
            ruling_axis: t + slope / slope.hypot(1.),
            ruling_end: (50. - t * t / 200.) / k,
            cap_axis: 770. / k - 5. - k,
            cap_end: 1. + 5. / k,
        }
    }

    fn y_range(&self, d: f64) -> (f64, f64) {
        let b = (10000. - 200. * self.k * d).max(0.).sqrt();
        match d < self.ruling_end {
            true => (self.ruling_axis - (2. * d - d * d).max(0.).sqrt(), b),
            false => (-b, b),
        }
    }

    fn u_range(&self, d: f64) -> (f64, f64) {
        let high = match d < self.cap_end {
            true => self.cap_axis + (2. * d - d * d).max(0.).sqrt(),
            false => 770. / self.k - 5. * d,
        };
        (250. / self.k - 5. * d, high)
    }

    fn contains(&self, u: f64, y: f64, d: f64) -> bool {
        let ((a, b), (low, high)) = (self.y_range(d), self.u_range(d));
        0. < d && d < 50. / self.k && a < y && y < b && low < u && u < high
    }

    /// Volume with `y >= y_min`, in capture units.
    fn volume_above(&self, y_min: f64) -> f64 {
        let section = |d: f64| {
            let ((a, b), (low, high)) = (self.y_range(d), self.u_range(d));
            (b - a.max(y_min)) * (high - low)
        };
        let top = (50. - y_min.max(0.).powi(2) / 200.) / self.k;
        let breaks = [0., self.cap_end, self.ruling_end, top].map(|d| d.min(top));
        let n = 2000;
        let integral: f64 = breaks
            .windows(2)
            .map(|span| {
                // The substitution removes the square roots at both ends of each span.
                let integrand = |i: usize| {
                    let (s, c) = (FRAC_PI_2 * i as f64 / n as f64).sin_cos();
                    let (from, length) = (span[0], span[1] - span[0]);
                    section(from + length * s * s) * length * PI * s * c
                };
                let inner: f64 = (1..n)
                    .map(|i| (2 + 2 * (i % 2)) as f64 * integrand(i))
                    .sum();
                (integrand(0) + inner + integrand(n)) / (3 * n) as f64
            })
            .sum();
        1000. * integral
    }
}

/// The 198 witnesses of `f9_classifier.cpp`, 1e-4 to either side of the termination.
fn witnesses() -> Vec<(Point3, bool)> {
    let material = Material::new();
    let k = material.k;
    let mut result = Vec::new();
    for j in 1..100 {
        let d = material.cap_end * j as f64 / 100.;
        let q = (2. * d - d * d).sqrt();
        let (u, y) = (material.cap_axis + q, material.y_range(d).1);
        let slope = y / (100. * k);
        let normal = Vector3::new(q, slope / slope.hypot(1.), d - 1. + 1. / slope.hypot(1.));
        for inside in [true, false] {
            let step = normal.normalize() * if inside { -1e-5 } else { 1e-5 };
            let (u, y, d) = (u + step.x, y + step.y, d + step.z);
            assert_eq!(material.contains(u, y, d), inside, "station {j}");
            let x = (u + 5. * d) / k - 250. / 26.;
            let z = (5. * u - d) / k + 50. / 26.;
            result.push((Point3::new(10. * x, 10. * y, 10. * z), inside));
        }
    }
    result
}

fn assert_classified(mut mesh: PolygonMesh) {
    mesh.put_together_same_attrs(TOLERANCE)
        .remove_degenerate_faces()
        .remove_unused_attrs();
    assert_eq!(mesh.shell_condition(), ShellCondition::Closed);
    let wrong: Vec<_> = witnesses()
        .into_iter()
        .filter(|(p, inside)| mesh.inside(*p) != *inside)
        .collect();
    assert!(wrong.is_empty(), "{} wrong sides: {wrong:?}", wrong.len());
}

type StepSolid = truck_topology::compress::CompressedSolid<
    Point3,
    truck_stepio::r#in::step_geometry::Curve3D,
    truck_stepio::r#in::step_geometry::Surface,
>;

fn modeling(solid: StepSolid) -> Solid {
    let mapped = solid.try_mapped(
        |p| Some(*p),
        |c| Curve::try_from(c).ok(),
        |s| Surface::try_from(s).ok(),
    );
    Solid::extract(mapped.unwrap()).unwrap()
}

fn read(step: &str) -> Solid {
    let table = Table::from_step(step).unwrap();
    let entity = table.manifold_solid_brep.values().next().unwrap();
    let (solid, skipped) = table.to_compressed_solid(entity).unwrap();
    assert!(skipped.is_empty(), "{skipped:?}");
    modeling(solid)
}

/// Rescales the parabola's knots, which changes no point of the solid.
fn chart(end: &str) -> String {
    let basis = "#84 = B_SPLINE_CURVE_WITH_KNOTS('', 2, (#85, #86, #87), .UNSPECIFIED., .U., .U., (3, 3), (0.0, 1.0), .UNSPECIFIED.);";
    assert_eq!(FILLETED.matches(basis).count(), 1);
    FILLETED.replace(
        basis,
        &basis.replace("(0.0, 1.0)", &format!("(0.0, {end})")),
    )
}

/// Imports the chart with its fitted termination edge rebuilt on the cylinder and the parabola.
fn repaired(end: &str) -> Solid {
    let table = Table::from_step(&chart(end)).unwrap();
    let entity = table.manifold_solid_brep.values().next().unwrap();
    let budget = RepairBudget {
        vertex: 1e-5,
        edge: 1.1e-5,
    };
    let (solid, changes) = table.to_repaired_solid(entity, budget).unwrap();
    assert_eq!(changes.len(), 1, "{changes:?}");
    assert_eq!((changes[0].id, changes[0].entity), (64, "EDGE_CURVE"));
    modeling(solid)
}

fn filleted() -> Solid {
    let source = read(SOURCE);
    let radii = [
        Point3::new(100., -1000., 1000.),
        Point3::new(200., 0., 1500.),
    ]
    .map(|p| {
        (
            common::blend::edge_through(&source.boundaries()[0], p).id(),
            10.,
        )
    });
    try_fillet_solid_edges_with_radii(&source, &radii, 1e-4)
        .unwrap()
        .solid
}

fn assert_repaired_chart(end: &str) {
    let solid = repaired(end);
    common::assert_solid(&solid, VOLUME, &[0], 0.001);
    assert_classified(solid.triangulation(WITNESS_TOL).to_polygon());
}

#[test]
fn a_repaired_import_classifies_the_termination_on_the_archived_chart() {
    assert_repaired_chart(CHARTS[0]);
}

#[test]
fn a_repaired_import_classifies_the_termination_on_a_10x_chart() {
    assert_repaired_chart(CHARTS[1]);
}

#[test]
fn a_repaired_import_classifies_the_termination_on_a_1000x_chart() {
    assert_repaired_chart(CHARTS[2]);
}

#[test]
fn a_repaired_import_classifies_the_termination_on_a_thousandth_chart() {
    assert_repaired_chart(CHARTS[3]);
}

#[test]
fn an_unrepaired_import_classifies_the_termination() {
    // The fitted edge is 8.7e-6 off the cylinder, beyond the reach of `triangulation`.
    assert_classified(
        read(FILLETED)
            .robust_triangulation(WITNESS_TOL)
            .to_polygon(),
    );
}

#[test]
fn a_fillet_of_the_captured_input_classifies_the_termination() {
    let solid = filleted();
    common::assert_solid(&solid, VOLUME, &[0], 0.001);
    common::blend::assert_step(&solid, VOLUME, 0.001);
    assert_classified(solid.triangulation(WITNESS_TOL).to_polygon());
}

#[test]
fn cuts_around_and_through_the_termination_have_exact_volumes() {
    let material = Material::new();
    assert!((material.volume_above(-100.) - VOLUME).abs() < 1e-3);
    let bodies = CHARTS.into_iter().map(repaired).chain([filleted()]);
    for (i, body) in bodies.enumerate() {
        // The termination spans y in [893, 1000], so 850 keeps it whole and 910 cuts it.
        for y in [850., 910.] {
            let corner = builder::vertex(Point3::new(-100., y, -100.));
            let edge = builder::tsweep(&corner, Vector3::new(500., 0., 0.));
            let base = builder::tsweep(&edge, Vector3::new(0., 300., 0.));
            let slab: Solid = builder::tsweep(&base, Vector3::new(0., 0., 1800.));
            let cut = try_and(&body, &slab, 0.01).unwrap_or_else(|e| panic!("{i} {y}: {e:?}"));
            common::assert_solid(&cut, material.volume_above(y / 10.), &[0], 0.001);
        }
    }
}
