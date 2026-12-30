use super::fixtures::*;
use divan::{black_box, Bencher};
use truck_modeling::*;

#[divan::bench(sample_count = 20, sample_size = 1)]
fn circle_remove(bencher: Bencher) {
    let plate = cuboid(Point3::origin(), Point3::new(60.0, 60.0, 10.0));
    let disc: Face =
        builder::try_attach_plane(vec![circle(Point3::new(30.0, 30.0, 5.0), 33.0)]).unwrap();
    let cutter: Solid = builder::tsweep(&disc, Vector3::unit_z() * 5.0);
    let run = || {
        truck_shapeops::try_subtract(black_box(&plate), black_box(&cutter), TOL).expect("pocket")
    };
    let segment =
        33.0_f64.powi(2) * (30.0_f64 / 33.0).acos() - 30.0 * (33.0_f64.powi(2) - 900.0).sqrt();
    check_volume(
        &run(),
        36000.0 - 5.0 * (std::f64::consts::PI * 33.0_f64.powi(2) - 4.0 * segment),
    );
    bencher.bench(run);
}

#[divan::bench(args = [0., 5.], sample_count = 30, sample_size = 1)]
fn hemispherical_cut(bencher: Bencher, bore_depth: f64) {
    use std::f64::consts::{PI, TAU};
    let mut stock = cuboid(Point3::origin(), Point3::new(10., 10., 10.));
    let center = Point3::new(5., 5., 10. - bore_depth);
    if bore_depth > 0. {
        let disk = builder::try_attach_plane(vec![circle(center, 2.)]).unwrap();
        let bore: Solid = builder::tsweep(&disk, Vector3::unit_z() * (bore_depth + 2.));
        stock = truck_shapeops::try_subtract(&stock, &bore, TOL).expect("blind bore");
    }
    let start = builder::vertex(center + Vector3::unit_y() * 2.);
    let arc: Wire = builder::rsweep(&start, center, Vector3::unit_x(), Rad(PI), 3);
    let ball = Solid::new(vec![builder::cone(&arc, Vector3::unit_y(), Rad(TAU), 4)]);
    let run = || {
        truck_shapeops::try_subtract(black_box(&stock), black_box(&ball), TOL).expect("hemisphere")
    };
    check_volume(&run(), 1000. - 4. * PI * bore_depth - 16. * PI / 3.);
    bencher.bench(run);
}

#[divan::bench(args = [1, 10, 30, 100], sample_count = 20, sample_size = 1, max_time = 10)]
fn subtract_revolved_holes(bencher: Bencher, holes: usize) {
    // CAD hole tools start on the stock face and revolve a straight profile.
    let (plate, _) = plate_and_cutters(holes);
    let shells = centers(holes, 0.).map(|origin| {
        let start = builder::vertex(origin + Vector3::unit_x());
        let edge: Edge = builder::tsweep(&start, Vector3::unit_z() * 4.);
        let mut shell: Shell = builder::rsweep(
            &edge,
            origin,
            Vector3::unit_z(),
            Rad(-std::f64::consts::TAU),
            4,
        );
        for rim in shell.extract_boundaries() {
            shell.push(builder::try_attach_plane(vec![rim.inverse()]).unwrap());
        }
        shell
    });
    let cutters = Solid::new(shells.collect());
    let run = || {
        truck_shapeops::try_subtract(black_box(&plate), black_box(&cutters), TOL).expect("subtract")
    };
    let result = run();
    check_volume(&result, plate_volume(holes));
    assert_eq!(result.face_iter().count(), 6 + 4 * holes);
    bencher.bench(run);
}

#[divan::bench(args = [1, 10, 30, 100], sample_count = 20, sample_size = 1, max_time = 10)]
fn subtract_batch(bencher: Bencher, holes: usize) {
    let (plate, cutters) = plate_and_cutters(holes);
    let cutters = Solid::new(
        cutters
            .iter()
            .flat_map(|s| s.boundaries().iter().cloned())
            .collect(),
    );
    let run = || {
        truck_shapeops::try_subtract(black_box(&plate), black_box(&cutters), TOL).expect("subtract")
    };
    let result = run();
    check_volume(&result, plate_volume(holes));
    assert_eq!(result.face_iter().count(), 6 + 2 * holes);
    bencher.bench(run);
}

#[divan::bench(args = [1, 10, 30, 100], sample_count = 20, sample_size = 1, max_time = 10)]
fn subtract_sequential(bencher: Bencher, holes: usize) {
    let (plate, cutters) = plate_and_cutters(holes);
    let run = || {
        cutters
            .iter()
            .fold(black_box(&plate).clone(), |solid, cutter| {
                truck_shapeops::try_subtract(&solid, black_box(cutter), TOL).expect("subtract")
            })
    };
    check_volume(&run(), plate_volume(holes));
    bencher.bench(run);
}

#[divan::bench(args = [0.1, 0.01, 0.001], sample_count = 20, sample_size = 1, max_time = 10)]
fn union_cylinders(bencher: Bencher, tol: f64) {
    let a = cylinder();
    let b = builder::translated(&a, Vector3::new(0.8, 0.0, 0.5));
    let run = || truck_shapeops::try_or(black_box(&a), black_box(&b), tol).expect("union");
    check_solid(&run());
    bencher.bench(run);
}

#[divan::bench(args = [0.1, 0.01, 0.001], sample_count = 20, sample_size = 1, max_time = 10)]
fn intersect_cylinders(bencher: Bencher, tol: f64) {
    let a = cylinder();
    let b = builder::translated(&a, Vector3::new(0.8, 0.0, 0.5));
    let run = || truck_shapeops::try_and(black_box(&a), black_box(&b), tol).expect("intersection");
    check_solid(&run());
    bencher.bench(run);
}

#[divan::bench(args = [0.1, 0.01, 0.001], sample_count = 20, sample_size = 1, max_time = 10)]
fn intersect_nurbs_cylinders(bencher: Bencher, tol: f64) {
    let a = cylinder().mapped(
        |p| *p,
        |c| Curve::NurbsCurve(NurbsCurve::new(c.lift_up())),
        |s| match s {
            Surface::Plane(_) => s.clone(),
            Surface::Extruded(surface) => {
                let base = surface.entity_curve();
                let top = base.transformed(Matrix4::from_translation(surface.extruding_vector()));
                Surface::NurbsSurface(NurbsSurface::new(BSplineSurface::homotopy(
                    base.lift_up(),
                    top.lift_up(),
                )))
            }
            _ => unreachable!("cylinder fixture uses planes and extrusions"),
        },
    );
    let b = builder::translated(&a, Vector3::new(0.8, 0.0, 0.5));
    let run = || truck_shapeops::try_and(black_box(&a), black_box(&b), tol).expect("intersection");
    check_solid(&run());
    bencher.bench(run);
}

#[divan::bench(sample_count = 20, sample_size = 1)]
fn annular_boss_bore(bencher: Bencher) {
    let operands: [CompressedSolid; 2] = serde_json::from_str(include_str!(
        "../../truck-shapeops/tests/fixtures/annular-boss-bore.json"
    ))
    .unwrap();
    let [target, tool] = operands.map(|solid| Solid::extract(solid).unwrap());
    let run = || {
        truck_shapeops::try_subtract_with_effect(black_box(&target), black_box(&tool), TOL)
            .expect("annular boss bore")
    };
    let result = run();
    assert!(result.removed_material);
    check_volume(&result.solid, 22728. + 528. * std::f64::consts::PI);
    bencher.bench(run);
}

#[divan::bench(args = [0.01, 0.0001, 0.000001, 0.0, -0.000001, -0.0001, -0.01], sample_count = 30, sample_size = 1)]
fn drag_contact(bencher: Bencher, separation: f64) {
    let compressed: CompressedSolid = serde_json::from_str(include_str!(
        "../../truck-shapeops/tests/fixtures/app-contact-block.json"
    ))
    .unwrap();
    let a = Solid::extract(compressed).unwrap();
    let b = builder::translated(&a, Vector3::new(60. + separation, 0., 0.));
    let run =
        || truck_shapeops::try_and(black_box(&a), black_box(&b), TOL).expect("drag intersection");
    let result = run();
    if separation >= 0. {
        assert!(result.boundaries().is_empty());
    } else {
        check_volume(&result, -separation * 400.);
    }
    bencher.bench(run);
}
