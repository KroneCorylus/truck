use super::fixtures::*;
use divan::{black_box, Bencher};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::{
    thread::{thread_groove, ThreadGroove},
    RobustSplitClosedEdgesAndFaces,
};

#[divan::bench(sample_count = 5, sample_size = 1)]
fn heal_nonperiodic_spline(bencher: Bencher) {
    let curve = BSplineCurve::new(
        KnotVec::bezier_knot(3),
        vec![
            Point3::new(0., 0., 0.),
            Point3::new(1., 2., 0.),
            Point3::new(2., -1., 0.),
            Point3::new(3., 0., 0.),
        ],
    );
    let top = curve.transformed(Matrix4::from_translation(Vector3::unit_z()));
    let surface = BSplineSurface::homotopy(curve, top);
    let points = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)].map(Point2::from);
    let vertices = points.map(|uv| surface.subs(uv.x, uv.y));
    let edges = (0..4)
        .map(|i| truck_topology::compress::CompressedEdge {
            vertices: (i, (i + 1) % 4),
            curve: PCurve::new(Line(points[i], points[(i + 1) % 4]), surface.clone()),
        })
        .collect();
    let shell = truck_topology::compress::CompressedShell {
        vertices: vertices.to_vec(),
        edges,
        faces: vec![truck_topology::compress::CompressedFace {
            surface,
            orientation: true,
            boundaries: vec![(0..4)
                .map(|index| truck_topology::compress::CompressedEdgeIndex {
                    index,
                    orientation: true,
                })
                .collect()],
        }],
    };
    let run = || {
        let mut output = black_box(&shell).clone();
        output.robust_split_closed_edges_and_faces(1e-6);
        output
    };
    assert_eq!(run(), shell);
    bencher.bench(run);
}

fn threaded_plate() -> (Solid, Solid) {
    let stock = cuboid(Point3::origin(), Point3::new(100., 100., 3.));
    let centres = [(12., 12.), (88., 12.), (88., 88.), (12., 88.)];
    let bores: Vec<_> = centres
        .iter()
        .map(|&(x, y)| {
            let face = builder::try_attach_plane(&[circle(Point3::new(x, y, -1.), 3.4)]).unwrap();
            builder::tsweep(&face, Vector3::unit_z() * 5.)
        })
        .collect();
    let compound = |solids: Vec<Solid>| {
        Solid::new(
            solids
                .into_iter()
                .flat_map(Solid::into_boundaries)
                .collect(),
        )
    };
    let plate = truck_shapeops::try_subtract(&stock, &compound(bores), 0.02).unwrap();
    let cutters = compound(
        centres
            .iter()
            .map(|&(x, y)| {
                thread_groove(ThreadGroove {
                    origin: Point3::new(x, y, -1.25),
                    axis: Vector3::unit_z(),
                    radius: 3.4,
                    depth: 0.6,
                    pitch: 1.25,
                    length: 6.,
                    internal: true,
                    left_handed: false,
                })
                .unwrap()
            })
            .collect(),
    );
    (plate, cutters)
}

#[divan::bench(sample_count = 5, sample_size = 1)]
fn threaded_plate_face_matching(bencher: Bencher) {
    let (plate, cutters) = threaded_plate();
    let sources: Vec<_> = plate
        .face_iter()
        .chain(cutters.face_iter())
        .map(|face| face.id())
        .collect();
    let run = || {
        let result =
            truck_shapeops::try_subtract_with_effect(black_box(&plate), black_box(&cutters), 0.02)
                .unwrap();
        assert_eq!(result.face_sources.len(), result.solid.face_iter().count());
        for face in result.solid.face_iter() {
            assert!(sources.contains(&result.face_sources[&face.id()]));
        }
        result.solid
    };
    let (r, outer, height, pitch): (f64, f64, f64, f64) = (3.4, 4., 3., 1.25);
    let area = (outer.powi(2) - r.powi(2)) / 2.;
    let moment = outer * area - (outer.powi(3) - r.powi(3)) / 3.;
    let groove = height / pitch
        * 2.
        * std::f64::consts::PI
        * (pitch / 8. * area + 2. * moment / 3_f64.sqrt());
    let expected = 30000. - 4. * (std::f64::consts::PI * r * r * height + groove);
    let output = run();
    check_solid(&output);
    let mesh = output.triangulation(0.001);
    assert!(mesh.face_iter().all(|face| face.surface().is_some()));
    let actual = mesh.to_polygon().volume();
    assert!(
        (actual - expected).abs() < (30000. - expected) * 0.002,
        "volume {actual}, expected {expected}"
    );
    bencher.bench(run);
}

#[divan::bench(sample_count = 5, sample_size = 1)]
fn thread_surface_search(bencher: Bencher) {
    let tool = thread_groove(ThreadGroove {
        origin: Point3::origin(),
        axis: Vector3::unit_z(),
        radius: 4.,
        depth: 0.4,
        pitch: 1.25,
        length: 5.,
        internal: false,
        left_handed: false,
    })
    .unwrap();
    let surface = tool
        .face_iter()
        .map(|face| face.surface())
        .find(|surface| matches!(surface, Surface::NurbsSurface(_)))
        .unwrap();
    let points: Vec<_> = (0..32).map(|i| surface.subs(i as f64 / 31., 0.4)).collect();
    let run = || {
        for &point in &points {
            let (u, v) = black_box(&surface)
                .search_parameter(black_box(point), None, 100)
                .unwrap();
            assert_near!(surface.subs(u, v), point);
            black_box((u, v));
        }
    };
    run();
    bencher.bench(run);
}

#[divan::bench(sample_count = 5, sample_size = 1)]
fn thread_surface_derivatives(bencher: Bencher) {
    let tool = thread_groove(ThreadGroove {
        origin: Point3::origin(),
        axis: Vector3::unit_z(),
        radius: 4.,
        depth: 0.4,
        pitch: 1.25,
        length: 5.,
        internal: false,
        left_handed: false,
    })
    .unwrap();
    let surface = tool
        .face_iter()
        .map(|face| face.surface())
        .find(|surface| matches!(surface, Surface::NurbsSurface(_)))
        .unwrap();
    for i in 0..32 {
        let u = i as f64 / 31.;
        let derivatives = surface.ders(2, u, 0.4);
        for m in 0..=2 {
            for n in 0..=2 - m {
                assert_eq!(derivatives[m][n], surface.der_mn(m, n, u, 0.4));
            }
        }
    }
    bencher.bench(|| {
        for i in 0..32 {
            black_box(surface.ders(2, black_box(i as f64 / 31.), black_box(0.4)));
        }
    });
}

#[divan::bench(sample_count = 5, sample_size = 1)]
fn bspline_span_search(bencher: Bencher) {
    let knots = KnotVec::uniform_knot(3, 16);
    let count = knots.len() - 4;
    let lower = BSplineCurve::new(
        knots,
        (0..count)
            .map(|i| {
                let x = i as f64 / (count - 1) as f64;
                Point3::new(x, (3. * x).sin(), 0.)
            })
            .collect(),
    );
    let upper = lower.transformed(Matrix4::from_translation(Vector3::unit_z()));
    let surface = BSplineSurface::homotopy(lower, upper);
    let queries: Vec<_> = (0..32)
        .map(|i| {
            let u = 0.1 + 0.8 * i as f64 / 31.;
            surface.subs(u, 0.4) + surface.normal(u, 0.4) * 0.01
        })
        .collect();
    let run = || {
        for &query in &queries {
            assert!(black_box(&surface)
                .search_parameter(black_box(query), None, 100)
                .is_none());
        }
    };
    run();
    bencher.bench(run);
}
