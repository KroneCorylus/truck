//! Rounded-rim chamfer matched with `occt/rim_chamfer_matched.cpp`: 10 mm cube, four vertical
//! r=1 fillets, `d` x `d` chamfer along the whole top rim. Only the chamfer is timed.
use std::{collections::HashSet, f64::consts::PI, hint::black_box, time::Instant};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{try_chamfer_solid_along_wire, try_fillet_solid_edges};

fn main() {
    let args: Vec<_> = std::env::args().collect();
    let samples: usize = args[1].parse().unwrap();
    let d: f64 = args[2].parse().unwrap();
    let v = [(0., 0.), (10., 0.), (10., 10.), (0., 10.)]
        .map(|(x, y)| builder::vertex(Point3::new(x, y, 0.)));
    let wire: Wire = (0..4)
        .map(|i| builder::line(&v[i], &v[(i + 1) % 4]))
        .collect();
    let cube: Solid = builder::tsweep(
        &builder::try_attach_plane(vec![wire]).unwrap(),
        Vector3::new(0., 0., 10.),
    );
    let mut seen = HashSet::new();
    let vertical: Vec<_> = cube
        .edge_iter()
        .filter(|e| {
            let t = e.back().point() - e.front().point();
            seen.insert(e.id()) && t.x.abs() < 1e-9 && t.y.abs() < 1e-9
        })
        .map(|e| e.id())
        .collect();
    let input = try_fillet_solid_edges(&cube, &vertical, 1., 0.001)
        .unwrap()
        .solid;
    let rim = input
        .face_iter()
        .flat_map(|f| f.boundaries())
        .find(|w| w.len() == 8 && w.vertex_iter().all(|v| (v.point().z - 10.).abs() < 1e-9))
        .unwrap();
    let expected = 1000. - 40. + 10. * PI - (32. + 2. * PI) * d * d / 2. + PI * d * d * d / 3.;
    let before = serde_json::to_string(&input.compress()).unwrap();
    let mut reference = None;
    for i in 0..=samples {
        let start = Instant::now();
        let result = black_box(
            try_chamfer_solid_along_wire(black_box(&input), black_box(&rim), d, d, 0.001).unwrap(),
        );
        let ms = start.elapsed().as_secs_f64() * 1000.;
        let serialized = serde_json::to_string(&result.solid.compress()).unwrap();
        match &reference {
            Some(expected) => assert_eq!(&serialized, expected),
            None => reference = Some(serialized),
        }
        assert_eq!(before, serde_json::to_string(&input.compress()).unwrap());
        if i == samples {
            assert!(result.solid.is_geometric_consistent());
            let mesh = result.solid.triangulation(1e-4).to_polygon();
            let area: f64 = mesh
                .faces()
                .triangle_iter()
                .map(|t| {
                    let [p, q, r] = [0, 1, 2].map(|i| mesh.positions()[t[i].pos]);
                    (q - p).cross(r - p).magnitude() / 2.
                })
                .sum();
            let volume = mesh.volume();
            eprintln!(
                "QA consistent faces {} mesh volume {volume} expected {expected}",
                result.solid.face_iter().count()
            );
            // Chord error of a 1e-4 mesh bounds the volume difference by 1e-4 * area.
            assert!((volume - expected).abs() < 1e-4 * area);
            if let Some(path) = args.get(3) {
                use truck_stepio::out::*;
                let prepared = prepare_for_step(&result.solid.compress(), 0.00005).unwrap();
                let design = StepDesign::from_model(StepModel::from(&prepared));
                let text = StepDisplay::new(Default::default(), design).to_string();
                std::fs::write(path, text).unwrap();
            }
        }
        println!(
            "{}",
            serde_json::json!({"engine":"truck","sample":i,"warmup":i==0,"ms":ms})
        );
    }
}
