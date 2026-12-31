//! Rims whose cap contact is short beside its coordinates.
//!
//! Between planes and cylinders such a contact has an exact construction, also where it folds. A
//! cone, or a chain ending on a curved rim, has none and is fitted, wherever the solid lies. The
//! expected volumes and ball centres come from the dimensions alone.
mod common;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{try_fillet_solid_along_wire, BlendResult};

const CORNER: f64 = 5.;
const FIT: f64 = 1e-3;

/// Radians between the cone wall and the vertical, and the height of its cap.
const LEAN: f64 = 0.35;
const CAP: f64 = 20.;

/// Size of the rounded plate.
const PLATE: [f64; 3] = [60., 40., 30.];

fn placements() -> [Matrix4; 5] {
    let shift = |x, y, z| Matrix4::from_translation(Vector3::new(x, y, z));
    [
        shift(0., 0., 0.),
        shift(100., 70., 0.),
        shift(1000., 700., 0.),
        shift(-1000., 40., -800.),
        shift(300., -900., 500.)
            * Matrix4::from_axis_angle(Vector3::new(1., 2., 3.).normalize(), Rad(0.73)),
    ]
}

/// Volume removed per unit length by a round of `radius` whose cap contact lies `reach` inside
/// the wall.
fn section(radius: f64, reach: f64) -> f64 {
    let root = (radius * radius - reach * reach).max(0.).sqrt();
    let angle = (reach / radius).min(1.).asin();
    radius * reach - (reach * root + radius * radius * angle) / 2.
}

/// A cone frustum widening downwards from a cap of radius `CORNER`, and its cap rim.
fn cone() -> (Solid, Wire) {
    let at = |x: f64, z: f64| builder::vertex(Point3::new(x, 0., z));
    let [bottom, foot, top, apex] = [
        at(0., 0.),
        at(CORNER + CAP * LEAN.tan(), 0.),
        at(CORNER, CAP),
        at(0., CAP),
    ];
    let profile: Wire = [
        builder::line(&bottom, &foot),
        builder::line(&foot, &top),
        builder::line(&top, &apex),
    ]
    .into();
    let mut shell = builder::cone(&profile, Vector3::unit_z(), Rad(7.), 3);
    shell.face_iter_mut().for_each(|face| {
        face.invert();
    });
    let on_rim = |v: &Vertex| {
        let p = v.point();
        (p.z - CAP).abs() < TOLERANCE && (p.x.hypot(p.y) - CORNER).abs() < TOLERANCE
    };
    let rim = shell
        .face_iter()
        .filter(|face| {
            face.vertex_iter()
                .all(|v| (v.point().z - CAP).abs() < TOLERANCE)
        })
        .flat_map(|face| face.edge_iter().collect::<Vec<_>>())
        .filter(|edge| on_rim(edge.front()) && on_rim(edge.back()))
        .collect::<Vec<_>>();
    (Solid::new(vec![shell]), join(rim))
}

/// Orders edges head to tail.
fn join(mut edges: Vec<Edge>) -> Wire {
    let mut wire = Wire::from(vec![edges.remove(0)]);
    while !edges.is_empty() {
        let end = wire.back_vertex().unwrap().clone();
        let next = edges
            .iter()
            .position(|e| *e.front() == end || *e.back() == end)
            .unwrap();
        let edge = edges.remove(next);
        wire.push_back(if *edge.front() == end {
            edge
        } else {
            edge.inverse()
        });
    }
    wire
}

/// The ball radius whose contact on the cone's cap is a circle of radius `gap`.
fn cone_ball(gap: f64) -> f64 { (CORNER - gap) / ((FRAC_PI_2 - LEAN) / 2.).tan() }

fn cone_volume(gap: f64) -> f64 {
    let radius = cone_ball(gap);
    let low = radius * LEAN.sin();
    let wall = CAP - radius + low;
    let [foot, contact] = [CAP, CAP - wall].map(|drop| CORNER + drop * LEAN.tan());
    let frustum = wall * (foot * foot + foot * contact + contact * contact) / 3.;
    let height = radius - low;
    let chord = |u: f64| {
        (u * (radius * radius - u * u).sqrt() + radius * radius * (u / radius).asin()) / 2.
    };
    let round =
        gap * gap * height + 2. * gap * (chord(radius) - chord(low)) + radius * radius * height
            - (radius.powi(3) - low.powi(3)) / 3.;
    PI * (frustum + round)
}

/// A plate with rounded vertical corners, and its top rim from the start of a long side.
fn plate() -> (Solid, Wire) {
    let [w, d, h] = PLATE;
    let r = CORNER;
    let k = r * (1. - FRAC_1_SQRT_2);
    let arcs = [
        [(0., r), (k, k), (r, 0.)],
        [(w - r, 0.), (w - k, k), (w, r)],
        [(w, d - r), (w - k, d - k), (w - r, d)],
        [(r, d), (k, d - k), (0., d - r)],
    ]
    .map(|arc| arc.map(|(x, y)| Point3::new(x, y, 0.)));
    let ends = arcs.map(|[a, _, b]| (builder::vertex(a), builder::vertex(b)));
    let outline: Wire = (0..4)
        .flat_map(|i| {
            [
                builder::circle_arc(&ends[i].0, &ends[i].1, arcs[i][1]),
                builder::line(&ends[i].1, &ends[(i + 1) % 4].0),
            ]
        })
        .collect();
    let base: Face = builder::try_attach_plane(vec![outline]).unwrap();
    let solid = builder::tsweep(&base, Vector3::unit_z() * h);
    let top = solid
        .face_iter()
        .find(|f| f.vertex_iter().all(|v| (v.point().z - h).abs() < TOLERANCE))
        .unwrap();
    let rim = top.boundaries()[0].clone();
    (solid, rim)
}

/// The left side, the corner at the origin and the front side of the plate's top rim.
fn open_chain(rim: &Wire) -> Wire {
    let near = |e: &Edge| {
        let curve = e.oriented_curve();
        let (a, b) = curve.range_tuple();
        let p = curve.subs((a + b) / 2.);
        p.x < TOLERANCE || p.y < TOLERANCE || p.x + p.y < CORNER
    };
    (0..rim.len())
        .map(|i| (i..i + 3).map(|j| rim[j % rim.len()].clone()).collect())
        .find(|chain: &Wire| chain.iter().all(near))
        .unwrap()
}

fn plate_volume() -> f64 {
    let [w, d, h] = PLATE;
    (w * d - (4. - PI) * CORNER * CORNER) * h
}

/// Volume removed at a rounded corner, whose cap contact is an arc of radius `CORNER - radius`.
fn corner_volume(radius: f64) -> f64 {
    FRAC_PI_2 * (CORNER * section(radius, radius) - radius.powi(3) * (5. / 6. - PI / 4.))
}

fn open_chain_volume(gap: f64) -> f64 {
    let radius = CORNER - gap;
    let [w, d, _] = PLATE;
    // Past each end the straight round runs on until the adjacent corner wall leaves it.
    let turn = (gap / CORNER).acos();
    let at = |angle: f64| section(radius, CORNER * angle.cos() - gap) * CORNER * angle.cos();
    let steps = 2000;
    let step = turn / steps as f64;
    let end = (0..steps)
        .map(|i| {
            let a = step * i as f64;
            (at(a) + 4. * at(a + step / 2.) + at(a + step)) * step / 6.
        })
        .sum::<f64>();
    let sides = (w - 2. * CORNER) + (d - 2. * CORNER);
    plate_volume() - sides * section(radius, radius) - corner_volume(radius) - 2. * end
}

fn fitted(result: &BlendResult) -> usize {
    let fits = |f: &&Face| matches!(f.surface(), Surface::Fillet(_));
    result.generated_faces.iter().filter(fits).count()
}

/// Fillets the placed `wire` and checks that the input survives either outcome.
fn fillet(
    solid: &Solid,
    wire: &Wire,
    placement: Matrix4,
    radius: f64,
) -> std::result::Result<BlendResult, Code> {
    let placed = builder::transformed(solid, placement);
    // Sweeping and transforming keep the edge order, which identifies the selection.
    let edges: Vec<_> = solid.edge_iter().map(|e| e.id()).collect();
    let moved: Vec<_> = placed.edge_iter().collect();
    let wire: Wire = wire
        .iter()
        .map(|e| {
            let edge = &moved[edges.iter().position(|id| *id == e.id()).unwrap()];
            let start = placement.transform_point(e.front().point());
            match edge.front().point().distance(start) < 1e-9 {
                true => edge.clone(),
                false => edge.inverse(),
            }
        })
        .collect();
    let before = serde_json::to_string(&placed.compress()).unwrap();
    let result = try_fillet_solid_along_wire(&placed, &wire, radius, FIT);
    assert_eq!(before, serde_json::to_string(&placed.compress()).unwrap());
    result.map_err(|e| e.code)
}

/// Checks material, closure and that the round follows a ball of `radius` centred on the curve
/// whose distance from a point `to_center` measures.
fn check(
    result: &BlendResult,
    placement: Matrix4,
    volume: f64,
    radius: f64,
    to_center: impl Fn(Point3) -> f64,
) {
    common::assert_solid(&result.solid, volume, &[0], FIT);
    assert!(result.solid.is_geometric_consistent());
    let local = placement.invert().unwrap();
    let rounds: Shell = result.generated_faces.clone().into();
    for mesh in rounds.triangulation(FIT).face_iter().map(|f| f.surface()) {
        for &p in mesh.unwrap().positions() {
            let error = to_center(local.transform_point(p)) - radius;
            assert!(error.abs() < FIT, "{p:?} is {error:e} off the ball");
        }
    }
}

#[test]
fn cone_caps_are_rounded_wherever_the_cone_lies() {
    let (solid, rim) = cone();
    assert!(rim.is_closed());
    for (i, placement) in placements().into_iter().enumerate() {
        for gap in [0.2, 0.02] {
            let radius = cone_ball(gap);
            let result = fillet(&solid, &rim, placement, radius)
                .unwrap_or_else(|e| panic!("gap {gap:e} at placement {i}: {e:?}"));
            assert_eq!(fitted(&result), rim.len());
            check(&result, placement, cone_volume(gap), radius, |p| {
                (p.x.hypot(p.y) - gap).hypot(p.z - (CAP - radius))
            });
        }
    }
}

#[test]
fn chains_ending_on_curved_rims_are_rounded_wherever_the_plate_lies() {
    let (solid, rim) = plate();
    let chain = open_chain(&rim);
    assert!(!chain.is_closed() && chain.len() == 3);
    for (i, placement) in placements().into_iter().enumerate() {
        for gap in [0.2, 0.02] {
            let radius = CORNER - gap;
            let result = fillet(&solid, &chain, placement, radius)
                .unwrap_or_else(|e| panic!("gap {gap:e} at placement {i}: {e:?}"));
            assert_eq!(fitted(&result), 3);
            check(&result, placement, open_chain_volume(gap), radius, |p| {
                let plan = match (p.x < CORNER, p.y < CORNER) {
                    (true, true) => ((p.x - CORNER).hypot(p.y - CORNER) - gap).abs(),
                    (true, false) => (p.x - radius).abs(),
                    _ => (p.y - radius).abs(),
                };
                plan.hypot(p.z - (PLATE[2] - radius))
            });
        }
    }
}

/// Fitting these contacts would lose accuracy or fail, so the exact construction comes first.
#[test]
fn near_equal_corners_stay_exact_wherever_the_plate_lies() {
    let (solid, rim) = plate();
    let [w, d, _] = PLATE;
    for (i, placement) in placements().into_iter().enumerate() {
        for gap in [1e-3, 1e-6, -1e-7] {
            let radius = CORNER - gap;
            let result = fillet(&solid, &rim, placement, radius)
                .unwrap_or_else(|e| panic!("gap {gap:e} at placement {i}: {e:?}"));
            assert_eq!(fitted(&result), 0, "gap {gap:e} at placement {i}");
            let sides = 2. * (w + d - 4. * CORNER);
            let removed = sides * section(radius, radius) + 4. * corner_volume(radius);
            common::assert_solid(&result.solid, plate_volume() - removed, &[0], FIT);
        }
    }
}

/// Past the corner radius, the rounds of two sides meet in a crease before their corner.
#[test]
fn folded_rims_are_exact_wherever_the_plate_lies() {
    let (solid, rim) = plate();
    let [w, d, h] = PLATE;
    for (i, placement) in placements().into_iter().enumerate() {
        for gap in [-1e-5, -1e-4, -1e-2, -0.5] {
            let radius = CORNER - gap;
            let result = fillet(&solid, &rim, placement, radius)
                .unwrap_or_else(|e| panic!("gap {gap:e} at placement {i}: {e:?}"));
            assert_eq!(fitted(&result), 0, "gap {gap:e} at placement {i}");
            let sides = 2. * (w + d - 4. * CORNER);
            let corner =
                corner_volume(radius) - common::blend::kept_by_fold(FRAC_PI_2, CORNER, radius);
            let volume = plate_volume() - sides * section(radius, radius) - 4. * corner;
            check(&result, placement, volume, radius, |p| {
                // The plate is symmetric, so every corner stands for the one at the origin.
                let (x, y) = (p.x.min(w - p.x), p.y.min(d - p.y));
                let plan = match (x < CORNER, y < CORNER) {
                    (true, true) => (x - CORNER).hypot(y - CORNER) + radius - CORNER,
                    _ => f64::INFINITY,
                };
                let sides =
                    [(x, y), (y, x)]
                        .map(|(depth, along)| if along < CORNER { f64::INFINITY } else { depth });
                let nearest = sides
                    .into_iter()
                    .fold(plan, |plan, x| plan.min((radius - x).abs()));
                nearest.hypot(p.z - (h - radius))
            });
        }
    }
}

/// A larger ball folds the contact over itself. Falling back to a fit must not accept it.
#[test]
fn folds_without_an_exact_form_are_rejected_wherever_the_solid_lies() {
    let ((cone, cap), (plate, rim)) = (cone(), plate());
    let chain = open_chain(&rim);
    for (i, placement) in placements().into_iter().enumerate() {
        for gap in [-1e-5, -1e-4, -1e-2, -0.5] {
            for (name, solid, wire, radius) in [
                ("cone", &cone, &cap, cone_ball(gap)),
                ("chain", &plate, &chain, CORNER - gap),
            ] {
                let result = fillet(solid, wire, placement, radius);
                assert_eq!(
                    result.err(),
                    Some(Code::BlendConstructionFailed),
                    "{name} with gap {gap:e} at placement {i}"
                );
            }
        }
    }
}

/// Such a contact may trim to a single vertex, as at the centre of the split cone cap.
#[test]
fn collapsing_contacts_without_an_exact_form_fail_cleanly() {
    let ((cone, cap), (plate, rim)) = (cone(), plate());
    let chain = open_chain(&rim);
    for placement in placements() {
        for gap in [1e-6, 1e-7, 0., -1e-7] {
            for (solid, wire, radius) in [
                (&cone, &cap, cone_ball(gap)),
                (&plate, &chain, CORNER - gap),
            ] {
                match fillet(solid, wire, placement, radius) {
                    Ok(result) => common::assert_mesh_closed(&result.solid, FIT),
                    Err(code) => assert_eq!(code, Code::BlendConstructionFailed),
                }
            }
        }
    }
}
