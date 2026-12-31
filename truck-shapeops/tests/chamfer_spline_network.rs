//! Chamfers on some edges of blocks whose caps or walls are splines. Every corner keeps an
//! unselected edge, which the deeper bevel reaches by wrapping across the other wall.
mod common;
use common::blend::{assert_step, edge_through, face_through};
use truck_base::diagnostics::{Code, Diagnostic};
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::{try_chamfer_solid_edges_with_distances, BlendResult};

/// One selected edge: a point on it, and its distances on the block side containing the second
/// point and on the other side.
type Chamfer = (Point3, Point3, [f64; 2]);

fn chamfer(
    solid: &Solid,
    chamfers: &[Chamfer],
    tol: f64,
) -> std::result::Result<BlendResult, Diagnostic> {
    let shell = &solid.boundaries()[0];
    let edges: Vec<_> = chamfers
        .iter()
        .map(|&(point, side, mut d)| {
            let id = edge_through(shell, point).id();
            let first = (0..shell.len())
                .find(|&f| shell[f].edge_iter().any(|e| e.id() == id))
                .unwrap();
            if first != face_through(shell, side) {
                d.reverse();
            }
            (id, d)
        })
        .collect();
    let before = serde_json::to_value(solid.compress()).unwrap();
    let result = try_chamfer_solid_edges_with_distances(solid, &edges, &[], tol);
    assert_eq!(before, serde_json::to_value(solid.compress()).unwrap());
    result
}

fn check(solid: &Solid, chamfers: &[Chamfer], volume: f64) {
    let faces = solid.boundaries()[0].len();
    let mut reversed = chamfers.to_vec();
    reversed.reverse();
    for chamfers in [chamfers, &reversed] {
        let result = chamfer(solid, chamfers, 1e-3).unwrap();
        assert_eq!(result.generated_faces.len(), chamfers.len());
        assert_eq!(result.solid.boundaries()[0].len(), faces + chamfers.len());
        common::assert_solid(&result.solid, volume, &[0], 1e-4);
        assert_step(&result.solid, volume, 1e-3);
    }
}

/// `height(x)` is `a + b x + c x² + e max(0, x - 2)²` over `0..4`: a C1 join at 2.
#[derive(Clone, Copy)]
struct Profile([f64; 4]);

impl Profile {
    fn at(&self, x: f64) -> (f64, f64) {
        let [a, b, c, e] = self.0;
        let r = (x - 2.).max(0.);
        (
            a + b * x + c * x * x + e * r * r,
            b + 2. * c * x + 2. * e * r,
        )
    }

    fn curve(&self, place: impl Fn(f64, f64) -> Point3) -> Curve {
        // Quadratic poles sit over the Greville points and on the end and join tangents.
        let pole = |x: f64, from: f64| {
            let (y, slope) = self.at(from);
            place(x, y + slope * (x - from))
        };
        let knots = KnotVec::from(vec![0., 0., 0., 2., 4., 4., 4.]);
        let poles = vec![pole(0., 0.), pole(1., 0.), pole(3., 4.), pole(4., 4.)];
        BSplineCurve::new(knots, poles).into()
    }

    /// Height at `x` of the profile moved `distance` along its downward normal. The profile
    /// continues past its ends.
    fn offset(&self, x: f64, distance: f64) -> f64 {
        let moved = |t: f64| {
            let (y, slope) = self.at(t);
            let q = f64::hypot(1., slope);
            (t + distance * slope / q, y - distance / q)
        };
        let (mut lo, mut hi) = (x - distance - 1e-9, x + distance + 1e-9);
        for _ in 0..50 {
            let t = (lo + hi) / 2.;
            if moved(t).0 < x {
                lo = t;
            } else {
                hi = t;
            }
        }
        moved((lo + hi) / 2.).1
    }
}

fn midpoint(a: f64, b: f64, n: usize, f: impl Fn(f64) -> f64) -> f64 {
    let h = (b - a) / n as f64;
    (0..n).map(|i| f(a + h * (i as f64 + 0.5))).sum::<f64>() * h
}

/// Linear decrease of a setback from `d` to zero over the depth `over`.
fn taper(d: f64, over: f64, depth: f64) -> f64 { d * (1. - depth / over).max(0.) }

const DEPTH: f64 = 3.;

/// `0 <= x <= 4`, `0 <= y <= profile(x)`, `0 <= z <= DEPTH`.
fn block(profile: Profile) -> Solid {
    let corner = |x: f64, y: f64| Point3::new(x, y, 0.);
    let v = builder::vertices([
        corner(0., 0.),
        corner(4., 0.),
        corner(4., profile.at(4.).0),
        corner(0., profile.at(0.).0),
    ]);
    let wire = wire![
        builder::line(&v[0], &v[1]),
        builder::line(&v[1], &v[2]),
        Edge::new(&v[3], &v[2], profile.curve(corner)).inverse(),
        builder::line(&v[3], &v[0]),
    ];
    let face = builder::try_attach_plane(&[wire]).unwrap();
    builder::tsweep(&face, Vector3::unit_z() * DEPTH)
}

/// The edges of the planar end at `z` on the sides `x = 0`, `x = 4`, `y = 0` and the profile,
/// each with its distances on the end and on the wall.
fn end(profile: Profile, z: f64, d: [Option<[f64; 2]>; 4]) -> Vec<Chamfer> {
    let y = profile.at(1.).0;
    let points = [(0., 1.), (4., 1.), (1., 0.), (1., y)].map(|(x, y)| Point3::new(x, y, z));
    let inside = Point3::new(1., 1., z);
    let chamfers = points.into_iter().zip(d);
    chamfers
        .filter_map(|(p, d)| Some((p, inside, d?)))
        .collect()
}

/// Exact sections parallel to the end: every side moves inward by its setback at that depth.
fn end_removal(profile: Profile, d: [Option<[f64; 2]>; 4]) -> f64 {
    let area = |depth: f64| {
        let [left, right, bottom, top] =
            d.map(|d| d.map_or(0., |[cap, wall]| taper(cap, wall, depth)));
        midpoint(left, 4. - right, 1000, |x| profile.offset(x, top) - bottom)
    };
    let full = area(f64::INFINITY);
    let deepest = d.iter().flatten().fold(0., |m: f64, d| m.max(d[1]));
    midpoint(0., deepest, 1000, |depth| full - area(depth))
}

fn volume(profile: Profile) -> f64 { DEPTH * midpoint(0., 4., 4000, |x| profile.at(x).0) }

const CONVEX: Profile = Profile([3., 0.4, -0.1, -0.05]);
const WAVY: Profile = Profile([3., -0.3, 0.1, -0.25]);

#[test]
fn both_ends_of_a_spline_wall_take_unequal_partial_networks() {
    for profile in [CONVEX, WAVY] {
        let input = block(profile);
        let equal = |d: [f64; 4]| d.map(|d| Some([d; 2]));
        let ends = [equal([0.32, 0.6, 0.4, 0.4]), equal([0.32, 0.32, 0.4, 0.5])];
        let chamfers = [end(profile, 0., ends[0]), end(profile, DEPTH, ends[1])].concat();
        let removed: f64 = ends.map(|d| end_removal(profile, d)).iter().sum();
        check(&input, &chamfers, volume(profile) - removed);
    }
}

#[test]
fn an_open_chain_ends_on_the_unselected_walls() {
    for d in [
        [Some([0.5; 2]), None, None, Some([0.3; 2])],
        [None, Some([0.3, 0.5]), None, Some([0.4, 0.3])],
        [Some([0.3, 0.4]), Some([0.4, 0.3]), None, Some([0.5, 0.2])],
    ] {
        let chamfers = end(WAVY, DEPTH, d);
        check(&block(WAVY), &chamfers, volume(WAVY) - end_removal(WAVY, d));
    }
}

/// Exact sections across the profile wall: the profile moves inward by the setback at that
/// distance from the end, below the straight bevels on `x = 0` and `x = 4`.
fn wall_removal(profile: Profile, d: [f64; 4]) -> f64 {
    let [left, right, front, back] = d;
    let bevel = |x: f64, inward: f64, d: f64| {
        let (y, slope) = profile.at(x);
        let q = f64::hypot(1., slope);
        let target = (x + inward * d / q, y + inward * d * slope / q);
        // The contact is the point of the profile nearest the tangent step.
        let (mut lo, mut hi) = (target.0 - 0.3, target.0 + 0.3);
        for _ in 0..50 {
            let t = (lo + hi) / 2.;
            let (y, slope) = profile.at(t);
            if t - target.0 + (y - target.1) * slope < 0. {
                lo = t;
            } else {
                hi = t;
            }
        }
        let (start, contact) = (y - d, profile.at(lo).0);
        move |at: f64| start + (contact - start) * (at - x) / (lo - x)
    };
    let (left, right) = (bevel(0., 1., left), bevel(4., -1., right));
    midpoint(0., DEPTH, 1500, |z| {
        let d = taper(front, front, z).max(taper(back, back, DEPTH - z));
        midpoint(0., 4., 1000, |x| {
            profile.at(x).0 - profile.offset(x, d).min(left(x)).min(right(x))
        })
    })
}

#[test]
fn the_rim_of_a_spline_cap_takes_unequal_distances() {
    for profile in [CONVEX, WAVY] {
        let d = [0.3, 0.5, 0.4, 0.25];
        let point = |x: f64, z: f64| Point3::new(x, profile.at(x).0, z);
        let points = [
            point(0., 1.),
            point(4., 1.),
            point(1., 0.),
            point(1., DEPTH),
        ];
        let chamfers: Vec<_> = points
            .into_iter()
            .zip(d)
            .map(|(p, d)| (p, point(1., 1.), [d; 2]))
            .collect();
        check(
            &block(profile),
            &chamfers,
            volume(profile) - wall_removal(profile, d),
        );
    }
}

#[test]
fn a_rotated_network_keeps_its_volume() {
    let d = [Some([0.5, 0.4]), None, Some([0.3, 0.6]), Some([0.4; 2])];
    let motion = Matrix4::from_translation(Vector3::new(7., -5., 3.))
        * Matrix4::from_axis_angle(Vector3::new(1., 2., -1.).normalize(), Rad(0.7));
    let chamfers: Vec<_> = end(CONVEX, DEPTH, d)
        .into_iter()
        .map(|(p, side, d)| (motion.transform_point(p), motion.transform_point(side), d))
        .collect();
    let input = builder::transformed(&block(CONVEX), motion);
    check(&input, &chamfers, volume(CONVEX) - end_removal(CONVEX, d));
}

#[test]
fn bevels_that_do_not_fit_are_rejected() {
    // Opposite bevels cross in the middle of the end, or an unselected edge is used up.
    for d in [
        [Some([2.2, 0.5]), Some([2.2, 0.5]), None, Some([0.4; 2])],
        [Some([0.5, 3.5]), None, None, Some([0.4; 2])],
    ] {
        let error = chamfer(&block(WAVY), &end(WAVY, DEPTH, d), 1e-3).unwrap_err();
        assert_eq!(error.code, Code::OutsideNeighbour, "{error}");
    }
}

#[test]
fn a_hole_in_the_end_survives_until_a_bevel_reaches_it() {
    let radius = 0.5;
    let start = Vertex::new(Point3::new(1.5 + radius, 1.5, 0.));
    let center = Point3::new(1.5, 1.5, 0.);
    let hole = builder::rsweep(&start, center, Vector3::unit_z(), Rad(7.), 3);
    let solid = block(CONVEX);
    let floor = &solid.boundaries()[0][0];
    let mut boundaries = floor.boundaries();
    boundaries.push(hole);
    let floor = Face::new(boundaries, floor.oriented_surface());
    let input: Solid = builder::tsweep(&floor.inverse(), Vector3::unit_z() * DEPTH);
    let d = [Some([0.6, 0.5]), None, Some([0.4; 2]), Some([0.3; 2])];
    let result = chamfer(&input, &end(CONVEX, DEPTH, d), 1e-3).unwrap();
    let bore = common::cylinder_volume(radius, DEPTH);
    let volume = volume(CONVEX) - bore - end_removal(CONVEX, d);
    common::assert_solid(&result.solid, volume, &[1], 1e-4);
    assert_step(&result.solid, volume, 1e-3);

    let d = [Some([1.1, 0.5]), None, Some([0.4; 2]), Some([0.3; 2])];
    let error = chamfer(&input, &end(CONVEX, DEPTH, d), 1e-3).unwrap_err();
    assert_eq!(error.code, Code::OutsideNeighbour, "{error}");
}

/// `chamfer/equal_dist_complex/C1`: both rims of a block swept from a degree 7 cap with four C1
/// spans along its long edges, with the capture's lengths times ten times `size`.
fn swept_cap(size: f64) -> (Solid, Vec<Chamfer>) {
    let (knots, points): ([Vec<f64>; 2], Vec<Vec<[f64; 3]>>) =
        serde_json::from_str(include_str!("chamfer-spline-network.fixture")).unwrap();
    let mut cap = BSplineSurface::new(
        (knots[0].clone().into(), knots[1].clone().into()),
        points
            .into_iter()
            .map(|row| {
                row.into_iter()
                    .map(|p| Point3::from(p.map(|x| x * 10. * size)))
                    .collect()
            })
            .collect(),
    );
    cap.swap_axes();
    let sides = cap.splitted_boundary();
    let v = builder::vertices(sides.each_ref().map(|curve| curve.front()));
    let middles = sides.each_ref().map(|curve| {
        let (a, b) = curve.range_tuple();
        curve.subs((a + b) / 2.)
    });
    let wire: Wire = sides
        .into_iter()
        .enumerate()
        .map(|(i, curve)| Edge::new(&v[i], &v[(i + 1) % 4], curve.into()))
        .collect();
    let up = Vector3::unit_z() * size;
    let input: Solid = builder::tsweep(&Face::new(vec![wire], cap.into()), up);
    let rims = [
        (Vector3::zero(), [0.1, 0.08, 0.1, 0.08]),
        (up, [0.1, 0.15, 0.1, 0.08]),
    ];
    let chamfers: Vec<_> = rims
        .into_iter()
        .flat_map(|(z, d)| middles.into_iter().zip(d).map(move |(p, d)| (p + z, d)))
        .map(|(p, d)| (p, p, [d * size; 2]))
        .collect();
    (input, chamfers)
}

/// Both volumes come from audits/fillet-chamfer/oracles/spline_network_volume.py.
const SWEPT_CAP: f64 = 2.973479364 - 0.070089;

#[test]
fn both_rims_of_a_swept_degree_seven_cap_keep_their_distances() {
    let (input, chamfers) = swept_cap(1.);
    let result = chamfer(&input, &chamfers, 1e-3).unwrap();
    assert_eq!(result.solid.boundaries()[0].len(), 14);
    common::assert_solid(&result.solid, SWEPT_CAP, &[0], 3e-5);
    assert_step(&result.solid, SWEPT_CAP, 1e-4);
}

/// On both sides of each selected edge, a bevel ends at the point of the support nearest to a
/// step of the requested distance.
fn assert_distances(input: &Solid, chamfers: &[Chamfer], result: &BlendResult) {
    let shell = &input.boundaries()[0];
    let contacts: Vec<_> = result
        .generated_faces
        .iter()
        .flat_map(|face| face.edge_iter().map(|edge| edge.curve()))
        .collect();
    for &(point, _, [distance, _]) in chamfers {
        let edge = edge_through(shell, point);
        let curve = edge.curve();
        let (a, b) = curve.range_tuple();
        let faces = shell.face_iter();
        for face in faces.filter(|face| face.edge_iter().any(|e| e.id() == edge.id())) {
            let surface = face.oriented_surface();
            let forward = face
                .edge_iter()
                .any(|e| e.id() == edge.id() && e.orientation());
            let sign = if forward { 1. } else { -1. };
            for t in (3..=7).map(|i| a + (b - a) * i as f64 / 10.) {
                let p = curve.subs(t);
                let uv = surface.search_parameter(p, None, 100).unwrap();
                let inward = surface.normal(uv.0, uv.1).cross(curve.der(t)).normalize() * sign;
                let step = p + inward * distance;
                let (u, v) = surface.search_nearest_parameter(step, uv, 100).unwrap();
                let contact = surface.subs(u, v);
                // Contacts keep the parameter of their edge.
                let gap = contacts
                    .iter()
                    .filter(|c| (c.range_tuple().0..=c.range_tuple().1).contains(&t))
                    .map(|c| c.subs(t).distance(contact))
                    .fold(f64::INFINITY, f64::min);
                assert!(gap < TOLERANCE, "{gap} from the contact at {p:?}");
            }
        }
    }
}

/// The model tolerance stays at 1e-3 while the part grows from 0.3 to 340 across.
#[test]
fn the_swept_cap_keeps_its_distances_at_every_size() {
    for (size, reversed) in [(0.1, false), (30., true), (100., false), (100., true)] {
        let (input, mut chamfers) = swept_cap(size);
        if reversed {
            chamfers.reverse();
        }
        let result = chamfer(&input, &chamfers, 1e-3).unwrap();
        assert_eq!(result.solid.boundaries()[0].len(), 14);
        assert!(result.solid.is_geometric_consistent());
        assert_distances(&input, &chamfers, &result);
        let volume = SWEPT_CAP * size.powi(3);
        common::assert_solid(&result.solid, volume, &[0], 1e-4 * size);
        assert_step(&result.solid, volume, 1e-4 * size);
    }
}

/// The exact first bevels turn by up to 5e-4 radians at the C1 knots of the cap.
#[test]
fn later_chamfers_cross_the_joints_of_the_first_bevels() {
    let (input, chamfers) = swept_cap(0.1);
    let input = chamfer(&input, &chamfers, 1e-3).unwrap().solid;
    let rim: Vec<_> = input.boundaries()[0][0].edge_iter().collect();
    assert_eq!(rim.len(), 4);
    for i in 0..4 {
        let corner = [&rim[i], &rim[(i + 1) % 4]].map(|edge| (edge.id(), [0.0015; 2]));
        let result = try_chamfer_solid_edges_with_distances(&input, &corner, &[], 1e-3).unwrap();
        assert_eq!(result.generated_faces.len(), 2);
        // The small later bevels remove less than the tolerances allow.
        let volume = SWEPT_CAP * 1e-3;
        common::assert_solid(&result.solid, volume, &[0], 1e-5);
        assert_step(&result.solid, volume, 1e-4);
    }
}

/// `block`, with its profile given as a curve from `x = 0` to `x = 4`.
fn block_under(profile: BSplineCurve<Point3>) -> Solid {
    let (left, right) = (profile.front(), profile.back());
    let v = builder::vertices([Point3::origin(), Point3::new(4., 0., 0.), right, left]);
    let wire = wire![
        builder::line(&v[0], &v[1]),
        builder::line(&v[1], &v[2]),
        Edge::new(&v[3], &v[2], profile.into()).inverse(),
        builder::line(&v[3], &v[0]),
    ];
    let face = builder::try_attach_plane(&[wire]).unwrap();
    builder::tsweep(&face, Vector3::unit_z() * DEPTH)
}

#[test]
fn knots_that_keep_the_shape_keep_the_network() {
    let d = [Some([0.3, 0.4]), Some([0.4, 0.3]), None, Some([0.5, 0.2])];
    let removed = end_removal(WAVY, d);
    let full: &[f64] = &[2.];
    let many: Vec<f64> = (1..80).map(|i| i as f64 / 20.).collect();
    for knots in [full, &many] {
        let Curve::BSplineCurve(mut profile) = WAVY.curve(|x, y| Point3::new(x, y, 0.)) else {
            unreachable!()
        };
        for &knot in knots {
            profile.add_knot(knot);
        }
        let input = block_under(profile);
        check(&input, &end(WAVY, DEPTH, d), volume(WAVY) - removed);
    }
}

#[test]
fn a_creased_wall_is_rejected() {
    // The profile falls by 0.3 and then by 0.6: a crease along the whole wall at x = 2.
    let points = [(0., 3.), (1., 2.85), (2., 2.7), (3., 2.4), (4., 2.1)];
    let profile = BSplineCurve::new(
        KnotVec::from(vec![0., 0., 0., 2., 2., 4., 4., 4.]),
        points.map(|(x, y)| Point3::new(x, y, 0.)).to_vec(),
    );
    let end = Point3::new(1., 1., DEPTH);
    let chamfers = [(0., 1.), (4., 1.), (1., 2.85)].map(|(x, y)| {
        let point = Point3::new(x, y, DEPTH);
        (point, end, [0.4; 2])
    });
    chamfer(&block_under(profile), &chamfers, 1e-3).unwrap_err();
}

/// The bevels at `x = 0` and along the spline wall are supports of the second selection.
#[test]
fn a_later_selection_beside_the_bevels_works_at_every_size() {
    let (first, second) = (0.4, 0.06);
    let d = [Some([first; 2]), Some([first; 2]), None, Some([first; 2])];
    // The later bevels end this deep, on the slope of the first ones.
    let deepest = second * 0.5_f64.sqrt();
    let removed = midpoint(0., deepest, 200, |depth| {
        let before = first - depth;
        let after = first + second - (second + deepest) * depth / deepest;
        let area = |left: f64, top: f64| midpoint(left, 4. - before, 1000, |x| WAVY.offset(x, top));
        area(before, before) - area(after, after)
    });
    let volume = volume(WAVY) - end_removal(WAVY, d) - removed;
    for size in [1., 300.] {
        let place = |p: Point3| p * size;
        let input = builder::transformed(&block(WAVY), Matrix4::from_scale(size));
        let selection: Vec<_> = end(WAVY, 0., d)
            .into_iter()
            .map(|(p, side, d)| (place(p), place(side), d.map(|d| d * size)))
            .collect();
        let input = chamfer(&input, &selection, 1e-3).unwrap().solid;
        let rim = [(first, 1.), (2., WAVY.offset(2., first))];
        let selection = rim.map(|(x, y)| {
            let inside = Point3::new(1., 1., 0.);
            let point = Point3::new(x, y, 0.);
            (place(point), place(inside), [second * size; 2])
        });
        let result = chamfer(&input, &selection, 1e-3).unwrap().solid;
        let volume = volume * size.powi(3);
        common::assert_solid(&result, volume, &[0], 1e-4 * size);
        assert_step(&result, volume, 1e-3 * size);
        let error = result.triangulation(1e-5 * size).to_polygon().volume() - volume;
        assert!(error.abs() < 1e-2 * removed * size.powi(3), "{error}");
    }
}
