//! Chamfers at the corner of a flat and a bent wall on a floor.

#[path = "common/shell_corner.rs"]
mod shell_corner;

use shell_corner::*;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;

use truck_topology::shell::ShellCondition;

/// The floor `z = 0` and the walls `x = 0` and `y = slope * x + bend * x²` above it, which meet at
/// the origin. The floor lies between the walls, or around the block that they bound.
///
/// Faces and edges have the numbers of a [`Corner`]: the floor, the bent wall and the straight one,
/// and then the edge between the walls, the foot of the straight wall and that of the bent one.
#[derive(Clone, Copy, Debug)]
struct Bent {
    slope: f64,
    bend: f64,
    inside: bool,
}

const BENT: [Bent; 4] = [
    Bent {
        slope: 0.2,
        bend: 0.3,
        inside: true,
    },
    Bent {
        slope: -0.1,
        bend: -0.4,
        inside: true,
    },
    Bent {
        slope: 0.2,
        bend: 0.3,
        inside: false,
    },
    Bent {
        slope: -0.1,
        bend: -0.4,
        inside: false,
    },
];

impl Bent {
    fn wall(&self, x: f64) -> f64 { self.slope * x + self.bend * x * x }

    /// The side of the walls on which the floor lies.
    fn side(&self) -> f64 {
        if self.inside {
            -1.
        } else {
            1.
        }
    }

    /// The foot of the bent wall moved by `d` towards the floor, at the parameter `x`.
    fn moved(&self, x: f64, d: f64) -> Point2 {
        let normal = Vector2::new(-self.slope - 2. * self.bend * x, 1.).normalize();
        Point2::new(x, self.wall(x)) + normal * (self.side() * d)
    }

    /// Distance of `(x, y)` from the foot of the bent wall, towards the floor.
    fn distance(&self, x: f64, y: f64) -> f64 {
        // The foot of the perpendicular.
        let nearest = solve(x, |s| {
            let along = Vector2::new(1., self.slope + 2. * self.bend * s);
            along.dot(Point2::new(x, y) - Point2::new(s, self.wall(s)))
        });
        let gap = Vector2::new(x - nearest, y - self.wall(nearest));
        self.side() * (y - self.wall(x)).signum() * gap.magnitude()
    }

    fn build(&self) -> (Shell, [Edge; 3]) {
        let far = self.wall(-LENGTH);
        let v = |x: f64, y: f64, z: f64| builder::vertex(Point3::new(x, y, z));
        let [low, high] =
            [0., LENGTH].map(|z| [v(0., 0., z), v(0., -LENGTH, z), v(-LENGTH, far, z)]);
        // The middle pole lies where the tangents at both ends cross.
        let curve = |z: f64| {
            let middle = -self.slope * LENGTH / 2.;
            let points = [(0., 0.), (-LENGTH / 2., middle), (-LENGTH, far)];
            let points = points.map(|(x, y)| Point3::new(x, y, z));
            BSplineCurve::new(KnotVec::bezier_knot(2), points.to_vec())
        };
        let upright = builder::line(&low[0], &high[0]);
        let straight = builder::line(&low[0], &low[1]);
        let bent = Edge::new(&low[0], &low[2], Curve::BSplineCurve(curve(0.)));
        let bent_top = Edge::new(&high[0], &high[2], Curve::BSplineCurve(curve(LENGTH)));
        let around: &[(f64, f64)] = match self.inside {
            true => &[(-LENGTH, -LENGTH)],
            false => &[(-LENGTH, LENGTH), (LENGTH, LENGTH), (LENGTH, -LENGTH)],
        };
        let mut corners = vec![low[2].clone()];
        corners.extend(around.iter().map(|&(x, y)| v(x, y, 0.)));
        corners.push(low[1].clone());
        let mut floor = wire![straight.inverse(), bent.clone()];
        floor.extend(
            corners
                .windows(2)
                .map(|pair| builder::line(&pair[0], &pair[1])),
        );
        let bent_wall = wire![
            bent.inverse(),
            upright.clone(),
            bent_top,
            builder::line(&high[2], &low[2]),
        ];
        let straight_wall = wire![
            straight.clone(),
            builder::line(&low[1], &high[1]),
            builder::line(&high[1], &high[0]),
            upright.inverse(),
        ];
        let surface = BSplineSurface::homotopy(curve(0.), curve(LENGTH));
        let plane = |wire| builder::try_attach_plane(&[wire]).unwrap();
        let mut bent_face = Face::new(vec![bent_wall], Surface::BSplineSurface(surface));
        // The normals of the floor and the walls point to the same side.
        let shell: Shell = vec![plane(floor), bent_face.clone(), plane(straight_wall)].into();
        let up = shell[0].oriented_surface().normal(0.5, 0.5).z;
        let out = bent_face.oriented_surface().normal(0.5, 0.5).y * self.side();
        if up * out < 0. {
            let wires = bent_face.absolute_boundaries().clone();
            bent_face = Face::new(wires, bent_face.surface().inverse());
        }
        let shell: Shell = vec![shell[0].clone(), bent_face, shell[2].clone()].into();
        assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
        assert!(shell.is_geometric_consistent());
        (shell, [upright, straight, bent])
    }
}

/// What a bevelled [`Bent`] corner has to be, worked out from its sizes.
struct Expected {
    /// Corners of each face, except those of its own on the outer edges.
    vertices: Vec<Vec<Point3>>,
    areas: Vec<Option<f64>>,
}

impl Bent {
    /// How far `point` is from the bevel along edge `i`, in parts of its size.
    fn off_bevel(&self, sizes: Sizes, i: usize, point: Point3) -> f64 {
        let [near, far] = sizes[i].unwrap();
        match i {
            0 => {
                let [p, q] = self.upright_contacts(sizes);
                (q - p).perp_dot(Point2::new(point.x, point.y) - p) / (q - p).magnitude2()
            }
            1 => self.side() * point.x / far + point.z / near - 1.,
            _ => self.distance(point.x, point.y) / near + point.z / far - 1.,
        }
    }

    /// Where the bevel between the walls meets the straight and the bent one.
    fn upright_contacts(&self, sizes: Sizes) -> [Point2; 2] {
        let [on_bent, on_straight] = sizes[0].unwrap();
        let x = solve(-on_bent, |x| x.hypot(self.wall(x)) - on_bent);
        [Point2::new(0., -on_straight), Point2::new(x, self.wall(x))]
    }

    fn expected(&self, sizes: Sizes) -> Expected {
        let (l, side) = (LENGTH, self.side());
        let [[b1, a1], [a2, b2]] = [sizes[1].unwrap(), sizes[2].unwrap()];
        let at = |p: Point2, z: f64| Point3::new(p.x, p.y, z);
        // The contact of the bent wall on the floor, up to the end of the shell.
        let last = solve(-l, |x| self.moved(x, a2).x + l);
        let far = [self.moved(last, a2), Point2::new(side * a1, -l)];
        let slope = |x: f64| (self.slope + 2. * self.bend * x).hypot(1.);
        let rest = |from: f64| integrate(-l, from, slope);
        let ends = |i: usize| match i {
            1 => vec![at(far[1], 0.), Point3::new(0., -l, b1)],
            _ => vec![at(far[0], 0.), Point3::new(-l, self.wall(-l), b2)],
        };
        let floor = |first: f64, inner: &[Point2]| {
            const N: usize = 4000;
            let along = (0..=N).map(|i| first + (last - first) * i as f64 / N as f64);
            let mut outline: Vec<_> = along.map(|x| self.moved(x, a2)).collect();
            let around: &[[f64; 2]] = match self.inside {
                true => &[[-l, -l]],
                false => &[[-l, l], [l, l], [l, -l]],
            };
            outline.extend(around.iter().copied().map(Point2::from));
            outline.push(far[1]);
            outline.extend(inner);
            let next = outline.iter().cycle().skip(1);
            let doubled: f64 = outline
                .iter()
                .zip(next)
                .map(|(p, q)| p.to_vec().perp_dot(q.to_vec()))
                .sum();
            doubled.abs() / 2.
        };
        let with = |mut inner: Vec<Point3>, i: usize| {
            inner.extend(ends(i));
            inner
        };
        if sizes[0].is_some() {
            let [p, q] = self.upright_contacts(sizes);
            let feet = [Point2::new(side * a1, p.y), self.moved(q.x, a2)];
            let [c1, c2, f1, f2] = [at(p, b1), at(q, b2), at(feet[0], 0.), at(feet[1], 0.)];
            let tops = [at(p, l), at(q, l)];
            return Expected {
                vertices: vec![
                    vec![f1, f2, at(far[0], 0.), at(far[1], 0.)],
                    vec![c2, tops[1], ends(2)[1]],
                    vec![c1, tops[0], ends(1)[1]],
                    vec![c1, c2, tops[0], tops[1]],
                    with(vec![f1, c1], 1),
                    with(vec![f2, c2], 2),
                    vec![c1, c2, f2, f1],
                ],
                areas: vec![
                    Some(floor(q.x, &feet[..1])),
                    Some((l - b2) * rest(q.x)),
                    Some((l - p.y.abs()) * (l - b1)),
                    Some((q - p).magnitude() * (l - (b1 + b2) / 2.)),
                    None,
                    None,
                    Some(size(&ruled([c1, c2, f2, f1]))),
                ],
            };
        }
        let first = solve(0., |x| self.moved(x, a2).x - side * a1);
        let tip = at(self.moved(first, a2), 0.);
        let root = Point3::new(0., 0., b1.max(b2));
        // The deeper bevel goes on across the other wall, down to the contact there.
        let on_bent = |x: f64| b1 * (1. - side * x / a1);
        let on_straight = |y: f64| b2 * (1. - self.distance(0., y) / a2);
        let (joint, [bent, straight]) = if b1 > b2 {
            let x = side * a1 * (1. - b2 / b1);
            let wrapped = integrate(0., x, |x| (on_bent(x) - b2) * slope(x));
            (Point3::new(x, self.wall(x), b2), [wrapped, 0.])
        } else {
            let y = solve(side * 1e-3, |y| on_straight(y) - b1);
            let wrapped = integrate(0., y, |y| on_straight(y) - b1);
            (Point3::new(0., y, b1), [0., wrapped])
        };
        Expected {
            vertices: vec![
                vec![tip, at(far[0], 0.), at(far[1], 0.)],
                vec![root, if b1 > b2 { joint } else { root }, ends(2)[1]],
                vec![root, if b1 > b2 { root } else { joint }, ends(1)[1]],
                with(vec![tip, joint, if b1 > b2 { root } else { joint }], 1),
                with(vec![tip, joint, if b1 > b2 { joint } else { root }], 2),
            ],
            areas: vec![
                Some(floor(first, &[])),
                Some((l - b2) * rest(0.) + bent),
                Some((l - b1) * l + straight),
                None,
                None,
            ],
        }
    }

    fn compare(&self, result: &Shell, sizes: Sizes) -> std::result::Result<(), String> {
        let Expected { vertices, areas } = self.expected(sizes);
        if result.len() != vertices.len() || !is_manifold(result) {
            return Err(format!("{} faces, or no manifold", result.len()));
        }
        let meshes = result.triangulation(1e-5);
        let chosen: Vec<_> = (0..3).filter(|&i| sizes[i].is_some()).collect();
        for (f, face) in result.iter().enumerate() {
            for point in &vertices[f] {
                let off = face.vertex_iter().map(|v| v.point().distance(*point));
                let off = off.fold(f64::INFINITY, f64::min);
                if off > 1e-5 {
                    return Err(format!("face {f} misses {point:?} by {off}"));
                }
            }
            let mesh = meshes[f].surface().unwrap();
            if let Some(i) = f.checked_sub(3).and_then(|n| chosen.get(n)) {
                let off = mesh
                    .positions()
                    .iter()
                    .map(|&p| self.off_bevel(sizes, i, p).abs());
                let off = off.fold(0., f64::max);
                if off > 2e-5 {
                    return Err(format!("the bevel of edge {i} is off by {off}"));
                }
            }
            let measured = size(&facets(mesh));
            if let Some(expected) = areas[f].filter(|area| (area - measured).abs() > 5e-5) {
                return Err(format!("face {f}: {measured}, not {expected}"));
            }
        }
        Ok(())
    }
}

/// The root of `f` near `x`.
fn solve(mut x: f64, f: impl Fn(f64) -> f64) -> f64 {
    for _ in 0..50 {
        const H: f64 = 1e-6;
        x -= f(x) * 2. * H / (f(x + H) - f(x - H));
    }
    x
}

#[test]
fn bevels_along_a_bent_wall_keep_their_size_up_to_the_corner() {
    for corner in BENT {
        let (shell, edges) = corner.build();
        let upright = Some([0.5, 0.6]);
        for sizes in [
            [None, Some([0.2, 0.3]), Some([0.2, 0.2])],
            [None, Some([0.3, 0.2]), Some([0.3, 0.1])],
            [None, Some([0.1, 0.2]), Some([0.2, 0.3])],
            [upright, Some([0.1, 0.2]), Some([0.2, 0.1])],
            [upright, Some([0.2, 0.1]), Some([0.15, 0.15])],
        ] {
            let name = format!("{corner:?} {sizes:?}");
            for (_, result) in each_way(&shell, &edges, sizes) {
                corner
                    .compare(&result, sizes)
                    .unwrap_or_else(|e| panic!("{name}: {e}"));
            }
            // Other sizes do not pass for these.
            let result = try_chamfer_shell_edges(&shell, &chamfers(&shell, &edges, sizes), TOL);
            let result = result.unwrap();
            for i in (0..3).filter(|&i| sizes[i].is_some()) {
                for side in 0..2 {
                    let mut wrong = sizes;
                    wrong[i].as_mut().unwrap()[side] *= 1.001;
                    assert!(corner.compare(&result, wrong).is_err(), "{name} {i} {side}");
                }
            }
        }
    }
}
