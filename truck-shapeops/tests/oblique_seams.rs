//! Chamfers along chains of open shells whose side faces meet in seams oblique to the chain.

use std::f64::consts::{FRAC_PI_2, PI};
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;
use truck_topology::shell::ShellCondition;

const TOL: f64 = 0.001;

fn assert_near(value: f64, expected: f64, tol: f64) {
    assert!((value - expected).abs() <= tol, "{value} is not {expected}");
}

fn area(face: &Face, tol: f64) -> f64 {
    let mesh = Shell::from(vec![face.clone()])
        .triangulation(tol)
        .to_polygon();
    let triangles = mesh.faces().triangle_iter();
    let areas = triangles.map(|t| {
        let [a, b, c] = t.map(|v| mesh.positions()[v.pos]);
        (b - a).cross(c - a).magnitude() / 2.
    });
    areas.sum()
}

fn snapshot(shell: &Shell) -> String { serde_json::to_string(&shell.compress()).unwrap() }

/// Chamfers `wire` and checks what holds for every result: one bevel per edge and the edges that
/// each other face had, since a contact replaces each selected one.
fn chamfer(shell: &Shell, wire: &Wire, size: ChamferSize) -> Shell {
    let before = snapshot(shell);
    let result = try_chamfer_shell_along_wire(shell, wire, size, TOL).unwrap();
    assert_eq!(before, snapshot(shell));
    assert_eq!(result.shell_condition(), ShellCondition::Oriented);
    assert!(result.is_geometric_consistent());
    assert!(result.singular_vertices().is_empty());
    assert_eq!(
        result.extract_boundaries().len(),
        shell.extract_boundaries().len()
    );
    assert_eq!(result.len(), shell.len() + wire.len());
    for (old, new) in shell.iter().zip(&result) {
        assert_eq!(old.edge_iter().count(), new.edge_iter().count());
        assert_eq!(old.boundaries().len(), new.boundaries().len());
    }
    let bevels = result.iter().skip(shell.len());
    bevels.for_each(|bevel| assert_eq!(bevel.edge_iter().count(), 4));
    result
}

fn refusal(shell: &Shell, wire: &Wire, size: ChamferSize) -> Code {
    let before = snapshot(shell);
    let error = try_chamfer_shell_along_wire(shell, wire, size, TOL).unwrap_err();
    assert_eq!(before, snapshot(shell));
    error.code
}

fn assert_refused(shell: &Shell, wire: &Wire, size: ChamferSize) {
    assert_eq!(refusal(shell, wire, size), Code::BlendConstructionFailed);
}

/// The walls `y = 0` and `x = 0` above their common edge, which `joints` divide from 0 to `TOP`.
/// From each joint a seam that rises by the given slope splits the wall on one side.
struct Fold {
    joints: Vec<f64>,
    slopes: [Option<f64>; 2],
}

const TOP: f64 = 5.;
const WIDTHS: [f64; 2] = [3., 4.];

/// The walls `y = 0` and `x = 0` above their common edge, which `joints` divide from 0 to `TOP`. A
/// seam that rises by the slope given for a side and a joint splits the wall on that side there.
fn folded(joints: &[f64], slope: impl Fn(usize, usize) -> Option<f64>) -> (Shell, Wire) {
    let heights: Vec<_> = [&[0.][..], joints, &[TOP]].concat();
    let n = heights.len() - 1;
    let axis: Vec<_> = (heights.iter())
        .map(|&z| builder::vertex(Point3::new(0., 0., z)))
        .collect();
    let wire: Wire = axis
        .windows(2)
        .map(|v| builder::line(&v[0], &v[1]))
        .collect();
    let mut shell = Shell::new();
    for (side, width) in WIDTHS.into_iter().enumerate() {
        let out = [Vector3::unit_x(), Vector3::unit_y()][side] * width;
        let rise = |row: usize| match row {
            0 => Some(0.),
            row if row == n => Some(0.),
            row => slope(side, row - 1),
        };
        let rows = (0..=n).filter_map(|row| Some((row, rise(row)?)));
        let across = rows.map(|(row, rise)| {
            let end = Point3::origin() + out + (heights[row] + rise * width) * Vector3::unit_z();
            (row, builder::line(&axis[row], &builder::vertex(end)))
        });
        for pair in across.collect::<Vec<_>>().windows(2) {
            let [(from, lower), (to, upper)] = [&pair[0], &pair[1]];
            let mut boundary: Wire = wire.iter().take(*to).skip(*from).cloned().collect();
            let outer = builder::line(upper.back(), lower.back());
            boundary.extend([upper.clone(), outer, lower.inverse()]);
            let boundary = [boundary.clone(), boundary.inverse()][side].clone();
            shell.push(builder::try_attach_plane(&[boundary]).unwrap());
        }
    }
    assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
    (shell, wire)
}

impl Fold {
    fn build(&self) -> (Shell, Wire) { folded(&self.joints, |side, _| self.slopes[side]) }

    /// Asserts the exact areas of a chamfer with contacts at the distances `reach`, whose bevels
    /// meet where the seams on `side` are that far from the fold.
    fn check(&self, result: &Shell, reach: [f64; 2], side: usize) {
        let heights = |x: f64, slope: f64| -> Vec<f64> {
            let inner = self.joints.iter().map(|z| z + slope * x);
            [0.].into_iter().chain(inner).chain([TOP]).collect()
        };
        let mut faces = result.iter();
        for (side, slope) in self.slopes.into_iter().enumerate() {
            let middle = (reach[side] + WIDTHS[side]) / 2.;
            let heights = match slope {
                Some(slope) => heights(middle, slope),
                None => vec![0., TOP],
            };
            for z in heights.windows(2) {
                let expected = (z[1] - z[0]) * (WIDTHS[side] - reach[side]);
                assert_near(area(faces.next().unwrap(), TOL), expected, 1e-6);
            }
        }
        let width = reach[0].hypot(reach[1]);
        let crossings = heights(reach[side], self.slopes[side].unwrap());
        for z in crossings.windows(2) {
            assert_near(
                area(faces.next().unwrap(), TOL),
                width * (z[1] - z[0]),
                1e-6,
            );
        }
        assert!(faces.next().is_none());
    }
}

#[test]
fn bevels_meet_where_a_contact_crosses_a_seam() {
    for side in 0..2 {
        for slope in [-0.45, 0., 0.02, 0.6] {
            let mut slopes = [None; 2];
            slopes[side] = Some(slope);
            let fold = Fold {
                joints: vec![2.2],
                slopes,
            };
            let (shell, wire) = fold.build();
            let reach = [0.5, 0.8];
            let result = chamfer(&shell, &wire, ChamferSize::Chords(reach[0], reach[1]));
            fold.check(&result, reach, side);

            // Against the wire the sides change places, and the bevels follow it.
            let size = ChamferSize::Chords(reach[1], reach[0]);
            let mut result = chamfer(&shell, &wire.inverse(), size);
            let last = result.len() - 1;
            result.swap(last - 1, last);
            fold.check(&result, reach, side);
        }
    }
}

#[test]
fn an_angle_finds_the_seams_on_both_sides() {
    let angle = PI / 5.;
    for side in 0..2 {
        for slope in [-0.45, 0.6] {
            let mut slopes = [None; 2];
            slopes[side] = Some(slope);
            let fold = Fold {
                joints: vec![2.2],
                slopes,
            };
            let (shell, wire) = fold.build();
            for reference in 0..2 {
                let mut reach = [0.6 * angle.tan(); 2];
                reach[reference] = 0.6;
                let face = [0, shell.len() - 1][reference];
                let size = ChamferSize::Angle {
                    reference: shell[face].id(),
                    distance: 0.6,
                    angle: Rad(angle),
                };
                fold.check(&chamfer(&shell, &wire, size), reach, side);
                let mut result = chamfer(&shell, &wire.inverse(), size);
                let last = result.len() - 1;
                result.swap(last - 1, last);
                fold.check(&result, reach, side);
            }
        }
    }
}

/// The contact crosses each seam beside the edge after the next one.
#[test]
fn seams_may_pass_over_short_edges() {
    let slopes = [[Some(0.6), None], [None, Some(-0.45)]];
    for (side, slopes) in slopes.into_iter().enumerate() {
        let fold = Fold {
            joints: vec![2.2, 2.25, 2.35],
            slopes,
        };
        let (shell, wire) = fold.build();
        let result = chamfer(&shell, &wire, ChamferSize::Chords(0.5, 0.8));
        fold.check(&result, [0.5, 0.8], side);
    }
}

/// One joint has a single section, so seams on both sides have to meet the contacts in it.
#[test]
fn seams_on_both_sides_need_a_common_section() {
    let fold = |slopes: [f64; 2]| Fold {
        joints: vec![2.2],
        slopes: slopes.map(Some),
    };
    let reach = [0.5, 0.8];
    let size = ChamferSize::Chords(reach[0], reach[1]);
    let symmetric = fold([0.4, 0.25]);
    let (shell, wire) = symmetric.build();
    symmetric.check(&chamfer(&shell, &wire, size), reach, 0);
    for slopes in [[0.4, 0.4], [0.4, 0.], [0., -0.3], [0.4, -0.4]] {
        let (shell, wire) = fold(slopes).build();
        assert_refused(&shell, &wire, size);
        assert_refused(&shell, &wire.inverse(), size);
    }
}

/// Joints with the side of the only seam there and how much it rises.
type Seams<'a> = &'a [(f64, usize, f64)];

/// Chamfers a fold with these seams and asserts the exact area of every face and which faces meet.
fn check_order(
    seams: Seams<'_>,
    reach: [f64; 2],
    size: impl Fn(&Shell, [usize; 2]) -> ChamferSize,
) {
    let joints: Vec<_> = seams.iter().map(|seam| seam.0).collect();
    let slope = |side: usize, joint: usize| (seams[joint].1 == side).then_some(seams[joint].2);
    let (shell, wire) = folded(&joints, slope);
    // Of the rows on both sides, at a distance from the fold.
    let rows = |side: usize, x: f64| -> Vec<f64> {
        let on_side = seams.iter().filter(|seam| seam.1 == side);
        let inner = on_side.map(|(z, _, slope)| z + slope * x);
        [0.].into_iter().chain(inner).chain([TOP]).collect()
    };
    let crossings = [0, 1].map(|side| rows(side, reach[side]));
    let mut sections: Vec<_> = crossings.iter().flatten().copied().collect();
    sections.sort_by(f64::total_cmp);
    let sections = &sections[1..sections.len() - 1];
    let firsts = [0, crossings[0].len() - 1];
    for (wire, order) in [(wire.clone(), [0, 1]), (wire.inverse(), [1, 0])] {
        let result = try_chamfer_shell_along_wire(&shell, &wire, size(&shell, order), TOL).unwrap();
        assert_eq!(result.shell_condition(), ShellCondition::Oriented);
        assert!(result.is_geometric_consistent());
        assert_eq!(result.extract_boundaries().len(), 1);
        assert_eq!(result.len(), shell.len() + wire.len());
        for side in 0..2 {
            let middle = rows(side, (reach[side] + WIDTHS[side]) / 2.);
            for (row, z) in middle.windows(2).enumerate() {
                let expected = (z[1] - z[0]) * (WIDTHS[side] - reach[side]);
                assert_near(area(&result[firsts[side] + row], TOL), expected, 1e-6);
            }
        }
        let mut bevels = result.iter().skip(shell.len()).collect::<Vec<_>>();
        if order == [1, 0] {
            bevels.reverse();
        }
        for (bevel, z) in bevels.into_iter().zip(sections.windows(2)) {
            let width = reach[0].hypot(reach[1]);
            assert_near(area(bevel, TOL), width * (z[1] - z[0]), 1e-6);
            assert_eq!(bevel.edge_iter().count(), 4);
            for side in 0..2 {
                let middle = (z[0] + z[1]) / 2.;
                let row = crossings[side].iter().filter(|&&z| z < middle).count() - 1;
                let wall = &result[firsts[side] + row];
                let shared = |e: &Edge| wall.edge_iter().any(|f| f.id() == e.id());
                assert_eq!(bevel.edge_iter().filter(shared).count(), 1);
            }
        }
    }
}

const ORDERS: [Seams<'static>; 8] = [
    // In the order of the joints, in the other one, and with the sides exchanged.
    &[(2.2, 0, 0.6), (2.4, 1, 0.45)],
    &[(2.2, 0, 0.6), (2.4, 1, -0.45)],
    &[(2.2, 1, 0.6), (2.4, 0, -0.45)],
    // One seam is square to the fold.
    &[(2.2, 0, 0.), (2.4, 1, -0.45)],
    &[(2.2, 0, 0.6), (2.4, 1, 0.)],
    // One seam passes two others, and two pass two.
    &[(2.2, 0, 0.6), (2.3, 0, 0.6), (2.4, 1, -0.45), (3., 1, 0.)],
    &[
        (2.2, 0, 0.9),
        (2.3, 1, -0.45),
        (2.4, 1, -0.45),
        (2.5, 1, -0.4),
    ],
    &[(2.2, 0, 0.6), (2.3, 1, -0.5), (2.4, 0, 0.6), (2.5, 1, -0.5)],
];

#[test]
fn seams_on_different_sides_may_change_places() {
    let reach = [0.5, 0.8];
    for seams in ORDERS {
        check_order(seams, reach, |_, order| {
            ChamferSize::Chords(reach[order[0]], reach[order[1]])
        });
    }
}

#[test]
fn an_angle_finds_seams_that_change_places() {
    let angle = PI / 5.;
    for seams in ORDERS {
        for side in 0..2 {
            let mut reach = [0.6 * angle.tan(); 2];
            reach[side] = 0.6;
            check_order(seams, reach, |shell, _| ChamferSize::Angle {
                reference: shell[[0, shell.len() - 1][side]].id(),
                distance: 0.6,
                angle: Rad(angle),
            });
        }
    }
}

/// Both contacts cross a seam in one section, and no bevel fits between them.
#[test]
fn seams_of_two_joints_in_one_section_are_refused() {
    let (shell, wire) = folded(&[2.2, 2.4], |side, joint| {
        (side == joint).then_some([0.8, 0.25][side])
    });
    let size = |d0, d1| ChamferSize::Chords(d0, d1);
    assert_refused(&shell, &wire, size(0.5, 0.8));
    assert_refused(&shell, &wire.inverse(), size(0.8, 0.5));
    chamfer(&shell, &wire, size(0.4, 0.8));
}

/// A cylinder of radius [`RADIUS`] over the floor `z = 0`, which has a hole. Upright seams divide
/// the wall, and the seams of the floor turn by an angle on their way to the hole.
struct Round {
    wall: &'static [f64],
    floor: &'static [(f64, f64)],
}

impl Round {
    const HEIGHT: f64 = 3.;
    const HOLE: f64 = 0.4;

    fn at(radius: f64, angle: f64, z: f64) -> Point3 {
        Point3::new(radius * angle.cos(), radius * angle.sin(), z)
    }

    /// The angle half way from each to the next one.
    fn middles(angles: &[f64]) -> Vec<f64> {
        let next = angles.iter().skip(1).copied();
        let next = next.chain([angles[0] + 2. * PI]);
        angles.iter().zip(next).map(|(a, b)| (a + b) / 2.).collect()
    }

    fn arcs(angles: &[f64], radius: f64, z: f64) -> Wire {
        let ends = angles.iter().map(|&a| Self::at(radius, a, z));
        let ends: Vec<_> = ends.map(builder::vertex).collect();
        let middles = Self::middles(angles).into_iter().enumerate();
        let arc = |(i, middle)| {
            let back = &ends[(i + 1) % ends.len()];
            builder::circle_arc(&ends[i], back, Self::at(radius, middle, z))
        };
        middles.map(arc).collect()
    }

    /// A circle from each of the angles to the next one.
    fn circle(angles: &[f64], radius: f64, z: f64) -> Vec<Wire> {
        let halves = angles.iter().zip(Self::middles(angles));
        let halves: Vec<_> = halves.flat_map(|(&a, b)| [a, b]).collect();
        let arcs = Self::arcs(&halves, radius, z);
        let pair = |i: usize| vec![arcs[2 * i].clone(), arcs[2 * i + 1].clone()].into();
        (0..angles.len()).map(pair).collect()
    }

    fn build(&self) -> (Shell, Wire) {
        let floor: Vec<_> = self.floor.iter().map(|seam| seam.0).collect();
        let mut joints = [self.wall, &floor].concat();
        joints.sort_by(f64::total_cmp);
        joints.dedup();
        let rim = Self::arcs(&joints, RADIUS, 0.);
        let top = Self::circle(self.wall, RADIUS, Self::HEIGHT);
        let hole: Vec<_> = self.floor.iter().map(|seam| seam.0 + seam.1).collect();
        let hole = Self::circle(&hole, Self::HOLE, 0.);
        // The rim from seam `i` of a side to the next one.
        let along = |seams: &[f64], i: usize| -> Wire {
            let n = joints.len();
            let place = |angle: f64| joints.iter().position(|&a| a == angle).unwrap();
            let (from, to) = (place(seams[i]), place(seams[(i + 1) % seams.len()]));
            let count = (to + n - from - 1) % n + 1;
            (from..from + count).map(|k| rim[k % n].clone()).collect()
        };
        let up = Self::HEIGHT * Vector3::unit_z();
        let wall: Shell = builder::tsweep(&Self::arcs(self.wall, RADIUS, -up.z), 3. * up);
        let posts = (0..self.wall.len()).map(|i| {
            let foot = along(self.wall, i);
            builder::line(foot[0].front(), top[i][0].front())
        });
        let posts: Vec<_> = posts.collect();
        let mut shell = Shell::new();
        for (i, post) in posts.iter().enumerate() {
            let mut boundary = along(self.wall, i);
            boundary.push_back(posts[(i + 1) % posts.len()].clone());
            boundary.extend(top[i].inverse());
            boundary.push_back(post.inverse());
            shell.push(Face::new(vec![boundary], wall[i].oriented_surface()));
        }
        let seams = (0..floor.len()).map(|i| {
            let foot = along(&floor, i);
            builder::line(foot[0].front(), hole[i][0].front())
        });
        let seams: Vec<_> = seams.collect();
        for (i, seam) in seams.iter().enumerate() {
            let mut boundary = along(&floor, i);
            boundary.push_back(seams[(i + 1) % seams.len()].clone());
            boundary.extend(hole[i].inverse());
            boundary.push_back(seam.inverse());
            shell.push(builder::try_attach_plane(&[boundary.inverse()]).unwrap());
        }
        assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
        assert!(shell.is_geometric_consistent());
        (shell, rim)
    }

    /// Asserts the exact sections and areas of a chamfer that is `up` high on the wall and `inside`
    /// wide on the floor.
    fn check(&self, result: &Shell, up: f64, inside: f64) {
        assert_eq!(result.shell_condition(), ShellCondition::Oriented);
        assert!(result.is_geometric_consistent());
        assert_eq!(result.extract_boundaries().len(), 2);
        let radius = RADIUS - inside;
        let hole: Vec<_> = self.floor.iter().map(|seam| seam.0 + seam.1).collect();
        // The angle at which each seam of the floor crosses the contact.
        let crossing = |&(angle, turn): &(f64, f64)| {
            let (from, to) = (Self::at(RADIUS, 0., 0.), Self::at(Self::HOLE, turn, 0.));
            let (mut out, mut within) = (0., 1.);
            for _ in 0..50 {
                let middle = (out + within) / 2.;
                match (from + (to - from) * middle).to_vec().magnitude() > radius {
                    true => out = middle,
                    false => within = middle,
                }
            }
            let at = from + (to - from) * out;
            angle + at.y.atan2(at.x)
        };
        let floor: Vec<_> = self.floor.iter().map(crossing).collect();
        let mut sections = [self.wall, &floor].concat();
        sections.sort_by(f64::total_cmp);
        sections.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        let spans = |angles: &[f64]| -> Vec<f64> {
            let middles = Self::middles(angles).into_iter().zip(angles);
            middles
                .map(|(middle, angle)| 2. * (middle - angle))
                .collect()
        };
        let (walls, floors) = (self.wall.len(), floor.len());
        assert_eq!(result.len(), walls + floors + sections.len());
        for (wall, span) in result.iter().zip(spans(self.wall)) {
            assert_near(area(wall, TOL), span * RADIUS * (Self::HEIGHT - up), 5e-3);
        }
        let seam = |i: usize| {
            let (from, to) = (
                Self::at(radius, floor[i], 0.),
                Self::at(Self::HOLE, hole[i], 0.),
            );
            from.to_vec().cross(to.to_vec()).z
        };
        for (i, (outer, inner)) in spans(&floor).into_iter().zip(spans(&hole)).enumerate() {
            let arcs = radius * radius * outer - Self::HOLE * Self::HOLE * inner;
            let expected = (arcs + seam((i + 1) % floors) - seam(i)) / 2.;
            assert_near(area(&result[walls + i], TOL), expected, 5e-3);
        }
        let mut ends_of_bevels = Vec::new();
        for bevel in &result[walls + floors..] {
            let surface = bevel.surface();
            let (Some((a, b)), Some((c, d))) = surface.try_range_tuple() else {
                panic!("unbounded bevel");
            };
            for i in 0..=40 {
                let u = a + (b - a) * i as f64 / 40.;
                let mut ends = [surface.subs(u, c), surface.subs(u, d)];
                ends.sort_by(|p, q| q.z.total_cmp(&p.z));
                let angle = ends[0].y.atan2(ends[0].x);
                if i % 40 == 0 {
                    ends_of_bevels.push((angle + 1.).rem_euclid(2. * PI) - 1.);
                }
                assert!(ends[0].distance(Self::at(RADIUS, angle, up)) < 1e-6);
                assert!(ends[1].distance(Self::at(radius, angle, 0.)) < 1e-6);
            }
        }
        // Each bevel reaches from one section to the next.
        ends_of_bevels.sort_by(f64::total_cmp);
        for (angles, section) in ends_of_bevels.chunks(2).zip(&sections) {
            angles
                .iter()
                .for_each(|&angle| assert_near(angle, *section, 1e-6));
        }
    }
}

const ROUNDS: [Round; 5] = [
    // The seams change places on either side of the first edge, or of a vertex with both.
    Round {
        wall: &[0.1, 3.],
        floor: &[(0., 1.), (3.1, -1.)],
    },
    Round {
        wall: &[0., 3.],
        floor: &[(0., 0.), (2.9, 1.)],
    },
    // One seam passes two others.
    Round {
        wall: &[0.1, 3.],
        floor: &[(0., 1.), (0.05, 1.)],
    },
    Round {
        wall: &[0.05, 0.1],
        floor: &[(0., 1.), (3., 0.)],
    },
    Round {
        wall: &[0., 1.5, 3., 4.5],
        floor: &[(0.1, -1.), (1.4, 1.), (3.1, 0.), (4.6, -1.)],
    },
];

#[test]
fn seams_change_places_around_a_closed_rim() {
    let (up, inside) = (0.3_f64, 0.5_f64);
    for round in ROUNDS {
        let (shell, rim) = round.build();
        let angle = |face: usize, distance, other: f64| ChamferSize::Angle {
            reference: shell[face].id(),
            distance,
            angle: Rad(other.atan2(distance)),
        };
        for start in 0..rim.len() {
            let mut wire = rim.clone();
            wire.rotate_left(start);
            for (wire, chords) in [
                (wire.clone(), ChamferSize::Chords(up, inside)),
                (wire.inverse(), ChamferSize::Chords(inside, up)),
            ] {
                let mut sizes = vec![chords];
                if start == 0 {
                    sizes.extend([angle(1, up, inside), angle(round.wall.len(), inside, up)]);
                }
                for size in sizes {
                    let result = try_chamfer_shell_along_wire(&shell, &wire, size, TOL).unwrap();
                    round.check(&result, up, inside);
                }
            }
        }
    }
}

/// A seam that ends on the boundary at `x = end`, from `z = 4.8` on the fold to `TOP`.
#[test]
fn a_contact_past_the_end_of_a_seam_is_refused() {
    let short = |end: f64| {
        let at = |x: f64, y: f64, z: f64| builder::vertex(Point3::new(x, y, z));
        let axis = [0., 4.8, TOP].map(|z| at(0., 0., z));
        let wire: Wire = axis
            .windows(2)
            .map(|v| builder::line(&v[0], &v[1]))
            .collect();
        let tip = at(end, 0., TOP);
        let seam = builder::line(&axis[1], &tip);
        let corner = [at(3., 0., TOP), at(3., 0., 0.)];
        let lower = vec![
            wire[0].clone(),
            seam.clone(),
            builder::line(&tip, &corner[0]),
            builder::line(&corner[0], &corner[1]),
            builder::line(&corner[1], &axis[0]),
        ];
        let upper = vec![
            wire[1].clone(),
            builder::line(&axis[2], &tip),
            seam.inverse(),
        ];
        let far = [at(0., 4., 0.), at(0., 4., TOP)];
        let other = vec![
            builder::line(&axis[0], &far[0]),
            builder::line(&far[0], &far[1]),
            builder::line(&far[1], &axis[2]),
            wire[1].inverse(),
            wire[0].inverse(),
        ];
        let faces = [lower, upper, other];
        let shell: Shell = faces
            .into_iter()
            .map(|edges| builder::try_attach_plane(&[Wire::from(edges)]).unwrap())
            .collect();
        assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
        (shell, wire)
    };
    for end in [0.2, 0.49] {
        let (shell, wire) = short(end);
        assert_refused(&shell, &wire, ChamferSize::Chords(0.5, 0.5));
        assert_refused(&shell, &wire.inverse(), ChamferSize::Chords(0.5, 0.5));
    }
    let (shell, wire) = short(1.);
    let result = chamfer(&shell, &wire, ChamferSize::Chords(0.5, 0.5));
    let shared = 4.8 + 0.2 * 0.5;
    assert_near(area(&result[3], TOL), 0.5_f64.hypot(0.5) * shared, 1e-6);
    // The rest of the upper triangle.
    assert_near(area(&result[1], TOL), 0.5 * 0.1 / 2., 1e-6);
}

/// A wall with a seam in an arc from one joint to the next, which bulges by `bulge`, and half the
/// height of the face behind that seam at each `x`.
fn bulging(bulge: f64) -> (Shell, Wire, impl Fn(f64) -> f64) {
    let at = |x: f64, y: f64, z: f64| builder::vertex(Point3::new(x, y, z));
    let axis = [0., 1.5, 3.5, TOP].map(|z| at(0., 0., z));
    let wire: Wire = axis
        .windows(2)
        .map(|v| builder::line(&v[0], &v[1]))
        .collect();
    let arc = builder::circle_arc(&axis[1], &axis[2], Point3::new(bulge, 0., 2.5));
    let corner = [at(3., 0., TOP), at(3., 0., 0.)];
    let outer = vec![
        wire[0].clone(),
        arc.clone(),
        wire[2].clone(),
        builder::line(&axis[3], &corner[0]),
        builder::line(&corner[0], &corner[1]),
        builder::line(&corner[1], &axis[0]),
    ];
    let inner = vec![wire[1].clone(), arc.inverse()];
    let far = [at(0., 4., 0.), at(0., 4., TOP)];
    let mut other = vec![
        builder::line(&axis[0], &far[0]),
        builder::line(&far[0], &far[1]),
        builder::line(&far[1], &axis[3]),
    ];
    other.extend(wire.inverse());
    let faces = [outer, inner, other];
    let shell: Shell = faces
        .into_iter()
        .map(|edges| builder::try_attach_plane(&[Wire::from(edges)]).unwrap())
        .collect();
    assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
    let radius = (1. + bulge * bulge) / (2. * bulge);
    let half = move |x: f64| (radius * radius - (x + radius - bulge).powi(2)).sqrt();
    (shell, wire, half)
}

#[test]
fn one_seam_may_leave_and_reach_the_chain() {
    let size = ChamferSize::Chords(0.5, 0.3);
    for order in [[0, 1, 2], [1, 0, 2], [2, 1, 0]] {
        let (shell, wire, half) = bulging(0.8);
        let shell = order.iter().map(|&i| shell[i].clone()).collect();
        let result = chamfer(&shell, &wire, size);
        let half = half(0.5);
        let lengths = [2.5 - half, 2. * half, 2.5 - half];
        for (bevel, length) in result.iter().skip(3).zip(lengths) {
            assert_near(area(bevel, TOL), 0.5_f64.hypot(0.3) * length, 1e-6);
        }
    }
    // The contact passes the face behind the seam, or touches the seam once.
    for (bulge, code) in [
        (0.4, Code::BlendConstructionFailed),
        (0.5, Code::OutsideNeighbour),
    ] {
        let (shell, wire, _) = bulging(bulge);
        assert_eq!(refusal(&shell, &wire, size), code);
    }
}

#[test]
fn a_guide_that_stops_at_a_joint_is_refused() {
    for slope in [0., 0.6] {
        let fold = Fold {
            joints: vec![2.2],
            slopes: [Some(slope), None],
        };
        for k in 0..2 {
            let (shell, wire) = fold.build();
            let [from, to] = [wire[k].front().point(), wire[k].back().point()];
            let joint = [to, from][k];
            let curve = BSplineCurve::new(KnotVec::bezier_knot(2), vec![from, joint, to]);
            wire[k].set_curve(curve.into());
            assert_refused(&shell, &wire, ChamferSize::Chords(0.5, 0.8));
            assert_refused(&shell, &wire.inverse(), ChamferSize::Chords(0.5, 0.8));
        }
    }
}

/// Half the length of the straight walls of [`Cup`] and the radius of the round ones.
const HALF: f64 = 2.;
const RADIUS: f64 = 1.5;

/// Upright walls on two lines and two half circles, joined without a crease, and a floor
/// `z = slope·(x, y)` with a hole. The floor cuts the walls in lines and half ellipses that share
/// their tangents, but meet the seams at an angle.
struct Cup {
    slope: Vector2,
}

const HOLE: f64 = 0.4;

impl Cup {
    fn build(&self) -> (Shell, Wire) {
        let at = |x: f64, y: f64| Point3::new(x, y, 0.);
        let corners = [(1., -1.), (1., 1.), (-1., 1.), (-1., -1.)];
        let ends = corners.map(|(x, y)| builder::vertex(at(x * HALF, y * RADIUS)));
        let flat: Wire = vec![
            builder::circle_arc(&ends[0], &ends[1], at(HALF + RADIUS, 0.)),
            builder::line(&ends[1], &ends[2]),
            builder::circle_arc(&ends[2], &ends[3], at(-HALF - RADIUS, 0.)),
            builder::line(&ends[3], &ends[0]),
        ]
        .into();
        let mut shear = Matrix4::identity();
        (shear.x.z, shear.y.z) = (self.slope.x, self.slope.y);
        let rim = builder::transformed(&flat, shear);
        let top = builder::translated(&flat, 4. * Vector3::unit_z());
        let up: Vec<_> = (0..4)
            .map(|i| builder::line(rim[i].front(), top[i].front()))
            .collect();
        let mut shell: Shell = (0..4)
            .map(|i| {
                let next = &up[(i + 1) % 4];
                let boundary: Wire = vec![
                    rim[i].clone(),
                    next.clone(),
                    top[i].inverse(),
                    up[i].inverse(),
                ]
                .into();
                if i % 2 == 1 {
                    return builder::try_attach_plane(&[boundary]).unwrap();
                }
                let low = builder::translated(&flat[i], -9. * Vector3::unit_z());
                let wall: Face = builder::tsweep(&low, 18. * Vector3::unit_z());
                let surface = wall.oriented_surface();
                let tip = at([1., 0., -1.][i] * (HALF + RADIUS), 0.);
                let (u, v) = surface.search_parameter(tip, None, 100).unwrap();
                match surface.normal(u, v).x * tip.x > 0. {
                    true => Face::new(vec![boundary], surface),
                    false => Face::new(vec![boundary], surface.inverse()),
                }
            })
            .collect();
        let hole = corners.map(|(x, y)| builder::vertex(at(x * HOLE, y * HOLE)));
        let hole: Wire = (0..4)
            .map(|i| builder::line(&hole[i], &hole[(i + 1) % 4]))
            .collect();
        let hole = builder::transformed(&hole, shear);
        shell.push(builder::try_attach_plane(&[rim.inverse(), hole]).unwrap());
        assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
        assert!(shell.is_geometric_consistent());
        assert_eq!(shell.extract_boundaries().len(), 2);
        (shell, rim)
    }

    /// The rim, where each unit of `u` from 0 to 4 is one wall.
    fn rim(&self, u: f64) -> Point3 {
        let (wall, s) = (u.div_euclid(1.).rem_euclid(4.) as usize, u.rem_euclid(1.));
        let (sin, cos) = (PI * (s - 0.5)).sin_cos();
        let (x, y) = match wall {
            0 => (HALF + RADIUS * cos, RADIUS * sin),
            1 => (HALF * (1. - 2. * s), RADIUS),
            2 => (-HALF - RADIUS * cos, -RADIUS * sin),
            _ => (HALF * (2. * s - 1.), -RADIUS),
        };
        Point3::new(x, y, self.slope.dot(Vector2::new(x, y)))
    }

    /// The parameter of the point of the rim nearest to `point`. The tangent is continuous, so the
    /// normal section there holds `point`.
    fn foot(&self, point: Point3) -> f64 {
        let distance = |u: f64| self.rim(u).distance2(point);
        let near = (0..2048).map(|i| i as f64 / 512.);
        let near = near
            .min_by(|&a, &b| distance(a).total_cmp(&distance(b)))
            .unwrap();
        let slope = |u: f64| {
            let h = 1e-4;
            (self.rim(u + h) - self.rim(u - h)).dot(self.rim(u) - point)
        };
        let (mut lo, mut hi) = (near - 1. / 512., near + 1. / 512.);
        assert!(slope(lo) < 0. && slope(hi) > 0.);
        for _ in 0..50 {
            let middle = (lo + hi) / 2.;
            if slope(middle) < 0. {
                lo = middle;
            } else {
                hi = middle;
            }
        }
        lo
    }

    /// The outward normal of the wall through `point`, which is asserted to be there.
    fn wall_normal(&self, wall: usize, point: Point3) -> Vector3 {
        let normal = match wall {
            1 => Vector3::unit_y(),
            3 => -Vector3::unit_y(),
            _ => {
                let center = [HALF, 0., -HALF][wall];
                assert!((point.x - center) * center >= -1e-6, "{point:?}");
                let radial = Vector3::new(point.x - center, point.y, 0.);
                assert_near(radial.magnitude(), RADIUS, 1e-5);
                return radial.normalize();
            }
        };
        assert!(point.x.abs() <= HALF + 1e-6, "{point:?}");
        assert_near(point.to_vec().dot(normal), RADIUS, 1e-5);
        normal
    }

    /// Asserts that every ruling lies in one normal section of the rim, between the walls and the
    /// floor. Gives the ends of each, the one on the wall first, with the wall and the rim there.
    fn rulings(&self, result: &Shell) -> Vec<([Point3; 2], usize, f64)> {
        let mut rulings = Vec::new();
        for (k, bevel) in result.iter().skip(5).enumerate() {
            let on = |face: &Face| {
                let shared = |e: &Edge| face.edge_iter().any(|f| f.id() == e.id());
                let edge = bevel.edge_iter().find(shared).unwrap();
                let curve = edge.curve();
                let (a, b) = curve.range_tuple();
                let points = (0..=60).map(|i| curve.subs(a + (b - a) * i as f64 / 60.));
                points.collect::<Vec<_>>()
            };
            let surface = bevel.surface();
            let (Some((a, b)), Some((c, d))) = surface.try_range_tuple() else {
                panic!("unbounded bevel");
            };
            for wall in on(&result[k]) {
                let (u, v) = surface.search_nearest_parameter(wall, None, 100).unwrap();
                assert!((a - 1e-9..=b + 1e-9).contains(&u));
                let floor = surface.subs(u, if (v - c).abs() < (d - v).abs() { d } else { c });
                let ends = [wall, floor];
                assert_near(
                    floor.z,
                    self.slope.dot(Vector2::new(floor.x, floor.y)),
                    1e-5,
                );
                let feet = ends.map(|point| self.foot(point));
                assert!(self.rim(feet[0]).distance(self.rim(feet[1])) < 1e-4);
                rulings.push((ends, k, feet[0]));
            }
        }
        rulings
    }

    /// The floor inside a parallel curve at `distance`: Steiner's formula for a convex outline.
    fn floor_area(&self, distance: f64) -> f64 {
        const STEPS: usize = 40_000;
        let points = (0..=STEPS).map(|i| self.rim(4. * i as f64 / STEPS as f64));
        let points: Vec<_> = points.collect();
        let perimeter: f64 = points.windows(2).map(|p| p[0].distance(p[1])).sum();
        let stretch = (1. + self.slope.magnitude2()).sqrt();
        let whole = 4. * HALF * RADIUS + PI * RADIUS * RADIUS - 4. * HOLE * HOLE;
        whole * stretch - perimeter * distance + PI * distance * distance
    }
}

const SLOPES: [Vector2; 3] = [
    Vector2::new(0.5, 0.),
    Vector2::new(-0.35, 0.3),
    Vector2::new(0., 0.4),
];

#[test]
fn chords_of_a_slanted_cup_are_measured_in_normal_sections() {
    for slope in SLOPES {
        let cup = Cup { slope };
        let (shell, rim) = cup.build();
        for wire in [rim.clone(), rim.inverse()] {
            let along = wire[0].id() == rim[0].id();
            let size = match along {
                true => ChamferSize::Chords(0.5, 0.3),
                false => ChamferSize::Chords(0.3, 0.5),
            };
            let mut result = chamfer(&shell, &wire, size);
            if !along {
                result[5..].reverse();
            }
            for ([wall, floor], k, foot) in cup.rulings(&result) {
                cup.wall_normal(k, wall);
                assert_near(wall.distance(cup.rim(foot)), 0.5, 1e-5);
                assert_near(floor.distance(cup.rim(foot)), 0.3, 1e-5);
            }
            assert_near(area(&result[4], 1e-5), cup.floor_area(0.3), 1e-3);
        }
    }
}

#[test]
fn angles_of_a_slanted_cup_are_measured_at_the_reference() {
    let radians = PI / 5.;
    for slope in SLOPES {
        let cup = Cup { slope };
        let (shell, rim) = cup.build();
        for reference in [1, 2, 4] {
            let size = ChamferSize::Angle {
                reference: shell[reference].id(),
                distance: 0.4,
                angle: Rad(radians),
            };
            let on_floor = reference == 4;
            for ([wall, floor], k, foot) in cup.rulings(&chamfer(&shell, &rim, size)) {
                let normal = cup.wall_normal(k, wall);
                let edge = cup.rim(foot);
                let (from, to) = match on_floor {
                    true => (floor, wall),
                    false => (wall, floor),
                };
                assert_near(from.distance(edge), 0.4, 1e-5);
                let tangent = cup.rim(foot + 1e-5) - cup.rim(foot - 1e-5);
                let along = match on_floor {
                    true => edge - floor,
                    false => normal.cross(tangent),
                };
                let along = along * along.dot(edge - from).signum();
                assert_near(along.angle(to - from).0, radians, 1e-4);
            }
        }
    }
}

/// A floor `z = 0` with the wall `y = 0` on one half of its edge, the x axis, and the wall
/// `y = twist·z·(x - lean·z)` on the other. The walls cross in the plane `y = 0` on the line
/// `x = lean·z`. They are tangent only on the axis.
fn creased(twist: f64, lean: f64) -> (Shell, Wire) {
    const HEIGHT: f64 = 2.;
    let height = |x: f64, z: f64| Point3::new(x, twist * z * (x - lean * z), z);
    let [far, foot, near] = [-3., 0., 3.].map(|x| builder::vertex(Point3::new(x, 0., 0.)));
    let tip = builder::vertex(height(lean * HEIGHT, HEIGHT));
    let left = builder::vertex(Point3::new(-3., 0., HEIGHT));
    let right = builder::vertex(height(3., HEIGHT));
    // The poles of the wall in z for one x.
    let row = |x: f64| {
        let middle = Point3::new(x, twist * x * HEIGHT / 2., HEIGHT / 2.);
        vec![height(x, 0.), middle, height(x, HEIGHT)]
    };
    let start = f64::min(0., lean * HEIGHT);
    let knots = (KnotVec::bezier_knot(1), KnotVec::bezier_knot(2));
    let wall = BSplineSurface::new(knots, vec![row(start), row(3.)]);
    let wire: Wire = vec![builder::line(&far, &foot), builder::line(&foot, &near)].into();
    let crease = builder::line(&foot, &tip);
    let straight: Wire = vec![
        wire[0].inverse(),
        builder::line(&far, &left),
        builder::line(&left, &tip),
        crease.inverse(),
    ]
    .into();
    let twisted: Wire = vec![
        wire[1].inverse(),
        crease,
        builder::line(&tip, &right),
        builder::bezier(&right, &near, vec![row(3.)[1]]),
    ]
    .into();
    let back = [3., -3.].map(|x| builder::vertex(Point3::new(x, 4., 0.)));
    let floor: Wire = vec![
        wire[0].clone(),
        wire[1].clone(),
        builder::line(&near, &back[0]),
        builder::line(&back[0], &back[1]),
        builder::line(&back[1], &far),
    ]
    .into();
    let wall: Surface = wall.into();
    let facing = wall.normal(0.5, 0.);
    let wall = if facing.y > 0. { wall } else { wall.inverse() };
    let shell: Shell = vec![
        builder::try_attach_plane(&[floor]).unwrap(),
        builder::try_attach_plane(&[straight]).unwrap(),
        Face::new(vec![twisted], wall),
    ]
    .into();
    assert_eq!(shell.shell_condition(), ShellCondition::Oriented);
    assert!(shell.is_geometric_consistent());
    (shell, wire)
}

#[test]
fn a_crease_between_the_walls_continues_across_the_chamfer() {
    let (size, twist) = (0.5, 0.3);
    for lean in [-0.7, -0.05, 0., 0.05, 0.7] {
        let (shell, wire) = creased(twist, lean);
        let result = chamfer(&shell, &wire, ChamferSize::Chords(size, size));
        // The first bevel is flat and ends in the section where the crease is `size` high.
        let x = lean * size;
        assert_near(area(&result[3], TOL), size.hypot(size) * (3. + x), 1e-6);
        let shared = result[3]
            .edge_iter()
            .find(|e| result[4].edge_iter().any(|f| f.id() == e.id()))
            .unwrap();
        let mut ends = [shared.front().point(), shared.back().point()];
        ends.sort_by(|p, q| p.z.total_cmp(&q.z));
        assert!(ends[0].distance(Point3::new(x, size, 0.)) < 1e-6);
        assert!(ends[1].distance(Point3::new(x, 0., size)) < 1e-6);
        // There the contact on the twisted wall runs along (1, twist·size, 0).
        let normal = |face: &Face| {
            let surface = face.oriented_surface();
            let uv = surface.search_nearest_parameter(ends[1], None, 100);
            let (u, v) = uv.unwrap();
            surface.normal(u, v)
        };
        let expected = Vector3::new(-twist * size, 1., 1.).normalize();
        assert!((normal(&result[3]) - Vector3::new(0., 1., 1.).normalize()).magnitude() < 1e-6);
        assert!((normal(&result[4]) - expected).magnitude() < 1e-3);
        // Each ruling of the second bevel stays in a plane normal to the axis.
        let contact = result[4]
            .edge_iter()
            .find(|e| result[2].edge_iter().any(|f| f.id() == e.id()))
            .unwrap()
            .curve();
        let (a, b) = contact.range_tuple();
        for i in 0..=40 {
            let p = contact.subs(a + (b - a) * i as f64 / 40.);
            assert_near(p.y.hypot(p.z), size, 1e-6);
            assert_near(p.y, twist * p.z * (p.x - lean * p.z), 1e-6);
        }
    }
}

/// The same shells with rounds, whose edges need no common section.
#[test]
fn rounds_cross_the_same_seams() {
    let radius = 0.5;
    for slope in [-0.45, 0.6] {
        let fold = Fold {
            joints: vec![2.2],
            slopes: [Some(slope), None],
        };
        let (shell, wire) = fold.build();
        let round = try_fillet_shell_along_wire(&shell, &wire, radius, TOL).unwrap();
        assert!(round.is_geometric_consistent());
        let total: f64 = round.iter().map(|face| area(face, 1e-5)).sum();
        let flat = TOP * (WIDTHS[0] + WIDTHS[1] - 2. * radius);
        assert_near(total, flat + TOP * radius * FRAC_PI_2, 1e-3);
    }
}
