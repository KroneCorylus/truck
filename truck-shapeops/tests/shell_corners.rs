//! Chamfers on shells of three faces around one corner, with a free boundary.
//!
//! The expected faces are polygons worked out from the sizes alone: contacts run parallel to their
//! edges, and the corner follows from where they cross.

#[path = "common/shell_corner.rs"]
mod shell_corner;

use shell_corner::*;
use truck_base::diagnostics::Code;
use truck_meshalgo::prelude::*;
use truck_modeling::*;
use truck_shapeops::fillet::*;

/// Faces 0, 1 and 2, then the bevels of edges 0 to 2, then the corner face.
type Outlines = Vec<Vec<Place>>;

impl Corner {
    /// The setbacks of edge `i` as coordinates of its contacts along the other two edges, `i + 1`
    /// and `i + 2`. On a re-entrant face they lie beyond the corner.
    fn contacts(&self, sizes: Sizes, i: usize) -> [f64; 2] {
        // The edges `i` and `i + 1` lie on face `i + 2`, and the other way round.
        let [near, far] = sizes[i].unwrap();
        [(1, far), (2, near)].map(|(step, setback)| {
            let sine = self.axis(i).cross(self.axis((i + step) % 3)).magnitude();
            let outside = (i + 3 - step).is_multiple_of(3) && self.reentrant;
            setback / if outside { -sine } else { sine }
        })
    }

    /// Both edges on face `f` are chamfered, the third is not.
    fn two(&self, sizes: Sizes, f: usize) -> Outlines {
        let l = LENGTH;
        let (j, k) = ((f + 1) % 3, (f + 2) % 3);
        // Bevel `j` reaches `cj` along edge `k` and `hj` along the third edge, and so on.
        let [cj, hj] = self.contacts(sizes, j);
        let [hk, ck] = self.contacts(sizes, k);
        // The deeper bevel takes the third edge. The shallower one starts where its contact crosses
        // the plane of that bevel.
        let (deep, shallow) = if hj > hk { (j, k) } else { (k, j) };
        let [cd, hd, cs, hs] = if deep == j {
            [cj, hj, ck, hk]
        } else {
            [ck, hk, cj, hj]
        };
        let tip = place(&[(deep, cs), (shallow, cd)]);
        let root = place(&[(f, hd)]);
        let joint = place(&[(shallow, cd * (1. - hs / hd)), (f, hs)]);
        let far = |edge: usize, along: usize, c: f64| place(&[(edge, l), (along, c)]);
        let mut faces = vec![Vec::new(); 3];
        faces[f] = self.outline(f);
        let n = faces[f].len();
        faces[f][0] = tip;
        faces[f][1] = far(j, k, cj);
        faces[f][n - 1] = far(k, j, ck);
        let top = far(f, f, l);
        // A face has the number of the edge opposite to it.
        faces[shallow] = vec![root, far(deep, f, hd), far(deep, f, l), top];
        faces[deep] = vec![root, joint, far(shallow, f, hs), far(shallow, f, l), top];
        let bevels = [
            vec![tip, far(deep, shallow, cd), far(deep, f, hd), root, joint],
            vec![tip, far(shallow, deep, cs), far(shallow, f, hs), joint],
        ];
        let [first, second] = bevels;
        faces.extend(if deep < shallow {
            [first, second]
        } else {
            [second, first]
        });
        faces
    }

    /// The contact of edge `i` on face `f`, at the distance `t` along the edge.
    fn contact(&self, sizes: Sizes, i: usize, f: usize, t: f64) -> Place {
        let along = 3 - i - f;
        place(&[
            (i, t),
            (along, self.contacts(sizes, i)[(along + 2 - i) % 3]),
        ])
    }

    /// Where the two contacts on face `f` cross.
    fn crossing(&self, sizes: Sizes, f: usize) -> Place {
        let (a, b) = ((f + 1) % 3, (f + 2) % 3);
        let [on_b, on_a] = [(a, b), (b, a)].map(|(i, j)| self.contact(sizes, i, f, 0.)[j]);
        place(&[(a, on_a), (b, on_b)])
    }

    /// Length along edge `i` from the corner to the normal section through `place`.
    fn depth(&self, i: usize, place: Place) -> f64 { self.point(place).to_vec().dot(self.axis(i)) }

    /// The contact of edge `i` on the face opposite to edge `pivot`, in the normal section of edge
    /// `i` where it crosses the contact of the pivot.
    fn foot(&self, sizes: Sizes, i: usize, pivot: usize) -> Place {
        let depth = self.depth(i, self.crossing(sizes, 3 - i - pivot));
        let start = self.contact(sizes, i, pivot, 0.);
        self.contact(sizes, i, pivot, depth - self.depth(i, start))
    }

    /// The edge whose bevel keeps its width, or none if a triangle closes the corner.
    fn pivot(&self, sizes: Sizes) -> Option<usize> {
        if self.reentrant {
            return Some(0);
        }
        let others = |p: usize| [((p + 1) % 3, (p + 2) % 3), ((p + 2) % 3, (p + 1) % 3)];
        let reaches = |p: &usize| {
            others(*p).iter().all(|&(i, j)| {
                let [far, near] = [j, *p].map(|f| self.depth(i, self.crossing(sizes, f)));
                far > near - TOLERANCE
            })
        };
        let is_small = |p: usize| {
            let feet = others(p).map(|(i, _)| self.point(self.foot(sizes, i, p)));
            let tips = others(p).map(|(i, _)| self.point(self.crossing(sizes, i)));
            let across = [0, 1].map(|i| feet[i].distance(tips[i]));
            feet[0].distance(feet[1]) < 0.3 * across[0].max(across[1])
        };
        let reaching: Vec<_> = (0..3).filter(reaches).collect();
        if reaching.iter().any(|&p| is_small(p)) {
            return None;
        }
        assert_eq!(reaching.len(), 1, "one bevel reaches furthest");
        Some(reaching[0])
    }

    /// All three edges are chamfered. The bevel of `pivot` keeps its width, and without one a
    /// triangle closes the corner.
    fn three(&self, sizes: Sizes, pivot: Option<usize>) -> Outlines {
        // Where the bevel of edge `i` ends on face `f`.
        let end = |i: usize, f: usize| match pivot {
            Some(p) if p == f => self.foot(sizes, i, p),
            _ => self.crossing(sizes, f),
        };
        let far = |i: usize, f: usize| self.contact(sizes, i, f, LENGTH);
        let face = |f: usize| {
            let (a, b) = ((f + 1) % 3, (f + 2) % 3);
            let mut outline = self.outline(f);
            let n = outline.len();
            outline[0] = end(a, f);
            outline[1] = far(a, f);
            outline[n - 1] = far(b, f);
            if pivot == Some(f) {
                outline.push(end(b, f));
            }
            outline
        };
        let bevel = |i: usize| {
            let (f, g) = ((i + 1) % 3, (i + 2) % 3);
            vec![end(i, f), far(i, f), far(i, g), end(i, g)]
        };
        let mut faces: Outlines = [0, 1, 2].map(face).to_vec();
        faces.extend([0, 1, 2].map(bevel));
        faces.push(match pivot {
            Some(p) => {
                let (a, b) = ((p + 1) % 3, (p + 2) % 3);
                let [on_b, on_a] = [b, a].map(|f| self.crossing(sizes, f));
                vec![on_b, on_a, end(b, p), end(a, p)]
            }
            None => [0, 1, 2].map(|f| self.crossing(sizes, f)).to_vec(),
        });
        faces
    }

    /// The triangles of an outline. Four corners out of plane span a bilinear face.
    fn triangles(&self, outline: &[Place]) -> Vec<[Point3; 3]> {
        let points: Vec<_> = outline.iter().map(|&place| self.point(place)).collect();
        match points[..] {
            [a, b, c, d] => ruled([a, b, c, d]),
            _ => {
                let fan = (1..points.len() - 1).map(|i| [points[0], points[i], points[i + 1]]);
                fan.collect()
            }
        }
    }

    /// The far end of all three edges. The planes at the ends of the shell pass through it, so a
    /// volume seen from there does not change with what is cut off at those ends.
    fn apex(&self) -> Point3 { self.point([LENGTH; 3]) }

    /// Whether `result` is exactly the `expected` shell, which faces the way of [`Self::build`]
    /// unless it is `inverted`.
    fn compare(
        &self,
        result: &Shell,
        expected: &Outlines,
        inverted: bool,
    ) -> std::result::Result<(), String> {
        if result.len() != expected.len() {
            return Err(format!("{} faces, not {}", result.len(), expected.len()));
        }
        if !is_manifold(result) {
            return Err("no consistent oriented manifold with one boundary".into());
        }
        let normals = [0, 1, 2].map(|f| area(&self.triangles(&self.outline(f))).normalize());
        let meshes = result.triangulation(1e-5);
        for (i, outline) in expected.iter().enumerate() {
            for &place in outline {
                let point = self.point(place);
                let mut vertices = result[i].vertex_iter();
                if !vertices.any(|v| v.point().distance(point) < 2e-6) {
                    return Err(format!("face {i} misses the corner {point:?}"));
                }
            }
            let mut triangles = self.triangles(outline);
            // New faces look the same way as those around them.
            let around: Vector3 = match i {
                0..3 => normals[i],
                _ => normals.iter().sum(),
            };
            if area(&triangles).dot(around) < 0. {
                triangles.iter_mut().for_each(|triangle| triangle.reverse());
            }
            let mesh = meshes[i].surface().expect("a mesh of every face");
            let measured = facets(mesh);
            let sign = if inverted { -1. } else { 1. };
            // The fan of a flat outline can turn back at a re-entrant corner.
            let covered = match outline.len() {
                4 => size(&triangles),
                _ => area(&triangles).magnitude(),
            };
            let pairs = [
                (size(&measured), covered, "area"),
                (
                    sign * self.volume(&measured),
                    self.volume(&triangles),
                    "volume",
                ),
            ];
            for (measured, expected, what) in pairs {
                if (measured - expected).abs() > 1e-5 {
                    return Err(format!("face {i}: {what} {measured}, not {expected}"));
                }
            }
        }
        Ok(())
    }

    fn volume(&self, triangles: &[[Point3; 3]]) -> f64 {
        let part = |t: &[Point3; 3]| area(&[*t]).dot(t[0] - self.apex()) / 3.;
        triangles.iter().map(part).sum()
    }
}

fn check(corner: Corner, sizes: Sizes, expected: &Outlines) {
    let (shell, edges) = corner.build();
    for (inverted, result) in each_way(&shell, &edges, sizes) {
        let compared = corner.compare(&result, expected, inverted);
        compared.unwrap_or_else(|e| panic!("{corner:?} {sizes:?} {inverted}: {e}"));
    }
}

#[test]
fn two_bevels_meet_in_a_miter() {
    for corner in corners(false) {
        for f in 0..3 {
            for [first, second] in [
                [[0.3, 0.3], [0.3, 0.3]],
                [[0.2, 0.5], [0.3, 0.1]],
                [[0.4, 0.1], [0.2, 0.6]],
            ] {
                let mut sizes = [None; 3];
                sizes[(f + 1) % 3] = Some(first);
                sizes[(f + 2) % 3] = Some(second);
                check(corner, sizes, &corner.two(sizes, f));
            }
        }
    }
}

#[test]
fn two_bevels_meet_round_the_outside_of_a_corner() {
    for corner in corners(true) {
        for [first, second] in [
            [[0.3, 0.3], [0.3, 0.3]],
            [[0.2, 0.5], [0.3, 0.1]],
            [[0.4, 0.1], [0.2, 0.6]],
        ] {
            let sizes = [None, Some(first), Some(second)];
            check(corner, sizes, &corner.two(sizes, 0));
        }
    }
}

/// On a square corner. An oblique one turns the sections, so its edges differ in reach.
#[test]
fn three_bevels_of_similar_sizes_meet_in_a_triangle() {
    for corner in corners(false) {
        for sizes in [[[0.3, 0.3]; 3], [[0.3, 0.3], [0.33, 0.3], [0.3, 0.32]]] {
            let sizes = sizes.map(Some);
            let pivot = if corner.axes == SQUARE { None } else { Some(1) };
            assert_eq!(corner.pivot(sizes), pivot);
            check(corner, sizes, &corner.three(sizes, pivot));
        }
    }
}

#[test]
fn the_widest_of_three_bevels_keeps_its_width() {
    for corner in corners(false) {
        for pivot in 0..3 {
            let mut sizes = [Some([0.1, 0.15]); 3];
            sizes[pivot] = Some([0.5, 0.4]);
            assert_eq!(corner.pivot(sizes), Some(pivot));
            check(corner, sizes, &corner.three(sizes, Some(pivot)));
        }
    }
}

#[test]
fn a_bevel_that_bends_the_other_way_keeps_its_width() {
    for corner in corners(true) {
        for sizes in [
            [[0.3, 0.3]; 3],
            [[0.1, 0.1], [0.4, 0.3], [0.2, 0.5]],
            [[0.6, 0.4], [0.1, 0.2], [0.3, 0.1]],
        ] {
            let sizes = sizes.map(Some);
            check(corner, sizes, &corner.three(sizes, Some(0)));
        }
    }
}

/// The corner that solids get, on the three faces of a box around one vertex.
#[test]
fn shells_get_the_corners_of_solids() {
    let corner = corners(false)[0];
    for (sizes, pivot) in [
        ([[0.3, 0.3]; 3], None),
        ([[0.1, 0.1], [0.4, 0.4], [0.2, 0.2]], Some(1)),
    ] {
        let sizes = sizes.map(Some);
        let origin = builder::vertex(Point3::origin());
        let edge = builder::tsweep(&origin, LENGTH * Vector3::unit_x());
        let face = builder::tsweep(&edge, LENGTH * Vector3::unit_y());
        let solid = builder::tsweep(&face, LENGTH * Vector3::unit_z());
        let request: Vec<_> = (0..3)
            .map(|i| {
                let end = corner.point(place(&[(i, LENGTH)]));
                let ends = [Point3::origin(), end];
                let on = |v: &Vertex| ends.iter().any(|p| v.point().near(p));
                let mut edges = solid.edge_iter();
                let edge = edges.find(|e| on(e.front()) && on(e.back())).unwrap();
                (edge.id(), [sizes[i].unwrap()[0]; 2])
            })
            .collect();
        let solid = try_chamfer_solid_edges_with_distances(&solid, &request, &[], TOL).unwrap();
        let expected = corner.three(sizes, pivot);
        let patch = solid.generated_faces.last().unwrap();
        assert_eq!(patch.vertex_iter().count(), expected[6].len());
        for &place in &expected[6] {
            let point = corner.point(place);
            assert!(
                patch.vertex_iter().any(|v| v.point().near(&point)),
                "{place:?}"
            );
        }
        check(corner, sizes, &expected);
    }
}

/// An angle on either side gives the corner of the lengths that belong to it.
#[test]
fn angles_give_the_corner_of_their_lengths() {
    for reentrant in [false, true] {
        let corner = corners(reentrant)[0];
        let (shell, edges) = corner.build();
        // Edge, reference face, length and tangent of the angle.
        let angles = [(0, 1, 0.1, 0.5), (1, 0, 0.4, 0.75), (2, 1, 0.2, 1.25)];
        let request = angles.map(|(i, face, distance, tangent)| {
            let size = ChamferSize::Angle {
                reference: shell[face].id(),
                distance,
                angle: Rad(f64::atan(tangent)),
            };
            (edges[i].clone(), size)
        });
        let sizes = angles.map(|(i, face, distance, tangent)| {
            let mut setbacks = [distance * tangent; 2];
            setbacks[(face + 2 - i) % 3] = distance;
            Some(setbacks)
        });
        let result = try_chamfer_shell_edges(&shell, &request, TOL).unwrap();
        let pivot = if reentrant { 0 } else { 1 };
        corner
            .compare(&result, &corner.three(sizes, Some(pivot)), false)
            .unwrap();
    }
}

/// The comparison of these tests refuses results that are only a little off.
#[test]
fn wrong_corners_do_not_compare() {
    let refuses = |corner: Corner, sizes: Sizes, wrong: &Outlines| {
        let (shell, edges) = corner.build();
        let result =
            try_chamfer_shell_edges(&shell, &chamfers(&shell, &edges, sizes), TOL).unwrap();
        assert!(corner.compare(&result, wrong, false).is_err());
        result
    };
    for corner in corners(false) {
        let sizes = [None, Some([0.3, 0.3]), Some([0.3, 0.2])];
        let larger = [None, Some([0.3, 0.3001]), Some([0.3, 0.2])];
        let result = refuses(corner, sizes, &corner.two(larger, 0));
        corner
            .compare(&result, &corner.two(sizes, 0), false)
            .unwrap();
        assert!(
            corner
                .compare(&result, &corner.two(sizes, 0), true)
                .is_err(),
            "inside out"
        );
        let sizes = [[0.1, 0.1], [0.5, 0.5], [0.1, 0.1]].map(Some);
        for pivot in [None, Some(0), Some(2)] {
            refuses(corner, sizes, &corner.three(sizes, pivot));
        }
    }
}

fn refusal(shell: &Shell, request: &[(Edge, ChamferSize)]) -> (Code, &'static str) {
    let error = try_chamfer_shell_edges(shell, request, TOL).unwrap_err();
    assert_eq!(error.operation, "chamfer_shell_edges");
    (error.code, error.stage)
}

/// Two bevels of the same reach give two different corners, and nothing prefers one.
#[test]
fn a_tie_between_two_bevels_is_refused() {
    for corner in &corners(false)[..2] {
        let (shell, edges) = corner.build();
        let sizes = |first: f64| [[first; 2], [0.4; 2], [0.1; 2]].map(Some);
        for tie in [0.4, 0.4 + 0.5 * TOL] {
            let tie = chamfers(&shell, &edges, sizes(tie));
            assert_eq!(
                refusal(&shell, &tie),
                (Code::UnsupportedGeometry, "select_corner")
            );
        }
        for (first, pivot) in [(0.41, 0), (0.39, 1)] {
            let sizes = sizes(first);
            check(*corner, sizes, &corner.three(sizes, Some(pivot)));
        }
    }
}

#[test]
fn unsupported_selections_are_refused() {
    let corner = corners(true)[0];
    let (shell, edges) = corner.build();
    let chords = |i: usize, d: f64| (edges[i].clone(), ChamferSize::Chords(d, d));
    assert_eq!(
        refusal(&shell, &[]),
        (Code::EmptySelection, "validate_input")
    );
    let twice = [chords(0, 0.1), chords(1, 0.1), chords(0, 0.1)];
    assert_eq!(
        refusal(&shell, &twice),
        (Code::DuplicateSelection, "validate_input")
    );
    let none = [chords(0, 0.1), chords(1, 0.)];
    assert_eq!(
        refusal(&shell, &none),
        (Code::InvalidParameter, "validate_input")
    );
    let (_, others) = corner.build();
    let other = [(others[0].clone(), ChamferSize::Chords(0.1, 0.1))];
    assert_eq!(
        refusal(&shell, &other),
        (Code::UnknownEdge, "validate_input")
    );
    // The edges bend opposite ways, and nothing joins them without the third.
    let opposite = [chords(0, 0.1), chords(1, 0.1)];
    assert_eq!(
        refusal(&shell, &opposite),
        (Code::UnsupportedGeometry, "validate_corner")
    );
    let boundary = shell[1]
        .edge_iter()
        .find(|e| edges.iter().all(|k| k.id() != e.id()))
        .unwrap();
    let free = [(boundary, ChamferSize::Chords(0.1, 0.1))];
    assert_eq!(
        refusal(&shell, &free),
        (Code::UnsupportedTopology, "validate_corner")
    );
    let wide = [chords(1, LENGTH + 0.1), chords(2, 0.1)];
    assert_eq!(refusal(&shell, &wide).0, Code::OutsideNeighbour);
}

#[test]
fn holes_beside_the_bevels_are_kept() {
    let corner = corners(false)[0];
    let (shell, edges) = corner.build();
    for f in 0..3 {
        let at = |a: f64, b: f64| {
            builder::vertex(corner.point(place(&[((f + 1) % 3, a), ((f + 2) % 3, b)])))
        };
        // Clockwise, as the outline runs the other way round.
        let corners = [at(0.8, 0.8), at(0.8, 1.2), at(1.2, 1.2), at(1.2, 0.8)];
        let hole: Wire = (0..4)
            .map(|i| builder::line(&corners[i], &corners[(i + 1) % 4]))
            .collect();
        let mut drilled = shell.clone();
        drilled[f].add_boundary(hole.clone());
        assert!(drilled.is_geometric_consistent());
        let blend = |shell: &Shell, size: f64| {
            let request = chamfers(shell, &edges, [Some([0.1, size]); 3]);
            try_chamfer_shell_edges(shell, &request, TOL)
        };
        let [plain, kept] = [&shell, &drilled].map(|shell| blend(shell, 0.3).unwrap());
        let boundaries = kept[f].boundaries();
        assert_eq!(boundaries.len(), 2);
        let ids = |wire: &Wire| {
            wire.iter()
                .map(|e| (e.id(), e.orientation()))
                .collect::<Vec<_>>()
        };
        assert_eq!(ids(&boundaries[1]), ids(&hole));
        assert_eq!(kept.extract_boundaries().len(), 2);
        let [plain, kept] = [plain, kept].map(|shell| face_areas(&shell));
        for (i, (plain, kept)) in plain.iter().zip(&kept).enumerate() {
            let missing = if i == f { 0.16 } else { 0. };
            assert!(
                (plain - kept - missing).abs() < 1e-9,
                "{f} {i}: {plain} {kept}"
            );
        }
        blend(&shell, 1.).unwrap();
        assert_eq!(
            blend(&drilled, 1.).unwrap_err().code,
            Code::OutsideNeighbour
        );
    }
}

/// One edge alone ends the same way as a wire of one edge, where both contacts reach the third face.
#[test]
fn a_single_edge_gives_the_bevel_of_its_wire() {
    for corner in [corners(false), corners(true)].concat() {
        let (shell, edges) = corner.build();
        for i in 0..3 {
            let mut sizes = [None; 3];
            sizes[i] = Some([0.2, 0.3]);
            let request = chamfers(&shell, &edges, sizes);
            let (edge, chords) = request[0].clone();
            if corner.reentrant && i > 0 {
                let refused = (Code::OutsideNeighbour, "trim_corner");
                assert_eq!(refusal(&shell, &request), refused);
                continue;
            }
            let single = try_chamfer_shell_edges(&shell, &request, TOL).unwrap();
            let along = try_chamfer_shell_along_wire(&shell, &wire![edge], chords, TOL).unwrap();
            let name = format!("{corner:?} {i}");
            assert_eq!(single.len(), along.len(), "{name}");
            for (a, b) in face_areas(&single).iter().zip(face_areas(&along)) {
                assert!((a - b).abs() < 1e-6, "{name}: {a} {b}");
            }
            for (a, b) in single.iter().zip(along.iter()) {
                let near = |v: Vertex| {
                    b.vertex_iter()
                        .any(|w| w.point().distance(v.point()) < 1e-6)
                };
                assert!(a.vertex_iter().all(near), "{name}");
            }
        }
    }
}

fn assert_areas(shell: &Shell, expected: &[f64]) {
    assert!(is_manifold(shell));
    let areas = face_areas(shell);
    assert_eq!(areas.len(), expected.len());
    for (i, (area, expected)) in areas.iter().zip(expected).enumerate() {
        assert!(
            (area - expected).abs() < 5e-5,
            "face {i}: {area}, not {expected}"
        );
    }
}

#[test]
fn bevels_join_corners_at_both_ends() {
    let (l, d) = (LENGTH, 0.3);
    let shell = open_box();
    let feet = [[0., 0.], [l, 0.], [l, l], [0., l]];
    let size = ChamferSize::Chords(d, d);
    let edge = |ends| (edge_between(&shell, ends), size);
    let around = (0..4).map(|i| edge([i, (i + 1) % 4].map(|i| [feet[i][0], feet[i][1], l])));
    let upright = (0..4).map(|i| edge([0., l].map(|z| [feet[i][0], feet[i][1], z])));
    let request: Vec<_> = around.chain(upright).collect();
    let result = try_chamfer_shell_edges(&shell, &request, TOL).unwrap();
    let wide = d * f64::sqrt(2.);
    let mut expected = vec![(l - 2. * d).powi(2)];
    expected.extend([(l - 2. * d) * (l - d); 4]);
    expected.extend([wide * (l - 2. * d); 4]);
    expected.extend([wide * (l - d); 4]);
    expected.extend([wide * wide * f64::sqrt(3.) / 4.; 4]);
    assert_areas(&result, &expected);
}
