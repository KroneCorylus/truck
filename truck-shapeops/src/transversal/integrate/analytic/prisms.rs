//! Parallel extrusions. Split both outlines once, then lift the planar
//! regions through the height intervals occupied by the Boolean result.
use super::*;
use std::f64::consts::TAU;

const EPS: f64 = 1e-9;
const A: usize = 1;
const B: usize = 2;
const BOTH: usize = A | B;

#[derive(Clone, Copy)]
struct Side<'a> {
    a: Point3,
    b: Point3,
    center: Option<Point3>,
    face: &'a Face,
}

fn angle(x: Vector3, y: Vector3, axis: Vector3) -> f64 {
    x.cross(y).dot(axis).atan2(x.dot(y)).rem_euclid(TAU)
}

impl Side<'_> {
    fn curve(self, offset: Vector3, axis: Vector3) -> Curve {
        let Some(center) = self.center else {
            return Curve::Line(Line(self.a + offset, self.b + offset));
        };
        let x = self.a - center;
        let end = angle(x, self.b - center, axis);
        let matrix = Matrix4::from_cols(
            x.extend(0.),
            axis.cross(x).extend(0.),
            axis.extend(0.),
            (center + offset).to_homogeneous(),
        );
        Curve::Conic(Processor::with_transform(
            TrimmedCurve::new(UnitCircle::new(), (0., end)),
            matrix,
        ))
    }

    fn parameter(self, p: Point3, axis: Vector3) -> Option<f64> {
        if p.distance(self.a) < EPS {
            return Some(0.);
        }
        if p.distance(self.b) < EPS {
            return Some(1.);
        }
        let t = if let Some(c) = self.center {
            if (p.distance(c) - self.a.distance(c)).abs() > EPS {
                return None;
            }
            angle(self.a - c, p - c, axis) / angle(self.a - c, self.b - c, axis)
        } else {
            let d = self.b - self.a;
            let t = (p - self.a).dot(d) / d.magnitude2();
            if (self.a + t * d).distance(p) > EPS {
                return None;
            }
            t
        };
        (0. < t && t < 1.).then_some(t)
    }
}

struct Profile<'a> {
    sides: Vec<Side<'a>>,
    caps: [&'a Face; 2],
    z: [f64; 2],
}

impl<'a> Profile<'a> {
    fn new(shell: &'a Shell, axis: Vector3, center: Option<Point3>) -> Option<Self> {
        let mut caps = Vec::new();
        for face in shell.iter() {
            if let Some((Elementary::Plane(plane), _)) = face.surface().elementary() {
                if plane.normal().cross(axis).magnitude() < 1e-12 {
                    caps.push((plane.origin().to_vec().dot(axis), face));
                } else if plane.normal().dot(axis).abs() > 1e-12 {
                    return None;
                }
            }
        }
        caps.sort_by(|a, b| a.0.total_cmp(&b.0));
        let [(lo, bottom), (hi, top)] = *caps.as_slice() else {
            return None;
        };
        if hi - lo < EPS
            || shell.vertex_iter().any(|v| {
                let z = v.point().to_vec().dot(axis);
                (z - lo).abs().min((z - hi).abs()) > EPS
            })
        {
            return None;
        }
        let mut sides = Vec::new();
        for edge in top.edge_iter() {
            let face = shell
                .iter()
                .find(|f| f.id() != top.id() && f.edge_iter().any(|e| e.id() == edge.id()))?;
            sides.push(Side {
                a: edge.front().point() - hi * axis,
                b: edge.back().point() - hi * axis,
                center,
                face,
            });
        }
        if sides.len() < 2 || sides.iter().any(|s| s.a.distance(s.b) < EPS) {
            return None;
        }
        Some(Self {
            sides,
            caps: [bottom, top],
            z: [lo, hi],
        })
    }

    fn contains(&self, p: Point3, axis: Vector3) -> bool {
        if let Some(c) = self.sides[0].center {
            return p.distance2(c) < self.sides[0].a.distance2(c);
        }
        self.sides
            .iter()
            .all(|s| (s.b - s.a).cross(p - s.a).dot(axis) >= 0.)
    }
}

fn profiles<'a>(a: &'a Shell, b: &'a Shell) -> Option<(Vector3, [Profile<'a>; 2])> {
    let cylinder = [a, b].map(through_hole::cylinder);
    let axis = match cylinder {
        [Some((_, d, _, _)), None] => {
            convex::planes(b)?;
            d
        }
        [None, Some((_, d, _, _))] => {
            convex::planes(a)?;
            d
        }
        [None, None] => {
            let (pa, pb) = (convex::planes(a)?, convex::planes(b)?);
            // Aligned boxes already have a coplanar solver which retains untouched faces.
            if pa
                .iter()
                .all(|(n, _, _)| pb.iter().any(|(m, _, _)| n.cross(*m).magnitude() < 1e-12))
            {
                return None;
            }
            pa.iter().map(|p| p.0).find(|&d| {
                pb.iter().any(|(n, _, _)| n.cross(d).magnitude() < 1e-12)
                    && pa
                        .iter()
                        .chain(&pb)
                        .all(|(n, _, _)| n.cross(d).magnitude() < 1e-12 || n.dot(d).abs() < 1e-12)
            })?
        }
        _ => return None,
    };
    let [p, q] = cylinder.map(|c| c.map(|(p, _, _, _)| p - axis * p.to_vec().dot(axis)));
    Some((axis, [Profile::new(a, axis, p)?, Profile::new(b, axis, q)?]))
}

// Infinite line intersections are retained only when both finite sides contain them.
fn crossings(
    line: Side<'_>,
    other: Side<'_>,
    axis: Vector3,
    points: &mut Vec<Point3>,
) -> Option<bool> {
    let d = (line.b - line.a).normalize();
    let mut singular = false;
    let mut add = |p, tangent| {
        if line.parameter(p, axis).is_some() && other.parameter(p, axis).is_some() {
            singular |= tangent
                || [line.a, line.b, other.a, other.b]
                    .iter()
                    .any(|q| p.distance(*q) < EPS);
            if !points.iter().any(|q| p.distance(*q) < EPS) {
                points.push(p);
            }
        }
    };
    if let Some(c) = other.center {
        let foot = line.a + d * (c - line.a).dot(d);
        let r = c.distance(other.a);
        let delta = r - c.distance(foot);
        if delta.abs() < EPS {
            add(foot, true);
        } else if delta > 0. {
            let offset = d * (delta * (r + c.distance(foot))).sqrt();
            add(foot - offset, false);
            add(foot + offset, false);
        }
    } else {
        let e = (other.b - other.a).normalize();
        let det = d.cross(e).dot(axis);
        if det.abs() > 1e-12 {
            add(
                line.a + d * ((other.a - line.a).cross(e).dot(axis) / det),
                false,
            );
        } else if (other.a - line.a).cross(d).magnitude() < EPS {
            // Shared straight walls need a single owner on each height interval.
            return None;
        }
    }
    Some(singular)
}

#[derive(Clone, Copy)]
struct Boundary<'a> {
    side: Side<'a>,
    reverse: bool,
    neighbor: usize,
}

impl Boundary<'_> {
    fn start(self) -> Point3 {
        if self.reverse {
            self.side.b
        } else {
            self.side.a
        }
    }
    fn end(self) -> Point3 {
        if self.reverse {
            self.side.a
        } else {
            self.side.b
        }
    }
    fn ray(self, axis: Vector3, back: bool) -> Vector3 {
        let (a, b) = if back {
            (self.end(), self.start())
        } else {
            (self.start(), self.end())
        };
        let Some(c) = self.side.center else {
            return b - a;
        };
        // An infinitesimal step inside the arc orders a tangent line and circle.
        let t = axis.cross(a - c);
        (if back != self.reverse { -t } else { t }) + (c - a) * 1e-7
    }
}

fn regions<'a>(profiles: &[Profile<'a>; 2], axis: Vector3) -> Option<[Vec<Boundary<'a>>; 4]> {
    let [a, b] = profiles;
    let mut points = Vec::new();
    let mut singular = false;
    for &x in &a.sides {
        for &y in &b.sides {
            let (line, other) = if x.center.is_none() { (x, y) } else { (y, x) };
            singular |= crossings(line, other, axis, &mut points)?;
        }
    }
    // Ordinary crossings retain the general solver's unsplit cap and wall faces.
    if !singular {
        return None;
    }
    let mut regions = std::array::from_fn(|_| Vec::new());
    for (own, other, bit) in [(a, b, A), (b, a, B)] {
        for &side in &own.sides {
            let mut cuts = vec![(0., side.a), (1., side.b)];
            for &p in &points {
                if let Some(t) = side.parameter(p, axis) {
                    if t > 0. && t < 1. {
                        cuts.push((t, p));
                    }
                }
            }
            cuts.sort_by(|x, y| x.0.total_cmp(&y.0));
            for pair in cuts.windows(2) {
                let side = Side {
                    a: pair[0].1,
                    b: pair[1].1,
                    ..side
                };
                let curve = side.curve(Vector3::zero(), axis);
                let mid = curve.subs(curve.range_tuple().1 / 2.);
                let right = if other.contains(mid, axis) {
                    BOTH ^ bit
                } else {
                    0
                };
                let left = bit | right;
                regions[left].push(Boundary {
                    side,
                    reverse: false,
                    neighbor: right,
                });
                if right != 0 {
                    regions[right].push(Boundary {
                        side,
                        reverse: true,
                        neighbor: left,
                    });
                }
            }
        }
    }
    // A hole touching the outer rim at just one vertex has a pinched
    // boundary. A second, interior bridge makes two simple cap wires.
    if points.len() == 1 && a.sides[0].center.is_none() && b.sides[0].center.is_none() {
        for (outer, inner, mask) in [(a, b, A), (b, a, B)] {
            if !regions[BOTH ^ mask].is_empty() {
                continue;
            }
            let mut bridges = Vec::new();
            for u in &outer.sides {
                for v in &inner.sides {
                    if u.a.distance(points[0]) < EPS || v.a.distance(points[0]) < EPS {
                        continue;
                    }
                    if (v.b - v.a).cross(u.a - v.a).dot(axis) < -EPS {
                        bridges.push(Side {
                            a: u.a,
                            b: v.a,
                            center: None,
                            face: u.face,
                        });
                    }
                }
            }
            let side = bridges
                .into_iter()
                .min_by(|x, y| x.a.distance(x.b).total_cmp(&y.a.distance(y.b)))?;
            for reverse in [true, false] {
                regions[mask].push(Boundary {
                    side,
                    reverse,
                    neighbor: mask,
                });
            }
        }
    }
    (!regions[BOTH].is_empty()).then_some(regions)
}

fn take_loop<'a>(edges: &mut Vec<Boundary<'a>>, axis: Vector3) -> Option<Vec<Boundary<'a>>> {
    let first = edges.pop()?;
    let mut ring = vec![first];
    let mut current = first;
    while current.end().distance(first.start()) > EPS {
        let back = current.ray(axis, true);
        let turn = |e: &Boundary<'_>| angle(e.ray(axis, false), back, axis);
        let (i, _) = edges
            .iter()
            .enumerate()
            .filter(|(_, e)| {
                current.end().distance(e.start()) < EPS
                    && !(current.start().distance(e.end()) < EPS
                        && e.side.center.is_none()
                        && current.side.center.is_none())
            })
            .min_by(|(_, x), (_, y)| turn(x).total_cmp(&turn(y)))?;
        current = edges.swap_remove(i);
        ring.push(current);
    }
    Some(ring)
}

fn add_face(out: &mut Assembly, mut wire: Wire, source: &Face, reverse: bool) -> Option<()> {
    let invert = source.orientation() == reverse;
    if invert {
        wire.invert();
    }
    let mut face = Face::try_new(vec![wire], source.surface()).ok()?;
    if invert {
        face.invert();
    }
    out.sources.insert(face.id(), source.id());
    out.shell.push(face);
    Some(())
}

fn lift(
    out: &mut Assembly,
    ring: &[Boundary<'_>],
    axis: Vector3,
    z: [f64; 2],
    occupied: [bool; 4],
    caps: [Option<(&Face, bool)>; 2],
) -> Option<()> {
    let mut wires = [Wire::new(), Wire::new()];
    // Blind cuts can leave two disjoint tips with a common root. Only
    // the vertices on the root plane belong to the adjoining layer.
    let isolated =
        ring.iter().all(|e| !occupied[e.neighbor]) && caps[0].is_some() != caps[1].is_some();
    let mut end = Assembly::default();
    let mut rails = HashMap::default();
    for &e in ring {
        let [lower, upper] = [0, 1].map(|i| {
            let curve = e.side.curve(z[i] * axis, axis);
            if isolated && caps[i].is_some() {
                end.edge(curve)
            } else {
                out.edge(curve)
            }
        });
        let (lower, upper) = (lower?, upper?);
        let (lower, upper) = if e.reverse {
            (lower.inverse(), upper.inverse())
        } else {
            (lower, upper)
        };
        if !occupied[e.neighbor] {
            let mut rail = |a: &Vertex, b: &Vertex| -> Option<Wire> {
                if !isolated {
                    return Some(vec![out.line(a.point(), b.point())?].into());
                }
                let key = (a.id(), b.id());
                if let Some(w) = rails.remove(&key) {
                    return Some(w);
                }
                // Distinct rails can occupy the same line. Subdivide the
                // second one so welding mesh positions preserves both fans.
                let same = out.edges.iter().any(|e| {
                    e.front().point().distance(a.point()) < EPS
                        && e.back().point().distance(b.point()) < EPS
                });
                let w: Wire = if same {
                    let mid = builder::vertex(a.point().midpoint(b.point()));
                    vec![builder::line(a, &mid), builder::line(&mid, b)].into()
                } else {
                    let line = builder::line(a, b);
                    out.edges.push(line.clone());
                    vec![line].into()
                };
                rails.insert(key, w.clone());
                Some(w)
            };
            let mut wall = Wire::from(vec![lower.clone()]);
            wall.extend(rail(lower.back(), upper.back())?);
            wall.push_back(upper.inverse());
            wall.extend(rail(lower.front(), upper.front())?.inverse());
            add_face(out, wall, e.side.face, e.reverse)?;
        }
        wires[0].push_back(lower);
        wires[1].push_back(upper);
    }
    wires[0].invert();
    for (wire, cap) in wires.into_iter().zip(caps) {
        if let Some((face, reverse)) = cap {
            add_face(out, wire, face, reverse)?;
        }
    }
    Some(())
}

fn unchanged(shell: Option<&Shell>, removed_material: bool) -> Option<Solution> {
    let solid = Solid::try_new(shell.cloned().into_iter().collect()).ok()?;
    let face_sources = solid.face_iter().map(|f| (f.id(), f.id())).collect();
    Some(SubtractionResult {
        solid,
        face_sources,
        removed_material,
    })
}

pub(super) fn solve(a: &Shell, b: &Shell, op: Op) -> Option<Solution> {
    let (axis, profiles) = profiles(a, b)?;
    let [p, q] = &profiles;
    let overlap = p.z[1].min(q.z[1]) - p.z[0].max(q.z[0]);
    if overlap < -EPS {
        return None;
    }
    if overlap <= EPS && op != Op::Union {
        return unchanged((op == Op::Cut).then_some(a), false);
    }

    let mut regions = regions(&profiles, axis)?;
    for (inside, inner, outer, x, y) in [(A, a, b, p, q), (B, b, a, q, p)] {
        if regions[inside].is_empty() && x.z[0] >= y.z[0] - EPS && x.z[1] <= y.z[1] + EPS {
            match op {
                Op::Union => return unchanged(Some(outer), false),
                Op::Common => return unchanged(Some(inner), false),
                Op::Cut if inside == A => return unchanged(None, true),
                Op::Cut => (),
            }
        }
    }
    let mut levels = [p.z, q.z].concat();
    levels.sort_by(f64::total_cmp);
    levels.dedup_by(|a, b| (*a - *b).abs() < EPS);
    // Each footprint has two membership bits. A layer only occupies the
    // footprints selected by the operation on the inputs present at its height.
    let mut layers = vec![[false; 4]];
    for pair in levels.windows(2) {
        let h = (pair[0] + pair[1]) / 2.;
        let [in_a, in_b] = profiles.each_ref().map(|s| s.z[0] < h && h < s.z[1]);
        layers.push(std::array::from_fn(|mask| {
            let (a, b) = (in_a && mask & A != 0, in_b && mask & B != 0);
            match op {
                Op::Common => a && b,
                Op::Union => a || b,
                Op::Cut => a && !b,
            }
        }));
    }
    layers.push([false; 4]);
    // For a through cut, adjacent tips of different remnants must not
    // share topology, even if they touch along a full vertical edge.
    let separate = op == Op::Cut && !layers.iter().any(|m| m[BOTH]);
    let mut out = Assembly::default();
    let mut shells = Vec::new();
    let mut sources = HashMap::default();
    for mask in [A, B, BOTH] {
        if !layers.iter().any(|layer| layer[mask]) {
            continue;
        }
        while !regions[mask].is_empty() {
            let ring = take_loop(&mut regions[mask], axis)?;
            // A clockwise inner wire cannot be lifted as a separate solid.
            if ring.iter().all(|edge| edge.reverse) {
                return None;
            }
            for (i, pair) in levels.windows(2).enumerate() {
                if !layers[i + 1][mask] {
                    continue;
                }
                let mut caps = [None; 2];
                for j in 0..2 {
                    if layers[i + 2 * j][mask] {
                        continue;
                    }
                    let (s, k) = (0..2).flat_map(|s| [(s, 0), (s, 1)]).find(|&(s, k)| {
                        mask & (1 << s) != 0 && (profiles[s].z[k] - pair[j]).abs() < EPS
                    })?;
                    caps[j] = Some((profiles[s].caps[k], s == 1 && op == Op::Cut));
                }
                lift(
                    &mut out,
                    &ring,
                    axis,
                    [pair[0], pair[1]],
                    layers[i + 1],
                    caps,
                )?;
            }
            if separate {
                let part = std::mem::take(&mut out).finish()?;
                shells.extend(part.solid.into_boundaries());
                sources.extend(part.face_sources);
            }
        }
    }
    shells.extend(out.shell.connected_components());
    sources.extend(out.sources);
    let solid = Solid::try_new(shells).ok()?;
    solid
        .is_geometric_consistent()
        .then_some(SubtractionResult {
            solid,
            face_sources: sources,
            removed_material: overlap > EPS,
        })
}

// Coplanar blind pockets sharing a wall. Cancel the common interval in
// their outlines before sweeping, so no interior wall survives the cut.
pub(super) fn adjacent_pockets(stock: &Shell, tool: &Shell) -> Option<Solution> {
    let cap = stock.iter().find(|f| f.absolute_boundaries().len() == 2)?;
    let Surface::Plane(pl) = cap.oriented_surface() else {
        return None;
    };
    let d = pl.normal();
    let z = pl.origin().to_vec().dot(d);
    convex::planes(tool)?;
    let new = Profile::new(tool, d, None)?;
    if new.z[0] >= z - EPS || new.z[1] < z - EPS {
        return None;
    }
    let depth = z - new.z[0];
    let mut wires = cap.boundaries();
    let inner = wires.pop()?.inverse();
    let mut sides = new.sides;
    let mut walls = Vec::new();
    for edge in &inner {
        let face = stock
            .iter()
            .find(|f| *f != cap && f.edge_iter().any(|e| e.id() == edge.id()))?;
        let Surface::Plane(wall) = face.oriented_surface() else {
            return None;
        };
        let a = edge.front().point() - z * d;
        let b = edge.back().point() - z * d;
        if wall.normal().dot(d).abs() > 1e-10
            || face.edge_iter().count() != 4
            || ![a, b].iter().all(|p| {
                face.vertex_iter()
                    .any(|v| v.point().distance(*p + new.z[0] * d) < EPS)
            })
        {
            return None;
        }
        sides.push(Side {
            a,
            b,
            face,
            center: None,
        });
        walls.push(face.id());
    }
    let floor = stock.iter().find(|f| {
        f.edge_iter().count() == inner.len()
            && inner.iter().all(|e| {
                f.vertex_iter()
                    .any(|v| v.point().distance(e.front().point() - depth * d) < EPS)
            })
    })?;
    let mut out = Assembly::default();
    for f in stock
        .iter()
        .filter(|f| *f != cap && *f != floor && !walls.contains(&f.id()))
    {
        let Surface::Plane(plane) = f.oriented_surface() else {
            return None;
        };
        if sides.iter().any(|s| {
            [z, new.z[0]]
                .iter()
                .any(|h| (s.a + d * (*h) - plane.origin()).dot(plane.normal()) >= -EPS)
        }) {
            return None;
        }
        out.shell.push(f.clone());
        out.sources.insert(f.id(), f.id());
    }
    let mut links: Vec<Side<'_>> = Vec::new();
    let mut joined = false;
    for side in &sides {
        let mut cuts = sides
            .iter()
            .filter_map(|v| Some((side.parameter(v.a, d)?, v.a)))
            .collect::<Vec<_>>();
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        cuts.dedup_by(|a, b| a.1.distance(b.1) < EPS);
        for pair in cuts.windows(2) {
            let (a, b) = (pair[0].1, pair[1].1);
            if let Some(i) = links
                .iter()
                .position(|s| s.a.distance(b) < EPS && s.b.distance(a) < EPS)
            {
                links.swap_remove(i);
                joined = true;
            } else {
                links.push(Side { a, b, ..*side });
            }
        }
    }
    if !joined {
        return None;
    }
    let mut ring = Vec::new();
    let mut at = links.first()?.a;
    while !links.is_empty() {
        let i = links.iter().position(|s| s.a.distance(at) < EPS)?;
        let side = links.swap_remove(i);
        at = side.b;
        ring.push(side);
    }
    let mut opening = Wire::new();
    let mut bottom = Wire::new();
    for side in ring {
        let top = out.line(side.a + z * d, side.b + z * d)?;
        let low = out.line(side.a + new.z[0] * d, side.b + new.z[0] * d)?;
        let a = out.line(low.front().point(), top.front().point())?;
        let b = out.line(top.back().point(), low.back().point())?;
        let cut = !walls.contains(&side.face.id());
        add_face(
            &mut out,
            vec![top.clone(), b, low.inverse(), a].into(),
            side.face,
            cut,
        )?;
        opening.push_back(top);
        bottom.push_back(low);
    }
    add_face(&mut out, bottom, floor, false)?;
    wires.push(opening.inverse());
    let top = Face::try_new(wires, cap.oriented_surface()).ok()?;
    out.sources.insert(top.id(), cap.id());
    out.shell.push(top);
    out.finish()
}
