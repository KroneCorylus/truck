//! Booleans on cylinders with equal radii and concurrent axes.
//! On wall d, |x|² - (x·d)² = r². Wall e cuts it in the two planes
//! x·d = ±x·e. In a half-cylinder chart x = radial(t) + z d these
//! sections, and every end-plane cut, are affine in cos(t), sin(t).
use super::*;
use std::f64::consts::{FRAC_PI_2, TAU};

#[derive(Clone, Copy)]
struct Arm {
    d: Vector3,
    length: f64,
    cap: Option<FaceID>,
}

#[derive(Clone, Copy)]
struct Height {
    k: f64,
    x: f64,
    y: f64,
    cap: Option<usize>,
}
impl Height {
    fn constant(k: f64) -> Self {
        Self {
            k,
            x: 0.,
            y: 0.,
            cap: None,
        }
    }
    fn at(self, t: f64) -> f64 { self.k + self.x * t.cos() + self.y * t.sin() }
    fn crossings(self, other: Self, angles: &mut Vec<f64>) {
        let (x, y) = (self.x - other.x, self.y - other.y);
        let amplitude = x.hypot(y);
        if amplitude == 0. {
            return;
        }
        let arg = (other.k - self.k) / amplitude;
        if arg.abs() <= 1. {
            for sign in [-1., 1.] {
                angles.push((y.atan2(x) + sign * arg.acos()).rem_euclid(TAU));
            }
        }
    }
}

struct Chart {
    center: Point3,
    axis: Vector3,
    x: Vector3,
    y: Vector3,
}
impl Chart {
    fn new(center: Point3, d: Vector3, r: f64) -> Self {
        let x = d
            .cross(if d.z.abs() < 0.85 {
                Vector3::unit_z()
            } else {
                Vector3::unit_x()
            })
            .normalize()
            * r;
        Self {
            center,
            axis: d,
            x,
            y: d.cross(x),
        }
    }
    fn section(&self, h: Height, a: f64, b: f64) -> Curve {
        let x = self.x + self.axis * h.x;
        let y = self.y + self.axis * h.y;
        let matrix = Matrix4::from_cols(
            x.extend(0.),
            y.extend(0.),
            self.axis.extend(0.),
            (self.center + self.axis * h.k).to_homogeneous(),
        );
        Curve::Conic(Processor::with_transform(
            TrimmedCurve::new(UnitCircle::new(), (a, b)),
            matrix,
        ))
    }
    fn panels(&self, arms: &[Arm], i: usize, common: bool) -> Option<Vec<Panel>> {
        let d = self.axis;
        let mut heights = vec![Height::constant(0.)];
        let mut constraints = Vec::new();
        for (j, arm) in arms.iter().enumerate() {
            let e = arm.d;
            let dot = d.dot(e);
            if d.cross(e).magnitude() < 1e-10 {
                continue;
            }
            let (x, y) = (self.x.dot(e), self.y.dot(e));
            let k = heights.len();
            heights.push(Height {
                k: 0.,
                x: x / (1. - dot),
                y: y / (1. - dot),
                cap: None,
            });
            // A finite end may cut the other wall before the bisector does.
            if !common
                && dot > 0.
                && (1. + dot) / (1. - dot) * self.x.magnitude2() > arm.length.powi(2)
            {
                heights.push(Height {
                    k: arm.length / dot,
                    x: -x / dot,
                    y: -y / dot,
                    cap: Some(j),
                });
                constraints.push((k, k + 1));
            } else {
                constraints.push((k, k));
            }
        }
        let active = |t: f64| {
            let value = |k: usize| heights[k].at(t);
            let mut winner = 0;
            for &(k, l) in &constraints {
                if value(k) <= 0. {
                    continue;
                }
                let clip = if value(l) < value(k) { l } else { k };
                if winner == 0 || (value(clip) < value(winner)) == common {
                    winner = clip;
                }
            }
            winner
        };
        let mut angles = vec![0., FRAC_PI_2, 2. * FRAC_PI_2, 3. * FRAC_PI_2, TAU];
        for (i, h) in heights.iter().enumerate() {
            for other in &heights[..i] {
                h.crossings(*other, &mut angles);
            }
        }
        angles.sort_by(f64::total_cmp);
        angles.dedup_by(|a, b| (*a - *b).abs() < 1e-10);
        let mut spans: Vec<(f64, f64, usize)> = Vec::new();
        for pair in angles.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            let k = active((a + b) / 2.);
            if let Some(last) = spans.last_mut() {
                if last.2 == k && (a / FRAC_PI_2 - (a / FRAC_PI_2).round()).abs() > 1e-9 {
                    last.1 = b;
                    continue;
                }
            }
            spans.push((a, b, k));
        }
        let mut panels = Vec::new();
        for (a, b, k) in spans {
            if common && k == 0 {
                // A cutting wall only bounds the half facing the retained arm.
                continue;
            }
            let h = heights[k];
            let zero = Height::constant(0.);
            let (low, high) = if common {
                (zero, h)
            } else {
                (h, Height::constant(arms[i].length))
            };
            if high.at((a + b) / 2.) <= low.at((a + b) / 2.) {
                return None;
            }
            let base = self.section(zero, a, b);
            let surface = Surface::Extruded(ExtrudedCurve::by_extrusion(base, d * arms[i].length));
            panels.push(Panel {
                low: self.section(low, a, b),
                high: self.section(high, a, b),
                surface,
                inner: low.cap,
                end: (!common).then_some(i),
            });
        }
        Some(panels)
    }
}

struct Panel {
    low: Curve,
    high: Curve,
    surface: Surface,
    inner: Option<usize>,
    end: Option<usize>,
}

// A seam on either support splits their common arc on both sides.
fn arc(brep: &mut Assembly, curve: &Curve) -> Option<Wire> {
    let Curve::Conic(c) = curve else { return None };
    let inv = c.transform().invert()?;
    let (a, b) = curve.range_tuple();
    let mut ts = vec![a, b];
    for v in &brep.vertices {
        let p = inv.transform_point(v.point());
        let t = p.y.atan2(p.x).rem_euclid(TAU);
        if t > a
            && t < b
            && c.subs(t).distance(v.point()) < 1e-8
            && v.point().distance(c.front()) > 1e-8
            && v.point().distance(c.back()) > 1e-8
        {
            ts.push(t);
        }
    }
    ts.sort_by(f64::total_cmp);
    ts.windows(2)
        .map(|w| {
            brep.edge(Curve::Conic(Processor::with_transform(
                TrimmedCurve::new(UnitCircle::new(), (w[0], w[1])),
                *c.transform(),
            )))
        })
        .collect()
}

#[derive(Default)]
struct Cap {
    rim: Wire,
    recess: Vec<Edge>,
}
impl Cap {
    fn close(mut self, brep: &mut Assembly, arm: Arm) -> Option<()> {
        let add = |wire: Wire, brep: &mut Assembly| {
            let plane = builder::try_attach_plane(std::slice::from_ref(&wire))
                .ok()?
                .surface();
            brep.add(wire, plane, arm.cap)
        };
        if self.recess.is_empty() {
            return add(self.rim, brep);
        }
        // The two end disks cross. A chord bounds the outer segment of
        // each disk, and the neighbour's elliptical cut bounds the rest.
        let start = self
            .recess
            .iter()
            .find(|e| !self.recess.iter().any(|f| f.back() == e.front()))?
            .front()
            .clone();
        let mut at = start.clone();
        let mut arc = Wire::new();
        while !self.recess.is_empty() {
            let index = self.recess.iter().position(|e| e.front() == &at)?;
            let e = self.recess.swap_remove(index);
            at = e.back().clone();
            arc.push_back(e);
        }
        let index = self.rim.iter().position(|e| e.front() == &at)?;
        self.rim.rotate_left(index);
        while self.rim.front()?.front() != &start {
            arc.push_back(self.rim.pop_front()?);
        }
        add(arc, brep)?;
        self.rim.push_back(brep.line(at.point(), start.point())?);
        add(self.rim, brep)
    }
}

fn assemble(p: Point3, r: f64, arms: &[Arm], op: Op) -> Option<Solution> {
    let mut panels = Vec::new();
    let mut caps: Vec<_> = arms.iter().map(|_| Cap::default()).collect();
    let mut brep = Assembly::default();
    for (i, arm) in arms.iter().enumerate() {
        let inward = op == Op::Cut && i != 0;
        let wall = Chart::new(p, arm.d, r).panels(arms, i, inward || op == Op::Common)?;
        panels.extend(wall.into_iter().map(|panel| (panel, inward)));
    }
    for (panel, _) in &panels {
        for curve in [&panel.low, &panel.high] {
            brep.vertex(curve.front());
            brep.vertex(curve.back());
        }
    }
    for (panel, inward) in panels {
        let mut w = arc(&mut brep, &panel.low)?;
        let top = arc(&mut brep, &panel.high)?;
        if let Some(j) = panel.inner {
            caps[j].recess.extend(w.inverse());
        }
        if let Some(j) = panel.end {
            caps[j].rim.extend(top.clone());
        }
        if let Some(e) = brep.line(panel.low.back(), panel.high.back()) {
            w.push_back(e);
        }
        w.extend(top.inverse());
        if let Some(e) = brep.line(panel.high.front(), panel.low.front()) {
            w.push_back(e);
        }
        brep.add(w, panel.surface, None)?;
        if inward {
            brep.shell.last_mut()?.invert();
        }
    }
    for (cap, arm) in caps.into_iter().zip(arms) {
        if arm.cap.is_some() {
            cap.close(&mut brep, *arm)?;
        }
    }
    brep.finish()
}

fn axes(shell: &Shell) -> Option<Vec<(Point3, Vector3, f64)>> {
    if shell.len() > 128 {
        return None;
    }
    let mut axes: Vec<(Point3, Vector3, f64)> = Vec::new();
    for face in shell.iter() {
        let surface = face.surface();
        if matches!(surface, Surface::Plane(_)) {
            continue;
        }
        if !matches!(surface, Surface::Extruded(_)) {
            return None;
        }
        let (
            Elementary::Cylinder {
                origin,
                axis,
                radius,
            },
            forward,
        ) = surface.elementary()?
        else {
            return None;
        };
        if forward != face.orientation() {
            return None;
        }
        if let Some(&(p, _, r)) = axes
            .iter()
            .find(|&&(_, d, _)| d.cross(axis).magnitude() < 1e-10)
        {
            if (p - origin).cross(axis).magnitude() > 1e-9 || (r - radius).abs() > 1e-9 {
                return None;
            }
        } else {
            axes.push((origin, axis, radius));
        }
    }
    (!axes.is_empty()).then_some(axes)
}

// Only accept a composite operand if the same construction reproduces
// its trims. A cylinder with a slot or a hole is not a complete arm.
fn matches_prior(shell: &Shell, prior: &Solid) -> bool {
    if prior.face_iter().count() != shell.len() {
        return false;
    }
    let mut edges: Vec<_> = prior.edge_iter().collect();
    for edge in shell.edge_iter() {
        let curve = edge.curve();
        if !matches!(curve, Curve::Conic(_) | Curve::Line(_)) {
            return false;
        }
        let mid = |c: &Curve| {
            let (a, b) = c.range_tuple();
            c.subs((a + b) / 2.)
        };
        let Some(j) = edges.iter().position(|e| {
            let same = |v: &Vertex, w: &Vertex| v.point().distance(w.point()) < 1e-8;
            ((same(e.front(), edge.front()) && same(e.back(), edge.back()))
                || (same(e.front(), edge.back()) && same(e.back(), edge.front())))
                && mid(&e.curve()).distance(mid(&curve)) < 1e-8
        }) else {
            return false;
        };
        edges.swap_remove(j);
    }
    edges.is_empty()
}

// Beyond both bisector ellipses the stock survives in two components.
// Assemble them separately so the two points of tangency stay distinct.
fn subtract(a: &Shell, b: &Shell, center: Point3, r: f64) -> Option<Solution> {
    let (base, d, _, h) = through_hole::cylinder(a)?;
    let (origin, e, _, height) = through_hole::cylinder(b)?;
    let cosine = d.dot(e).abs();
    let reach = r * ((1. + cosine) / (1. - cosine)).sqrt();
    let (u, v) = ((center - base).dot(d), (center - origin).dot(e));
    if u.min(h - u).min(v).min(height - v) <= reach + TOLERANCE {
        return None;
    }
    let mut shells = Vec::new();
    let mut face_sources = HashMap::default();
    for (dir, length) in [(d, h - u), (-d, u)] {
        let cap = a.iter().find(|f| matches!(f.oriented_surface(), Surface::Plane(p) if (p.normal()-dir).magnitude() < 1e-9))?;
        let arms = [
            Arm {
                d: dir,
                length,
                cap: Some(cap.id()),
            },
            Arm {
                d: e,
                length: height - v,
                cap: None,
            },
            Arm {
                d: -e,
                length: v,
                cap: None,
            },
        ];
        let part = assemble(center, r, &arms, Op::Cut)?;
        shells.extend(part.solid.into_boundaries());
        face_sources.extend(part.face_sources);
    }
    Some(SubtractionResult {
        solid: Solid::try_new(shells).ok()?,
        face_sources,
        removed_material: true,
    })
}

pub(super) fn solve(a: &Shell, b: &Shell, op: Op, tol: f64) -> Option<Solution> {
    let common = op == Op::Common;
    let mut axes0 = axes(a)?;
    let axes1 = axes(b)?;
    let count = axes0.len();
    axes0.extend(axes1);
    if axes0.len() > 3 {
        return None;
    }
    let (o, d, r) = axes0[0];
    let (_, e, _) = axes0[count];
    let n = d.cross(e);
    if n.magnitude() < 1e-4 || r < tol {
        return None;
    }
    let p = o + d * ((axes0[count].0 - o).cross(e).dot(n) / n.magnitude2());
    for (i, &(q, u, s)) in axes0.iter().enumerate() {
        if (s - r).abs() > 1e-9
            || (p - q).cross(u).magnitude() > 1e-9
            || axes0[..i]
                .iter()
                .any(|&(_, v, _)| u.cross(v).magnitude() < 1e-4)
        {
            return None;
        }
    }
    if op == Op::Cut {
        return subtract(a, b, p, r);
    }
    let mut arms = Vec::new();
    for (shell, axes) in [(a, &axes0[..count]), (b, &axes0[count..])] {
        let first = arms.len();
        if axes.len() == 1 {
            through_hole::cylinder(shell)?;
        }
        for &(_, u, _) in axes {
            for dir in [u, -u] {
                let cap = shell.iter().find_map(|f| {
                    let Surface::Plane(pl) = f.oriented_surface() else {
                        return None;
                    };
                    ((pl.normal() - dir).magnitude() < 1e-9)
                        .then_some(((pl.origin() - p).dot(dir), f.id()))
                });
                if common {
                    let mut extent = 0f64;
                    for &(_, v, _) in &axes0 {
                        let dot = dir.dot(v).abs();
                        if dot < 1. - 1e-9 {
                            extent = extent.max(r * ((1. + dot) / (1. - dot)).sqrt());
                        }
                    }
                    if cap.is_some_and(|(l, _)| l < extent - 1e-9)
                        || (axes.len() == 1 && cap.is_none())
                    {
                        return None;
                    }
                    arms.push(Arm {
                        d: dir,
                        length: extent,
                        cap: None,
                    });
                } else if let Some((length, id)) = cap {
                    if length.abs() < 1e-9 {
                        continue;
                    }
                    if length < r
                        || arms
                            .first()
                            .is_some_and(|a| (a.length - length).abs() > 1e-8)
                    {
                        return None;
                    }
                    arms.push(Arm {
                        d: dir,
                        length,
                        cap: Some(id),
                    });
                }
            }
        }
        if axes.len() > 1 {
            let prior = assemble(p, r, &arms[first..], op)?;
            if !matches_prior(shell, &prior.solid) {
                return None;
            }
        }
    }
    if !common && arms.len() <= axes0.len() {
        return None;
    }
    assemble(p, r, &arms, op)
}
