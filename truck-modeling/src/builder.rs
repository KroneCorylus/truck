pub use crate::boundary::{try_boundary, try_boundary_with_tangency};
pub use crate::curved_fill::try_fill;
pub use crate::tangent_fill::try_fill_with_tangency;
use crate::{
    errors::Error,
    geom_impls::{self, ArcConnector, ExtrudeConnector, LineConnector, RevoluteConnector},
    geometry, topo_impls,
    topo_traits::*,
    Curve, Result, Surface,
};
use truck_geometry::prelude::*;
use truck_topology::*;

const PI: Rad<f64> = Rad(std::f64::consts::PI);
type Vertex = truck_topology::Vertex<Point3>;
type Edge<C> = truck_topology::Edge<Point3, C>;
type Wire<C> = truck_topology::Wire<Point3, C>;
type Face<C, S> = truck_topology::Face<Point3, C, S>;
type Shell<C, S> = truck_topology::Shell<Point3, C, S>;
type Solid<C, S> = truck_topology::Solid<Point3, C, S>;

/// Creates and returns a vertex by a three dimensional point.
/// # Examples
/// ```
/// use truck_modeling::*;
///
/// // put a vertex
/// let vertex = builder::vertex((1.0, 2.0, 3.0));
/// # assert_eq!(vertex.point(), Point3::new(1.0, 2.0, 3.0));
/// ```
#[inline(always)]
pub fn vertex<P: Into<Point3>>(p: P) -> Vertex { Vertex::new(p.into()) }

/// Creates and returns vertices by three dimensional points.
/// # Examples
/// ```
/// use truck_modeling::*;
///
/// // put vertices of a unit cube
/// let vertices = builder::vertices([
///     (0.0, 0.0, 0.0),
///     (1.0, 0.0, 0.0),
///     (0.0, 1.0, 0.0),
///     (0.0, 0.0, 1.0),
///     (0.0, 1.0, 1.0),
///     (1.0, 0.0, 1.0),
///     (1.0, 1.0, 0.0),
///     (1.0, 1.0, 1.0),
/// ]);
/// # assert_eq!(vertices[3].point(), Point3::new(0.0, 0.0, 1.0));
/// ```
#[inline(always)]
pub fn vertices<P: Into<Point3>>(points: impl IntoIterator<Item = P>) -> Vec<Vertex> {
    points.into_iter().map(|p| Vertex::new(p.into())).collect()
}

/// Returns a line from `vertex0` to `vertex1`.
/// # Examples
/// ```
/// use truck_modeling::*;
///
/// // draw a line
/// let vertex0: Vertex = builder::vertex(Point3::new(1.0, 2.0, 3.0));
/// let vertex1: Vertex = builder::vertex(Point3::new(6.0, 5.0, 4.0));
/// let line: Edge = builder::line(&vertex0, &vertex1);
/// # let curve = line.oriented_curve();
/// # let pt0 = Point3::new(1.0, 2.0, 3.0);
/// # let pt1 = Point3::new(6.0, 5.0, 4.0);
/// # const N: usize = 10;
/// # for i in 0..=N {
/// #     let t = i as f64 / N as f64;
/// #     assert!(curve.subs(t).near2(&(pt0 + t * (pt1 - pt0))));
/// # }
/// ```
pub fn line<C>(vertex0: &Vertex, vertex1: &Vertex) -> Edge<C>
where Line<Point3>: ToSameGeometry<C> {
    let pt0 = vertex0.point();
    let pt1 = vertex1.point();
    Edge::new(vertex0, vertex1, Line(pt0, pt1).to_same_geometry())
}

/// Additional constraint to determine a circular arc from its start and end points.
#[derive(Clone, Copy, Debug, derive_more::From)]
pub enum ArcConstraint {
    /// A point that the arc must pass through.
    Transit(Point3),
    /// A tangent vector that the arc must have at the start point.
    Tangent(Vector3),
}

/// Returns a circle arc from `vertex0` to `vertex1` with `constraint`.
/// # Examples
/// ```
/// use truck_modeling::*;
///
/// // draw the unit upper semicircle by transit
/// let vertex0 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
/// let vertex1 = builder::vertex(Point3::new(-1.0, 0.0, 0.0));
/// let transit = Point3::new(0.0, 1.0, 0.0);
/// let semi_circle = builder::circle_arc(&vertex0, &vertex1, transit);
/// # let curve = match semi_circle.oriented_curve() {
/// #       Curve::Conic(curve) => curve,
/// #       _ => unreachable!(),
/// # };
/// # const N: usize = 10;
/// # let (t0, t1) = curve.range_tuple();
/// # for i in 0..=N {
/// #       let t = t0 + (t1 - t0) * i as f64 / N as f64;
/// #       assert!(curve.subs(t).to_vec().magnitude().near(&1.0));
/// # }
/// ```
/// ```
/// use truck_modeling::*;
///
/// // draw 1/4 circle by tangent
/// let vertex0 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
/// let vertex1 = builder::vertex(Point3::new(0.0, 1.0, 0.0));
/// let tangent = Vector3::new(0.0, 1.0, 0.0);
/// let semi_circle = builder::circle_arc(&vertex0, &vertex1, tangent);
/// # let curve = match semi_circle.oriented_curve() {
/// #       Curve::Conic(curve) => curve,
/// #       _ => unreachable!(),
/// # };
/// # const N: usize = 10;
/// # let (t0, t1) = curve.range_tuple();
/// # for i in 0..=N {
/// #       let t = t0 + (t1 - t0) * i as f64 / N as f64;
/// #       assert!(curve.subs(t).to_vec().magnitude().near(&1.0));
/// # }
/// ```
pub fn circle_arc<C>(
    vertex0: &Vertex,
    vertex1: &Vertex,
    constraint: impl Into<ArcConstraint>,
) -> Edge<C>
where
    Processor<TrimmedCurve<UnitCircle<Point3>>, Matrix4>: ToSameGeometry<C>,
{
    let pt0 = vertex0.point();
    let pt1 = vertex1.point();
    let curve = match constraint.into() {
        ArcConstraint::Transit(transit) => {
            geom_impls::circle_arc_by_three_points(pt0, pt1, transit)
        }
        ArcConstraint::Tangent(tangent) => geom_impls::circle_arc_by_tangent0(pt0, pt1, tangent),
    };
    Edge::new(vertex0, vertex1, curve.to_same_geometry())
}

/// Returns a Bezier curve from `vertex0` to `vertex1` with inter control points `inter_points`.
/// # Examples
/// ```
/// use truck_modeling::*;
///
/// // draw a Bezier curve
/// let vertex0 = builder::vertex(Point3::origin());
/// let vertex1 = builder::vertex(Point3::new(3.0, 0.0, 0.0));
/// let inter_points = vec![Point3::new(1.0, 1.0, 0.0), Point3::new(2.0, -1.0, 0.0)];
/// let bezier: Edge = builder::bezier(&vertex0, &vertex1, inter_points);
/// # let curve = bezier.oriented_curve();
/// # const N: usize = 10;
/// # for i in 0..=N {
/// #       let t = i as f64 / N as f64;
/// #       let pt = Point3::new(t * 3.0, 6.0 * t * t * t - 9.0 * t * t + 3.0 * t, 0.0);
/// #       assert!(curve.subs(t).near(&pt));
/// # }
/// ```
pub fn bezier<C>(vertex0: &Vertex, vertex1: &Vertex, mut inter_points: Vec<Point3>) -> Edge<C>
where BSplineCurve<Point3>: ToSameGeometry<C> {
    let pt0 = vertex0.point();
    let pt1 = vertex1.point();
    let mut ctrl_pts = vec![pt0];
    ctrl_pts.append(&mut inter_points);
    ctrl_pts.push(pt1);
    let knot_vec = KnotVec::bezier_knot(ctrl_pts.len() - 1);
    let curve = BSplineCurve::new(knot_vec, ctrl_pts);
    Edge::new(vertex0, vertex1, curve.to_same_geometry())
}

/// Returns a homotopic face from `edge0` to `edge1`.
/// # Examples
/// ```
/// use truck_modeling::*;
///
/// // homotopy between skew lines
/// let v0 = builder::vertex(Point3::new(0.0, 0.0, 0.0));
/// let v1 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
/// let v2 = builder::vertex(Point3::new(0.0, 1.0, 0.0));
/// let v3 = builder::vertex(Point3::new(0.0, 1.0, 1.0));
/// let line0 = builder::line(&v0, &v1);
/// let line1 = builder::line(&v2, &v3);
/// let homotopy: Face = builder::homotopy(&line0, &line1);
/// # let surface = homotopy.oriented_surface();
/// # const N: usize = 10;
/// # for i in 0..=N {
/// #       for j in 0..=N {
/// #           let s = i as f64 / N as f64;
/// #           let t = j as f64 / N as f64;
/// #           let pt = Point3::new(s * (1.0 - t), t, s * t);
/// #           assert!(surface.subs(s, t).near(&pt));
/// #       }
/// # }
/// ```
pub fn homotopy<C, S>(edge0: &Edge<C>, edge1: &Edge<C>) -> Face<C, S>
where
    C: Invertible,
    Line<Point3>: ToSameGeometry<C>,
    HomotopySurface<C, C>: ToSameGeometry<S>, {
    let wire = wire![
        edge0.clone(),
        line(edge0.back(), edge1.back()),
        edge1.inverse(),
        line(edge1.front(), edge0.front()),
    ];
    let curve0 = edge0.oriented_curve();
    let curve1 = edge1.oriented_curve();
    let homotopy = HomotopySurface::new(curve0, curve1);
    Face::new(vec![wire], homotopy.to_same_geometry())
}

/// Returns a homotopic shell from `wire0` to `wire1`.
/// # Examples
/// ```
/// // connecting two squares.
/// use truck_modeling::*;
///
/// let v00 = builder::vertex(Point3::new(0.0, 0.0, 0.0));
/// let v01 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
/// let v02 = builder::vertex(Point3::new(2.0, 0.0, 0.0));
/// let v10 = builder::vertex(Point3::new(0.0, 1.0, 0.0));
/// let v11 = builder::vertex(Point3::new(1.0, 1.0, 0.0));
/// let v12 = builder::vertex(Point3::new(2.0, 1.0, 0.0));
/// let wire0 = wire![
///     builder::line(&v00, &v01),
///     builder::line(&v01, &v02),
/// ];
/// let wire1 = wire![
///     builder::line(&v10, &v11),
///     builder::line(&v11, &v12),
/// ];
///
/// let shell: Shell = builder::try_wire_homotopy(&wire0, &wire1).unwrap();
/// assert_eq!(shell.len(), 2);
/// let boundary = shell.extract_boundaries();
/// assert_eq!(boundary.len(), 1);
/// assert_eq!(boundary[0].len(), 6);
/// ```
/// ```
/// // a triangular tube
/// use truck_modeling::*;
///
/// let v00 = builder::vertex(Point3::new(0.0, 0.0, 0.0));
/// let v01 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
/// let v02 = builder::vertex(Point3::new(0.5, 0.5, 0.0));
/// let v10 = builder::vertex(Point3::new(0.0, 0.0, 1.0));
/// let v11 = builder::vertex(Point3::new(1.0, 0.0, 1.0));
/// let v12 = builder::vertex(Point3::new(0.5, 0.5, 1.0));
/// let wire0 = wire![
///     builder::line(&v00, &v01),
///     builder::line(&v01, &v02),
///     builder::line(&v02, &v00),
/// ];
/// let wire1 = wire![
///     builder::line(&v10, &v11),
///     builder::line(&v11, &v12),
///     builder::line(&v12, &v10),
/// ];
///
/// let shell: Shell = builder::try_wire_homotopy(&wire0, &wire1).unwrap();
/// assert_eq!(shell.len(), 3);
/// let boundary = shell.extract_boundaries();
/// assert_eq!(boundary.len(), 2);
/// assert_eq!(boundary[0].len(), 3);
/// assert_eq!(boundary[1].len(), 3);
/// ```
/// # Failures
/// If the wires have different numbers of edges, then return `Error::NotSameNumberOfEdges`.
/// If a curve has no NURBS form, as an intersection curve, then return `Error::NoNurbsForm`.
/// ```
/// use truck_modeling::{*, errors::Error};
///
/// let v00 = builder::vertex(Point3::new(0.0, 0.0, 0.0));
/// let v01 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
/// let v02 = builder::vertex(Point3::new(0.5, 0.5, 0.0));
/// let v10 = builder::vertex(Point3::new(0.0, 0.0, 1.0));
/// let v11 = builder::vertex(Point3::new(1.0, 0.0, 1.0));
/// let v12 = builder::vertex(Point3::new(0.5, 0.5, 1.0));
/// let wire0 = wire![
///     builder::line(&v00, &v01),
///     builder::line(&v01, &v02),
/// ];
/// let wire1 = wire![
///     builder::line(&v10, &v11),
///     builder::line(&v11, &v12),
///     builder::line(&v12, &v10),
/// ];
///
/// assert!(matches!(
///     builder::try_wire_homotopy::<Curve, Surface>(&wire0, &wire1),
///     Err(Error::NotSameNumberOfEdges),
/// ));
/// ```
pub fn try_wire_homotopy<C, S>(wire0: &Wire<C>, wire1: &Wire<C>) -> Result<Shell<C, S>>
where
    C: Invertible,
    Line<Point3>: ToSameGeometry<C>,
    S: TryFrom<HomotopySurface<C, C>, Error = Error>, {
    if wire0.len() != wire1.len() {
        return Err(Error::NotSameNumberOfEdges);
    }
    let mut vemap = truck_base::entry_map::FxEntryMap::new(
        |(v0, v1): (&Vertex, &Vertex)| (v0.id(), v1.id()),
        |(v0, v1)| line(v0, v1),
    );
    wire0
        .edge_iter()
        .zip(wire1.edge_iter())
        .map(|(edge0, edge1)| {
            let (v0, v1) = (edge0.front(), edge1.front());
            let edge2 = vemap.entry_or_insert((v0, v1)).inverse();
            let (v0, v1) = (edge0.back(), edge1.back());
            let edge3 = vemap.entry_or_insert((v0, v1)).clone();
            let wire = wire![edge0.clone(), edge3, edge1.inverse(), edge2];
            let curve0 = edge0.oriented_curve();
            let curve1 = edge1.oriented_curve();
            let homotopy = HomotopySurface::new(curve0, curve1);
            Ok(Face::new(vec![wire], S::try_from(homotopy)?))
        })
        .collect()
}

/// Try attatiching a plane whose boundary is `wire`.
/// # Examples
/// ```
/// use truck_modeling::*;
///
/// // make a disk by attaching a plane into circle
/// let vertex: Vertex = builder::vertex(Point3::new(1.0, 0.0, 0.0));
/// let circle: Wire = builder::rsweep(&vertex, Point3::origin(), Vector3::unit_y(), Rad(7.0), 2);
/// let disk: Face = builder::try_attach_plane(vec![circle]).unwrap();
/// # let surface = disk.oriented_surface();
/// # let normal = surface.normal(0.5, 0.5);
/// # assert!(normal.near(&Vector3::unit_y()));
/// ```
/// # Failures
/// If `wires`` are not in one plane, then return `Error::WireNotInOnePlane`.
/// If a curve has no point at its middle parameter, then return `Error::UnresolvedCurve`.
/// ```
/// use truck_modeling::{*, errors::Error};
/// let v0 = builder::vertex(Point3::new(0.0, 0.0, 0.0));
/// let v1 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
/// let v2 = builder::vertex(Point3::new(0.0, 1.0, 0.0));
/// let v3 = builder::vertex(Point3::new(0.0, 0.0, 1.0));
/// let wire: Wire = vec![
///     builder::line(&v0, &v1),
///     builder::line(&v1, &v2),
/// ]
/// .into();
/// let mut wires = vec![wire];
/// // failed to attach plane, because wire is not closed.
/// assert_eq!(
///     builder::try_attach_plane::<_, Surface>(wires.clone()).unwrap_err(),
///     Error::FromTopology(truck_topology::errors::Error::NotClosedWire),
/// );
///
/// wires[0].push_back(builder::line(&v2, &v3));
/// wires[0].push_back(builder::line(&v3, &v0));
/// // failed to attach plane, because wire is not in the plane.
/// assert_eq!(
///     builder::try_attach_plane::<_, Surface>(wires.clone()).unwrap_err(),
///     Error::WireNotInOnePlane,
/// );
///
/// wires[0].pop_back();
/// wires[0].pop_back();
/// wires[0].push_back(builder::line(&v2, &v0));
/// // success in attaching plane!
/// assert!(builder::try_attach_plane::<_, Surface>(wires).is_ok());
/// ```
pub fn try_attach_plane<C, S>(wires: impl Into<Vec<Wire<C>>>) -> Result<Face<C, S>>
where
    C: ParametricCurve3D + BoundedCurve,
    Plane: IncludeCurve<C> + ToSameGeometry<S>, {
    let wires = wires.into();
    let _ = Face::try_new(wires.clone(), ())?;
    let pts = wires
        .iter()
        .map(|wire| {
            let mut points = Vec::new();
            for edge in wire.edge_iter() {
                let curve = edge.curve();
                let (t0, t1) = curve.range_tuple();
                let middle = curve.try_subs((t0 + t1) / 2.0);
                points.extend([edge.front().point(), middle.ok_or(Error::UnresolvedCurve)?]);
            }
            Ok(points)
        })
        .collect::<Result<Vec<_>>>()?;

    let plane = match geom_impls::attach_plane(pts) {
        Some(got) => got,
        None => return Err(Error::WireNotInOnePlane),
    };
    Ok(Face::new_unchecked(wires, plane.to_same_geometry()))
}

/// Returns another topology whose points, curves, and surfaces are cloned.
/// # Examples
/// ```
/// use truck_modeling::*;
/// let v = builder::vertex(Point3::origin());
/// let v0 = builder::clone(&v);
/// assert_eq!(v0.point(), Point3::origin());
/// assert_ne!(v0.id(), v.id());
/// ```
#[inline(always)]
pub fn clone<T: Mapped<()>>(elem: &T) -> T { elem.mapped(()) }

/// Returns a transformed vertex, edge, wire, face, shell or solid.
#[inline(always)]
pub fn transformed<T: Mapped<Matrix4>>(elem: &T, mat: Matrix4) -> T { elem.mapped(mat) }

/// Returns a translated vertex, edge, wire, face, shell or solid.
#[inline(always)]
pub fn translated<T: Mapped<Matrix4>>(elem: &T, vector: Vector3) -> T {
    transformed(elem, Matrix4::from_translation(vector))
}

/// Returns a rotated vertex, edge, wire, face, shell or solid.
pub fn rotated<T: Mapped<Matrix4>>(elem: &T, origin: Point3, axis: Vector3, angle: Rad<f64>) -> T {
    let mat0 = Matrix4::from_translation(-origin.to_vec());
    let mat1 = Matrix4::from_axis_angle(axis, angle);
    let mat2 = Matrix4::from_translation(origin.to_vec());
    transformed(elem, mat2 * mat1 * mat0)
}

/// Returns a scaled vertex, edge, wire, face, shell or solid.
pub fn scaled<T: Mapped<Matrix4>>(elem: &T, origin: Point3, scalars: Vector3) -> T {
    let mat0 = Matrix4::from_translation(-origin.to_vec());
    let mat1 = Matrix4::from_nonuniform_scale(scalars[0], scalars[1], scalars[2]);
    let mat2 = Matrix4::from_translation(origin.to_vec());
    transformed(elem, mat2 * mat1 * mat0)
}

/// Sweeps a vertex, an edge, a wire, a face, or a shell by a vector.
///
/// # Examples
/// ```
/// use truck_modeling::*;
/// let vertex = builder::vertex(Point3::new(0.0, 0.0, 0.0));
/// let line = builder::tsweep(&vertex, Vector3::unit_x());
/// let square = builder::tsweep(&line, Vector3::unit_y());
/// let cube: Solid = builder::tsweep(&square, Vector3::unit_z());
/// #
/// # let b_shell = &cube.boundaries()[0];
/// # assert_eq!(b_shell.len(), 6); // This solid is a cube!
/// # assert!(cube.is_geometric_consistent());
/// #
/// # let b_loop = &b_shell[0].boundaries()[0];
/// # let mut loop_iter = b_loop.vertex_iter();
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(0.0, 0.0, 0.0));
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(0.0, 1.0, 0.0));
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(1.0, 1.0, 0.0));
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(1.0, 0.0, 0.0));
/// # assert_eq!(loop_iter.next(), None);
/// #
/// # let b_loop = &b_shell[3].boundaries()[0];
/// # let mut loop_iter = b_loop.vertex_iter();
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(1.0, 1.0, 0.0));
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(0.0, 1.0, 0.0));
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(0.0, 1.0, 1.0));
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(1.0, 1.0, 1.0));
/// # assert_eq!(loop_iter.next(), None);
/// #
/// # let b_loop = &b_shell[5].boundaries()[0];
/// # let mut loop_iter = b_loop.vertex_iter();
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(0.0, 0.0, 1.0));
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(1.0, 0.0, 1.0));
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(1.0, 1.0, 1.0));
/// # assert_eq!(loop_iter.next().unwrap().point(), Point3::new(0.0, 1.0, 1.0));
/// # assert_eq!(loop_iter.next(), None);
/// ```
///
/// # Requirement
/// In order to apply this method to `Vertex<Point3>`, ..., `Shell<Point3, C, S>`, the following constraints must be satisfied.
/// ```ignore
/// C: Transformed<Matrix4>,
/// S: Transformed<Matrix4>,
/// Line<Point3>: ToSameGeometry<C>,
/// ExtrudedCurve<C, Vector3>: ToSameGeometry<S>
/// ```
pub fn tsweep<T, Swept>(elem: &T, vector: Vector3) -> Swept
where T: Sweep<Matrix4, LineConnector, ExtrudeConnector, Swept> {
    let trsl = Matrix4::from_translation(vector);
    elem.sweep(trsl, LineConnector, ExtrudeConnector { vector })
}

/// Sweeps a vertex, an edge, a wire, a face, or a shell by the rotation.
/// # Details
/// Angles of at least one revolution, or less than 0.0001 degrees short
/// of it in either direction, produce a closed sweep. Smaller sweeps keep
/// two separate ends.
/// # Remarks
/// `axis` must be normalized. If not, panics occurs in debug mode.
/// # Panics
/// ALways `division > 0` must hold. Moreover, `division >= 2` must hold if `angle` is no less than 2π.
/// # Examples
/// ```
/// // Torus
/// use truck_modeling::*;
/// const PI: Rad<f64> = Rad(std::f64::consts::PI);
///
/// let v = builder::vertex(Point3::new(3.0, 0.0, 0.0));
/// let circle = builder::rsweep(&v, Point3::new(2.0, 0.0, 0.0), Vector3::unit_z(), PI * 2.0, 2);
/// let torus = builder::rsweep(&circle, Point3::origin(), Vector3::unit_y(), PI * 2.0, 2);
/// let solid: Solid = Solid::new(vec![torus]);
/// #
/// # assert!(solid.is_geometric_consistent());
/// # const N: usize = 100;
/// # let shell = &solid.boundaries()[0];
/// # for face in shell.iter() {
/// #   let surface = face.surface();
/// #   for i in 0..=N {
/// #       for j in 0..=N {
/// #           let u = i as f64 / N as f64;
/// #           let v = j as f64 / N as f64;
/// #           let pt = surface.subs(u, v);
/// #
/// #           // this surface is a part of torus.
/// #           let tmp = f64::sqrt(pt[0] * pt[0] + pt[2] * pt[2]) - 2.0;
/// #           let res = tmp * tmp + pt[1] * pt[1];
/// #           assert!(Tolerance::near(&res, &1.0));
/// #       }
/// #    }
/// # }
/// ```
/// ```
/// // Modeling a pipe.
/// use truck_modeling::*;
/// const PI: Rad<f64> = Rad(std::f64::consts::PI);
///
/// // Creates the base circle
/// let v: Vertex = builder::vertex(Point3::new(1.0, 0.0, 4.0));
/// let circle: Wire = builder::rsweep(&v, Point3::new(2.0, 0.0, 4.0), -Vector3::unit_z(), PI * 2.0, 2);
///
/// // the result shell of the pipe.
/// let mut pipe: Shell = Shell::new();
///
/// // Draw the first line pipe
/// let mut first_line_part: Shell = builder::tsweep(&circle, Vector3::new(0.0, 0.0, -4.0));
/// pipe.append(&mut first_line_part);
///
/// // Get the new wire
/// let boundaries: Vec<Wire> = pipe.extract_boundaries();
/// let another_circle: Wire = boundaries.into_iter().find(|wire| wire != &circle).unwrap().inverse();
///
/// // Draw the bent part
/// let mut bend_part: Shell = builder::rsweep(
///     &another_circle,
///     Point3::origin(),
///     Vector3::unit_y(),
///     PI / 2.0,
///     2,
/// );
/// # let surface = bend_part[0].surface();
/// pipe.append(&mut bend_part);
///
/// // Get the new wire
/// let boundaries: Vec<Wire> = pipe.extract_boundaries();
/// let another_circle: Wire = boundaries.into_iter().find(|wire| wire != &circle).unwrap().inverse();
///
/// // Draw the second line pipe
/// let mut second_line_part: Shell = builder::tsweep(&another_circle, Vector3::new(-4.0, 0.0, 0.0));
/// pipe.append(&mut second_line_part);
///
/// assert_eq!(pipe.shell_condition(), ShellCondition::Oriented);
/// # assert!(pipe.is_geometric_consistent());
/// # const N: usize = 100;
/// # for i in 0..=N {
/// #    for j in 0..=N {
/// #        let u = i as f64 / N as f64;
/// #        let v = j as f64 / N as f64;
/// #        let pt = surface.subs(u, v);
/// #
/// #        // the y coordinate is positive.
/// #        //assert!(pt[1] >= 0.0);
/// #
/// #        // this surface is a part of torus.
/// #        let tmp = f64::sqrt(pt[0] * pt[0] + pt[2] * pt[2]) - 2.0;
/// #        let res = tmp * tmp + pt[1] * pt[1];
/// #        assert!(Tolerance::near(&res, &1.0));
/// #    }
/// # }
/// ```
///
/// # Requirement
/// In order to apply this method to `Vertex<Point3>`, ..., `Shell<Point3, C, S>`, the following constraints must be satisfied.
/// ```ignore
/// C: Transformed<Matrix4>,
/// S: Transformed<Matrix4>,
/// Processor<TrimmedCurve<UnitCircle<Point3>>, Matrix4>: ToSameGeometry<C>,
/// RevolutedCurve<C>: ToSameGeometry<S>,
/// ```
pub fn rsweep<T, Swept, R>(
    elem: &T,
    origin: Point3,
    axis: Vector3,
    angle: R,
    division: usize,
) -> Swept
where
    T: ClosedSweep<Matrix4, ArcConnector, RevoluteConnector, Swept>,
    R: Into<Rad<f64>>,
{
    debug_assert!(axis.magnitude().near(&1.0));
    let angle = angle.into();
    let sign = f64::signum(angle.0);
    if is_full_turn(angle) {
        if division == 0 || (division < 2 && angle.0.abs() >= 2.0 * PI.0) {
            panic!("division must be 2 or greater for whole rsweep.");
        }
        whole_rsweep(elem, origin, sign * axis, division.max(2))
    } else {
        if division == 0 {
            panic!("division must be 1 or greater.");
        }
        partial_rsweep(elem, origin, sign * axis, angle * sign, division)
    }
}

fn partial_rsweep<T: MultiSweep<Matrix4, ArcConnector, RevoluteConnector, Swept>, Swept>(
    elem: &T,
    origin: Point3,
    axis: Vector3,
    angle: Rad<f64>,
    division: usize,
) -> Swept {
    let mat0 = Matrix4::from_translation(-origin.to_vec());
    let mat1 = Matrix4::from_axis_angle(axis, angle / division as f64);
    let mat2 = Matrix4::from_translation(origin.to_vec());
    let trsl = mat2 * mat1 * mat0;
    elem.multi_sweep(
        trsl,
        ArcConnector {
            origin,
            axis,
            angle: angle / division as f64,
        },
        RevoluteConnector { origin, axis },
        division,
    )
}

/// Whether a rotational sweep closes, including gaps smaller than 0.0001 degrees.
pub fn is_full_turn(angle: Rad<f64>) -> bool {
    angle.0.abs() > 2.0 * PI.0 - 0.0001_f64.to_radians()
}

fn whole_rsweep<T: ClosedSweep<Matrix4, ArcConnector, RevoluteConnector, Swept>, Swept>(
    elem: &T,
    origin: Point3,
    axis: Vector3,
    division: usize,
) -> Swept {
    let mat0 = Matrix4::from_translation(-origin.to_vec());
    let mat1 = Matrix4::from_axis_angle(axis, PI * 2.0 / division as f64);
    let mat2 = Matrix4::from_translation(origin.to_vec());
    let trsl = mat2 * mat1 * mat0;
    elem.closed_sweep(
        trsl,
        ArcConnector {
            origin,
            axis,
            angle: PI * 2.0 / division as f64,
        },
        RevoluteConnector { origin, axis },
        division,
    )
}

/// Creates a cone by R-sweeping.
/// # Examples
/// ```
/// use truck_modeling::*;
/// use std::f64::consts::PI;
/// let v0 = builder::vertex(Point3::new(0.0, 1.0, 0.0));
/// let v1 = builder::vertex(Point3::new(0.0, 0.0, 1.0));
/// let v2 = builder::vertex(Point3::new(0.0, 0.0, 0.0));
/// let wire: Wire = vec![
///     builder::line(&v0, &v1),
///     builder::line(&v1, &v2),
/// ].into();
/// let cone = builder::cone(&wire, Vector3::unit_y(), Rad(2.0 * PI), 4);
/// let irregular: Shell = builder::rsweep(&wire, Point3::origin(), Vector3::unit_y(), Rad(2.0 * PI), 4);
///
/// // the degenerate edge of cone is removed!
/// assert_eq!(cone[0].boundaries()[0].len(), 3);
/// assert_eq!(irregular[0].boundaries()[0].len(), 4);
/// # assert_eq!(cone[1].boundaries()[0].len(), 3);
/// # assert_eq!(irregular[1].boundaries()[0].len(), 4);
/// # assert_eq!(cone[2].boundaries()[0].len(), 3);
/// # assert_eq!(irregular[2].boundaries()[0].len(), 4);
/// # assert_eq!(cone[3].boundaries()[0].len(), 3);
/// # assert_eq!(irregular[3].boundaries()[0].len(), 4);
///
/// // this cone is closed
/// Solid::new(vec![cone]);
/// ```
pub fn cone<C, S, R>(wire: &Wire<C>, axis: Vector3, angle: R, division: usize) -> Shell<C, S>
where
    C: ParametricCurve3D + BoundedCurve + Cut + Invertible + Transformed<Matrix4>,
    S: Invertible,
    R: Into<Rad<f64>>,
    Processor<TrimmedCurve<UnitCircle<Point3>>, Matrix4>: ToSameGeometry<C>,
    RevolutedCurve<C>: ToSameGeometry<S>, {
    let angle = angle.into();
    let closed = is_full_turn(angle);
    let mut wire = wire.clone();
    if wire.is_empty() {
        return Shell::new();
    }
    let pt0 = wire.front_vertex().unwrap().point();
    let pt1 = wire.back_vertex().unwrap().point();
    let pt1_on_axis = (pt1 - pt0).cross(axis).so_small();
    if wire.len() == 1 && pt1_on_axis {
        let edge = wire.pop_back().unwrap();
        let v0 = edge.front().clone();
        let v2 = edge.back().clone();
        let mut curve = edge.curve();
        let (t0, t1) = curve.range_tuple();
        let t = (t0 + t1) * 0.5;
        let v1 = Vertex::new(curve.subs(t));
        let curve1 = curve.cut(t);
        wire.push_back(Edge::debug_new(&v0, &v1, curve));
        wire.push_back(Edge::debug_new(&v1, &v2, curve1));
    }
    let mut shell = rsweep(&wire, pt0, axis, angle, division);
    let mut edge = shell[0].boundaries()[0][0].clone();
    for i in 0..shell.len() / wire.len() {
        let idx = i * wire.len();
        let face = shell[idx].clone();
        let surface = face.oriented_surface();
        let old_wire = face.into_boundaries().pop().unwrap();
        let mut new_wire = Wire::new();
        new_wire.push_back(edge.clone());
        new_wire.push_back(old_wire[1].clone());
        let new_edge = if closed && i + 1 == shell.len() / wire.len() {
            shell[0].boundaries()[0][0].inverse()
        } else {
            let curve = old_wire[2].oriented_curve();
            Edge::debug_new(old_wire[2].front(), new_wire[0].front(), curve)
        };
        new_wire.push_back(new_edge.clone());
        shell[idx] = Face::debug_new(vec![new_wire], surface);
        edge = new_edge.inverse();
    }
    if pt1_on_axis {
        let mut edge = shell[wire.len() - 1].boundaries()[0][0].clone();
        for i in 0..shell.len() / wire.len() {
            let idx = (i + 1) * wire.len() - 1;
            let face = shell[idx].clone();
            let surface = face.oriented_surface();
            let old_wire = face.into_boundaries().pop().unwrap();
            let mut new_wire = Wire::new();
            new_wire.push_back(edge.clone());
            let new_edge = if closed && i + 1 == shell.len() / wire.len() {
                shell[wire.len() - 1].boundaries()[0][0].inverse()
            } else {
                let curve = old_wire[2].oriented_curve();
                Edge::debug_new(new_wire[0].back(), old_wire[2].back(), curve)
            };
            new_wire.push_back(new_edge.clone());
            new_wire.push_back(old_wire[3].clone());
            shell[idx] = Face::debug_new(vec![new_wire], surface);
            edge = new_edge.inverse();
        }
    }
    shell
}

/// Skins a smooth surface through `sections`, one face per matched edge.
///
/// The sections are given aligned: edge `i` of each wire matches edge `i` of the next, in the same
/// direction; [`align_sections`] does this for wires that are not. Every section must be
/// continuous, and all of them closed or all of them open. The surface through edge run `i` is a
/// NURBS surface whose iso-curves at the section parameters are the section curves themselves, and
/// which is one cubic B-spline across the sections (of degree `N - 1` for fewer than four), so the
/// loft is tangent continuous across interior sections. The rails between corresponding vertices
/// are edges shared by neighbouring faces. Sections wound counterclockwise about the direction of
/// the loft give outward faces.
///
/// The faces come in edge order. Nothing is fitted: lines, conics and B-splines keep their exact
/// form, though a conic is parameterised on its face by its rational quadratic form, not by angle.
/// # Failures
/// - [`Error::TooFewLoftSections`] for fewer than two sections
/// - [`Error::LoftSectionsMismatch`] naming a section with a different number of edges from the first
/// - [`Error::LoftSectionsCoincide`] when the first and last sections are the same wire, or two
///   consecutive sections lie on each other
/// - [`Error::NoNurbsForm`] when a section curve is an intersection curve, or has different weights
///   at its ends
/// - a topological error when a section is not continuous
/// # Examples
/// ```
/// use truck_modeling::*;
/// let square: Wire = {
///     let v: Vec<Vertex> = [(1.0, -1.0), (1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0)]
///         .iter()
///         .map(|&(x, y)| builder::vertex(Point3::new(x, y, 0.0)))
///         .collect();
///     (0..4).map(|i| builder::line(&v[i], &v[(i + 1) % 4])).collect()
/// };
/// let circle: Wire = {
///     let center = Point3::new(0.0, 0.0, 2.0);
///     let vertex = builder::vertex(center + Vector3::unit_x());
///     builder::rsweep(&vertex, center, Vector3::unit_z(), Rad(7.0), 4)
/// };
/// let sections = builder::align_sections(&[square, circle]);
/// let shell: Shell = builder::try_loft_shell(&sections).unwrap();
/// assert_eq!(shell.len(), 4);
/// let solid: Solid = builder::try_loft(&sections).unwrap();
/// assert_eq!(solid.boundaries()[0].len(), 6);
/// ```
pub fn try_loft_shell<C, S>(sections: &[Wire<C>]) -> Result<Shell<C, S>>
where
    C: Invertible,
    for<'a> NurbsCurve<Vector4>: TryFrom<&'a C, Error = Error>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
    NurbsSurface<Vector4>: ToSameGeometry<S>, {
    let (Some(first), Some(last)) = (sections.first(), sections.last()) else {
        return Err(Error::TooFewLoftSections);
    };
    if sections.len() < 2 {
        return Err(Error::TooFewLoftSections);
    }
    let n = first.len();
    if let Some(j) = sections.iter().position(|wire| wire.len() != n) {
        return Err(Error::LoftSectionsMismatch(0, j));
    }
    if n == 0 {
        return Err(errors::Error::EmptyWire.into());
    }
    if first == last {
        return Err(Error::LoftSectionsCoincide(0, sections.len() - 1));
    }
    let closed = sections.iter().all(Wire::is_closed);
    let nv = if closed { n } else { n + 1 };
    let vertex = |wire: &Wire<C>, i: usize| -> Vertex {
        match i < n {
            true => wire[i].front().clone(),
            false => wire[n - 1].back().clone(),
        }
    };

    let runs = (0..n)
        .map(|i| {
            sections
                .iter()
                .map(|wire| unit_end_weights(NurbsCurve::try_from(&wire[i].oriented_curve())?))
                .collect()
        })
        .collect::<Result<Vec<_>>>()?;
    let rail_points: Vec<Vec<Point3>> = (0..nv)
        .map(|i| {
            sections
                .iter()
                .map(|wire| vertex(wire, i).point())
                .collect()
        })
        .collect();
    let (surfaces, rail_curves) = skin(runs, &rail_points)?;

    let rails: Vec<Edge<C>> = rail_curves
        .into_iter()
        .enumerate()
        .map(|(i, curve)| {
            Edge::new(
                &vertex(first, i),
                &vertex(last, i),
                curve.to_same_geometry(),
            )
        })
        .collect();
    surfaces
        .into_iter()
        .enumerate()
        .map(|(i, surface)| {
            let wire = wire![
                first[i].clone(),
                rails[(i + 1) % nv].clone(),
                last[i].inverse(),
                rails[i].inverse(),
            ];
            Ok(Face::try_new(vec![wire], surface.to_same_geometry())?)
        })
        .collect()
}

/// [`try_loft_shell`] closed with planar caps on the first and last sections.
/// # Failures
/// Those of [`try_loft_shell`] and [`try_attach_plane`], and a topological error when the shell
/// is not closed.
pub fn try_loft<C, S>(sections: &[Wire<C>]) -> Result<Solid<C, S>>
where
    C: Invertible + ParametricCurve3D + BoundedCurve,
    for<'a> NurbsCurve<Vector4>: TryFrom<&'a C, Error = Error>,
    NurbsCurve<Vector4>: ToSameGeometry<C>,
    NurbsSurface<Vector4>: ToSameGeometry<S>,
    Plane: IncludeCurve<C> + ToSameGeometry<S>, {
    let mut shell = try_loft_shell(sections)?;
    let (first, last) = (&sections[0], &sections[sections.len() - 1]);
    shell.push(try_attach_plane(vec![first.inverse()])?);
    shell.push(try_attach_plane(vec![last.clone()])?);
    Ok(Solid::try_new(vec![shell])?)
}

/// Rotates and reverses each section after the first so that its vertices are, in order, nearest
/// to those of the section before it, as [`try_loft_shell`] expects. Only closed wires are
/// rotated. A section with a different number of edges from the one before it is left as it is.
pub fn align_sections<C: Invertible>(sections: &[Wire<C>]) -> Vec<Wire<C>> {
    let points = |wire: &Wire<C>| -> Vec<Point3> {
        wire.iter()
            .map(|edge| edge.front().point())
            // Closed wires already include their last endpoint as the first vertex.
            .chain(
                wire.back()
                    .filter(|_| !wire.is_closed())
                    .map(|edge| edge.back().point()),
            )
            .collect()
    };
    let rotations = |wire: Wire<C>| -> Vec<Wire<C>> {
        match wire.is_closed() {
            true => (0..wire.len())
                .map(|r| {
                    wire.iter()
                        .cycle()
                        .skip(r)
                        .take(wire.len())
                        .cloned()
                        .collect()
                })
                .collect(),
            false => vec![wire],
        }
    };
    let mut aligned: Vec<Wire<C>> = Vec::with_capacity(sections.len());
    for wire in sections {
        let candidate = match aligned.last() {
            Some(prev) if prev.len() == wire.len() && !wire.is_empty() => {
                let target = points(prev);
                let distance = |wire: &Wire<C>| -> f64 {
                    points(wire)
                        .iter()
                        .zip(&target)
                        .map(|(p, q)| p.distance2(*q))
                        .sum()
                };
                rotations(wire.clone())
                    .into_iter()
                    .chain(rotations(wire.inverse()))
                    .min_by(|a, b| distance(a).total_cmp(&distance(b)))
                    .unwrap()
            }
            _ => wire.clone(),
        };
        aligned.push(candidate);
    }
    aligned
}

/// The curve scaled so that its first weight is 1. `Err` when the last weight then differs from
/// 1: the rails of a loft interpolate the end points with weight 1 and must lie on the faces.
fn unit_end_weights(curve: NurbsCurve<Vector4>) -> Result<NurbsCurve<Vector4>> {
    let (knot_vec, mut control_points) = curve.into_non_rationalized().destruct();
    let w0 = control_points[0].w;
    control_points.iter_mut().for_each(|p| *p /= w0);
    if !control_points[control_points.len() - 1].w.near(&1.0) {
        return Err(Error::NoNurbsForm);
    }
    Ok(NurbsCurve::new(BSplineCurve::new(knot_vec, control_points)))
}

/// Makes the curves of one run share their degree and knot vector.
fn compatible(mut run: Vec<NurbsCurve<Vector4>>) -> Vec<NurbsCurve<Vector4>> {
    let degree = run.iter().map(NurbsCurve::degree).max().unwrap_or(0);
    for curve in &mut run {
        for _ in curve.degree()..degree {
            curve.elevate_degree();
        }
    }
    // the first curve collects every knot, then hands the union back
    for _ in 0..2 {
        let (head, tail) = run.split_at_mut(1);
        for curve in tail {
            head[0].syncro_knots(curve);
        }
    }
    run
}

/// Interpolates the control points of every run and the points of every rail across the sections
/// with one cubic B-spline parameterisation: chord-length parameters averaged over all rows, knots
/// averaged from them. Returns the surface of each run and the curve of each rail.
#[allow(clippy::type_complexity)]
fn skin(
    runs: Vec<Vec<NurbsCurve<Vector4>>>,
    rails: &[Vec<Point3>],
) -> Result<(Vec<NurbsSurface<Vector4>>, Vec<NurbsCurve<Vector4>>)> {
    let runs: Vec<Vec<NurbsCurve<Vector4>>> = runs.into_iter().map(compatible).collect();
    let sections = runs[0].len();

    let mut params = vec![0.0; sections];
    let mut rows = 0;
    for run in &runs {
        for k in 0..run[0].non_rationalized().control_points().len() {
            let points: Vec<Point3> = run.iter().map(|c| c.control_point(k).to_point()).collect();
            let chords: Vec<f64> = points.windows(2).map(|w| w[0].distance(w[1])).collect();
            let length: f64 = chords.iter().sum();
            if length.so_small() {
                continue;
            }
            let mut sum = 0.0;
            for (j, chord) in chords.iter().enumerate() {
                sum += chord / length;
                params[j + 1] += sum;
            }
            rows += 1;
        }
    }
    match rows {
        0 => {
            params = (0..sections)
                .map(|j| j as f64 / (sections - 1) as f64)
                .collect()
        }
        _ => params.iter_mut().for_each(|t| *t /= rows as f64),
    }
    if let Some(j) = (1..sections).find(|&j| params[j] - params[j - 1] <= TOLERANCE) {
        return Err(Error::LoftSectionsCoincide(j - 1, j));
    }

    let degree = usize::min(3, sections - 1);
    let mut knots = vec![0.0; degree + 1];
    knots.extend(
        (1..sections - degree).map(|j| params[j..j + degree].iter().sum::<f64>() / degree as f64),
    );
    knots.extend(vec![1.0; degree + 1]);
    let knot_vec = KnotVec::from(knots);
    let interpolate = |points: Vec<Vector4>| -> BSplineCurve<Vector4> {
        let parameter_points: Vec<_> = params.iter().copied().zip(points).collect();
        BSplineCurve::interpole(knot_vec.clone(), parameter_points)
    };

    let surfaces = runs
        .iter()
        .map(|run| {
            let control_points: Vec<Vec<Vector4>> =
                (0..run[0].non_rationalized().control_points().len())
                    .map(|k| {
                        let points = run.iter().map(|c| *c.control_point(k)).collect();
                        interpolate(points).destruct().1
                    })
                    .collect();
            let knot_u = run[0].non_rationalized().knot_vec().clone();
            NurbsSurface::new(BSplineSurface::new(
                (knot_u, knot_vec.clone()),
                control_points,
            ))
        })
        .collect();
    let rail_curves = rails
        .iter()
        .map(|points| {
            let points = points.iter().map(|p| p.to_vec().extend(1.0)).collect();
            NurbsCurve::new(interpolate(points))
        })
        .collect();
    Ok((surfaces, rail_curves))
}

/// A path edge as the motion it gives the profile.
enum Segment {
    Line(Vector3),
    Arc {
        origin: Point3,
        axis: Vector3,
        angle: Rad<f64>,
        /// unit vector from the axis to the start of the arc
        outward: Vector3,
    },
    /// any other curve, followed by rotation-minimising frames at its parameter division
    Spline(Curve),
}

impl Segment {
    /// The motion of `curve`, with its unit tangents at the start and the end, unless it has no
    /// point there.
    fn of(curve: &Curve) -> Option<(Self, Vector3, Vector3)> {
        let (t0, t1) = curve.range_tuple();
        if !curve.is_resolved(t0) || !curve.is_resolved(t1) {
            return None;
        }
        let (der0, der1) = (curve.der(t0), curve.der(t1));
        let round = match curve {
            Curve::Conic(conic) => geometry::round_circle(conic),
            _ => None,
        };
        let segment = match (curve, round) {
            (Curve::Line(Line(p0, p1)), _) => Self::Line(p1 - p0),
            (_, Some((origin, radius, _))) => {
                let outward = curve.subs(t0) - origin;
                Self::Arc {
                    origin,
                    axis: outward.cross(der0).normalize(),
                    angle: Rad((t1 - t0) * der0.magnitude() / radius),
                    outward: outward.normalize(),
                }
            }
            _ => Self::Spline(curve.clone()),
        };
        Some((segment, der0.normalize(), der1.normalize()))
    }
}

/// The rigid motions from the frame at the start of `curve` to its rotation-minimising frames at
/// the parameters of its division at `tol`, the start excluded, by double reflection; and those
/// parameters. The motions do not depend on the choice of the first frame. Returns `None` if the
/// division needs a point that the curve lacks.
fn rotation_minimising_motions(curve: &Curve, tol: f64) -> Option<(Vec<f64>, Vec<Matrix4>)> {
    let (params, points) = curve.try_parameter_division(curve.range_tuple(), tol)?;
    let tangents: Vec<Vector3> = params.iter().map(|&t| curve.der(t).normalize()).collect();
    let frame = |x: Point3, t: Vector3, r: Vector3| {
        Matrix4::from_cols(
            r.extend(0.0),
            t.cross(r).extend(0.0),
            t.extend(0.0),
            x.to_homogeneous(),
        )
    };
    let t0 = tangents[0];
    let helper = match t0.x.abs() < 0.9 {
        true => Vector3::unit_x(),
        false => Vector3::unit_y(),
    };
    let mut r = t0.cross(helper).normalize();
    let start_inverse = frame(points[0], t0, r).invert().unwrap();
    let mut motions = Vec::with_capacity(params.len() - 1);
    for i in 0..params.len() - 1 {
        let v1 = points[i + 1] - points[i];
        let reflect1 = |v: Vector3| v - v1 * (2.0 * v1.dot(v) / v1.dot(v1));
        let (r_l, t_l) = (reflect1(r), reflect1(tangents[i]));
        let v2 = tangents[i + 1] - t_l;
        let c2 = v2.dot(v2);
        r = match c2.so_small() {
            true => r_l,
            false => r_l - v2 * (2.0 * v2.dot(r_l) / c2),
        };
        let t = tangents[i + 1];
        r = (r - t * t.dot(r)).normalize();
        motions.push(frame(points[i + 1], t, r) * start_inverse);
    }
    Some((params, motions))
}

/// The segments of `path` and whether it is closed.
fn path_segments(path: &Wire<Curve>) -> Result<(Vec<Segment>, bool)> {
    if path.is_empty() {
        return Err(errors::Error::EmptyWire.into());
    }
    let n = path.len();
    let closed = path.is_closed();
    let mut segments = Vec::with_capacity(n);
    let mut tangents = Vec::with_capacity(n);
    for edge in path.iter() {
        let (segment, start, end) =
            Segment::of(&edge.oriented_curve()).ok_or(Error::UnresolvedCurve)?;
        segments.push(segment);
        tangents.push((start, end));
    }
    let joints = if closed { n } else { n - 1 };
    for k in 1..=joints {
        let (prev, next) = (&path[k - 1], &path[k % n]);
        let (end, start) = (tangents[k - 1].1, tangents[k % n].0);
        let smooth = end.cross(start).so_small() && end.dot(start) > 0.0;
        let miter = segments.iter().all(|s| matches!(s, Segment::Line(_)))
            && matches!(
                (&segments[k - 1], &segments[k % n]),
                (Segment::Line(_), Segment::Line(_))
            )
            && end.dot(start) > -1. + TOLERANCE;
        if prev.back() != next.front() || (!smooth && !miter) {
            return Err(Error::PathNotSmooth(k % n));
        }
    }
    Ok((segments, closed))
}

/// A profile wire swept along a path: the faces, the moved profile at the end and the motion
/// that moved it.
struct SweptWire {
    faces: Vec<Face<Curve, Surface>>,
    wire: Wire<Curve>,
    motion: Matrix4,
}

/// Four points on every edge of `wire`, for checks against the path.
fn samples(wire: &Wire<Curve>) -> Result<Vec<Point3>> {
    let points = wire.iter().flat_map(|edge| {
        let curve = edge.curve();
        let (t0, t1) = curve.range_tuple();
        (0..4).map(move |i| curve.try_subs(t0 + (t1 - t0) * i as f64 / 4.0))
    });
    points.map(|p| p.ok_or(Error::UnresolvedCurve)).collect()
}

fn moved(wire: &Wire<Curve>, matrix: Matrix4) -> Wire<Curve> {
    wire.mapped(
        &GeometricMapping::<Point3>::mapping(matrix),
        &GeometricMapping::<Curve>::mapping(matrix),
    )
}

/// Sweeps `profile` along `segments`. On a closed path the last faces connect to `profile`
/// itself, which the motion must bring back onto it.
fn sweep_wire(
    profile: &Wire<Curve>,
    segments: &[Segment],
    closed: bool,
    tol: f64,
    start: Point3,
) -> Result<SweptWire> {
    if segments.iter().all(|s| matches!(s, Segment::Line(_)))
        && (closed
            || segments.windows(2).any(|pair| match pair {
                [Segment::Line(a), Segment::Line(b)] => !a.cross(*b).so_small(),
                _ => false,
            }))
    {
        return sweep_polyline(profile, segments, start, closed);
    }
    let mut faces = Vec::new();
    let mut wire = profile.clone();
    let mut total = Matrix4::identity();
    for (k, segment) in segments.iter().enumerate() {
        // the motion of the whole segment, and the profile at the interior frames of a spline
        let (matrix, interior) = match segment {
            Segment::Line(vector) => (Matrix4::from_translation(*vector), Vec::new()),
            Segment::Arc {
                origin,
                axis,
                angle,
                outward,
            } => {
                let reaches_axis = samples(&wire)?
                    .into_iter()
                    .any(|p| geometry::radial(p, *origin, *axis).dot(*outward) <= TOLERANCE);
                if reaches_axis {
                    return Err(Error::PathTooTight(k));
                }
                let matrix = Matrix4::from_translation(origin.to_vec())
                    * Matrix4::from_axis_angle(*axis, *angle)
                    * Matrix4::from_translation(-origin.to_vec());
                (matrix, Vec::new())
            }
            Segment::Spline(curve) => {
                let (params, motions) =
                    rotation_minimising_motions(curve, tol).ok_or(Error::UnresolvedCurve)?;
                let start = curve.subs(params[0]);
                let reach = samples(&wire)?
                    .into_iter()
                    .map(|p| p.distance(start))
                    .fold(0.0, f64::max);
                let too_tight = params.iter().any(|&t| {
                    let (der, der2) = (curve.der(t), curve.der2(t));
                    der.cross(der2).magnitude() * reach > der.magnitude().powi(3)
                });
                if too_tight {
                    return Err(Error::PathTooTight(k));
                }
                let (last, interior) = motions.split_last().unwrap();
                let interior = interior.iter().map(|&m| moved(&wire, m)).collect();
                (*last, interior)
            }
        };
        total = matrix * total;
        let moved = moved(&wire, matrix);
        let last = closed && k + 1 == segments.len();
        let next = match last {
            true => {
                let returns = moved
                    .vertex_iter()
                    .zip(profile.vertex_iter())
                    .all(|(v, w)| v.point().near(&w.point()));
                if !returns {
                    return Err(Error::ClosedPathNotPlanar);
                }
                profile.clone()
            }
            false => moved,
        };
        match segment {
            Segment::Line(vector) => faces.extend(topo_impls::connect_wires(
                &wire,
                &next,
                LineConnector.connector(),
                ExtrudeConnector { vector: *vector }.connector(),
            )),
            Segment::Arc {
                origin,
                axis,
                angle,
                ..
            } => faces.extend(topo_impls::connect_wires(
                &wire,
                &next,
                ArcConnector {
                    origin: *origin,
                    axis: *axis,
                    angle: *angle,
                }
                .connector(),
                RevoluteConnector {
                    origin: *origin,
                    axis: *axis,
                }
                .connector(),
            )),
            Segment::Spline(_) => {
                let mut sections = Vec::with_capacity(interior.len() + 2);
                sections.push(wire.clone());
                sections.extend(interior);
                sections.push(next.clone());
                faces.extend(try_loft_shell::<Curve, Surface>(&sections)?);
            }
        }
        wire = next;
    }
    Ok(SweptWire {
        faces,
        wire,
        motion: total,
    })
}

fn miter_section(
    profile: &Wire<Curve>,
    origin: Point3,
    axis: Vector3,
    direction: Vector3,
) -> Wire<Curve> {
    let normal = (axis + direction).normalize();
    let transverse = normal - axis * normal.dot(axis);
    let shear = Matrix4::from_cols(
        (Vector3::unit_x() - axis * transverse.x / normal.dot(axis)).extend(0.),
        (Vector3::unit_y() - axis * transverse.y / normal.dot(axis)).extend(0.),
        (Vector3::unit_z() - axis * transverse.z / normal.dot(axis)).extend(0.),
        Vector4::unit_w(),
    );
    moved(
        profile,
        Matrix4::from_translation(origin.to_vec())
            * shear
            * Matrix4::from_translation(-origin.to_vec()),
    )
}

fn sweep_polyline(
    profile: &Wire<Curve>,
    segments: &[Segment],
    mut origin: Point3,
    closed: bool,
) -> Result<SweptWire> {
    let vectors: Vec<_> = segments
        .iter()
        .map(|s| match s {
            Segment::Line(v) => *v,
            _ => unreachable!(),
        })
        .collect();
    let initial = if closed {
        miter_section(
            profile,
            origin,
            vectors[0].normalize(),
            vectors[vectors.len() - 1].normalize(),
        )
    } else {
        profile.clone()
    };
    let mut wire = initial.clone();
    let mut perpendicular = profile.clone();
    let mut faces = Vec::new();
    let mut total = Matrix4::identity();
    for (k, &vector) in vectors.iter().enumerate() {
        let axis = vector.normalize();
        let translate = Matrix4::from_translation(vector);
        origin += vector;
        perpendicular = moved(&perpendicular, translate);
        total = translate * total;
        let mut next = perpendicular.clone();
        if let Some(following) = vectors.get(k + 1).or_else(|| closed.then_some(&vectors[0])) {
            let direction = following.normalize();
            next = miter_section(&perpendicular, origin, axis, direction);
            let cross = axis.cross(direction);
            if !cross.so_small() {
                let rotation = Matrix4::from_translation(origin.to_vec())
                    * Matrix4::from_axis_angle(
                        cross.normalize(),
                        Rad(axis.dot(direction).clamp(-1., 1.).acos()),
                    )
                    * Matrix4::from_translation(-origin.to_vec());
                perpendicular = moved(&perpendicular, rotation);
                total = rotation * total;
            }
        }
        if closed && k + 1 == vectors.len() {
            if !next
                .vertex_iter()
                .zip(initial.vertex_iter())
                .all(|(v, w)| v.point().near(&w.point()))
            {
                return Err(Error::ClosedPathNotPlanar);
            }
            next = initial.clone();
        }
        let controls = |wire: &Wire<Curve>| -> Result<Vec<Point3>> {
            wire.iter()
                .map(|edge| {
                    let curve = edge
                        .oriented_curve()
                        .try_lift_up()
                        .ok_or(Error::NoNurbsForm)?;
                    if curve.control_points().iter().any(|p| p.w <= 0.) {
                        return Err(Error::NoNurbsForm);
                    }
                    Ok(curve
                        .control_points()
                        .iter()
                        .map(|p| p.to_point())
                        .collect::<Vec<_>>())
                })
                .collect::<Result<Vec<_>>>()
                .map(|points| points.into_iter().flatten().collect())
        };
        let from = controls(&wire)?;
        let to = controls(&next)?;
        if from
            .iter()
            .zip(&to)
            .any(|(a, b)| (*b - *a).dot(axis) <= TOLERANCE)
        {
            return Err(Error::PathTooTight(k));
        }
        let minimum = from
            .iter()
            .map(|p| p.to_vec().dot(axis))
            .fold(f64::INFINITY, f64::min);
        let maximum = to
            .iter()
            .map(|p| p.to_vec().dot(axis))
            .fold(f64::NEG_INFINITY, f64::max);
        let reach = maximum - minimum;
        faces.extend(topo_impls::connect_wires(
            &wire,
            &next,
            LineConnector.connector(),
            ExtrudeConnector {
                vector: axis * reach,
            }
            .connector(),
        ));
        wire = next;
    }
    Ok(SweptWire {
        faces,
        wire,
        motion: total,
    })
}

/// Sweeps `profile` along `path`, carrying it rigidly with the path's tangent. Each line of the
/// path translates it, open and closed polyline corners use a shared bisector miter, and each circular arc revolves it about the arc's axis, so lines give
/// `Surface::Extruded` faces and arcs `Surface::RevolutedCurve` faces, all exact. Any other path
/// edge is followed by rotation-minimising frames at its parameter division at `tol`, the
/// profile is copied to each frame and [`try_loft_shell`] skins through the copies, one NURBS face
/// per profile edge; this is the only place `tol` enters. The path must be continuous and tangent
/// continuous at its vertices except for polyline corners, and the profile is taken to sit
/// at its start. Consecutive segments
/// share the moved profile, so the result is one shell with one face per profile edge and path
/// edge, in path order. A closed path closes the shell onto the profile itself, which it must
/// bring back to where it started: planar closed paths do. A closed path of a single spline edge
/// is a closed loft and rejected as such.
/// # Failures
/// - [`Error::UnresolvedCurve`] when the path or the profile has no point where the sweep needs one
/// - [`Error::PathNotSmooth`] naming a gap, reversal, or unsupported curved-path corner
/// - [`Error::PathTooTight`] naming a collapsed polyline miter, an arc whose axis the profile reaches, or a spline whose
///   radius of curvature at a division point is less than the profile's reach from the path
/// - [`Error::ClosedPathNotPlanar`] when the profile does not return to its start
/// - those of [`try_loft_shell`] on a spline edge
pub fn sweep_wire_along_wire(
    profile: &Wire<Curve>,
    path: &Wire<Curve>,
    tol: f64,
) -> Result<Shell<Curve, Surface>> {
    let (segments, closed) = path_segments(path)?;
    Ok(sweep_wire(
        profile,
        &segments,
        closed,
        tol,
        path.front_vertex().unwrap().point(),
    )?
    .faces
    .into_iter()
    .collect())
}

/// Sweeps the face `profile` along `path` into a solid: [`sweep_wire_along_wire`] on every
/// boundary of the face, capped with the face and its moved copy when the path is open. The
/// normal of the face should point along the path's tangent at its start for outward faces.
/// # Failures
/// Those of [`sweep_wire_along_wire`], and a topological error when the shell is not closed.
/// # Examples
/// ```
/// use truck_modeling::*;
/// use std::f64::consts::PI;
/// // a disc facing `+x` at the origin, swept along a line and then a quarter turn to the left
/// let vertex = builder::vertex(Point3::new(0.0, 0.0, 0.4));
/// let circle: Wire = builder::rsweep(&vertex, Point3::origin(), Vector3::unit_x(), Rad(7.0), 3);
/// let disc: Face = builder::try_attach_plane(&[circle]).unwrap();
/// let v0 = builder::vertex(Point3::origin());
/// let v1 = builder::vertex(Point3::new(1.0, 0.0, 0.0));
/// let v2 = builder::vertex(Point3::new(2.0, 1.0, 0.0));
/// let path: Wire = wire![
///     builder::line(&v0, &v1),
///     builder::circle_arc(&v1, &v2, Point3::new(1.0 + f64::sqrt(0.5), 1.0 - f64::sqrt(0.5), 0.0)),
/// ];
/// let pipe = builder::sweep_along_wire(&disc, &path, 0.01).unwrap();
/// assert_eq!(pipe.boundaries()[0].len(), 8);
/// ```
pub fn sweep_along_wire(
    profile: &Face<Curve, Surface>,
    path: &Wire<Curve>,
    tol: f64,
) -> Result<Solid<Curve, Surface>> {
    let (segments, closed) = path_segments(path)?;
    let mut shell = Shell::new();
    let mut far = Vec::new();
    let mut total = Matrix4::identity();
    for wire in profile.boundaries() {
        let swept = sweep_wire(
            &wire,
            &segments,
            closed,
            tol,
            path.front_vertex().unwrap().point(),
        )?;
        shell.extend(swept.faces);
        far.push(swept.wire);
        total = swept.motion;
    }
    if !closed {
        shell.push(profile.inverse());
        let surface = profile.oriented_surface().transformed(total);
        shell.push(Face::new(far, surface));
    }
    Ok(Solid::try_new(vec![shell])?)
}

/// Translates a planar profile along an open path without rotating it. Exact tensor-product
/// NURBS surfaces retain the profile and path curves. The path must advance along the profile
/// normal; sampled tangent reversals or tangencies are rejected as local folds.
///
/// # Errors
/// Returns an error for invalid tolerance, nonplanar profiles, discontinuous paths, local
/// folds, curves without an exact NURBS form or without a point where the sweep needs one. This is
/// not a global collision test.
pub fn sweep_along_wire_fixed(
    profile: &Face<Curve, Surface>,
    path: &Wire<Curve>,
    tol: f64,
) -> Result<Solid<Curve, Surface>> {
    if !tol.is_finite() || tol < TOLERANCE {
        return Err(Error::InvalidSweepTolerance);
    }
    let (_, closed) = path_segments(path)?;
    if closed {
        return Err(Error::FixedSweepFold(0));
    }
    let Some((crate::Elementary::Plane(plane), orientation)) =
        profile.oriented_surface().elementary()
    else {
        return Err(Error::WireNotInOnePlane);
    };
    let normal = plane.normal() * if orientation { 1.0 } else { -1.0 };
    let mut shell = Shell::new();
    let mut far = Vec::new();
    let mut total = Vector3::zero();
    for boundary in profile.boundaries() {
        let mut wire = boundary;
        total = Vector3::zero();
        for (index, edge) in path.iter().enumerate() {
            let curve = edge.oriented_curve();
            let (a, b) = curve.range_tuple();
            let division = curve.try_parameter_division((a, b), tol);
            let mut parameters = division.ok_or(Error::UnresolvedCurve)?.0;
            parameters.extend((0..=64).map(|i| a + (b - a) * i as f64 / 64.0));
            if !parameters.iter().all(|&t| curve.is_resolved(t)) {
                return Err(Error::UnresolvedCurve);
            }
            if parameters
                .iter()
                .any(|&t| curve.der(t).dot(normal) <= TOLERANCE)
            {
                return Err(Error::FixedSweepFold(index));
            }
            let start = curve.subs(a);
            let offset = curve.subs(b) - start;
            let next = moved(&wire, Matrix4::from_translation(offset));
            let rails = wire
                .iter()
                .zip(&next)
                .map(|(edge, end)| {
                    Edge::new(
                        edge.front(),
                        end.front(),
                        curve.transformed(Matrix4::from_translation(edge.front().point() - start)),
                    )
                })
                .collect::<Vec<_>>();
            let path_curve = curve.try_lift_up().ok_or(Error::NoNurbsForm)?;
            for i in 0..wire.len() {
                let profile_curve = wire[i]
                    .oriented_curve()
                    .try_lift_up()
                    .ok_or(Error::NoNurbsForm)?;
                let control = profile_curve
                    .control_points()
                    .iter()
                    .map(|p| {
                        path_curve
                            .control_points()
                            .iter()
                            .map(|q| {
                                let point =
                                    p.truncate() / p.w + q.truncate() / q.w - start.to_vec();
                                point.extend(1.0) * (p.w * q.w)
                            })
                            .collect()
                    })
                    .collect();
                let surface = NurbsSurface::new(BSplineSurface::new(
                    (
                        profile_curve.knot_vec().clone(),
                        path_curve.knot_vec().clone(),
                    ),
                    control,
                ));
                let sides = wire![
                    wire[i].clone(),
                    rails[(i + 1) % wire.len()].clone(),
                    next[i].inverse(),
                    rails[i].inverse()
                ];
                shell.push(Face::try_new(vec![sides], Surface::NurbsSurface(surface))?);
            }
            total += offset;
            wire = next;
        }
        far.push(wire);
    }
    shell.push(profile.inverse());
    shell.push(Face::new(
        far,
        profile
            .oriented_surface()
            .transformed(Matrix4::from_translation(total)),
    ));
    Ok(Solid::try_new(vec![shell])?)
}

#[cfg(test)]
mod partial_torus {
    use crate::*;
    fn test_surface_orientation(surface: &Surface, sign: f64) {
        let rev = match surface {
            Surface::Plane(_) => return,
            Surface::RevolutedCurve(rev) => rev,
            _ => panic!(),
        };
        let (Some((u0, u1)), Some((v0, v1))) = rev.try_range_tuple() else {
            panic!();
        };
        let (u, v) = ((u0 + u1) / 2.0, (v0 + v1) / 2.0);
        let p = surface.subs(u, v);
        let q = Point3::from_vec(Vector3::new(p.x, p.y, 0.0).normalize() * 0.75);
        let n0 = sign * (p - q).normalize();
        let n1 = surface.normal(u, v);
        assert_near!(n0, n1)
    }

    fn test_boundary_orientation(face: &Face) {
        let surface = face.oriented_surface();
        let boundary = face.boundaries().pop().unwrap();
        let vec = boundary
            .iter()
            .flat_map(|edge| {
                let curve = edge.oriented_curve();
                let (t0, t1) = curve.range_tuple();
                [curve.subs(t0), curve.subs((t0 + t1) / 2.0), curve.subs(t1)]
            })
            .map(|p| surface.search_parameter(p, None, 100).unwrap())
            .collect::<Vec<_>>();
        let area = vec.windows(2).fold(0.0, |sum, v| {
            let ((u0, v0), (u1, v1)) = (v[0], v[1]);
            sum + (u0 + u1) * (v1 - v0)
        });
        assert!(area > 0.0)
    }

    fn test_shell(shell: &Shell, sign: f64) {
        shell.iter().for_each(|face| {
            test_boundary_orientation(face);
            test_surface_orientation(&face.oriented_surface(), sign);
        })
    }

    #[test]
    fn partial_torus() {
        let v = builder::vertex(Point3::new(0.5, 0.0, 0.0));
        let w = builder::rsweep(
            &v,
            Point3::new(0.75, 0.0, 0.0),
            Vector3::unit_y(),
            Rad(7.0),
            2,
        );
        let face = builder::try_attach_plane(&[w]).unwrap();
        test_shell(&shell![face.clone()], 1.0);
        let torus = builder::rsweep(&face, Point3::origin(), Vector3::unit_z(), Rad(2.0), 1);
        test_shell(&torus.boundaries()[0], 1.0);
        assert!(torus.is_geometric_consistent());
        let torus = builder::rsweep(&face, Point3::origin(), Vector3::unit_z(), Rad(5.0), 2);
        test_shell(&torus.boundaries()[0], 1.0);
        assert!(torus.is_geometric_consistent());
        let torus = builder::rsweep(&face, Point3::origin(), Vector3::unit_z(), Rad(-2.0), 1);
        test_shell(&torus.boundaries()[0], -1.0);
        assert!(torus.is_geometric_consistent());
        let torus = builder::rsweep(&face, Point3::origin(), Vector3::unit_z(), Rad(-5.0), 2);
        test_shell(&torus.boundaries()[0], -1.0);
        assert!(torus.is_geometric_consistent());
    }
}
