use super::*;
use derive_more::{From, TryInto};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;
#[doc(hidden)]
pub use truck_geometry::prelude::{algo, inv_or_zero};
pub use truck_geometry::{decorators::*, nurbs::*, specifieds::*};

/// 3-dimensional curve
#[derive(
    Clone,
    Debug,
    Serialize,
    Deserialize,
    From,
    TryInto,
    ParametricCurve,
    BoundedCurve,
    ParameterDivision1D,
    Cut,
    Invertible,
    SearchNearestParameterD1,
    SearchParameterD1,
)]
pub enum Curve {
    /// line
    Line(Line<Point3>),
    /// 3-dimensional B-spline curve
    BSplineCurve(BSplineCurve<Point3>),
    /// 3-dimensional NURBS curve
    NurbsCurve(NurbsCurve<Vector4>),
    /// circle, circular arc, ellipse or elliptical arc, kept exact
    Conic(Processor<TrimmedCurve<UnitCircle<Point3>>, Matrix4>),
    /// Curve in the parameter space of a surface, including blend contact curves.
    PCurve(PCurve<BSplineCurve<Point2>, Box<Surface>>),
    /// intersection curve
    IntersectionCurve(IntersectionCurve<Box<Curve>, Box<Surface>, Box<Surface>>),
}

macro_rules! derive_curve_method {
    ($curve: expr, $method: expr, $($ver: ident),*) => {
        match $curve {
            Curve::Line(got) => $method(got, $($ver), *),
            Curve::BSplineCurve(got) => $method(got, $($ver), *),
            Curve::NurbsCurve(got) => $method(got, $($ver), *),
            Curve::Conic(got) => $method(got, $($ver), *),
            Curve::PCurve(got) => $method(got, $($ver), *),
            Curve::IntersectionCurve(got) => $method(got, $($ver), *),
        }
    };
}

macro_rules! derive_curve_self_method {
    ($curve: expr, $method: expr, $($ver: ident),*) => {
        match $curve {
            Curve::Line(got) => Curve::Line($method(got, $($ver), *)),
            Curve::BSplineCurve(got) => Curve::BSplineCurve($method(got, $($ver), *)),
            Curve::NurbsCurve(got) => Curve::NurbsCurve($method(got, $($ver), *)),
            Curve::Conic(got) => Curve::Conic($method(got, $($ver), *)),
            Curve::PCurve(got) => Curve::PCurve($method(got, $($ver), *)),
            Curve::IntersectionCurve(got) => Curve::IntersectionCurve($method(got, $($ver), *)),
        }
    };
}

impl Transformed<Matrix4> for Curve {
    fn transform_by(&mut self, trans: Matrix4) {
        derive_curve_method!(self, Transformed::transform_by, trans);
    }
    fn transformed(&self, trans: Matrix4) -> Self {
        derive_curve_self_method!(self, Transformed::transformed, trans)
    }
}

impl From<IntersectionCurve<BSplineCurve<Point3>, Surface, Surface>> for Curve {
    fn from(c: IntersectionCurve<BSplineCurve<Point3>, Surface, Surface>) -> Curve {
        let (surface0, surface1, leader) = c.destruct();
        if let Some(curve) = ruled_intersection::exact(&surface0, &surface1, &leader) {
            return curve;
        }
        Curve::IntersectionCurve(IntersectionCurve::new(
            Box::new(surface0),
            Box::new(surface1),
            Box::new(leader.into()),
        ))
    }
}

impl ToSameGeometry<Curve> for Line<Point3> {
    #[inline]
    fn to_same_geometry(&self) -> Curve { Curve::from(*self) }
}

impl ToSameGeometry<Curve> for Processor<TrimmedCurve<UnitCircle<Point3>>, Matrix4> {
    #[inline]
    fn to_same_geometry(&self) -> Curve { Curve::Conic(*self) }
}

impl ToSameGeometry<Curve> for BSplineCurve<Point3> {
    #[inline]
    fn to_same_geometry(&self) -> Curve { Curve::from(self.clone()) }
}

impl Curve {
    /// Into non-ratinalized 4-dimensional B-spline curve
    pub fn lift_up(&self) -> BSplineCurve<Vector4> {
        self.try_lift_up()
            .expect("curve has no NURBS form for homotopy")
    }
    /// The non-rationalized 4-dimensional B-spline form.
    /// Returns `None` for intersection curves and curves defined in surface parameter space.
    pub fn try_lift_up(&self) -> Option<BSplineCurve<Vector4>> {
        Some(match self {
            Curve::Line(curve) => Curve::BSplineCurve((*curve).into()).lift_up(),
            Curve::BSplineCurve(curve) => BSplineCurve::new(
                curve.knot_vec().clone(),
                curve
                    .control_points()
                    .iter()
                    .map(|pt| pt.to_vec().extend(1.0))
                    .collect(),
            ),
            Curve::NurbsCurve(curve) => curve.non_rationalized().clone(),
            Curve::Conic(curve) => conic_to_nurbs(curve).into_non_rationalized(),
            Curve::IntersectionCurve(_) | Curve::PCurve(_) => return None,
        })
    }
}

impl TryFrom<&Curve> for NurbsCurve<Vector4> {
    type Error = errors::Error;
    fn try_from(curve: &Curve) -> Result<Self> {
        curve
            .try_lift_up()
            .map(NurbsCurve::new)
            .ok_or(errors::Error::NoNurbsForm)
    }
}

impl ToSameGeometry<Curve> for NurbsCurve<Vector4> {
    fn to_same_geometry(&self) -> Curve { Curve::NurbsCurve(self.clone()) }
}

impl ToSameGeometry<Surface> for NurbsSurface<Vector4> {
    fn to_same_geometry(&self) -> Surface { Surface::NurbsSurface(self.clone()) }
}

/// 3-dimensional surfaces
#[derive(
    Clone,
    Debug,
    Serialize,
    Deserialize,
    From,
    TryInto,
    ParametricSurface,
    ParameterDivision2D,
    Invertible,
)]
pub enum Surface {
    /// Plane
    Plane(Plane),
    /// 3-dimensional B-spline surface
    BSplineSurface(BSplineSurface<Point3>),
    /// 3-dimensional NURBS Surface
    NurbsSurface(NurbsSurface<Vector4>),
    /// Spherical corner patch, with placement and orientation.
    Sphere(Processor<Sphere, Matrix4>),
    /// Rolling-ball blend, retaining its contact surfaces and parameter curves.
    Fillet(Processor<ApproxFilletSurface<Box<Surface>, Box<Surface>>, Matrix4>),
    /// revoluted curve
    RevolutedCurve(Processor<RevolutedCurve<Curve>, Matrix4>),
    /// curve swept along a vector, kept exact
    Extruded(ExtrudedCurve<Curve, Vector3>),
}

macro_rules! derive_surface_method {
    ($surface: expr, $method: expr, $($ver: ident),*) => {
        match $surface {
            Self::Plane(got) => $method(got, $($ver), *),
            Self::Sphere(got) => $method(got, $($ver), *),
            Self::Fillet(got) => $method(got, $($ver), *),
            Self::BSplineSurface(got) => $method(got, $($ver), *),
            Self::NurbsSurface(got) => $method(got, $($ver), *),
            Self::RevolutedCurve(got) => $method(got, $($ver), *),
            Self::Extruded(got) => $method(got, $($ver), *),
        }
    };
}

macro_rules! derive_surface_self_method {
    ($surface: expr, $method: expr, $($ver: ident),*) => {
        match $surface {
            Self::Plane(got) => Self::Plane($method(got, $($ver), *)),
            Self::Sphere(got) => Self::Sphere($method(got, $($ver), *)),
            Self::Fillet(got) => Self::Fillet($method(got, $($ver), *)),
            Self::BSplineSurface(got) => Self::BSplineSurface($method(got, $($ver), *)),
            Self::NurbsSurface(got) => Self::NurbsSurface($method(got, $($ver), *)),
            Self::RevolutedCurve(got) => Self::RevolutedCurve($method(got, $($ver), *)),
            Self::Extruded(got) => Self::Extruded($method(got, $($ver), *)),
        }
    };
}

impl ParametricSurface3D for Surface {
    #[inline(always)]
    fn normal(&self, u: f64, v: f64) -> Vector3 {
        derive_surface_method!(self, ParametricSurface3D::normal, u, v)
    }
}

impl Transformed<Matrix4> for Surface {
    fn transform_by(&mut self, trans: Matrix4) {
        derive_surface_method!(self, Transformed::transform_by, trans);
    }
    fn transformed(&self, trans: Matrix4) -> Self {
        derive_surface_self_method!(self, Transformed::transformed, trans)
    }
}

impl IncludeCurve<Curve> for Surface {
    #[inline(always)]
    fn include(&self, curve: &Curve) -> bool {
        match self {
            Surface::Sphere(_) | Surface::Fillet(_) => sampled_include(self, curve),
            Surface::Plane(surface) => include_curve(surface, curve),
            Surface::BSplineSurface(surface) => include_curve(surface, curve),
            Surface::NurbsSurface(surface) => include_curve(surface, curve),
            Surface::RevolutedCurve(surface) => {
                let Some(inverse) = surface.transform().invert() else {
                    return false;
                };
                let local_curve = curve.transformed(inverse);
                let (origin, axis) = (surface.origin(), surface.axis());
                match surface.entity_curve() {
                    &Curve::Line(entity) => {
                        let entity = BSplineCurve::from(entity);
                        include_curve(
                            &RevolutedCurve::by_revolution(&entity, origin, axis),
                            &local_curve,
                        )
                    }
                    Curve::BSplineCurve(entity) => include_curve(
                        &RevolutedCurve::by_revolution(entity, origin, axis),
                        &local_curve,
                    ),
                    Curve::NurbsCurve(entity) => include_curve(
                        &RevolutedCurve::by_revolution(entity, origin, axis),
                        &local_curve,
                    ),
                    Curve::Conic(entity) => {
                        let entity = conic_to_nurbs(entity);
                        include_curve(
                            &RevolutedCurve::by_revolution(&entity, origin, axis),
                            &local_curve,
                        )
                    }
                    Curve::IntersectionCurve(_) | Curve::PCurve(_) => {
                        sampled_include(surface, curve)
                    }
                }
            }
            Surface::Extruded(surface) if conic_extrusion_inclusion_supported(surface) => {
                conic_extrusion_include(surface, curve)
            }
            Surface::Extruded(surface) => match surface.entity_curve().try_lift_up() {
                Some(_) => include_curve(&extruded_to_nurbs(surface), curve),
                None => sampled_include(surface, curve),
            },
        }
    }
}

fn include_curve<S>(surface: &S, curve: &Curve) -> bool
where S: IncludeCurve<BSplineCurve<Point3>>
        + IncludeCurve<NurbsCurve<Vector4>>
        + SearchParameter<D2, Point = Point3>
        + ParametricSurface3D {
    match curve {
        &Curve::Line(curve) => surface.include(&BSplineCurve::from(curve)),
        Curve::BSplineCurve(curve) => surface.include(curve),
        Curve::NurbsCurve(curve) => surface.include(curve),
        Curve::Conic(curve) => surface.include(&conic_to_nurbs(curve)),
        Curve::IntersectionCurve(_) | Curve::PCurve(_) => sampled_include(surface, curve),
    }
}

/// The extruded curve as a NURBS surface, for the curve inclusion test.
fn extruded_to_nurbs(surface: &ExtrudedCurve<Curve, Vector3>) -> NurbsSurface<Vector4> {
    let curve0 = surface.entity_curve();
    let curve1 = curve0.transformed(Matrix4::from_translation(surface.extruding_vector()));
    NurbsSurface::new(BSplineSurface::homotopy(curve0.lift_up(), curve1.lift_up()))
}

#[inline(always)]
fn conic_to_nurbs(
    curve: &Processor<TrimmedCurve<UnitCircle<Point3>>, Matrix4>,
) -> NurbsCurve<Vector4> {
    curve.to_same_geometry()
}

impl IncludeCurve<Curve> for Plane {
    fn include(&self, curve: &Curve) -> bool {
        let Some(lifted) = curve.try_lift_up() else {
            return sampled_include(self, curve);
        };
        lifted.control_points().iter().all(|v| {
            let p = v.to_point();
            self.search_parameter(p, None, 1).is_some()
        })
    }
}

impl ToSameGeometry<Surface> for Plane {
    fn to_same_geometry(&self) -> Surface { (*self).into() }
}

impl ToSameGeometry<Surface> for RevolutedCurve<Curve> {
    fn to_same_geometry(&self) -> Surface { Surface::RevolutedCurve(Processor::new(self.clone())) }
}

impl SearchParameter<D2> for Surface {
    type Point = Point3;
    fn search_parameter<H: Into<SPHint2D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        let hint = hint.into();
        if matches!(hint, SPHint2D::None) {
            if let Surface::RevolutedCurve(surface) = self {
                if let Some(parameter) = revolved_cylinder_parameter(surface, point) {
                    return parameter;
                }
            }
        }
        if let Surface::Extruded(surface) = self {
            let reference = match hint {
                SPHint2D::None => Some(None),
                SPHint2D::Parameter(u, _) => Some(Some(u)),
                SPHint2D::Range(_, _) => None,
            };
            if let Some(reference) = reference {
                if let Some((u, v)) = conic_extrusion_search_hint(surface, point, reference) {
                    if surface.subs(u, v).near(&point) {
                        return Some((u, v));
                    }
                }
            }
        }
        derive_surface_method!(
            self,
            SearchParameter::<D2>::search_parameter,
            point,
            hint,
            trials
        )
    }
}

/// A revolved axial line admits an exact inverse, including an immediate off-surface test.
/// The outer option distinguishes other surfaces, which still need the general search.
fn revolved_cylinder_parameter(
    surface: &Processor<RevolutedCurve<Curve>, Matrix4>,
    point: Point3,
) -> Option<Option<(f64, f64)>> {
    let revolved = surface.entity();
    let Curve::Line(Line(start, end)) = revolved.entity_curve() else {
        return None;
    };
    let axis = revolved.axis();
    let direction = end - start;
    if direction.cross(axis) != Vector3::zero() {
        return None;
    }
    let length = direction.dot(axis);
    if !length.is_finite() || length == 0.0 {
        return None;
    }
    let local = surface.transform().invert()?.transform_point(point);
    let radial = |p: Point3| {
        let delta = p - revolved.origin();
        delta - axis * delta.dot(axis)
    };
    let (a, b) = (radial(*start), radial(local));
    if a.magnitude2() == 0.0 || b.magnitude2() == 0.0 {
        return None;
    }
    let u = (local - start).dot(axis) / length;
    let v = axis.dot(a.cross(b)).atan2(a.dot(b)).rem_euclid(TAU);
    Some(
        revolved
            .subs(u, v)
            .near(&local)
            .then_some(if surface.orientation() {
                (u, v)
            } else {
                (v, u)
            }),
    )
}

impl SearchNearestParameter<D2> for Surface {
    type Point = Point3;
    fn search_nearest_parameter<H: Into<SPHint2D>>(
        &self,
        point: Point3,
        hint: H,
        trials: usize,
    ) -> Option<(f64, f64)> {
        match self {
            Surface::Sphere(surface) => surface.search_nearest_parameter(point, hint, trials),
            Surface::Fillet(surface) => surface.search_nearest_parameter(point, hint, trials),
            Surface::Plane(plane) => plane.search_nearest_parameter(point, hint, trials),
            Surface::BSplineSurface(bspsurface) => {
                bspsurface.search_nearest_parameter(point, hint, trials)
            }
            Surface::NurbsSurface(surface) => surface.search_nearest_parameter(point, hint, trials),
            Surface::RevolutedCurve(rotted) => {
                let hint = hint.into();
                // A surface of revolution reduces nearest search to its meridian curve.
                // Preserve the world-space grid for affine distortions and range hints.
                if matches!(hint, SPHint2D::None) && similarity(rotted.transform()) {
                    if let Some(parameter) = rotted.search_nearest_parameter(point, hint, trials) {
                        return Some(parameter);
                    }
                }
                let hint = match hint {
                    SPHint2D::Parameter(hint0, hint1) => (hint0, hint1),
                    SPHint2D::Range(x, y) => algo::surface::presearch(rotted, point, (x, y), 100),
                    SPHint2D::None => {
                        algo::surface::presearch(rotted, point, rotted.range_tuple(), 100)
                    }
                };
                algo::surface::search_nearest_parameter(rotted, point, hint, trials)
            }
            Surface::Extruded(surface) => {
                let hint = hint.into();
                if matches!(hint, SPHint2D::None) {
                    if let Some(seed) = conic_extrusion_search_hint(surface, point, None) {
                        if right_circular_extrusion(surface)
                            || surface.subs(seed.0, seed.1).near(&point)
                        {
                            if let Some(parameter) = algo::surface::search_nearest_parameter(
                                surface, point, seed, trials,
                            ) {
                                return Some(parameter);
                            }
                        }
                    }
                }
                surface.search_nearest_parameter(point, hint, trials)
            }
        }
    }
}

fn similarity(transform: &Matrix4) -> bool {
    let columns = [
        transform.x.truncate(),
        transform.y.truncate(),
        transform.z.truncate(),
    ];
    let scale2 = columns[0].magnitude2();
    scale2.is_finite()
        && scale2 > 0.0
        && transform.x.w == 0.0
        && transform.y.w == 0.0
        && transform.z.w == 0.0
        && transform.w.w == 1.0
        && columns
            .iter()
            .all(|column| (column.magnitude2() - scale2).abs() <= scale2 * 1.0e-12)
        && [(0, 1), (0, 2), (1, 2)]
            .iter()
            .all(|&(i, j)| columns[i].dot(columns[j]).abs() <= scale2 * 1.0e-12)
}

fn right_circular_extrusion(surface: &ExtrudedCurve<Curve, Vector3>) -> bool {
    let Curve::Conic(conic) = surface.entity_curve() else {
        return false;
    };
    let matrix = conic.transform();
    let x = matrix.x.truncate() / matrix.w.w;
    let y = matrix.y.truncate() / matrix.w.w;
    let axis = surface.extruding_vector();
    let (xx, yy, aa) = (x.magnitude2(), y.magnitude2(), axis.magnitude2());
    [xx, yy, aa].iter().all(|v| v.is_finite() && *v > 0.)
        && (xx - yy).abs() <= 1e-12 * xx.max(yy)
        && x.dot(y).abs() <= 1e-12 * xx.sqrt() * yy.sqrt()
        && x.dot(axis).abs() <= 1e-12 * xx.sqrt() * aa.sqrt()
        && y.dot(axis).abs() <= 1e-12 * yy.sqrt() * aa.sqrt()
}

/// An affine conic-frame seed; other extrusions retain the general search.
fn conic_extrusion_search_hint(
    surface: &ExtrudedCurve<Curve, Vector3>,
    point: Point3,
    reference: Option<f64>,
) -> Option<(f64, f64)> {
    let Curve::Conic(circle) = surface.entity_curve() else {
        return None;
    };
    let matrix = circle.transform();
    let weight = matrix.w.w;
    if matrix.x.w != 0.0 || matrix.y.w != 0.0 || !weight.is_finite() || weight == 0.0 {
        return None;
    }
    let x = matrix.x.truncate() / weight;
    let y = matrix.y.truncate() / weight;
    let axis = surface.extruding_vector();
    let inverse = Matrix3::from_cols(x, y, axis).invert()?;
    let delta = point - Point3::from_vec(matrix.w.truncate() / weight);
    let local = inverse * delta;
    let (px, py, v) = (local.x, local.y, local.z);
    if ![px, py, v].iter().all(|v| v.is_finite()) || (px == 0.0 && py == 0.0) {
        return None;
    }
    let (a, b) = circle.range_tuple();
    let mut u = py.atan2(px);
    if !circle.orientation() {
        u = a + b - u;
    }
    u += ((reference.unwrap_or_else(|| a.midpoint(b)) - u) / TAU).round() * TAU;
    if u < a - TOLERANCE || u > b + TOLERANCE {
        return None;
    }
    u = u.clamp(a, b);
    Some((u, v))
}

fn conic_extrusion_inclusion_supported(surface: &ExtrudedCurve<Curve, Vector3>) -> bool {
    let (a, b) = surface.entity_curve().range_tuple();
    conic_extrusion_search_hint(surface, surface.subs(a.midpoint(b), 0.5), None).is_some()
}

fn conic_extrusion_include(surface: &ExtrudedCurve<Curve, Vector3>, curve: &Curve) -> bool {
    let includes = |point| {
        conic_extrusion_search_hint(surface, point, None).is_some_and(|(u, v)| {
            (-TOLERANCE..=1.0 + TOLERANCE).contains(&v) && surface.subs(u, v).near(&point)
        })
    };
    if let Some(lifted) = curve.try_lift_up() {
        // Keep the NURBS inclusion test's knot-span sampling, but evaluate the
        // exact conic extrusion directly to avoid an ill-conditioned surface solve.
        let (knots, _) = lifted.knot_vec().to_single_multi();
        let degree = lifted.degree().max(1) * 6;
        includes(lifted.front().to_point())
            && knots.windows(2).all(|span| {
                (1..=degree).all(|i| {
                    let t = span[0] + (span[1] - span[0]) * i as f64 / degree as f64;
                    includes(lifted.subs(t).to_point())
                })
            })
    } else {
        let (a, b) = curve.range_tuple();
        (0..=32).all(|i| {
            curve
                .try_subs(a + (b - a) * i as f64 / 32.0)
                .is_some_and(includes)
        })
    }
}

impl TryFrom<HomotopySurface<Curve, Curve>> for Surface {
    type Error = errors::Error;
    fn try_from(surface: HomotopySurface<Curve, Curve>) -> Result<Self> {
        let lift = |curve: &Curve| curve.try_lift_up().ok_or(errors::Error::NoNurbsForm);
        let homotopy = BSplineSurface::homotopy(lift(surface.curve0())?, lift(surface.curve1())?);
        Ok(NurbsSurface::new(homotopy).into())
    }
}

impl ToSameGeometry<Surface> for HomotopySurface<Curve, Curve> {
    fn to_same_geometry(&self) -> Surface {
        Surface::try_from(self.clone()).expect("curve has no NURBS form for homotopy")
    }
}

impl ToSameGeometry<Surface> for ExtrudedCurve<Curve, Vector3> {
    fn to_same_geometry(&self) -> Surface {
        let (curve0, vector) = (self.entity_curve(), self.extruding_vector());
        let trsl = Matrix4::from_translation(vector);
        let curve1 = self.entity_curve().transformed(trsl);
        match (curve0, &curve1) {
            (Curve::Line(line), Curve::Line(_)) => {
                Plane::new(line.0, line.1, line.0 + vector).into()
            }
            (Curve::BSplineCurve(curve0), Curve::BSplineCurve(curve1)) => {
                BSplineSurface::homotopy(curve0.clone(), curve1.clone()).into()
            }
            (Curve::NurbsCurve(curve0), Curve::NurbsCurve(curve1)) => {
                NurbsSurface::new(BSplineSurface::homotopy(
                    curve0.non_rationalized().clone(),
                    curve1.non_rationalized().clone(),
                ))
                .into()
            }
            (Curve::Conic(_), Curve::Conic(_)) => Surface::Extruded(self.clone()),
            (Curve::IntersectionCurve(_) | Curve::PCurve(_), _) => Surface::Extruded(self.clone()),
            _ => unreachable!(),
        }
    }
}

/// An elementary surface recognised by [`Surface::elementary`], with its parameters.
///
/// Each variant has a canonical normal: the plane's own normal, away from the axis for the
/// cylinder and the cone, away from the centre for the sphere, away from the tube centre for
/// the torus. These are the normals of the corresponding STEP entities.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Elementary {
    /// plane
    Plane(Plane),
    /// cylinder of radius `radius` around the line through `origin` along `axis`
    Cylinder {
        /// a point on the axis
        origin: Point3,
        /// unit direction of the axis
        axis: Vector3,
        /// radius
        radius: f64,
    },
    /// the nappe of a cone opening from `apex` along `axis`
    Cone {
        /// apex
        apex: Point3,
        /// unit direction from the apex into the nappe the surface lies on
        axis: Vector3,
        /// angle between the axis and the generator, in `(0, π/2)`
        half_angle: Rad<f64>,
    },
    /// sphere
    Sphere {
        /// centre
        center: Point3,
        /// radius
        radius: f64,
    },
    /// torus around the line through `center` along `axis`
    Torus {
        /// centre
        center: Point3,
        /// unit direction of the axis
        axis: Vector3,
        /// distance from the centre to the tube centre
        major: f64,
        /// radius of the tube
        minor: f64,
    },
}

impl Surface {
    /// The elementary surface this is, and whether the surface normal points the canonical
    /// way of [`Elementary`]. `None` for anything else.
    ///
    /// Recognised: a plane; a stored sphere under a similarity transform; an extruded round circle along its own axis; a revolved line
    /// parallel to the axis (cylinder), perpendicular to it (plane) or meeting it (cone); a
    /// revolved round circle in a plane through the axis, centred on the axis (sphere) or off
    /// it (torus); a clamped rational quadratic patch ruled along a circular section;
    /// regular planar B-spline or positive-weight NURBS patches; and plane-supported procedural
    /// fillets whose clamped parallel contact polygons and constant section coefficients prove
    /// a translated circular section.
    pub fn elementary(&self) -> Option<(Elementary, bool)> {
        let elementary = match self {
            Surface::Plane(plane) => return Some((Elementary::Plane(*plane), true)),
            Surface::Sphere(surface) => Elementary::Sphere {
                center: surface.entity().center(),
                radius: surface.entity().radius(),
            }
            .transformed(*surface.transform())?,
            Surface::Extruded(surface) => extruded_elementary(surface)?,
            Surface::Fillet(surface) => {
                fillet_cylinder(surface.entity())?.transformed(*surface.transform())?
            }
            Surface::BSplineSurface(surface) => {
                spline_plane(self, surface.control_points().iter().flatten().copied())?
            }
            Surface::NurbsSurface(surface) => nurbs_cylinder(surface).or_else(|| {
                let points = surface.non_rationalized().control_points();
                if points
                    .iter()
                    .flatten()
                    .any(|p| !p.w.is_finite() || p.w <= 0.)
                {
                    return None;
                }
                spline_plane(
                    self,
                    points
                        .iter()
                        .flatten()
                        .map(|p| Point3::from_vec(p.truncate() / p.w)),
                )
            })?,
            Surface::RevolutedCurve(surface) => {
                revolved_elementary(surface.entity())?.transformed(*surface.transform())?
            }
        };
        let (urange, vrange) = self.try_range_tuple();
        let sample = |range: Option<(f64, f64)>, t| range.map_or(t, |(a, b)| a + (b - a) * t);
        // A horn torus has an undefined normal at the parameter midpoint.
        [0.5, 0.25, 0.75].into_iter().find_map(|t| {
            let (u, v) = (sample(urange, t), sample(vrange, t));
            let outward = self
                .normal(u, v)
                .dot(elementary.canonical_direction(self.subs(u, v)));
            (outward.is_finite() && outward != 0.0).then_some((elementary, outward > 0.0))
        })
    }
}

fn spline_plane(surface: &Surface, points: impl Iterator<Item = Point3>) -> Option<Elementary> {
    let (u, v) = surface.try_range_tuple();
    let (u, v) = (u?, v?);
    let (u, v) = ((u.0 + u.1) / 2., (v.0 + v.1) / 2.);
    let origin = surface.subs(u, v);
    let x = surface.uder(u, v);
    let y = surface.vder(u, v);
    let normal = surface.normal(u, v).normalize();
    if !origin.to_vec().magnitude2().is_finite()
        || !x.magnitude2().is_finite()
        || !y.magnitude2().is_finite()
        || !normal.magnitude2().is_finite()
    {
        return None;
    }
    // Coplanar control points establish the entire spline's plane, not just sample points.
    if !points
        .into_iter()
        .all(|p| p.to_vec().magnitude2().is_finite() && (p - origin).dot(normal).abs() <= TOLERANCE)
    {
        return None;
    }
    Some(Elementary::Plane(Plane::new(
        origin,
        origin + x,
        origin + y,
    )))
}

impl Elementary {
    /// A direction along which the canonical normal points at the surface point `p`.
    fn canonical_direction(&self, p: Point3) -> Vector3 {
        match *self {
            Elementary::Plane(plane) => plane.normal(),
            Elementary::Cylinder { origin, axis, .. } => radial(p, origin, axis),
            Elementary::Cone { apex, axis, .. } => radial(p, apex, axis),
            Elementary::Sphere { center, .. } => p - center,
            Elementary::Torus {
                center,
                axis,
                major,
                minor,
            } => {
                let foot = major * radial(p, center, axis).normalize();
                // The inner sheet of a tube that crosses the axis belongs to the far circle.
                let [near, far] = [center + foot, center - foot].map(|tube| p - tube);
                let miss = |v: Vector3| (v.magnitude() - minor).abs();
                if miss(near) <= miss(far) {
                    near
                } else {
                    far
                }
            }
        }
    }

    /// The image under `transform`, `None` if the transform is not a similarity.
    fn transformed(self, transform: Matrix4) -> Option<Self> {
        let cols = [0, 1, 2].map(|i| transform[i].truncate());
        let scale = cols[0].magnitude();
        let similarity = cols.iter().all(|c| c.magnitude().near(&scale))
            && [(0, 1), (1, 2), (2, 0)]
                .iter()
                .all(|&(i, j)| (cols[i].dot(cols[j]) / (scale * scale)).so_small());
        if !similarity {
            return None;
        }
        let point = |p: Point3| transform.transform_point(p);
        let direction = |v: Vector3| transform.transform_vector(v).normalize();
        Some(match self {
            Elementary::Plane(plane) => Elementary::Plane(plane.transformed(transform)),
            Elementary::Cylinder {
                origin,
                axis,
                radius,
            } => Elementary::Cylinder {
                origin: point(origin),
                axis: direction(axis),
                radius: radius * scale,
            },
            Elementary::Cone {
                apex,
                axis,
                half_angle,
            } => Elementary::Cone {
                apex: point(apex),
                axis: direction(axis),
                half_angle,
            },
            Elementary::Sphere { center, radius } => Elementary::Sphere {
                center: point(center),
                radius: radius * scale,
            },
            Elementary::Torus {
                center,
                axis,
                major,
                minor,
            } => Elementary::Torus {
                center: point(center),
                axis: direction(axis),
                major: major * scale,
                minor: minor * scale,
            },
        })
    }
}

impl Surface {
    /// The surface moved by `distance` along its normal, preserving its elementary kind: a plane stays a
    /// plane; an extruded circle keeps its axis and changes its radius, so a cylinder stays a
    /// cylinder; a revolved line or circle is shifted within its meridian plane, so cylinders,
    /// cones, spheres and tori stay what they are, with the apex of a cone moving along its
    /// axis. Stored spheres under similarity transforms retain their parameter chart.
    /// Exact rational ruled cylinder patches become native extruded circular arcs.
    /// A negative `distance` moves the surface against its normal.
    /// # Failures
    /// - [`Error::OffsetRadiusNotPositive`] when a radius would vanish or turn over,
    ///   a conical generator crosses its axis, or a torus reaches its axis (horn/spindle)
    /// - [`Error::NoTypedOffset`] for a spline surface other than an exact rational ruled
    ///   cylinder, an extruded or revolved curve that is
    ///   not a line or round circle in the right position, or a revolved surface under a
    ///   transform that is not a similarity
    pub fn offset(&self, distance: f64) -> Result<Surface> {
        let no_typed_offset = errors::Error::NoTypedOffset;
        let not_positive = errors::Error::OffsetRadiusNotPositive;
        // the transform of a conic with its radius scaled
        let scaled = |conic: &Processor<TrimmedCurve<UnitCircle<Point3>>, Matrix4>, k: f64| {
            let center = conic.transform().w.to_point();
            conic.transformed(
                Matrix4::from_translation(center.to_vec())
                    * Matrix4::from_scale(k)
                    * Matrix4::from_translation(-center.to_vec()),
            )
        };
        match self {
            Surface::Plane(plane) => {
                let shift = plane.normal() * distance;
                Ok(Surface::Plane(Plane::new(
                    plane.origin() + shift,
                    plane.origin() + plane.u_axis() + shift,
                    plane.origin() + plane.v_axis() + shift,
                )))
            }
            Surface::Sphere(_) => {
                let Some((Elementary::Sphere { center, radius }, outward)) = self.elementary()
                else {
                    return Err(no_typed_offset);
                };
                let new_radius = radius + if outward { distance } else { -distance };
                if new_radius <= TOLERANCE {
                    return Err(not_positive);
                }
                let transform = Matrix4::from_translation(center.to_vec())
                    * Matrix4::from_scale(new_radius / radius)
                    * Matrix4::from_translation(-center.to_vec());
                Ok(self.transformed(transform))
            }
            Surface::NurbsSurface(surface) => {
                let Some((
                    Elementary::Cylinder {
                        origin,
                        axis,
                        radius,
                    },
                    outward,
                )) = self.elementary()
                else {
                    return Err(no_typed_offset);
                };
                let new_radius = radius + if outward { distance } else { -distance };
                if new_radius <= TOLERANCE {
                    return Err(not_positive);
                }
                let points: Vec<_> = surface
                    .control_points()
                    .iter()
                    .flatten()
                    .map(|p| p.to_point())
                    .collect();
                let (lo, hi) = points
                    .iter()
                    .map(|p| (*p - origin).dot(axis))
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), t| {
                        (lo.min(t), hi.max(t))
                    });
                let x = radial(points[0], origin, axis).normalize();
                let y = axis.cross(x);
                let angles = points.iter().map(|p| {
                    let r = radial(*p, origin, axis);
                    r.dot(y).atan2(r.dot(x))
                });
                let arc = angles.fold((0.0_f64, 0.0_f64), |(lo, hi), a| (lo.min(a), hi.max(a)));
                let transform = Matrix4::from_cols(
                    (x * new_radius).extend(0.),
                    (y * new_radius).extend(0.),
                    axis.extend(0.),
                    (origin + lo * axis).to_homogeneous(),
                );
                let circle = Curve::Conic(Processor::with_transform(
                    TrimmedCurve::new(UnitCircle::<Point3>::new(), arc),
                    transform,
                ));
                let mut cylinder: Surface =
                    ExtrudedCurve::by_extrusion(circle, axis * (hi - lo)).into();
                if !outward {
                    cylinder.invert();
                }
                Ok(cylinder)
            }
            Surface::Extruded(extruded) => {
                if matches!(extruded.entity_curve(), Curve::Line(_)) {
                    let normal = self.normal(0.5, 0.5);
                    if !normal.is_finite() {
                        return Err(no_typed_offset);
                    }
                    return Ok(self.transformed(Matrix4::from_translation(normal * distance)));
                }
                let (Curve::Conic(conic), Some((Elementary::Cylinder { .. }, _))) =
                    (extruded.entity_curve(), self.elementary())
                else {
                    return Err(no_typed_offset);
                };
                let (center, radius, _) = round_circle(conic).ok_or(no_typed_offset)?;
                let (u0, _) = conic.range_tuple();
                let sign = self.normal(u0, 0.0).dot(conic.subs(u0) - center).signum();
                let new_radius = radius + sign * distance;
                if new_radius <= TOLERANCE {
                    return Err(not_positive);
                }
                Ok(Surface::Extruded(ExtrudedCurve::by_extrusion(
                    Curve::Conic(scaled(conic, new_radius / radius)),
                    extruded.extruding_vector(),
                )))
            }
            Surface::RevolutedCurve(processor) => {
                let transform = *processor.transform();
                let columns = [0, 1, 2].map(|i| transform[i].truncate());
                let scale = columns[0].magnitude();
                let similarity = scale.is_finite()
                    && scale > 0.
                    && columns.iter().all(|c| c.magnitude().near(&scale))
                    && [(0, 1), (1, 2), (2, 0)]
                        .iter()
                        .all(|&(i, j)| (columns[i].dot(columns[j]) / (scale * scale)).so_small());
                if !similarity {
                    return Err(no_typed_offset);
                }
                let sign = if processor.orientation() { 1. } else { -1. };
                let distance = distance * sign * transform.determinant().signum() / scale;
                let revolved = processor.entity();
                let (origin, axis) = (revolved.origin(), revolved.axis());
                let (u0, u1) = revolved.entity_curve().range_tuple();
                let curve = match revolved.entity_curve() {
                    Curve::Line(Line(p0, p1)) => {
                        let shift = revolved.normal((u0 + u1) / 2.0, 0.0) * distance;
                        let (q0, q1) = (p0 + shift, p1 + shift);
                        // the generator must stay on its side of the axis
                        let same_side = |p: Point3, q: Point3| {
                            radial(q, origin, axis).dot(radial(p, origin, axis)) > 0.0
                                || radial(p, origin, axis).so_small()
                        };
                        if !same_side(*p0, q0) || !same_side(*p1, q1) {
                            return Err(not_positive);
                        }
                        Curve::Line(Line(q0, q1))
                    }
                    Curve::Conic(conic) => {
                        if !matches!(
                            self.elementary(),
                            Some((Elementary::Sphere { .. } | Elementary::Torus { .. }, _))
                        ) {
                            return Err(no_typed_offset);
                        }
                        let (center, radius, _) = round_circle(conic).ok_or(no_typed_offset)?;
                        let sign = revolved
                            .normal(u0, 0.0)
                            .dot(conic.subs(u0) - center)
                            .signum();
                        let new_radius = radius + sign * distance;
                        if new_radius <= TOLERANCE
                            || matches!(
                                revolved_elementary(revolved),
                                Some(Elementary::Torus { major, .. })
                                    if new_radius >= major - TOLERANCE
                            )
                        {
                            return Err(not_positive);
                        }
                        Curve::Conic(scaled(conic, new_radius / radius))
                    }
                    _ => return Err(no_typed_offset),
                };
                let mut offset = Processor::with_transform(
                    RevolutedCurve::by_revolution(curve, origin, axis),
                    transform,
                );
                if !processor.orientation() {
                    offset.invert();
                }
                Ok(Surface::RevolutedCurve(offset))
            }
            _ => Err(no_typed_offset),
        }
    }
}

fn fillet_cylinder(
    surface: &ApproxFilletSurface<Box<Surface>, Box<Surface>>,
) -> Option<Elementary> {
    let (Surface::Plane(plane0), Surface::Plane(plane1)) =
        (surface.surface0().as_ref(), surface.surface1().as_ref())
    else {
        return None;
    };
    let (tangent0, tangent1, weights) = surface.section_coefficients();
    let n = weights.len();
    let knots = surface.vknot_vec();
    let degree = knots.len().checked_sub(n + 1)?;
    if n < 2 || degree == 0 || degree >= n || tangent0.len() != n || tangent1.len() != n {
        return None;
    }
    let (a, b) = (knots[0], knots[knots.len() - 1]);
    if !a.is_finite()
        || !b.is_finite()
        || a >= b
        || knots.iter().any(|t| !t.is_finite())
        || knots.windows(2).any(|w| w[0] > w[1])
        || knots.iter().take(degree + 1).any(|&t| t != a)
        || knots.iter().rev().take(degree + 1).any(|&t| t != b)
    {
        return None;
    }
    let close = |a: f64, b: f64| {
        a.is_finite()
            && b.is_finite()
            && (a - b).abs() <= 256. * f64::EPSILON * (1. + a.abs().max(b.abs()))
    };
    if weights[0] <= 0.
        || weights.iter().any(|&w| !close(w, weights[0]))
        || [tangent0, tangent1]
            .iter()
            .any(|t| t.iter().any(|v| !close(v.x, t[0].x) || !close(v.y, t[0].y)))
    {
        return None;
    }
    let side0 = surface.side_pcurve0();
    let side1 = surface.side_pcurve1();
    let points: [Vec<_>; 2] =
        [(plane0, side0.curve()), (plane1, side1.curve())].map(|(plane, curve)| {
            curve
                .control_points()
                .iter()
                .map(|p| plane.subs(p.x, p.y))
                .collect()
        });
    if points.iter().any(|p| p.len() != n) {
        return None;
    }
    let direction = points[0][n - 1] - points[0][0];
    let length = direction.magnitude();
    let displacement = points[1][0] - points[0][0];
    if !length.is_finite() || length <= 0. || !displacement.magnitude().is_finite() {
        return None;
    }
    let axis = direction / length;
    let epsilon = 256. * f64::EPSILON * (1. + length.max(displacement.magnitude()));
    for side in &points {
        for p in side {
            let residual = (*p - side[0]).cross(axis).magnitude();
            if !residual.is_finite() || residual > epsilon {
                return None;
            }
        }
        for pair in side.windows(2) {
            let progress = (pair[1] - pair[0]).dot(axis);
            if !progress.is_finite() || progress <= 0. {
                return None;
            }
        }
    }
    for (p, q) in points[0].iter().zip(&points[1]) {
        let residual = (q - p - displacement).magnitude();
        if !residual.is_finite() || residual > epsilon {
            return None;
        }
    }
    // Parallel contact polygons and constant coefficients make every section a translation.
    let section = surface.fillet_bezier(a);
    let [p, q, r, s] = *section.control_points().as_slice() else {
        return None;
    };
    if [p, q, r, s]
        .iter()
        .any(|p| (0..4).any(|i| !p[i].is_finite()))
    {
        return None;
    }
    let middle = (3. * q - p) / 2.;
    let other = (3. * r - s) / 2.;
    // A degree-elevated rational quadratic has the same recovered middle control from both ends.
    if (0..4).any(|i| !close(middle[i], other[i])) {
        return None;
    }
    let (origin, radius) = circular_section([p, middle, s], axis)?;
    Some(Elementary::Cylinder {
        origin,
        axis,
        radius,
    })
}

fn nurbs_cylinder(surface: &NurbsSurface<Vector4>) -> Option<Elementary> {
    let transpose = match surface.degrees() {
        (2, 1) => false,
        (1, 2) => true,
        _ => return None,
    };
    let degrees = surface.degrees();
    for (knots, degree) in [
        (surface.uknot_vec(), degrees.0),
        (surface.vknot_vec(), degrees.1),
    ] {
        if knots.iter().take(degree + 1).any(|t| !t.near(&knots[0]))
            || knots
                .iter()
                .skip(degree + 1)
                .any(|t| !t.near(&knots[knots.len() - 1]))
        {
            return None;
        }
    }
    let points = surface.control_points();
    if (!transpose && (points.len() != 3 || points.iter().any(|p| p.len() != 2)))
        || (transpose && (points.len() != 2 || points.iter().any(|p| p.len() != 3)))
    {
        return None;
    }
    let control = |i: usize, j: usize| {
        if transpose {
            points[j][i]
        } else {
            points[i][j]
        }
    };
    let row: [Vector4; 3] = std::array::from_fn(|i| control(i, 0));
    if row.iter().any(|p| !p.w.is_finite() || p.w.so_small()) {
        return None;
    }
    let start = row[0].to_point();
    let ruling = control(0, 1).to_point() - start;
    if ruling.so_small() {
        return None;
    }
    let axis = ruling.normalize();
    for (i, start) in row.iter().enumerate() {
        let end = control(i, 1);
        if !end.w.near(&start.w) || !(end.to_point() - start.to_point()).cross(axis).so_small() {
            return None;
        }
    }
    let (origin, radius) = circular_section(row, axis)?;
    Some(Elementary::Cylinder {
        origin,
        axis,
        radius,
    })
}

fn circular_section(row: [Vector4; 3], axis: Vector3) -> Option<(Point3, f64)> {
    let start = row[0].to_point();
    let [p, q, r] = row.map(|p| p.to_point() - axis * (p.to_point() - start).dot(axis));
    let chord = r - p;
    let normal = axis.cross(q - p);
    let denominator = 2. * normal.dot(chord);
    if denominator.so_small() {
        return None;
    }
    let center = p + normal * (chord.magnitude2() / denominator);
    let radius = p.distance(center);
    let cosine = (p - center).dot(r - center) / (radius * radius);
    if !row[2].w.near(&row[0].w) || 1. + cosine <= TOLERANCE {
        return None;
    }
    let weight = ((1. + cosine) / 2.).sqrt();
    // Equality of the rational quadratic control points and weights proves a circular
    // section; all other control points differ only along the cylinder's ruling.
    let middle = center + ((p - center) + (r - center)) / (1. + cosine);
    if !(row[1].w / row[0].w).near(&weight) || !middle.near(&q) {
        return None;
    }
    Some((center, radius))
}

/// The component of `p - origin` perpendicular to the unit vector `axis`.
pub(crate) fn radial(p: Point3, origin: Point3, axis: Vector3) -> Vector3 {
    let r = p - origin;
    r - axis * r.dot(axis)
}

/// The centre, radius and unit normal of a round conic, `None` for an ellipse.
pub fn round_circle(
    conic: &Processor<TrimmedCurve<UnitCircle<Point3>>, Matrix4>,
) -> Option<(Point3, f64, Vector3)> {
    let transform = *conic.transform();
    let (x, y) = (transform[0].truncate(), transform[1].truncate());
    let (rx, ry) = (x.magnitude(), y.magnitude());
    let round = rx.near(&ry) && (x.dot(y) / (rx * ry)).so_small();
    round.then(|| (transform[3].to_point(), rx, x.cross(y).normalize()))
}

fn extruded_elementary(surface: &ExtrudedCurve<Curve, Vector3>) -> Option<Elementary> {
    let Curve::Conic(circle) = surface.entity_curve() else {
        return None;
    };
    let (center, radius, axis) = round_circle(circle)?;
    let vector = surface.extruding_vector();
    let along_axis = (vector.cross(axis) / vector.magnitude()).so_small();
    along_axis.then_some(Elementary::Cylinder {
        origin: center,
        axis,
        radius,
    })
}

fn revolved_elementary(surface: &RevolutedCurve<Curve>) -> Option<Elementary> {
    let (origin, axis) = (surface.origin(), surface.axis());
    match surface.entity_curve() {
        Curve::Line(line) => revolved_line(*line, origin, axis),
        Curve::Conic(conic) => revolved_circle(conic, origin, axis),
        _ => None,
    }
}

fn revolved_line(Line(p0, p1): Line<Point3>, origin: Point3, axis: Vector3) -> Option<Elementary> {
    let dir = (p1 - p0).normalize();
    let r0 = radial(p0, origin, axis);
    if dir.cross(axis).so_small() {
        return (!r0.so_small()).then_some(Elementary::Cylinder {
            origin: p0 - r0,
            axis,
            radius: r0.magnitude(),
        });
    }
    if dir.dot(axis).so_small() {
        return Some(Elementary::Plane(Plane::new(
            p0,
            p0 + dir,
            p0 + axis.cross(dir),
        )));
    }
    // a line neither parallel nor perpendicular gives a cone only if it meets the axis
    let dir_radial = radial(p0 + dir, p0, axis);
    if !(r0.cross(dir_radial) / dir_radial.magnitude()).so_small() {
        return None;
    }
    let apex = p0 - dir * (r0.dot(dir_radial) / dir_radial.magnitude2());
    let half_angle = Rad(dir.dot(axis).abs().acos());
    let into_nappe = (p0.midpoint(p1) - apex).dot(axis).signum();
    Some(Elementary::Cone {
        apex,
        axis: axis * into_nappe,
        half_angle,
    })
}

fn revolved_circle(
    conic: &Processor<TrimmedCurve<UnitCircle<Point3>>, Matrix4>,
    origin: Point3,
    axis: Vector3,
) -> Option<Elementary> {
    let (center, radius, normal) = round_circle(conic)?;
    let axis_in_plane = normal.dot(axis).so_small() && (origin - center).dot(normal).so_small();
    if !axis_in_plane {
        return None;
    }
    let r = radial(center, origin, axis);
    Some(match r.so_small() {
        true => Elementary::Sphere {
            center: center - r,
            radius,
        },
        false => Elementary::Torus {
            center: center - r,
            axis,
            major: r.magnitude(),
            minor: radius,
        },
    })
}

impl ToSameGeometry<Curve> for PCurve<BSplineCurve<Point2>, Surface> {
    fn to_same_geometry(&self) -> Curve {
        let (curve, surface) = self.clone().decompose();
        Curve::PCurve(PCurve::new(curve, Box::new(surface)))
    }
}

impl ToSameGeometry<Curve> for IntersectionCurve<Curve, Surface, Surface> {
    fn to_same_geometry(&self) -> Curve {
        let (surface0, surface1, leader) = self.clone().destruct();
        Curve::IntersectionCurve(IntersectionCurve::new(
            Box::new(surface0),
            Box::new(surface1),
            Box::new(leader),
        ))
    }
}

impl ToSameGeometry<Surface> for ApproxFilletSurface<Surface, Surface> {
    fn to_same_geometry(&self) -> Surface { Surface::Fillet(Processor::new(self.clone().into())) }
}

impl ToSameGeometry<Surface> for Processor<Sphere, Matrix4> {
    fn to_same_geometry(&self) -> Surface { Surface::Sphere(*self) }
}

impl ToSameGeometry<Surface> for BSplineSurface<Point3> {
    fn to_same_geometry(&self) -> Surface { Surface::BSplineSurface(self.clone()) }
}

fn sampled_include<S>(surface: &S, curve: &Curve) -> bool
where S: SearchParameter<D2, Point = Point3> + ParametricSurface3D {
    use std::ops::RangeBounds;

    let (a, b) = curve.range_tuple();
    let (urange, vrange) = surface.parameter_range();
    let in_range = |&(u, v): &(f64, f64)| {
        u.is_finite() && v.is_finite() && urange.contains(&u) && vrange.contains(&v)
    };
    let mut previous: Option<(f64, f64)> = None;
    let mut current: Option<(f64, f64)> = None;
    (0..=32).all(|i| {
        let Some(point) = curve.try_subs(a + (b - a) * i as f64 / 32.0) else {
            return false;
        };
        let hint = current.map(|(u, v)| match previous {
            Some((s, t)) => (2. * u - s, 2. * v - t),
            None => (u, v),
        });
        // Continue along the curve, but never trust a seed across a seam or a failed solve.
        let parameter = hint
            .filter(in_range)
            .and_then(|uv| surface.search_parameter(point, Some(uv), 100))
            .filter(|uv| in_range(uv) && surface.subs(uv.0, uv.1).near(&point))
            .or_else(|| surface.search_parameter(point, None, 100));
        previous = current;
        current = parameter;
        parameter.is_some()
    })
}

#[cfg(test)]
mod inclusion_tests;
