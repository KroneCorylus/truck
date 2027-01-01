use super::*;
use std::fmt::Debug;
const TOL: f64 = 0.01;

crate::impl_from!(
    NurbsCurve<Vector4>,
    IntersectionCurve<PolylineCurve, BSplineSurface<Point3>, BSplineSurface<Point3>>
);
type AlternativeIntersection = crate::alternative::Alternative<
    NurbsCurve<Vector4>,
    IntersectionCurve<PolylineCurve, BSplineSurface<Point3>, BSplineSurface<Point3>>,
>;

struct DebugDisplay<'a, T, Format> {
    entity: &'a T,
    format: Format,
}

impl<P: Debug, C: Debug> Debug for DebugDisplay<'_, Loops<P, C>, WireDisplayFormat> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_tuple("Loops")
            .field(
                &self
                    .entity
                    .0
                    .iter()
                    .map(|wire| wire.display(self.format))
                    .collect::<Vec<_>>(),
            )
            .finish()
    }
}

impl<P: Debug, C: Debug> Debug for DebugDisplay<'_, LoopsStore<P, C>, WireDisplayFormat> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_list()
            .entries(self.entity.0.iter().map(|loops| DebugDisplay {
                entity: loops,
                format: self.format,
            }))
            .finish()
    }
}

impl<P: Debug, C: Debug> LoopsStore<P, C> {
    fn display(&self, format: WireDisplayFormat) -> DebugDisplay<'_, Self, WireDisplayFormat> {
        DebugDisplay {
            entity: self,
            format,
        }
    }
}

fn parabola_surfaces() -> (BSplineSurface<Point3>, BSplineSurface<Point3>) {
    // define surfaces
    #[rustfmt::skip]
	let ctrl0 = vec![
		vec![Point3::new(-1.0, -1.0, 3.0), Point3::new(-1.0, 0.0, -1.0), Point3::new(-1.0, 1.0, 3.0)],
		vec![Point3::new(0.0, -1.0, -1.0), Point3::new(0.0, 0.0, -5.0), Point3::new(0.0, 1.0, -1.0)],
		vec![Point3::new(1.0, -1.0, 3.0), Point3::new(1.0, 0.0, -1.0), Point3::new(1.0, 1.0, 3.0)],
	];
    #[rustfmt::skip]
	let ctrl1 = vec![
		vec![Point3::new(-1.0, -1.0, -3.0), Point3::new(-1.0, 0.0, 1.0), Point3::new(-1.0, 1.0, -3.0)],
		vec![Point3::new(0.0, -1.0, 1.0), Point3::new(0.0, 0.0, 5.0), Point3::new(0.0, 1.0, 1.0)],
		vec![Point3::new(1.0, -1.0, -3.0), Point3::new(1.0, 0.0, 1.0), Point3::new(1.0, 1.0, -3.0)],
	];
    (
        BSplineSurface::new((KnotVec::bezier_knot(2), KnotVec::bezier_knot(2)), ctrl0),
        BSplineSurface::new((KnotVec::bezier_knot(2), KnotVec::bezier_knot(2)), ctrl1),
    )
}

#[test]
fn independent_intersection() {
    // prepare geoetries
    let arc00: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(1.0, 0.0, 1.0, 1.0),
            Vector4::new(0.0, 1.0, 0.0, 0.0),
            Vector4::new(-1.0, 0.0, 1.0, 1.0),
        ],
    ))
    .into();
    let arc01 = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(-1.0, 0.0, 1.0, 1.0),
            Vector4::new(0.0, -1.0, 0.0, 0.0),
            Vector4::new(1.0, 0.0, 1.0, 1.0),
        ],
    ))
    .into();
    let arc10: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(1.0, 0.0, -1.0, 1.0),
            Vector4::new(0.0, 1.0, 0.0, 0.0),
            Vector4::new(-1.0, 0.0, -1.0, 1.0),
        ],
    ))
    .into();
    let arc11 = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(-1.0, 0.0, -1.0, 1.0),
            Vector4::new(0.0, -1.0, 0.0, 0.0),
            Vector4::new(1.0, 0.0, -1.0, 1.0),
        ],
    ))
    .into();
    let (surface0, surface1) = parabola_surfaces();

    // prepare topologies
    let v00 = Vertex::new(Point3::new(1.0, 0.0, 1.0));
    let v01 = Vertex::new(Point3::new(-1.0, 0.0, 1.0));
    let v10 = Vertex::new(Point3::new(1.0, 0.0, -1.0));
    let v11 = Vertex::new(Point3::new(-1.0, 0.0, -1.0));
    let wire0: Wire<_, _> = vec![Edge::new(&v00, &v01, arc00), Edge::new(&v01, &v00, arc01)].into();
    let wire1: Wire<_, _> = vec![Edge::new(&v10, &v11, arc10), Edge::new(&v11, &v10, arc11)].into();
    let geom_shell0: Shell<_, _, _> = vec![Face::new(vec![wire0], surface0).inverse()].into();
    let geom_shell1: Shell<_, _, _> = vec![Face::new(vec![wire1], surface1)].into();
    let poly_shell0 = geom_shell0.triangulation(TOL);
    let poly_shell1 = geom_shell1.triangulation(TOL);

    // exec create loops stores!
    let LoopsStoreQuadruple {
        geom_loops_store0,
        geom_loops_store1,
        ..
    } = create_loops_stores(&geom_shell0, &poly_shell0, &geom_shell1, &poly_shell1, TOL).unwrap();

    // check the topology
    let vertex_format = VertexDisplayFormat::AsPoint;
    let edge_id_format = EdgeDisplayFormat::VerticesTupleAndID { vertex_format };
    let wire_id_format = WireDisplayFormat::EdgesListTuple {
        edge_format: edge_id_format,
    };
    let edge_geom_format = EdgeDisplayFormat::VerticesTupleAndCurve { vertex_format };
    let wire_geom_format = WireDisplayFormat::EdgesListTuple {
        edge_format: edge_geom_format,
    };
    assert_eq!(geom_loops_store0.len(), 1);
    assert_eq!(geom_loops_store0[0].len(), 3);
    assert_eq!(geom_loops_store0[0][0].len(), 2);
    assert_eq!(geom_loops_store0[0][1].len(), 2);
    assert_eq!(geom_loops_store0[0][2].len(), 2);
    assert!(
        geom_loops_store0[0][0].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[0][1].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[0][2].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[0][0].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    assert!(
        geom_loops_store0[0][1].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    assert!(
        geom_loops_store0[0][2].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    assert_eq!(geom_loops_store1.len(), 1);
    assert_eq!(geom_loops_store1[0].len(), 3);
    assert_eq!(geom_loops_store1[0][0].len(), 2);
    assert_eq!(geom_loops_store1[0][1].len(), 2);
    assert_eq!(geom_loops_store1[0][2].len(), 2);
    assert!(
        geom_loops_store1[0][0].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[0][1].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[0][2].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[0][0].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );
    assert!(
        geom_loops_store1[0][1].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );
    assert!(
        geom_loops_store1[0][2].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );

    // check the boundary status
    let mut flags = [true; 3];
    for i in 0..3 {
        let bw = &geom_loops_store0[0][i];
        match bw.status() {
            ShapesOpStatus::Unknown => {
                let curve = bw[0].oriented_curve();
                assert_near!(curve.subs(0.0)[2], 1.0);
                assert!(flags[0]);
                flags[0] = false;
            }
            ShapesOpStatus::And => {
                let curve = bw[0].oriented_curve();
                let pt = curve.subs(0.5) - Point3::origin();
                let der = curve.der(0.5);
                assert!(pt.cross(der)[2] > 0.0);
                assert!(flags[1]);
                flags[1] = false;
            }
            ShapesOpStatus::Or => {
                let curve = bw[0].oriented_curve();
                let pt = curve.subs(0.5) - Point3::origin();
                let der = curve.der(0.5);
                assert!(pt.cross(der)[2] < 0.0);
                assert!(flags[2]);
                flags[2] = false;
            }
            status => panic!("unexpected status {status:?}"),
        }
    }
    let mut flags = [true; 3];
    for i in 0..3 {
        let bw = &geom_loops_store1[0][i];
        match bw.status() {
            ShapesOpStatus::Unknown => {
                let curve = bw[0].oriented_curve();
                assert_near!(curve.subs(0.0)[2], -1.0);
                assert!(flags[0]);
                flags[0] = false;
            }
            ShapesOpStatus::Or => {
                let curve = bw[0].oriented_curve();
                let pt = curve.subs(0.5) - Point3::origin();
                let der = curve.der(0.5);
                assert!(pt.cross(der)[2] < 0.0);
                assert!(flags[1]);
                flags[1] = false;
            }
            ShapesOpStatus::And => {
                let curve = bw[0].oriented_curve();
                let pt = curve.subs(0.5) - Point3::origin();
                let der = curve.der(0.5);
                assert!(pt.cross(der)[2] > 0.0);
                assert!(flags[2]);
                flags[2] = false;
            }
            status => panic!("unexpected status {status:?}"),
        }
    }
}

#[test]
fn rotated_intersection() {
    // prepare geoetries
    let arc00: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(1.0, 0.0, 1.0, 1.0),
            Vector4::new(0.0, 1.0, 0.0, 0.0),
            Vector4::new(-1.0, 0.0, 1.0, 1.0),
        ],
    ))
    .into();
    let arc01: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(-1.0, 0.0, 1.0, 1.0),
            Vector4::new(0.0, -1.0, 0.0, 0.0),
            Vector4::new(1.0, 0.0, 1.0, 1.0),
        ],
    ))
    .into();
    let arc02: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(1.0, 0.0, 1.0, 1.0),
            Vector4::new(0.0, 0.0, -3.0, 1.0),
            Vector4::new(-1.0, 0.0, 1.0, 1.0),
        ],
    ))
    .into();
    let arc10: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(0.0, -1.0, -1.0, 1.0),
            Vector4::new(1.0, 0.0, 0.0, 0.0),
            Vector4::new(0.0, 1.0, -1.0, 1.0),
        ],
    ))
    .into();
    let arc11: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(0.0, 1.0, -1.0, 1.0),
            Vector4::new(-1.0, 0.0, 0.0, 0.0),
            Vector4::new(0.0, -1.0, -1.0, 1.0),
        ],
    ))
    .into();
    let arc12: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(0.0, -1.0, -1.0, 1.0),
            Vector4::new(0.0, 0.0, 3.0, 1.0),
            Vector4::new(0.0, 1.0, -1.0, 1.0),
        ],
    ))
    .into();
    let (surface0, surface1) = parabola_surfaces();

    let v00 = Vertex::new(Point3::new(1.0, 0.0, 1.0));
    let v01 = Vertex::new(Point3::new(-1.0, 0.0, 1.0));
    let edge00 = Edge::new(&v00, &v01, arc00);
    let edge01 = Edge::new(&v01, &v00, arc01);
    let edge02 = Edge::new(&v00, &v01, arc02);
    let wire00: Wire<_, _> = vec![edge00, edge02.inverse()].into();
    let wire01: Wire<_, _> = vec![edge01, edge02].into();
    let face00 = Face::new(vec![wire00], surface0.clone());
    let face01 = Face::new(vec![wire01], surface0);
    let geom_shell0: Shell<_, _, _> = vec![face00.inverse(), face01.inverse()].into();

    let v10 = Vertex::new(Point3::new(0.0, -1.0, -1.0));
    let v11 = Vertex::new(Point3::new(0.0, 1.0, -1.0));
    let edge10 = Edge::new(&v10, &v11, arc10);
    let edge11 = Edge::new(&v11, &v10, arc11);
    let edge12 = Edge::new(&v10, &v11, arc12);
    let wire10: Wire<_, _> = vec![edge10, edge12.inverse()].into();
    let wire11: Wire<_, _> = vec![edge12, edge11].into();
    let face10 = Face::new(vec![wire10], surface1.clone());
    let face11 = Face::new(vec![wire11], surface1);
    let geom_shell1: Shell<_, _, _> = vec![face10, face11].into();

    let poly_shell0 = geom_shell0.triangulation(TOL);
    let poly_shell1 = geom_shell1.triangulation(TOL);
    let file = std::fs::File::create("polyshell0.obj").unwrap();
    obj::write(&poly_shell0.to_polygon(), file).unwrap();
    let file = std::fs::File::create("polyshell1.obj").unwrap();
    obj::write(&poly_shell1.to_polygon(), file).unwrap();
    let LoopsStoreQuadruple {
        geom_loops_store0,
        geom_loops_store1,
        ..
    } = create_loops_stores(&geom_shell0, &poly_shell0, &geom_shell1, &poly_shell1, TOL).unwrap();

    let vertex_format = VertexDisplayFormat::AsPoint;
    let edge_id_format = EdgeDisplayFormat::VerticesTupleAndID { vertex_format };
    let wire_id_format = WireDisplayFormat::EdgesListTuple {
        edge_format: edge_id_format,
    };
    let edge_geom_format = EdgeDisplayFormat::VerticesTupleAndCurve { vertex_format };
    let wire_geom_format = WireDisplayFormat::EdgesListTuple {
        edge_format: edge_geom_format,
    };
    assert_eq!(geom_loops_store0.len(), 2);
    assert_eq!(geom_loops_store0[0].len(), 2);
    assert!(
        geom_loops_store0[0][0].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[0][1].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[0][0].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    assert!(
        geom_loops_store0[0][1].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    let (a, b) = (geom_loops_store0[0][0].len(), geom_loops_store0[0][1].len());
    let compatible0 = match geom_loops_store0[0][0].status() {
        ShapesOpStatus::And => a == 3,
        ShapesOpStatus::Or => a == 5,
        _ => false,
    };
    let compatible1 = match geom_loops_store0[0][1].status() {
        ShapesOpStatus::And => b == 3,
        ShapesOpStatus::Or => b == 5,
        _ => false,
    };
    assert!(
        compatible0 && compatible1 && a * b == 15,
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert_eq!(geom_loops_store0[1].len(), 2);
    assert!(
        geom_loops_store0[1][0].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[1][1].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[1][0].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    assert!(
        geom_loops_store0[1][1].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    let (a, b) = (geom_loops_store0[1][0].len(), geom_loops_store0[1][1].len());
    let compatible0 = match geom_loops_store0[1][0].status() {
        ShapesOpStatus::And => a == 3,
        ShapesOpStatus::Or => a == 5,
        _ => false,
    };
    let compatible1 = match geom_loops_store0[1][1].status() {
        ShapesOpStatus::And => b == 3,
        ShapesOpStatus::Or => b == 5,
        _ => false,
    };
    assert!(
        compatible0 && compatible1 && a * b == 15,
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert_eq!(geom_loops_store1.len(), 2);
    assert_eq!(geom_loops_store1[0].len(), 2);
    assert!(
        geom_loops_store1[0][0].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[0][1].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[0][0].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );
    assert!(
        geom_loops_store1[0][1].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );
    let (a, b) = (geom_loops_store1[0][0].len(), geom_loops_store1[0][1].len());
    let compatible0 = match geom_loops_store1[0][0].status() {
        ShapesOpStatus::And => a == 3,
        ShapesOpStatus::Or => a == 5,
        _ => false,
    };
    let compatible1 = match geom_loops_store1[0][1].status() {
        ShapesOpStatus::And => b == 3,
        ShapesOpStatus::Or => b == 5,
        _ => false,
    };
    assert!(
        compatible0 && compatible1 && a * b == 15,
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert_eq!(geom_loops_store1[1].len(), 2);
    assert!(
        geom_loops_store1[1][0].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[1][1].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[1][0].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );
    assert!(
        geom_loops_store1[1][1].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );
    let (a, b) = (geom_loops_store1[1][0].len(), geom_loops_store1[1][1].len());
    let compatible0 = match geom_loops_store1[1][0].status() {
        ShapesOpStatus::And => a == 3,
        ShapesOpStatus::Or => a == 5,
        _ => false,
    };
    let compatible1 = match geom_loops_store1[1][1].status() {
        ShapesOpStatus::And => b == 3,
        ShapesOpStatus::Or => b == 5,
        _ => false,
    };
    assert!(
        compatible0 && compatible1 && a * b == 15,
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
}

#[test]
fn crossing_edges() {
    let arc00: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(1.0, 0.0, 1.0, 1.0),
            Vector4::new(0.0, 1.0, 0.0, 0.0),
            Vector4::new(-1.0, 0.0, 1.0, 1.0),
        ],
    ))
    .into();
    let arc01: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(-1.0, 0.0, 1.0, 1.0),
            Vector4::new(0.0, -1.0, 0.0, 0.0),
            Vector4::new(1.0, 0.0, 1.0, 1.0),
        ],
    ))
    .into();
    let arc02: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(1.0, 0.0, 1.0, 1.0),
            Vector4::new(0.0, 0.0, -3.0, 1.0),
            Vector4::new(-1.0, 0.0, 1.0, 1.0),
        ],
    ))
    .into();
    let arc10: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(1.0, 0.0, -1.0, 1.0),
            Vector4::new(0.0, 1.0, 0.0, 0.0),
            Vector4::new(-1.0, 0.0, -1.0, 1.0),
        ],
    ))
    .into();
    let arc11: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(-1.0, 0.0, -1.0, 1.0),
            Vector4::new(0.0, -1.0, 0.0, 0.0),
            Vector4::new(1.0, 0.0, -1.0, 1.0),
        ],
    ))
    .into();
    let arc12: AlternativeIntersection = NurbsCurve::new(BSplineCurve::new(
        KnotVec::bezier_knot(2),
        vec![
            Vector4::new(1.0, 0.0, -1.0, 1.0),
            Vector4::new(0.0, 0.0, 3.0, 1.0),
            Vector4::new(-1.0, 0.0, -1.0, 1.0),
        ],
    ))
    .into();
    let (surface0, surface1) = parabola_surfaces();

    let v00 = Vertex::new(Point3::new(1.0, 0.0, 1.0));
    let v01 = Vertex::new(Point3::new(-1.0, 0.0, 1.0));
    let edge00 = Edge::new(&v00, &v01, arc00);
    let edge01 = Edge::new(&v01, &v00, arc01);
    let edge02 = Edge::new(&v00, &v01, arc02);
    let wire00: Wire<_, _> = vec![edge00, edge02.inverse()].into();
    let wire01: Wire<_, _> = vec![edge01, edge02].into();
    let face00 = Face::new(vec![wire00], surface0.clone());
    let face01 = Face::new(vec![wire01], surface0);
    let geom_shell0: Shell<_, _, _> = vec![face00.inverse(), face01.inverse()].into();

    let v10 = Vertex::new(Point3::new(1.0, 0.0, -1.0));
    let v11 = Vertex::new(Point3::new(-1.0, 0.0, -1.0));
    let edge10 = Edge::new(&v10, &v11, arc10);
    let edge11 = Edge::new(&v11, &v10, arc11);
    let edge12 = Edge::new(&v10, &v11, arc12);
    let wire10: Wire<_, _> = vec![edge10, edge12.inverse()].into();
    let wire11: Wire<_, _> = vec![edge11, edge12].into();
    let face10 = Face::new(vec![wire10], surface1.clone());
    let face11 = Face::new(vec![wire11], surface1);
    let geom_shell1: Shell<_, _, _> = vec![face10, face11].into();

    let poly_shell0 = geom_shell0.triangulation(TOL);
    let poly_shell1 = geom_shell1.triangulation(TOL);
    let LoopsStoreQuadruple {
        geom_loops_store0,
        geom_loops_store1,
        ..
    } = create_loops_stores(&geom_shell0, &poly_shell0, &geom_shell1, &poly_shell1, TOL).unwrap();

    let vertex_format = VertexDisplayFormat::AsPoint;
    let edge_id_format = EdgeDisplayFormat::VerticesTupleAndID { vertex_format };
    let wire_id_format = WireDisplayFormat::EdgesListTuple {
        edge_format: edge_id_format,
    };
    let edge_geom_format = EdgeDisplayFormat::VerticesTupleAndCurve { vertex_format };
    let wire_geom_format = WireDisplayFormat::EdgesListTuple {
        edge_format: edge_geom_format,
    };
    assert_eq!(geom_loops_store0.len(), 2);
    assert_eq!(geom_loops_store0[0].len(), 2);
    assert!(
        geom_loops_store0[0][0].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[0][1].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[0][0].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    assert!(
        geom_loops_store0[0][1].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    let (a, b) = (geom_loops_store0[0][0].len(), geom_loops_store0[0][1].len());
    let compatible0 = match geom_loops_store0[0][0].status() {
        ShapesOpStatus::And => a == 2,
        ShapesOpStatus::Or => a == 4,
        _ => false,
    };
    let compatible1 = match geom_loops_store0[0][1].status() {
        ShapesOpStatus::And => b == 2,
        ShapesOpStatus::Or => b == 4,
        _ => false,
    };
    assert!(
        compatible0 && compatible1 && a * b == 8,
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert_eq!(geom_loops_store0[1].len(), 2);
    assert!(
        geom_loops_store0[1][0].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[1][1].is_closed(),
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert!(
        geom_loops_store0[1][0].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    assert!(
        geom_loops_store0[1][1].is_geometric_consistent(),
        "{:?}",
        geom_loops_store0.display(wire_geom_format)
    );
    let (a, b) = (geom_loops_store0[1][0].len(), geom_loops_store0[1][1].len());
    let compatible0 = match geom_loops_store0[1][0].status() {
        ShapesOpStatus::And => a == 2,
        ShapesOpStatus::Or => a == 4,
        _ => false,
    };
    let compatible1 = match geom_loops_store0[1][1].status() {
        ShapesOpStatus::And => b == 2,
        ShapesOpStatus::Or => b == 4,
        _ => false,
    };
    assert!(
        compatible0 && compatible1 && a * b == 8,
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
    assert_eq!(geom_loops_store1.len(), 2);
    assert_eq!(geom_loops_store1[0].len(), 2);
    assert!(
        geom_loops_store1[0][0].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[0][1].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[0][0].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );
    assert!(
        geom_loops_store1[0][1].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );
    let (a, b) = (geom_loops_store1[0][0].len(), geom_loops_store1[0][1].len());
    let compatible0 = match geom_loops_store1[0][0].status() {
        ShapesOpStatus::And => a == 2,
        ShapesOpStatus::Or => a == 4,
        _ => false,
    };
    let compatible1 = match geom_loops_store1[0][1].status() {
        ShapesOpStatus::And => b == 2,
        ShapesOpStatus::Or => b == 4,
        _ => false,
    };
    assert!(
        compatible0 && compatible1 && a * b == 8,
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert_eq!(geom_loops_store1[1].len(), 2);
    assert!(
        geom_loops_store1[1][0].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[1][1].is_closed(),
        "{:?}",
        geom_loops_store1.display(wire_id_format)
    );
    assert!(
        geom_loops_store1[1][0].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );
    assert!(
        geom_loops_store1[1][1].is_geometric_consistent(),
        "{:?}",
        geom_loops_store1.display(wire_geom_format)
    );
    let (a, b) = (geom_loops_store1[1][0].len(), geom_loops_store1[1][1].len());
    let compatible0 = match geom_loops_store1[1][0].status() {
        ShapesOpStatus::And => a == 2,
        ShapesOpStatus::Or => a == 4,
        _ => false,
    };
    let compatible1 = match geom_loops_store1[1][1].status() {
        ShapesOpStatus::And => b == 2,
        ShapesOpStatus::Or => b == 4,
        _ => false,
    };
    assert!(
        compatible0 && compatible1 && a * b == 8,
        "{:?}",
        geom_loops_store0.display(wire_id_format)
    );
}

/// Four exact cut branches share a singular vertex. Every insertion order must produce
/// the four triangular sectors of the diamond, each of area 1/2, without retraced edges.
/// Parent 0f7747e1 produces two loops instead of four for order [0, 1, 3, 2].
#[test]
fn four_branches_at_interior_vertex() {
    use itertools::Itertools;
    let vertices = [
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
        Point3::new(-1.0, 0.0, 0.0),
        Point3::new(0.0, -1.0, 0.0),
    ]
    .map(Vertex::new);
    let center = Vertex::new(Point3::origin());
    let edge = |a: &Vertex<Point3>, b: &Vertex<Point3>| Edge::new(a, b, Line(a.point(), b.point()));
    let boundary: Wire<_, _> = (0..4)
        .map(|i| edge(&vertices[i], &vertices[(i + 1) % 4]))
        .collect();
    for order in (0..4).permutations(4) {
        let mut loops: Loops<_, _> = [BoundaryWire::new(boundary.clone(), ShapesOpStatus::Unknown)]
            .into_iter()
            .collect();
        for &i in &order {
            let status = if i % 2 == 0 {
                ShapesOpStatus::And
            } else {
                ShapesOpStatus::Or
            };
            loops
                .add_edge(edge(&center, &vertices[i]), status, |_| {
                    Some(Vector3::unit_z())
                })
                .unwrap();
        }
        assert_eq!(loops.len(), 4, "branch order {order:?}");
        for wire in loops.iter() {
            assert!(wire.is_closed(), "branch order {order:?}");
            assert_eq!(wire.len(), 3, "branch order {order:?}");
            let area: f64 = wire
                .iter()
                .map(|e| {
                    let (a, b) = (e.front().point(), e.back().point());
                    (a.x * b.y - a.y * b.x) / 2.0
                })
                .sum();
            assert_near!(area, 0.5);
        }
    }
}

#[test]
fn boundary_boxes_preserve_near_edge_contacts() {
    for scale in [1.0e-8, 1.0, 1.0e6] {
        let edge = BoundaryPolyline::new(PolylineCurve::from(vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(scale, 0.0, 0.0),
            Point3::new(scale, scale, scale),
            Point3::new(scale, scale, scale),
        ]));
        for segment in edge.curve.windows(2) {
            for t in [-0.001, 0.0, 0.25, 0.5, 1.0, 1.001] {
                for offset in [-2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0] {
                    for axis in [Vector3::unit_x(), Vector3::unit_y(), Vector3::unit_z()] {
                        let p =
                            segment[0] + (segment[1] - segment[0]) * t + axis * offset * TOLERANCE;
                        let general_search = edge.curve.search_parameter(p, None, 1).is_some();
                        assert_eq!(general_search, edge.bounds.contains(p) && general_search);
                        let along = edge
                            .curve
                            .windows(2)
                            .any(|seg| distance_to_segment(p, seg[0], seg[1]) < TOLERANCE);
                        let probe = PolylineCurve::from(vec![p, p]);
                        assert_eq!(
                            along,
                            runs_along_boundary(&probe, std::slice::from_ref(&edge), TOLERANCE)
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn boundary_splits_keep_contacts_and_endpoints_but_not_samples_along_an_edge() {
    let p = |x, y| Point3::new(x, y, 0.0);
    let boundary = BoundaryPolyline::new(PolylineCurve::from(vec![
        p(0.0, 0.0),
        p(3.25, 0.0),
        p(10.0, 0.0),
    ]));
    for x in [0.75, 3.25, 6.75, 9.25] {
        assert!(!boundary.splits_at(p(0.0, 0.0), p(x, 0.0), p(10.0, 0.0)));
        assert!(boundary.splits_at(p(x, -1.0), p(x, 0.0), p(x, 1.0)));
        assert!(boundary.splits_at(p(x, 1.0), p(x, 0.0), p(10.0, 0.0)));
        assert!(boundary.splits_at(p(0.0, 0.0), p(x, 0.0), p(x, 1.0)));
        assert!(boundary.splits_at(p(x - 0.5, 1.0), p(x, 0.0), p(x + 0.5, 1.0)));
        assert!(!boundary.splits_at(p(0.0, 1.0), p(x, 1.0), p(10.0, 1.0)));
    }
    assert!(boundary.splits_at(p(-1.0, 0.0), p(0.0, 0.0), p(1.0, 0.0)));
    assert!(boundary.splits_at(p(9.0, 0.0), p(10.0, 0.0), p(11.0, 0.0)));
}

#[test]
fn nearby_samples_do_not_split_a_boundary_they_do_not_reach() {
    let p = |x, y| Point3::new(x, y, 0.);
    let boundary = BoundaryPolyline::new(vec![p(0., 0.), p(10., 0.)].into());
    for gap in [1e-2, 1e-4, 1e-6, 1e-7] {
        assert!(
            !boundary.splits_at(p(4., -1.), p(5., gap), p(6., -1.)),
            "gap {gap}"
        );
    }
    assert!(boundary.splits_at(p(4., -1.), p(5., 0.), p(6., 1.)));
}

/// A curve with a point at some height over the plane z = 0 for every integer parameter. Its
/// searches give these parameters in order, and then nothing.
#[derive(Clone, Debug)]
struct Steps {
    heights: Vec<f64>,
    searches: std::cell::Cell<usize>,
}

impl ParametricCurve for Steps {
    type Point = Point3;
    type Vector = Vector3;
    fn subs(&self, t: f64) -> Point3 { Point3::new(t, 0., self.heights[t as usize]) }
    fn der(&self, _: f64) -> Vector3 { Vector3::unit_z() }
    fn der2(&self, _: f64) -> Vector3 { Vector3::zero() }
    fn der_n(&self, _: usize, _: f64) -> Vector3 { Vector3::zero() }
}

impl SearchNearestParameter<D1> for Steps {
    type Point = Point3;
    fn search_nearest_parameter<H: Into<SPHint1D>>(
        &self,
        _: Point3,
        hint: H,
        _: usize,
    ) -> Option<f64> {
        let i = self.searches.get();
        match hint.into() {
            SPHint1D::None => assert_eq!(i, 0),
            SPHint1D::Parameter(t) => assert_eq!(t, i as f64 - 1.),
            SPHint1D::Range(..) => panic!("a step starts from the one before it"),
        }
        self.searches.set(i + 1);
        (i < self.heights.len()).then_some(i as f64)
    }
}

#[test]
fn a_projection_keeps_its_closest_step() {
    // The step that is kept, and how many were tried.
    let project = |heights: &[f64], trials| {
        let (heights, searches) = (heights.to_vec(), Default::default());
        let curve = Steps { heights, searches };
        let found = curve_surface_projection(&curve, &Plane::xy(), Point3::new(0., 0., 3.), trials);
        let step = found.map(|(point, t, uv)| {
            assert_eq!((point, uv), (curve.subs(t), Point2::new(t, 0.)));
            t as usize
        });
        (step, curve.searches.get())
    };
    // A failed step falls back to the closest one.
    assert_eq!(project(&[5e-7, 3e-7, 4e-7], 100), (Some(1), 4));
    assert_eq!(project(&[5e-7], 100), (Some(0), 2));
    // A step can get closer after one that does not.
    assert_eq!(project(&[5e-7, 6e-7, 2e-7], 100), (Some(2), 4));
    // The first of two equal steps is kept.
    assert_eq!(project(&[5e-7, 3e-7, 3e-7], 100), (Some(1), 4));
    // Nothing is tried after a step without a gap.
    assert_eq!(project(&[5e-7, 0., 1e-7], 100), (Some(1), 2));
    // Steps beyond the tolerance lead on, but are not results.
    assert_eq!(project(&[2., 5e-7, 2.], 100), (Some(1), 4));
    assert_eq!(project(&[2., 1.], 100), (None, 3));
    assert_eq!(project(&[], 100), (None, 1));
    // The last trial counts, and none after it.
    let closing = [4e-7, 3e-7, 2e-7, 1e-7];
    assert_eq!(project(&closing, 3), (Some(2), 3));
    assert_eq!(project(&[2., 2., 2., 1e-7], 3), (None, 3));
    assert_eq!(project(&closing, 0), (None, 0));
}
