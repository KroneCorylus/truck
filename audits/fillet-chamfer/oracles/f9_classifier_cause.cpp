// Reads "expected x y z" rows and reports, per row, the solid state, whether the classifier
// rejected the query, and how far the point's foot on the parabolic extrusion lies from the trim,
// both in raw UV and in space.
#include <BRepAdaptor_Surface.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRep_Tool.hxx>
#include <Geom2dAPI_ProjectPointOnCurve.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <STEPControl_Reader.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>

int main(int argc, char** argv) {
    try {
        if (argc != 2) throw std::runtime_error("usage: f9_classifier_cause input.step < witnesses");
        STEPControl_Reader reader;
        if (reader.ReadFile(argv[1]) != IFSelect_RetDone || reader.TransferRoots() != 1)
            throw std::runtime_error("STEP fixture did not transfer exactly one root");
        const auto shape = reader.OneShape();
        TopTools_IndexedMapOfShape faces, edges;
        TopExp::MapShapes(shape, TopAbs_FACE, faces);
        TopoDS_Face face;
        for (int i = 1; i <= faces.Extent(); ++i) {
            const auto candidate = TopoDS::Face(faces(i));
            if (BRepAdaptor_Surface(candidate).GetType() != GeomAbs_SurfaceOfExtrusion) continue;
            if (!face.IsNull()) throw std::runtime_error("expected one extrusion");
            face = candidate;
        }
        if (face.IsNull()) throw std::runtime_error("expected one extrusion");
        face.Orientation(TopAbs_FORWARD);
        TopExp::MapShapes(face, TopAbs_EDGE, edges);
        const auto surface = BRep_Tool::Surface(face);
        const BRepAdaptor_Surface adaptor(face);
        const double tolerance = 1e-7;
        // The finer of the two chart resolutions keeps the UV test within 1e-7 in space.
        const double metric = std::min(adaptor.UResolution(tolerance), adaptor.VResolution(tolerance));
        std::cout << std::setprecision(9);
        int expected = 0;
        double x = 0, y = 0, z = 0;
        while (std::cin >> expected >> x >> y >> z) {
            const gp_Pnt point(x, y, z);
            BRepClass3d_SolidClassifier solid(shape, point, tolerance);
            GeomAPI_ProjectPointOnSurf projection(point, surface);
            double u = 0, v = 0, uv = std::numeric_limits<double>::max(), space = uv;
            projection.LowerDistanceParameters(u, v);
            gp_Pnt foot;
            gp_Vec du, dv;
            surface->D1(u, v, foot, du, dv);
            for (int i = 1; i <= edges.Extent(); ++i) {
                double first = 0, last = 0;
                const auto curve = BRep_Tool::CurveOnSurface(TopoDS::Edge(edges(i)), face, first, last);
                Geom2dAPI_ProjectPointOnCurve nearest(gp_Pnt2d(u, v), curve, first, last);
                if (nearest.NbPoints() == 0 || nearest.LowerDistance() >= uv) continue;
                uv = nearest.LowerDistance();
                const auto trim = nearest.NearestPoint();
                space = foot.Distance(surface->Value(trim.X(), trim.Y()));
            }
            BRepClass_FaceClassifier raw, scaled;
            raw.Perform(face, gp_Pnt2d(u, v), tolerance);
            scaled.Perform(face, gp_Pnt2d(u, v), metric);
            std::cout << "{\"expected\":" << expected << ",\"solid\":" << solid.State()
                      << ",\"rejected\":" << (solid.Rejected() ? "true" : "false")
                      << ",\"u_speed\":" << du.Magnitude() << ",\"v_speed\":" << dv.Magnitude()
                      << ",\"trim_uv\":" << uv << ",\"trim_space\":" << space
                      << ",\"foot_raw\":" << raw.State() << ",\"foot_metric\":" << scaled.State() << "}\n";
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 2;
    }
}
