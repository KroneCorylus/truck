// Builds the chamfers of a request with OCCT's general path. Its shortcuts for planes, cylinders
// and cones miss some requests, and a copy of the input in NURBS form does not take them.
#pragma push_macro("main")
#undef main
#define main measure_chamfers_main
#include "measure_chamfers.cpp"
#pragma pop_macro("main")
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>

namespace {
TopoDS_Shape general(const TopoDS_Shape& input, const std::vector<Contour>& contours) {
  BRepBuilderAPI_NurbsConvert copy(input, true);
  BRepFilletAPI_MakeChamfer maker(copy.Shape());
  for (const auto& contour : contours) {
    const auto found = find(input, contour.edges.at(contour.seed));
    const auto edge = TopoDS::Edge(copy.ModifiedShape(found.shape));
    const auto face =
        TopoDS::Face(copy.ModifiedShape(found.sides[reference_side(contour, found)]));
    if (contour.mode == "distance-angle")
      maker.AddDA(contour.first, contour.second * M_PI / 180., edge, face);
    else
      maker.Add(contour.first, contour.second, edge, face);
  }
  return maker.Shape();
}
}

int main(int argc, char** argv) {
  if (argc != 4) {
    std::cerr << "usage: general_chamfer input.brep request.txt output.brep\n";
    return 2;
  }
  try {
    TopoDS_Shape input;
    BRep_Builder builder;
    if (!BRepTools::Read(input, argv[1], builder)) throw std::runtime_error("BREP read failed");
    std::ifstream request(argv[2]);
    if (!BRepTools::Write(general(input, read(request)), argv[3]))
      throw std::runtime_error("BREP write failed");
    return 0;
  } catch (const Standard_Failure& error) {
    std::cerr << error.GetMessageString() << '\n';
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
  }
  return 1;
}
