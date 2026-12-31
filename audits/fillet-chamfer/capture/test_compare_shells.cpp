// The shell comparison must notice every way in which two open shells can differ.
#pragma push_macro("main")
#undef main
#define main compare_shells_main
#include "compare_shells.cpp"
#pragma pop_macro("main")
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <gp_Cylinder.hxx>

namespace {
int failures = 0, checks = 0;

void expect(const char* name, bool holds) {
  ++checks;
  failures += !holds;
  std::cout << name << (holds ? " passed\n" : " FAILED\n");
}

TopoDS_Face polygon(std::initializer_list<gp_Pnt> points) {
  BRepBuilderAPI_MakePolygon wire;
  for (const auto& point : points) wire.Add(point);
  wire.Close();
  return BRepBuilderAPI_MakeFace(wire.Wire()).Face();
}

TopoDS_Shape sewn(const std::vector<TopoDS_Shape>& faces) {
  BRepBuilderAPI_Sewing sewing(1e-6);
  for (const auto& face : faces) sewing.Add(face);
  sewing.Perform();
  return sewing.SewedShape();
}

TopoDS_Face base(double width) {
  return polygon({{0, 0, 0}, {width, 0, 0}, {width, 5, 0}, {0, 5, 0}});
}

const TopoDS_Face wall = polygon({{0, 0, 0}, {0, 5, 0}, {0, 5, 4}, {0, 0, 4}});

// A quarter cylinder of `radius` between the walls of the corner, about the axis of a ball of 0.5.
TopoDS_Shape rounded(double radius) {
  const gp_Ax3 axis(gp_Pnt(.5, 0, .5), gp_Dir(0, 1, 0), gp_Dir(-1, 0, 0));
  const auto quarter =
      BRepBuilderAPI_MakeFace(gp_Cylinder(axis, radius), -M_PI / 2., 0., 0., 5.).Face();
  BRep_Builder builder;
  TopoDS_Compound shape;
  builder.MakeCompound(shape);
  builder.Add(shape, quarter);
  return shape;
}
}

int main() {
  const auto corner = sewn({base(3), wall});
  const auto facts = measure(corner);
  expect("an open corner is sound", facts.valid && facts.manifold && facts.oriented
         && facts.simple_boundary && !facts.solids && facts.shells == 1 && facts.faces == 2
         && facts.components == 1 && facts.free_edges == 6 && facts.free_loops == 1);
  expect("its size is exact", std::abs(facts.area - 35.) < 1e-9
         && std::abs(facts.free_length - 24.) < 1e-9 && std::abs(facts.edge_length - 29.) < 1e-9);
  const auto same = distance(corner, corner);
  expect("a shell matches itself", same.samples > 0 && same.maximum < 1e-9
         && boundary_distance(facts, facts).maximum < 1e-9
         && facing(corner, corner).minimum > 1. - 1e-9);

  const auto reversed = facing(corner.Reversed(), corner);
  expect("a turned shell faces away", reversed.samples > 0 && reversed.minimum < -1. + 1e-9);

  BRep_Builder builder;
  TopoDS_Shell twisted;
  builder.MakeShell(twisted);
  TopExp_Explorer faces(corner, TopAbs_FACE);
  builder.Add(twisted, faces.Current());
  faces.Next();
  builder.Add(twisted, faces.Current().Reversed());
  expect("a turned face is not oriented", !measure(twisted).oriented);

  const auto shorter = sewn({base(2.99), wall});
  const auto moved = measure(shorter);
  expect("a moved boundary is measured",
         std::abs(boundary_distance(facts, moved).maximum - .01) < 1e-6
         && std::abs(boundary_distance(moved, facts).maximum - .01) < 1e-6
         && std::abs(facts.area - moved.area - .05) < 1e-9);

  const auto single = measure(base(3));
  expect("a missing face is measured", single.faces == 1 && single.free_edges == 4
         && std::abs(distance(corner, base(3)).maximum - 4.) < 1e-6
         && distance(base(3), corner).maximum < 1e-9);

  const auto apart = measure(sewn({base(3), polygon({{9, 0, 0}, {9, 5, 0}, {9, 5, 4}})}));
  expect("separate pieces are counted", apart.components == 2 && apart.free_loops == 2);

  const auto third = polygon({{0, 0, 0}, {0, 5, 0}, {-3, 5, 0}, {-3, 0, 0}});
  BRepBuilderAPI_Sewing sewing(1e-6, Standard_True, Standard_True, Standard_True, Standard_True);
  for (const auto& face : {base(3), wall, third}) sewing.Add(face);
  sewing.Perform();
  expect("three faces at an edge are no manifold", !measure(sewing.SewedShape()).manifold);

  const auto exact = rounding(rounded(.5), corner, .5), loose = rounding(rounded(.45), corner, .5);
  expect("an exact round has no error", exact.samples > 0 && exact.maximum < 1e-7);
  // The samples closest to a support are 15 degrees from it.
  expect("a wrong round shows its error", loose.samples > 0
         && std::abs(loose.maximum - .05 * std::cos(M_PI / 12.)) < 1e-6);
  const auto slanted = sewn({polygon({{0, 0, 0}, {3, 3, 0}, {3, 5, 0}, {0, 5, 0}}), wall});
  const auto past = rounding(rounded(.5), slanted, .5);
  expect("a round may pass a slanted end", past.samples > 0 && past.maximum < 1e-7);
  const std::vector<TopoDS_Shape> halves = {base(3), polygon({{0, 0, 0}, {0, 2, 0}, {0, 2, 4}, {0, 0, 4}}),
                                            polygon({{0, 2, 0}, {0, 5, 0}, {0, 5, 4}, {0, 2, 4}})};
  gp_Trsf lift;
  lift.SetTranslation(gp_Vec(0, 0, .1));
  const auto lifted = BRepBuilderAPI_Transform(rounded(.5), lift, true).Shape();
  const auto one_sided = rounding(lifted, sewn(halves), .5);
  expect("a split wall is one support", one_sided.samples > 0
         && std::abs(one_sided.maximum - .1) < 1e-6);
  expect("supports are no rounds", rounding(corner, corner, .5).samples == 0);
  std::cout << checks - failures << " of " << checks << " passed\n";
  return failures != 0;
}
