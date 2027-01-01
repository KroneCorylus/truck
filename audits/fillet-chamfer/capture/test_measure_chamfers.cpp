// The chamfer measurement must read exact sizes, notice small errors and skip unclear sections.
#pragma push_macro("main")
#undef main
#define main compare_shapes_main
#include "compare_shapes.cpp"
#undef main
#define main general_chamfer_main
#include "general_chamfer.cpp"
#pragma pop_macro("main")
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <gp_Elips.hxx>
#include <functional>

namespace {
int failures = 0, checks = 0;

void expect(const std::string& name, bool holds) {
  ++checks;
  failures += !holds;
  std::cout << name << (holds ? " passed\n" : " FAILED\n");
}

bool near(double a, double b, double tolerance) { return std::abs(a - b) <= tolerance; }

using Flat = std::vector<gp_Pnt2d>;

TopoDS_Face section(const Flat& points, bool upright) {
  BRepBuilderAPI_MakePolygon wire;
  for (const auto& p : points)
    wire.Add(upright ? gp_Pnt(p.X(), 0., p.Y()) : gp_Pnt(p.X(), p.Y(), 0.));
  wire.Close();
  return BRepBuilderAPI_MakeFace(wire.Wire()).Face();
}

TopoDS_Shape prism(const Flat& points) {
  return BRepPrimAPI_MakePrism(section(points, false), gp_Vec(0., 0., 12.)).Shape();
}

// A solid of revolution from radii and heights.
TopoDS_Shape revolved(const Flat& points) {
  return BRepPrimAPI_MakeRevol(section(points, true), gp::OZ()).Shape();
}

// The only edge whose middle satisfies a condition.
TopoDS_Edge pick(const TopoDS_Shape& shape, const std::function<bool(const gp_Pnt&)>& condition) {
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  TopoDS_Edge found;
  for (int i = 1; i <= edges.Extent(); ++i) {
    const auto edge = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(edge)) continue;
    const BRepAdaptor_Curve curve(edge);
    if (!condition(curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2.))) continue;
    if (!found.IsNull()) throw std::runtime_error("more than one edge picked");
    found = edge;
  }
  if (found.IsNull()) throw std::runtime_error("no edge picked");
  return found;
}

// The points that a capture keeps of an edge.
Points captured(const TopoDS_Edge& edge) {
  const BRepAdaptor_Curve curve(edge);
  const double a = curve.FirstParameter(), b = curve.LastParameter();
  const int count = curve.GetType() == GeomAbs_Line ? 1 : 3000;
  Points points;
  for (int i = 0; i <= count; ++i) points.push_back(curve.Value(a + (b - a) * i / count));
  return points;
}

Contour chamfer(const std::string& mode, double first, double second, const TopoDS_Edge& edge,
                const std::string& reference = "none", std::vector<double> geometry = {}) {
  return {mode, reference, first, second, std::move(geometry), 0, {captured(edge)}};
}

struct Outcome {
  int clear = 0, unclear = 0;
  // The largest error of both distances and of the bevel, as a fraction of what is allowed.
  double error = 0.;
  Measure last;
  Pair requested{};
};

Outcome judge(const TopoDS_Shape& input, const std::vector<Contour>& contours,
              const TopoDS_Shape& result) {
  Outcome outcome;
  const Boundary boundary(result);
  for (const auto& section : sections(input, contours)) {
    if (!section.unclear.empty()) {
      ++outcome.unclear;
      continue;
    }
    ++outcome.clear;
    const auto measured = outcome.last = measure(boundary, section);
    outcome.requested = section.requested;
    for (int i = 0; i < 2; ++i) {
      const double off = measured.distances[i].value_or(1e300) - section.requested[i];
      outcome.error = std::max(outcome.error, std::abs(off) / allowed(section.requested[i]));
    }
    outcome.error = std::max(outcome.error, measured.bevel.value_or(1e300)
                             / allowed(std::min(section.requested[0], section.requested[1])));
  }
  return outcome;
}

gp_Pnt2d polar(double length, double angle) {
  return gp_Pnt2d(length * std::cos(angle), length * std::sin(angle));
}

// A wedge with an edge along the axis, or a block with a notch there, and its exact chamfers.
Flat wedge(double corner) { return {{0., 0.}, {10., 0.}, polar(10., corner)}; }
Flat wedge(double corner, double first, double second) {
  return {{first, 0.}, {10., 0.}, polar(10., corner), polar(second, corner)};
}
Flat notch() { return {{10., 0.}, {0., 0.}, {0., 10.}, {-10., 10.}, {-10., -10.}, {10., -10.}}; }
Flat notch(double first, double second) {
  return {{10., 0.}, {first, 0.}, {0., second}, {0., 10.}, {-10., 10.}, {-10., -10.}, {10., -10.}};
}

// Measures exact prisms of right and wrong sizes in other scales and places.
void straight(const std::string& name, const Flat& input, double corner,
              const std::function<Flat(double, double)>& cut) {
  const double angle = 35. * M_PI / 180.;
  // The law of sines in the triangle that the chamfer cuts off.
  const double met = .8 * std::sin(angle) / std::sin(corner + angle);
  for (const double scale : {1e-3, 1., 1e3}) {
    gp_Trsf place, size;
    size.SetScale(gp::Origin(), scale);
    place.SetRotation(gp_Ax1(gp_Pnt(1., 2., 3.), gp_Dir(1., -2., .5)), 1.1);
    place.SetTranslationPart(gp_Vec(40., -700., 90.) * scale);
    place.Multiply(size);
    const auto moved = [&](const Flat& flat) {
      return BRepBuilderAPI_Transform(prism(flat), place, true).Shape();
    };
    const auto at = [&](double x, double y, double z) {
      return gp_Pnt(x, y, z).Transformed(place);
    };
    const auto solid = moved(input);
    const auto middle = at(0., 0., 6.);
    const auto edge =
        pick(solid, [&](const gp_Pnt& p) { return p.Distance(middle) < 1e-9 * scale; });
    const auto base = at(0., 0., 0.);
    const gp_Vec normal = gp_Vec(0., 1., 0.).Transformed(place);
    const std::vector<double> plane{base.X(),   base.Y(),   base.Z(),
                                    normal.X(), normal.Y(), normal.Z()};
    const auto unequal = chamfer("two-distances", .8 * scale, .6 * scale, edge, "plane", plane);
    const auto angled = chamfer("distance-angle", .8 * scale, 35., edge, "plane", plane);
    const auto label = name + " at " + std::to_string(scale);
    const auto reads = [&](const Outcome& o, double first, double second) {
      return o.clear == stations && o.last.distances[0] && o.last.distances[1]
             && near(*o.last.distances[0], first * scale, 1e-9 * scale)
             && near(*o.last.distances[1], second * scale, 1e-9 * scale);
    };
    const auto right = judge(solid, {unequal}, moved(cut(.8, .6)));
    expect(label + ": right distances", reads(right, .8, .6) && right.error < 1e-3);
    for (const double factor : {.9, .98, 1.02, 1.1, 1.3}) {
      const auto wrong = judge(solid, {unequal}, moved(cut(.8 * factor, .6 * factor)));
      expect(label + ": distances times " + std::to_string(factor),
             reads(wrong, .8 * factor, .6 * factor) && wrong.error > 1.);
    }
    expect(label + ": one wrong distance", judge(solid, {unequal}, moved(cut(.8, .66))).error > 1.
           && judge(solid, {unequal}, moved(cut(.88, .6))).error > 1.);
    expect(label + ": exchanged distances", judge(solid, {unequal}, moved(cut(.6, .8))).error > 1.);
    const auto none = judge(solid, {unequal}, solid);
    expect(label + ": no chamfer", reads(none, 0., 0.) && none.error > 1.);
    const auto turned = judge(solid, {angled}, moved(cut(.8, met)));
    expect(label + ": right angle", reads(turned, .8, met) && turned.error < 1e-3
           && near(turned.requested[1], met * scale, 1e-9 * scale)
           && near(*turned.last.angle, 35., 1e-6));
    expect(label + ": wrong angle", judge(solid, {angled}, moved(cut(.8, met * 1.1))).error > 1.);
  }
}

void rims() {
  const auto top = [](double radius, double height) {
    return [=](const gp_Pnt& p) {
      return near(p.Z(), height, 1e-9) && near(std::hypot(p.X(), p.Y()), radius, 1e-9);
    };
  };
  const auto rod = revolved({{0., 0.}, {5., 0.}, {5., 4.}, {0., 4.}});
  const auto cut = [](double side, double cap) {
    return revolved({{0., 0.}, {5., 0.}, {5., 4. - side}, {5. - cap, 4.}, {0., 4.}});
  };
  const auto edge = pick(rod, top(5., 4.));
  const auto wanted =
      chamfer("two-distances", .3, .2, edge, "cylinder", {0., 0., -7., 0., 0., 1., 5.});
  expect("a rod's rim", judge(rod, {wanted}, cut(.3, .2)).error < 1e-3
         && judge(rod, {wanted}, cut(.3, .2)).clear == stations
         && judge(rod, {wanted}, cut(.33, .22)).error > 1.
         && judge(rod, {wanted}, cut(.2, .3)).error > 1.);

  // The exact meridian of a cone: a distance along it is a distance along its ruling.
  const double half = std::sqrt(.5);
  const auto cone = revolved({{0., 0.}, {4., 0.}, {2., 2.}, {0., 2.}});
  const auto trimmed = [&](double slant, double cap) {
    return revolved({{0., 0.}, {4., 0.}, {2. + slant * half, 2. - slant * half},
                     {2. - cap, 2.}, {0., 2.}});
  };
  const auto ring = pick(cone, top(2., 2.));
  const std::vector<double> apex{0., 0., 4., 0., 0., -1., M_PI / 4.};
  const auto sloped = chamfer("two-distances", .2, .1, ring, "cone", apex);
  expect("a cone's rim", judge(cone, {sloped}, trimmed(.2, .1)).error < 1e-3
         && judge(cone, {sloped}, trimmed(.22, .11)).error > 1.
         && judge(cone, {sloped}, trimmed(.1, .2)).error > 1.);

  // At the sharp rim OCCT 7.9.3 loses a sign in its shortcut for a plane and a cone.
  const auto base = pick(cone, top(4., 0.));
  const auto sharp = chamfer("two-distances", .2, .1, base, "cone", apex);
  const auto exact =
      revolved({{0., 0.}, {3.9, 0.}, {4. - .2 * half, .2 * half}, {2., 2.}, {0., 2.}});
  expect("a cone's sharp rim", judge(cone, {sharp}, exact).error < 1e-3);
  BRepFilletAPI_MakeChamfer native(cone);
  native.Add(.2, .1, base, sections(cone, {sharp}).front().sides[0].face());
  const auto reference = judge(cone, {sharp}, native.Shape());
  expect("a reference that misses the request", reference.error > 1. && reference.last.distances[0]
         && near(*reference.last.distances[0], .10938363213560533, 1e-9));
}

// Between a plane and a cylinder OCCT 7.9.3 misses an angle in its shortcut, as in
// chamfer/dist_angle/A2 and chamfer/dist_angle_sequence/{A6,A8}. Its general path does not.
void lengthwise() {
  const auto quarter = BRepPrimAPI_MakeCylinder(1., 5., M_PI / 2.).Shape();
  const auto edge =
      pick(quarter, [](const gp_Pnt& p) { return p.Distance(gp_Pnt(1., 0., 2.5)) < 1e-9; });
  const auto wanted =
      chamfer("distance-angle", .2, 30., edge, "cylinder", {0., 0., 0., 0., 0., 1., 1.});
  // The chord of .2 ends at this angle, and the chamfer leaves the tangent there by 30 degrees.
  const double turn = 2. * std::asin(.1);
  const double met = 1. - std::cos(turn) + std::sin(turn) / std::tan(M_PI / 3. + turn);
  const auto cylinder = sections(quarter, {wanted}).front().sides[0].face();
  BRepFilletAPI_MakeChamfer shortcut(quarter);
  shortcut.AddDA(.2, M_PI / 6., edge, cylinder);
  const auto wrong = judge(quarter, {wanted}, shortcut.Shape());
  const auto right = judge(quarter, {wanted}, general(quarter, {wanted}));
  expect("an angle on a cylinder", near(met, .0866672856, 1e-10) && right.clear == stations
         && near(right.requested[1], met, 1e-9) && right.error < 1e-3
         && near(*right.last.angle, 30., 1e-3));
  expect("a shortcut that misses it", wrong.clear == stations && wrong.error > 1.
         && near(*wrong.last.distances[1], .134891, 1e-6));
}

// Down a rod that is cut at a slant, the normal of the round face leaves the section.
void slanted() {
  const double slope = .5, size = .4, angle = 45. * M_PI / 180.;
  const gp_Ax2 axes(gp_Pnt(0., 0., 4.), gp_Dir(-slope, 0., 1.), gp_Dir(1., 0., slope));
  const gp_Elips rim(axes, std::hypot(1., slope), 1.);
  const auto wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(rim).Edge()).Wire();
  const auto cap = BRepBuilderAPI_MakeFace(wire).Face();
  const auto rod = BRepPrimAPI_MakePrism(cap, gp_Vec(0., 0., -4.)).Shape();
  // The cap is z = 4 + slope * x.
  const auto edge = pick(rod, [&](const gp_Pnt& p) {
    return near(p.Z(), 4. + slope * p.X(), 1e-9) && near(std::hypot(p.X(), p.Y()), 1., 1e-9);
  });
  const auto wanted =
      chamfer("distance-angle", size, 45., edge, "cylinder", {0., 0., 0., 0., 0., 1., 1.});
  int compared = 0;
  double error = 0.;
  for (const auto& section : sections(rod, {wanted})) {
    const auto& o = section.origin;
    const auto& a = section.along;
    // Where the section runs along the rod, the round angle does not describe it.
    if (!section.unclear.empty() || std::abs(a.Z()) < .1) continue;
    const auto point = [&](double t) {
      const double x = std::cos(t), y = std::sin(t);
      return gp_Pnt(x, y, o.Z() - ((x - o.X()) * a.X() + (y - o.Y()) * a.Y()) / a.Z());
    };
    const auto tangent = [&](double t) {
      const double x = std::cos(t), y = std::sin(t);
      return gp_Vec(-y, x, (y * a.X() - x * a.Y()) / a.Z());
    };
    const double start = std::atan2(o.Y(), o.X());
    const double down = tangent(start).Z() + slope * std::sin(start) < 0. ? 1. : -1.;
    double low = 0., high = 1.;
    for (int i = 0; i < 60; ++i) {
      const double middle = (low + high) / 2.;
      (point(start + down * middle).Distance(o) < size ? low : high) = middle;
    }
    const double t = start + down * low;
    const gp_Pnt from = point(t);
    const gp_Vec back = tangent(t).Normalized() * -down;
    gp_Vec inward = a.Crossed(back);
    if (inward.Dot(gp_Vec(from.X(), from.Y(), 0.)) > 0.) inward.Reverse();
    const gp_Vec ray = back * std::cos(angle) + inward * std::sin(angle);
    const double length =
        (4. + slope * from.X() - from.Z()) / (ray.Z() - slope * ray.X());
    const double met = from.Translated(ray * length).Distance(o);
    error = std::max(error, std::abs(section.requested[1] - met));
    ++compared;
  }
  expect("an angle on a slanted rod", compared == stations - 1 && error < 1e-9);
  BRepFilletAPI_MakeChamfer native(rod);
  native.AddDA(size, angle, edge, sections(rod, {wanted}).front().sides[0].face());
  const auto same = judge(rod, {wanted}, native.Shape());
  expect("OCCT's angle on a slanted rod", same.clear == stations && same.error < .02);
}

// A face that leaves the edge at 130 degrees and curls around it, back under the other face.
void curled() {
  Handle(TColgp_HArray1OfPnt) points = new TColgp_HArray1OfPnt(1, 41);
  for (int i = 0; i <= 40; ++i) {
    const auto p = polar(4. * i / 40., (130. + 170. * i / 40.) * M_PI / 180.);
    points->SetValue(i + 1, gp_Pnt(p.X(), p.Y(), 0.));
  }
  GeomAPI_Interpolate curl(points, false, 1e-9);
  curl.Perform();
  BRepBuilderAPI_MakePolygon rest;
  for (const auto& p : {gp_Pnt(0., 0., 0.), gp_Pnt(10., 0., 0.), gp_Pnt(10., 10., 0.),
                        gp_Pnt(-10., 10., 0.), gp_Pnt(-10., -10., 0.), gp_Pnt(2., -10., 0.),
                        points->Value(41)})
    rest.Add(p);
  BRepBuilderAPI_MakeWire wire(rest.Wire());
  wire.Add(BRepBuilderAPI_MakeEdge(curl.Curve()).Edge());
  const auto face = BRepBuilderAPI_MakeFace(wire.Wire()).Face();
  const auto solid = BRepPrimAPI_MakePrism(face, gp_Vec(0., 0., 12.)).Shape();
  const auto edge =
      pick(solid, [](const gp_Pnt& p) { return p.Distance(gp_Pnt(0., 0., 6.)) < 1e-9; });
  const auto asked = [&](double angle) {
    return sections(solid, {chamfer("distance-angle", .5, angle, edge, "plane",
                                    {0., 0., 0., 0., 1., 0.})});
  };
  const auto met = asked(10.), behind = asked(80.);
  expect("a ray that meets a curled face",
         std::all_of(met.begin(), met.end(), [](const auto& s) { return s.unclear.empty(); }));
  expect("a curled face behind the ray", std::all_of(behind.begin(), behind.end(), [](auto& s) {
    return s.unclear == "the request has no contact";
  }));
}

void shapes() {
  const auto box = BRepPrimAPI_MakeBox(10., 6., 4.).Shape();
  const auto along = [&](double x, double y, double z) {
    return pick(box, [=](const gp_Pnt& p) { return p.Distance(gp_Pnt(x, y, z)) < 1e-9; });
  };
  const auto cut = [&](const std::vector<TopoDS_Edge>& edges, double size) {
    BRepFilletAPI_MakeChamfer maker(box);
    for (const auto& edge : edges) maker.Add(size, edge);
    return maker.Shape();
  };
  const auto one = along(5., 0., 4.);
  BRepFilletAPI_MakeFillet fillet(box);
  fillet.Add(.5, one);
  const auto round = judge(box, {chamfer("equal-distance", .5, .5, one)}, fillet.Shape());
  expect("a round with the right contacts", near(*round.last.distances[0], .5, 1e-9)
         && near(*round.last.distances[1], .5, 1e-9)
         && near(*round.last.bevel, .5 * (1. - std::sqrt(.5)), 1e-9) && round.error > 1.);

  // Close to a corner the chamfers cut each other, and those sections say nothing.
  const std::vector<TopoDS_Edge> corner{one, along(0., 3., 4.), along(0., 0., 2.)};
  std::vector<Contour> three;
  for (const auto& edge : corner) three.push_back(chamfer("equal-distance", .5, .5, edge));
  const auto near_corner = judge(box, three, cut(corner, .5));
  expect("a corner", near_corner.clear == 42 && near_corner.unclear == 3
         && near_corner.error < 1e-3);
  expect("a wrong corner", judge(box, three, cut(corner, .55)).error > 1.);
  const auto wide = judge(box, {chamfer("equal-distance", 4.5, 4.5, one)}, cut({one}, 1.));
  expect("a support that is too short", wide.clear == 0 && wide.unclear == stations);
  const std::vector<TopoDS_Edge> rails{one, along(5., 6., 4.)};
  std::vector<Contour> both;
  for (const auto& edge : rails) both.push_back(chamfer("equal-distance", 2.9, 2.9, edge));
  const auto tight = judge(box, both, cut(rails, 2.9));
  expect("two chamfers that almost meet", tight.clear == 0 && tight.unclear == 2 * stations);

  const auto fails = [&](const Contour& contour) {
    try {
      sections(box, {contour});
      return false;
    } catch (const std::runtime_error&) {
      return true;
    }
  };
  auto moved = chamfer("equal-distance", .5, .5, one);
  for (auto& point : moved.edges[0]) point.Translate(gp_Vec(0., 0., 1e-4));
  expect("an edge that is not in the input", fails(moved));
  for (const size_t count : {0, 1}) {
    auto cut = chamfer("equal-distance", .5, .5, one);
    cut.edges[0].resize(count);
    expect("an edge of " + std::to_string(count) + " points", fails(cut));
  }
  expect("a reference on neither side",
         fails(chamfer("two-distances", .5, .4, one, "plane", {0., 1., 0., 0., 1., 0.})));
  expect("an unknown mode",
         fails(chamfer("throat", .5, .4, one, "plane", {0., 0., 4., 0., 0., 1.})));
}

// The reference side has to stay the same along a contour of straight and round edges.
void contour() {
  const auto box = BRepPrimAPI_MakeBox(10., 6., 4.).Shape();
  BRepFilletAPI_MakeFillet rounding(box);
  for (TopExp_Explorer it(box, TopAbs_EDGE); it.More(); it.Next()) {
    const BRepAdaptor_Curve curve(TopoDS::Edge(it.Current()));
    if (std::abs(curve.Line().Direction().Z()) > .5) rounding.Add(1.5, TopoDS::Edge(it.Current()));
  }
  const auto block = rounding.Shape();
  const auto edge =
      pick(block, [](const gp_Pnt& p) { return p.Distance(gp_Pnt(5., 0., 4.)) < 1e-9; });
  auto wanted = chamfer("two-distances", .3, .2, edge, "plane", {0., 0., 4., 0., 0., 1.});
  const auto cap = sections(block, {wanted}).front().sides[0].face();
  const auto cut = [&](double first, double second) {
    BRepFilletAPI_MakeChamfer maker(block);
    maker.Add(first, second, edge, cap);
    wanted.edges.clear();
    for (int i = 1; i <= maker.NbEdges(1); ++i) {
      wanted.edges.push_back(captured(maker.Edge(1, i)));
      if (maker.Edge(1, i).IsSame(edge)) wanted.seed = i - 1;
    }
    for (size_t i = 0; i < wanted.edges.size(); ++i) {
      auto& line = wanted.edges[i];
      const auto& other = wanted.edges[i ? i - 1 : 1];
      const auto& end = i ? line.front() : line.back();
      const double gap = i ? end.Distance(other.back())
                           : std::min(end.Distance(other.front()), end.Distance(other.back()));
      if (gap > 1e-6) std::reverse(line.begin(), line.end());
    }
    return maker.Shape();
  };
  const auto right = cut(.3, .2), exchanged = cut(.2, .3);
  const auto good = judge(block, {wanted}, right);
  expect("a contour of eight edges", wanted.edges.size() == 8 && good.clear == 8 * stations
         && good.error < 1e-3);
  expect("its distances exchanged", judge(block, {wanted}, exchanged).error > 1.);
}

// The chamfer of chamfer/dist_dist_sequence/C1/002 on a freeform rim. One that is 10% too wide
// passes the sampled comparison.
void small(const char* path) {
  TopoDS_Shape input;
  BRep_Builder builder;
  if (!BRepTools::Read(input, path, builder)) throw std::runtime_error("fixture read failed");
  const gp_Pnt head(-.11174176, -.13520494, .13192826), tail(-.03619309, -.04379275, .16099993);
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(input, TopAbs_EDGE, edges);
  TopoDS_Edge rim;
  for (int i = 1; i <= edges.Extent(); ++i) {
    const auto line = captured(TopoDS::Edge(edges(i)));
    if (std::min(line.front().Distance(head) + line.back().Distance(tail),
                 line.front().Distance(tail) + line.back().Distance(head)) < 1e-6)
      rim = TopoDS::Edge(edges(i));
  }
  const std::vector<double> on_cap{.07325101604950907, -.09134232768477335, .15104546707339167,
                                   0., 0., 1.};
  const auto wanted = chamfer("two-distances", .008, .006, rim, "sample", on_cap);
  const auto cap = sections(input, {wanted}).front().sides[0].face();
  const auto cut = [&](double factor) {
    BRepFilletAPI_MakeChamfer maker(input);
    maker.Add(.008 * factor, .006 * factor, rim, cap);
    return maker.Shape();
  };
  const auto right = cut(1.);
  const auto good = judge(input, {wanted}, right);
  expect("a small freeform chamfer", good.clear == stations && good.error < .01);
  for (const double factor : {.9, 1.1, 1.3}) {
    const auto wrong = cut(factor);
    const double sampled = std::max(distance(right, wrong).maximum, distance(wrong, right).maximum);
    const auto measured = judge(input, {wanted}, wrong);
    expect("a small one times " + std::to_string(factor), (sampled <= .001) == (factor < 1.2)
           && measured.error > 1. && near(*measured.last.distances[0], .008 * factor, 1e-6)
           && near(*measured.last.distances[1], .006 * factor, 1e-6));
  }
}
}

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: test_measure_chamfers curved-cap-chamfer.brep\n";
    return 2;
  }
  try {
    straight("a right angle", wedge(M_PI / 2.), M_PI / 2.,
             [](double a, double b) { return wedge(M_PI / 2., a, b); });
    straight("a sharp wedge", wedge(M_PI / 3.), M_PI / 3.,
             [](double a, double b) { return wedge(M_PI / 3., a, b); });
    straight("a blunt wedge", wedge(2.3), 2.3, [](double a, double b) { return wedge(2.3, a, b); });
    straight("a notch", notch(), M_PI / 2., [](double a, double b) { return notch(a, b); });
    rims();
    lengthwise();
    slanted();
    curled();
    shapes();
    contour();
    small(argv[1]);
  } catch (const Standard_Failure& error) {
    expect(error.GetMessageString(), false);
  } catch (const std::exception& error) {
    expect(error.what(), false);
  }
  std::cout << checks - failures << " of " << checks << " chamfer measurement checks passed\n";
  return failures != 0;
}
