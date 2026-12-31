// Compares two shells that need not be closed: topology, free boundary, area, normals and samples.
#pragma push_macro("main")
#undef main
#define main compare_solids_main
#include "compare_shapes.cpp"
#pragma pop_macro("main")
#include <BRepGProp_Face.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <limits>
#include <map>
#include <numeric>
#include <sstream>
#include <utility>
#include <vector>

namespace {
// Smallest index of the set that holds each element.
struct Sets {
  std::vector<int> parent;
  explicit Sets(int n) : parent(n) { std::iota(parent.begin(), parent.end(), 0); }
  int find(int i) { return parent[i] == i ? i : parent[i] = find(parent[i]); }
  void join(int a, int b) { parent[std::max(find(a), find(b))] = std::min(find(a), find(b)); }
  int count() {
    int n = 0;
    for (int i = 0; i < int(parent.size()); ++i) n += find(i) == i;
    return n;
  }
};

struct Facts {
  bool valid = false, manifold = true, oriented = true, simple_boundary = true;
  int solids = 0, shells = 0, faces = 0, components = 0, free_edges = 0, free_loops = 0;
  double area = 0., edge_length = 0., free_length = 0.;
  TopoDS_Compound boundary;
};

double length(const TopoDS_Edge& edge) {
  const BRepAdaptor_Curve curve(edge);
  const double value = GCPnts_AbscissaPoint::Length(curve, 1e-9);
  if (!std::isfinite(value)) throw std::runtime_error("edge length failed");
  return value;
}

struct Facing {
  double minimum = 1.;
  int samples = 0;
};

// The smallest cosine between the normals of `source` and those of the nearest faces of `target`.
Facing facing(const TopoDS_Shape& source, const TopoDS_Shape& target) {
  const auto normal = [](const TopoDS_Face& face, double u, double v) {
    gp_Pnt point;
    gp_Vec direction;
    // Follows the orientation of the face.
    BRepGProp_Face(face).Normal(u, v, point, direction);
    return direction;
  };
  Facing result;
  for (TopExp_Explorer it(source, TopAbs_FACE); it.More(); it.Next()) {
    const auto face = TopoDS::Face(it.Current());
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    for (int i = 1; i < 6; ++i) {
      for (int j = 1; j < 6; ++j) {
        const double u = u0 + (u1 - u0) * i / 6., v = v0 + (v1 - v0) * j / 6.;
        if (BRepClass_FaceClassifier(face, gp_Pnt2d(u, v), 1e-8).State() != TopAbs_IN) continue;
        const auto vertex =
            BRepBuilderAPI_MakeVertex(BRepAdaptor_Surface(face).Value(u, v)).Vertex();
        const BRepExtrema_DistShapeShape query(vertex, target);
        if (!query.IsDone()) throw std::runtime_error("normal query failed");
        for (int k = 1; k <= query.NbSolution(); ++k) {
          if (query.SupportTypeShape2(k) != BRepExtrema_IsInFace) continue;
          double s, t;
          query.ParOnFaceS2(k, s, t);
          const auto a = normal(face, u, v);
          const auto b = normal(TopoDS::Face(query.SupportOnShape2(k)), s, t);
          if (a.Magnitude() < 1e-12 || b.Magnitude() < 1e-12) continue;
          result.minimum = std::min(result.minimum, a.Dot(b) / a.Magnitude() / b.Magnitude());
          ++result.samples;
        }
      }
    }
  }
  return result;
}

Facts measure(const TopoDS_Shape& shape) {
  Facts facts;
  facts.valid = BRepCheck_Analyzer(shape).IsValid();
  facts.solids = solids(shape);
  for (TopExp_Explorer it(shape, TopAbs_SHELL); it.More(); it.Next()) ++facts.shells;
  TopTools_IndexedMapOfShape faces, edges, vertices;
  for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) faces.Add(it.Current());
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  TopExp::MapShapes(shape, TopAbs_VERTEX, vertices);
  facts.faces = faces.Extent();
  Sets pieces(faces.Extent());
  struct Use { int face, forward; };
  std::map<int, std::vector<Use>> uses;
  for (int f = 1; f <= faces.Extent(); ++f)
    for (TopExp_Explorer it(faces(f), TopAbs_EDGE); it.More(); it.Next())
      if (!BRep_Tool::Degenerated(TopoDS::Edge(it.Current())))
        uses[edges.FindIndex(it.Current())].push_back(
            {f - 1, it.Current().Orientation() == TopAbs_FORWARD});
  BRep_Builder builder;
  builder.MakeCompound(facts.boundary);
  Sets chains(vertices.Extent());
  std::map<int, int> degree;
  for (const auto& [index, found] : uses) {
    const auto edge = TopoDS::Edge(edges(index));
    const double size = length(edge);
    facts.edge_length += size;
    for (const auto& use : found) pieces.join(found.front().face, use.face);
    if (found.size() == 1) {
      ++facts.free_edges;
      facts.free_length += size;
      builder.Add(facts.boundary, edge);
      const int a = vertices.FindIndex(TopExp::FirstVertex(edge)) - 1;
      const int b = vertices.FindIndex(TopExp::LastVertex(edge)) - 1;
      if (a < 0 || b < 0) throw std::runtime_error("unbounded free edge");
      ++degree[a], ++degree[b];
      chains.join(a, b);
    } else if (found.size() == 2) {
      facts.oriented &= found[0].forward != found[1].forward;
    } else {
      facts.manifold = false;
    }
  }
  std::map<int, int> loops;
  for (const auto& [vertex, count] : degree) {
    facts.simple_boundary &= count == 2;
    ++loops[chains.find(vertex)];
  }
  facts.free_loops = int(loops.size());
  facts.components = faces.Extent() ? pieces.count() : 0;
  GProp_GProps surface;
  BRepGProp::SurfaceProperties(shape, surface, 1e-7);
  facts.area = surface.Mass();
  if (!std::isfinite(facts.area)) throw std::runtime_error("area integration failed");
  return facts;
}

// The largest distance from samples of the free edges of `source` to those of `target`.
Residual boundary_distance(const Facts& source, const Facts& target) {
  Residual result;
  for (TopExp_Explorer it(source.boundary, TopAbs_EDGE); it.More(); it.Next()) {
    const BRepAdaptor_Curve curve(TopoDS::Edge(it.Current()));
    const double a = curve.FirstParameter(), b = curve.LastParameter();
    for (int i = 0; i <= 24; ++i) {
      const auto vertex = BRepBuilderAPI_MakeVertex(curve.Value(a + (b - a) * i / 24.)).Vertex();
      const BRepExtrema_DistShapeShape query(vertex, target.boundary);
      if (!query.IsDone() || !std::isfinite(query.Value()))
        throw std::runtime_error("boundary distance query failed");
      result.maximum = std::max(result.maximum, query.Value());
      ++result.samples;
    }
  }
  return result;
}

// How far the faces of `shape` that are not on `input` are from a ball of `radius` rolling on two
// faces of `input`: the distance from its center to them, less the radius. This judges each result
// by the definition of a round instead of by the other one.
Residual rounding(const TopoDS_Shape& shape, const TopoDS_Shape& input, double radius) {
  const auto distance_to = [](const gp_Pnt& point, const TopoDS_Shape& target) {
    const BRepExtrema_DistShapeShape query(BRepBuilderAPI_MakeVertex(point).Vertex(), target);
    if (!query.IsDone() || !std::isfinite(query.Value()))
      throw std::runtime_error("round distance query failed");
    return query.Value();
  };
  // Behind a slanted free end the ball touches a support outside its boundary.
  std::vector<Handle(Geom_Surface)> supports;
  for (TopExp_Explorer it(input, TopAbs_FACE); it.More(); it.Next())
    supports.push_back(BRep_Tool::Surface(TopoDS::Face(it.Current())));
  Residual result;
  for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) {
    const auto face = TopoDS::Face(it.Current());
    double u0, u1, v0, v1, off = 0.;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    std::vector<std::pair<gp_Pnt, gp_Vec>> samples;
    for (int i = 1; i < 6; ++i) {
      for (int j = 1; j < 16; ++j) {
        const double u = u0 + (u1 - u0) * i / 6., v = v0 + (v1 - v0) * j / 16.;
        if (BRepClass_FaceClassifier(face, gp_Pnt2d(u, v), 1e-8).State() != TopAbs_IN) continue;
        gp_Pnt point;
        gp_Vec normal;
        BRepGProp_Face(face).Normal(u, v, point, normal);
        if (normal.Magnitude() < 1e-12) continue;
        samples.emplace_back(point, normal.Normalized());
        off = std::max(off, distance_to(point, input));
      }
    }
    // An unchanged support stays on the input up to the tolerances of the files.
    if (off < radius * .01) continue;
    double sides[2] = {0., 0.};
    for (int side = 0; side < 2; ++side) {
      for (const auto& [point, normal] : samples) {
        const auto center = point.Translated(normal * (side ? radius : -radius));
        std::vector<std::pair<double, gp_Pnt>> contacts;
        for (const auto& support : supports) {
          const GeomAPI_ProjectPointOnSurf foot(center, support);
          if (foot.NbPoints())
            contacts.emplace_back(std::abs(foot.LowerDistance() - radius), foot.NearestPoint());
        }
        std::sort(contacts.begin(), contacts.end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });
        // The faces of a split support share one contact.
        const auto other = std::find_if(contacts.begin(), contacts.end(), [&](const auto& contact) {
          return contact.second.Distance(contacts.front().second) > radius * 1e-3;
        });
        const double none = std::numeric_limits<double>::infinity();
        sides[side] = std::max(sides[side], other == contacts.end() ? none : other->first);
      }
    }
    const double error = std::min(sides[0], sides[1]);
    if (!std::isfinite(error)) throw std::runtime_error("round without two supports");
    result.maximum = std::max(result.maximum, error);
    result.samples += int(samples.size());
  }
  return result;
}

void write(std::ostream& out, const char* name, const Facts& facts) {
  const auto flag = [](bool value) { return value ? "true" : "false"; };
  out << ",\"" << name << "\":{\"valid\":" << flag(facts.valid)
      << ",\"manifold\":" << flag(facts.manifold) << ",\"oriented\":" << flag(facts.oriented)
      << ",\"simple_boundary\":" << flag(facts.simple_boundary) << ",\"solids\":" << facts.solids
      << ",\"shells\":" << facts.shells << ",\"faces\":" << facts.faces
      << ",\"components\":" << facts.components << ",\"free_edges\":" << facts.free_edges
      << ",\"free_loops\":" << facts.free_loops << ",\"free_length\":" << facts.free_length
      << ",\"edge_length\":" << facts.edge_length << ",\"area\":" << facts.area << '}';
}

void write(std::ostream& out, const char* name, const Residual& forward, const Residual& reverse) {
  out << ",\"" << name << "\":{\"native_to_truck\":" << forward.maximum
      << ",\"native_to_truck_samples\":" << forward.samples
      << ",\"truck_to_native\":" << reverse.maximum
      << ",\"truck_to_native_samples\":" << reverse.samples << '}';
}
}

int main(int argc, char** argv) {
  if (argc != 4 && argc != 6) {
    std::cerr << "usage: compare_shells native.brep truck.step output.json [input.brep radius]\n";
    return 2;
  }
  try {
    TopoDS_Shape native, input;
    BRep_Builder builder;
    if (!BRepTools::Read(native, argv[1], builder)) throw std::runtime_error("BREP read failed");
    STEPControl_Reader reader;
    if (reader.ReadFile(argv[2]) != IFSelect_RetDone || !reader.TransferRoots())
      throw std::runtime_error("STEP read failed");
    const auto truck = reader.OneShape();
    if (native.IsNull() || truck.IsNull()) throw std::runtime_error("empty imported shape");
    const auto a = measure(native), b = measure(truck);
    const auto normals = facing(truck, native);
    std::ostringstream out;
    out << std::setprecision(17) << "{\"schema_version\":1,\"comparison\":\"sampled-shell\"";
    write(out, "native", a);
    write(out, "truck", b);
    write(out, "surface", distance(native, truck), distance(truck, native));
    out << ",\"normals\":{\"minimum_cosine\":" << normals.minimum
        << ",\"samples\":" << normals.samples << '}';
    // A closed shell has no free boundary, which leaves nothing to measure against.
    if (a.free_edges && b.free_edges)
      write(out, "boundary", boundary_distance(a, b), boundary_distance(b, a));
    if (argc == 6) {
      const double radius = std::stod(argv[5]);
      if (!BRepTools::Read(input, argv[4], builder) || !(radius > 0.))
        throw std::runtime_error("round input failed");
      const auto native_round = rounding(native, input, radius);
      const auto truck_round = rounding(truck, input, radius);
      out << ",\"round\":{\"native\":" << native_round.maximum
          << ",\"native_samples\":" << native_round.samples
          << ",\"truck\":" << truck_round.maximum
          << ",\"truck_samples\":" << truck_round.samples << '}';
    }
    out << "}\n";
    std::ofstream file(argv[3]);
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file << out.str();
    return 0;
  } catch (const Standard_Failure& error) {
    std::cerr << error.GetMessageString() << '\n';
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
  }
  return 1;
}
