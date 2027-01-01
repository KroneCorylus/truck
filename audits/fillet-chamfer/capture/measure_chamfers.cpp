// Measures the chamfers of a native and a Truck result in sections normal to the input edges, where
// the request defines them: a distance is the chord from the edge to the contact on a support, and
// an angle lies in the section, between the chamfer and the curve of the reference support at its
// contact. Where the contacts belong follows from the input and the request alone, and never from
// either result.
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepExtrema_ExtPF.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <STEPControl_Reader.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using Points = std::vector<gp_Pnt>;
using Pair = std::array<double, 2>;

constexpr int stations = 15;
// A section is clear if nothing else happens within this multiple of every distance.
constexpr double reach = 1.1;
// Contacts are searched up to this multiple, so that a wrong one is still measured.
constexpr double search = 4.;

// How far a contact may be from where it belongs: 0.001 as in the other comparisons, but never
// more than a hundredth of the requested distance.
double allowed(double distance) { return std::min(.001, .01 * distance); }

struct Contour {
  std::string mode, reference;
  double first = 0., second = 0.;
  std::vector<double> geometry;
  int seed = 0;
  // Head to tail.
  std::vector<Points> edges;
};

struct Contact {
  gp_Pnt point;
  // The tangent of the section toward the edge, and the outward normal of the face.
  gp_Vec back, normal;
  double u = 0., v = 0.;
};

// The curve in which the plane normal to an edge cuts the face on one side of it.
class Profile {
 public:
  Profile(const TopoDS_Edge& edge, const TopoDS_Face& face, double parameter, const gp_Pnt& origin,
          const gp_Vec& along, bool left)
      : face_(face), surface_(BRep_Tool::Surface(face)), origin_(origin), along_(along) {
    double a, b;
    const auto curve = BRep_Tool::CurveOnSurface(edge, face, a, b);
    if (curve.IsNull()) throw std::runtime_error("edge without a curve on its face");
    const auto start = curve->Value(parameter);
    // A face lies to the left of its boundary.
    start_ = contact(start.X(), start.Y(), gp_Vec());
    start_.back = (left ? -1. : 1.) * start_.normal.Crossed(along_).Normalized();
  }

  const Contact& start() const { return start_; }
  const TopoDS_Face& face() const { return face_; }

  // The point of the curve whose chord to the edge has a length.
  std::optional<Contact> at(double length) const {
    constexpr int steps = 8;
    auto current = start_;
    for (int step = 1; step <= steps; ++step) {
      const double wanted = length * step / steps;
      auto next = advance(current, length / steps);
      double error = std::numeric_limits<double>::infinity();
      for (int i = 0; i < 40 && next; ++i) {
        const gp_Vec chord(origin_, next->point);
        const double size = chord.Magnitude();
        if (!(size > wanted * .1)) return std::nullopt;
        const double last = error;
        error = std::hypot(chord.Dot(along_), size - wanted);
        if (error < 1e-9 * wanted && error >= last * .5) break;
        next = solve(*next, along_, -chord.Dot(along_), chord / size, wanted - size);
      }
      if (!next || !(error < 1e-9 * wanted)) return std::nullopt;
      current = *next;
    }
    return current;
  }

  // Whether the trimmed face follows the curve up to a distance from the edge.
  bool covers(double length) const {
    BRepTopAdaptor_FClass2d trim(TopoDS::Face(face_.Oriented(TopAbs_FORWARD)), 1e-9);
    for (int i = 1; i <= 8; ++i) {
      const auto point = at(length * i / 8.);
      if (!point || trim.Perform(gp_Pnt2d(point->u, point->v)) != TopAbs_IN) return false;
    }
    return true;
  }

 private:
  TopoDS_Face face_;
  Handle(Geom_Surface) surface_;
  gp_Pnt origin_;
  gp_Vec along_;
  Contact start_;

  Contact contact(double u, double v, const gp_Vec& back) const {
    Contact result;
    gp_Vec du, dv;
    surface_->D1(u, v, result.point, du, dv);
    result.normal = du.Crossed(dv);
    if (!(result.normal.Magnitude() > 1e-12 * du.Magnitude() * dv.Magnitude()))
      throw std::runtime_error("singular support");
    result.normal.Normalize();
    if (face_.Orientation() == TopAbs_REVERSED) result.normal.Reverse();
    result.back = result.normal.Crossed(along_);
    if (result.back.Magnitude() > 1e-12) result.back.Normalize();
    if (result.back.Dot(back) < 0.) result.back.Reverse();
    result.u = u, result.v = v;
    return result;
  }

  // Moves on the surface so that the point shifts by given amounts in two directions.
  std::optional<Contact> solve(const Contact& from, const gp_Vec& a, double by_a, const gp_Vec& b,
                               double by_b) const {
    gp_Pnt point;
    gp_Vec du, dv;
    surface_->D1(from.u, from.v, point, du, dv);
    const double au = a.Dot(du), av = a.Dot(dv), bu = b.Dot(du), bv = b.Dot(dv);
    const double determinant = au * bv - av * bu;
    if (!(std::abs(determinant) > 1e-12 * du.Magnitude() * dv.Magnitude())) return std::nullopt;
    return contact(from.u + (by_a * bv - by_b * av) / determinant,
                   from.v + (by_b * au - by_a * bu) / determinant, from.back);
  }

  std::optional<Contact> advance(const Contact& from, double by) const {
    return solve(from, along_, 0., -from.back, by);
  }
};

struct Edge {
  TopoDS_Edge shape;
  // The faces to the left and to the right of the contour.
  std::array<TopoDS_Face, 2> sides;
  bool flipped = false;
};

double distance_to(const Points& line, const gp_Pnt& point, gp_Vec* along = nullptr) {
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 1; i < line.size(); ++i) {
    const gp_Vec segment(line[i - 1], line[i]), offset(line[i - 1], point);
    const double length = segment.SquareMagnitude();
    const double t = length > 0. ? std::clamp(offset.Dot(segment) / length, 0., 1.) : 0.;
    const double distance = (offset - segment * t).Magnitude();
    if (distance < best) {
      best = distance;
      if (along) *along = segment;
    }
  }
  return best;
}

double distance_to(const TopoDS_Face& face, const gp_Pnt& point) {
  const auto vertex = BRepBuilderAPI_MakeVertex(point).Vertex();
  const BRepExtrema_DistShapeShape query(vertex, face);
  if (!query.IsDone()) throw std::runtime_error("distance query failed");
  double best = query.Value();
  // Only the search tree finds every minimum of a freeform face.
  if (BRepAdaptor_Surface(face).GetType() >= GeomAbs_BezierSurface) {
    const BRepExtrema_ExtPF tree(vertex, face, Extrema_ExtFlag_MIN, Extrema_ExtAlgo_Tree);
    for (int i = 1; tree.IsDone() && i <= tree.NbExt(); ++i)
      best = std::min(best, std::sqrt(tree.SquareDistance(i)));
  }
  return best;
}

// The input edge with the captured ends that stays within the capture's deflection of its points.
Edge find(const TopoDS_Shape& input, const Points& line) {
  if (line.size() < 2) throw std::runtime_error("an edge of the request has no two points");
  TopTools_IndexedDataMapOfShapeListOfShape edges;
  TopExp::MapShapesAndAncestors(input, TopAbs_EDGE, TopAbs_FACE, edges);
  std::vector<Edge> found;
  for (int i = 1; i <= edges.Extent(); ++i) {
    Edge edge;
    edge.shape = TopoDS::Edge(edges.FindKey(i).Oriented(TopAbs_FORWARD));
    if (BRep_Tool::Degenerated(edge.shape)) continue;
    const BRepAdaptor_Curve curve(edge.shape);
    const double a = curve.FirstParameter(), b = curve.LastParameter();
    const gp_Pnt head = curve.Value(a), tail = curve.Value(b);
    const auto joins = [&](const gp_Pnt& p, const gp_Pnt& q) {
      return std::max(p.Distance(line.front()), q.Distance(line.back())) < 1e-6;
    };
    if (!joins(head, tail) && !joins(tail, head)) continue;
    bool near = true;
    for (int k = 1; k < 16; ++k)
      near &= distance_to(line, curve.Value(a + (b - a) * k / 16.)) < 2e-5;
    if (!near) continue;
    gp_Pnt point;
    gp_Vec tangent, along;
    curve.D1((a + b) / 2., point, tangent);
    distance_to(line, point, &along);
    edge.flipped = tangent.Dot(along) < 0.;
    for (const auto& face : edges(i)) {
      for (TopExp_Explorer it(face, TopAbs_EDGE); it.More(); it.Next()) {
        if (!it.Current().IsSame(edge.shape)) continue;
        const bool left = (it.Current().Orientation() == TopAbs_FORWARD) != edge.flipped;
        edge.sides[left ? 0 : 1] = TopoDS::Face(face);
      }
    }
    found.push_back(edge);
  }
  if (found.size() != 1) throw std::runtime_error("the input has no single edge as captured");
  const auto& sides = found.front().sides;
  if (sides[0].IsNull() || sides[1].IsNull() || sides[0].IsSame(sides[1]))
    throw std::runtime_error("the edge is not between two faces");
  return found.front();
}

struct Section {
  int contour = 0, edge = 0;
  double at = 0.;
  gp_Pnt origin;
  gp_Vec along;
  // The reference side first.
  std::vector<Profile> sides;
  Pair requested{};
  std::string unclear;
};

// Distance from a point to the recorded surface or point of the reference face.
double reference_distance(const Contour& contour, const TopoDS_Face& face, const gp_Pnt& point) {
  const auto& g = contour.geometry;
  const auto vector = [&](size_t i) { return gp_Vec(g.at(i), g.at(i + 1), g.at(i + 2)); };
  const gp_Pnt base(vector(0).XYZ());
  if (contour.reference == "sample") return distance_to(face, base);
  const auto axis = vector(3).Normalized();
  const gp_Vec offset(base, point);
  const double height = offset.Dot(axis), radius = (offset - axis * height).Magnitude();
  if (contour.reference == "plane") return std::abs(height);
  if (contour.reference == "cylinder") return std::abs(radius - g.at(6));
  if (contour.reference == "cone")
    return std::abs(radius * std::cos(g.at(6)) - height * std::sin(g.at(6)));
  throw std::runtime_error("unknown reference");
}

// Which side of the contour has the first distance.
int reference_side(const Contour& contour, const Edge& edge) {
  if (contour.mode == "equal-distance") return 0;
  const BRepAdaptor_Curve curve(edge.shape);
  const double parameter = (curve.FirstParameter() + curve.LastParameter()) / 2.;
  gp_Pnt origin;
  gp_Vec along;
  curve.D1(parameter, origin, along);
  along.Normalize();
  if (edge.flipped) along.Reverse();
  std::array<bool, 2> on;
  for (int side = 0; side < 2; ++side) {
    const Profile profile(edge.shape, edge.sides[side], parameter, origin, along, side == 0);
    const auto contact = profile.at(contour.first / 2.);
    if (!contact) throw std::runtime_error("the reference face cannot be told");
    on[side] = reference_distance(contour, edge.sides[side], contact->point) < 1e-6;
  }
  if (on[0] == on[1]) throw std::runtime_error("the reference face cannot be told");
  return on[0] ? 0 : 1;
}

// The distances that the request asks for in a section. An angle gives the second one where its
// ray from the first contact meets the other support.
std::optional<Pair> requested(const Contour& contour, const Section& section) {
  if (contour.mode == "equal-distance") return Pair{contour.first, contour.first};
  if (contour.mode == "two-distances") return Pair{contour.first, contour.second};
  if (contour.mode != "distance-angle") throw std::runtime_error("unknown chamfer mode");
  const auto &support = section.sides[0], &other = section.sides[1];
  const auto from = support.at(contour.first);
  if (!from) return std::nullopt;
  const double angle = contour.second * M_PI / 180.;
  const double outward = other.start().back.Dot(support.start().normal) < 0. ? 1. : -1.;
  // The normal of a curved support can lean out of the section.
  const gp_Vec normal =
      (from->normal - section.along * from->normal.Dot(section.along)).Normalized();
  const gp_Vec ray = from->back * std::cos(angle) + normal * (outward * std::sin(angle));
  const gp_Vec across = ray.Crossed(section.along);
  const auto side = [&](const gp_Pnt& point) { return gp_Vec(from->point, point).Dot(across); };
  const double start = side(section.origin);
  double low = 0., high = contour.first / 16.;
  for (;; low = high, high *= 1.25) {
    const auto point = high < contour.first * 32. ? other.at(high) : std::nullopt;
    if (!point) return std::nullopt;
    if (side(point->point) * start <= 0.) break;
  }
  for (int i = 0; i < 60; ++i) {
    const double middle = (low + high) / 2.;
    const auto point = other.at(middle);
    if (!point) return std::nullopt;
    (side(point->point) * start > 0. ? low : high) = middle;
  }
  const auto met = other.at(high);
  // The line of the ray goes on behind the contact, where it does not count.
  if (!met || !(gp_Vec(from->point, met->point).Dot(ray) > 0.)) return std::nullopt;
  return Pair{contour.first, high};
}

struct Crossing {
  gp_Pnt point;
  int edge;
};

// The edges of a result, with samples to find where they cross a plane.
class Boundary {
 public:
  explicit Boundary(const TopoDS_Shape& shape) {
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edges_);
    for (int i = 1; i <= edges_.Extent(); ++i) {
      const auto edge = TopoDS::Edge(edges_.FindKey(i));
      if (BRep_Tool::Degenerated(edge)) continue;
      const BRepAdaptor_Curve curve(edge);
      const double a = curve.FirstParameter(), b = curve.LastParameter();
      auto& line = lines_.emplace_back(Line{i, curve, {}});
      for (int k = 0; k <= 256; ++k) line.samples.push_back({a + (b - a) * k / 256., {}});
      for (auto& [parameter, point] : line.samples) point = curve.Value(parameter);
    }
  }

  std::vector<Crossing> crossings(const Section& section, double radius) const {
    std::vector<Crossing> found;
    const auto height = [&](const gp_Pnt& p) {
      return gp_Vec(section.origin, p).Dot(section.along);
    };
    for (const auto& line : lines_) {
      for (size_t k = 1; k < line.samples.size(); ++k) {
        auto [a, p] = line.samples[k - 1];
        auto [b, q] = line.samples[k];
        const double start = height(p);
        if (section.origin.Distance(p) > radius + p.Distance(q) * 2. || start * height(q) > 0.
            || start == height(q))
          continue;
        for (int i = 0; i < 60; ++i) {
          const double middle = (a + b) / 2.;
          (height(line.curve.Value(middle)) * start > 0. ? a : b) = middle;
        }
        found.push_back({line.curve.Value((a + b) / 2.), line.edge});
      }
    }
    return found;
  }

  // The faces between two edges, or those at either one if the chamfer is divided.
  std::vector<TopoDS_Face> between(int first, int second) const {
    std::vector<TopoDS_Face> common, all;
    for (const auto& face : edges_(first)) {
      all.push_back(TopoDS::Face(face));
      if (edges_(second).Contains(face)) common.push_back(all.back());
    }
    for (const auto& face : edges_(second)) all.push_back(TopoDS::Face(face));
    return common.empty() ? all : common;
  }

 private:
  struct Line {
    int edge;
    BRepAdaptor_Curve curve;
    std::vector<std::pair<double, gp_Pnt>> samples;
  };
  TopTools_IndexedDataMapOfShapeListOfShape edges_;
  std::vector<Line> lines_;
};

// What a result has in a section. A missing value is a contact that is not there.
struct Measure {
  std::array<std::optional<double>, 2> distances;
  // How far the face between both contacts is from the line that joins them.
  std::optional<double> bevel, angle;
};

Measure measure(const Boundary& result, const Section& section) {
  Measure measured;
  std::array<Crossing, 2> ends;
  std::array<Contact, 2> contacts;
  const double radius = search * std::max(section.requested[0], section.requested[1]);
  const auto crossings = result.crossings(section, radius);
  for (int side = 0; side < 2; ++side) {
    const double request = section.requested[side];
    for (const auto& crossing : crossings) {
      const double size = crossing.point.Distance(section.origin);
      const auto& nearest = measured.distances[side];
      if (size > search * request || (nearest && *nearest <= size)) continue;
      // At the edge itself there is no chamfer.
      const auto contact =
          size > 1e-6 * request ? section.sides[side].at(size) : section.sides[side].start();
      if (!contact || contact->point.Distance(crossing.point) > allowed(request)) continue;
      measured.distances[side] = size;
      ends[side] = crossing, contacts[side] = *contact;
    }
  }
  const double width = ends[0].point.Distance(ends[1].point);
  if (!measured.distances[0] || !measured.distances[1] || !(width > 1e-6 * section.requested[0]))
    return measured;
  const gp_Vec chord(ends[0].point, ends[1].point);
  const auto faces = result.between(ends[0].edge, ends[1].edge);
  measured.bevel = 0.;
  for (const double part : {.25, .5, .75}) {
    double best = std::numeric_limits<double>::infinity();
    for (const auto& face : faces)
      best = std::min(best, distance_to(face, ends[0].point.Translated(chord * part)));
    measured.bevel = std::max(*measured.bevel, best);
  }
  measured.angle = contacts[0].back.Angle(chord) * 180. / M_PI;
  return measured;
}

// Whether the sections of other chamfers, or of other parts of this one, reach into a section.
bool crowded(const Section& section, const std::vector<Contour>& contours,
             const std::vector<double>& sizes) {
  Points points{section.origin};
  for (int side = 0; side < 2; ++side) {
    const double length = reach * section.requested[side];
    for (int i = 1; i <= 8; ++i) points.push_back(section.sides[side].at(length * i / 8.)->point);
    // The edge is the nearest part of its own contour, unless that turns back.
    for (const auto& line : contours[section.contour].edges)
      if (distance_to(line, points.back()) < length * .95) return true;
  }
  for (int c = 0; c < int(contours.size()); ++c)
    for (const auto& line : contours[c].edges)
      for (const auto& point : points)
        if (c != section.contour && !(distance_to(line, point) > reach * sizes[c])) return true;
  return false;
}

std::vector<Section> sections(const TopoDS_Shape& input, const std::vector<Contour>& contours) {
  std::vector<Section> result;
  // The largest distance of each chamfer.
  std::vector<double> sizes;
  int count = 0;
  for (const auto& contour : contours) {
    std::vector<Edge> edges;
    for (const auto& line : contour.edges) edges.push_back(find(input, line));
    const int reference = reference_side(contour, edges.at(contour.seed));
    double size = 0.;
    for (const auto& edge : edges) {
      const BRepAdaptor_Curve curve(edge.shape);
      const double a = curve.FirstParameter(), b = curve.LastParameter();
      for (int i = 1; i <= stations; ++i) {
        Section section;
        section.contour = int(sizes.size()), section.edge = count;
        section.at = double(i) / (stations + 1);
        const double parameter = a + (b - a) * section.at;
        curve.D1(parameter, section.origin, section.along);
        section.along.Normalize();
        if (edge.flipped) section.along.Reverse();
        for (const int side : {reference, 1 - reference})
          section.sides.emplace_back(edge.shape, edge.sides[side], parameter, section.origin,
                                     section.along, side == 0);
        if (const auto distances = requested(contour, section)) {
          section.requested = *distances;
          size = std::max({size, section.requested[0], section.requested[1]});
        } else {
          section.unclear = "the request has no contact";
        }
        result.push_back(section);
      }
      ++count;
    }
    sizes.push_back(size > 0. ? size : std::numeric_limits<double>::infinity());
  }
  for (auto& section : result) {
    if (!section.unclear.empty()) continue;
    if (!section.sides[0].covers(reach * section.requested[0])
        || !section.sides[1].covers(reach * section.requested[1]))
      section.unclear = "a support ends";
    else if (crowded(section, contours, sizes))
      section.unclear = "another part of the chamfers is near";
  }
  return result;
}

std::vector<Contour> read(std::istream& in) {
  const auto numbers = [&](size_t count) {
    std::vector<double> values(count);
    for (auto& value : values) in >> value;
    return values;
  };
  const auto count = [&] {
    int value = 0;
    if (!(in >> value) || value < 0 || value > 1000000) throw std::runtime_error("bad request");
    return value;
  };
  std::vector<Contour> contours(count());
  for (auto& contour : contours) {
    in >> contour.mode >> contour.first >> contour.second >> contour.reference;
    contour.geometry = numbers(count());
    contour.edges.resize(count());
    contour.seed = count();
    for (auto& line : contour.edges) {
      line.resize(count());
      for (auto& point : line) {
        const auto p = numbers(3);
        point.SetCoord(p[0], p[1], p[2]);
      }
    }
    if (!in || !(contour.first > 0.) || !(contour.second > 0.))
      throw std::runtime_error("bad request");
  }
  return contours;
}

void write(std::ostream& out, const char* name, const Measure& measure) {
  const auto value = [&](const std::optional<double>& number) -> std::ostream& {
    return number && std::isfinite(*number) ? out << *number : out << "null";
  };
  out << ",\"" << name << "\":{\"distances\":[";
  value(measure.distances[0]) << ',';
  value(measure.distances[1]) << "],\"bevel\":";
  value(measure.bevel) << ",\"angle\":";
  value(measure.angle) << '}';
}

void write(std::ostream& out, const std::vector<Section>& sections, const Boundary& native,
           const Boundary& truck) {
  out << std::setprecision(17) << "{\"schema_version\":1,\"sections\":[";
  for (const auto& section : sections) {
    out << (&section == &sections.front() ? "" : ",") << "\n{\"edge\":" << section.edge
        << ",\"at\":" << section.at;
    if (section.unclear.empty()) {
      const auto& [first, second] = section.requested;
      out << ",\"requested\":[" << first << ',' << second << "],\"allowed\":[" << allowed(first)
          << ',' << allowed(second) << ']';
      write(out, "native", measure(native, section));
      write(out, "truck", measure(truck, section));
    } else {
      out << ",\"unclear\":\"" << section.unclear << '"';
    }
    out << '}';
  }
  out << "]}\n";
}
}

int main(int argc, char** argv) {
  if (argc != 6) {
    std::cerr << "usage: measure_chamfers input.brep request.txt native.brep truck.step "
                 "output.json\n";
    return 2;
  }
  try {
    TopoDS_Shape input, native;
    BRep_Builder builder;
    if (!BRepTools::Read(input, argv[1], builder) || !BRepTools::Read(native, argv[3], builder))
      throw std::runtime_error("BREP read failed");
    STEPControl_Reader reader;
    if (reader.ReadFile(argv[4]) != IFSelect_RetDone || !reader.TransferRoots())
      throw std::runtime_error("STEP read failed");
    std::ifstream request(argv[2]);
    const auto found = sections(input, read(request));
    std::ostringstream out;
    write(out, found, Boundary(native), Boundary(reader.OneShape()));
    std::ofstream file(argv[5]);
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
