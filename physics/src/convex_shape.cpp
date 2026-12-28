// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "convex_shape.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector3d;

constexpr double kInfinity = std::numeric_limits<double>::infinity();
constexpr double kDetail = 1e-3;  // m, what a shape may leave out
constexpr double kFlat = 5e-4;    // m, what still counts as one flat side
constexpr double kNoArea = 1e-9;  // m^2, points on a line

// The difference of a point of one solid and a point of another one
struct Corner {
  Vector3d place;
  int a;
  int b;
  double share;  // of the nearest place that they have together
};

// Up to four corners, and the place between them that is nearest to the origin
class Simplex {
 public:
  int size() const { return size_; }
  const Corner& operator[](int i) const { return corners_[i]; }

  void Add(const Corner& corner) { corners_[size_++] = corner; }

  bool Contains(const Corner& corner) const {
    return std::any_of(corners_, corners_ + size_, [&](const Corner& known) {
      return known.a == corner.a && known.b == corner.b;
    });
  }

  // Leaves out the corners that the nearest place is not between
  Vector3d FindNearest() {
    if (size_ == 1) return Keep({{0, 1.0}});
    if (size_ == 2) return FindNearestOnLine();
    if (size_ == 3) return FindNearestOnTriangle();
    return FindNearestOnTetrahedron();
  }

 private:
  struct Share {
    int corner;
    double share;
  };

  Vector3d Keep(std::initializer_list<Share> shares) {
    Corner kept[4];
    int size = 0;
    Vector3d place = Vector3d::Zero();
    for (const Share& share : shares) {
      kept[size] = corners_[share.corner];
      kept[size].share = share.share;
      place += share.share * kept[size].place;
      ++size;
    }
    std::copy(kept, kept + size, corners_);
    size_ = size;
    return place;
  }

  Vector3d FindNearestOnLine() {
    const Vector3d& a = corners_[0].place;
    const Vector3d ab = corners_[1].place - a;
    const double length = ab.squaredNorm();
    const double t = length > 0.0 ? -a.dot(ab) / length : 0.0;
    if (t <= 0.0) return Keep({{0, 1.0}});
    if (t >= 1.0) return Keep({{1, 1.0}});
    return Keep({{0, 1.0 - t}, {1, t}});
  }

  // From Christer Ericson's "Real-Time Collision Detection", chapter 5.1.5. But
  // the nearest place is never between the first two corners alone: they were
  // there before the third one, which is nearer to the origin.
  Vector3d FindNearestOnTriangle() {
    const Vector3d &a = corners_[0].place, &b = corners_[1].place,
                   &c = corners_[2].place;
    const Vector3d ab = b - a, ac = c - a;
    const double d1 = -ab.dot(a), d2 = -ac.dot(a);
    if (d1 <= 0.0 && d2 <= 0.0) return Keep({{0, 1.0}});
    const double d3 = -ab.dot(b), d4 = -ac.dot(b);
    if (d3 >= 0.0 && d4 <= d3) return Keep({{1, 1.0}});
    const double d5 = -ab.dot(c), d6 = -ac.dot(c);
    if (d6 >= 0.0 && d5 <= d6) return Keep({{2, 1.0}});
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
      const double t = d2 / (d2 - d6);
      return Keep({{0, 1.0 - t}, {2, t}});
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0) {
      const double t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
      return Keep({{1, 1.0 - t}, {2, t}});
    }
    const double vc = d1 * d4 - d3 * d2;
    // The corners of something long are far away. Their mean would lose the
    // digits that the direction to something close needs.
    const Vector3d normal = ab.cross(ac);
    const double square = normal.squaredNorm();
    const Vector3d nearest = normal * (normal.dot(a) / square);
    const double sum = va + vb + vc;
    const Vector3d mean = Keep({{0, va / sum}, {1, vb / sum}, {2, vc / sum}});
    return square > 0.0 ? nearest : mean;
  }

  // Keeps all four corners if the origin is between them
  Vector3d FindNearestOnTetrahedron() {
    static constexpr int kSides[4][4] = {
        {0, 1, 2, 3}, {0, 1, 3, 2}, {0, 2, 3, 1}, {1, 2, 3, 0}};
    Simplex best;
    Vector3d nearest = Vector3d::Zero();
    double least = kInfinity;
    for (const auto& side : kSides) {
      Simplex triangle;
      for (int i = 0; i < 3; ++i) triangle.Add(corners_[side[i]]);
      const Vector3d& a = triangle[0].place;
      const Vector3d normal =
          (triangle[1].place - a).cross(triangle[2].place - a);
      const double inwards = normal.dot(corners_[side[3]].place - a);
      if (-normal.dot(a) * inwards > 0.0) continue;
      const Vector3d place = triangle.FindNearest();
      if (place.squaredNorm() < least) {
        least = place.squaredNorm();
        nearest = place;
        best = triangle;
      }
    }
    if (best.size() > 0) *this = best;
    return nearest;
  }

  Corner corners_[4];
  int size_ = 0;
};

double FindDistance(const Vector3d& point, const ConvexShape& shape) {
  ConvexShape ball;
  ball.points = {point};
  Separation separation;
  return FindSeparation(ball, shape, point - shape.points.front(), &separation)
             ? separation.gap
             : 0.0;
}

// Again and again takes the point that sticks out the most
std::vector<Vector3d> ChoosePoints(const std::vector<Vector3d>& points) {
  ConvexShape chosen;
  if (points.empty()) return chosen.points;
  chosen.points.push_back(*std::min_element(
      points.begin(), points.end(), [](const Vector3d& a, const Vector3d& b) {
        return std::lexicographical_compare(a.data(), a.data() + 3, b.data(),
                                            b.data() + 3);
      }));

  // The distances only get smaller while the solid grows. So a point has to be
  // looked at again only when its old distance is the largest.
  std::priority_queue<std::pair<double, size_t>> farthest;
  for (size_t i = 0; i < points.size(); ++i) farthest.emplace(kInfinity, i);
  while (!farthest.empty() && chosen.points.size() < kMaxShapePoints) {
    const size_t i = farthest.top().second;
    farthest.pop();
    const double distance = FindDistance(points[i], chosen);
    if (distance <= kDetail) continue;
    if (!farthest.empty() && distance < farthest.top().first) {
      farthest.emplace(distance, i);
    } else {
      chosen.points.push_back(points[i]);
    }
  }
  return chosen.points;
}

// Walks around the outermost of the points `on`, which lie in one plane
std::vector<int> FindOutline(const std::vector<Vector3d>& points,
                             const std::vector<int>& on,
                             const Vector3d& normal) {
  const Vector3d x = normal.unitOrthogonal(), y = normal.cross(x);
  const int start = *std::min_element(on.begin(), on.end(), [&](int a, int b) {
    const Vector3d way = points[b] - points[a];
    return way.dot(x) != 0.0 ? way.dot(x) > 0.0 : way.dot(y) > 0.0;
  });
  std::vector<int> outline;
  int at = start;
  do {
    outline.push_back(at);
    int next = -1;
    for (int i : on) {
      if (i == at) continue;
      if (next < 0) {
        next = i;
        continue;
      }
      const Vector3d a = points[next] - points[at], b = points[i] - points[at];
      const double side = normal.dot(a.cross(b));
      const double flat = 1e-6 * a.norm() * b.norm();
      if (side < -flat || (side <= flat && b.squaredNorm() > a.squaredNorm())) {
        next = i;
      }
    }
    at = next;
  } while (at != start && outline.size() < on.size());
  return outline;
}

// Every plane through three points that has no point beyond it is a side
void AddFaces(ConvexShape* shape) {
  const auto& points = shape->points;
  const int count = static_cast<int>(points.size());
  struct Plane {
    double area;
    Vector3d normal;
    uint64_t on;  // one bit for each point
  };
  std::vector<Plane> planes;
  for (int i = 0; i < count; ++i) {
    for (int k = i + 1; k < count; ++k) {
      for (int l = k + 1; l < count; ++l) {
        const Vector3d cross =
            (points[k] - points[i]).cross(points[l] - points[i]);
        const double area = cross.norm();
        if (area < kNoArea) continue;
        for (const Vector3d& normal :
             {Vector3d(cross / area), Vector3d(-cross / area)}) {
          const double level = normal.dot(points[i]);
          uint64_t on = 0;
          bool is_side = true;
          for (int m = 0; m < count && is_side; ++m) {
            const double height = normal.dot(points[m]) - level;
            is_side = height <= kFlat;
            if (height > -kFlat) on |= uint64_t{1} << m;
          }
          if (is_side) planes.push_back({area, normal, on});
        }
      }
    }
  }

  // The largest triangles tell the direction of a side best
  std::stable_sort(
      planes.begin(), planes.end(),
      [](const Plane& a, const Plane& b) { return a.area > b.area; });
  std::vector<Plane> sides;
  for (const Plane& plane : planes) {
    if (std::any_of(sides.begin(), sides.end(), [&](const Plane& side) {
          return (plane.on & ~side.on) == 0 &&
                 plane.normal.dot(side.normal) > 0.0;
        })) {
      continue;
    }
    sides.push_back(plane);
    std::vector<int> on;
    for (int m = 0; m < count; ++m)
      if (plane.on >> m & 1) on.push_back(m);
    const auto outline = FindOutline(points, on, plane.normal);
    shape->faces.push_back({plane.normal,
                            static_cast<int>(shape->corners.size()),
                            static_cast<int>(outline.size())});
    shape->corners.insert(shape->corners.end(), outline.begin(), outline.end());
  }
}

// Points on an edge or in the middle of a side are of no use
void RemovePointsWithoutFace(ConvexShape* shape) {
  std::vector<int> number(shape->points.size(), -1);
  std::vector<Vector3d> points;
  for (int& corner : shape->corners) {
    if (number[corner] < 0) {
      number[corner] = static_cast<int>(points.size());
      points.push_back(shape->points[corner]);
    }
    corner = number[corner];
  }
  shape->points = std::move(points);
}

// Everything below a plane
struct HalfSpace {
  Vector3d normal;
  double level;
};

std::vector<Vector3d> Clip(std::vector<Vector3d> polygon,
                           const std::vector<HalfSpace>& spaces) {
  std::vector<Vector3d> rest;
  for (const HalfSpace& space : spaces) {
    rest.clear();
    for (size_t i = 0; i < polygon.size(); ++i) {
      const Vector3d &a = polygon[i], &b = polygon[(i + 1) % polygon.size()];
      const double above_a = space.normal.dot(a) - space.level;
      const double above_b = space.normal.dot(b) - space.level;
      if (above_a <= 0.0) rest.push_back(a);
      if ((above_a < 0.0 && above_b > 0.0) || (above_a > 0.0 && above_b < 0.0))
        rest.push_back(a + (b - a) * (above_a / (above_a - above_b)));
    }
    polygon.swap(rest);
  }
  return polygon;
}

}  // namespace

double ConvexShape::FindLowest(const Vector3d& direction) const {
  double lowest = kInfinity;
  for (const Vector3d& point : points)
    lowest = std::min(lowest, direction.dot(point));
  return lowest;
}

double ConvexShape::FindHighest(const Vector3d& direction) const {
  return -FindLowest(-direction);
}

Eigen::AlignedBox3d ConvexShape::GetBox() const {
  Eigen::AlignedBox3d box;
  for (const Vector3d& point : points) box.extend(point);
  const Vector3d margin = Vector3d::Constant(radius);
  return Eigen::AlignedBox3d(box.min() - margin, box.max() + margin);
}

double ConvexShape::GetReach() const {
  double reach = 0.0;
  for (const Vector3d& point : points)
    reach = std::max(reach, point.norm() + radius);
  return reach;
}

ConvexShape MakeConvexShape(const std::vector<Vector3d>& points,
                            double radius) {
  ConvexShape shape;
  shape.points = ChoosePoints(points);
  shape.radius = radius;
  AddFaces(&shape);
  if (!shape.faces.empty()) RemovePointsWithoutFace(&shape);
  return shape;
}

ConvexShape MakeTriangle(const Vector3d& a, const Vector3d& b,
                         const Vector3d& c) {
  ConvexShape shape;
  const Vector3d normal = (b - a).cross(c - a);
  if (normal.norm() < kNoArea) return MakeConvexShape({a, b, c});
  shape.points = {a, b, c};
  shape.faces = {{normal.normalized(), 0, 3}, {-normal.normalized(), 3, 3}};
  shape.corners = {0, 1, 2, 0, 2, 1};
  return shape;
}

void MoveShape(const ConvexShape& shape, const Eigen::Matrix3d& rotation,
               const Vector3d& place, ConvexShape* moved, double size) {
  *moved = shape;
  moved->radius *= size;
  for (Vector3d& point : moved->points)
    point = rotation * (size * point) + place;
  for (auto& face : moved->faces) face.normal = rotation * face.normal;
}

// The corners of the part lie on the sides of both, so this cuts the sides of
// each to the inside of the other one
ConvexShape CutShape(const ConvexShape& shape, const Eigen::AlignedBox3d& box) {
  if (shape.faces.empty()) return shape;
  const Vector3d &low = box.min(), &high = box.max();
  std::vector<HalfSpace> inside_box, inside_shape;
  std::vector<Vector3d> points;
  for (int axis = 0; axis < 3; ++axis) {
    inside_box.push_back({Vector3d::Unit(axis), high[axis]});
    inside_box.push_back({-Vector3d::Unit(axis), -low[axis]});
  }
  for (const ConvexShape::Face& face : shape.faces) {
    std::vector<Vector3d> side;
    for (int i = 0; i < face.count; ++i)
      side.push_back(shape.points[shape.corners[face.first + i]]);
    inside_shape.push_back({face.normal, face.normal.dot(side.front())});
    side = Clip(std::move(side), inside_box);
    points.insert(points.end(), side.begin(), side.end());
  }
  const bool is_flat = shape.faces.size() == 2;  // nothing can be inside it
  for (int axis = 0; axis < 3 && !is_flat; ++axis) {
    const int u = (axis + 1) % 3, v = (axis + 2) % 3;
    for (const Vector3d& end : {low, high}) {
      std::vector<Vector3d> side(4, end);
      side[0][u] = side[3][u] = low[u];
      side[1][u] = side[2][u] = high[u];
      side[0][v] = side[1][v] = low[v];
      side[2][v] = side[3][v] = high[v];
      side = Clip(std::move(side), inside_shape);
      points.insert(points.end(), side.begin(), side.end());
    }
  }
  return MakeConvexShape(points, shape.radius);
}

// Goes from corner to corner of the difference of both solids, always towards
// the origin (the method of Gilbert, Johnson and Keerthi)

bool FindSeparation(const ConvexShape& a, const ConvexShape& b,
                    const Vector3d& guess, Separation* separation) {
  constexpr int kMaxRounds = 50;
  Vector3d way = guess.squaredNorm() > 1e-20 ? guess : Vector3d(0, 0, -1);
  Simplex simplex;
  double least = kInfinity;
  // Any plane between both proves that they are apart, even if rounding spoils
  // what the last rounds find. So the best one counts.
  Simplex best;
  Vector3d best_way = way;
  double best_square = 0.0;  // of its gap
  for (int round = 0; round < kMaxRounds; ++round) {
    Corner corner{Vector3d::Zero(), 0, 0, 0.0};
    double low = kInfinity, high = -kInfinity;
    for (size_t i = 0; i < a.points.size(); ++i) {
      const double height = way.dot(a.points[i]);
      if (height < low) {
        low = height;
        corner.a = static_cast<int>(i);
      }
    }
    for (size_t i = 0; i < b.points.size(); ++i) {
      const double height = way.dot(b.points[i]);
      if (height > high) {
        high = height;
        corner.b = static_cast<int>(i);
      }
    }
    corner.place = a.points[corner.a] - b.points[corner.b];

    const double square = way.squaredNorm(), room = low - high;
    // The places of a later round are better if both planes are as good
    constexpr double kAsGood = 1.0 - 1e-9;
    if (simplex.size() > 0 && room > 0.0 &&
        room * room > kAsGood * best_square * square) {
      best_square = room * room / square;
      best_way = way;
      best = simplex;
    }
    // Is no corner nearer than the plane that has been found?
    if (simplex.size() > 0 && square - room <= 1e-10 * square) break;
    if (simplex.Contains(corner)) break;
    simplex.Add(corner);
    way = simplex.FindNearest();
    if (simplex.size() == 4 || way.squaredNorm() < 1e-18) break;
    if (way.squaredNorm() >= least) break;
    least = way.squaredNorm();
  }
  if (best.size() == 0) return false;

  separation->normal = best_way.normalized();
  separation->on_a.setZero();
  separation->on_b.setZero();
  for (int i = 0; i < best.size(); ++i) {
    separation->on_a += best[i].share * a.points[best[i].a];
    separation->on_b += best[i].share * b.points[best[i].b];
  }
  separation->gap =
      a.FindLowest(separation->normal) - b.FindHighest(separation->normal);
  return separation->gap > 0.0;
}

namespace {

// Finds out where a ray gets into the parts of a solid first
class RayEntry {
 public:
  RayEntry(const Vector3d& from, const Vector3d& direction, double farthest)
      : from_(from), direction_(direction), distance_(farthest) {}

  // Between all planes. That works only if the solid has an inside.
  void TryPlanes(const ConvexShape& shape) {
    double entry = -kInfinity, exit = distance_;
    const Vector3d* side = nullptr;
    for (const ConvexShape::Face& face : shape.faces) {
      const Vector3d& corner = shape.points[shape.corners[face.first]];
      const double depth = face.normal.dot(from_ - corner);  // above the side
      const double speed = face.normal.dot(direction_);
      if (speed == 0.0) {
        if (depth > 0.0) return;
        continue;
      }
      const double distance = -depth / speed;
      if (speed > 0.0) {
        exit = std::min(exit, distance);
      } else if (distance > entry) {
        entry = distance;
        side = &face.normal;
      }
      if (entry >= exit) return;
    }
    if (side != nullptr) Try(entry, *side);
  }

  // A flat side, shifted outwards by the radius of the solid
  void TrySide(const ConvexShape& shape, const ConvexShape::Face& face) {
    const double speed = face.normal.dot(direction_);
    if (speed >= 0.0) return;
    const Vector3d start = from_ - shape.radius * face.normal;
    const auto get_corner = [&](int i) -> const Vector3d& {
      return shape.points[shape.corners[face.first + i % face.count]];
    };
    const double distance = face.normal.dot(get_corner(0) - start) / speed;
    const Vector3d place = start + distance * direction_;
    constexpr double kOverlap = 1e-9;  // m, for rounding errors
    for (int i = 0; i < face.count; ++i) {
      const Vector3d side = get_corner(i + 1) - get_corner(i);
      if (side.cross(place - get_corner(i)).dot(face.normal) <
          -kOverlap * side.norm())
        return;
    }
    Try(distance, face.normal);
  }

  void TryBall(const Vector3d& middle, double radius) {
    const Vector3d way = from_ - middle;
    TryRound(way, direction_, radius);
  }

  // A pipe without ends
  void TryPipe(const Vector3d& a, const Vector3d& b, double radius) {
    const Vector3d axis = (b - a).normalized();
    const Vector3d way = from_ - a;
    const double along = axis.dot(way), speed = axis.dot(direction_);
    const double before = distance_;
    const Vector3d normal = normal_;
    TryRound(way - along * axis, direction_ - speed * axis, radius);
    const double place = along + distance_ * speed;
    if (distance_ < before && (place < 0.0 || place > (b - a).norm())) {
      distance_ = before;
      normal_ = normal;
    }
  }

  double GetDistance() const { return distance_; }
  const Vector3d& GetNormal() const { return normal_; }

 private:
  // Where a ray that starts at `way` gets into a circle or a ball around 0
  void TryRound(const Vector3d& way, const Vector3d& direction, double radius) {
    const double square = direction.squaredNorm();
    const double half = way.dot(direction);
    const double rest =
        half * half - square * (way.squaredNorm() - radius * radius);
    if (rest < 0.0 || square == 0.0) return;
    const double distance = (-half - std::sqrt(rest)) / square;
    Try(distance, (way + distance * direction) / radius);
  }

  void Try(double distance, const Vector3d& normal) {
    if (distance < 0.0 || distance >= distance_) return;
    distance_ = distance;
    normal_ = normal;
  }

  Vector3d from_, direction_;
  double distance_;
  Vector3d normal_ = Vector3d::Zero();
};

}  // namespace

bool FindEntry(const ConvexShape& shape, const Vector3d& from,
               const Vector3d& direction, double* distance, Vector3d* normal) {
  RayEntry entry(from, direction, *distance);
  if (shape.radius == 0.0 && shape.faces.size() > 2) {
    entry.TryPlanes(shape);
  } else {
    // All that it is made of: sides, edges and corners
    for (const ConvexShape::Face& face : shape.faces) {
      entry.TrySide(shape, face);
      if (shape.radius == 0.0) continue;
      for (int i = 0; i < face.count; ++i) {
        const int a = shape.corners[face.first + i];
        const int b = shape.corners[face.first + (i + 1) % face.count];
        if (a < b)  // the other side of this edge has them the other way round
          entry.TryPipe(shape.points[a], shape.points[b], shape.radius);
      }
    }
    if (shape.radius > 0.0) {
      if (shape.faces.empty() && shape.points.size() == 2)
        entry.TryPipe(shape.points[0], shape.points[1], shape.radius);
      for (const Vector3d& point : shape.points)
        entry.TryBall(point, shape.radius);
    }
  }
  if (entry.GetDistance() >= *distance) return false;

  if (shape.radius > 0.0) {
    // From the inside of one part it could get into another one
    ConvexShape start;
    start.points = {from};
    Separation separation;
    if (!FindSeparation(start, shape, from - shape.points[0], &separation) ||
        separation.gap < shape.radius)
      return false;
  }
  *distance = entry.GetDistance();
  *normal = entry.GetNormal();
  return true;
}

}  // namespace projectairsim
}  // namespace microsoft
