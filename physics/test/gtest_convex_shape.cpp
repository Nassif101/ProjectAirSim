// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include "convex_shape.hpp"
#include "gtest/gtest.h"

namespace microsoft {
namespace projectairsim {
namespace {

using Eigen::Vector3d;

std::vector<Vector3d> BoxCorners(const Vector3d& low, const Vector3d& high) {
  std::vector<Vector3d> corners;
  for (double x : {low.x(), high.x()})
    for (double y : {low.y(), high.y()})
      for (double z : {low.z(), high.z()}) corners.emplace_back(x, y, z);
  return corners;
}

class RandomShapes {
 public:
  double Number(double low, double high) {
    return std::uniform_real_distribution<double>(low, high)(random_);
  }

  Vector3d Direction() {
    std::normal_distribution<double> normal;
    return Vector3d(normal(random_), normal(random_), normal(random_))
        .normalized();
  }

  std::vector<Vector3d> Points(int count, double size) {
    std::vector<Vector3d> points;
    for (int i = 0; i < count; ++i)
      points.push_back(Vector3d(Number(-1, 1), Number(-1, 1), Number(-1, 1)) *
                       size);
    return points;
  }

  std::mt19937 random_{1};
};

// Goes around every face and tells the sides that it has not got twice, once
// in each direction
int CountOpenSides(const ConvexShape& shape) {
  std::multiset<std::pair<int, int>> sides;
  for (const auto& face : shape.faces)
    for (int i = 0; i < face.count; ++i)
      sides.emplace(shape.corners[face.first + i],
                    shape.corners[face.first + (i + 1) % face.count]);
  int open = 0;
  for (const auto& side : sides)
    open +=
        sides.count(side) != 1 || sides.count({side.second, side.first}) != 1;
  return open;
}

// Of a point from the solid, 0 inside
double HowFarOutside(const ConvexShape& shape, const Vector3d& point) {
  ConvexShape ball;
  ball.points = {point};
  Separation separation;
  return FindSeparation(ball, shape, Vector3d::UnitX(), &separation)
             ? separation.gap
             : 0.0;
}

}  // namespace

TEST(ConvexShape, MakesABoxFromItsCorners) {
  RandomShapes random;
  auto points = BoxCorners({-1, -2, -3}, {4, 5, 6});
  std::shuffle(points.begin(), points.end(), random.random_);
  const auto box = MakeConvexShape(points);

  EXPECT_EQ(box.points.size(), 8u);
  ASSERT_EQ(box.faces.size(), 6u);
  EXPECT_EQ(CountOpenSides(box), 0);
  for (const auto& face : box.faces) {
    ASSERT_EQ(face.count, 4);
    EXPECT_NEAR(face.normal.cwiseAbs().maxCoeff(), 1.0, 1e-12);
    // counter-clockwise, seen from outside
    const Vector3d& a = box.points[box.corners[face.first]];
    const Vector3d& b = box.points[box.corners[face.first + 1]];
    const Vector3d& c = box.points[box.corners[face.first + 2]];
    EXPECT_GT((b - a).cross(c - b).dot(face.normal), 0.0);
    // and the others are behind it
    for (const auto& point : box.points)
      EXPECT_LT((point - a).dot(face.normal), 1e-9);
  }
}

TEST(ConvexShape, LeavesOutWhatIsInside) {
  RandomShapes random;
  auto points = BoxCorners({-1, -1, -1}, {1, 1, 1});
  for (const auto& point : random.Points(500, 1.0)) points.push_back(point);
  points.emplace_back(1.0, 0.3, 0.2);  // on a side
  points.emplace_back(1.0, 1.0, 0.2);  // on an edge
  points.push_back(points.front());    // twice
  const auto box = MakeConvexShape(points);
  EXPECT_EQ(box.points.size(), 8u);
  EXPECT_EQ(box.faces.size(), 6u);

  // The last one is on an edge, but sticks out as much as others for a while
  points = {{0, 1, 1}, {0, 2, 0}, {2, 0, 0}, {2, 2, 0}, {2, 2, 2}, {1, 2, 0}};
  EXPECT_EQ(MakeConvexShape(points).points.size(), 5u);
}

// One corner is a bit away from where it should be
TEST(ConvexShape, KeepsASideThatIsAlmostFlat) {
  for (double low : {0.0003, 0.002}) {
    auto points = BoxCorners({-1, -1, -1}, {1, 1, 1});
    points.back().z() -= low;
    EXPECT_EQ(MakeConvexShape(points).faces.size(), low < 0.001 ? 6u : 7u);
  }
}

TEST(ConvexShape, CanBeFlatOrThin) {
  const auto ball = MakeConvexShape({{1, 2, 3}}, 0.5);
  EXPECT_EQ(ball.points.size(), 1u);
  EXPECT_TRUE(ball.faces.empty());
  EXPECT_EQ(ball.radius, 0.5);

  const auto capsule = MakeConvexShape({{0, 0, 0}, {1, 0, 0}, {3, 0, 0}}, 0.5);
  EXPECT_EQ(capsule.points.size(), 2u);
  EXPECT_TRUE(capsule.faces.empty());

  // A flat thing has two sides
  const auto sheet =
      MakeConvexShape({{0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {0, 1, 0}, {1, 1, 0}});
  EXPECT_EQ(sheet.points.size(), 4u);
  ASSERT_EQ(sheet.faces.size(), 2u);
  EXPECT_EQ(CountOpenSides(sheet), 0);
  EXPECT_NEAR(sheet.faces[0].normal.dot(sheet.faces[1].normal), -1.0, 1e-12);
}

TEST(ConvexShape, MakesTheSameTriangleFaster) {
  const Vector3d a(1, 2, 3), b(4, 2, 1), c(-1, 0, 5);
  const auto triangle = MakeTriangle(a, b, c);
  EXPECT_EQ(triangle.points, (std::vector<Vector3d>{a, b, c}));
  ASSERT_EQ(triangle.faces.size(), 2u);
  EXPECT_EQ(CountOpenSides(triangle), 0);
  const auto expected = MakeConvexShape({a, b, c});
  EXPECT_NEAR(std::abs(triangle.faces[0].normal.dot(expected.faces[0].normal)),
              1.0, 1e-12);
  EXPECT_TRUE(triangle.faces[0].normal == -triangle.faces[1].normal);
  EXPECT_GT((b - a).cross(c - b).dot(triangle.faces[0].normal), 0.0);

  // The middle one of three points on a line is of no use
  const auto line = MakeTriangle(a, 0.5 * (a + b), b);
  EXPECT_EQ(line.points.size(), 2u);
  EXPECT_TRUE(line.faces.empty());
}

TEST(ConvexShape, KeepsAllPointsOfRandomSolids) {
  RandomShapes random;
  int with_open_sides = 0;
  for (int i = 0; i < 300; ++i) {
    const double size = std::pow(10.0, random.Number(-1.0, 2.0));
    const auto points = random.Points(4 + i % 40, size);
    const auto shape = MakeConvexShape(points);
    if (CountOpenSides(shape) > 0) ++with_open_sides;
    for (const auto& point : points)
      EXPECT_LT(HowFarOutside(shape, point), 0.0011);
  }
  // Where the corners of a small one nearly lie in a plane, a tiny side can be
  // missing
  EXPECT_LE(with_open_sides, 5);
}

// Unity hands over every corner of a mesh, and a round one has many
TEST(ConvexShape, SimplifiesRoundThings) {
  std::vector<Vector3d> ball, column;
  for (int i = 0; i <= 48; ++i)
    for (int k = 0; k < 96; ++k) {
      const double up = M_PI * i / 48, around = 2 * M_PI * k / 96;
      ball.emplace_back(0.5 * std::sin(up) * std::cos(around),
                        0.5 * std::sin(up) * std::sin(around),
                        0.5 * std::cos(up));
      column.emplace_back(0.5 * std::cos(around), 0.5 * std::sin(around),
                          i / 12.0);
    }
  const auto deviation = [](const std::vector<Vector3d>& points) {
    const auto shape = MakeConvexShape(points);
    EXPECT_LE(shape.points.size(), static_cast<size_t>(kMaxShapePoints));
    double farthest = 0.0;
    for (const auto& point : points)
      farthest = std::max(farthest, HowFarOutside(shape, point));
    return farthest;
  };
  EXPECT_LT(deviation(ball), 0.03);
  EXPECT_LT(deviation(column), 0.01);
}

// The ground of a map can be one box of 40 km. To calculate with its corners
// would take away the digits that a contact needs.
TEST(ConvexShape, CutsOutAPart) {
  const auto ground =
      MakeConvexShape(BoxCorners({-2e4, -2e4, -1}, {2e4, 2e4, 9}));
  const auto part =
      CutShape(ground, {Vector3d(998, 1998, -3), Vector3d(1002, 2002, 1)});
  EXPECT_EQ(part.points.size(), 8u);
  EXPECT_EQ(part.faces.size(), 6u);
  EXPECT_LT((part.FindLowest(Vector3d::UnitX()) - 998), 1e-9);
  EXPECT_NEAR(part.FindHighest(Vector3d::UnitX()), 1002, 1e-9);
  EXPECT_NEAR(part.FindLowest(Vector3d::UnitZ()), -1, 1e-12);
  EXPECT_NEAR(part.FindHighest(Vector3d::UnitZ()), 1, 1e-12);

  EXPECT_TRUE(CutShape(ground, {Vector3d(0, 0, -9), Vector3d(1, 1, -2)})
                  .points.empty());
}

TEST(ConvexShape, CutsRandomSolidsRight) {
  RandomShapes random;
  const Vector3d low(-0.6, -0.5, -0.4), high(0.3, 0.7, 0.9);
  for (int i = 0; i < 200; ++i) {
    const auto shape = MakeConvexShape(random.Points(4 + i % 20, 1.0));
    const auto part = CutShape(shape, {low, high});
    for (const auto& point : random.Points(100, 1.0)) {
      const bool is_in_box = (point.array() >= low.array()).all() &&
                             (point.array() <= high.array()).all();
      const double outside = HowFarOutside(shape, point);
      if (is_in_box && outside == 0.0 && !part.points.empty()) {
        EXPECT_LT(HowFarOutside(part, point), 0.002);
      } else if (!part.points.empty() && outside > 0.002) {
        EXPECT_GT(HowFarOutside(part, point), 0.0);
      }
    }
    for (const auto& point : part.points) {
      EXPECT_LT(HowFarOutside(shape, point), 6e-4);
      EXPECT_TRUE((point.array() >= low.array() - 1e-9).all());
      EXPECT_TRUE((point.array() <= high.array() + 1e-9).all());
    }
  }
}

// A flat one has no inside, so its part must not go on beyond its edges
TEST(ConvexShape, CutsFlatOnesAtTheirEdges) {
  RandomShapes random;
  const Eigen::AlignedBox3d box(Vector3d(-0.6, -0.5, -0.4),
                                Vector3d(0.3, 0.7, 0.9));
  const auto distance = [](const Vector3d& point, const ConvexShape& shape) {
    Separation separation;
    const bool is_apart = FindSeparation(MakeConvexShape({point}), shape,
                                         Vector3d::UnitZ(), &separation);
    return is_apart ? separation.gap : 0.0;
  };
  int count = 0;
  for (int i = 0; i < 300; ++i) {
    const auto corners = random.Points(3, 1.0);
    const auto triangle = MakeTriangle(corners[0], corners[1], corners[2]);
    const auto part = CutShape(triangle, box);
    for (const Vector3d& point : part.points) {
      EXPECT_LT(distance(point, triangle), 1e-9);
      EXPECT_LT(box.exteriorDistance(point), 1e-9);
      ++count;
    }
    for (Vector3d weights : random.Points(30, 1.0)) {
      weights = weights.cwiseAbs() / weights.cwiseAbs().sum();
      const Vector3d point = weights[0] * corners[0] + weights[1] * corners[1] +
                             weights[2] * corners[2];
      if (box.contains(point) && !part.points.empty())
        EXPECT_LT(distance(point, part), 0.002);
    }
  }
  EXPECT_GT(count, 500);
}

TEST(ConvexShape, FindsTheNearestPlaces) {
  const auto box = MakeConvexShape(BoxCorners({0, 0, 0}, {1, 1, 1}));
  const auto other = MakeConvexShape(BoxCorners({1.5, 0.2, 0.3}, {2, 3, 4}));
  Separation separation;
  ASSERT_TRUE(FindSeparation(other, box, Vector3d(1, 1, 1), &separation));
  EXPECT_NEAR(separation.gap, 0.5, 1e-9);
  EXPECT_LT((separation.normal - Vector3d::UnitX()).norm(), 1e-9);
  EXPECT_NEAR(separation.on_a.x(), 1.5, 1e-9);
  EXPECT_NEAR(separation.on_b.x(), 1.0, 1e-9);

  // Corner against corner
  const auto far = MakeConvexShape(BoxCorners({2, 3, 3}, {4, 4, 4}));
  ASSERT_TRUE(FindSeparation(far, box, Vector3d(0, 0, 1), &separation));
  EXPECT_NEAR(separation.gap, 3.0, 1e-9);
  EXPECT_LT((separation.on_a - Vector3d(2, 3, 3)).norm(), 1e-9);
  EXPECT_LT((separation.on_b - Vector3d(1, 1, 1)).norm(), 1e-9);

  // Nothing is between two solids that overlap
  const auto inside = MakeConvexShape(BoxCorners({0.5, 0.5, 0.5}, {2, 2, 2}));
  EXPECT_FALSE(FindSeparation(inside, box, Vector3d(1, 0, 0), &separation));
}

// The plane between them must be true: nothing of either solid is beyond it.
// And no other plane may leave clearly more room.
// The corners of what it slides over can be far away
TEST(ConvexShape, FindsTheSmallGapAboveSomethingLong) {
  std::mt19937 random(8);
  const auto any = [&] { return 2.0 * random() / random.max() - 1.0; };
  for (double length : {0.5, 20.0, 45.0, 100.0}) {
    for (double width : {0.02, 0.5, 100.0}) {
      SCOPED_TRACE(testing::Message() << length << " m, " << width << " m");
      for (int i = 0; i < 2000; ++i) {
        const double gap = std::pow(10.0, -3.5 + 1.5 * any());
        const auto triangle =
            MakeConvexShape({{0, 0, 0}, {length, 0, 0}, {length, width, 0}});
        const double along = length * (0.5 + 0.45 * any());
        const Vector3d center(along, 0.5 * width * along / length, -gap - 0.05);
        const Eigen::AngleAxisd yaw(3.0 * any(), Vector3d::UnitZ());
        std::vector<Vector3d> corners;
        for (const Vector3d& corner :
             BoxCorners({-0.3, -0.3, -0.05}, {0.3, 0.3, 0.05})) {
          corners.push_back(center + yaw * corner);
        }
        Separation separation;
        ASSERT_TRUE(FindSeparation(MakeConvexShape(corners), triangle,
                                   Vector3d(any(), any(), any()), &separation))
            << gap;
        ASSERT_NEAR(separation.gap, gap, 1e-6);
      }
    }
  }
}

TEST(ConvexShape, FindsTheWidestGapBetweenRandomSolids) {
  RandomShapes random;
  int apart = 0;
  for (int i = 0; i < 3000; ++i) {
    const auto a = MakeConvexShape(random.Points(1 + i % 12, 0.4));
    auto points = random.Points(1 + i % 7, i % 3 == 0 ? 30.0 : 1.0);
    for (auto& point : points) point += random.Number(0, 3) * Vector3d::Ones();
    const auto b = MakeConvexShape(points);
    Separation separation;
    if (!FindSeparation(a, b, random.Direction(), &separation)) continue;
    ++apart;
    const double room =
        a.FindLowest(separation.normal) - b.FindHighest(separation.normal);
    EXPECT_NEAR(separation.normal.norm(), 1.0, 1e-9);
    EXPECT_NEAR(separation.gap, room, 1e-12);
    EXPECT_NEAR((separation.on_a - separation.on_b).norm(), separation.gap,
                1e-5 + 1e-4 * separation.gap);
    for (int k = 0; k < 200; ++k) {
      const Vector3d other =
          k < 100 ? random.Direction()
                  : Vector3d(separation.normal +
                             random.Direction() * std::pow(10.0, -k / 25.0))
                        .normalized();
      EXPECT_LT(a.FindLowest(other) - b.FindHighest(other),
                separation.gap + 1e-6 + 1e-6 * separation.gap);
    }
  }
  EXPECT_GT(apart, 1000);
}

// Tries many rays. Where one gets in, the points of the solid are as far away
// as its radius, and nothing before that is inside.
TEST(ConvexShape, FindsWhereARayGetsIn) {
  RandomShapes random;
  int inside = 0, found = 0, beside = 0;
  for (int i = 0; i < 3000; ++i) {
    const double radius = i % 3 == 0 ? 0.0 : random.Number(0.01, 0.8);
    const ConvexShape shape =
        MakeConvexShape(random.Points(1 + i % 12, 1.0), radius);
    const auto get_gap = [&](const Vector3d& place) {
      Separation separation;
      return FindSeparation(MakeConvexShape({place}), shape, place, &separation)
                 ? separation.gap - radius
                 : -radius;
    };
    const Vector3d from = random.Points(1, i % 5 == 0 ? 0.5 : 3.0)[0];
    // Many of them go to a place in the solid. A longer direction only changes
    // the unit of the distance.
    const double length = random.Number(0.5, 2.0);
    const Vector3d way = i % 4 == 0
                             ? random.Direction()
                             : (random.Points(1, 0.5)[0] - from).normalized();
    double distance = 10.0 / length;
    Vector3d normal;
    const bool gets_in =
        FindEntry(shape, from, length * way, &distance, &normal);
    distance *= length;
    if (radius > 0.0 && get_gap(from) < 0.0) {
      EXPECT_FALSE(gets_in) << i;
      ++inside;
      continue;
    }
    if (gets_in) {
      ++found;
      const Vector3d place = from + distance * way;
      EXPECT_NEAR(get_gap(place), 0.0, 1e-6) << i;
      EXPECT_NEAR(normal.norm(), 1.0, 1e-9);
      EXPECT_LE(normal.dot(way), 1e-9);
      // Nothing of the solid is in front of this side, as far as sides are flat
      EXPECT_LE(shape.FindHighest(normal), normal.dot(place) + 6e-4) << i;
    } else {
      ++beside;
      EXPECT_DOUBLE_EQ(distance, 10.0);
    }
    // Flat ones without a radius have no inside
    if (radius == 0.0) continue;
    const int steps = 200;
    for (int k = 1; k < steps; ++k)
      ASSERT_GT(get_gap(from + distance * k / steps * way), -1e-6) << i;
  }
  EXPECT_GT(inside, 100);
  EXPECT_GT(found, 500);
  EXPECT_GT(beside, 300);
}

TEST(ConvexShape, LetsRaysIntoFlatOnesFromBothSides) {
  const ConvexShape side =
      MakeConvexShape({{0, 0, 0}, {2, 0, 0}, {2, 1, 0}, {0, 1, 0}});
  const auto look = [&](const Vector3d& from, const Vector3d& way) {
    double distance = 5.0;
    Vector3d normal;
    if (!FindEntry(side, from, way, &distance, &normal)) return -1.0;
    EXPECT_NEAR(normal.dot(way), -1.0, 1e-12);
    return distance;
  };
  EXPECT_NEAR(look({1.5, 0.5, -3}, {0, 0, 1}), 3.0, 1e-12);
  EXPECT_NEAR(look({1.5, 0.5, 2}, {0, 0, -1}), 2.0, 1e-12);
  EXPECT_NEAR(look({0, 0, 2}, {0, 0, -1}), 2.0, 1e-12);  // its corner
  EXPECT_EQ(look({2.1, 0.5, -3}, {0, 0, 1}), -1.0);
  EXPECT_EQ(look({1.5, 0.5, -3}, {0, 0, -1}), -1.0);
  EXPECT_EQ(look({1.5, 0.5, -5.1}, {0, 0, 1}), -1.0);  // too far away
}

// The surface of a solid must not get lost or shifted because it is large
TEST(ConvexShape, IsExactForRaysAlsoIfItIsHuge) {
  const ConvexShape ground =
      MakeConvexShape(BoxCorners({-1e6, -1e6, 0}, {1e6, 1e6, 1000}));
  double distance = 100.0;
  Vector3d normal;
  EXPECT_TRUE(FindEntry(ground, {12345.6, -999.9, -1.25}, {0, 0, 1}, &distance,
                        &normal));
  EXPECT_NEAR(distance, 1.25, 1e-9);
  // From the inside it cannot be seen
  distance = 1e7;
  EXPECT_FALSE(FindEntry(ground, {0, 0, 1}, {0, 0, -1}, &distance, &normal));
}

}  // namespace projectairsim
}  // namespace microsoft
