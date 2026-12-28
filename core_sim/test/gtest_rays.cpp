// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <Eigen/Geometry>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <vector>

#include "core_sim/rays/height_grid.hpp"
#include "core_sim/rays/ray_tree.hpp"
#include "core_sim/rays/triangle_tree.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

using Eigen::AlignedBox3f;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::Vector3f;

namespace {

constexpr float kFar = 1000.0f;

struct Triangle {
  Vector3f a, ab, ac;
};

using Tree = projectairsim::TriangleTree<Triangle>;

class Dice {
 public:
  explicit Dice(unsigned seed) : random_(seed) {}

  float Roll(float low, float high) {
    return std::uniform_real_distribution<float>(low, high)(random_);
  }

  Vector3f RollPlace(float reach) {
    const float x = Roll(-reach, reach), y = Roll(-reach, reach);
    return {x, y, Roll(-reach, reach)};
  }

  Vector3f RollDirection() {
    while (true) {
      const Vector3f direction = RollPlace(1.0f);
      if (direction.norm() > 0.1f && direction.norm() < 1.0f)
        return direction.normalized();
    }
  }

 private:
  std::mt19937 random_;
};

std::vector<Triangle> MakeTriangles(int count, Dice* dice) {
  std::vector<Triangle> triangles;
  for (int i = 0; i < count; ++i) {
    const Vector3f a = dice->RollPlace(10.0f);
    const Vector3f ab = dice->RollPlace(2.0f);
    triangles.push_back({a, ab, dice->RollPlace(2.0f)});
  }
  return triangles;
}

// The closed surface of a box, seen from outside
std::vector<Triangle> MakeBox(const Vector3f& half) {
  std::vector<Triangle> triangles;
  for (int axis = 0; axis < 3; ++axis) {
    for (float side : {-1.0f, 1.0f}) {
      Vector3f normal = Vector3f::Zero(), right = Vector3f::Zero();
      normal[axis] = side;
      right[(axis + 1) % 3] = 1.0f;
      const Vector3f up = normal.cross(right);
      const auto get_corner = [&](float x, float y) {
        return Vector3f((normal + x * right + y * up).cwiseProduct(half));
      };
      const Vector3f a = get_corner(-1, -1), b = get_corner(1, -1);
      const Vector3f c = get_corner(1, 1), d = get_corner(-1, 1);
      triangles.push_back({a, b - a, c - a});
      triangles.push_back({a, c - a, d - a});
    }
  }
  return triangles;
}

}  // namespace

TEST(RayTree, TellsAllBoxesInTheWayAndTheCloserOnesFirst) {
  // Boxes in a row, so a ray along the row gets to all of them
  std::vector<AlignedBox3f> boxes;
  for (int i = 0; i < 100; ++i) {
    const Vector3f middle(3.0f * ((37 * i) % 100), 0.0f, 0.0f);
    boxes.emplace_back(middle - Vector3f::Ones(), middle + Vector3f::Ones());
  }
  std::vector<int> order;
  const projectairsim::RayTree tree(boxes, &order);
  ASSERT_EQ(order.size(), boxes.size());

  // From both ends of the row
  for (const float side : {-1.0f, 1.0f}) {
    std::vector<float> distances;
    tree.Follow({150.0f + side * 200.0f, 0.5f, 0.5f}, -side * Vector3f::UnitX(),
                kFar, [&](int first, int end, float*) {
                  float closest = kFar;
                  for (int i = first; i < end; ++i) {
                    const float place = boxes[order[i]].center().x();
                    closest = std::min(closest, side * (150.0f - place));
                  }
                  distances.push_back(closest);
                });
    EXPECT_GE(distances.size(), 34u);  // not more than three together
    EXPECT_TRUE(std::is_sorted(distances.begin(), distances.end())) << side;
  }

  // And nothing behind the place where the ray ends
  int count = 0;
  tree.Follow({-5.0f, 0.5f, 0.5f}, Vector3f::UnitX(), kFar,
              [&](int first, int end, float* farthest) {
                ++count;
                *farthest = 5.5f;
              });
  EXPECT_EQ(count, 1);
  tree.Follow({-5.0f, 5.0f, 0.5f}, Vector3f::UnitX(), kFar,
              [&](int, int, float*) { ADD_FAILURE() << "beside all boxes"; });
}

TEST(RayTree, CanBeEmpty) {
  std::vector<int> order = {1, 2, 3};
  const projectairsim::RayTree tree({}, &order);
  EXPECT_TRUE(order.empty());
  tree.Follow(Vector3f::Zero(), Vector3f::UnitX(), kFar,
              [&](int, int, float*) { ADD_FAILURE(); });
  projectairsim::RayTree().Follow(Vector3f::Zero(), Vector3f::UnitX(), kFar,
                                  [&](int, int, float*) { ADD_FAILURE(); });
}

TEST(TriangleTree, FindsTheSameAsLookingAtAll) {
  Dice dice(1);
  const auto triangles = MakeTriangles(2000, &dice);
  const Tree tree(triangles);
  ASSERT_EQ(tree.GetTriangles().size(), triangles.size());
  int found_count = 0;
  for (int i = 0; i < 3000; ++i) {
    const Vector3f from = dice.RollPlace(12.0f);
    const Vector3f direction = dice.RollDirection();
    const float farthest = i % 2 == 0 ? kFar : 3.0f;

    // Solves from + distance * direction = a + u * ab + v * ac. A ray along an
    // edge may get to the triangle or not.
    float at_least = farthest, at_most = farthest;
    for (const Triangle& triangle : triangles) {
      Eigen::Matrix3d m;
      m << triangle.ab.cast<double>(), triangle.ac.cast<double>(),
          -direction.cast<double>();
      const Vector3d x =
          m.inverse() * (from - triangle.a).cast<double>().eval();
      if (x[2] <= 0) continue;
      const float to = static_cast<float>(x[2]);
      const double inside = std::min({x[0], x[1], 1 - x[0] - x[1]});
      if (inside > -1e-3) at_least = std::min(at_least, to);
      if (inside > 1e-3) at_most = std::min(at_most, to);
    }
    float distance = farthest;
    const int found = tree.Find(from, direction, &distance);
    EXPECT_GE(distance, at_least - 2e-3f) << i;
    EXPECT_LE(distance, at_most + 2e-3f) << i;
    EXPECT_EQ(found >= 0, distance < farthest) << i;
    if (found >= 0) ++found_count;
  }
  EXPECT_GT(found_count, 1000);
}

TEST(TriangleTree, LeavesNoGapsBetweenTriangles) {
  // Rays to the edges and corners of boxes that are turned somehow. They get to
  // one of the sides, whatever the rounding errors are.
  Dice dice(2);
  int missed = 0;
  for (int i = 0; i < 100; ++i) {
    const Vector3f half(dice.Roll(0.1f, 9.0f), dice.Roll(0.1f, 9.0f),
                        dice.Roll(0.1f, 9.0f));
    const Eigen::AngleAxisf turn(dice.Roll(0.0f, 3.0f), dice.RollDirection());
    const Vector3f place = dice.RollPlace(20.0f);
    auto triangles = MakeBox(half);
    for (Triangle& triangle : triangles) {
      triangle.a = turn * triangle.a + place;
      triangle.ab = turn * triangle.ab;
      triangle.ac = turn * triangle.ac;
    }
    const Tree tree(triangles);
    for (int k = 0; k < 1000; ++k) {
      // From inside, so that every direction leads to a side
      const Vector3f from =
          turn * (0.8f * dice.RollPlace(1.0f).cwiseProduct(half)) + place;
      const Triangle& triangle = triangles[k % triangles.size()];
      const Vector3f to =
          k % 3 == 0   ? triangle.a
          : k % 3 == 1 ? triangle.a + dice.Roll(0.0f, 1.0f) * triangle.ab
                       : triangle.a + dice.Roll(0.0f, 1.0f) * triangle.ac;
      float distance = kFar;
      if (tree.Find(from, (to - from).normalized(), &distance) < 0) ++missed;
    }
  }
  EXPECT_EQ(missed, 0);
}

TEST(TriangleTree, GoesOnWhereSomebodySaysThatThereIsNothing) {
  // Two walls, 1 m and 2 m to the north. They show to the south.
  const auto make_wall = [](float north) {
    return Triangle{
        {north, -1.0f, 1.0f}, {0.0f, 4.0f, 0.0f}, {0.0f, 0.0f, -4.0f}};
  };
  const Tree tree({make_wall(1.0f), make_wall(2.0f)});
  const Vector3f from = Vector3f::Zero(), north = Vector3f::UnitX();
  float distance = kFar;
  EXPECT_GE(tree.Find(from, north, &distance), 0);
  EXPECT_FLOAT_EQ(distance, 1.0f);

  // The first one has a hole there
  distance = kFar;
  int count = 0;
  const int found = tree.Find(
      from, north, &distance,
      [&](const Triangle& triangle, const projectairsim::TrianglePlace& place) {
        ++count;
        EXPECT_FLOAT_EQ(place.u, 0.25f);
        EXPECT_FLOAT_EQ(place.v, 0.25f);
        EXPECT_TRUE(place.is_front);
        return triangle.a.x() > 1.5f;
      });
  ASSERT_GE(found, 0);
  EXPECT_EQ(tree.GetTriangles()[found].a.x(), 2.0f);
  EXPECT_FLOAT_EQ(distance, 2.0f);
  EXPECT_EQ(count, 2);

  // From the other side it sees their backs
  distance = kFar;
  EXPECT_LT(
      tree.Find({5.0f, 0.0f, 0.0f}, -north, &distance,
                [](const Triangle&, const projectairsim::TrianglePlace& place) {
                  return place.is_front;
                }),
      0);
  EXPECT_EQ(distance, kFar);
}

// --------------------------------------------------------------------------

namespace {

// Hills that are up to `height` high, and holes that are as deep
projectairsim::HeightGrid MakeHills(int count_x, int count_y, float height,
                                    unsigned seed, std::vector<float>* depths) {
  Dice dice(seed);
  depths->clear();
  for (int i = 0; i < count_x * count_y; ++i)
    depths->push_back(dice.Roll(-height, height));
  return projectairsim::HeightGrid(
      {-20.0, 7.0}, {0.5, 0.75}, count_x, count_y,
      std::make_shared<const std::vector<float>>(*depths));
}

}  // namespace

TEST(HeightGrid, FindsTheSameAsItsTriangles) {
  constexpr int kCountX = 70, kCountY = 41;
  std::vector<float> depths;
  const auto grid = MakeHills(kCountX, kCountY, 1.5f, 3, &depths);
  std::vector<Triangle> triangles;
  const auto get_corner = [&](int x, int y) {
    return Vector3f(-20.0f + 0.5f * x, 7.0f + 0.75f * y,
                    depths[x * kCountY + y]);
  };
  for (int x = 0; x + 1 < kCountX; ++x) {
    for (int y = 0; y + 1 < kCountY; ++y) {
      const Vector3f a = get_corner(x, y), c = get_corner(x + 1, y + 1);
      const Vector3f b = get_corner(x + 1, y), d = get_corner(x, y + 1);
      // They show upwards, and that is where z gets smaller
      triangles.push_back({a, c - a, b - a});
      triangles.push_back({a, d - a, c - a});
    }
  }
  const Tree tree(triangles);
  Dice dice(4);
  int found_count = 0;
  for (int i = 0; i < 20000; ++i) {
    const Vector3f from(dice.Roll(-25.0f, 20.0f), dice.Roll(0.0f, 42.0f),
                        dice.Roll(-6.0f, 2.0f));
    Vector3f direction = dice.RollDirection();
    if (i % 5 == 0) direction = Vector3f::UnitZ();
    if (i % 5 == 1) direction = Vector3f(1.0f, 0.0f, 0.2f).normalized();
    if (i % 5 == 2) direction = Vector3f(0.0f, -1.0f, 0.1f).normalized();
    float expected = kFar;
    bool is_at_edge = false;
    const int number = tree.Find(
        from, direction, &expected,
        [&](const Triangle&, const projectairsim::TrianglePlace& place) {
          if (!place.is_front) return false;
          is_at_edge =
              std::min({place.u, place.v, 1 - place.u - place.v}) < 1e-3f;
          return true;
        });
    // There it may also get to the next one, or just miss the top of a hill
    if (is_at_edge) continue;
    double distance = kFar;
    Vector3f normal;
    const bool found = grid.Find(from.cast<double>(), direction.cast<double>(),
                                 &distance, &normal);
    ASSERT_EQ(found, number >= 0) << i;
    if (!found) continue;
    ++found_count;
    EXPECT_NEAR(distance, expected, 1e-3) << i;
    const Triangle& triangle = tree.GetTriangles()[number];
    const Vector3f outwards = triangle.ab.cross(triangle.ac).normalized();
    EXPECT_NEAR(normal.dot(outwards), 1.0f, 1e-3f) << i;
  }
  EXPECT_GT(found_count, 5000);
}

TEST(HeightGrid, HasNoGapsBetweenCells) {
  constexpr int kCountX = 70, kCountY = 41;
  std::vector<float> depths;
  const auto grid = MakeHills(kCountX, kCountY, 0.05f, 5, &depths);
  const auto get_corner = [&](int x, int y) {
    return Vector3d(-20.0 + 0.5 * x, 7.0 + 0.75 * y, depths[x * kCountY + y]);
  };
  Dice dice(6);
  for (int i = 0; i < 40000; ++i) {
    // To corners of the cells, and to places on their edges and diagonals
    const int x = static_cast<int>(dice.Roll(1.0f, kCountX - 2.0f));
    const int y = static_cast<int>(dice.Roll(1.0f, kCountY - 2.0f));
    const Vector3d corner = get_corner(x, y);
    const Vector3d others[] = {corner, get_corner(x + 1, y),
                               get_corner(x, y + 1), get_corner(x + 1, y + 1)};
    const Vector3d to =
        corner + dice.Roll(0.0f, 1.0f) * (others[i % 4] - corner);
    // From straight above or from the side, but always more steeply than the
    // slopes of these low hills
    const double aside = i % 3 * 2.0;
    const Vector3d from(to.x() + aside * dice.Roll(-1.0f, 1.0f),
                        to.y() + aside * dice.Roll(-1.0f, 1.0f), -5.0);
    double distance = kFar;
    Vector3f normal;
    ASSERT_TRUE(grid.Find(from, (to - from).normalized(), &distance, &normal))
        << from.transpose() << " to " << to.transpose();
    ASSERT_NEAR(distance, (to - from).norm(), 1e-6);
  }
}

TEST(HeightGrid, LetsRaysThroughItsHoles) {
  // Four cells in a row, 1 m deep. One of them is no ground at all, and the
  // edge of another one is unknown.
  const auto depths = std::make_shared<std::vector<float>>(10, 1.0f);
  const auto holes = std::make_shared<std::vector<bool>>(4, false);
  (*holes)[1] = true;  // the cell from x = 1 to 2
  const projectairsim::HeightGrid grid({0.0, 0.0}, {1.0, 1.0}, 5, 2, depths,
                                       holes);
  const auto others = std::make_shared<std::vector<float>>(*depths);
  (*others)[8] = std::numeric_limits<float>::quiet_NaN();  // x = 4
  const projectairsim::HeightGrid unknown({0.0, 0.0}, {1.0, 1.0}, 5, 2, others);
  const auto is_there = [](const projectairsim::HeightGrid& looked_at,
                           double x) {
    double distance = kFar;
    Vector3f normal;
    const bool found =
        looked_at.Find({x, 0.5, 0.0}, Vector3d::UnitZ(), &distance, &normal);
    if (found) EXPECT_NEAR(distance, 1.0, 1e-6);
    return found;
  };
  EXPECT_TRUE(is_there(grid, 0.5));
  EXPECT_FALSE(is_there(grid, 1.5));
  EXPECT_TRUE(is_there(grid, 2.5));
  EXPECT_TRUE(is_there(grid, 3.5));
  EXPECT_TRUE(is_there(unknown, 1.5));
  EXPECT_FALSE(is_there(unknown, 3.5));

  // Through the hole it gets below the ground, and from there it does not see
  // it
  double distance = kFar;
  Vector3f normal;
  EXPECT_FALSE(grid.Find({1.5, 0.5, 0.9}, Vector3d(1.0, 0.0, 0.5).normalized(),
                         &distance, &normal));
  EXPECT_FALSE(
      grid.Find({2.5, 0.5, 2.0}, -Vector3d::UnitZ(), &distance, &normal));
  EXPECT_EQ(distance, kFar);
}

TEST(HeightGrid, EndsWhereTheRayEnds) {
  const projectairsim::HeightGrid grid(
      {0.0, 0.0}, {1.0, 1.0}, 5, 5,
      std::make_shared<std::vector<float>>(25, 10.0f));
  Vector3f normal;
  double distance = 9.9;
  EXPECT_FALSE(
      grid.Find({2.2, 2.7, 0.0}, Vector3d::UnitZ(), &distance, &normal));
  EXPECT_EQ(distance, 9.9);
  distance = 10.1;
  EXPECT_TRUE(
      grid.Find({2.2, 2.7, 0.0}, Vector3d::UnitZ(), &distance, &normal));
  EXPECT_NEAR(distance, 10.0, 1e-9);
  EXPECT_NEAR(normal.z(), -1.0f, 1e-6f);

  // Beside it, and with too few heights for a cell
  EXPECT_FALSE(
      grid.Find({-0.1, 2.7, 0.0}, Vector3d::UnitZ(), &distance, &normal));
  EXPECT_FALSE(
      projectairsim::HeightGrid({0.0, 0.0}, {1.0, 1.0}, 1, 1,
                                std::make_shared<std::vector<float>>(1, 1.0f))
          .Find({0.0, 0.0, 0.0}, Vector3d::UnitZ(), &distance, &normal));
  EXPECT_FALSE(projectairsim::HeightGrid().Find(
      {0.0, 0.0, 0.0}, Vector3d::UnitZ(), &distance, &normal));
}
