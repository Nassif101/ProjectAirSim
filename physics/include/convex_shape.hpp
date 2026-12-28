// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_CONVEX_SHAPE_HPP_
#define PHYSICS_INCLUDE_CONVEX_SHAPE_HPP_

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <vector>

namespace microsoft {
namespace projectairsim {

constexpr int kMaxShapePoints = 64;

// A solid without dents: everything between some points, made thicker by a
// radius. One point makes a ball, two make a capsule and three a triangle.
struct ConvexShape {
  // A flat side. Its corners are corners[first] and the `count` - 1 after it,
  // counter-clockwise when seen from outside.
  struct Face {
    Eigen::Vector3d normal;  // outwards
    int first;
    int count;
  };

  std::vector<Eigen::Vector3d> points;
  std::vector<Face> faces;
  std::vector<int> corners;  // of all faces, as numbers of the points
  double radius = 0.0;

  // Where the points begin and end in a direction
  double FindLowest(const Eigen::Vector3d& direction) const;
  double FindHighest(const Eigen::Vector3d& direction) const;

  Eigen::AlignedBox3d GetBox() const;  // around it, with its radius
  double GetReach() const;             // from the origin to its farthest place
};

// The solid around the points. Leaves out what sticks out by less than a
// millimetre, and the smallest details of a solid that needs more than
// kMaxShapePoints. A ball of many points gets about 6 % smaller by that.
ConvexShape MakeConvexShape(const std::vector<Eigen::Vector3d>& points,
                            double radius = 0.0);

// The same for three points, but faster. Points on a line make no triangle.
ConvexShape MakeTriangle(const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                         const Eigen::Vector3d& c);

// Turns a solid, makes it `size` times as large and moves it from the origin to
// a place. `moved` keeps its memory, so this is fast when it is used again.
void MoveShape(const ConvexShape& shape, const Eigen::Matrix3d& rotation,
               const Eigen::Vector3d& place, ConvexShape* moved,
               double size = 1.0);

// The part of a solid that lies in a box. Has no points if nothing does. Balls
// and capsules stay whole.
ConvexShape CutShape(const ConvexShape& shape, const Eigen::AlignedBox3d& box);

// A plane between two solids
struct Separation {
  Eigen::Vector3d normal;  // from b to a
  Eigen::Vector3d on_a;    // the two places that are nearest to each other
  Eigen::Vector3d on_b;
  double gap;  // between the points of both, so the radii take a part of it
};

// Finds the plane that leaves the most room. `guess` is the direction to start
// with. Returns false if the solids overlap, not counting their radii.
bool FindSeparation(const ConvexShape& a, const ConvexShape& b,
                    const Eigen::Vector3d& guess, Separation* separation);

// The place where a ray gets into a solid, if this is within `distance`, which
// gets smaller then. It is in lengths of the direction. The normal is that of
// the solid there. A ray that starts inside does not get in.
bool FindEntry(const ConvexShape& shape, const Eigen::Vector3d& from,
               const Eigen::Vector3d& direction, double* distance,
               Eigen::Vector3d* normal);

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_CONVEX_SHAPE_HPP_
