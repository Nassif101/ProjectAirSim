// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_MODEL_BUILDER_HPP_
#define CORE_SIM_SRC_WORLD_MODEL_BUILDER_HPP_

#include <Eigen/Geometry>
#include <limits>
#include <string>
#include <vector>

#include "core_sim/world/generated_world.hpp"

namespace microsoft {
namespace projectairsim {

const Eigen::Vector3d kNorth(1.0, 0.0, 0.0);
const Eigen::Vector3d kEast(0.0, 1.0, 0.0);
const Eigen::Vector3d kUpwards(0.0, 0.0, -1.0);

// The sides of a box, to be added up
enum BoxSide {
  kLowerSide = 1,
  kUpperSide = 2,
  kSouthSide = 4,
  kNorthSide = 8,
  kEastSide = 16,
  kWestSide = 32
};

// Horizontally in this direction, in rad clockwise from north
Eigen::Vector3d GetHeading(double angle);

// Any direction that is perpendicular to this one
Eigen::Vector3d GetAcross(const Eigen::Vector3d& direction);

// Puts a model together from simple shapes
class ModelBuilder {
 public:
  explicit ModelBuilder(const std::string& name);

  // Turns and shifts all shapes that are added from now on
  void SetPlace(const Eigen::Affine3d& place) { place_ = place; }

  // Which look the shapes from now on belong to. 0 has the most details.
  void SetLook(int look);

  // The shapes from now on belong to this part, until the next one. Returns its
  // number.
  int AddPart(const WorldPart& part);

  // From now on, sides with four corners are divided into pieces that are not
  // larger than this in m, because light can only change from point to point
  void SetLargestPiece(double size) { largest_piece_ = size; }

  // A flat side without dents. Seen from outside, the corners go round against
  // the clock.
  void AddSide(const std::vector<Eigen::Vector3d>& corners,
               const std::string& material);

  // One that both can be seen and stops vehicles
  void AddBox(const Eigen::Vector3d& center, const Eigen::Vector3d& size,
              const std::string& material);

  // The same between two heights over the ground
  void AddBoard(double south, double north, double west, double east,
                double low, double high, const std::string& material);

  // One that can only be seen, without the sides that something else hides
  void AddThinBox(const Eigen::Vector3d& center, const Eigen::Vector3d& size,
                  const std::string& material, int hidden_sides = 0);

  // A flat outline without dents that is pulled along a way. Both can be seen
  // and stop vehicles.
  void AddPrism(const std::vector<Eigen::Vector3d>& outline,
                const Eigen::Vector3d& way, const std::string& material);

  // A round pipe through some places. It can only be seen.
  void AddTube(const std::vector<Eigen::Vector3d>& centers,
               const std::vector<double>& radii, int sides,
               const std::string& material, const std::string& ends = "");

  // A closed round body through some rings, like a limb. Each ring goes around
  // its center, as far away as these two vectors at its sides and in front of
  // it. It can only be seen.
  struct Ring {
    Eigen::Vector3d center, side, front;
  };
  void AddBody(const std::vector<Ring>& rings, int sides,
               const std::string& material);

  // A straight one that also stops vehicles
  void AddPost(const Eigen::Vector3d& from, const Eigen::Vector3d& to,
               double radius, int sides, const std::string& material);

  // A ball or an egg. It can only be seen.
  void AddBall(const Eigen::Vector3d& center, const Eigen::Vector3d& radii,
               int sides, const std::string& material);

  // A picture with holes, seen from both sides. Its lower edge is in the middle
  // of `base`, and it is lit like a surface with this normal.
  void AddLeaf(const Eigen::Vector3d& base, const Eigen::Vector3d& along,
               const Eigen::Vector3d& half_across,
               const Eigen::Vector3d& normal, const std::string& material);

  // Triangles that share their corners, so they look smooth
  void AddTriangles(const std::vector<Eigen::Vector3d>& points,
                    const std::vector<Eigen::Vector3d>& normals,
                    const std::vector<Eigen::Vector2d>& picture_places,
                    const std::vector<int>& triangles,
                    const std::string& material);

  // What stops a vehicle: the hull of the points, thicker by a radius
  void AddSolid(std::vector<Eigen::Vector3d> points, double radius = 0.0);

  // The hull of `corners` and of those points that are the farthest out in some
  // direction. If the points are on leaves, vehicles only hit it where leaves
  // are.
  void AddSolidAround(const std::vector<Eigen::Vector3d>& points,
                      std::vector<Eigen::Vector3d> corners = {});

  void AddSolidBox(const Eigen::Vector3d& center, const Eigen::Vector3d& size);

  // The part of a cone between two circles
  void AddSolidCone(const Eigen::Vector3d& from, double radius_from,
                    const Eigen::Vector3d& to, double radius_to);

  WorldModel Take() { return std::move(model_); }

 private:
  WorldMesh& GetMesh(const std::string& material);
  void AddPieces(const std::vector<Eigen::Vector3d>& corners,
                 std::vector<Eigen::Vector3d>* points,
                 std::vector<int>* triangles) const;

  WorldModel model_;
  Eigen::Affine3d place_ = Eigen::Affine3d::Identity();
  int look_ = 0;
  int part_ = -1;
  double largest_piece_ = std::numeric_limits<double>::infinity();
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_MODEL_BUILDER_HPP_
