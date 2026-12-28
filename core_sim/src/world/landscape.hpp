// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_LANDSCAPE_HPP_
#define CORE_SIM_SRC_WORLD_LANDSCAPE_HPP_

#include <Eigen/Geometry>
#include <cstdint>
#include <string>
#include <vector>

#include "building_models.hpp"
#include "core_sim/world/generated_world.hpp"
#include "world_filler.hpp"
#include "world_random.hpp"
#include "world_types.hpp"

namespace microsoft {
namespace projectairsim {

// A road that goes around in a wavy ring
class RingRoad {
 public:
  static constexpr double kWidth = 5.5;  // m
  static constexpr double kFar = 30.0;   // m

  // It is a round one without waves, and with 1 it can be a fifth nearer to the
  // middle or farther away
  RingRoad(const Eigen::Vector2d& middle, const Eigen::Vector2d& radii,
           double waves, WorldRandom* random);

  // In its middle, clockwise and about 2 m apart
  const std::vector<Eigen::Vector2d>& GetPlaces() const { return places_; }

  // To the right of somebody who goes around clockwise
  Eigen::Vector2d GetRight(int number) const;

  // How far a place is from the middle of the road, or kFar if that is more.
  // `along` gets the nearest place on the road: 2.5 is between the numbers 2
  // and 3.
  double GetDistance(const Eigen::Vector2d& place,
                     double* along = nullptr) const;

 private:
  static constexpr double kCell = 10.0;  // m

  std::vector<Eigen::Vector2d> places_;
  // Which places can be the nearest ones for each cell of a grid
  Eigen::Vector2d corner_;
  int rows_ = 0, columns_ = 0;
  std::vector<std::vector<int>> cells_;
};

// Fields that are next to each other in rows
class Parcels {
 public:
  enum Kind { kMeadow = 0, kPlowed = 1, kCrop = 2, kWood = 3 };
  struct Border {
    Eigen::Vector2d from, to;
  };

  // They cover everything that is not farther away than `reach` from the
  // middle. The rows are `width` m wide, and `woods` is the share of woods.
  Parcels(const Eigen::Vector2d& middle, double reach, double width,
          double woods, WorldRandom* random);

  Kind GetKind(const Eigen::Vector2d& place, double* to_border) const;
  std::vector<Border> GetBorders() const;
  double GetHeading() const { return heading_; }

 private:
  struct Row {
    std::vector<double> borders;
    std::vector<Kind> kinds;  // from each border to the next one
  };

  Eigen::Vector2d middle_;
  double width_, heading_, start_;
  std::vector<Row> rows_;
};

struct LandscapeSettings {
  Eigen::AlignedBox2d area;                      // to fly in
  double margin = 60.0;                          // m, around it
  int ground_count = 513;                        // heights in each direction
  double hill_height = 5.0, hill_length = 65.0;  // m
  // It is flat in this box, here only at the start, and so many m around it
  Eigen::AlignedBox2d flat{Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()};
  double flat_edge = 4.0;
  Eigen::Vector2d goal;
  Eigen::Vector2d road_middle, road_radii;
  double road_waves = 1.0;
  // A power line goes through this place to both sides
  Eigen::Vector2d line_place;
  double line_heading = 0.0;
  int buildings = 5;
  int farms = 0;              // the buildings are in so many groups, if any
  double trees = 15.0;        // per hectare
  double field_width = 50.0;  // m
  double woods = 0.0;         // the share of the fields that are one
  double edge_trees = 5.2;    // m, between those that are around everything
  // Fences, bushes and straw are only here
  Eigen::AlignedBox2d details;
};

// Hills with fields, farms along a road, a power line, trees and hedges
class Landscape {
 public:
  Landscape(const LandscapeSettings& settings, uint64_t seed,
            const RobotPlaces& robots);

  // Fewer than there should be if there is no room for all of them
  int CountBuildings() const { return static_cast<int>(sites_.size()); }

  WorldGround MakeGround() const;

  // The buildings are always in the same places. Another attempt puts the trees
  // and all that is small elsewhere.
  void AddThings(int attempt, WorldFiller* filler) const;

  const RingRoad& GetRoad() const { return road_; }

  double GetHeight(const Eigen::Vector2d& place) const;

 private:
  // A building with some level ground around it
  struct Site {
    int building;
    Eigen::Vector2d place;
    double heading, height;
    Eigen::Vector2d half;  // m, of the level ground, ahead and to its sides
    double to_road;        // m, from the building's middle
    int vehicle;           // to its left (-1) or right (1), or none (0)

    // How far something is away from the level ground
    double GetDistance(const Eigen::Vector2d& other) const;

    // Is it surely farther away than this? Much faster than the one above.
    bool IsBeyond(double distance, const Eigen::Vector2d& other) const;
  };

  double GetHill(const Eigen::Vector2d& place) const;
  double GetRoadHeight(double along) const;
  std::vector<double> GetShares(const Eigen::Vector2d& place) const;
  double GetDistanceToLine(const Eigen::Vector2d& place) const;
  void PlanSites(const RobotPlaces& robots);
  bool HasRoom(const Site& site, const RobotPlaces& robots) const;
  void PlanLine(const RobotPlaces& robots);
  // How far the cables between two masts are over the ground at least
  double GetCableRoom(const Eigen::Vector2d& from,
                      const Eigen::Vector2d& to) const;

  // Neither on the road nor below the cables
  bool IsFree(const Eigen::Vector2d& place, double radius,
              const WorldFiller& filler) const;
  void AddFarms(WorldFiller* filler) const;
  void AddPowerLine(WorldFiller* filler) const;
  void AddBorders(const std::string& again, WorldFiller* filler) const;
  void AddStraw(const std::string& again, WorldFiller* filler) const;
  void AddTrees(const std::string& again, WorldFiller* filler) const;

  LandscapeSettings settings_;
  uint64_t seed_;
  Eigen::AlignedBox2d land_;  // all of the ground
  WorldNoise hills_, patches_;
  double hill_at_start_;
  RingRoad road_;
  std::vector<double> road_heights_;  // m, at each of its places
  Parcels parcels_;
  std::vector<Building> buildings_;
  std::vector<Site> sites_;
  std::vector<Eigen::Vector2d> masts_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_LANDSCAPE_HPP_
