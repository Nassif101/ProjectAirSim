// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_WORLD_GENERATED_WORLD_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_WORLD_GENERATED_WORLD_HPP_

#include <Eigen/Geometry>
#include <cstdint>
#include <string>
#include <vector>

#include "json.hpp"

namespace microsoft {
namespace projectairsim {

// The parts of a world that the simulator has made itself, see
// world_generator.hpp. All places are in m to the north, to the east and down
// from the origin of the scene, and those of a model from the place of the
// thing that it belongs to.

// Triangles that have the same material
struct WorldMesh {
  std::string material;  // its name, the program that shows it has the picture
  std::vector<Eigen::Vector3f> points;
  std::vector<Eigen::Vector3f> normals;  // of each point
  // Where each point is on the picture, in m to the right and up. For materials
  // with holes, like leaves, the picture goes from 0 to 1.
  std::vector<Eigen::Vector2f> picture_places;
  // Three points each. (b - a) x (c - a) shows to the outside.
  std::vector<int> triangles;
};

// What stops a vehicle: the hull of some points, made thicker by a radius
struct WorldSolid {
  std::vector<Eigen::Vector3d> points;
  double radius = 0.0;
};

// A part of a model that turns while the model moves, like a leg or a rotor
struct WorldPart {
  int parent = -1;  // the part that it hangs on, which comes before it, or -1
  std::vector<WorldMesh> look;  // where it is as long as nothing has turned
  Eigen::Vector3d pivot = Eigen::Vector3d::Zero();  // turns around this place
  Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();  // clockwise along this
  double turns_per_m = 0.0;                         // that the model has gone
  double turns_per_s = 0.0;
  double start = 0.0;  // turns, at the beginning
  // rad. A part with angles does not go around. It is once per turn at each of
  // them, one after the other in equal times, and moves smoothly in between.
  std::vector<double> angles;
};

struct WorldModel {
  std::string name;
  // How it looks. The first one has the most details, the others are for things
  // that are farther away.
  std::vector<std::vector<WorldMesh>> looks;
  std::vector<WorldSolid> solids;
  std::vector<WorldPart> parts;
};

// How far each part of a model has turned and moved after a way in m and a time
// in s, for points from the origin of the model
std::vector<Eigen::Isometry3d> GetPartPlaces(const WorldModel& model,
                                             double way, double time);

// Something that stays where it is
struct WorldThing {
  std::string name;  // no other thing has it
  int model = 0;     // the number of its model
  Eigen::Vector3d place = Eigen::Vector3d::Zero();
  Eigen::Quaterniond turn = Eigen::Quaterniond::Identity();
  double size = 1.0;  // compared with the model
};

// Something that moves on its own path, again and again
struct WorldMover {
  std::string name;
  int model = 0;
  // Where it is at which time, in s. The last place is the first one again.
  std::vector<double> times;
  std::vector<Eigen::Vector3d> places;
  std::vector<double> headings;  // rad, clockwise from north, without jumps
  // rad, to its right side and backwards. Empty if it always stays upright.
  std::vector<double> rolls, pitches;
  double radius = 0.0;           // m, nothing of it is farther from its middle
  double half_width = 0.0;       // m, less than that if it is long
};

// Heights on a square grid. Physics and pictures cut each cell into the same
// two triangles, along the edge from its south-west to its north-east corner.
struct WorldGround {
  Eigen::Vector2d place = Eigen::Vector2d::Zero();  // of the first height
  double step = 1.0;                                // m, from one to the next
  int count = 0;                                    // in each direction
  // How deep, all from west to east, then the next ones to the north
  std::vector<float> depths;
  std::vector<std::string> materials;
  // How much of each material there is, in the same order. For each height all
  // materials together are 255.
  std::vector<uint8_t> shares;

  double GetDepth(double north, double east) const;
};

struct WorldLamp {
  Eigen::Vector3d place = Eigen::Vector3d::Zero();
  Eigen::Vector3f color = Eigen::Vector3f::Ones();
  float lumens = 1000.0f;
  float reach = 10.0f;  // m, it lights nothing beyond that
  // deg, of the cone below it that gets its light. A flat lamp has 180, others
  // have a reflector.
  float angle = 180.0f;

  // Its light in a direction, in cd. `down` is 1 straight down and 0 to the
  // sides.
  float GetLight(float down) const;
};

// How hard it is to fly there, for the drone of the scene. The first two are
// used in papers about avoiding obstacles, see https://arxiv.org/abs/2301.07430
struct WorldMeasures {
  double drone_size = 0.0;  // m, seen from above
  // m, how far it gets on average if it flies straight on from anywhere
  double free_distance = 0.0;
  // m, the narrowest gap on the way to the goal that is the widest
  double narrowest_gap = 0.0;
  double route_length = 0.0;  // m
};

struct GeneratedWorld {
  std::string type;
  uint64_t seed = 0;
  nlohmann::json settings;  // all that were used, also those nobody gave
  // What is not as the settings say, for example because there is no room for
  // so many buildings. One sentence each.
  std::vector<std::string> remarks;

  std::vector<WorldModel> models;
  std::vector<WorldThing> things;
  std::vector<WorldMover> movers;
  std::vector<WorldLamp> lamps;
  WorldGround ground;
  bool is_indoors = false;  // no light of the sky gets there

  Eigen::AlignedBox3d area;  // to fly in
  Eigen::Vector3d start = Eigen::Vector3d::Zero();
  Eigen::Vector3d goal = Eigen::Vector3d::Zero();
  std::vector<Eigen::Vector3d> route;  // a free way from the start to the goal
  WorldMeasures measures;

  // How deep somebody stands there: on the ground, and indoors on the floor,
  // which is a bit higher than the ground outside
  double GetFloor(double north, double east) const;

  // The name of a thing that somebody of this width would touch there, or "" if
  // there is none. It knows only what stays where it is.
  std::string FindThingAt(const Eigen::Vector3d& place, double width) const;

  // What clients get to know about it
  nlohmann::json Describe() const;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_WORLD_GENERATED_WORLD_HPP_
