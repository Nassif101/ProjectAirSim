// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_OBSTACLES_HPP_
#define PHYSICS_INCLUDE_OBSTACLES_HPP_

#include <Eigen/Geometry>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include "box_tree.hpp"
#include "convex_shape.hpp"

namespace microsoft {
namespace projectairsim {

// A part of an obstacle that has no dents
struct ObstaclePiece {
  int obstacle;  // its number
  int part;      // which triangle of its mesh, 0 if it has none
  ConvexShape shape;
  // So large that nobody gets in from the side. It lifts whoever is inside.
  bool is_ground;
};

// Everything in the world that vehicles can hit. The program that shows the
// world tells what there is. It may do so from another thread at any time.
class Obstacles {
 public:
  // Adds the solid around some points, made thicker by a radius. The place can
  // turn and shift it, but not stretch it. Returns its number, or -1 if that
  // makes no sense.
  int Add(const std::string& name, const std::vector<Eigen::Vector3d>& points,
          double radius = 0.0,
          const Eigen::Affine3d& place = Eigen::Affine3d::Identity());

  // Adds triangles that `Place` can put into the world several times. They have
  // three numbers of points each. Returns the number of the mesh or -1.
  int AddMesh(const std::vector<Eigen::Vector3d>& points,
              const std::vector<int>& triangles);

  // Puts a mesh into the world. Returns the number of the obstacle or -1.
  int Place(const std::string& name, int mesh, const Eigen::Affine3d& place);

  // Puts an obstacle somewhere else. It keeps its number. Returns false if it
  // cannot be there and leaves it where it is.
  bool Move(int obstacle, const Eigen::Affine3d& place);

  // A mesh goes together with the last obstacle that is made of it
  void Remove(int obstacle);
  void Clear();

  std::string GetName(int obstacle) const;

  // Is a different one after every change
  int GetVersion() const { return version_; }

  // Everything that reaches into the region, always in the same order. It does
  // not matter for that when they were added. Of huge obstacles only the part
  // around the region.
  std::vector<ObstaclePiece> Find(const Eigen::AlignedBox3d& region) const;

 private:
  struct Mesh {
    std::vector<Eigen::Vector3d> points;
    std::vector<int> triangles;
    Eigen::AlignedBox3d box;  // around it
    BoxTree tree;             // of the triangles
  };

  struct Obstacle {
    std::string name;
    Eigen::AlignedBox3d box;  // around it
    ConvexShape shape;        // if it has no mesh, seen from its place
    int mesh = -1;
    Eigen::Affine3d place = Eigen::Affine3d::Identity();
  };

  bool SetPlace(const Eigen::Affine3d& place, Obstacle* obstacle) const;

  int Insert(const Obstacle& obstacle);

  bool IsBefore(int a, int b) const;

  // The numbers of all whose boxes reach into the region
  std::vector<int> FindNumbers(const Eigen::AlignedBox3d& region) const;

  void FindTriangles(int number, const Obstacle& obstacle,
                     const Eigen::AlignedBox3d& region,
                     std::vector<ObstaclePiece>* found) const;

  mutable std::mutex mutex_;  // for everything below
  std::map<int, Obstacle> obstacles_;
  std::map<int, std::shared_ptr<const Mesh>> meshes_;
  int next_number_ = 0;
  std::atomic<int> version_{0};

  // Takes long to make, so this waits until many are new or have moved
  mutable BoxTree tree_;
  mutable std::vector<int> tree_numbers_;  // which obstacles were put into it
  mutable std::set<int> outside_;          // that are new or have moved since
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_OBSTACLES_HPP_
