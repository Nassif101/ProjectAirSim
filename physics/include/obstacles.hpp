// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_OBSTACLES_HPP_
#define PHYSICS_INCLUDE_OBSTACLES_HPP_

#include <Eigen/Geometry>
#include <array>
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
class ObstaclePiece {
 public:
  ObstaclePiece(int obstacle, bool is_ground, ConvexShape shape);
  // A triangle. A fine mesh has thousands of them around a vehicle, and few of
  // them matter. So this makes their shapes when somebody asks for them.
  ObstaclePiece(int obstacle, bool is_ground, int part,
                const std::array<Eigen::Vector3d, 3>& corners);

  const ConvexShape& GetShape() const;

  // Is it the same one, and at the same place?
  bool operator==(const ObstaclePiece& other) const;

  int obstacle;  // its number
  // So large that nobody gets in from the side, or made of heights. It lifts
  // whoever is inside.
  bool is_ground;
  int part = 0;             // which triangle of its mesh or its heights
  Eigen::AlignedBox3d box;  // around it

 private:
  bool is_triangle_ = false;
  std::array<Eigen::Vector3d, 3> corners_;  // if it is a triangle
  mutable ConvexShape shape_;  // has no points before somebody asks for it
};

// The surface of the ground: heights on a grid. The four corners of a cell make
// two triangles, which share the edge from the first corner to the last one.
struct HeightField {
  Eigen::Vector2d place = Eigen::Vector2d::Zero();  // m, of the first height
  Eigen::Vector2d step = Eigen::Vector2d::Ones();   // m, from one to the next
  int count_x = 0;
  int count_y = 0;
  // All with the first x, then all with the next one. Down is positive. Cells
  // next to one that is not a number are holes.
  std::vector<float> depths;
  // Which cells are holes too, in the same order. Can be left empty.
  std::vector<bool> holes;
};

// The surface of an obstacle straight below a place
struct Ground {
  double depth;            // how far below, in m
  Eigen::Vector3d normal;  // out of the obstacle
};

// An obstacle that goes its own way, and nothing can hold it up
struct MovingObstacle {
  // Where it is after a part of the step, from 0 to 1. The place at the end
  // cannot be turned by much, seen from the start.
  Eigen::Affine3d GetPlace(double part) const;

  int number = -1;
  std::string name;
  std::vector<ConvexShape> shapes;  // seen from its place
  double reach = 0.0;               // from there to its farthest point
  Eigen::Affine3d start = Eigen::Affine3d::Identity();  // of the step
  Eigen::Affine3d end = Eigen::Affine3d::Identity();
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

  // Adds a solid that is `size` times as large as a shape. Any number of
  // obstacles can share the shape. That is much faster than the way above.
  int Add(const std::string& name, std::shared_ptr<const ConvexShape> shape,
          double size, const Eigen::Affine3d& place);

  // Adds triangles that `Place` can put into the world several times. They have
  // three numbers of points each. Returns the number of the mesh or -1.
  int AddMesh(const std::vector<Eigen::Vector3d>& points,
              const std::vector<int>& triangles);

  // Puts a mesh into the world. Returns the number of the obstacle or -1.
  int Place(const std::string& name, int mesh, const Eigen::Affine3d& place);

  // Adds the surface of the ground. Returns its number or -1.
  int AddHeightField(const std::string& name, HeightField field);

  // Puts an obstacle somewhere else. It keeps its number. Returns false if it
  // cannot be there and leaves it where it is.
  bool Move(int obstacle, const Eigen::Affine3d& place);

  // Adds an obstacle that moves in every step. It is nowhere before SetMotion()
  // is called. Its shapes are seen from its place. Returns its number, which no
  // other obstacle has, or -1.
  int AddMoving(const std::string& name, std::vector<ConvexShape> shapes);

  // Where it is at the start and at the end of the next step
  bool SetMotion(int obstacle, const Eigen::Affine3d& start,
                 const Eigen::Affine3d& end);

  // Is it one of those that move?
  bool IsMoving(int obstacle) const;

  // Those that get into the region during the step
  std::vector<MovingObstacle> FindMoving(
      const Eigen::AlignedBox3d& region) const;

  // A mesh goes together with the last obstacle that is made of it
  void Remove(int obstacle);
  void Clear();
  bool IsEmpty() const;

  std::string GetName(int obstacle) const;

  // How much of the light of a laser scanner an obstacle gives back, from 0 to
  // 1. It is 0.5 if nobody says it. With 0, sensors do not see the obstacle at
  // all. That is for those that something else shows them. Returns false if
  // that makes no sense.
  bool SetReflectivity(int obstacle, float reflectivity);
  static constexpr float kUsualReflectivity = 0.5f;

  // What sensors have to know about an obstacle that does not move
  struct View {
    int number;
    std::string name;
    float reflectivity;
    // It is made of one of these. Shapes and meshes are seen from its place.
    std::shared_ptr<const ConvexShape> shape;
    std::shared_ptr<const HeightField> field;
    int mesh;
    double size;  // it is that many times as large as its shape
    Eigen::Affine3d place;
    Eigen::AlignedBox3d box;
  };
  struct Changes {
    int version;
    std::vector<View> views;   // of those that are new or have changed
    std::vector<int> numbers;  // of all that there are
  };
  // What has changed after this version
  Changes GetChanges(int version) const;

  // The points of a mesh, and three numbers of points for each triangle.
  // Returns false if there is no such mesh.
  bool GetMesh(int mesh, std::vector<Eigen::Vector3d>* points,
               std::vector<int>* triangles) const;

  // Is a different one after every change
  int GetVersion() const { return version_; }

  // Everything that reaches into the region, always in the same order. It does
  // not matter for that when they were added. Of huge obstacles only the part
  // around the region.
  std::vector<ObstaclePiece> Find(const Eigen::AlignedBox3d& region) const;

  // Looks straight down from a place. Returns false if there is nothing. Does
  // not see an obstacle in which the place is.
  bool FindGround(const Eigen::Vector3d& place, Ground* ground) const;

 private:
  struct Mesh {
    std::vector<Eigen::Vector3d> points;
    std::vector<int> triangles;
    Eigen::AlignedBox3d box;  // around it
    BoxTree tree;             // of the triangles
    int users = 0;            // obstacles that are made of it
  };

  struct Obstacle {
    std::string name;
    Eigen::AlignedBox3d box;  // around it
    std::shared_ptr<const ConvexShape> shape;  // seen from its place
    double size = 1.0;  // it is that many times as large as its shape
    int mesh = -1;
    std::shared_ptr<const HeightField> field;  // if it has heights
    Eigen::Affine3d place = Eigen::Affine3d::Identity();
    bool is_ground = false;
    float reflectivity = kUsualReflectivity;
    int version = 0;  // of its last change
  };

  bool SetPlace(const Eigen::Affine3d& place, Obstacle* obstacle) const;

  int Insert(const Obstacle& obstacle);

  bool IsBefore(int a, int b) const;

  // The numbers of all whose boxes reach into the region
  std::vector<int> FindNumbers(const Eigen::AlignedBox3d& region) const;

  // Those that are larger than `huge` get cut to the part around the region
  std::vector<ObstaclePiece> FindPieces(const Eigen::AlignedBox3d& region,
                                        double huge) const;

  void FindTriangles(int number, const Obstacle& obstacle,
                     const Eigen::AlignedBox3d& region, double huge,
                     std::vector<ObstaclePiece>* found) const;

  void FindTrianglesOfField(int number, const Obstacle& obstacle,
                            const Eigen::AlignedBox3d& region, double huge,
                            std::vector<ObstaclePiece>* found) const;

  mutable std::mutex mutex_;  // for everything below
  std::map<int, Obstacle> obstacles_;
  std::map<int, Mesh> meshes_;
  std::map<int, MovingObstacle> moving_;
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
