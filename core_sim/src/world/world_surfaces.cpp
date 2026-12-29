// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/world/world_surfaces.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "core_sim/rays/height_grid.hpp"
#include "core_sim/rays/ray_tree.hpp"
#include "core_sim/rays/triangle_tree.hpp"
#include "for_all.hpp"
#include "leaf_pictures.hpp"
#include "world_materials.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Affine3d;
using Eigen::AlignedBox3d;
using Eigen::AlignedBox3f;
using Eigen::Vector2f;
using Eigen::Vector3d;
using Eigen::Vector3f;

// Boxes are larger than what is in them, so that nothing gets lost because of
// rounding errors
constexpr double kMargin = 0.002;  // m

struct Triangle {
  Vector3f a, ab, ac;
  float reflectivity;
  int leaf;  // its number, or -1 if it is not a picture with holes
};

// Where the corners of a triangle are on its picture
struct Leaf {
  const uint64_t* picture;
  Vector2f a, ab, ac;
};

// What rays get to in one look of a model or of one of its parts
class Surface {
 public:
  explicit Surface(const std::vector<WorldMesh>& look) {
    std::vector<Triangle> triangles;
    for (const WorldMesh& mesh : look) {
      if (mesh.material == "glass") continue;
      const float reflectivity = GetMaterial(mesh.material).infrared;
      const uint64_t* picture = GetLeafPicture(mesh.material);
      for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
        const int* corners = &mesh.triangles[i];
        const Vector3f a = mesh.points[corners[0]];
        triangles.push_back({a, mesh.points[corners[1]] - a,
                             mesh.points[corners[2]] - a, reflectivity, -1});
        if (picture == nullptr) continue;
        triangles.back().leaf = static_cast<int>(leaves_.size());
        const Vector2f start = mesh.picture_places[corners[0]];
        leaves_.push_back({picture, start,
                           mesh.picture_places[corners[1]] - start,
                           mesh.picture_places[corners[2]] - start});
      }
    }
    tree_ = TriangleTree<Triangle>(triangles);
  }

  // Returns nullptr if there is nothing within `distance`, which gets smaller
  // otherwise
  const Triangle* Find(const Vector3f& from, const Vector3f& direction,
                       float* distance) const {
    const int found = tree_.Find(
        from, direction, distance,
        [this](const Triangle& triangle, const TrianglePlace& place) {
          if (triangle.leaf < 0) return place.is_front;
          const Leaf& leaf = leaves_[triangle.leaf];
          return IsCovered(leaf.picture,
                           leaf.a + place.u * leaf.ab + place.v * leaf.ac);
        });
    return found < 0 ? nullptr : &tree_.GetTriangles()[found];
  }

  AlignedBox3f GetBox() const {
    AlignedBox3f box;
    for (const Triangle& triangle : tree_.GetTriangles()) {
      box.extend(triangle.a).extend(triangle.a + triangle.ab);
      box.extend(triangle.a + triangle.ac);
    }
    return box;
  }

 private:
  TriangleTree<Triangle> tree_;
  std::vector<Leaf> leaves_;
};

// The smallest box around another one that has been moved
AlignedBox3f GetBox(const Affine3d& place, const AlignedBox3f& box) {
  AlignedBox3f moved;
  if (box.isEmpty()) return moved;
  for (int i = 0; i < 8; ++i) {
    const Vector3f corner =
        box.corner(static_cast<AlignedBox3f::CornerType>(i));
    moved.extend((place * corner.cast<double>()).cast<float>());
  }
  const Vector3f margin = Vector3f::Constant(static_cast<float>(kMargin));
  return {moved.min() - margin, moved.max() + margin};
}

}  // namespace

class WorldSurfaces::Impl {
 public:
  Impl(std::shared_ptr<const GeneratedWorld> world, GetMoverStep get_mover_step,
       VisibleThings* things)
      : world_(std::move(world)), get_mover_step_(std::move(get_mover_step)) {
    AddGround(things);
    AddModels();
    AddThings(things);
    AddMovers(things);
  }

  void Prepare(const AlignedBox3d& region) {
    const AlignedBox3f part(region.min().cast<float>(),
                            region.max().cast<float>());
    close_movers_.clear();
    std::vector<AlignedBox3f> boxes;
    for (Mover& mover : movers_) {
      mover.step = get_mover_step_(static_cast<int>(&mover - &movers_[0]));
      AlignedBox3f box(mover.step.place.start.cast<float>());
      box.extend(mover.step.place.end.cast<float>());
      box.min().array() -= mover.radius;
      box.max().array() += mover.radius;
      if (mover.radius <= 0.0f || !box.intersects(part)) continue;
      close_movers_.push_back(&mover);
      boxes.push_back(box);
    }
    std::vector<int> order;
    mover_tree_ = RayTree(boxes, &order);
    const auto unsorted = close_movers_;
    for (size_t i = 0; i < order.size(); ++i)
      close_movers_[i] = unsorted[order[i]];
  }

  void Find(const Ray& ray, const HiddenThings& hidden, RayHit* hit) const {
    if (!hidden.Has(ground_)) FindGround(ray, hit);
    FindThings(ray, hidden, hit);
    if (!close_movers_.empty()) FindMovers(ray, hidden, hit);
  }

 private:
  struct Part {
    Surface surface;
    Vector3d pivot;
    float radius;  // m, nothing of it is farther from the pivot
  };

  struct Model {
    Surface surface;
    std::vector<Part> parts;
  };

  struct Thing {
    int number;
    const Model* model;
    Eigen::Matrix3d turn_back;  // from the scene to the model, and its size
    Vector3d place;
  };

  struct Mover {
    int number;
    int model;
    // m, neither it nor its parts are ever farther from its place. 0 if there
    // is nothing to be seen.
    float radius;
    MoverStep step;
  };

  void AddGround(VisibleThings* things) {
    const WorldGround& ground = world_->ground;
    if (ground.depths.empty()) return;
    ground_ = things->Add("Ground");
    heights_ = HeightGrid(ground.place, Eigen::Vector2d::Constant(ground.step),
                          ground.count, ground.count,
                          HeightGrid::Depths(world_, &ground.depths));
    lowest_ = *std::max_element(ground.depths.begin(), ground.depths.end());
    std::vector<float> reflectivities;
    for (const std::string& material : ground.materials)
      reflectivities.push_back(GetMaterial(material).infrared);
    const size_t count = reflectivities.size();
    for (size_t i = 0; i < ground.depths.size(); ++i) {
      float reflectivity = 0.0f;
      for (size_t k = 0; k < count; ++k)
        reflectivity +=
            reflectivities[k] * ground.shares[i * count + k] / 255.0f;
      ground_reflectivities_.push_back(reflectivity);
    }
    plain_reflectivity_ = reflectivities[0];
  }

  void AddModels() {
    models_.resize(world_->models.size());
    ForAll(static_cast<int>(models_.size()), [this](int i) {
      const WorldModel& model = world_->models[i];
      if (model.looks.empty()) return;
      auto made = std::make_unique<Model>(Model{Surface(model.looks[0]), {}});
      for (const WorldPart& part : model.parts) {
        Surface surface(part.look);
        float radius = 0.0f;
        for (const WorldMesh& mesh : part.look) {
          for (const Vector3f& point : mesh.points)
            radius =
                std::max(radius, (point - part.pivot.cast<float>()).norm());
        }
        made->parts.push_back({std::move(surface), part.pivot, radius});
      }
      models_[i] = std::move(made);
    });
  }

  void AddThings(VisibleThings* things) {
    std::vector<AlignedBox3f> model_boxes;
    for (const auto& model : models_) {
      model_boxes.push_back(model == nullptr ? AlignedBox3f()
                                             : model->surface.GetBox());
    }
    std::vector<AlignedBox3f> boxes;
    std::vector<Thing> unsorted;
    for (const WorldThing& thing : world_->things) {
      const int number = things->Add(thing.name);
      if (model_boxes[thing.model].isEmpty()) continue;
      const Eigen::Matrix3d turn = thing.turn.normalized().toRotationMatrix();
      unsorted.push_back({number, models_[thing.model].get(),
                          turn.transpose() / thing.size, thing.place});
      const Affine3d place =
          Eigen::Translation3d(thing.place) * Affine3d(turn * thing.size);
      boxes.push_back(GetBox(place, model_boxes[thing.model]));
    }
    std::vector<int> order;
    thing_tree_ = RayTree(boxes, &order);
    for (int i : order) things_.push_back(unsorted[i]);
  }

  void AddMovers(VisibleThings* things) {
    for (const WorldMover& mover : world_->movers) {
      movers_.push_back({things->Add(mover.name), mover.model, 0.0f, {}});
      if (models_[mover.model] == nullptr) continue;
      const Model& model = *models_[mover.model];
      AlignedBox3f box = model.surface.GetBox();
      // A part that hangs on another one moves its pivot around that of the
      // other one, and so on
      const auto& parts = world_->models[mover.model].parts;
      for (size_t i = 0; i < parts.size(); ++i) {
        float reach = model.parts[i].radius;
        int number = static_cast<int>(i);
        for (; parts[number].parent >= 0; number = parts[number].parent) {
          reach += static_cast<float>(
              (parts[number].pivot - parts[parts[number].parent].pivot).norm());
        }
        const Vector3f middle = parts[number].pivot.cast<float>();
        box.extend(middle + Vector3f::Constant(reach));
        box.extend(middle - Vector3f::Constant(reach));
      }
      if (box.isEmpty()) continue;
      movers_.back().radius =
          box.min().cwiseAbs().cwiseMax(box.max().cwiseAbs()).norm();
    }
  }

  void FindGround(const Ray& ray, RayHit* hit) const {
    if (ground_ < 0) return;
    if (heights_.Find(ray.from, ray.direction, &hit->distance, &hit->normal)) {
      hit->thing = ground_;
      hit->reflectivity =
          GetGroundReflectivity(ray.from + hit->distance * ray.direction);
      hit->movement.setZero();
      hit->is_leaf = false;
    }
    // The ground is nowhere below the plain. Where it is as low, both are at
    // the same place, and rounding errors must not decide what is seen.
    constexpr double kSame = 1e-3;  // m
    if (ray.direction.z() <= 0.0 || ray.from.z() > lowest_) return;
    const double distance = (lowest_ - ray.from.z()) / ray.direction.z();
    if (distance < hit->distance - (hit->thing == ground_ ? kSame : 0.0))
      *hit = {distance, -Vector3f::UnitZ(), ground_, plain_reflectivity_};
  }

  float GetGroundReflectivity(const Vector3d& place) const {
    const WorldGround& ground = world_->ground;
    const Eigen::Vector2d cells =
        (place.head<2>() - ground.place) / ground.step;
    const auto get_first = [&](double cell) {
      return std::min(std::max(static_cast<int>(cell), 0), ground.count - 2);
    };
    const int north = get_first(cells.x()), east = get_first(cells.y());
    const float to_north = static_cast<float>(cells.x() - north);
    const float to_east = static_cast<float>(cells.y() - east);
    const float* south_west =
        &ground_reflectivities_[north * ground.count + east];
    const float* north_west = south_west + ground.count;
    return (1.0f - to_north) *
               ((1.0f - to_east) * south_west[0] + to_east * south_west[1]) +
           to_north *
               ((1.0f - to_east) * north_west[0] + to_east * north_west[1]);
  }

  void FindThings(const Ray& ray, const HiddenThings& hidden,
                  RayHit* hit) const {
    const Thing* found = nullptr;
    const Triangle* triangle = nullptr;
    float distance = static_cast<float>(hit->distance);
    thing_tree_.Follow(
        ray.from.cast<float>(), ray.direction.cast<float>(), distance,
        [&](int first, int end, float* farthest) {
          for (int i = first; i < end; ++i) {
            const Thing& thing = things_[i];
            if (hidden.Has(thing.number)) continue;
            const Triangle* closer = thing.model->surface.Find(
                (thing.turn_back * (ray.from - thing.place)).cast<float>(),
                (thing.turn_back * ray.direction).cast<float>(), farthest);
            if (closer == nullptr) continue;
            triangle = closer;
            found = &thing;
            distance = *farthest;
          }
        });
    if (found == nullptr) return;
    SetHit(ray, distance, found->number, *triangle,
           found->turn_back.transpose(), hit);
  }

  void FindMovers(const Ray& ray, const HiddenThings& hidden,
                  RayHit* hit) const {
    mover_tree_.Follow(ray.from.cast<float>(), ray.direction.cast<float>(),
                       static_cast<float>(hit->distance),
                       [&](int first, int end, float* farthest) {
                         for (int i = first; i < end; ++i) {
                           if (hidden.Has(close_movers_[i]->number)) continue;
                           FindMover(ray, *close_movers_[i], hit);
                           *farthest = std::min(
                               *farthest, static_cast<float>(hit->distance));
                         }
                       });
  }

  void FindMover(const Ray& ray, const Mover& mover, RayHit* hit) const {
    const MoverStep& step = mover.step;
    const double part = ray.still_to_come;
    const Eigen::Isometry3d place = step.place.Get(part);
    const Eigen::Matrix3d turn = place.linear();
    const Vector3d from = place.inverse() * ray.from;
    const Vector3d direction = turn.transpose() * ray.direction;

    float distance = static_cast<float>(hit->distance);
    const Model& model = *models_[mover.model];
    bool is_hit = false;
    if (const Triangle* found = model.surface.Find(
            from.cast<float>(), direction.cast<float>(), &distance)) {
      SetHit(ray, distance, mover.number, *found, turn, hit);
      is_hit = true;
    }
    std::vector<Eigen::Isometry3d> places;
    if (!model.parts.empty()) {
      places = GetPartPlaces(
          world_->models[mover.model],
          step.end_way + part * (step.start_way - step.end_way),
          step.end_time + part * (step.start_time - step.end_time));
    }
    for (size_t i = 0; i < model.parts.size(); ++i) {
      const Vector3d to_pivot = places[i] * model.parts[i].pivot - from;
      if (to_pivot.cross(direction).norm() > model.parts[i].radius) continue;
      const Eigen::Isometry3d back = places[i].inverse();
      if (const Triangle* found = model.parts[i].surface.Find(
              (back * from).cast<float>(),
              (back.linear() * direction).cast<float>(), &distance)) {
        SetHit(ray, distance, mover.number, *found, turn * places[i].linear(),
               hit);
        is_hit = true;
      }
    }
    // Its parts also turn or swing, but this leaves that out
    if (is_hit) {
      hit->movement = step.place.GetMovement(from + hit->distance * direction)
                          .cast<float>();
    }
  }

  static void SetHit(const Ray& ray, float distance, int thing,
                     const Triangle& triangle, const Eigen::Matrix3d& turn,
                     RayHit* hit) {
    const Vector3f normal =
        (turn * triangle.ab.cross(triangle.ac).cast<double>())
            .normalized()
            .cast<float>();
    const bool is_front = normal.dot(ray.direction.cast<float>()) <= 0.0f;
    *hit = {distance, is_front ? normal : -normal, thing,
            triangle.reflectivity};
    hit->is_leaf = triangle.leaf >= 0;
  }

  std::shared_ptr<const GeneratedWorld> world_;
  GetMoverStep get_mover_step_;

  int ground_ = -1;
  HeightGrid heights_;
  std::vector<float> ground_reflectivities_;  // for each height
  double lowest_ = 0.0;                       // m, where the plain is
  float plain_reflectivity_ = 0.0f;

  std::vector<std::unique_ptr<const Model>> models_;
  std::vector<Thing> things_;
  RayTree thing_tree_;

  std::vector<Mover> movers_;
  std::vector<const Mover*> close_movers_;  // those that rays could get to
  RayTree mover_tree_;
};

WorldSurfaces::WorldSurfaces(std::shared_ptr<const GeneratedWorld> world,
                             GetMoverStep get_mover_step, VisibleThings* things)
    : impl_(std::make_unique<Impl>(std::move(world), std::move(get_mover_step),
                                   things)) {}

WorldSurfaces::~WorldSurfaces() {}

void WorldSurfaces::Prepare(const AlignedBox3d& region) {
  impl_->Prepare(region);
}

void WorldSurfaces::Find(const Ray& ray, const HiddenThings& hidden,
                         RayHit* hit) const {
  impl_->Find(ray, hidden, hit);
}

}  // namespace projectairsim
}  // namespace microsoft
