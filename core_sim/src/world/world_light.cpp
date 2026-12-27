// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/world/world_light.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <string>
#include <thread>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox3f;
using Eigen::Vector3d;
using Eigen::Vector3f;
using Eigen::Vector4f;

constexpr int kRays = 192;  // from each point
constexpr int kFewestRays = 64;       // where there are very many points,
constexpr int kAllRays = 10'000'000;  // so that it does not take too long
constexpr int kBounces = 16;
constexpr float kFar = 1e4f;    // m
constexpr float kAway = 0.01f;  // m, from a surface to where its rays start
constexpr float kClose = 0.2f;  // m, points of a thing share a spot there

// Light gets through these, or through most of them
bool IsOpen(const std::string& material) {
  return material == "glass" || material == "leaves" || material == "needles";
}

// How much of the light a material throws back. These are the averages of the
// pictures that the Unity version has for them.
Vector3f GetReflectance(const std::string& material) {
  static const std::map<std::string, Vector3f> reflectances = {
      {"plaster", {0.70f, 0.67f, 0.62f}},
      {"ceiling", {0.75f, 0.75f, 0.71f}},
      {"tiles", {0.19f, 0.16f, 0.15f}},
      {"carpet", {0.04f, 0.03f, 0.02f}},
      {"wood_floor", {0.22f, 0.12f, 0.06f}},
      {"wood", {0.36f, 0.21f, 0.10f}},
      {"wood_dark", {0.11f, 0.03f, 0.02f}},
      {"wood_white", {0.71f, 0.71f, 0.67f}},
      {"brick", {0.14f, 0.09f, 0.07f}},
      {"plastic_black", {0.01f, 0.01f, 0.01f}},
      {"plastic_white", {0.69f, 0.69f, 0.69f}},
      {"cardboard", {0.39f, 0.21f, 0.09f}},
      {"paper", {0.79f, 0.77f, 0.69f}},
      {"concrete", {0.25f, 0.25f, 0.24f}},
      {"sheet_white", {0.61f, 0.61f, 0.58f}},
      {"sheet_gray", {0.21f, 0.23f, 0.26f}},
      {"plastic_blue", {0.01f, 0.05f, 0.26f}},
      {"wrap", {0.52f, 0.60f, 0.66f}},
      {"paint_blue", {0.01f, 0.04f, 0.20f}},
      {"paint_orange", {0.69f, 0.11f, 0.01f}},
      {"paint_yellow", {0.83f, 0.45f, 0.01f}},
      {"paint_gray", {0.26f, 0.29f, 0.32f}}};
  const auto found = reflectances.find(material);
  return found != reflectances.end() ? found->second
                                     : Vector3f::Constant(0.25f).eval();
}

struct Triangle {
  Vector3f a, ab, ac, normal;
  int points[3];
  int material;
};

// Boxes in boxes that say quickly which triangles a ray can hit
class TriangleTree {
 public:
  explicit TriangleTree(std::vector<Triangle> triangles)
      : triangles_(std::move(triangles)) {
    if (!triangles_.empty()) Build(0, static_cast<int>(triangles_.size()));
  }

  const std::vector<Triangle>& GetTriangles() const { return triangles_; }

  // The first triangle that a ray gets to, or -1 if there is none within a
  // distance
  int Find(const Vector3f& from, const Vector3f& direction,
           float farthest) const {
    if (nodes_.empty()) return -1;
    const Vector4f start(from.x(), from.y(), from.z(), 0.0f);
    Vector4f inverse = Invert(direction, farthest);

    struct {
      int node;
      float entry;
    } waiting[64];
    int found = -1, count = 0, number = 0;
    if (GetEntry(nodes_[0], start, inverse) > farthest) return -1;
    while (true) {
      const Node& node = nodes_[number];
      if (node.count == 0) {
        // The closer one is looked at first
        const int left = number + 1, right = node.first;
        const float to_left = GetEntry(nodes_[left], start, inverse);
        const float to_right = GetEntry(nodes_[right], start, inverse);
        const bool is_left_first = to_left <= to_right;
        const float later = is_left_first ? to_right : to_left;
        if (later <= farthest)
          waiting[count++] = {is_left_first ? right : left, later};
        if (std::min(to_left, to_right) <= farthest) {
          number = is_left_first ? left : right;
          continue;
        }
      } else {
        for (int i = node.first; i < node.first + node.count; ++i)
          if (GetsTo(triangles_[i], from, direction, &farthest)) found = i;
        inverse[3] = farthest;
      }
      do {
        if (count == 0) return found;
        --count;
      } while (waiting[count].entry > farthest);
      number = waiting[count].node;
    }
  }

  // How many more surfaces a ray leaves than it enters. That is more than 0 if
  // it starts inside of something closed.
  int CountWaysOut(const Vector3f& from, const Vector3f& direction) const {
    if (nodes_.empty()) return 0;
    const Vector4f start(from.x(), from.y(), from.z(), 0.0f);
    const Vector4f inverse = Invert(direction, kFar);
    int waiting[64], count = 0, ways_out = 0;
    waiting[count++] = 0;
    while (count > 0) {
      const int number = waiting[--count];
      const Node& node = nodes_[number];
      if (std::isinf(GetEntry(node, start, inverse))) continue;
      if (node.count == 0) {
        waiting[count++] = number + 1;
        waiting[count++] = node.first;
        continue;
      }
      for (int i = node.first; i < node.first + node.count; ++i) {
        float farthest = kFar;
        if (GetsTo(triangles_[i], from, direction, &farthest))
          ways_out += direction.dot(triangles_[i].normal) > 0.0f ? 1 : -1;
      }
    }
    return ways_out;
  }

 private:
  struct Node {
    // The corners of its box. The fourth numbers are 0 and 1, so that a ray
    // starts at 0 and ends at its farthest distance.
    Vector4f low, high;
    int first;  // of its triangles, or its second part if it has none itself
    int count;
  };

  static Vector4f Invert(const Vector3f& direction, float farthest) {
    Vector4f inverse;
    for (int i = 0; i < 3; ++i) {
      const bool is_along = std::abs(direction[i]) < 1e-12f;
      inverse[i] = is_along ? 1e12f : 1.0f / direction[i];
    }
    inverse[3] = farthest;
    return inverse;
  }

  static Vector3f GetMiddle(const Triangle& t) {
    return t.a + (t.ab + t.ac) / 3.0f;
  }

  static float GetSurface(const AlignedBox3f& box) {
    if (box.isEmpty()) return 0.0f;
    const Vector3f size = box.sizes();
    return size.x() * size.y() + size.y() * size.z() + size.z() * size.x();
  }

  int Build(int begin, int end) {
    AlignedBox3f box, middles;
    for (int i = begin; i < end; ++i) {
      Extend(triangles_[i], &box);
      middles.extend(GetMiddle(triangles_[i]));
    }
    const int number = static_cast<int>(nodes_.size());
    nodes_.emplace_back();
    nodes_[number].low << box.min(), 0.0f;
    nodes_[number].high << box.max(), 1.0f;
    nodes_[number].first = begin;
    nodes_[number].count = end - begin;
    constexpr int kFew = 3;
    if (end - begin <= kFew) return number;

    const int middle = Divide(begin, end, middles);
    Build(begin, middle);
    const int second = Build(middle, end);
    nodes_[number].first = second;
    nodes_[number].count = 0;
    return number;
  }

  static void Extend(const Triangle& t, AlignedBox3f* box) {
    box->extend(t.a).extend(t.a + t.ab).extend(t.a + t.ac);
  }

  // Sorts some triangles into two groups with boxes as small as possible, and
  // returns where the second one begins
  int Divide(int begin, int end, const AlignedBox3f& middles) {
    constexpr int kParts = 12;
    int axis;
    const float length = middles.sizes().maxCoeff(&axis);
    if (length <= 0.0f) return (begin + end) / 2;
    const auto get_part = [&](const Triangle& t) {
      const float along = (GetMiddle(t)[axis] - middles.min()[axis]) / length;
      return std::clamp(static_cast<int>(along * kParts), 0, kParts - 1);
    };
    AlignedBox3f boxes[kParts];
    int counts[kParts] = {};
    for (int i = begin; i < end; ++i) {
      const int part = get_part(triangles_[i]);
      Extend(triangles_[i], &boxes[part]);
      ++counts[part];
    }
    // How long a ray looks at the parts from this one on
    float after[kParts + 1] = {};
    AlignedBox3f box;
    int count = 0;
    for (int part = kParts - 1; part > 0; --part) {
      box.extend(boxes[part]);
      count += counts[part];
      after[part] = GetSurface(box) * count;
    }
    box.setEmpty();
    count = 0;
    int best = 1;
    float least = std::numeric_limits<float>::infinity();
    for (int part = 1; part < kParts; ++part) {
      box.extend(boxes[part - 1]);
      count += counts[part - 1];
      const float effort = GetSurface(box) * count + after[part];
      if (effort < least && count > 0 && count < end - begin) {
        least = effort;
        best = part;
      }
    }
    const auto middle = std::partition(
        triangles_.begin() + begin, triangles_.begin() + end,
        [&](const Triangle& triangle) { return get_part(triangle) < best; });
    return static_cast<int>(middle - triangles_.begin());
  }

  // How far a ray gets until it is in a box
  static float GetEntry(const Node& node, const Vector4f& from,
                        const Vector4f& inverse) {
    const Vector4f a = (node.low - from).cwiseProduct(inverse);
    const Vector4f b = (node.high - from).cwiseProduct(inverse);
    const float entry = a.cwiseMin(b).maxCoeff();
    return entry <= a.cwiseMax(b).minCoeff()
               ? entry
               : std::numeric_limits<float>::infinity();
  }

  static bool GetsTo(const Triangle& t, const Vector3f& from,
                     const Vector3f& direction, float* distance) {
    const Vector3f p = direction.cross(t.ac);
    const float size = t.ab.dot(p);
    if (std::abs(size) < 1e-12f) return false;
    const float part = 1.0f / size;
    const Vector3f way = from - t.a;
    const float u = way.dot(p) * part;
    if (u < 0.0f || u > 1.0f) return false;
    const Vector3f q = way.cross(t.ab);
    const float v = direction.dot(q) * part;
    if (v < 0.0f || u + v > 1.0f) return false;
    const float found = t.ac.dot(q) * part;
    if (found <= 0.0f || found >= *distance) return false;
    *distance = found;
    return true;
  }

  std::vector<Triangle> triangles_;
  std::vector<Node> nodes_;
};

// Does something for all numbers below `count`, on all cores
void ForAll(int count, const std::function<void(int)>& action) {
  const int parts =
      std::min<int>(std::max(1u, std::thread::hardware_concurrency()), 16);
  std::vector<std::thread> threads;
  for (int part = 0; part < parts; ++part) {
    threads.emplace_back([=, &action]() {
      for (int i = part; i < count; i += parts) action(i);
    });
  }
  for (auto& thread : threads) thread.join();
}

// Numbers from 0 to 1 that are spread evenly
float GetSpread(uint32_t i) {
  i = (i << 16) | (i >> 16);
  i = ((i & 0x55555555u) << 1) | ((i & 0xAAAAAAAAu) >> 1);
  i = ((i & 0x33333333u) << 2) | ((i & 0xCCCCCCCCu) >> 2);
  i = ((i & 0x0F0F0F0Fu) << 4) | ((i & 0xF0F0F0F0u) >> 4);
  i = ((i & 0x00FF00FFu) << 8) | ((i & 0xFF00FF00u) >> 8);
  return static_cast<float>(i) * 2.3283064e-10f;
}

// Directions around the z axis. More of them go where light has more effect on
// a surface. All points use the same ones, so that they do not differ by
// chance.
std::vector<Vector3f> GetDirections(int count) {
  std::vector<Vector3f> directions;
  for (int i = 0; i < count; ++i) {
    const float part = (i + 0.5f) / count, radius = std::sqrt(part);
    const float angle = static_cast<float>(2.0 * M_PI) * GetSpread(i);
    directions.emplace_back(radius * std::cos(angle), radius * std::sin(angle),
                            std::sqrt(1.0f - part));
  }
  return directions;
}

}  // namespace

class WorldLight::Impl {
 public:
  explicit Impl(const GeneratedWorld& world)
      : models_(world.models), things_(world.things) {
    AddPoints();
    FindSurroundings();
    AddLamps(world.lamps);
    for (int bounce = 0; bounce < kBounces; ++bounce) {
      UpdateThrownBack();
      ForAll(static_cast<int>(spots_.size()), [this](int i) {
        if (spots_[i].is_free) spots_[i].light = Collect(i);
      });
    }
    UpdateThrownBack();
    FindBrightness();
    FillHidden();
    seen_ = {};
  }

  std::vector<Vector3f> GetLight(int thing, int look) const {
    const int begin = first_points_[thing], end = first_points_[thing + 1];
    std::vector<Vector3f> light;
    if (look == 0) {
      for (int i = begin; i < end; ++i) light.push_back(points_[i].light);
      return light;
    }
    // The others have fewer points. Each gets the light of the first look where
    // that is the closest and faces about the same way.
    const Eigen::Matrix3f turn = GetTurn(things_[thing]);
    AlignedBox3f box;
    for (int i = begin; i < end; ++i) box.extend(points_[i].place);
    const float size = box.sizes().squaredNorm();
    for (const WorldMesh& mesh : models_[things_[thing].model].looks[look]) {
      for (size_t k = 0; k < mesh.points.size(); ++k) {
        const Vector3f place = GetPlace(things_[thing], mesh.points[k]);
        const Vector3f normal = turn * mesh.normals[k];
        const auto get_difference = [&](const Point& point) {
          return (point.place - place).squaredNorm() +
                 size * (1.0f - point.normal.dot(normal));
        };
        const auto closest =
            std::min_element(points_.begin() + begin, points_.begin() + end,
                             [&](const Point& a, const Point& b) {
                               return get_difference(a) < get_difference(b);
                             });
        light.push_back(closest->light);
      }
    }
    return light;
  }

  LightFromAround GetLightAt(const Vector3d& place) const {
    LightFromAround light = LightFromAround::Zero();
    for (int i = 0; i < kRays; ++i) {
      const float z = 1.0f - (2.0f * i + 1.0f) / kRays;
      const float angle = static_cast<float>(2.0 * M_PI) * GetSpread(i);
      const float radius = std::sqrt(1.0f - z * z);
      const Vector3f direction(radius * std::cos(angle),
                               radius * std::sin(angle), z);
      const int found = tree_->Find(place.cast<float>(), direction, kFar);
      if (found < 0) continue;
      const Vector3f& arrives = thrown_back_[found];
      light.col(0) += arrives;
      light.rightCols<3>() += 2.0f * arrives * direction.transpose();
    }
    return light / static_cast<float>(kRays);
  }

  float GetBrightness() const { return brightness_; }

 private:
  // One of a mesh
  struct Point {
    Vector3f place, normal;
    Vector3f inwards = Vector3f::Zero();  // to the middle of its surface
    Vector3f light = Vector3f::Zero();
    int spot = 0;
  };

  // Points of a thing that are close together and face the same way get the
  // same light. A shelf full of books has thousands of points.
  struct Spot {
    std::vector<int> points;
    Vector3f from, normal;  // where its rays start
    Vector3f of_lamps = Vector3f::Zero();
    Vector3f light = Vector3f::Zero();  // of all other surfaces
    bool is_free = false;               // or inside of another thing
  };

  static Eigen::Matrix3f GetTurn(const WorldThing& thing) {
    return thing.turn.normalized().toRotationMatrix().cast<float>();
  }

  static Vector3f GetPlace(const WorldThing& thing, const Vector3f& point) {
    return thing.place.cast<float>() +
           GetTurn(thing) * (static_cast<float>(thing.size) * point);
  }

  void AddPoints() {
    std::vector<Triangle> triangles;
    for (const WorldThing& thing : things_) {
      first_points_.push_back(static_cast<int>(points_.size()));
      const Eigen::Matrix3f turn = GetTurn(thing);
      for (const WorldMesh& mesh : models_[thing.model].looks[0]) {
        const int first = static_cast<int>(points_.size());
        for (size_t i = 0; i < mesh.points.size(); ++i) {
          Point point;
          point.place = GetPlace(thing, mesh.points[i]);
          point.normal = turn * mesh.normals[i];
          points_.push_back(point);
        }
        materials_.push_back(GetReflectance(mesh.material));

        std::vector<int> counts(mesh.points.size(), 0);
        for (size_t i = 0; i < mesh.triangles.size(); i += 3) {
          Triangle triangle;
          for (int k = 0; k < 3; ++k)
            triangle.points[k] = first + mesh.triangles[i + k];
          triangle.a = points_[triangle.points[0]].place;
          triangle.ab = points_[triangle.points[1]].place - triangle.a;
          triangle.ac = points_[triangle.points[2]].place - triangle.a;
          triangle.normal = triangle.ab.cross(triangle.ac).normalized();
          triangle.material = static_cast<int>(materials_.size()) - 1;
          const Vector3f middle =
              triangle.a + (triangle.ab + triangle.ac) / 3.0f;
          for (int k = 0; k < 3; ++k) {
            Point& point = points_[triangle.points[k]];
            point.inwards += middle - point.place;
            ++counts[mesh.triangles[i + k]];
          }
          if (!IsOpen(mesh.material)) triangles.push_back(triangle);
        }
        for (size_t i = 0; i < mesh.points.size(); ++i)
          points_[first + i].inwards /= std::max(1.0f, 1.0f * counts[i]);
      }
      AddSpots(first_points_.back());
    }
    first_points_.push_back(static_cast<int>(points_.size()));
    tree_ = std::make_unique<TriangleTree>(std::move(triangles));
  }

  // For the points of a thing from this one on
  void AddSpots(int first) {
    std::map<std::array<int, 6>, int> spots;
    for (int i = first; i < static_cast<int>(points_.size()); ++i) {
      std::array<int, 6> key;
      for (int axis = 0; axis < 3; ++axis) {
        key[axis] =
            static_cast<int>(std::floor(points_[i].place[axis] / kClose));
        key[axis + 3] =
            static_cast<int>(std::lround(2.0f * points_[i].normal[axis]));
      }
      const auto [spot, is_new] =
          spots.emplace(key, static_cast<int>(spots_.size()));
      if (is_new) spots_.emplace_back();
      points_[i].spot = spot->second;
      spots_[spot->second].points.push_back(i);
    }
  }

  // Which triangle each spot sees in which direction. The edges of floors and
  // walls are often inside of other walls. They get what one sees from a bit
  // farther inwards.
  void FindSurroundings() {
    rays_ = std::min(
        kRays, std::max(kFewestRays,
                        static_cast<int>(kAllRays / (1 + spots_.size()))));
    const auto directions = GetDirections(rays_);
    seen_.assign(spots_.size() * rays_, kNothing);
    ForAll(static_cast<int>(spots_.size()), [&](int i) {
      Spot& spot = spots_[i];
      for (float inwards : {0.04f, 0.12f, 0.2f}) {  // m
        for (int k : spot.points) {
          const Point& point = points_[k];
          const float length = std::max(point.inwards.norm(), 1e-6f);
          spot.normal = point.normal;
          spot.from = point.place + kAway * point.normal +
                      std::min(inwards / length, 0.7f) * point.inwards;
          spot.is_free = !IsInside(spot);
          if (spot.is_free) {
            LookAround(spot, directions, &seen_[i * rays_]);
            return;
          }
        }
      }
    });
  }

  // Whether a spot is inside of a thing. Each ray could get through a gap, so
  // most of them decide.
  bool IsInside(const Spot& spot) const {
    int inside = 0;
    for (const Vector3f& aside :
         {Vector3f(0.13f, 0.21f, -0.08f), Vector3f(-0.23f, 0.04f, 0.11f),
          Vector3f(0.05f, -0.17f, 0.19f)}) {
      const Vector3f direction = (spot.normal + aside).normalized();
      if (tree_->CountWaysOut(spot.from, direction) > 0) ++inside;
    }
    return inside > 1;
  }

  void LookAround(const Spot& spot, const std::vector<Vector3f>& directions,
                  int* seen) const {
    const Eigen::Quaternionf turn =
        Eigen::Quaternionf::FromTwoVectors(Vector3f::UnitZ(), spot.normal);
    for (size_t ray = 0; ray < directions.size(); ++ray) {
      const Vector3f direction = turn * directions[ray];
      seen[ray] = tree_->Find(spot.from, direction, kFar);
      // Nothing comes from the back of a surface
      if (seen[ray] >= 0 &&
          direction.dot(tree_->GetTriangles()[seen[ray]].normal) > 0.0f) {
        seen[ray] = kNothing;
      }
    }
  }

  // Flat lamps that shine down, like those of the program that shows the world
  void AddLamps(const std::vector<WorldLamp>& lamps) {
    ForAll(static_cast<int>(spots_.size()), [&](int i) {
      Spot& spot = spots_[i];
      if (!spot.is_free) return;
      for (const WorldLamp& lamp : lamps) {
        const Vector3f way = lamp.place.cast<float>() - spot.from;
        const float distance = way.norm();
        const float down = -way.z() / distance;
        const float facing = way.dot(spot.normal) / distance;
        if (distance > lamp.reach || down <= 0.0f || facing <= 0.0f) continue;
        if (tree_->Find(spot.from, way / distance, distance - kAway) >= 0)
          continue;
        const float left = 1.0f - std::pow(distance / lamp.reach, 4.0f);
        spot.of_lamps += lamp.GetLight(down) * facing / (distance * distance) *
                         left * left * lamp.color;
      }
    });
  }

  Vector3f Collect(int i) const {
    Vector3f sum = Vector3f::Zero();
    for (size_t ray = 0; ray < rays_; ++ray) {
      const int seen = seen_[i * rays_ + ray];
      if (seen != kNothing) sum += thrown_back_[seen];
    }
    return sum / static_cast<float>(rays_);
  }

  void UpdateThrownBack() {
    const auto& triangles = tree_->GetTriangles();
    thrown_back_.resize(triangles.size());
    for (size_t i = 0; i < triangles.size(); ++i) {
      Vector3f sum = Vector3f::Zero();
      int count = 0;
      for (int k : triangles[i].points) {
        const Spot& spot = spots_[points_[k].spot];
        if (!spot.is_free) continue;
        sum += spot.of_lamps + spot.light;
        ++count;
      }
      thrown_back_[i] = sum.cwiseProduct(materials_[triangles[i].material]) /
                        std::max(1.0f, 1.0f * count);
    }
  }

  // Points that are inside of other things nevertheless get the light of their
  // neighbors. Otherwise it would get dark towards them.
  void FillHidden() {
    constexpr int kMostRounds = 12;
    std::vector<bool> has_light(points_.size());
    for (size_t i = 0; i < points_.size(); ++i) {
      points_[i].light = spots_[points_[i].spot].light;
      has_light[i] = spots_[points_[i].spot].is_free;
    }
    for (int round = 0; round < kMostRounds; ++round) {
      std::map<int, std::pair<Vector3f, int>> sums;
      for (const Triangle& triangle : tree_->GetTriangles()) {
        for (int to : triangle.points) {
          if (has_light[to]) continue;
          for (int from : triangle.points) {
            if (!has_light[from]) continue;
            auto& sum = sums.emplace(to, std::make_pair(Vector3f::Zero(), 0))
                            .first->second;
            sum.first += points_[from].light;
            ++sum.second;
          }
        }
      }
      if (sums.empty()) return;
      for (const auto& [i, sum] : sums) {
        points_[i].light = sum.first / static_cast<float>(sum.second);
        has_light[i] = true;
      }
    }
  }

  void FindBrightness() {
    constexpr float kHighest = 2.0f;  // m, it is brighter close to the lamps
    std::vector<float> lit;
    for (const Spot& spot : spots_) {
      if (spot.is_free && spot.normal.z() < -0.9f &&
          spot.from.z() > -kHighest && !spot.of_lamps.isZero())
        lit.push_back((spot.of_lamps + spot.light).mean());
    }
    if (lit.empty()) return;
    const auto place = lit.begin() + static_cast<int>(0.9 * (lit.size() - 1));
    std::nth_element(lit.begin(), place, lit.end());
    brightness_ = *place;
  }

  static constexpr int kNothing = -1;

  std::vector<WorldModel> models_;
  std::vector<WorldThing> things_;
  std::vector<Point> points_;
  std::vector<Spot> spots_;
  std::vector<int> first_points_;  // of each thing, and the end
  std::vector<Vector3f> materials_;
  std::unique_ptr<TriangleTree> tree_;
  size_t rays_ = kRays;                // from each spot
  std::vector<int> seen_;              // what they get to
  std::vector<Vector3f> thrown_back_;  // by each triangle
  float brightness_ = 0.0f;
};

WorldLight::WorldLight(const GeneratedWorld& world)
    : impl_(std::make_unique<Impl>(world)) {}

WorldLight::~WorldLight() = default;

std::vector<Vector3f> WorldLight::GetLight(int thing, int look) const {
  return impl_->GetLight(thing, look);
}

WorldLight::LightFromAround WorldLight::GetLightAt(
    const Vector3d& place) const {
  return impl_->GetLightAt(place);
}

float WorldLight::GetBrightness() const { return impl_->GetBrightness(); }

}  // namespace projectairsim
}  // namespace microsoft
