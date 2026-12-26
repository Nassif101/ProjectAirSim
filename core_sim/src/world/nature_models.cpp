// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "nature_models.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "core_sim/math_utils.hpp"
#include "model_builder.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector2d;
using Eigen::Vector3d;

constexpr double kRoots = 0.4;  // m, how deep trees are in the ground

double Blend(double a, double b, double part) { return a + part * (b - a); }

// Horizontally in any direction, and at most this far
Vector3d GetAnyShift(double farthest, WorldRandom* random) {
  const double distance = random->Get(0.0, farthest);
  return distance * GetHeading(random->Get(0.0, 2.0 * M_PI));
}

// The middle of a trunk that is not quite straight
class Trunk {
 public:
  Trunk(double height, double thickness, WorldRandom* random)
      : height_(height),
        thickness_(thickness),
        lean_(GetAnyShift(0.03, random)),
        bend_(GetAnyShift(0.015 * height, random)),
        phase_(random->Get(0.0, 2.0 * M_PI)) {}

  Vector3d GetPlace(double height) const {
    const double part = height / height_;
    const double bent = std::sin(4.0 * part + phase_) - std::sin(phase_);
    return height * (kUpwards + lean_) + part * bent * bend_;
  }

  double GetRadius(double height) const {
    const double part = std::min(1.0, std::max(0.0, height / height_));
    const double foot = 0.4 * std::exp(-std::max(0.0, height) / 0.3);
    return thickness_ * (Blend(1.0, 0.08, std::pow(part, 0.9)) + foot);
  }

  // Up to this height, in so many parts
  void AddTo(ModelBuilder* builder, double top, int parts, int sides,
             const std::string& bark) const {
    std::vector<Vector3d> centers{GetPlace(-kRoots), GetPlace(0.0)};
    std::vector<double> radii{GetRadius(-kRoots), GetRadius(0.0)};
    if (parts > 4) {  // its foot is round
      centers.push_back(GetPlace(0.25));
      radii.push_back(GetRadius(0.25));
    }
    for (int part = 1; part <= parts; ++part) {
      const double height =
          Blend(parts > 4 ? 0.25 : 0.0, top, static_cast<double>(part) / parts);
      centers.push_back(GetPlace(height));
      radii.push_back(GetRadius(height));
    }
    builder->AddTube(centers, radii, sides, bark);
  }

  void AddSolidTo(ModelBuilder* builder, double top) const {
    const double heights[] = {-kRoots, 0.3, 0.35 * top, 0.7 * top, top};
    for (int i = 0; i < 4; ++i) {
      builder->AddSolidCone(GetPlace(heights[i]), GetRadius(heights[i]),
                            GetPlace(heights[i + 1]),
                            GetRadius(heights[i + 1]));
    }
  }

 private:
  double height_, thickness_;
  Vector3d lean_, bend_;
  double phase_;
};

// Something between these two directions, of length 1
Vector3d Mix(const Vector3d& a, const Vector3d& b, double part) {
  return ((1.0 - part) * a + part * b).normalized();
}

Vector3d GetAnyDirection(WorldRandom* random) {
  const double up = random->Get(-1.0, 1.0);
  return std::sqrt(1.0 - up * up) * GetHeading(random->Get(0.0, 2.0 * M_PI)) +
         up * kUpwards;
}

// A twig with leaves that sticks out of the middle of a bunch
void AddTwig(const Vector3d& middle, double size, const Vector3d& tree_middle,
             WorldRandom* random, ModelBuilder* builder) {
  const Vector3d along = Mix(GetAnyDirection(random), kUpwards, 0.25);
  const Vector3d across =
      Eigen::AngleAxisd(random->Get(0.0, M_PI), along) * GetAcross(along);
  const Vector3d base = middle - 0.35 * size * along;
  // Lit as if the leaves were the surface of the whole tree
  const Vector3d normal =
      Mix((middle - tree_middle).normalized(), kUpwards, 0.35);
  builder->AddLeaf(base, size * along, 0.5 * size * across, normal, "leaves");
}

}  // namespace

WorldModel MakeConifer(const std::string& name, WorldRandom* random) {
  const double height = random->Get(10.0, 17.0);
  const double bare = height * random->Get(0.33, 0.5);
  const double longest = height * random->Get(0.15, 0.2);
  const Trunk trunk(height, height * random->Get(0.011, 0.015), random);
  ModelBuilder builder(name);
  trunk.AddTo(&builder, height, 11, 9, "bark");
  builder.SetLook(1);
  trunk.AddTo(&builder, height, 4, 5, "bark");
  builder.SetLook(2);
  trunk.AddTo(&builder, height, 1, 3, "bark");
  trunk.AddSolidTo(&builder, bare + 0.6 * (height - bare));

  // Around the trunk there are rings of branches, the shorter the higher
  constexpr int kSections = 4;
  std::vector<Vector3d> tips[kSections];
  const int rings = static_cast<int>((height - bare) / 0.42);
  for (int ring = 0; ring < rings; ++ring) {
    const double part = (ring + random->Get(0.2, 0.8)) / rings;
    const Vector3d base = trunk.GetPlace(Blend(bare, height, part));
    const int count = random->GetInt(5, 6);
    const double first = random->Get(0.0, 2.0 * M_PI);
    const int section =
        std::min(kSections - 1, static_cast<int>(kSections * part));
    for (int i = 0; i < count; ++i) {
      const Vector3d heading =
          GetHeading(first + 2.0 * M_PI * (i + random->Get(-0.2, 0.2)) / count);
      const double length =
          random->Get(0.8, 1.05) * (longest * std::pow(1.0 - part, 0.8) + 0.2);
      const double slope = Blend(-0.25, 0.7, part) + random->Get(-0.1, 0.1);
      const Vector3d along = (heading + slope * kUpwards).normalized();
      const Vector3d across = GetAcross(along);
      const Vector3d over = across.cross(along);
      const Vector3d normal = Mix(over, heading, 0.4);
      tips[section].push_back(base + 0.85 * length * along);

      builder.SetLook(0);
      builder.AddTube({base, base + 0.75 * length * along},
                      {0.012 + 0.007 * length, 0.005}, 3, "bark");
      builder.AddLeaf(base, length * along, 0.36 * length * across, normal,
                      "needles");
      const Vector3d tilted =
          Eigen::AngleAxisd(random->Get(0.9, 1.3), along) * across;
      builder.AddLeaf(base, 0.95 * length * along, 0.3 * length * tilted,
                      normal, "needles");
      builder.SetLook(1);
      builder.AddLeaf(base, length * along, 0.42 * length * across, normal,
                      "needles");
      if (ring % 2 == 0 && i % 2 == 0) {
        builder.SetLook(2);
        builder.AddLeaf(base + 0.1 * length * kUpwards, length * along,
                        0.75 * length * across, normal, "needles");
      }
    }
  }
  for (int section = 0; section < kSections; ++section) {
    auto& corners = tips[section];
    const double low = static_cast<double>(section) / kSections;
    corners.push_back(trunk.GetPlace(Blend(bare, height, low)));
    corners.push_back(
        trunk.GetPlace(Blend(bare, height, low + 1.0 / kSections)));
    builder.AddSolid(corners);
  }
  return builder.Take();
}

WorldModel MakeBroadleaf(const std::string& name, WorldRandom* random) {
  const double height = random->Get(8.0, 14.0);
  const double fork = height * random->Get(0.3, 0.42);
  const double leader = height * random->Get(0.7, 0.8);  // end of the trunk
  const double thickness = height * random->Get(0.013, 0.018);
  const double bunch = height * random->Get(0.095, 0.115);  // of leaves
  const Trunk trunk(height, thickness, random);
  const Vector3d middle = trunk.GetPlace(0.68 * height);
  ModelBuilder builder(name);
  trunk.AddTo(&builder, leader, 8, 10, "bark_smooth");
  builder.SetLook(1);
  trunk.AddTo(&builder, leader, 3, 6, "bark_smooth");
  builder.SetLook(2);
  trunk.AddTo(&builder, leader, 1, 3, "bark_smooth");
  trunk.AddSolidTo(&builder, leader);

  std::vector<Vector3d> twigs;  // of one limb
  const auto add_leaves = [&](const Vector3d& place) {
    builder.SetLook(0);
    for (int i = 0; i < 8; ++i) {
      const Vector3d twig = place + 0.6 * bunch * GetAnyDirection(random);
      AddTwig(twig, 1.25 * bunch, middle, random, &builder);
      twigs.push_back(twig);
    }
    builder.SetLook(1);
    for (int i = 0; i < 3; ++i)
      AddTwig(place, 1.9 * bunch, middle, random, &builder);
    builder.SetLook(2);
    AddTwig(place, 2.5 * bunch, middle, random, &builder);
  };

  // The first ones are the lowest, the last one goes on from the trunk
  const int limbs = random->GetInt(6, 8);
  const double first = random->Get(0.0, 2.0 * M_PI);
  for (int limb = 0; limb < limbs; ++limb) {
    const double part = static_cast<double>(limb) / (limbs - 1);
    const double from = Blend(fork, leader, part);
    const Vector3d base = trunk.GetPlace(from);
    const Vector3d heading =
        GetHeading(first + 2.4 * limb + random->Get(-0.3, 0.3));
    const Vector3d along =
        Mix(heading, kUpwards, Blend(0.35, 0.85, part) + random->Get(-.1, .1));
    const double length =
        height * Blend(0.32, 0.16, part) * random->Get(0.85, 1.1);
    const double radius = 0.45 * trunk.GetRadius(from);
    const Vector3d elbow = base + 0.5 * length * along;
    const Vector3d tip =
        elbow + 0.5 * length * Mix(along, kUpwards, random->Get(0.0, 0.35));
    builder.SetLook(0);
    builder.AddTube({base, elbow, tip}, {radius, 0.65 * radius, 0.2 * radius},
                    6, "bark_smooth");
    builder.SetLook(1);
    builder.AddTube({base, tip}, {radius, 0.3 * radius}, 3, "bark_smooth");
    builder.AddSolidCone(base, radius, elbow, 0.65 * radius);

    std::vector<Vector3d> bunches{tip};
    for (int i = 0; i < 4; ++i) {
      const Vector3d fork_place = i < 2 ? elbow : Vector3d(0.5 * (elbow + tip));
      const Vector3d side = Mix(along, GetAnyDirection(random), 0.6);
      const Vector3d end = fork_place + height * random->Get(0.09, 0.14) * side;
      builder.SetLook(0);
      builder.AddTube({fork_place, end}, {0.4 * radius, 0.1 * radius}, 4,
                      "bark_smooth");
      bunches.push_back(end);
    }
    twigs.clear();
    for (const Vector3d& place : bunches) add_leaves(place);
    bunches.push_back(elbow);
    builder.AddSolidAround(twigs, bunches);
  }
  return builder.Take();
}

WorldModel MakeBush(const std::string& name, WorldRandom* random) {
  const double height = random->Get(0.5, 1.3);
  const double width = height * random->Get(0.9, 1.4);
  ModelBuilder builder(name);
  std::vector<Vector3d> leaves;
  for (int look = 0; look < 3; ++look) {
    builder.SetLook(look);
    const int counts[] = {34, 14, 6};
    for (int i = 0; i < counts[look]; ++i) {
      const Vector3d heading = GetHeading(2.4 * i + random->Get(-0.4, 0.4));
      const Vector3d along = Mix(heading, kUpwards, random->Get(0.3, 0.95));
      const Vector3d across =
          Eigen::AngleAxisd(random->Get(0.0, M_PI), along) * GetAcross(along);
      const double size = random->Get(0.45, 0.65) * (1.0 + 0.25 * look);
      const Vector3d base =
          random->Get(0.0, 0.25) * width * heading + 0.05 * kUpwards;
      const Vector3d to_tip = size * height * 1.4 * along;
      builder.AddLeaf(base, to_tip, 0.5 * size * height * across,
                      Mix(along, kUpwards, 0.4), "leaves");
      if (look > 0) continue;
      leaves.push_back(base);
      leaves.push_back(base + 0.7 * to_tip);
    }
  }
  builder.AddSolidAround(leaves);
  return builder.Take();
}

WorldModel MakeRock(const std::string& name, WorldRandom* random) {
  // A ball from which some pieces are cut off
  constexpr int kCuts = 14;
  Vector3d cuts[kCuts];
  double distances[kCuts];
  for (int i = 0; i < kCuts; ++i) {
    cuts[i] = GetAnyDirection(random);
    distances[i] = random->Get(0.62, 0.9);
  }
  const double size = random->Get(0.25, 0.5);
  const double width = size * random->Get(0.6, 0.95);
  const double height = size * random->Get(0.5, 0.8);
  const Vector3d radii(size, width, height);
  const auto get_place = [&](double tilt, double angle) {
    Vector3d place(std::sin(tilt) * std::cos(angle),
                   std::sin(tilt) * std::sin(angle), std::cos(tilt));
    for (int i = 0; i < kCuts; ++i) {
      const double beyond = place.dot(cuts[i]) - distances[i];
      if (beyond > 0.0) place -= beyond * cuts[i];
    }
    return Vector3d(place.cwiseProduct(radii) + 0.45 * radii.z() * kUpwards);
  };

  ModelBuilder builder(name);
  std::vector<Vector3d> corners;
  for (int look = 0; look < 2; ++look) {
    builder.SetLook(look);
    const int sides = look == 0 ? 14 : 7, rings = look == 0 ? 7 : 4;
    for (int ring = 0; ring < rings; ++ring) {
      for (int side = 0; side < sides; ++side) {
        const double low = M_PI * ring / rings,
                     high = M_PI * (ring + 1) / rings;
        const double left = 2.0 * M_PI * side / sides;
        const double right = 2.0 * M_PI * (side + 1) / sides;
        const Vector3d a = get_place(low, left), b = get_place(low, right);
        const Vector3d c = get_place(high, right), d = get_place(high, left);
        if (ring > 0) builder.AddSide({a, c, b}, "rock");
        if (ring + 1 < rings) builder.AddSide({a, d, c}, "rock");
        if (look == 0) corners.push_back(a);
      }
    }
  }
  corners.push_back(get_place(M_PI, 0.0));
  builder.AddSolid(corners);
  return builder.Take();
}

WorldModel MakeLog(const std::string& name, WorldRandom* random) {
  const double length = random->Get(3.0, 6.0);
  const double thick = random->Get(0.13, 0.24), thin = 0.75 * thick;
  const Vector3d from = -0.5 * length * kNorth + 0.8 * thick * kUpwards;
  const Vector3d to = 0.5 * length * kNorth + 0.8 * thin * kUpwards;
  ModelBuilder builder(name);
  for (int look = 0; look < 2; ++look) {
    builder.SetLook(look);
    builder.AddTube({from, 0.5 * (from + to), to},
                    {thick, 0.5 * (thick + thin), thin}, look == 0 ? 12 : 6,
                    "bark", "wood_cut");
  }
  builder.AddSolidCone(from, thick, to, thin);
  return builder.Take();
}

WorldModel MakeStump(const std::string& name, WorldRandom* random) {
  const double height = random->Get(0.25, 0.5);
  const double radius = random->Get(0.15, 0.3);
  const Vector3d from = -kRoots * kUpwards, to = height * kUpwards;
  ModelBuilder builder(name);
  for (int look = 0; look < 2; ++look) {
    builder.SetLook(look);
    builder.AddTube({from, 0.1 * height * kUpwards, to},
                    {1.25 * radius, 1.15 * radius, radius}, look == 0 ? 12 : 6,
                    "bark", "wood_cut");
  }
  builder.AddSolidCone(from, 1.25 * radius, to, radius);
  return builder.Take();
}

}  // namespace projectairsim
}  // namespace microsoft
