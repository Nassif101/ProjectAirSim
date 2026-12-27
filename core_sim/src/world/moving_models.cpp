// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "moving_models.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <string>
#include <vector>

#include "core_sim/math_utils.hpp"
#include "model_builder.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::Vector3d;
using Ring = ModelBuilder::Ring;

// A level ring at this height
Ring At(double north, double east, double up, double half_width,
        double half_length) {
  return {Vector3d(north, east, -up), half_width * kEast, half_length * kNorth};
}

// An upright one, for bodies that lie
Ring Across(double north, double east, double up, double half_width,
            double half_height) {
  return {Vector3d(north, east, -up), half_width * kEast,
          half_height * kUpwards};
}

template <size_t kCount>
std::string Pick(const char* const (&names)[kCount], WorldRandom* random) {
  return names[random->GetInt(0, static_cast<int>(kCount) - 1)];
}

void AddHead(const std::string& skin, const std::string& hair,
             ModelBuilder* builder) {
  constexpr int kSides = 16;
  builder->AddBody(
      {At(-0.012, 0.0, 1.44, 0.056, 0.058), At(-0.005, 0.0, 1.50, 0.053, 0.056),
       At(0.0, 0.0, 1.58, 0.05, 0.055)},
      12, skin);
  builder->AddBody(
      {At(0.050, 0.0, 1.524, 0.012, 0.012), At(0.045, 0.0, 1.530, 0.034, 0.038),
       At(0.030, 0.0, 1.548, 0.050, 0.062), At(0.015, 0.0, 1.580, 0.063, 0.082),
       At(0.008, 0.0, 1.620, 0.071, 0.092), At(0.002, 0.0, 1.660, 0.074, 0.096),
       At(-0.004, 0.0, 1.70, 0.070, 0.090), At(-0.006, 0.0, 1.73, 0.050, 0.066),
       At(-0.006, 0.0, 1.746, 0.018, 0.024)},
      kSides, skin);
  builder->AddBody({At(-0.055, 0.0, 1.560, 0.022, 0.014),
                    At(-0.050, 0.0, 1.566, 0.046, 0.036),
                    At(-0.038, 0.0, 1.600, 0.068, 0.062),
                    At(-0.028, 0.0, 1.640, 0.078, 0.075),
                    At(-0.017, 0.0, 1.680, 0.081, 0.088),
                    At(-0.008, 0.0, 1.712, 0.076, 0.094),
                    At(-0.006, 0.0, 1.738, 0.058, 0.074),
                    At(-0.006, 0.0, 1.753, 0.032, 0.042),
                    At(-0.006, 0.0, 1.759, 0.008, 0.010)},
                   kSides, hair);
  builder->AddBall(Vector3d(0.098, 0.0, -1.622), Vector3d(0.015, 0.012, 0.020),
                   8, skin);
  for (double side : {-0.029, 0.029}) {
    builder->AddBall(Vector3d(0.087, side, -1.655),
                     Vector3d(0.010, 0.012, 0.007), 6, "plastic_black");
  }
}

void AddArm(double side, const std::string& clothes, const std::string& skin,
            const WorldPart& motion, ModelBuilder* builder) {
  builder->AddPart(motion);
  builder->AddBody({At(-0.002, side * 0.166, 1.438, 0.020, 0.022),
                    At(-0.002, side * 0.174, 1.433, 0.042, 0.044),
                    At(-0.002, side * 0.190, 1.408, 0.055, 0.058),
                    At(-0.002, side * 0.206, 1.350, 0.054, 0.059),
                    At(-0.012, side * 0.224, 1.240, 0.047, 0.051),
                    At(-0.020, side * 0.234, 1.130, 0.043, 0.046),
                    At(0.010, side * 0.238, 1.040, 0.042, 0.044),
                    At(0.048, side * 0.238, 0.930, 0.037, 0.039),
                    At(0.064, side * 0.237, 0.880, 0.036, 0.038)},
                   12, clothes);
  builder->AddBody({At(0.062, side * 0.237, 0.890, 0.022, 0.028),
                    At(0.074, side * 0.236, 0.850, 0.022, 0.034),
                    At(0.086, side * 0.234, 0.800, 0.020, 0.043),
                    At(0.094, side * 0.231, 0.750, 0.017, 0.038),
                    At(0.098, side * 0.228, 0.710, 0.012, 0.026),
                    At(0.099, side * 0.227, 0.698, 0.004, 0.009)},
                   10, skin);
}

void AddLeg(double side, const std::string& clothes, const std::string& shoes,
            const WorldPart& thigh, const WorldPart& shank,
            ModelBuilder* builder) {
  constexpr int kSides = 14;
  const double east = side * 0.092;
  WorldPart below = shank;
  below.parent = builder->AddPart(thigh);
  builder->AddBody(
      {At(0.0, east, 0.975, 0.020, 0.025), At(0.0, east, 0.965, 0.060, 0.070),
       At(0.0, east, 0.920, 0.084, 0.098), At(0.004, east, 0.820, 0.084, 0.096),
       At(0.008, east, 0.700, 0.076, 0.085),
       At(0.006, east, 0.580, 0.066, 0.073),
       At(0.004, east, 0.490, 0.060, 0.066),
       At(0.002, east, 0.440, 0.046, 0.052),
       At(0.002, east, 0.428, 0.016, 0.020)},
      kSides, clothes);
  builder->AddPart(below);
  builder->AddBody({At(0.004, east, 0.545, 0.018, 0.022),
                    At(0.004, east, 0.535, 0.042, 0.048),
                    At(0.004, east, 0.490, 0.058, 0.064),
                    At(-0.006, east, 0.380, 0.058, 0.066),
                    At(-0.012, east, 0.280, 0.054, 0.062),
                    At(-0.012, east, 0.160, 0.050, 0.058),
                    At(-0.008, east, 0.070, 0.052, 0.062)},
                   kSides, clothes);
  // The sole is level, so the middle is as high as half of the shoe
  builder->AddBody({Across(-0.092, east, 0.040, 0.012, 0.014),
                    Across(-0.086, east, 0.042, 0.028, 0.038),
                    Across(-0.050, east, 0.048, 0.040, 0.048),
                    Across(0.020, east, 0.050, 0.043, 0.050),
                    Across(0.080, east, 0.036, 0.047, 0.036),
                    Across(0.140, east, 0.027, 0.045, 0.027),
                    Across(0.175, east, 0.022, 0.030, 0.021),
                    Across(0.188, east, 0.020, 0.010, 0.008)},
                   12, shoes);
}

}  // namespace

WorldModel MakePerson(WorldRandom* random) {
  const char* const kJackets[] = {"fabric_gray",  "fabric_blue",
                                  "fabric_red",   "fabric_green",
                                  "fabric_beige", "fabric_black"};
  const char* const kTrousers[] = {"denim", "fabric_black", "fabric_gray",
                                   "fabric_beige"};
  const char* const kSkins[] = {"skin_light", "skin_tan", "skin_dark"};
  const char* const kHair[] = {"hair_black", "hair_brown", "hair_blond",
                               "hair_gray"};
  const char* const kDarkHair[] = {"hair_black", "hair_brown", "hair_gray"};
  const char* const kShoes[] = {"plastic_black", "leather"};
  const std::string jacket = Pick(kJackets, random);
  std::string trousers = Pick(kTrousers, random);
  if (trousers == jacket) trousers = kTrousers[0];
  const std::string skin = Pick(kSkins, random);
  const std::string hair =
      skin == "skin_light" ? Pick(kHair, random) : Pick(kDarkHair, random);
  const std::string shoes = Pick(kShoes, random);
  constexpr double kTall = 1.76;  // m, for all sizes below
  const double size = random->Get(1.58, 1.90) / kTall;

  // What a leg does from one step of its foot to the next one, in degrees: how
  // far the thigh is to the front, and how much the knee is bent
  constexpr int kMoments = 20;
  constexpr double kThighs[kMoments] = {21, 20,  17,  12,  7,   2,   -3,
                                        -8, -13, -17, -19, -17, -10, 1,
                                        11, 19,  24,  26,  25,  23};
  constexpr double kKnees[kMoments] = {4,  11, 17, 19, 17, 13, 9,  6,  5,  7,
                                       13, 24, 38, 53, 62, 62, 52, 35, 16, 4};
  constexpr double kShoulder = 1.40, kHip = 0.90, kKnee = 0.49,
                   kAnkle = 0.08;  // m
  WorldPart arm, thigh, shank;
  arm.axis = thigh.axis = kEast;
  shank.axis = -kEast;
  for (int i = 0; i < kMoments; ++i) {
    // An arm is at the back while the leg on its side is in front
    arm.angles.push_back(-0.28 * std::cos(2.0 * M_PI * i / kMoments));
    thigh.angles.push_back(MathUtils::deg2Rad(kThighs[i]));
    shank.angles.push_back(MathUtils::deg2Rad(kKnees[i]));
  }
  // While a foot is on the ground, the body goes as far as the foot goes back.
  // After half a turn it is the turn of the other one.
  const auto get_ankle = [&](int moment) {
    const double angle = thigh.angles[moment];
    return (kHip - kKnee) * std::sin(angle) +
           (kKnee - kAnkle) * std::sin(angle - shank.angles[moment]);
  };
  for (WorldPart* part : {&arm, &thigh, &shank})
    part->turns_per_m = 0.5 / (size * (get_ankle(0) - get_ankle(kMoments / 2)));

  ModelBuilder builder("Person");
  builder.SetPlace(Eigen::Affine3d(Eigen::Scaling(size)));
  builder.AddBody(
      {At(0.0, 0.0, 0.800, 0.060, 0.050), At(0.0, 0.0, 0.808, 0.120, 0.090),
       At(-0.004, 0.0, 0.860, 0.172, 0.122),
       At(-0.004, 0.0, 0.930, 0.174, 0.122), At(0.0, 0.0, 1.000, 0.158, 0.108)},
      20, trousers);
  builder.AddBody(
      {At(-0.002, 0.0, 0.900, 0.182, 0.130),
       At(-0.002, 0.0, 0.960, 0.178, 0.126),
       At(0.002, 0.0, 1.060, 0.164, 0.116), At(0.002, 0.0, 1.140, 0.164, 0.116),
       At(0.0, 0.0, 1.240, 0.178, 0.124), At(-0.002, 0.0, 1.330, 0.190, 0.126),
       At(-0.006, 0.0, 1.390, 0.200, 0.114),
       At(-0.008, 0.0, 1.424, 0.184, 0.098),
       At(-0.010, 0.0, 1.448, 0.142, 0.084),
       At(-0.012, 0.0, 1.470, 0.098, 0.074),
       At(-0.012, 0.0, 1.492, 0.068, 0.066)},
      24, jacket);
  AddHead(skin, hair, &builder);
  for (double side : {-1.0, 1.0}) {
    arm.start = thigh.start = shank.start = side < 0.0 ? 0.0 : 0.5;
    arm.pivot = size * Vector3d(0.0, side * 0.2, -kShoulder);
    thigh.pivot = size * Vector3d(0.0, side * 0.092, -kHip);
    shank.pivot = size * Vector3d(0.0, side * 0.092, -kKnee);
    AddArm(side, jacket, skin, arm, &builder);
    AddLeg(side, trousers, shoes, thigh, shank, &builder);
  }

  constexpr double kBody = 0.25;  // m
  builder.AddSolid({Vector3d(0.0, 0.0, -kBody / size),
                    Vector3d(0.0, 0.0, -kTall + kBody / size)},
                   kBody);
  return builder.Take();
}

WorldModel MakeOtherDrone(WorldRandom* random) {
  const char* const kColors[] = {"plastic_white", "plastic_gray"};
  const std::string color = Pick(kColors, random);
  constexpr double kArm = 0.125;    // m, each motor to the north and the east
  constexpr double kRotor = 0.105;  // m
  ModelBuilder builder("OtherDrone");
  builder.AddBody({Across(-0.108, 0.0, 0.004, 0.010, 0.008),
                   Across(-0.100, 0.0, 0.004, 0.026, 0.021),
                   Across(-0.060, 0.0, 0.004, 0.041, 0.032),
                   Across(0.020, 0.0, 0.004, 0.043, 0.034),
                   Across(0.075, 0.0, 0.002, 0.035, 0.028),
                   Across(0.105, 0.0, 0.0, 0.020, 0.016),
                   Across(0.112, 0.0, 0.0, 0.006, 0.005)},
                  16, color);
  builder.AddBall(Vector3d(0.088, 0.0, 0.036), Vector3d::Constant(0.018), 10,
                  "plastic_black");
  for (double north : {-kArm, kArm}) {
    for (double east : {-kArm, kArm}) {
      const Vector3d motor(north, east, 0.0);
      builder.AddTube({0.2 * motor, motor}, {0.011, 0.008}, 8, color, color);
      builder.AddTube({motor + 0.012 * kUpwards, motor + 0.036 * kUpwards},
                      {0.014, 0.014}, 10, "plastic_black", "plastic_black");
      builder.AddTube({motor + 0.012 * kUpwards, motor - 0.065 * kUpwards},
                      {0.007, 0.005}, 6, color, color);
    }
  }
  for (double north : {-kArm, kArm}) {
    for (double east : {-kArm, kArm}) {
      WorldPart rotor;
      rotor.pivot = Vector3d(north, east, -0.040);
      rotor.axis = kUpwards;
      rotor.turns_per_s = north * east > 0.0 ? 37.0 : -37.0;
      builder.AddPart(rotor);
      const auto blade = [&](double out, double half_width) {
        return Ring{rotor.pivot + out * kEast, half_width * kNorth,
                    0.0012 * kUpwards};
      };
      builder.AddBody({blade(-kRotor, 0.003), blade(-0.9 * kRotor, 0.007),
                       blade(-0.4 * kRotor, 0.012), blade(-0.1 * kRotor, 0.006),
                       blade(0.1 * kRotor, 0.006), blade(0.4 * kRotor, 0.012),
                       blade(0.9 * kRotor, 0.007), blade(kRotor, 0.003)},
                      8, "plastic_black");
    }
  }

  std::vector<Vector3d> around;
  constexpr double kEdge = 0.03;  // m
  for (int i = 0; i < 16; ++i) {
    const Vector3d out = GetHeading(2.0 * M_PI * i / 16);
    const double reach = std::hypot(kArm, kArm) + kRotor - kEdge;
    around.push_back(reach * out + 0.02 * kUpwards);
    around.push_back(0.6 * reach * out - 0.035 * kUpwards);
  }
  builder.AddSolid(around, kEdge);
  return builder.Take();
}

}  // namespace projectairsim
}  // namespace microsoft
