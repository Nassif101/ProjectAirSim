// Copyright (C) Microsoft Corporation.  
// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.
// Tests for IMU sensors

#include <cmath>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "core_sim/config_json.hpp"
#include "core_sim/environment.hpp"
#include "core_sim/error.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/message/gps_message.hpp"
#include "core_sim/sensors/gps.hpp"
#include "core_sim/sensors/sensor.hpp"
#include "core_sim/service_manager.hpp"
#include "gtest/gtest.h"
#include "ray_targets.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"

namespace microsoft {
namespace projectairsim {

class Robot {
 public:
  inline static int complaints = 0;  // about a missing view of the sky

  static Gps MakeGps(const std::string& id, bool is_enabled,
                     const std::string& parent_link) {
    auto logger_callback = [](const std::string& component, LogLevel level,
                              const std::string& message) {
      if (level == LogLevel::kError &&
          message.find("needs-open-sky") != std::string::npos)
        ++complaints;
    };
    Logger logger(logger_callback);
    const std::string& parent_topic_path = "/gps_test_topic";
    return Gps(id, is_enabled, parent_link, logger, TopicManager(logger),
               parent_topic_path, ServiceManager(logger), StateManager(logger));
  }

  static void LoadGps(Gps& gps, ConfigJson config_json) {
    gps.Load(config_json);
  }

  static void InitializeGps(Gps& gps, const Kinematics& kinematics,
                            const Environment& environment) {
    gps.Initialize(kinematics, environment);
  }

  static json GetBasicGpsConfig() {
    json config = R"({
      "id": "Gps1",
      "type": "gps",
      "enabled": true,
      "parent-link": "ParentLink"
    })"_json;
    return config;
  }
};

}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;
using json = nlohmann::json;

namespace {

using projectairsim::Vector3;

constexpr TimeNano kStep = 3000000;  // 3 ms, a usual physics step

// A GPS on a robot that is moved by the test.
class GpsFlight {
 public:
  explicit GpsFlight(const json& settings, const std::string& id = "Gps1")
      : gps_(projectairsim::Robot::MakeGps(id, true, "ParentLink")) {
    json config = projectairsim::Robot::GetBasicGpsConfig();
    config.update(settings);
    projectairsim::Robot::LoadGps(gps_, config);
    environment_ = projectairsim::Environment(Vector3::Zero(), kHome);
    Restart();
  }

  void Restart() {
    projectairsim::Robot::InitializeGps(gps_, kinematics_, environment_);
  }

  void LookAt(projectairsim::Surroundings* surroundings) {
    gps_.LookAt(surroundings, "Drone");
  }

  bool LooksAround() const { return gps_.LooksAround(); }

  // What the GPS says at `time`, with the robot at `position` (NED, m).
  json Read(TimeNano time, const Vector3& position = Vector3::Zero(),
            const Vector3& velocity = Vector3::Zero(), TimeNano dt = kStep) {
    environment_.SetPosition(position);
    kinematics_.pose.position = position;
    kinematics_.twist.linear = velocity;
    gps_.Update(time, dt);
    return gps_.getOutput().getData();
  }

  // Where a reading is, seen from the origin (NED, m).
  static Vector3 Position(const json& reading) {
    const double north = reading["latitude"].get<double>() - kLatitude;
    const double east = reading["longitude"].get<double>() - kLongitude;
    const double per_degree =
        projectairsim::EarthUtils::kEarthRadius * std::acos(-1.0) / 180.0;
    return Vector3(
        north * per_degree,
        east * per_degree * std::cos(kLatitude * std::acos(-1.0) / 180.0),
        kAltitude - reading["altitude"].get<double>());
  }

  static Vector3 Velocity(const json& reading) {
    const auto& velocity = reading["velocity"];
    return Vector3(velocity["x"], velocity["y"], velocity["z"]);
  }

 private:
  static constexpr double kLatitude = 47.641468;
  static constexpr double kLongitude = -122.140165;
  static constexpr double kAltitude = 122.0;
  inline static const projectairsim::HomeGeoPoint kHome{
      projectairsim::GeoPoint(kLatitude, kLongitude, kAltitude)};

  projectairsim::Kinematics kinematics_;
  projectairsim::Environment environment_;
  projectairsim::Gps gps_;
};

// Root mean square of each axis.
Vector3 Size(const std::vector<Vector3>& errors) {
  Vector3 sum = Vector3::Zero();
  for (const auto& error : errors) sum += error.cwiseProduct(error);
  return (sum / static_cast<float>(errors.size())).cwiseSqrt();
}

}  // namespace

TEST(Gps, SetsGpsID) {
  // General description:
  // Verifies sets gps id for Gps.
  // Arrange: prepare context for `const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();`.
  const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();
  const auto& id = gps_json["id"];
  const auto& is_enabled = gps_json["enabled"];
  const auto& parent_link = gps_json["parent-link"];
  // Act: run `auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);`.
  auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(gps.GetId(), std::string("Gps1"));`.
  EXPECT_EQ(gps.GetId(), std::string("Gps1"));
}

TEST(Gps, SetsSensorType) {
  // General description:
  // Verifies sets sensor type for Gps.
  // Arrange: prepare context for `const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();`.
  const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();
  const auto& id = gps_json["id"];
  const auto& is_enabled = gps_json["enabled"];
  const auto& parent_link = gps_json["parent-link"];
  // Act: run `auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);`.
  auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(gps.GetType(), projectairsim::SensorType::kGps);`.
  EXPECT_EQ(gps.GetType(), projectairsim::SensorType::kGps);
}

TEST(Gps, SetsIsEnabled) {
  // General description:
  // Verifies sets is enabled for Gps.
  // Arrange: prepare context for `const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();`.
  const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();
  const auto& id = gps_json["id"];
  auto is_enabled = gps_json["enabled"];
  const auto& parent_link = gps_json["parent-link"];
  // Act: run `auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);`.
  auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(gps.IsEnabled(), true);`.
  EXPECT_EQ(gps.IsEnabled(), true);
  is_enabled = false;
  gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);
  EXPECT_EQ(gps.IsEnabled(), false);
}

TEST(Gps, SetsParentLink) {
  // General description:
  // Verifies sets parent link for Gps.
  // Arrange: prepare context for `const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();`.
  const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();
  const auto& id = gps_json["id"];
  const auto& is_enabled = gps_json["enabled"];
  auto parent_link = gps_json["parent-link"];
  // Act: run `auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);`.
  auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(gps.GetParentLink(), std::string("ParentLink"));`.
  EXPECT_EQ(gps.GetParentLink(), std::string("ParentLink"));
  parent_link = std::string("NEW-PARENT-LINK-123");
  gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);
  EXPECT_EQ(gps.GetParentLink(), parent_link);
}

TEST(Gps, LoadsGps) {
  // General description:
  // Verifies loads gps for Gps.
  // Arrange: prepare context for `const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();`.
  const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();
  const auto& id = gps_json["id"];
  const auto& is_enabled = gps_json["enabled"];
  const auto& parent_link = gps_json["parent-link"];
  auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);
  // Act: run `projectairsim::Robot::LoadGps(gps, gps_json);`.
  projectairsim::Robot::LoadGps(gps, gps_json);
  // Assert: check result from `EXPECT_EQ(gps.IsLoaded(), true);`.
  EXPECT_EQ(gps.IsLoaded(), true);
}

TEST(Gps, SetsIsLoaded) {
  // General description:
  // Verifies sets is loaded for Gps.
  // Arrange: prepare context for `const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();`.
  const auto gps_json = projectairsim::Robot::GetBasicGpsConfig();
  const auto& id = gps_json["id"];
  const auto& is_enabled = gps_json["enabled"];
  const auto& parent_link = gps_json["parent-link"];
  // Act: run `auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);`.
  auto gps = projectairsim::Robot::MakeGps(id, is_enabled, parent_link);
  // Assert: check result from `EXPECT_EQ(gps.IsLoaded(), false);`.
  EXPECT_EQ(gps.IsLoaded(), false);
  projectairsim::Robot::LoadGps(gps, gps_json);
  EXPECT_EQ(gps.IsLoaded(), true);
}

TEST(Gps, MessageKeepsPositionPrecision) {
  // General description:
  // Verifies latitude and longitude survive the GPS message without being
  // rounded. A 32-bit float only resolves about 0.4 m at these coordinates.
  // Arrange: two positions 1 cm apart going north and east.
  const double latitude = 47.641468;
  const double longitude = -122.140165;
  const double centimeter = 1.0e-7;  // degrees, about 1 cm
  const projectairsim::GpsMessage gps_msg(
      0, 0, latitude + centimeter, longitude + centimeter, 122.0f, 0.1f, 0.1f,
      0, 3, projectairsim::Vector3::Zero(), 15);
  // Act: send the message through serialization, as clients receive it.
  projectairsim::GpsMessage received;
  received.Deserialize(gps_msg.Serialize());
  // Assert: both the message and its received copy keep the position.
  for (const auto& data : {gps_msg.getData(), received.getData()}) {
    EXPECT_NEAR(data["latitude"].get<double>(), latitude + centimeter, 1.0e-9);
    EXPECT_NEAR(data["longitude"].get<double>(), longitude + centimeter,
                1.0e-9);
  }
}

TEST(Gps, LoadsEphTimeConstant) {
  // General description:
  // Verifies the setting is read under the name that the robot config schema
  // and the sample configs use.
  // Arrange: a config with a time constant that differs from the default.
  auto config = projectairsim::Robot::GetBasicGpsConfig();
  config["eph-time-constant"] = 5.0;
  auto gps = projectairsim::Robot::MakeGps("Gps1", true, "ParentLink");
  // Act: load it.
  projectairsim::Robot::LoadGps(gps, config);
  // Assert: the setting is used.
  EXPECT_FLOAT_EQ(gps.GetGpsSettings().eph_time_constant, 5.0f);
}

TEST(Gps, IsPerfectByDefault) {
  // General description:
  // Verifies a GPS without error settings gives the exact position and velocity
  // in every physics step.
  // Arrange: a robot that flies along.
  GpsFlight flight(json::object());
  const Vector3 velocity(3.0f, -4.0f, 1.0f);
  for (int i = 1; i <= 100; ++i) {
    // Act: read the GPS after each step.
    const Vector3 position = velocity * (i * 0.003f);
    const json reading = flight.Read(i * kStep, position, velocity);
    // Assert: it is exact and new.
    EXPECT_LT((GpsFlight::Position(reading) - position).norm(), 1.0e-4);
    EXPECT_EQ(GpsFlight::Velocity(reading), velocity);
    EXPECT_EQ(reading["time_stamp"].get<TimeNano>(), i * kStep);
    EXPECT_EQ(reading["time_utc_millis"].get<TimeNano>(), i * 3);
  }
}

TEST(Gps, GivesFixesAtItsUpdateFrequency) {
  // General description:
  // Verifies new fixes come at the chosen rate, and that the last one is kept
  // in between.
  // Arrange: 10 fixes per second, on a robot that never stops. 100 ms is not a
  // whole number of physics steps.
  GpsFlight flight({{"update-frequency", 10}});
  std::set<TimeNano> times;
  std::set<double> latitudes;
  // Act: fly for 30 s, starting late as robots do that are added to a scene.
  const int start = 5000;
  for (int i = start; i < start + 10000; ++i) {
    const json reading =
        flight.Read(i * kStep, Vector3(i * 0.003f, 0.0f, 0.0f));
    times.insert(reading["time_stamp"].get<TimeNano>());
    latitudes.insert(reading["latitude"].get<double>());
  }
  // Assert: 300 fixes, the first one right away, evenly spread.
  EXPECT_EQ(times.size(), 300);
  EXPECT_EQ(latitudes.size(), 300);
  EXPECT_EQ(*times.begin(), start * kStep);
  for (auto next = std::next(times.begin()); next != times.end(); ++next) {
    EXPECT_NEAR(*next - *std::prev(next), 100000000, kStep);
  }
}

TEST(Gps, ReportsThePastWithLatency) {
  // General description:
  // Verifies a fix is from `update-latency` ago and says so.
  // Arrange: a robot that speeds up to the north, and a GPS that needs 120 ms.
  GpsFlight flight({{"update-latency", 0.12}});
  for (int i = 0; i <= 1000; ++i) {
    // Act: read the GPS after each step.
    const float time = i * 0.003f;
    const json reading =
        flight.Read(i * kStep, Vector3(time * time, 0.0f, 0.0f),
                    Vector3(2.0f * time, 0.0f, 0.0f));
    // Assert: position and velocity are both from 40 steps ago, or from the
    // start if that is less.
    const int measured = std::max(i - 40, 0);
    const float then = measured * 0.003f;
    EXPECT_NEAR(GpsFlight::Position(reading).x(), then * then, 1.0e-4);
    EXPECT_NEAR(GpsFlight::Velocity(reading).x(), 2.0f * then, 1.0e-4);
    EXPECT_EQ(reading["time_stamp"].get<TimeNano>(), i * kStep);
    EXPECT_EQ(reading["time_utc_millis"].get<TimeNano>(), measured * 3);
  }
}

TEST(Gps, AddsNoise) {
  // General description:
  // Verifies each fix has new random errors of the chosen sizes.
  // Arrange: a robot that stands still.
  GpsFlight flight({{"horizontal-noise-sigma", 0.5},
                    {"vertical-noise-sigma", 2.0},
                    {"velocity-noise-sigma", 0.1}});
  // Act: read many fixes.
  std::vector<Vector3> positions, velocities, changes;
  for (int i = 0; i < 20000; ++i) {
    const json reading = flight.Read(i * kStep);
    positions.push_back(GpsFlight::Position(reading));
    velocities.push_back(GpsFlight::Velocity(reading));
    if (i > 0) changes.push_back(positions[i] - positions[i - 1]);
  }
  // Assert: the errors have their sizes and don't depend on the one before,
  // which makes the changes sqrt(2) times as large.
  const float root = std::sqrt(2.0f);
  EXPECT_TRUE(Size(positions).isApprox(Vector3(0.5f, 0.5f, 2.0f), 0.03f));
  EXPECT_TRUE(
      Size(changes).isApprox(root * Vector3(0.5f, 0.5f, 2.0f), 0.03f));
  EXPECT_TRUE(Size(velocities).isApprox(Vector3(0.1f, 0.1f, 0.1f), 0.03f));
}

TEST(Gps, Drifts) {
  // General description:
  // Verifies the slowly changing error starts at its full size, keeps it, and
  // changes over its time constant.
  // Arrange: many GPS sensors that only differ in their random numbers.
  std::vector<Vector3> first, soon, later, soon_change, later_change;
  for (int seed = 0; seed < 4000; ++seed) {
    GpsFlight flight({{"horizontal-drift-sigma", 2.0},
                      {"vertical-drift-sigma", 3.0},
                      {"horizontal-drift-time-constant", 900.0},
                      {"vertical-drift-time-constant", 400.0},
                      {"noise-seed", seed}});
    // Act: read them at the start, after a minute and after an hour.
    auto read = [&flight](TimeNano seconds, TimeNano passed) {
      return GpsFlight::Position(flight.Read(seconds * 1000000000,
                                             Vector3::Zero(), Vector3::Zero(),
                                             passed * 1000000000));
    };
    first.push_back(read(1, 1));
    soon.push_back(read(61, 60));
    later.push_back(read(3661, 3600));
    soon_change.push_back(soon.back() - first.back());
    later_change.push_back(later.back() - first.back());
  }
  // Assert: the size of the error is always the same.
  const Vector3 sigma(2.0f, 2.0f, 3.0f);
  EXPECT_TRUE(Size(first).isApprox(sigma, 0.03f));
  EXPECT_TRUE(Size(soon).isApprox(sigma, 0.03f));
  EXPECT_TRUE(Size(later).isApprox(sigma, 0.03f));
  // Assert: it changes a little in a minute and is forgotten after an hour.
  auto change = [&sigma](double seconds) -> Vector3 {
    const double level = std::sqrt(2.0 * (1.0 - std::exp(-seconds / 900.0)));
    const double down = std::sqrt(2.0 * (1.0 - std::exp(-seconds / 400.0)));
    return sigma.cwiseProduct(Vector3(level, level, down));
  };
  EXPECT_TRUE(Size(soon_change).isApprox(change(60.0), 0.03f));
  EXPECT_TRUE(Size(later_change).isApprox(change(3600.0), 0.03f));
}

TEST(Gps, RepeatsItsErrorsForTheSameSeed) {
  // General description:
  // Verifies runs can be repeated, and that other seeds and other sensors get
  // other errors.
  // Arrange: a GPS with every kind of error.
  auto errors = [](int seed, const std::string& id, bool restart) {
    GpsFlight flight({{"horizontal-noise-sigma", 0.5},
                      {"vertical-noise-sigma", 0.5},
                      {"horizontal-drift-sigma", 2.0},
                      {"vertical-drift-sigma", 3.0},
                      {"noise-seed", seed}},
                     id);
    if (restart) {
      for (int i = 0; i < 7; ++i) flight.Read(i * kStep);
      flight.Restart();
    }
    // Act: read a few fixes.
    std::vector<double> values;
    for (int i = 0; i < 10; ++i) {
      const Vector3 error = GpsFlight::Position(flight.Read(i * kStep));
      values.insert(values.end(), {error.x(), error.y(), error.z()});
    }
    return values;
  };
  // Assert: only the same seed and sensor give the same errors.
  EXPECT_EQ(errors(1, "Gps1", false), errors(1, "Gps1", false));
  EXPECT_EQ(errors(1, "Gps1", false), errors(1, "Gps1", true));
  EXPECT_NE(errors(1, "Gps1", false), errors(2, "Gps1", false));
  EXPECT_NE(errors(1, "Gps1", false), errors(1, "Gps2", false));
}

TEST(Gps, RejectsImpossibleSettings) {
  // General description:
  // Verifies settings that make no sense are reported instead of flown.
  auto gps = projectairsim::Robot::MakeGps("Gps1", true, "ParentLink");
  // Arrange: one wrong value at a time.
  for (const auto& wrong :
       {json{{"update-frequency", -1}}, json{{"update-latency", -0.1}},
        json{{"horizontal-noise-sigma", -1.0}},
        json{{"vertical-noise-sigma", -1.0}},
        json{{"velocity-noise-sigma", -1.0}},
        json{{"horizontal-drift-sigma", -1.0}},
        json{{"vertical-drift-sigma", -1.0}},
        json{{"horizontal-drift-time-constant", 0.0}},
        json{{"vertical-drift-time-constant", -5.0}}}) {
    json config = projectairsim::Robot::GetBasicGpsConfig();
    config.update(wrong);
    // Act and assert: loading fails.
    EXPECT_THROW(projectairsim::Robot::LoadGps(gps, config),
                 projectairsim::Error)
        << wrong;
  }
}

namespace {

// Counts how often something looks at it
class Counter : public projectairsim::RayTarget {
 public:
  void Prepare(const Eigen::AlignedBox3d& /*region*/) override { ++looks; }
  void Find(const projectairsim::Ray& /*ray*/,
            const projectairsim::HiddenThings& /*hidden*/,
            projectairsim::RayHit* /*hit*/) const override {}

  int looks = 0;
};

// A GPS that hears no satellites through walls and roofs
class GpsNearHouses : public testing::Test {
 protected:
  // Two opposite corners (NED, m)
  void AddBox(const Eigen::Vector3d& low, const Eigen::Vector3d& high,
              const std::string& name = "House") {
    surroundings_.Add(std::make_shared<projectairsim::Box>(
        surroundings_.GetThings().Add(name), low, high));
  }

  // Everything that is south of 10 m north has an open sky, or nearly
  void AddRoof() { AddBox({10, -90, -5}, {190, 90, -5.2}); }

  // What the GPS says after some seconds at this place
  json Wait(GpsFlight* flight, double seconds, const Vector3& place) {
    const TimeNano end = time_ + std::llround(seconds * 1e9);
    json reading;
    while (time_ < end) {
      time_ += kStep;
      reading = flight->Read(time_, place);
    }
    return reading;
  }

  const json kSettings = {
      {"needs-open-sky", true}, {"eph-final", 0.7}, {"epv-final", 1.1}};
  const Vector3 kOutside{-100, 0, -2}, kInside{100, 0, -2};
  projectairsim::Surroundings surroundings_;
  TimeNano time_ = 0;
};

TEST_F(GpsNearHouses, HasAnOpenSkyByDefault) {
  AddRoof();
  GpsFlight flight(json::object());
  EXPECT_FALSE(flight.LooksAround());
  EXPECT_TRUE(GpsFlight(kSettings).LooksAround());
  flight.LookAt(&surroundings_);
  const json reading = Wait(&flight, 5, kInside);
  EXPECT_EQ(reading["fix_type"], 3);
  EXPECT_EQ(reading["satellites_used"], 15);
  EXPECT_LT((GpsFlight::Position(reading) - kInside).norm(), 0.01);
}

TEST_F(GpsNearHouses, LosesItsPositionUnderARoof) {
  AddRoof();
  GpsFlight flight(kSettings);
  flight.LookAt(&surroundings_);
  json reading = Wait(&flight, 5, kOutside);
  EXPECT_EQ(reading["fix_type"], 3);
  EXPECT_GT(reading["satellites_used"], 20);

  // It goes on to tell where it was
  const Vector3 last = GpsFlight::Position(Wait(&flight, 1, kInside));
  reading = Wait(&flight, 5, kInside + Vector3(0, 30, 0));
  EXPECT_EQ(reading["fix_type"], 0);
  EXPECT_EQ(reading["satellites_used"], 0);
  EXPECT_GT(reading["eph"], 90);
  EXPECT_GT(reading["epv"], 90);
  EXPECT_EQ(GpsFlight::Position(reading), last);
  EXPECT_NEAR(reading["time_utc_millis"].get<double>(), time_ * 1e-6, 1);

  // Outside again, it takes about 3 s until the position is good enough
  const Vector3 elsewhere = kOutside + Vector3(0, 20, 0);
  EXPECT_EQ(Wait(&flight, 2, elsewhere)["fix_type"], 0);
  reading = Wait(&flight, 2, elsewhere);
  EXPECT_EQ(reading["fix_type"], 3);
  EXPECT_LT((GpsFlight::Position(reading) - elsewhere).norm(), 0.01);
}

TEST_F(GpsNearHouses, TellsWhereItWasSwitchedOn) {
  AddRoof();
  GpsFlight flight(kSettings);
  flight.LookAt(&surroundings_);
  Wait(&flight, 1, kInside);
  const json reading = Wait(&flight, 5, kInside + Vector3(3, 4, 0));
  EXPECT_EQ(reading["fix_type"], 0);
  EXPECT_LT((GpsFlight::Position(reading) - kInside).norm(), 0.01);
}

// All its errors grow in the same way as the numbers that it tells
TEST_F(GpsNearHouses, IsLessExactBesideAWall) {
  AddBox({2, -60, 0}, {12, 60, -10});
  json settings = kSettings;
  settings.update({{"horizontal-noise-sigma", 0.5},
                   {"vertical-noise-sigma", 0.5},
                   {"velocity-noise-sigma", 0.5},
                   {"horizontal-drift-sigma", 2.0},
                   {"vertical-drift-sigma", 2.0}});
  // They have the same random numbers
  GpsFlight beside_wall(settings), in_open(settings);
  projectairsim::Surroundings nothing;
  beside_wall.LookAt(&surroundings_);
  in_open.LookAt(&nothing);
  const Vector3 place(0, 0, -2);
  Wait(&beside_wall, 10, place);
  time_ = 0;
  Wait(&in_open, 10, place);

  std::vector<Vector3> here, there, speeds_here, speeds_there;
  json walled, open;
  for (int i = 0; i < 1000; ++i) {
    time_ += kStep;
    walled = beside_wall.Read(time_, place);
    open = in_open.Read(time_, place);
    here.push_back(GpsFlight::Position(walled) - place);
    there.push_back(GpsFlight::Position(open) - place);
    speeds_here.push_back(GpsFlight::Velocity(walled));
    speeds_there.push_back(GpsFlight::Velocity(open));
  }
  const auto get_mean = [](const std::vector<Vector3>& values) -> Vector3 {
    Vector3 sum = Vector3::Zero();
    for (const Vector3& value : values) sum += value;
    return sum / static_cast<float>(values.size());
  };
  const auto get_stretch = [&](std::vector<Vector3> larger,
                               std::vector<Vector3> smaller) -> Vector3 {
    const Vector3 larger_mean = get_mean(larger);
    const Vector3 smaller_mean = get_mean(smaller);
    for (Vector3& value : larger) value -= larger_mean;
    for (Vector3& value : smaller) value -= smaller_mean;
    return Size(larger).cwiseQuotient(Size(smaller));
  };
  const Vector3 stretch = get_stretch(here, there);
  // It only hears satellites in the south, or high up
  EXPECT_GT(stretch.x(), 1.8f);
  EXPECT_LT(stretch.x(), 3.5f);
  EXPECT_GT(stretch.y(), 1.1f);
  EXPECT_LT(stretch.y(), stretch.x());
  EXPECT_GT(stretch.z(), 1.1f);
  EXPECT_LT(stretch.z(), stretch.x());
  EXPECT_LT((get_stretch(speeds_here, speeds_there) - stretch).norm(), 0.02f);
  EXPECT_LT(walled["satellites_used"], open["satellites_used"]);
  EXPECT_NEAR(walled["eph"].get<float>() / open["eph"].get<float>(),
              std::sqrt(stretch.head<2>().squaredNorm() / 2), 0.02);
  EXPECT_NEAR(walled["epv"].get<float>() / open["epv"].get<float>(),
              stretch.z(), 0.02);
  // The rest comes from echoes. The drift is stretched, too.
  const Vector3 echo = get_mean(here) - stretch.cwiseProduct(get_mean(there));
  EXPECT_GT(echo.norm(), 0.05f);
  EXPECT_LT(echo.norm(), 3.0f);
}

TEST_F(GpsNearHouses, NeedsAMomentToNoticeAWall) {
  AddBox({2, -60, 0}, {12, 60, -10});
  GpsFlight flight(kSettings);
  flight.LookAt(&surroundings_);
  const Vector3 beside_wall(0, 0, -2);
  const float before = Wait(&flight, 10, kOutside)["eph"];
  const float soon = Wait(&flight, 1, beside_wall)["eph"];
  const float later = Wait(&flight, 9, beside_wall)["eph"];
  EXPECT_NEAR((soon - before) / (later - before), 1 - std::exp(-1), 0.08);
}

// Before that it told no position, so there is nothing to smooth
TEST_F(GpsNearHouses, KnowsAWallAtOnceWhenItFindsItsPosition) {
  AddRoof();
  AddBox({2, -60, 0}, {12, 60, -10});
  projectairsim::Surroundings no_wall;
  no_wall.Add(std::make_shared<projectairsim::Box>(
      no_wall.GetThings().Add("Roof"), Eigen::Vector3d(10, -90, -5),
      Eigen::Vector3d(190, 90, -5.2)));
  for (const double seconds_inside : {0.0, 5.0}) {
    GpsFlight walled(kSettings), open(kSettings);
    walled.LookAt(&surroundings_);
    open.LookAt(&no_wall);
    time_ = 0;
    // How many times less exact it is because of the wall
    const auto compare = [&](double seconds, const Vector3& place) -> double {
      const TimeNano start = time_;
      const float with_wall = Wait(&walled, seconds, place)["eph"];
      time_ = start;
      const float without = Wait(&open, seconds, place)["eph"];
      return with_wall / without;
    };
    if (seconds_inside > 0) compare(seconds_inside, kInside);
    const Vector3 beside_wall(0, 0, -2);
    const double at_once = compare(0.15, beside_wall);
    EXPECT_GT(at_once, 1.5) << seconds_inside;
    EXPECT_NEAR(at_once, compare(10, beside_wall), 0.02) << seconds_inside;
  }
}

TEST_F(GpsNearHouses, HearsWhatThereWasWhenItMeasured) {
  AddRoof();
  json settings = kSettings;
  settings["update-latency"] = 1.0;
  GpsFlight flight(settings);
  flight.LookAt(&surroundings_);
  Wait(&flight, 5, kOutside);
  EXPECT_GT(Wait(&flight, 0.9, kInside)["satellites_used"], 20);
  EXPECT_EQ(Wait(&flight, 0.3, kInside)["satellites_used"], 0);
}

TEST_F(GpsNearHouses, KeepsItsRandomErrors) {
  AddRoof();
  json settings = kSettings;
  settings.update({{"horizontal-noise-sigma", 0.5},
                   {"horizontal-drift-sigma", 2.0},
                   {"horizontal-drift-time-constant", 5.0},
                   {"velocity-noise-sigma", 0.5}});
  std::vector<json> readings;
  for (const Vector3& place : {kInside, kOutside}) {
    GpsFlight flight(settings);
    flight.LookAt(&surroundings_);
    time_ = 0;
    Wait(&flight, 5, kOutside);
    Wait(&flight, 5, place);
    readings.push_back(Wait(&flight, 1, kOutside));
  }
  for (const char* key : {"latitude", "longitude", "altitude", "velocity"})
    EXPECT_EQ(readings[0][key], readings[1][key]) << key;
}

TEST_F(GpsNearHouses, HasOtherSatellitesWithAnotherSeed) {
  AddBox({2, -60, 0}, {12, 60, -10});
  const auto get_eph = [this](int seed, const std::string& id) -> float {
    json settings = kSettings;
    settings["noise-seed"] = seed;
    GpsFlight flight(settings, id);
    flight.LookAt(&surroundings_);
    time_ = 0;
    return Wait(&flight, 10, {0, 0, -2})["eph"];
  };
  const float eph = get_eph(1, "Gps1");
  EXPECT_EQ(get_eph(1, "Gps2"), eph);
  EXPECT_GT(std::abs(get_eph(2, "Gps1") - eph), 0.01f);
}

TEST_F(GpsNearHouses, IsNotBlockedByItsOwnRobot) {
  AddBox({-101, -1, -2.6}, {-99, 1, -2.5}, "Drone");
  GpsFlight flight(kSettings);
  flight.LookAt(&surroundings_);
  EXPECT_GT(Wait(&flight, 1, kOutside)["satellites_used"], 20);
  // Below this one, it only hears those that are low
  AddBox({-101, -1, -2.6}, {-99, 1, -2.5}, "Other drone");
  const int number = Wait(&flight, 1, kOutside)["satellites_used"];
  EXPECT_GT(number, 4);
  EXPECT_LT(number, 14);
}

TEST_F(GpsNearHouses, IsNotBlockedByHiddenObjects) {
  AddBox({-101, -1, -2.6}, {-99, 1, -2.5}, "Drone");
  AddBox({-200, -90, -5.2}, {0, 90, -5}, "Roof_1");
  json settings = kSettings;
  for (const bool is_hidden : {false, true}) {
    if (is_hidden) settings["hidden-objects"] = {"Tent*", "Roof*"};
    GpsFlight flight(settings);
    flight.LookAt(&surroundings_);
    const int number = Wait(&flight, 5, kOutside)["satellites_used"];
    EXPECT_EQ(number > 20, is_hidden) << number;
  }
}

TEST_F(GpsNearHouses, LooksTenTimesPerSecond) {
  const auto counter = std::make_shared<Counter>();
  surroundings_.Add(counter);
  GpsFlight flight(kSettings);
  flight.LookAt(&surroundings_);
  flight.Read(kStep);
  const int first = counter->looks;
  EXPECT_GT(first, 0);
  time_ = kStep;
  Wait(&flight, 10, Vector3::Zero());
  EXPECT_NEAR(counter->looks / first, 100, 3);
}

TEST_F(GpsNearHouses, ComplainsOnceIfItCannotLookAround) {
  projectairsim::Robot::complaints = 0;
  GpsFlight flight(kSettings);
  const json reading = Wait(&flight, 5, kInside);
  EXPECT_EQ(reading["fix_type"], 3);
  EXPECT_EQ(reading["satellites_used"], 15);
  EXPECT_EQ(projectairsim::Robot::complaints, 1);
}

}  // namespace
