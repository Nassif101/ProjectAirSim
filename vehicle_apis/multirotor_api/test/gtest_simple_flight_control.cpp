// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "flown_quad.hpp"
#include "gtest/gtest.h"

using Vector3 = FlownQuad::Vector3;

namespace {
constexpr float kDegrees = 3.14159265f / 180.0f;
}

class SimpleFlightHeading : public ::testing::TestWithParam<int> {};

// Which way is north depends on where the drone faces. Facing east, it takes a
// lean to the left.
TEST_P(SimpleFlightHeading, FliesToAPositionAndStaysThere) {
  FlownQuad quad(GetParam() * kDegrees);
  const Vector3 goal(3, 2, -20);
  quad.AskForPosition(goal);
  quad.Fly(20);
  EXPECT_LT((quad.Position() - goal).norm(), 0.1f)
      << "is at " << quad.Position().transpose();
}

INSTANTIATE_TEST_SUITE_P(Degrees, SimpleFlightHeading,
                         ::testing::Values(0, 45, 90, 135, 180, -90));

// ---------------------------------------------------------------------------
// When no more commands arrive, the drone hovers for safety

// The parameter tells how many seconds ago the last command was
class SimpleFlightDisarm : public ::testing::TestWithParam<float> {};

TEST_P(SimpleFlightDisarm, KeepsTheRotorsOff) {
  FlownQuad quad;
  quad.AskForVelocity({5, 0, 0});
  quad.Fly(5);
  quad.FlyAlone(GetParam());
  std::string message;
  EXPECT_TRUE(quad.Api().Disarm(message));
  quad.FlyAlone(1);
  EXPECT_LT(quad.Throttle(), 0.01f);
  // Arming alone does not make it fly either
  EXPECT_TRUE(quad.Api().Arm(message));
  quad.FlyAlone(1);
  EXPECT_LE(quad.Throttle(), simple_flight::Params::MinArmedThrottle());
}

INSTANTIATE_TEST_SUITE_P(Seconds, SimpleFlightDisarm,
                         ::testing::Values(0.0f, 0.03f, 0.2f));

// Simple Flight also flies without arm()
TEST(SimpleFlightHover, LeansAlthoughItIsNotArmed) {
  FlownQuad quad;
  std::string message;
  EXPECT_TRUE(quad.Api().Disarm(message));
  quad.AskForVelocity({5, 0, 0});
  quad.Fly(5);
  EXPECT_GT(quad.Velocity().x(), 3);
}

TEST(SimpleFlightHover, GoesOnWhenApiControlIsRequestedAgain) {
  FlownQuad quad;
  quad.AskForPosition(quad.Position());
  quad.Fly(5);
  quad.FlyAlone(1);
  std::string message;
  EXPECT_TRUE(quad.Api().RequestApiControl(message));
  quad.FlyAlone(3);
  EXPECT_NEAR(quad.Position().z(), -20, 0.1f);
}

// ---------------------------------------------------------------------------
// Precise control

TEST(SimpleFlightPrecise, IsOffUnlessAskedFor) {
  EXPECT_FALSE(simple_flight::Params().precise_control);
}

class SimpleFlightPreciseWind : public ::testing::TestWithParam<Vector3> {};

class PreciseQuad : public FlownQuad {
 public:
  // Starts out hovering in the wind. `turning_power` is how fast it can start
  // to turn (rad/s^2 at full power).
  explicit PreciseQuad(const Vector3& wind_now = Vector3::Zero(),
                       float heading = 0.0f, float turning_power = kSample)
      : FlownQuad(heading, Settings(turning_power)) {
    wind = wind_now;
    turning = turning_power / kSample;
    AskForPosition(kStart);
    Fly(15);
  }

  float Off(const Vector3& goal) const { return (Position() - goal).norm(); }

  bool IsLanded() { return Api().GetLandedState(); }

  // Goes down 1 m at 1 m/s and stands on the ground for 2 s
  void Land() {
    ground = Position().z() + 1;
    AskForVelocity({0, 0, 1});
    Fly(3);
  }

  // As set_pose() does it
  void Put(const Vector3& where, float heading) {
    state = microsoft::projectairsim::Kinematics();
    state.pose.position = where;
    state.pose.orientation =
        microsoft::projectairsim::TransformUtils::ToQuaternion(0, 0, heading);
  }

  static simple_flight::Params Settings(float turning_power = kSample,
                                        float throttle = kHover) {
    simple_flight::Params settings;
    settings.UsePreciseControl(turning_power, throttle);
    return settings;
  }

  inline static const Vector3 kStart = Vector3(0, 0, -20);
  static constexpr float kSample = 7.0f;  // rad/s^2, the sample drone
  static constexpr float kHover = kMass * kGravity / (4 * kMaxThrust);
};

TEST_P(SimpleFlightPreciseWind, HoldsItsPlace) {
  PreciseQuad quad(GetParam());
  EXPECT_LT(quad.Off(PreciseQuad::kStart), 0.02f)
      << quad.Position().transpose();
}

TEST_P(SimpleFlightPreciseWind, ReachesTheSpeedItIsAskedFor) {
  PreciseQuad quad(GetParam(), 0.5f);
  quad.AskForVelocity({5, 0, 0});
  quad.Fly(4);
  float worst = 0;
  quad.Fly(6, [&] {
    worst = std::max(worst, (quad.Velocity() - Vector3(5, 0, 0)).norm());
  });
  EXPECT_LT(worst, 0.25f) << quad.Velocity().transpose();
  EXPECT_LT((quad.Velocity() - Vector3(5, 0, 0)).norm(), 0.02f);
}

TEST_P(SimpleFlightPreciseWind, KeepsItsHeightWhileItLeans) {
  PreciseQuad quad(GetParam());
  float worst = 0;
  quad.AskForVelocity({5, 0, 0});
  quad.Fly(
      6, [&] { worst = std::max(worst, std::abs(quad.Position().z() + 20)); });
  quad.AskForVelocity({0, 0, 0});
  quad.Fly(
      6, [&] { worst = std::max(worst, std::abs(quad.Position().z() + 20)); });
  EXPECT_LT(worst, 0.02f);
}

INSTANTIATE_TEST_SUITE_P(Wind, SimpleFlightPreciseWind,
                         ::testing::Values(Vector3(0, 0, 0), Vector3(-5, 0, 0),
                                           Vector3(5, 0, 0), Vector3(0, 8, 0)));

TEST(SimpleFlightPrecise, StaysInPlaceWhileItTurnsInWind) {
  PreciseQuad quad({0, 8, 0});
  quad.AskForPosition(PreciseQuad::kStart, 1.0f);
  float worst = 0;
  quad.Fly(7, [&] { worst = std::max(worst, quad.Off(PreciseQuad::kStart)); });
  EXPECT_LT(worst, 0.1f);
}

// The rotors have little power to spare for turning
TEST(SimpleFlightPrecise, KeepsItsHeightWhenAskedToTurnTooFast) {
  PreciseQuad quad;
  quad.AskForPosition(PreciseQuad::kStart, 10.0f);
  float worst = 0;
  quad.Fly(3, [&] { worst = std::max(worst, quad.Off(PreciseQuad::kStart)); });
  EXPECT_LT(worst, 0.1f);
  EXPECT_GT(quad.state.twist.angular.z(), 3.0f) << "should turn all the same";
}

struct OtherDrone {
  const char* name;
  float turning_power;  // rad/s^2
  float throttle;       // that it needs to hover
};

class SimpleFlightPreciseTurn : public ::testing::TestWithParam<OtherDrone> {};

TEST_P(SimpleFlightPreciseTurn, EndsAtTheHeadingWithoutSwingingPastIt) {
  const OtherDrone& drone = GetParam();
  FlownQuad quad(0, PreciseQuad::Settings(drone.turning_power, drone.throttle));
  quad.strength = PreciseQuad::kHover / drone.throttle;
  quad.turning = drone.turning_power / PreciseQuad::kSample / quad.strength;
  quad.AskForVelocityAndHeading({5, 0, 0}, 135 * kDegrees);
  float furthest = 0, too_low = 0;
  quad.Fly(8, [&] {
    furthest = std::max(furthest, quad.Heading());
    too_low = std::max(too_low, std::abs(quad.Position().z() + 20));
  });
  EXPECT_NEAR(quad.Heading() / kDegrees, 135, 0.5f);
  EXPECT_LT(furthest / kDegrees, 136.0f);
  EXPECT_LT(too_low, 0.1f);
}

INSTANTIATE_TEST_SUITE_P(
    Drones, SimpleFlightPreciseTurn,
    ::testing::Values(OtherDrone{"SampleHexarotor", 1.5f, 0.52f},
                      OtherDrone{"SampleQuadrotor", 7, PreciseQuad::kHover},
                      OtherDrone{"Matrice100", 16, 0.6f},
                      OtherDrone{"StrongButSlowToTurn", 2, 0.2f}),
    [](const auto& test) { return test.param.name; });

TEST(SimpleFlightPrecise, RemembersTheWindWhenTheKindOfGoalChanges) {
  PreciseQuad quad({0, 8, 0});
  quad.AskForVelocity({0, 0, 0});
  quad.Fly(5);
  const Vector3 here = quad.Position();
  float worst = 0;
  quad.AskForPosition(here);
  quad.Fly(5, [&] { worst = std::max(worst, quad.Off(here)); });
  EXPECT_LT(worst, 0.02f);
}

TEST(SimpleFlightPrecise, DoesNotSaveUpPushWhileItIsStuck) {
  PreciseQuad quad;
  quad.held = true;
  quad.AskForVelocity({3, 0, 0});
  quad.Fly(10);
  quad.held = false;
  float fastest = 0;
  quad.Fly(10, [&] { fastest = std::max(fastest, quad.Velocity().x()); });
  EXPECT_LT(fastest, 3.3f);
}

TEST(SimpleFlightPrecise, LimitsTheWholeLeanInADiagonalStart) {
  PreciseQuad quad;
  quad.AskForVelocity({6, 6, 0});
  float lean = 0, worst = 0;
  quad.Fly(5, [&] {
    lean = std::max(lean, quad.Lean());
    worst = std::max(worst, std::abs(quad.Position().z() + 20));
  });
  EXPECT_LT(lean / kDegrees, 34.0f);  // 32.7 is the setting for each axis
  EXPECT_LT(worst, 0.1f);
}

TEST(SimpleFlightPrecise, ReactsAsReadilyIfItMayLeanLess) {
  const auto get_lean = [](unsigned int axis, float limit) {
    simple_flight::Params settings;
    if (limit > 0) settings.angle_level_pid.max_limit[axis] = limit;
    settings.UsePreciseControl(PreciseQuad::kSample, PreciseQuad::kHover);
    FlownQuad quad(0, settings);
    quad.AskForPosition(quad.Position());
    quad.Fly(5);
    // It rolls to fly sideways and pitches to fly forward
    quad.AskForVelocity(axis == 0 ? Vector3(0, 0.5f, 0) : Vector3(0.5f, 0, 0));
    float lean = 0;
    quad.Fly(1, [&] { lean = std::max(lean, quad.Lean()); });
    return lean;
  };
  for (const unsigned int axis : {0, 1}) {
    const float usual = get_lean(axis, 0);
    for (const float limit : {0.3f, 0.8f})
      EXPECT_NEAR(get_lean(axis, limit), usual, 0.02f * usual);
  }
}

TEST(SimpleFlightPrecise, StaysAtTheLastGoalWhenLeftAlone) {
  PreciseQuad quad({0, 8, 0});
  const Vector3 goal(0.4f, 0, -20.3f);
  quad.AskForPosition(goal);
  quad.FlyAlone(10);
  EXPECT_LT(quad.Off(goal), 0.02f) << quad.Position().transpose();
}

TEST(SimpleFlightPrecise, BrakesAndStaysThereWhenLeftAlone) {
  PreciseQuad quad({0, 8, 0});
  quad.AskForVelocity({5, 0, 0});
  quad.Fly(5);
  float furthest = 0;
  quad.FlyAlone(8, [&] { furthest = std::max(furthest, quad.Position().x()); });
  EXPECT_LT(furthest - quad.Position().x(), 0.2f) << "flew back";
  const Vector3 here = quad.Position();
  quad.wind = Vector3(8, 0, 0);
  quad.FlyAlone(10);
  EXPECT_LT(quad.Off(here), 0.05f) << "does not come back after a gust";
  EXPECT_LT(std::abs(quad.Position().z() + 20), 0.1f);
}

TEST(SimpleFlightPrecise, KeepsItsHeadingWhenLeftAlone) {
  PreciseQuad quad;
  quad.AskForVelocity({0, 0, 0}, 1.0f);
  quad.Fly(1);
  float furthest = 0;
  quad.FlyAlone(8, [&] { furthest = std::max(furthest, quad.Heading()); });
  const float kept = quad.Heading();
  EXPECT_NEAR(kept, furthest, 0.03f) << "turned back";
  quad.state.twist.angular.z() = 1.0f;  // a push
  quad.FlyAlone(8);
  EXPECT_NEAR(quad.Heading(), kept, 0.01f);
}

// "Turn at 0 rad/s" means to keep the heading
TEST(SimpleFlightPrecise, TurnsBackAfterAGust) {
  PreciseQuad quad({0, 0, 0}, 0.5f);
  quad.AskForVelocity({3, 0, 0});
  quad.Fly(1);
  quad.state.twist.angular.z() = 1.0f;
  quad.Fly(5);
  EXPECT_NEAR(quad.Heading(), 0.5f, 0.01f);
}

TEST(SimpleFlightPrecise, StopsTurningBeforeItKeepsItsHeading) {
  PreciseQuad quad;
  quad.AskForVelocity({0, 0, 0}, 1.0f);
  quad.Fly(2);
  float furthest = 0;
  quad.AskForVelocity({0, 0, 0});
  quad.Fly(5, [&] { furthest = std::max(furthest, quad.Heading()); });
  EXPECT_NEAR(quad.Heading(), furthest, 0.03f) << "turned back";
}

TEST(SimpleFlightPrecise, FinishesTheLastBitOfATurnWhenLeftAlone) {
  PreciseQuad quad;
  quad.AskForVelocityAndHeading({0, 0, 0}, 0.2f);
  quad.FlyAlone(8);
  EXPECT_NEAR(quad.Heading(), 0.2f, 0.01f);
}

// As after cancel_last_task()
TEST(SimpleFlightPrecise, StopsTurningIfItIsFarFromTheHeading) {
  PreciseQuad quad;
  quad.AskForVelocityAndHeading({0, 0, 0}, 3);
  quad.Fly(1);
  const float at_first = quad.Heading();
  float furthest = 0;
  quad.FlyAlone(8, [&] { furthest = std::max(furthest, quad.Heading()); });
  EXPECT_LT(quad.Heading(), at_first + 1.3f);
  EXPECT_NEAR(quad.Heading(), furthest, 0.03f) << "turned back";
}

TEST(SimpleFlightPrecise, StopsClimbingIfItIsFarFromTheHeight) {
  PreciseQuad quad;
  quad.AskForPosition({0, 0, -50});
  quad.Fly(2);
  const float at_first = quad.Position().z();
  quad.FlyAlone(8);
  EXPECT_GT(quad.Position().z(), at_first - 3);
  EXPECT_LT(quad.Velocity().norm(), 0.01f);
}

// Then it is close to the goal in one direction, but not in the other
TEST(SimpleFlightPrecise, StopsOnItsWayWhicheverWayItFaces) {
  for (const float heading : {0.0f, 0.8f, -2.0f}) {
    for (const Vector3& goal : {Vector3(30, 0.5f, -20), Vector3(0, -30, -20)}) {
      PreciseQuad quad({0, 0, 0}, heading);
      quad.AskForPosition(goal);
      quad.Fly(2);
      const Vector3 at_first = quad.Position();
      quad.FlyAlone(15);
      EXPECT_LT(quad.Off(at_first), 6) << heading << ", " << goal.transpose();
      EXPECT_LT(quad.Velocity().norm(), 0.01f);
    }
  }
}

// Simple Flight also flies without arm()
TEST(SimpleFlightPrecise, StopsWhenLeftAloneEvenIfItIsNotArmed) {
  PreciseQuad quad;
  std::string message;
  EXPECT_TRUE(quad.Api().Disarm(message));
  quad.AskForVelocity({5, 0, 0});
  quad.Fly(5);
  EXPECT_NEAR(quad.Velocity().x(), 5, 0.1f);
  quad.FlyAlone(8);
  EXPECT_LT(quad.Velocity().norm(), 0.01f);
  quad.Land();
  quad.FlyAlone(1);
  EXPECT_EQ(quad.Throttle(), 0) << "is not armed";
  quad.Put({0, 0, -50}, 0);
  quad.FlyAlone(1);
  EXPECT_EQ(quad.Throttle(), 0) << "is not armed";
}

TEST(SimpleFlightPrecise, StaysOffAfterADisarmInTheAir) {
  PreciseQuad quad;
  quad.AskForVelocity({0, 0, -1});
  quad.Fly(5);
  quad.FlyAlone(0.2f);
  std::string message;
  EXPECT_TRUE(quad.Api().Disarm(message));
  float throttle = 0;
  bool was_landed = false;
  quad.FlyAlone(1, [&] {
    throttle = std::max(throttle, quad.Throttle());
    was_landed |= quad.IsLanded();
  });
  EXPECT_EQ(throttle, 0);
  EXPECT_FALSE(was_landed) << "is still falling";
}

// ---------------------------------------------------------------------------
// Moved by hand

struct HandMove {
  const char* name;
  Vector3 where;
  float heading;
  bool was_flying_there;  // else it was going to a position
  float quiet;            // seconds since the last command
};

class SimpleFlightPreciseMoved : public ::testing::TestWithParam<HandMove> {};

TEST_P(SimpleFlightPreciseMoved, StaysWhereItWasPut) {
  const HandMove& to = GetParam();
  PreciseQuad quad;
  if (to.was_flying_there)
    quad.AskForVelocity({0, 0, 0});
  else
    quad.AskForPosition(PreciseQuad::kStart);
  quad.Fly(1);
  quad.FlyAlone(to.quiet);
  quad.Put(to.where, to.heading);
  quad.FlyAlone(10);
  EXPECT_LT(quad.Off(to.where), 0.05f) << quad.Position().transpose();
  EXPECT_NEAR(quad.Heading(), to.heading, 0.02f);
}

INSTANTIATE_TEST_SUITE_P(
    Places, SimpleFlightPreciseMoved,
    ::testing::Values(
        HandMove{"FarAway", {30, 0, -10}, 1, false, 1},
        HandMove{"RightAfterAPosition", {30, 0, -10}, 1, false, 0},
        HandMove{"RightAfterASpeed", {30, 0, -10}, 1, true, 0},
        HandMove{"OnlyTurned", {0, 0, -20}, 1, false, 1},
        HandMove{"OnlyTurnedRightAfterASpeed", {0, 0, -20}, 1, true, 0},
        HandMove{"Higher", {0, 0, -30}, 0, false, 1},
        HandMove{"HigherRightAfterAPosition", {30, 0, -30}, 1, false, 0},
        HandMove{"Close", {0.5f, 0, -20}, 0, false, 1},
        HandMove{"CloseRightAfterAPosition", {0.5f, 0, -20}, 0, false, 0}),
    [](const auto& test) { return test.param.name; });

TEST(SimpleFlightPrecise, TakesOffWithTheHeadingItWasPutIn) {
  PreciseQuad quad;
  quad.Land();
  std::string message;
  EXPECT_TRUE(quad.Api().Disarm(message));
  quad.FlyAlone(1);
  quad.Put(quad.Position(), 2);
  EXPECT_TRUE(quad.Api().Arm(message));
  quad.AskForVelocity({0, 0, -1});
  quad.Fly(5);
  EXPECT_NEAR(quad.Heading(), 2, 0.02f);
}

// As on a ship
TEST(SimpleFlightPrecise, TakesOffWithTheHeadingThatTheGroundTurnedItTo) {
  PreciseQuad quad;
  quad.AskForPosition(PreciseQuad::kStart);
  quad.Fly(1);
  quad.Land();
  float heading = quad.Heading();
  quad.FlyAlone(3, [&] {
    heading += 0.001f;
    quad.state.pose.orientation =
        microsoft::projectairsim::TransformUtils::ToQuaternion(0, 0, heading);
  });
  quad.AskForVelocity({0, 0, -1});
  quad.Fly(5);
  EXPECT_NEAR(quad.Heading(), heading, 0.02f);
}

// ---------------------------------------------------------------------------
// On the ground or not

TEST(SimpleFlightPrecise, StopsItsRotorsAfterLanding) {
  PreciseQuad quad({0, 8, 0});
  EXPECT_FALSE(quad.IsLanded());
  quad.Land();
  EXPECT_TRUE(quad.IsLanded());
  quad.FlyAlone(3);
  EXPECT_TRUE(quad.IsLanded());
  EXPECT_LE(quad.Throttle(), simple_flight::Params::MinArmedThrottle());
  // and it can take off again
  quad.AskForVelocity({0, 0, -1});
  quad.Fly(3);
  EXPECT_FALSE(quad.IsLanded());
  EXPECT_LT(quad.Position().z(), -21.0f);
}

// It can't lean on the ground, and trying to would take the power that it needs
// to lift off
TEST_P(SimpleFlightPreciseTurn, LiftsOffFirstIfAMoveStartsOnTheGround) {
  const OtherDrone& drone = GetParam();
  const std::function<void(FlownQuad&)> moves[] = {
      [](auto& quad) { quad.AskForPosition({20, 10, quad.ground - 10}); },
      [](auto& quad) { quad.AskForVelocity({4, 4, -1}); },
      [](auto& quad) { quad.AskForBodyVelocity({4, 4, -1}); }};
  for (const auto& move : moves) {
    // Less than half a second after the touchdown it does not know yet that it
    // stands on the ground
    for (const float time_on_ground : {3.0f, 0.1f}) {
      FlownQuad quad(
          0.8f, PreciseQuad::Settings(drone.turning_power, drone.throttle));
      quad.strength = PreciseQuad::kHover / drone.throttle;
      quad.turning = drone.turning_power / PreciseQuad::kSample / quad.strength;
      quad.wind = Vector3(0, 5, 0);
      quad.AskForPosition({0, 0, -20});
      quad.Fly(10);
      quad.ground = quad.Position().z() + 1;
      quad.AskForVelocity({0, 0, 1});
      while (quad.Position().z() < quad.ground) quad.Fly(0.003f);
      quad.Fly(time_on_ground);
      move(quad);
      quad.Fly(3);
      EXPECT_LT(quad.Position().z(), quad.ground - 1) << time_on_ground;
      EXPECT_GT(quad.Velocity().head<2>().norm(), 2) << time_on_ground;
    }
  }
}

TEST(SimpleFlightPrecise, LandsEvenIfTheCommandEndsRightAfterTheTouchdown) {
  PreciseQuad quad;
  quad.ground = -19;
  quad.AskForVelocity({0, 0, 1});
  while (quad.Position().z() < quad.ground) quad.Fly(0.003f);
  quad.FlyAlone(2);
  EXPECT_TRUE(quad.IsLanded());
  EXPECT_LE(quad.Throttle(), simple_flight::Params::MinArmedThrottle());
}

TEST(SimpleFlightPrecise, StaysLandedThoughItShakes) {
  PreciseQuad quad;
  quad.Land();
  bool was_flying = false;
  float shake = 0.05f;  // m/s
  quad.Fly(3, [&] {
    was_flying |= !quad.IsLanded();
    quad.state.twist.linear.z() = shake = -shake;
  });
  EXPECT_FALSE(was_flying);
}

TEST(SimpleFlightPrecise, DoesNotTakeADescentForALanding) {
  bool was_landed = false;
  // At 0.05 m/s it sinks more slowly than what counts as standing still. For
  // 5 m/s it goes to the lowest throttle first.
  for (const float speed : {0.05f, 0.3f, 5.0f}) {
    PreciseQuad quad;
    quad.AskForVelocity({0, 0, speed});
    quad.Fly(10, [&] { was_landed |= quad.IsLanded(); });
    EXPECT_FALSE(was_landed) << speed;
  }
  PreciseQuad quad;
  quad.params.velocity_pid.max_limit.Throttle() = 2;  // as MPC_Z_VEL_MAX does
  quad.AskForPosition({0, 0, -19});
  quad.Fly(20, [&] { was_landed |= quad.IsLanded(); });
  EXPECT_FALSE(was_landed);
}

// Rising air carries a third of its weight, so it needs little throttle
constexpr float kUpdraft =
    -0.33f * FlownQuad::kMass * FlownQuad::kGravity / FlownQuad::kDrag;

TEST(SimpleFlightPrecise, DoesNotTakeAnUpdraftForTheGround) {
  PreciseQuad quad;
  quad.wind.z() = kUpdraft;
  bool was_landed = false;
  const auto watch = [&] { was_landed |= quad.IsLanded(); };
  for (const Vector3& goal : {PreciseQuad::kStart, Vector3(0, 0, -19.99f)}) {
    quad.AskForPosition(goal);
    quad.Fly(15, watch);
    EXPECT_LT(quad.Off(goal), 0.02f) << quad.Position().transpose();
  }
  quad.FlyAlone(5, watch);
  EXPECT_LT(quad.Off({0, 0, -19.99f}), 0.02f) << quad.Position().transpose();
  // Now it sinks more slowly than what counts as standing still
  quad.AskForVelocity({0, 0, 0.05f});
  quad.Fly(10, watch);
  EXPECT_FALSE(was_landed);
}

TEST(SimpleFlightPrecise, LandsInAnUpdraft) {
  PreciseQuad quad({0, 0, kUpdraft});
  quad.Land();
  EXPECT_TRUE(quad.IsLanded());
}

TEST(SimpleFlightPrecise, KnowsThatItFliesThoughItNeedsLittleThrottle) {
  PreciseQuad quad({0, 0, kUpdraft});
  quad.Land();
  quad.AskForThrottle(0.8f * PreciseQuad::kHover);
  quad.Fly(3);
  EXPECT_LT(quad.Position().z(), quad.ground - 1);
  EXPECT_FALSE(quad.IsLanded());
}

TEST(SimpleFlightPrecise, FliesEvenIfItHardlyClimbs) {
  PreciseQuad quad({0, 8, 0});
  quad.Land();
  quad.AskForVelocity({0, 0, -0.08f});
  quad.Fly(15);
  EXPECT_FALSE(quad.IsLanded());
  EXPECT_LT(quad.Velocity().head<2>().norm(), 0.01f) << "drifts with the wind";
  const Vector3 here = quad.Position();
  quad.FlyAlone(5);
  EXPECT_LT(quad.Off(here), 0.05f);
}

TEST(SimpleFlightPrecise, LeansInTheAirEvenIfItHardlyClimbs) {
  PreciseQuad quad;
  quad.Land();
  quad.AskForVelocity({3, 0, -0.05f});
  quad.Fly(8);
  EXPECT_NEAR(quad.Velocity().x(), 3, 0.1f);
}

TEST(SimpleFlightPrecise, FliesWhereItWasPutAfterALanding) {
  PreciseQuad quad({0, 8, 0});
  quad.Land();
  const Vector3 here(30, 0, -50);
  quad.Put(here, 0);
  quad.AskForPosition(here);
  quad.Fly(15);
  EXPECT_FALSE(quad.IsLanded());
  EXPECT_LT(quad.Off(here), 0.05f);
  quad.FlyAlone(5);
  EXPECT_LT(quad.Off(here), 0.05f);
}

// As on a ship
TEST(SimpleFlightPrecise, StaysLandedWhenTheGroundMoves) {
  PreciseQuad quad;
  quad.Land();
  const float start = quad.ground;
  float time = 0;
  quad.FlyAlone(12, [&] {
    time += FlownQuad::kStep;
    // Up to 1.5 m/s and 1.5 m/s^2
    quad.ground = start + 1.5f * (1 - std::cos(time));
    quad.state.pose.position.z() = quad.ground;
    quad.state.twist.linear.z() = 1.5f * std::sin(time);
  });
  EXPECT_TRUE(quad.IsLanded());
  EXPECT_LE(quad.Throttle(), simple_flight::Params::MinArmedThrottle());
}

// As a GPS does
TEST(SimpleFlightPrecise, KnowsThatItStandsThoughItsPositionDrifts) {
  PreciseQuad quad;
  quad.Land();
  quad.FlyAlone(
      20, [&] { quad.state.pose.position.x() += 0.02f * FlownQuad::kStep; });
  EXPECT_TRUE(quad.Api().IsOnGround());
  quad.AskForVelocity({0, 0, -1});
  quad.Fly(1);
  EXPECT_FALSE(quad.Api().IsOnGround());
}

TEST(SimpleFlightPrecise, KnowsThatItStandsWhereItWasPut) {
  PreciseQuad quad;
  quad.Land();
  quad.ground = -30;
  quad.Put({30, 0, quad.ground}, 0);
  quad.FlyAlone(1);
  EXPECT_TRUE(quad.Api().IsOnGround());
}

// It never moves as fast as a drone that has clearly left the ground
TEST(SimpleFlightPrecise, LearnsTheWindWhenItTakesOffSlowly) {
  PreciseQuad quad({0, 0.5f, 0});
  quad.Land();
  const float before = quad.Position().y();
  quad.AskForVelocity({0, 0, -0.08f});
  quad.Fly(15);
  EXPECT_LT(quad.Position().z(), quad.ground - 1);
  EXPECT_NEAR(quad.Position().y(), before, 0.3f);
}

// A move to the ground ends half a meter above it
TEST(SimpleFlightPrecise, CatchesItselfAfterItLandedAlone) {
  PreciseQuad quad;
  quad.ground = -19.6f;
  quad.AskForPosition({0, 0, quad.ground + 0.1f});
  quad.Fly(0.2f);
  quad.FlyAlone(15);
  EXPECT_TRUE(quad.IsLanded());
  quad.Put({30, 0, -50}, 0);
  quad.FlyAlone(5);
  EXPECT_NEAR(quad.Position().z(), -50, 0.3f);
}

TEST(SimpleFlightPrecise, CatchesItselfWhenItIsLiftedOffTheGround) {
  PreciseQuad quad({0, 8, 0});
  quad.Land();
  quad.FlyAlone(3);
  const Vector3 here(30, 0, -50);
  quad.Put(here, 0);
  quad.FlyAlone(15);
  EXPECT_FALSE(quad.IsLanded());
  EXPECT_LT(quad.Velocity().norm(), 0.01f);
  EXPECT_NEAR(quad.Position().z(), here.z(), 0.3f);
  // The wind takes it along until it leans
  EXPECT_LT(quad.Off(here), 2) << quad.Position().transpose();
}

// The parameter is the throttle that it needs to hover
class SimpleFlightPreciseInTheAir : public ::testing::TestWithParam<float> {};

TEST_P(SimpleFlightPreciseInTheAir, StaysThereIfItStartsThere) {
  FlownQuad quad(0, PreciseQuad::Settings(PreciseQuad::kSample, GetParam()));
  quad.strength = PreciseQuad::kHover / GetParam();
  quad.AskForPosition(quad.Position());
  float off = 0;
  quad.Fly(5, [&] { off = std::max(off, std::abs(quad.Position().z() + 20)); });
  EXPECT_LT(off, 0.02f);
  EXPECT_FALSE(quad.Api().GetLandedState());
  quad.FlyAlone(5);
  EXPECT_NEAR(quad.Position().z(), -20, 0.02f);
}

INSTANTIATE_TEST_SUITE_P(Throttle, SimpleFlightPreciseInTheAir,
                         ::testing::Values(0.2f, 0.4f, 0.5f, 0.6f, 0.85f));

// ---------------------------------------------------------------------------
// More ways to fly

TEST(SimpleFlightPrecise, FliesForwardAndSidewaysAsItFaces) {
  PreciseQuad quad({5, 0, 0}, 1);
  quad.AskForBodyVelocity({4, 2, 0});
  quad.Fly(10);
  const float c = std::cos(1.0f), s = std::sin(1.0f);
  const Vector3 expected(4 * c - 2 * s, 4 * s + 2 * c, 0);
  EXPECT_LT((quad.Velocity() - expected).norm(), 0.02f)
      << quad.Velocity().transpose();
}

TEST(SimpleFlightPrecise, FliesWithSixRotors) {
  auto settings =
      PreciseQuad::Settings(PreciseQuad::kSample, PreciseQuad::kHover * 4 / 6);
  settings.motor.motor_count = 6;
  FlownQuad copter(0, settings);
  copter.wind = Vector3(0, 8, 0);
  copter.AskForPosition(copter.Position());
  copter.Fly(15);
  copter.AskForVelocityAndHeading({5, 0, 0}, 2);
  float furthest = 0, off = 0;
  copter.Fly(10, [&] {
    furthest = std::max(furthest, copter.Heading());
    off = std::max(off, std::abs(copter.Position().z() + 20));
  });
  EXPECT_LT((copter.Velocity() - Vector3(5, 0, 0)).norm(), 0.02f)
      << copter.Velocity().transpose();
  EXPECT_NEAR(copter.Heading(), 2, 0.01f);
  EXPECT_LT(furthest, 2.02f);
  EXPECT_LT(off, 0.1f);
}
