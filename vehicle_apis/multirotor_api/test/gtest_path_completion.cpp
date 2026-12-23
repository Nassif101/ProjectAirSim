// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <mutex>
#include <ostream>
#include <random>
#include <thread>

#include "core_sim/clock.hpp"
#include "core_sim/config_json.hpp"
#include "core_sim/service_manager.hpp"
#include "core_sim/transforms/transform_tree.hpp"
#include "core_sim/transforms/transform_utils.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "simple_flight_api.hpp"
#include "state_manager.hpp"
#include "topic_manager.hpp"

namespace microsoft { namespace projectairsim {
class Scene {
 public:
  static Robot MakePathTestRobot() {
    Logger logger([](const std::string&, LogLevel, const std::string&) {});
    Robot robot("path_test", {{0, 0, 0}, {1, 0, 0, 0}}, logger,
                TopicManager(logger), "", ServiceManager(logger),
                StateManager(logger), "");
    auto config = nlohmann::json::parse(R"({"physics-type":"non-physics",
      "links":[{"name":"body"}],"controller":{"type":"simple-flight-api",
      "airframe-setup":"quadrotor-x"}})");
    robot.Load(config);
    return robot;
  }
};
}}  // namespace microsoft::projectairsim

namespace projectairsim = microsoft::projectairsim;
namespace {
class ManualClock : public projectairsim::ClockBase {
 public:
  TimeNano NowSimNanos() const override { return now; }
  TimeNano now = 0;
};

class PathFollower : public projectairsim::SimpleFlightApi {
 public:
  PathFollower(const projectairsim::Robot& robot, ManualClock& clock)
      : SimpleFlightApi(robot, nullptr), clock_(clock) {}
  projectairsim::Kinematics GetKinematicsEstimated() const override { return state; }
  projectairsim::Vector3 GetPosition() const override { return state.pose.position; }
  projectairsim::Kinematics state{};
  projectairsim::Vector3 last_velocity = projectairsim::Vector3::Zero();
  bool stalled = false;
  int cancel_after = 0;
  int commands = 0;

 protected:
  float GetCommandPeriod() const override { return 1.0f / 128; }
  float GetDistanceAccuracy() const override { return 0.001f; }
  float GetTakeoffZ() const override { return -2.0f; }
  void CommandVelocity(float x, float y, float z, bool, float) override {
    last_velocity = {x, y, z};
    if (!stalled) state.pose.position += last_velocity * GetCommandPeriod();
    clock_.now += 7'812'500;
    if (++commands == cancel_after) CancelLastTask();
  }
 private:
  ManualClock& clock_;
};

class PathCompletion : public ::testing::Test {
 protected:
  void SetUp() override { projectairsim::SimClock::Get(clock); }
  void TearDown() override {
    projectairsim::SimClock::Get(std::make_shared<projectairsim::RealTimeClock>());
  }
  std::shared_ptr<ManualClock> clock = std::make_shared<ManualClock>();
  projectairsim::Robot robot = projectairsim::Scene::MakePathTestRobot();
  PathFollower api{robot, *clock};
};

TEST_F(PathCompletion, TakeoffReachesAltitudeBeforeReportingSuccess) {
  EXPECT_TRUE(api.Takeoff(10.0f, 0));
  EXPECT_NEAR(api.state.pose.position.z(), -2.0f, 0.001f);
  EXPECT_GT(api.commands, 1);
  EXPECT_TRUE(api.last_velocity.isZero());
}

TEST_F(PathCompletion, PathShorterThanLookaheadStillMovesToDestination) {
  EXPECT_TRUE(api.MoveToPosition(0.05f, 0, 0, 0.5f, 10.0f,
      projectairsim::DrivetrainType::MaxDegreeOfFreedom, true, 0, 0.1f, 0, 0));
  EXPECT_NEAR(api.state.pose.position.x(), 0.05f, 0.001f);
  EXPECT_GT(api.commands, 1);
  EXPECT_TRUE(api.last_velocity.isZero());
}

TEST_F(PathCompletion, StalledVehicleTimesOutWithoutSuccess) {
  api.stalled = true;
  EXPECT_FALSE(api.Takeoff(1.0f, 0));
  EXPECT_TRUE(api.state.pose.position.isZero());
  EXPECT_GE(clock->now, 1'000'000'000);
}

TEST_F(PathCompletion, CancelledTakeoffDoesNotReportSuccess) {
  api.cancel_after = 5;
  EXPECT_FALSE(api.Takeoff(10.0f, 0));
  EXPECT_EQ(api.commands, 5);
  EXPECT_LT(clock->now, 1'000'000'000);
}

// The poses of a robot and of its parts, as the scene keeps them
class RobotFrames : public projectairsim::TransformTree {
 public:
  explicit RobotFrames(projectairsim::Robot robot) {
    Register(robot, kRefFrameGlobal);
    Register(robot.GetHomeRefFrame(), kRefFrameGlobal);
    robot.RegisterChildTransformNodes(*this);
  }
};

// A clock that is moved on while the moves run on other threads
class SteppedClock : public projectairsim::ClockBase {
 public:
  TimeNano NowSimNanos() const override { return now; }
  std::atomic<TimeNano> now{0};
};

// Waits until it is so, but not forever
bool Becomes(const std::function<bool()>& so) {
  const auto limit = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!so()) {
    if (std::chrono::steady_clock::now() > limit) return false;
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  return true;
}

// A drone as in the simulator: the test calls Step() as the simulation thread
// does, and every move runs on a thread of its own. The drone does at once what
// it is told.
class SteppedDrone : private RobotFrames,
                     public projectairsim::SimpleFlightApi {
 public:
  struct Command {
    int step;
    char type;  // velocity, height or position
    projectairsim::Vector3 goal;
    float yaw;

    bool operator==(const Command& other) const {
      return step == other.step && type == other.type && goal == other.goal &&
             yaw == other.yaw;
    }
    friend std::ostream& operator<<(std::ostream& out, const Command& c) {
      return out << c.step << c.type << " " << c.goal.transpose() << " "
                 << c.yaw;
    }
  };
  using Move = std::function<bool(SteppedDrone&)>;

  SteppedDrone(const projectairsim::Robot& robot, SteppedClock& clock)
      : RobotFrames(robot), SimpleFlightApi(robot, this), clock_(clock) {
    BeginUpdate();
    SetKinematics(&state);
    state.pose.position = {1, 2, -3};
  }
  ~SteppedDrone() {
    delay = 0;
    is_blocked = false;
    // Also gets moves out that would go on forever
    for (auto& move : moves_)
      while (move.wait_for(std::chrono::milliseconds(1)) !=
             std::future_status::ready) {
        CancelLastTask();
        clock_.now += 1'000'000'000;
      }
    EndUpdate();
  }

  // Starts a move as the request of a client does
  std::shared_future<bool> Start(Move move) {
    moves_.push_back(
        std::async(std::launch::async, [this, move] { return move(*this); }));
    return moves_.back();
  }

  // Starts a move and waits until it has given its first command
  std::shared_future<bool> Begin(Move move) {
    const auto before = Commands().size();
    auto result = Start(move);
    EXPECT_TRUE(Becomes([&] { return Commands().size() > before; }));
    return result;
  }

  void Step() {
    clock_.now += 3'000'000;
    ++step_;
    Update();
    std::lock_guard<std::mutex> lock(mutex_);
    if (commands_.empty()) return;
    const auto& command = commands_.back();
    auto& position = state.pose.position;
    auto& velocity = state.twist.linear;
    velocity = command.goal;
    if (command.type == 'p') velocity -= position;
    if (command.type == 'h') velocity.z() -= position.z();
    if (position.z() >= 0 && velocity.z() > 0) velocity.z() = 0;  // the ground
    position += velocity * 0.003f;
    state.twist.angular.z() =
        yaw_is_rate_ ? command.yaw
                     : std::clamp(command.yaw - heading_, -1.0f, 1.0f);
    heading_ += state.twist.angular.z() * 0.003f;
    state.pose.orientation =
        projectairsim::TransformUtils::ToQuaternion(0, 0, heading_);
  }

  // Makes steps until the move has ended
  bool Finish(std::shared_future<bool> move) {
    while (move.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
      Step();
    return move.get();
  }

  std::vector<Command> Commands() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return commands_;
  }
  std::vector<int> CommandedSteps() const {
    std::vector<int> steps;
    for (const auto& command : Commands()) steps.push_back(command.step);
    return steps;
  }

  projectairsim::Kinematics state{};
  std::atomic<int> delay{0};  // microseconds that a command takes at most
  std::atomic<bool> is_blocked{false};     // no command gets done
  std::atomic<bool> is_commanding{false};  // a command is being given
  std::function<void()> on_state;  // called when a move asks for the state

  projectairsim::Kinematics GetKinematicsEstimated() const override {
    if (on_state) on_state();
    return SimpleFlightApi::GetKinematicsEstimated();
  }

 protected:
  void CommandVelocity(float x, float y, float z, bool is_rate,
                       float yaw) override {
    Give('v', {x, y, z}, is_rate, yaw);
  }
  void CommandVelocityZ(float x, float y, float z, bool is_rate,
                        float yaw) override {
    Give('h', {x, y, z}, is_rate, yaw);
  }
  void CommandPosition(float x, float y, float z, bool is_rate,
                       float yaw) override {
    Give('p', {x, y, z}, is_rate, yaw);
  }

 private:
  void Give(char type, const projectairsim::Vector3& goal, bool is_rate,
            float yaw) {
    is_commanding = true;
    if (delay > 0) {
      thread_local std::mt19937 random{std::random_device{}()};
      std::this_thread::sleep_for(std::chrono::microseconds(random() % delay));
    }
    while (is_blocked) std::this_thread::yield();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      commands_.push_back({step_, type, goal, yaw});
      yaw_is_rate_ = is_rate;
    }
    is_commanding = false;
  }

  SteppedClock& clock_;
  std::atomic<int> step_{0};
  float heading_ = 1;
  mutable std::mutex mutex_;
  std::vector<Command> commands_;
  bool yaw_is_rate_ = true;
  std::vector<std::shared_future<bool>> moves_;
};

class MovesInStep : public ::testing::Test {
 protected:
  void SetUp() override { projectairsim::SimClock::Get(clock); }
  void TearDown() override {
    projectairsim::SimClock::Get(
        std::make_shared<projectairsim::RealTimeClock>());
  }

  static bool IsOver(const std::shared_future<bool>& move) {
    return Becomes([&] {
      return move.wait_for(std::chrono::seconds(0)) ==
             std::future_status::ready;
    });
  }
  // Flies north this fast from now on
  static SteppedDrone::Move North(float speed, float seconds = 1000) {
    const auto now = projectairsim::SimClock::Get()->NowSimNanos();
    return [=](SteppedDrone& drone) {
      return drone.MoveByVelocity(
          speed, 0, 0, seconds,
          projectairsim::DrivetrainType::MaxDegreeOfFreedom, true, 0, now);
    };
  }
  // Lets the blocked command go on in a moment
  std::future<void> UnblockSoon() {
    return std::async(std::launch::async, [this] {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      drone.is_blocked = false;
    });
  }

  std::shared_ptr<SteppedClock> clock = std::make_shared<SteppedClock>();
  projectairsim::Robot robot = projectairsim::Scene::MakePathTestRobot();
  SteppedDrone drone{robot, *clock};
};

TEST_F(MovesInStep, CommandsComeInTheSameStepsEvenWhenTheyTakeLong) {
  drone.delay = 3000;
  auto move = drone.Begin(North(1, 0.2f));
  for (int i = 0; i < 66; ++i) drone.Step();
  // One every 20 ms, a step is 3 ms long
  EXPECT_EQ(drone.CommandedSteps(),
            (std::vector<int>{0, 7, 14, 21, 28, 35, 42, 49, 56, 63}));
  EXPECT_NE(move.wait_for(std::chrono::milliseconds(20)),
            std::future_status::ready);
  drone.Step();  // the 0.2 s are over
  ASSERT_TRUE(IsOver(move));
  EXPECT_TRUE(move.get());
  EXPECT_EQ(drone.Commands().size(), 10u);
}

TEST_F(MovesInStep, ANewMoveTakesOverInAStoppedSimulation) {
  auto first = drone.Begin(North(1));
  auto second = drone.Begin(North(2));
  ASSERT_TRUE(IsOver(first));
  EXPECT_FALSE(first.get());
  for (int i = 0; i < 7; ++i) drone.Step();
  ASSERT_EQ(drone.CommandedSteps(), (std::vector<int>{0, 0, 7}));
  EXPECT_EQ(drone.Commands().back().goal.x(), 2);
}

TEST_F(MovesInStep, TheSimulationWaitsForAMoveThatTakesOver) {
  drone.is_blocked = true;
  drone.delay = 3000;
  auto first = drone.Start(North(1));
  ASSERT_TRUE(Becomes([&] { return drone.is_commanding.load(); }));
  // The other one comes while the simulation waits for the first
  auto takeover = std::async(std::launch::async, [this, second = North(2)] {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    drone.Start(second);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    drone.is_blocked = false;
  });
  for (int i = 0; i < 10; ++i) drone.Step();
  // Both gave a command in the first step
  EXPECT_EQ(drone.CommandedSteps(), (std::vector<int>{1, 1, 7}));
}

// When the old move has ended and the new one hasn't begun yet
TEST_F(MovesInStep, TheSimulationWaitsForTheMoveThatIsNext) {
  projectairsim::CancelToken token;
  token.BeginSteps();
  token.CancelAndLock();
  std::atomic<bool> has_worked{false};
  auto next = std::async(std::launch::async, [&] {
    token.CancelAndLock();
    has_worked = true;
    token.WaitForTurn([] { return false; });
    token.Unlock();
  });
  EXPECT_TRUE(Becomes([&] { return token.IsCancelled(); }));
  token.Unlock();
  EXPECT_TRUE(token.RunInStep(std::chrono::seconds(10)));
  EXPECT_TRUE(has_worked);
  token.Cancel();
}

TEST_F(MovesInStep, TheLastOfManyMovesWins) {
  drone.is_blocked = true;
  auto first = drone.Start(North(1));
  ASSERT_TRUE(Becomes([&] { return drone.is_commanding.load(); }));
  std::vector<std::shared_future<bool>> waiting;
  for (int speed = 2; speed <= 5; ++speed) {
    waiting.push_back(drone.Start(North(speed)));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  drone.is_blocked = false;
  EXPECT_TRUE(IsOver(first));
  for (int i = 0; i < 3; ++i) EXPECT_TRUE(IsOver(waiting[i])) << i;
  EXPECT_TRUE(Becomes([&] { return drone.Commands().back().goal.x() == 5; }));
}

TEST_F(MovesInStep, ACancelEndsAMoveInAStoppedSimulation) {
  auto move = drone.Begin(North(1));
  drone.CancelLastTask();
  ASSERT_TRUE(IsOver(move));
  EXPECT_FALSE(move.get());
}

TEST_F(MovesInStep, ACancelDoesNotEndTheNextMove) {
  drone.CancelLastTask();
  EXPECT_TRUE(drone.Finish(drone.Begin(North(1, 0.1f))));
}

TEST_F(MovesInStep, ACancelledMoveEndsBeforeTheNextStep) {
  // A landing gives one more command after its first part
  drone.delay = 3000;
  for (int again = 0; again < 10; ++again) {
    auto landing =
        drone.Begin([](SteppedDrone& drone) { return drone.Land(1000, 0); });
    const int step = drone.CommandedSteps().back();
    drone.CancelLastTask();
    for (int i = 0; i < 10; ++i) drone.Step();
    ASSERT_TRUE(IsOver(landing));
    EXPECT_LE(drone.CommandedSteps().back(), step + 1);
  }
}

TEST_F(MovesInStep, ACancelAtTheBeginningIsNotLost) {
  // Takeoff() looks where the drone is before it starts another move
  drone.on_state = [this] {
    drone.on_state = nullptr;
    drone.CancelLastTask();
  };
  auto takeoff =
      drone.Start([](SteppedDrone& drone) { return drone.Takeoff(1000, 0); });
  ASSERT_TRUE(IsOver(takeoff));
  EXPECT_FALSE(takeoff.get());
}

TEST_F(MovesInStep, TheEndOfTheSceneWaitsForTheEndOfAMove) {
  drone.is_blocked = true;
  auto move = drone.Start(North(1));
  ASSERT_TRUE(Becomes([&] { return drone.is_commanding.load(); }));
  auto unblocked = UnblockSoon();
  const auto start = std::chrono::steady_clock::now();
  drone.EndUpdate();
  EXPECT_FALSE(drone.is_commanding);
  EXPECT_LT(std::chrono::steady_clock::now() - start,
            std::chrono::milliseconds(900));
  ASSERT_TRUE(IsOver(move));
  EXPECT_FALSE(move.get());
}

TEST_F(MovesInStep, NoMoveBeginsAfterTheEndOfTheScene) {
  drone.EndUpdate();
  auto move = drone.Start(North(1));
  ASSERT_TRUE(IsOver(move));
  EXPECT_FALSE(move.get());

  drone.BeginUpdate();
  drone.SetKinematics(&drone.state);
  EXPECT_TRUE(drone.Finish(drone.Begin(North(1, 0.1f))));
}

TEST_F(MovesInStep, ABlockedMoveHoldsTheSimulationUpOnlyOnce) {
  drone.Begin(North(1));
  drone.is_blocked = true;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 100; ++i) drone.Step();
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(2));

  // Once it gets on, it makes up for the time it has missed and is in step
  // again
  drone.is_blocked = false;
  EXPECT_TRUE(Becomes([&] { return drone.Commands().size() == 3; }));
  for (int i = 0; i < 14; ++i) drone.Step();
  EXPECT_EQ(drone.CommandedSteps(), (std::vector<int>{0, 100, 100, 107, 114}));
}

TEST_F(MovesInStep, TheMoveAfterABlockedOneIsInStep) {
  auto blocked = drone.Begin(North(1));
  drone.is_blocked = true;
  for (int i = 0; i < 20; ++i) drone.Step();
  drone.CancelLastTask();
  drone.is_blocked = false;
  ASSERT_TRUE(IsOver(blocked));

  drone.is_blocked = true;
  auto next = drone.Start(North(2));
  ASSERT_TRUE(Becomes([&] { return drone.is_commanding.load(); }));
  auto unblocked = UnblockSoon();
  for (int i = 0; i < 5; ++i) drone.Step();
  EXPECT_EQ(drone.CommandedSteps().back(), 21);
}

// As the moves of PX4 and of the rover, to which nobody gives a turn
TEST_F(MovesInStep, AMoveWithoutTurnsWaitsByItself) {
  projectairsim::CancelToken token;
  auto wait = std::async(std::launch::async, [&token] {
                token.Try_lock();
                projectairsim::vehicle_apis::FunctionCaller caller(0.02, 1000,
                                                                   token, 0);
                const bool result = caller.WaitForInterval();
                token.Unlock();
                return result;
              }).share();
  EXPECT_EQ(wait.wait_for(std::chrono::milliseconds(20)),
            std::future_status::timeout);
  clock->now = 20'000'000;
  EXPECT_TRUE(IsOver(wait));
  token.Cancel();
}

struct NamedMove {
  const char* name;
  SteppedDrone::Move move;
};

class EveryMoveInStep : public MovesInStep,
                        public ::testing::WithParamInterface<NamedMove> {};

TEST_P(EveryMoveInStep, RepeatsExactly) {
  EXPECT_TRUE(drone.Finish(drone.Begin(GetParam().move)));
  EXPECT_GT(drone.Commands().size(), 30u);
  for (int again = 0; again < 3; ++again) {
    auto other_clock = std::make_shared<SteppedClock>();
    projectairsim::SimClock::Get(other_clock);
    SteppedDrone other(projectairsim::Scene::MakePathTestRobot(), *other_clock);
    other.delay = 300;
    EXPECT_TRUE(other.Finish(other.Begin(GetParam().move)));
    EXPECT_EQ(other.Commands(), drone.Commands());
  }
}

INSTANTIATE_TEST_SUITE_P(
    Moves, EveryMoveInStep,
    ::testing::Values(
        NamedMove{"takeoff", [](SteppedDrone& d) { return d.Takeoff(60, 0); }},
        NamedMove{"land", [](SteppedDrone& d) { return d.Land(60, 0); }},
        NamedMove{"home", [](SteppedDrone& d) { return d.GoHome(60, 1, 0); }},
        NamedMove{"turn",
                  [](SteppedDrone& d) {
                    return d.RotateToYaw(-1, 60, 0.05f, 0.5f, 0);
                  }},
        NamedMove{"path",
                  [](SteppedDrone& d) {
                    return d.MoveOnPath(
                        {{3, 2, -3}, {3, 4, -5}, {0, 0, -2}}, 2, 60,
                        projectairsim::DrivetrainType::ForwardOnly, false, 0,
                        -1, 1, 0);
                  }}),
    [](const auto& move) { return move.param.name; });
}  // namespace
