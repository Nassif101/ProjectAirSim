// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include "core_sim/config_json.hpp"
#include "core_sim/error.hpp"
#include "core_sim/link.hpp"
#include "core_sim/logger.hpp"
#include "gtest/gtest.h"
#include "json.hpp"
#include "topic_manager.hpp"

namespace microsoft {
namespace projectairsim {

class Robot {
 public:
  static Link MakeLink() {
    auto callback = [](const std::string& component, LogLevel level,
                       const std::string& message) {};
    Logger logger(callback);
    TopicManager topic_mgr(logger);
    return Link(logger, topic_mgr, "");
  }

  static void LoadLink(Link& link, ConfigJson config_json) {
    link.Load(config_json);
  }
};

}  // namespace projectairsim
}  // namespace microsoft

namespace projectairsim = microsoft::projectairsim;
using json = nlohmann::json;

TEST(Link, Constructor) {
  // General description:
  // Verifies constructor for Link.
  // Arrange: prepare context for `EXPECT_FALSE(projectairsim::Robot::MakeLink().IsLoaded());`.
  // Act: run `EXPECT_FALSE(projectairsim::Robot::MakeLink().IsLoaded());`.
  // Assert: check result from `EXPECT_FALSE(projectairsim::Robot::MakeLink().IsLoaded());`.
  EXPECT_FALSE(projectairsim::Robot::MakeLink().IsLoaded());
}

TEST(Link, Load) {
  // General description:
  // Verifies load for Link.
  // Arrange: prepare context for `json json =`.
  json json =
      "{ \
            \"name\": \"a\", \
            \"visual\" : { \
                \"geometry\" : { \
                    \"type\": \"unreal_mesh\", \
                    \"name\" : \"Link_a\" \
                } \
            } \
        }"_json;

  auto link = projectairsim::Robot::MakeLink();
  // Act: run `projectairsim::Robot::LoadLink(link, json);`.
  projectairsim::Robot::LoadLink(link, json);
  // Assert: check result from `}`.
}

TEST(Link, IsLoaded) {
  // General description:
  // Verifies is loaded for Link.
  // Arrange: prepare context for `json json =`.
  json json =
      "{ \
            \"name\": \"a\", \
            \"visual\" : { \
                \"geometry\" : { \
                    \"type\": \"unreal_mesh\", \
                    \"name\" : \"Link_a\" \
                } \
            } \
        }"_json;

  auto link = projectairsim::Robot::MakeLink();
  // Act: run `projectairsim::Robot::LoadLink(link, json);`.
  projectairsim::Robot::LoadLink(link, json);
  // Assert: check result from `EXPECT_TRUE(link.IsLoaded());`.
  EXPECT_TRUE(link.IsLoaded());
}

TEST(Link, GetID) {
  // General description:
  // Verifies get id for Link.
  // Arrange: prepare context for `json json =`.
  json json =
      "{ \
            \"name\": \"a\", \
            \"visual\" : { \
                \"geometry\" : { \
                    \"type\": \"unreal_mesh\", \
                    \"name\" : \"Link_a\" \
                } \
            } \
        }"_json;

  auto link = projectairsim::Robot::MakeLink();
  // Act: run `projectairsim::Robot::LoadLink(link, json);`.
  projectairsim::Robot::LoadLink(link, json);
  // Assert: check result from `EXPECT_EQ(link.GetID(), "a");`.
  EXPECT_EQ(link.GetID(), "a");
}

// A restitution above 1 or a negative friction would add energy
TEST(Link, LimitsRestitutionAndFriction) {
  struct Case {
    double restitution, friction;
    float expected_restitution, expected_friction;
  };
  for (const Case& settings :
       {Case{0.1, 0.5, 0.1f, 0.5f}, Case{1.0, 1.5, 1.0f, 1.5f},
        Case{2.0, -0.5, 1.0f, 0.0f}, Case{-1.0, 0.0, 0.0f, 0.0f}}) {
    SCOPED_TRACE(testing::Message()
                 << settings.restitution << ", " << settings.friction);
    const json config = {{"name", "a"},
                         {"collision",
                          {{"restitution", settings.restitution},
                           {"friction", settings.friction}}}};
    auto link = projectairsim::Robot::MakeLink();
    projectairsim::Robot::LoadLink(link, config);
    const auto& collision = link.GetCollision();
    EXPECT_EQ(collision.GetRestitution(), settings.expected_restitution);
    EXPECT_EQ(collision.GetFriction(), settings.expected_friction);
  }
}

// A friction of 0 can mean that something glides as on ice, or that nobody has
// thought of it
TEST(Link, KnowsIfItsFrictionIsSet) {
  const json with = {{"name", "a"}, {"collision", {{"friction", 0.0}}}};
  const json without = {{"name", "a"}, {"collision", {{"restitution", 0.1}}}};
  const json nothing = {{"name", "a"}};
  for (const auto& [config, is_set] : std::vector<std::pair<json, bool>>{
           {with, true}, {without, false}, {nothing, false}}) {
    SCOPED_TRACE(config.dump());
    auto link = projectairsim::Robot::MakeLink();
    projectairsim::Robot::LoadLink(link, config);
    EXPECT_EQ(link.GetCollision().HasFriction(), is_set);
    EXPECT_EQ(link.GetCollision().GetFriction(), 0.0f);
    EXPECT_TRUE(link.GetCollision().IsCollisionEnabled());
  }
}
