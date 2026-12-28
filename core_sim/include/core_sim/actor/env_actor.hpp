// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_ACTOR_ENV_ACTOR_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_ACTOR_ENV_ACTOR_HPP_

#include <memory>
#include <unordered_map>
#include <vector>

#include "core_sim/actor.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/earth_utils.hpp"
#include "core_sim/environment.hpp"
#include "core_sim/joint.hpp"
#include "core_sim/link.hpp"
#include "core_sim/logger.hpp"
#include "core_sim/trajectory.hpp"

namespace microsoft {
namespace projectairsim {

class ConfigJson;
class Logger;
class TopicManager;
class ServiceManager;
class StateManager;

class EnvActor : public Actor {
 public:
  EnvActor();

  typedef microsoft::projectairsim::Transform Pose;

  //---------------------------------------------------------------------------
  // Static config/model
  //
  const std::vector<Link>& GetLinks() const;

  const std::vector<Joint>& GetJoints() const;

  //---------------------------------------------------------------------------
  // Runtime
  //

  void SetCallbackLinkRotAnglesUpdated(
      const std::function<
          void(const std::unordered_map<std::string, AngleAxis>&)>& callback);

  void SetCallbackLinkRotRatesUpdated(
      const std::function<
          void(const std::unordered_map<std::string, AngleAxis>&)>& callback);

  void SetTrajectory(const std::shared_ptr<Trajectory> traj_ptr,
                     const bool to_loop = false, const float time_offset = 0,
                     const float x_offset = 0, const float y_offset = 0,
                     const float z_offset = 0, const float roll_offset = 0,
                     const float pitch_offset = 0, const float yaw_offset = 0);

  bool SetLinkRotationAngle(const std::string& link_name,
                            const float angle_deg);

  bool SetLinkRotationRate(const std::string& link_name,
                           const float rotation_deg_per_sec);

  const Kinematics& GetKinematics() const;

  // Its path starts at this time (seconds) and not at 0
  void StartPathAt(double time);

  struct State {
    double time = 0.0;  // s, when it was there
    projectairsim::Pose pose;
    double way_length = 0.0;  // m, how far it has gone so far, without jumps
    std::vector<projectairsim::Pose> links;  // in relation to it
  };
  State GetState() const;

  // Where it was before the last step and where it is now. Both are the same if
  // it was put there, such as onto the start of its path.
  struct Way {
    projectairsim::Pose start;
    projectairsim::Pose end;
    double duration = 0.0;  // s, of the last step
  };
  Way GetLastWay() const;

  const std::unordered_map<std::string, AngleAxis>& GetLinkRotationAngles()
      const;

  const std::unordered_map<std::string, AngleAxis>& GetLinkRotationRates()
      const;

  const std::unordered_map<std::string, std::vector<std::string>>&
  GetLinkChildrenMap() const;

  void UpdateLinkRotationAngles();

  void UpdateLinkRotationRates();

  // Moves it to where it is at this time (seconds)
  void UpdateKinematics(double curr_time);

  void BeginUpdate();
  void EndUpdate();

 private:
  friend class Scene;

  EnvActor(const std::string& id, const Pose& origin, const Logger& logger,
           const TopicManager& topic_manager,
           const std::string& parent_topic_path,
           const ServiceManager& service_manager,
           const StateManager& state_manager);

  std::shared_ptr<Trajectory> GetTrajectoryPtr() const;

  void Load(ConfigJson config_json) override;

  class Impl;
  class Loader;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_ACTOR_ENV_ACTOR_HPP_