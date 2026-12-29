// Copyright (C) Microsoft Corporation.
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SCENE_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SCENE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "core_sim/actor.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/earth_utils.hpp"
#include "core_sim/service_method.hpp"
#include "core_sim/trajectory.hpp"
#include "core_sim/transforms/transform_tree.hpp"

namespace microsoft {
namespace projectairsim {

class ConfigJson;
class TopicManager;
class ServiceManager;
class GeodeticConverter;
class StateManager;
class Logger;
class SegmentationIds;
class ViewportCamera;

struct SegmentationSettings {
  bool initialize_ids = false;
  bool ignore_existing = false;
  bool use_owner_name = true;
  bool unique_ids = false;
};

// Scene-level "tile-server" settings: an HTTP server inside the renderer that
// serves map tiles of the scene (e.g. as a QGroundControl custom map).
struct TileServerSettings {
  static constexpr int kDefaultPort = 8080;
  bool enabled = false;
  int port = kDefaultPort;
};

enum SceneType {
  kUnrealNative = 0,
  kCustomGIS = 1,
  kCesiumGIS = 2,
  kBlackShark = 3
};

NLOHMANN_JSON_SERIALIZE_ENUM(SceneType, {{kUnrealNative, "UnrealNative"},
                                         {kCustomGIS, "CustomGIS"},
                                         {kCesiumGIS, "CesiumGIS"},
                                         {kBlackShark, "BlackShark"}})

struct GeneratedWorld;
class Surroundings;

class Scene {
 public:
  Scene();

  bool IsLoaded();

  const std::string& GetID() const;

  const std::vector<std::reference_wrapper<Actor>>& GetActors() const;

  int GetActorIndex(const std::string& actor_id);

  int GetEnvActorIndex(const std::string& env_actor_name);

  std::shared_ptr<Trajectory> GetTrajectoryPtrByName(
      const std::string& traj_name);

  const std::vector<std::reference_wrapper<Actor>>& GetEnvActors() const;

  // The world that the simulator has made because the configuration has a
  // "world", or nullptr if the program that shows the scene brings its own
  std::shared_ptr<const GeneratedWorld> GetWorld() const;

  // Offers clients the methods for the segmentation IDs and the names of all
  // objects. A program that shows the scene and keeps the IDs itself has to
  // offer them itself too. To be called before the scene starts.
  void OfferSegmentationIds();

  // To be called before the scene starts by programs that can draw what a
  // camera with a lens calibration sees
  void OfferLenses();

  // A program that shows the scene adds the names of its own objects
  std::shared_ptr<SegmentationIds> GetSegmentationIds() const;

  // From now on the laser scanners of the robots look around by themselves.
  // Without this, the program that shows the scene has to do it for them. Has
  // to be called before the scene starts. Returns what there is to see, which
  // is only the world of GetWorld() so far, or nullptr if no sensor needs it.
  Surroundings* LetSensorsLookAround();

  void SetCallbackPhysicsStart(const std::function<void()>& callback);

  void SetCallbackPhysicsSetWrenches(const std::function<void()>& callback);

  void SetCallbackPhysicsStep(const std::function<void(TimeNano)>& callback);

  void SetCallbackPhysicsStop(const std::function<void()>& callback);

  // Called at the end of every simulation step, once everything has moved to
  // its place at sim_time. The next step doesn't start before the callback
  // returns, so a renderer can use it to capture the world at an exact time.
  void SetCallbackStepFinished(
      const std::function<void(TimeNano sim_time)>& callback);

  void SetCallbackTopicPublished(
      const std::function<void(const std::string&, const MessageType&,
                               const std::string&)>& callback);

  const ClockSettings& GetClockSettings() const;

  // Run a single simulation tick from an external loop (for engine-driven
  // clock mode where scene ticks are not run on ScheduledExecutor thread).
  bool ExternalTick();

  // Run one host-driven simulation tick with the exact elapsed duration.
  bool ExternalTick(TimeNano step_nanos);

  const SegmentationSettings& GetSegmentationSettings() const;

  const bool GetVRMode() const;

  const TileServerSettings& GetTileServerSettings() const;

  const HomeGeoPoint& GetHomeGeoPoint() const;

  std::shared_ptr<ViewportCamera>& GetViewportCamera();

  void EnableViewportCamera(bool enable);

  const SceneType GetSceneType() const;

  const bool IsSimTopicCallbackEnabled() const;

  const std::string GetTilesDirectory() const;

  const std::string GetHorizonTilesDirectory() const;

  const float GetTilesAltitudeOffset() const;

  const int GetTilesLodMax() const;

  const int GetTilesLodMin() const;

  TransformTree* GetTransformTree();

  std::shared_ptr<GeodeticConverter> GetGeodeticConverter();

  const Vector3 GetWindVelocity() const;

  void UpdateWindVelocity();

  void AddNEDTrajectory(
      const std::string& traj_name, const std::vector<float>& time,
      const std::vector<float>& pose_x, const std::vector<float>& pose_y,
      const std::vector<float>& pose_z, const std::vector<float>& pose_roll,
      const std::vector<float>& pose_pitch, const std::vector<float>& pose_yaw,
      const std::vector<float>& vel_x_lin, const std::vector<float>& vel_y_lin,
      const std::vector<float>& vel_z_lin);

  void RegisterServiceMethod(const ServiceMethod& method,
                             MethodHandler method_handler);

  void SetCallbackWindVelocityUpdated(
      const std::function<void(const Vector3&)>& callback);
  // SetCallbackEnableUnrealViewportCamera
  void SetCallbackEnableUnrealViewportCamera(
      const std::function<void(bool)>& callback);

 private:
  friend class Simulator;

  Scene(const Logger& logger, const TopicManager& topic_manager,
        const std::string& parent_topic_path,
        const ServiceManager& service_manager,
        const StateManager& state_manager,
        const std::string& working_simulation_path_);

  void LoadWithJSON(ConfigJson config_json);

  void Unload();

  void Start();

  void Stop();

  class Impl;
  class Loader;

  std::shared_ptr<Impl> pimpl_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SCENE_HPP_
