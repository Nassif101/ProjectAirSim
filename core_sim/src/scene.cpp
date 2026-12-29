// Copyright (C) Microsoft Corporation.
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include "core_sim/scene.hpp"

#include <algorithm>
#include <atomic>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <unordered_map>

#include "algorithms.hpp"
#include "component.hpp"
#include "constant.hpp"
#include "core_sim/actor/env_actor.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/actuators/rotor.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/error.hpp"
#include "core_sim/file_utils.hpp"
#include "core_sim/geodetic_converter.hpp"
#include "core_sim/message/clock_message.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/service_method.hpp"
#include "core_sim/topic.hpp"
#include "core_sim/viewport_camera.hpp"
#include "core_sim/world/world_generator.hpp"
#include "core_sim/world/world_surfaces.hpp"
#include "json.hpp"
#include "message/common_utils.hpp"

namespace microsoft {
namespace projectairsim {

using json = nlohmann::json;

// -----------------------------------------------------------------------------
// Forward declarations

class Scene::Loader {
 public:
  explicit Loader(Scene::Impl& impl);

  void LoadSceneWithJSON(const json& json);

  void UnloadScene();

 private:
  void LoadID(const json& json);

  void LoadActorsWithJSON(const json& json);

  std::unique_ptr<Actor> LoadActorWithJSON(const json& json);

  void LoadEnvActorsWithJSON(const json& json);

  std::unique_ptr<Actor> LoadEnvActorWithJSON(const json& json);

  void LoadClockSettings(const json& json);

  void LoadHomeGeoPoint(const json& json);

  void LoadWindSettings(const json& json);

  void LoadWorld(const json& json);

  // Makes an actor out of somebody who belongs to the world
  void AddMover(const WorldMover& mover);

  void LoadSegmentationSettings(const json& json);

  void LoadGISSettings(const json& json);

  void LoadDistributedSimSettings(const json& json);

  void LoadVRMode(const json& json);

  void LoadTileServerSettings(const json& json);

  std::string GetActorID(const json& json);

  std::string GetActorType(const json& json, const std::string& actor_id);

  Transform GetActorOrigin(const json& json, const std::string& actor_id);

  Scene::Impl& impl_;
};

class Scene::Impl : public ComponentWithTopicsAndServiceMethods {
 public:
  Impl(const Logger& logger, const TopicManager& topic_manager,
       const std::string& parent_topic_path,
       const ServiceManager& service_manager, const StateManager& state_manager,
       const std::string& working_simulation_path);

  void LoadSceneWithJSON(ConfigJson config_json);

  void UnloadScene();

  const std::vector<std::reference_wrapper<Actor>>& GetActors() const;

  const std::vector<std::reference_wrapper<Actor>>& GetEnvActors() const;

  std::shared_ptr<const GeneratedWorld> GetWorld() const { return world_; }

  void OfferLenses();

  void OfferSegmentationIds();
  std::shared_ptr<SegmentationIds> GetSegmentationIds() const {
    return segmentation_ids_;
  }

  Surroundings* LetSensorsLookAround();

  int GetActorIndex(const std::string& actor_id);

  int GetEnvActorIndex(const std::string& env_actor_name);

  std::shared_ptr<Trajectory> GetTrajectoryPtrByName(
      const std::string& traj_name);

  void SetCallbackWindVelocityUpdated(
      const std::function<void(const Vector3&)>& callback);

  void SetCallbackPhysicsStart(const std::function<void()>& callback);

  void SetCallbackPhysicsSetWrenches(const std::function<void()>& callback);

  void SetCallbackPhysicsStep(
      const std::function<void(TimeNano dt_nanos)>& callback);

  void SetCallbackPhysicsStop(const std::function<void()>& callback);

  void SetCallbackStepFinished(
      const std::function<void(TimeNano sim_time)>& callback);

  void SetCallbackTopicPublished(
      const std::function<void(const std::string&, const MessageType&,
                               const std::string&)>& callback);

  const ClockSettings& GetClockSettings() const;

  const SegmentationSettings& GetSegmentationSettings() const;

  const bool GetVRMode() const;

  const TileServerSettings& GetTileServerSettings() const;

  const HomeGeoPoint& GetHomeGeoPoint() const;

  std::shared_ptr<ViewportCamera>& GetViewportCamera();

  const SceneType GetSceneType() const;

  const bool IsSimTopicCallbackEnabled() const;

  const std::string GetTilesDirectory() const;

  const std::string GetHorizonTilesDirectory() const;

  const float GetTilesAltitudeOffset() const;

  const int GetTilesLodMax() const;

  const int GetTilesLodMin() const;

  void AddNEDTrajectory(
      const std::string& traj_name, const std::vector<float>& time,
      const std::vector<float>& pose_x, const std::vector<float>& pose_y,
      const std::vector<float>& pose_z, const std::vector<float>& pose_roll,
      const std::vector<float>& pose_pitch, const std::vector<float>& pose_yaw,
      const std::vector<float>& vel_x_lin, const std::vector<float>& vel_y_lin,
      const std::vector<float>& vel_z_lin);

  TransformTree* GetTransformTree();

  std::shared_ptr<GeodeticConverter> GetGeodeticConverter();

  void StartSceneTick();

  void StopSceneTick();

  void OnBeginUpdate() override;

  void OnEndUpdate() override;

  // Service call methods
  std::string SimGetClockType();  // TODO Should client get full clock settings?
  TimeNano SimGetTime();
  std::string SimPause(bool do_pause);
  bool IsSimPaused();
  TimeNano ContinueForSimTime(TimeNano delta_time,
                              bool wait_until_complete = false);
  TimeNano ContinueUntilSimTime(TimeNano target_time,
                                bool wait_until_complete = false);
  TimeNano ContinueForNSteps(int n_steps, bool wait_until_complete = false);
  TimeNano ContinueForSingleStep(bool wait_until_complete = false);
  std::vector<std::string> SimGetActors();

  bool ImportNEDTrajectory(
      const std::string& traj_name, const std::vector<float>& time,
      const std::vector<float>& pose_x, const std::vector<float>& pose_y,
      const std::vector<float>& pose_z, const std::vector<float>& pose_roll,
      const std::vector<float>& pose_pitch, const std::vector<float>& pose_yaw,
      const std::vector<float>& vel_x_lin, const std::vector<float>& vel_y_lin,
      const std::vector<float>& vel_z_lin);

  // Returns nullptr and logs a warning if there is none with this name
  EnvActor* FindEnvActor(const std::string& env_actor_name);

  bool SetEnvActorTrajectory(const std::string& env_actor_name,
                             const std::string& traj_name, float time_offset,
                             float x_offset, float y_offset, float z_offset,
                             float roll_offset, float pitch_offset,
                             float yaw_offset, bool to_loop);

  bool SetEnvActorLinkRotAngle(const std::string& env_actor_name,
                               const std::string& link_name, float angle_deg);

  bool SetEnvActorLinkRotRate(const std::string& env_actor_name,
                              const std::string& link_name,
                              float rotation_deg_per_sec);

  // Pull API: advance sim and return bundled state + events
  json Step(TimeNano dt_ns);

  json GetWorldInfo();

  bool SetWindVelocity(float v_x, float v_y, float v_z);
  Vector3 GetWindVelocity();
  void UpdateWindVelocity();

  std::string CallBackAfter(int t_secs);

  void RegisterServiceMethod(const ServiceMethod& method,
                             MethodHandler method_handler);

  void RegisterServiceMethods();

  void UnregisterAllServiceMethods();

  void StopAnswering();
  void StartAnswering();
  void WaitForRequests();

  bool SceneTick();

  // Waits until the clock is paused and the last step is worked out completely.
  // Throws if the scene stops before. Must not be called from the scene tick
  // thread.
  void WaitUntilPaused() const;

  void CreateTopics();

  void EnableViewportCamera(bool enable);

  // set enable_unreal_viewport_camera_callback_
  void SetCallbackEnableUnrealViewportCamera(
      const std::function<void(bool)>& callback);

 private:
  friend class Scene::Loader;

  Scene::Loader loader_;
  std::vector<std::unique_ptr<Actor>> actors_;
  std::vector<std::reference_wrapper<Actor>> actors_ref_;
  std::vector<std::unique_ptr<Actor>> env_actors_;
  std::vector<std::reference_wrapper<Actor>> env_actors_ref_;
  std::unordered_map<std::string, int> env_actor_index_by_id_;
  std::unordered_map<std::string, int> actor_index_by_id_;
  std::function<void(const Vector3&)> wind_velocity_updated_callback_;
  std::function<void(bool)> enable_unreal_viewport_camera_callback_;
  std::function<void()> physics_start_callback_;
  std::function<void()> physics_set_wrenches_callback_;
  std::function<void(TimeNano)> physics_step_callback_;
  std::function<void()> physics_stop_callback_;
  std::function<void(TimeNano)> step_finished_callback_;
  ScheduledExecutor executor_;
  TimeNano sim_time_ = 0;
  // Sim time of the last step whose motion, sensors and controls are all done.
  // The clock is ahead of it while a step is being worked out.
  std::atomic<TimeNano> finished_time_{0};
  Topic clock_topic_;
  bool clock_topic_registered_ = false;
  ClockSettings clock_settings_;
  SegmentationSettings segmentation_settings_;
  std::shared_ptr<SegmentationIds> segmentation_ids_ =
      std::make_shared<SegmentationIds>(SegmentationIds::Kind::kNone);
  HomeGeoPoint home_geo_point_;
  bool vr_mode_;
  TileServerSettings tile_server_settings_;
  SceneType scene_type_;
  std::string tiles_dir_;
  std::string horizon_tiles_dir_;
  float tiles_altitude_offset_;
  int tiles_lod_max_;
  int tiles_lod_min_;
  TransformTree transform_tree_;
  std::vector<std::shared_ptr<Trajectory>> trajectories_;
  const std::string& working_simulation_path_;
  std::shared_ptr<ViewportCamera> viewport_camera_;
  std::shared_ptr<GeodeticConverter> geodetic_converter_;
  std::shared_ptr<const GeneratedWorld> world_;
  std::unique_ptr<Surroundings> surroundings_;
};

// -----------------------------------------------------------------------------
// class Scene

Scene::Scene() : pimpl_(std::shared_ptr<Impl>(nullptr)) {}

Scene::Scene(const Logger& logger, const TopicManager& topic_manager,
             const std::string& parent_topic_path,
             const ServiceManager& service_manager,
             const StateManager& state_manager,
             const std::string& working_simulation_path)
    : pimpl_(std::make_shared<Impl>(logger, topic_manager, parent_topic_path,
                                    service_manager, state_manager,
                                    working_simulation_path)) {}

void Scene::LoadWithJSON(ConfigJson config_json) {
  pimpl_->LoadSceneWithJSON(config_json);
}

void Scene::Unload() { pimpl_->UnloadScene(); }

bool Scene::IsLoaded() { return pimpl_->IsLoaded(); }

const std::string& Scene::GetID() const { return pimpl_->GetID(); }

const std::vector<std::reference_wrapper<Actor>>& Scene::GetActors() const {
  return pimpl_->GetActors();
}

const std::vector<std::reference_wrapper<Actor>>& Scene::GetEnvActors() const {
  return pimpl_->GetEnvActors();
}

int Scene::GetActorIndex(const std::string& actor_id) {
  return pimpl_->GetActorIndex(actor_id);
}

int Scene::GetEnvActorIndex(const std::string& env_actor_name) {
  return pimpl_->GetEnvActorIndex(env_actor_name);
}

std::shared_ptr<const GeneratedWorld> Scene::GetWorld() const {
  return pimpl_->GetWorld();
}

void Scene::OfferLenses() { pimpl_->OfferLenses(); }

void Scene::OfferSegmentationIds() { pimpl_->OfferSegmentationIds(); }

std::shared_ptr<SegmentationIds> Scene::GetSegmentationIds() const {
  return pimpl_->GetSegmentationIds();
}

Surroundings* Scene::LetSensorsLookAround() {
  return pimpl_->LetSensorsLookAround();
}

std::shared_ptr<Trajectory> Scene::GetTrajectoryPtrByName(
    const std::string& traj_name) {
  return pimpl_->GetTrajectoryPtrByName(traj_name);
}

TransformTree* Scene::GetTransformTree() { return pimpl_->GetTransformTree(); }

std::shared_ptr<GeodeticConverter> Scene::GetGeodeticConverter() {
  return pimpl_->GetGeodeticConverter();
}

void Scene::UpdateWindVelocity() {
  return static_cast<Scene::Impl*>(pimpl_.get())->UpdateWindVelocity();
}

void Scene::SetCallbackWindVelocityUpdated(
    const std::function<void(const Vector3&)>& callback) {
  static_cast<Scene::Impl*>(pimpl_.get())
      ->SetCallbackWindVelocityUpdated(callback);
}

void Scene::SetCallbackPhysicsStart(const std::function<void()>& callback) {
  pimpl_->SetCallbackPhysicsStart(callback);
}

void Scene::SetCallbackPhysicsSetWrenches(
    const std::function<void()>& callback) {
  pimpl_->SetCallbackPhysicsSetWrenches(callback);
}

void Scene::SetCallbackPhysicsStep(
    const std::function<void(TimeNano)>& callback) {
  pimpl_->SetCallbackPhysicsStep(callback);
}

void Scene::SetCallbackPhysicsStop(const std::function<void()>& callback) {
  pimpl_->SetCallbackPhysicsStop(callback);
}

void Scene::SetCallbackStepFinished(
    const std::function<void(TimeNano)>& callback) {
  pimpl_->SetCallbackStepFinished(callback);
}

void Scene::SetCallbackTopicPublished(
    const std::function<void(const std::string&, const MessageType&,
                             const std::string&)>& callback) {
  pimpl_->SetCallbackTopicPublished(callback);
}

// SetCallbackEnableUnrealViewportCamera
void Scene::SetCallbackEnableUnrealViewportCamera(
    const std::function<void(bool)>& callback) {
  pimpl_->SetCallbackEnableUnrealViewportCamera(callback);
}

// EnableViewportCamera
void Scene::EnableViewportCamera(bool enable) {
  pimpl_->EnableViewportCamera(enable);
}

const ClockSettings& Scene::GetClockSettings() const {
  return pimpl_->GetClockSettings();
}

bool Scene::ExternalTick() { return pimpl_->SceneTick(); }

bool Scene::ExternalTick(TimeNano step_nanos) {
  SimClock::Get()->SetNextStep(step_nanos);
  return pimpl_->SceneTick();
}

const SegmentationSettings& Scene::GetSegmentationSettings() const {
  return pimpl_->GetSegmentationSettings();
}

const bool Scene::GetVRMode() const { return pimpl_->GetVRMode(); }

const TileServerSettings& Scene::GetTileServerSettings() const {
  return pimpl_->GetTileServerSettings();
}

const HomeGeoPoint& Scene::GetHomeGeoPoint() const {
  return pimpl_->GetHomeGeoPoint();
}

std::shared_ptr<ViewportCamera>& Scene::GetViewportCamera() {
  return pimpl_->GetViewportCamera();
}

const SceneType Scene::GetSceneType() const { return pimpl_->GetSceneType(); }

const bool Scene::IsSimTopicCallbackEnabled() const {
  return pimpl_->IsSimTopicCallbackEnabled();
}

const std::string Scene::GetTilesDirectory() const {
  return pimpl_->GetTilesDirectory();
}

const std::string Scene::GetHorizonTilesDirectory() const {
  return pimpl_->GetHorizonTilesDirectory();
}

const float Scene::GetTilesAltitudeOffset() const {
  return pimpl_->GetTilesAltitudeOffset();
}

const int Scene::GetTilesLodMax() const { return pimpl_->GetTilesLodMax(); }

const int Scene::GetTilesLodMin() const { return pimpl_->GetTilesLodMin(); }

const Vector3 Scene::GetWindVelocity() const {
  return pimpl_->GetWindVelocity();
}

void Scene::AddNEDTrajectory(
    const std::string& traj_name, const std::vector<float>& time,
    const std::vector<float>& pose_x, const std::vector<float>& pose_y,
    const std::vector<float>& pose_z, const std::vector<float>& pose_roll,
    const std::vector<float>& pose_pitch, const std::vector<float>& pose_yaw,
    const std::vector<float>& vel_x_lin, const std::vector<float>& vel_y_lin,
    const std::vector<float>& vel_z_lin) {
  pimpl_->AddNEDTrajectory(traj_name, time, pose_x, pose_y, pose_z, pose_roll,
                           pose_pitch, pose_yaw, vel_x_lin, vel_y_lin,
                           vel_z_lin);
}

void Scene::RegisterServiceMethod(const ServiceMethod& method,
                                  MethodHandler method_handler) {
  return static_cast<Scene::Impl*>(pimpl_.get())
      ->RegisterServiceMethod(method, method_handler);
}

void Scene::Start() {
  pimpl_->RegisterServiceMethods();
  pimpl_->BeginUpdate();     // begin all robot updates (do this before starting
                             // scene tick to make sure it finishes before the
                             // scene tick starts processing robot updates on it
                             // own thread)
  pimpl_->StartSceneTick();  // begin scene ticks
  pimpl_->StartAnswering();  // now everything behind the methods is ready
}

void Scene::Stop() {
  pimpl_->StopAnswering();  // what the methods use is about to go
  pimpl_->EndUpdate();  // stop all robot updates (do this before stopping scene
                        // tick to give robots a chance to unblock any wait
                        // loops like an external Simulink controller connection
                        // before trying stop and join scene tick thread that
                        // they are being updated on)
  pimpl_->StopSceneTick();  // stop scene ticks
  pimpl_->WaitForRequests();
  pimpl_->UnregisterAllServiceMethods();
  // TODO Scene doesn't currently manage any topics, but should consider if
  // scene should do an UnregisterAllTopics() to ensure final clean up in case
  // each component didn't unregister its own topics in its OnEndUpate().
}

// -----------------------------------------------------------------------------
// class Scene::Impl

Scene::Impl::Impl(const Logger& logger, const TopicManager& topic_manager,
                  const std::string& parent_topic_path,
                  const ServiceManager& service_manager,
                  const StateManager& state_manager,
                  const std::string& working_simulation_path)
    : ComponentWithTopicsAndServiceMethods(Constant::Component::scene, logger,
                                           topic_manager, parent_topic_path,
                                           service_manager, state_manager),
      working_simulation_path_(working_simulation_path),
      loader_(*this),
      geodetic_converter_(std::make_shared<GeodeticConverter>()) {}

void Scene::Impl::LoadSceneWithJSON(ConfigJson config_json) {
  const json& json = config_json;
  loader_.LoadSceneWithJSON(json);
}

void Scene::Impl::UnloadScene() { loader_.UnloadScene(); }

const std::vector<std::reference_wrapper<Actor>>& Scene::Impl::GetActors()
    const {
  return actors_ref_;
}

const std::vector<std::reference_wrapper<Actor>>& Scene::Impl::GetEnvActors()
    const {
  return env_actors_ref_;
}

int Scene::Impl::GetActorIndex(const std::string& actor_id) {
  auto actor_idx_itr = actor_index_by_id_.find(actor_id);
  if (actor_idx_itr != actor_index_by_id_.end()) {
    return actor_idx_itr->second;
  } else {
    return -1;
  }
}

int Scene::Impl::GetEnvActorIndex(const std::string& env_actor_name) {
  auto env_actor_idx_itr = env_actor_index_by_id_.find(env_actor_name);
  if (env_actor_idx_itr != env_actor_index_by_id_.end()) {
    return env_actor_idx_itr->second;
  } else {
    return -1;
  }
}

std::shared_ptr<Trajectory> Scene::Impl::GetTrajectoryPtrByName(
    const std::string& traj_name) {
  for (auto trajectory : trajectories_) {
    if (trajectory->GetName() == traj_name) return trajectory;
  }
  return nullptr;
}

void Scene::Impl::SetCallbackWindVelocityUpdated(
    const std::function<void(const Vector3&)>& callback) {
  wind_velocity_updated_callback_ = callback;
}

void Scene::Impl::UpdateWindVelocity() {
  std::function<void(const Vector3&)> wind_velocity_updated_func = nullptr;

  wind_velocity_updated_func = wind_velocity_updated_callback_;
  if (wind_velocity_updated_func != nullptr) {
    wind_velocity_updated_func(GetWindVelocity());
  }
}

void Scene::Impl::SetCallbackPhysicsStart(
    const std::function<void()>& callback) {
  physics_start_callback_ = callback;
}

void Scene::Impl::SetCallbackPhysicsSetWrenches(
    const std::function<void()>& callback) {
  physics_set_wrenches_callback_ = callback;
}

void Scene::Impl::SetCallbackPhysicsStep(
    const std::function<void(TimeNano)>& callback) {
  physics_step_callback_ = callback;
}

void Scene::Impl::SetCallbackPhysicsStop(
    const std::function<void()>& callback) {
  physics_stop_callback_ = callback;
}

void Scene::Impl::SetCallbackStepFinished(
    const std::function<void(TimeNano)>& callback) {
  step_finished_callback_ = callback;
}

void Scene::Impl::SetCallbackTopicPublished(
    const std::function<void(const std::string&, const MessageType&,
                             const std::string&)>& callback) {
  topic_manager_.SetCallbackTopicPublished(callback);
}

void Scene::Impl::SetCallbackEnableUnrealViewportCamera(
    const std::function<void(bool)>& callback) {
  enable_unreal_viewport_camera_callback_ = callback;
}

void Scene::Impl::EnableViewportCamera(bool enable) {
  if (enable && !viewport_camera_) {
    auto topic_path_ = parent_topic_path_ + "/interactive/sensors";
    viewport_camera_ = std::make_shared<ViewportCamera>(
        "viewport_camera", "ViewportCamera", logger_, topic_manager_,
        topic_path_, service_manager_, state_manager_);
    enable_unreal_viewport_camera_callback_(true);
  } else if (!enable && viewport_camera_) {
    viewport_camera_ = nullptr;
    enable_unreal_viewport_camera_callback_(false);
  }
}

const ClockSettings& Scene::Impl::GetClockSettings() const {
  return clock_settings_;
}

const SegmentationSettings& Scene::Impl::GetSegmentationSettings() const {
  return segmentation_settings_;
}

const bool Scene::Impl::GetVRMode() const { return vr_mode_; }

const TileServerSettings& Scene::Impl::GetTileServerSettings() const {
  return tile_server_settings_;
}

const HomeGeoPoint& Scene::Impl::GetHomeGeoPoint() const {
  return home_geo_point_;
}

std::shared_ptr<ViewportCamera>& Scene::Impl::GetViewportCamera() {
  return viewport_camera_;
}

const SceneType Scene::Impl::GetSceneType() const { return scene_type_; }

const bool Scene::Impl::IsSimTopicCallbackEnabled() const {
  return topic_manager_.IsTopicPublishedCallbackEnabled();
}

const std::string Scene::Impl::GetTilesDirectory() const { return tiles_dir_; }

const std::string Scene::Impl::GetHorizonTilesDirectory() const {
  return horizon_tiles_dir_;
}

const float Scene::Impl::GetTilesAltitudeOffset() const {
  return tiles_altitude_offset_;
}

const int Scene::Impl::GetTilesLodMax() const { return tiles_lod_max_; }

const int Scene::Impl::GetTilesLodMin() const { return tiles_lod_min_; }

void Scene::Impl::AddNEDTrajectory(
    const std::string& traj_name, const std::vector<float>& time,
    const std::vector<float>& pose_x, const std::vector<float>& pose_y,
    const std::vector<float>& pose_z, const std::vector<float>& pose_roll,
    const std::vector<float>& pose_pitch, const std::vector<float>& pose_yaw,
    const std::vector<float>& vel_x_lin, const std::vector<float>& vel_y_lin,
    const std::vector<float>& vel_z_lin) {
  std::shared_ptr<Trajectory> trajectory(new Trajectory(logger_));
  trajectory->Load(traj_name, time, pose_x, pose_y, pose_z, pose_roll,
                   pose_pitch, pose_yaw, vel_x_lin, vel_y_lin, vel_z_lin);
  trajectories_.push_back(trajectory);
}

TransformTree* Scene::Impl::GetTransformTree() { return &transform_tree_; }

std::shared_ptr<GeodeticConverter> Scene::Impl::GetGeodeticConverter() {
  return geodetic_converter_;
}

void Scene::Impl::StartSceneTick() {
  // Start StateManager before scene tick to be ready to connect on first tick
  state_manager_.Start();

  std::function<void()> start_physics_func = nullptr;
  start_physics_func = physics_start_callback_;
  if (start_physics_func != nullptr) {
    start_physics_func();
  }

  sim_time_ = SimClock::Get()->NowSimNanos();
  finished_time_ = sim_time_;
  for (auto& actor : env_actors_) {
    if (actor->GetType() == ActorType::kEnvActor)
      static_cast<EnvActor&>(*actor).StartPathAt(1e-9 * sim_time_);
  }

  // Engine-driven and external-clock modes run SceneTick() from a host loop.
  if (clock_settings_.type == ClockType::kEngineDriven ||
      clock_settings_.type == ClockType::kExternalClock) {
    return;
  }

  // Bind callback with implicit argument "this"
  executor_.Initialize(std::bind(&Scene::Impl::SceneTick, this),
                       clock_settings_.scene_tick_period);
  executor_.Start();
}

void Scene::Impl::StopSceneTick() {
  // Stop StateManager before scene tick to break NNG receive loops
  state_manager_.Stop();

  if (clock_settings_.type != ClockType::kEngineDriven &&
      clock_settings_.type != ClockType::kExternalClock) {
    executor_.Stop();
  }
}

void Scene::Impl::CreateTopics() {
  constexpr TimeNano kNanosPerSecond = 1000000000LL;
  const int frequency =
      clock_settings_.scene_tick_period > 0
          ? static_cast<int>(kNanosPerSecond /
                             clock_settings_.scene_tick_period)
          : 0;
  clock_topic_ = Topic("clock", topic_path_, TopicType::kPublished, frequency,
                       MessageType::kClock);
  topic_manager_.RegisterTopic(clock_topic_);
  clock_topic_registered_ = true;
}

void Scene::Impl::OnBeginUpdate() {
  for (auto& actor : actors_) {
    if (actor->GetType() == ActorType::kRobot) {
      auto& robot = static_cast<Robot&>(*actor);
      robot.BeginUpdate();
    }
  }

  for (auto& env_actor : env_actors_) {
    if (env_actor->GetType() == ActorType::kEnvActor) {
      auto& env_actor_temp = static_cast<EnvActor&>(*env_actor);
      env_actor_temp.BeginUpdate();
    }
  }
}

void Scene::Impl::OnEndUpdate() {
  for (auto& actor : actors_) {
    if (actor->GetType() == ActorType::kRobot) {
      auto* controller = static_cast<Robot&>(*actor).GetController();
      if (controller != nullptr) controller->CancelLastTask();
    }
  }

  // Unblock physics before robot shutdown takes locks needed by the tick.
  if (physics_stop_callback_ != nullptr) physics_stop_callback_();

  for (auto& actor : actors_) {
    if (actor->GetType() == ActorType::kRobot) {
      auto& robot = static_cast<Robot&>(*actor);
      robot.EndUpdate();
    }
  }

  for (auto& env_actor : env_actors_) {
    if (env_actor->GetType() == ActorType::kEnvActor) {
      auto& env_actor_temp = static_cast<EnvActor&>(*env_actor);
      env_actor_temp.EndUpdate();
    }
  }
}

std::string Scene::Impl::SimGetClockType() {
  switch (clock_settings_.type) {
    case ClockType::kSteppable:
      return Constant::Config::steppable;
    case ClockType::kRealTime:
      return Constant::Config::real_time;
    case ClockType::kEngineDriven:
      return Constant::Config::engine_driven;
    case ClockType::kExternalClock:
      return Constant::Config::external_clock;
    default:
      return "unknown";
  }
}

TimeNano Scene::Impl::SimGetTime() { return sim_time_; }

std::string Scene::Impl::SimPause(bool do_pause) {
  if (clock_settings_.type != ClockType::kSteppable) {
    logger_.LogError(name_, "This clock type doesn't support SimPause.");
    throw Error("This clock type doesn't support SimPause.");
  }
  // TODO Should this wait to get confirmation that all external components
  // (like Unreal) have also paused before returning?
  TimeNano result_time;
  if (do_pause) {
    SimClock::Get()->SimPause(true);
    result_time = SimClock::Get()->NowSimNanos();
    return "Sim time paused at t = " + std::to_string(result_time);
  } else {
    result_time = SimClock::Get()->NowSimNanos();
    SimClock::Get()->SimPause(false);
    return "Sim time resumed from t = " + std::to_string(result_time);
  }
}

bool Scene::Impl::IsSimPaused() { return SimClock::Get()->IsPaused(); }

void Scene::Impl::WaitUntilPaused() const {
  // TODO Add a thread check to prevent this wait loop causing a deadlock if
  // this method was called from the scene tick thread.
  while (!SimClock::Get()->IsPaused() ||
         finished_time_ != SimClock::Get()->NowSimNanos()) {
    if (!IsUpdating()) throw Error("The scene was stopped.");
    std::this_thread::yield();
  }
}

TimeNano Scene::Impl::ContinueForSimTime(TimeNano delta_time,
                                         bool wait_until_complete) {
  if (clock_settings_.type != ClockType::kSteppable) {
    logger_.LogError(name_,
                     "This clock type doesn't support ContinueForSimTime.");
    throw Error("This clock type doesn't support ContinueForSimTime.");
  }

  std::string info_msg = "Continuing sim time for " +
                         std::to_string(delta_time) +
                         " ns, and then will pause.";
  logger_.LogVerbose(name_, info_msg.c_str());

  SimClock::Get()->ContinueForSimTime(delta_time);
  if (wait_until_complete) {
    logger_.LogVerbose(name_,
                       "Waiting for target sim time duration to complete.");
    WaitUntilPaused();
  }

  return SimClock::Get()->NowSimNanos();
}

TimeNano Scene::Impl::ContinueUntilSimTime(TimeNano target_time,
                                           bool wait_until_complete) {
  if (clock_settings_.type != ClockType::kSteppable) {
    logger_.LogError(name_,
                     "This clock type doesn't support ContinueUntilSimTime.");
    throw Error("This clock type doesn't support ContinueUntilSimTime.");
  }

  std::string info_msg = "Continuing sim time until " +
                         std::to_string(target_time) +
                         " ns, and then will pause.";
  logger_.LogVerbose(name_, info_msg.c_str());

  SimClock::Get()->ContinueUntilSimTime(target_time);

  if (wait_until_complete) {
    logger_.LogVerbose(name_, "Waiting to reach target sim time.");
    WaitUntilPaused();
  }

  return SimClock::Get()->NowSimNanos();
}

TimeNano Scene::Impl::ContinueForNSteps(int n_steps, bool wait_until_complete) {
  if (clock_settings_.type != ClockType::kSteppable) {
    logger_.LogError(name_,
                     "This clock type doesn't support ContinueForNSteps.");
    throw Error("This clock type doesn't support ContinueForNSteps.");
  }
  std::string info_msg = "Continuing sim time for " + std::to_string(n_steps) +
                         " steps, and then will pause.";
  logger_.LogVerbose(name_, info_msg.c_str());

  SimClock::Get()->ContinueForNBaseSteps(n_steps);

  if (wait_until_complete) {
    logger_.LogVerbose(name_, "Waiting to reach target sim step.");
    WaitUntilPaused();
  }

  return SimClock::Get()->NowSimNanos();
}

TimeNano Scene::Impl::ContinueForSingleStep(bool wait_until_complete) {
  if (clock_settings_.type != ClockType::kSteppable) {
    logger_.LogError(name_,
                     "This clock type doesn't support ContinueForSingleStep.");
    throw Error("This clock type doesn't support ContinueForSingleStep.");
  }

  logger_.LogVerbose(name_, "Single step sim time and then pause.");

  SimClock::Get()->ContinueForSingleStep();

  if (wait_until_complete) {
    logger_.LogVerbose(name_, "Waiting for sim step to complete.");
    WaitUntilPaused();
  }

  return SimClock::Get()->NowSimNanos();
}

json Scene::Impl::Step(TimeNano dt_ns) {
  if (clock_settings_.type != ClockType::kSteppable) {
    logger_.LogError(name_, "This clock type doesn't support Step.");
    throw Error("This clock type doesn't support Step.");
  }

  // Advance sim time and wait for completion
  SimClock::Get()->ContinueForSimTime(dt_ns);
  WaitUntilPaused();

  TimeNano current_sim_time = SimClock::Get()->NowSimNanos();

  // Build response with per-drone state and events
  json robots = json::object();
  for (auto& actor : actors_) {
    if (actor->GetType() == ActorType::kRobot) {
      auto& robot = static_cast<Robot&>(*actor);
      const auto& kin = robot.GetKinematics();
      const Vector3 wind = robot.GetEnvironment().GetWindVelocity();

      json state = json{{"position",
                         {{"x", kin.pose.position.x()},
                          {"y", kin.pose.position.y()},
                          {"z", kin.pose.position.z()}}},
                        {"orientation",
                         {{"w", kin.pose.orientation.w()},
                          {"x", kin.pose.orientation.x()},
                          {"y", kin.pose.orientation.y()},
                          {"z", kin.pose.orientation.z()}}},
                        {"linear_velocity",
                         {{"x", kin.twist.linear.x()},
                          {"y", kin.twist.linear.y()},
                          {"z", kin.twist.linear.z()}}},
                        {"angular_velocity",
                         {{"x", kin.twist.angular.x()},
                          {"y", kin.twist.angular.y()},
                          {"z", kin.twist.angular.z()}}},
                        {"wind_velocity",
                         {{"x", wind.x()}, {"y", wind.y()}, {"z", wind.z()}}}};

      json events = robot.DrainStepEvents();

      robots[robot.GetID()] = json{{"state", state}, {"events", events}};
    }
  }

  return json{{"sim_time_ns", current_sim_time}, {"robots", robots}};
}

std::vector<std::string> Scene::Impl::SimGetActors() {
  std::vector<std::string> actor_ids = {};
  for (const auto& actor : actors_) {
    const auto actor_id = actor->GetID();
    actor_ids.push_back(actor_id);
  }
  return actor_ids;
}

bool Scene::Impl::ImportNEDTrajectory(
    const std::string& traj_name, const std::vector<float>& time,
    const std::vector<float>& pose_x, const std::vector<float>& pose_y,
    const std::vector<float>& pose_z, const std::vector<float>& pose_roll,
    const std::vector<float>& pose_pitch, const std::vector<float>& pose_yaw,
    const std::vector<float>& vel_x_lin, const std::vector<float>& vel_y_lin,
    const std::vector<float>& vel_z_lin) {
  if (GetTrajectoryPtrByName(traj_name) == nullptr) {
    AddNEDTrajectory(traj_name, time, pose_x, pose_y, pose_z, pose_roll,
                     pose_pitch, pose_yaw, vel_x_lin, vel_y_lin, vel_z_lin);
    return true;
  }

  logger_.LogWarning(name_,
                     "'%s' was not imported. A duplicate trajectory name "
                     "already exists.",
                     traj_name.c_str());
  return false;
}

EnvActor* Scene::Impl::FindEnvActor(const std::string& env_actor_name) {
  const int index = GetEnvActorIndex(env_actor_name);
  if (index >= 0 && env_actors_[index]->GetType() == ActorType::kEnvActor)
    return static_cast<EnvActor*>(env_actors_[index].get());
  logger_.LogWarning(name_, "There is no environment actor '%s'.",
                     env_actor_name.c_str());
  return nullptr;
}

bool Scene::Impl::SetEnvActorTrajectory(const std::string& env_actor_name,
                                        const std::string& traj_name,
                                        float time_offset, float x_offset,
                                        float y_offset, float z_offset,
                                        float roll_offset, float pitch_offset,
                                        float yaw_offset, bool to_loop) {
  EnvActor* env_actor = FindEnvActor(env_actor_name);
  if (env_actor == nullptr) return false;
  const auto trajectory = GetTrajectoryPtrByName(traj_name);
  if (trajectory == nullptr) {
    logger_.LogWarning(name_,
                       "'%s' keeps its trajectory, because there is none with "
                       "the name '%s'.",
                       env_actor_name.c_str(), traj_name.c_str());
    return false;
  }
  env_actor->SetTrajectory(trajectory, to_loop, time_offset, x_offset, y_offset,
                           z_offset, roll_offset, pitch_offset, yaw_offset);
  return true;
}

bool Scene::Impl::SetEnvActorLinkRotAngle(const std::string& env_actor_name,
                                          const std::string& link_name,
                                          float angle_deg) {
  EnvActor* env_actor = FindEnvActor(env_actor_name);
  return env_actor != nullptr &&
         env_actor->SetLinkRotationAngle(link_name, angle_deg);
}

bool Scene::Impl::SetEnvActorLinkRotRate(const std::string& env_actor_name,
                                         const std::string& link_name,
                                         float rotation_deg_per_sec) {
  EnvActor* env_actor = FindEnvActor(env_actor_name);
  return env_actor != nullptr &&
         env_actor->SetLinkRotationRate(link_name, rotation_deg_per_sec);
}

bool Scene::Impl::SetWindVelocity(float v_x, float v_y, float v_z) {
  Environment::wind_velocity = Vector3(v_x, v_y, v_z);
  UpdateWindVelocity();
  return true;
}

Vector3 Scene::Impl::GetWindVelocity() { return Environment::wind_velocity; }

json Scene::Impl::GetWorldInfo() {
  return world_ != nullptr ? world_->Describe() : json();
}

std::string Scene::Impl::CallBackAfter(int t_secs) {
  std::this_thread::sleep_for(std::chrono::seconds(t_secs));
  const auto& msg = "Returning after" + std::to_string(t_secs) + " seconds.";
  return msg;
}

//! Helper method to register internal and external Service Methods
void Scene::Impl::RegisterServiceMethod(const ServiceMethod& method,
                                        MethodHandler method_handler) {
  auto method_name = method.GetName();
  auto params_list = method.GetParamsList();
  // Re-use topic path to create a unique name for the
  // service method; Added to keep the naming consistent throughout even if
  // there will atmost be only one instance of Scene
  auto unique_method_name = topic_path_ + "/" + method_name;
  auto unique_method = ServiceMethod(unique_method_name, params_list);

  service_manager_.RegisterMethod(unique_method, method_handler);
}

//! Register Service Methods offered by the Scene Class
void Scene::Impl::RegisterServiceMethods() {
  auto sim_get_clock_type = ServiceMethod("GetSimClockType", {""});
  auto sim_get_clock_type_handler = sim_get_clock_type.CreateMethodHandler(
      &Scene::Impl::SimGetClockType, *this);
  RegisterServiceMethod(sim_get_clock_type, sim_get_clock_type_handler);

  auto sim_get_time = ServiceMethod("GetSimTime", {""});
  auto sim_get_time_handler =
      sim_get_time.CreateMethodHandler(&Scene::Impl::SimGetTime, *this);
  RegisterServiceMethod(sim_get_time, sim_get_time_handler);

  auto sim_pause = ServiceMethod("Pause", {"do_pause"});
  auto sim_pause_handler =
      sim_pause.CreateMethodHandler(&Scene::Impl::SimPause, *this);
  RegisterServiceMethod(sim_pause, sim_pause_handler);

  auto is_sim_paused = ServiceMethod("IsPaused", {""});
  auto is_sim_paused_handler =
      is_sim_paused.CreateMethodHandler(&Scene::Impl::IsSimPaused, *this);
  RegisterServiceMethod(is_sim_paused, is_sim_paused_handler);

  auto continue_for_simtime = ServiceMethod(
      "ContinueForSimTime", {"delta_time", "wait_until_complete"});
  auto continue_for_simtime_handler = continue_for_simtime.CreateMethodHandler(
      &Scene::Impl::ContinueForSimTime, *this);
  RegisterServiceMethod(continue_for_simtime, continue_for_simtime_handler);

  auto continue_until_simtime = ServiceMethod(
      "ContinueUntilSimTime", {"target_time", "wait_until_complete"});
  auto continue_until_simtime_handler =
      continue_until_simtime.CreateMethodHandler(
          &Scene::Impl::ContinueUntilSimTime, *this);
  RegisterServiceMethod(continue_until_simtime, continue_until_simtime_handler);

  auto continue_for_n_steps =
      ServiceMethod("ContinueForNSteps", {"n_steps", "wait_until_complete"});
  auto continue_for_n_steps_handler = continue_for_n_steps.CreateMethodHandler(
      &Scene::Impl::ContinueForNSteps, *this);
  RegisterServiceMethod(continue_for_n_steps, continue_for_n_steps_handler);

  auto single_step =
      ServiceMethod("ContinueForSingleStep", {"wait_until_complete"});
  auto single_step_handler = single_step.CreateMethodHandler(
      &Scene::Impl::ContinueForSingleStep, *this);
  RegisterServiceMethod(single_step, single_step_handler);

  auto sim_get_actors = ServiceMethod("ListActors", {""});
  auto sim_get_actors_handler =
      sim_get_actors.CreateMethodHandler(&Scene::Impl::SimGetActors, *this);
  RegisterServiceMethod(sim_get_actors, sim_get_actors_handler);

  auto import_ned_trajectory = ServiceMethod(
      "ImportNEDTrajectory",
      {"traj_name", "time", "pose_x", "pose_y", "pose_z", "pose_roll",
       "pose_pitch", "pose_yaw", "vel_x_lin", "vel_y_lin", "vel_z_lin"});
  auto import_ned_trajectory_handler =
      import_ned_trajectory.CreateMethodHandler(
          &Scene::Impl::ImportNEDTrajectory, *this);
  RegisterServiceMethod(import_ned_trajectory, import_ned_trajectory_handler);

  auto set_trajectory = ServiceMethod(
      "SetEnvActorTrajectory",
      {"env_actor_name", "traj_name", "time_offset", "x_offset", "y_offset",
       "z_offset", "roll_offset", "pitch_offset", "yaw_offset", "to_loop"});
  auto set_trajectory_handler = set_trajectory.CreateMethodHandler(
      &Scene::Impl::SetEnvActorTrajectory, *this);
  RegisterServiceMethod(set_trajectory, set_trajectory_handler);

  auto set_link_angle = ServiceMethod(
      "SetEnvActorLinkRotAngle", {"env_actor_name", "link_name", "angle_deg"});
  auto set_link_angle_handler = set_link_angle.CreateMethodHandler(
      &Scene::Impl::SetEnvActorLinkRotAngle, *this);
  RegisterServiceMethod(set_link_angle, set_link_angle_handler);

  auto set_link_rate =
      ServiceMethod("SetEnvActorLinkRotRate",
                    {"env_actor_name", "link_name", "rotation_deg_per_sec"});
  auto set_link_rate_handler = set_link_rate.CreateMethodHandler(
      &Scene::Impl::SetEnvActorLinkRotRate, *this);
  RegisterServiceMethod(set_link_rate, set_link_rate_handler);

  auto set_wind_vel = ServiceMethod("SetWindVelocity", {"v_x", "v_y", "v_z"});
  auto set_wind_vel_handler =
      set_wind_vel.CreateMethodHandler(&Scene::Impl::SetWindVelocity, *this);
  RegisterServiceMethod(set_wind_vel, set_wind_vel_handler);

  auto get_wind_vel = ServiceMethod("GetWindVelocity", {""});
  auto get_wind_vel_handler =
      get_wind_vel.CreateMethodHandler(&Scene::Impl::GetWindVelocity, *this);
  RegisterServiceMethod(get_wind_vel, get_wind_vel_handler);

  auto get_world_info = ServiceMethod("GetWorldInfo", {""});
  auto get_world_info_handler =
      get_world_info.CreateMethodHandler(&Scene::Impl::GetWorldInfo, *this);
  RegisterServiceMethod(get_world_info, get_world_info_handler);

  // Pull API: Step advances sim and returns bundled state + events
  auto step = ServiceMethod("Step", {"dt_ns"});
  auto step_handler = step.CreateMethodHandler(&Scene::Impl::Step, *this);
  RegisterServiceMethod(step, step_handler);
}

void Scene::Impl::UnregisterAllServiceMethods() {
  service_manager_.UnregisterAllMethods();
}

void Scene::Impl::StopAnswering() { service_manager_.StopAnswering(); }

void Scene::Impl::StartAnswering() { service_manager_.StartAnswering(); }

void Scene::Impl::WaitForRequests() {
  if (!service_manager_.WaitForRequests(std::chrono::seconds(3))) {
    logger_.LogWarning(name_, "A request goes on although the scene ends.");
  }
}

void Scene::Impl::OfferLenses() {
  for (auto& actor : actors_) {
    if (actor->GetType() != ActorType::kRobot) continue;
    for (Sensor& sensor : static_cast<Robot&>(*actor).GetSensors()) {
      if (sensor.GetType() == SensorType::kCamera)
        static_cast<Camera&>(sensor).OfferLens();
    }
  }
}

void Scene::Impl::OfferSegmentationIds() {
  // Always in the same order, so that an object has the same ID with and
  // without graphics if each has its own one
  if (world_ != nullptr) {
    segmentation_ids_->Add("Ground");
    for (const WorldThing& thing : world_->things)
      segmentation_ids_->Add(thing.name);
  }
  for (const auto& actor : env_actors_) segmentation_ids_->Add(actor->GetID());
  for (const auto& actor : actors_) segmentation_ids_->Add(actor->GetID());

  // Whether a name is that of an object or of its owner makes no difference
  // here. Every object has only one.
  const auto ids = segmentation_ids_;
  auto set_id = ServiceMethod(
      "SetSegmentationIDByName",
      {"mesh_name", "segmentation_id", "is_name_regex", "use_owner_name"});
  std::function<bool(const std::string&, int, bool, bool)> set =
      [ids](const std::string& name, int id, bool is_regex, bool) {
        return ids->Set(name, id, is_regex);
      };
  RegisterServiceMethod(set_id, set_id.CreateMethodHandler(set));

  auto get_id =
      ServiceMethod("GetSegmentationIDByName", {"mesh_name", "use_owner_name"});
  std::function<int(const std::string&, bool)> get =
      [ids](const std::string& name, bool) { return ids->Get(name); };
  RegisterServiceMethod(get_id, get_id.CreateMethodHandler(get));

  auto get_all_ids = ServiceMethod("GetSegmentationIDMap", {});
  std::function<json()> get_all = [ids] { return json(ids->GetAll()); };
  RegisterServiceMethod(get_all_ids, get_all_ids.CreateMethodHandler(get_all));

  auto list_objects = ServiceMethod("ListObjects", {"name"});
  std::function<std::vector<std::string>(const std::string&)> find =
      [ids](const std::string& regex) { return ids->Find(regex); };
  RegisterServiceMethod(list_objects, list_objects.CreateMethodHandler(find));
}

Surroundings* Scene::Impl::LetSensorsLookAround() {
  std::vector<Robot*> robots;
  for (auto& actor : actors_) {
    if (actor->GetType() != ActorType::kRobot) continue;
    auto& robot = static_cast<Robot&>(*actor);
    for (const Sensor& sensor : robot.GetSensors()) {
      if (sensor.IsEnabled() && sensor.LooksAround()) {
        robots.push_back(&robot);
        break;
      }
    }
  }
  if (robots.empty()) return nullptr;

  surroundings_ = std::make_unique<Surroundings>(segmentation_ids_);
  auto& things = surroundings_->GetThings();
  if (world_ != nullptr) {
    std::vector<const EnvActor*> movers;
    for (const auto& mover : world_->movers) {
      const int index = env_actor_index_by_id_.at(mover.name);
      movers.push_back(static_cast<const EnvActor*>(env_actors_[index].get()));
    }
    const auto get_step = [movers](int mover) {
      const auto way = movers[mover]->GetLastWay();
      const auto state = movers[mover]->GetState();
      MoverStep step;
      step.place = MovingPlace(way.start, way.end);
      step.end_time = state.time;
      step.start_time = state.time - way.duration;
      step.end_way = state.way_length;
      step.start_way =
          state.way_length - (step.place.end - step.place.start).norm();
      return step;
    };
    surroundings_->Add(
        std::make_shared<WorldSurfaces>(world_, get_step, &things));
  }
  for (Robot* robot : robots) robot->LetSensorsLookAt(surroundings_.get());
  return surroundings_.get();
}

// Main scene tick loop to move simulation robots over each sim clock time step
bool Scene::Impl::SceneTick() {
  if (state_manager_.IsDistributed() && !state_manager_.IsConnected()) {
    state_manager_.ConnectSims();
  }

  // 1. Step sim clock to start process of moving sim time forward
  if (clock_settings_.type == ClockType::kSteppable &&
      state_manager_.IsDistributed() && !state_manager_.IsClockSource()) {
    TimeNano sim_time = state_manager_.ReceiveSimTime();
    SimClock::Get()->SetNextSimTime(sim_time);
  }

  SimClock::Get()->Step();
  TimeNano new_sim_time = SimClock::Get()->NowSimNanos();
  TimeNano sim_dt_nanos = new_sim_time - sim_time_;
  sim_time_ = new_sim_time;

  // Mark the step as finished on every way out, also after an error, so that
  // nobody waits for it forever.
  struct FinishStep {
    std::atomic<TimeNano>& finished_time;
    TimeNano time;
    ~FinishStep() { finished_time = time; }
  } finish_step{finished_time_, new_sim_time};

  // Publish the authoritative simulator clock from the same tick that stamps
  // sensor samples. Clients must not poll GetSimTime to drive ROS /clock: a
  // blocked service request would otherwise stop time for every use_sim_time
  // node even though the simulation itself is still running.
  topic_manager_.PublishTopic(clock_topic_, ClockMessage(sim_time_));

  if (clock_settings_.type == ClockType::kSteppable &&
      state_manager_.IsDistributed() && state_manager_.IsClockSource()) {
    state_manager_.SendSimTime(sim_time_);
  }

  // If sim time has advanced by a new dt, the world state is now "dirty" and
  // the physics world needs to advance to catch up to the new sim time.
  if (sim_dt_nanos > 0) {
    try {
      // Update the kinematics of each env_actor before robots so that they will
      // be in the right positions for the robots to sense them.
      for (auto& env_actor : env_actors_) {
        if (env_actor->GetType() == ActorType::kEnvActor) {
          auto& env_actor_temp = static_cast<EnvActor&>(*env_actor);

          env_actor_temp.UpdateKinematics(1e-9 * sim_time_);
        }
      }
    } catch (const Error& e) {
      logger_.LogError(name_, "Error while updating EnvActor kinematics: %s",
                       e.what());
    } catch (const std::exception& e) {
      logger_.LogError(name_, "Error while updating EnvActor kinematics: %s",
                       e.what());
    } catch (...) {
      logger_.LogError(name_,
                       "Unknown exception while updating EnvActor kinematics");
    }

    try {
      // 2. Step physics:
      // Update each actor's corresponding physics body's kinematics to catch
      // up to the new sim time based on the wrenches that had been previously
      // set and applied over this dt period.
      std::function<void(TimeNano dt_nanos)> step_physics_func = nullptr;
      step_physics_func = physics_step_callback_;
      if (step_physics_func != nullptr) {
        // Physics Body's Wrench -> Kinematics
        step_physics_func(sim_dt_nanos);
      }

      // Send/receive physics state between distributed instances
      if (state_manager_.IsDistributed()) {
        state_manager_.SynchronizePhysicsState(sim_time_);
      }

      // 3. Environment and sensors:
      // After kinematics have been updated, update each actor's environment
      // to match the new state, and then update the sensor state to match the
      // new environments.
      for (auto& actor : actors_) {
        if (actor->GetType() == ActorType::kRobot) {
          auto& robot = static_cast<Robot&>(*actor);

          // Skip processing any non-local robots for distributed instances
          if (state_manager_.IsDistributed() &&
              !state_manager_.IsLocalRobot(robot.GetID())) {
            continue;
          }

          // Kinematics -> Environment Conditions
          // Pass sim_dt_nanos to move the gusts at the robot on
          robot.UpdateEnvironment(sim_dt_nanos);

          // Kin/Env -> Sensor Values
          // Pass sim_time_ for timestamps, sim_dt_nanos_ for filtering/noise
          robot.UpdateSensors(sim_time_, sim_dt_nanos);
        }
      }

      // After updating physics, environment, and sensor states, the world
      // state is now "clean" at t = sim_time_.

      // 4. Control and actuators:
      // After sensor outputs have been updated, the controllers can calculate
      // new commands to be applied at t = sim_time_ for the next dt period.
      // After control commands are updated, set the actuator outputs to
      // match.
      for (auto& actor : actors_) {
        if (actor->GetType() == ActorType::kRobot) {
          auto& robot = static_cast<Robot&>(*actor);

          // Skip processing any non-local robots for distributed instances
          if (state_manager_.IsDistributed() &&
              !state_manager_.IsLocalRobot(robot.GetID())) {
            continue;
          }

          // Sensor Values -> FC -> PWM
          // Don't pass time params, controllers generally manage their own time
          robot.UpdateControlInput();

          // PWM/Environment -> Thrust -> Wrench
          // Pass sim_time_ for timestamps, sim_dt_nanos_ for filtering/noise
          robot.UpdateActuators(sim_time_, sim_dt_nanos);
        }
      }

      // 5. Set wrenches on physics bodies
      // After the actuator outputs are updated, set their wrenches on the
      // physics bodies to be applied at the next physics step.
      std::function<void()> set_wrenches_physics_func = nullptr;
      set_wrenches_physics_func = physics_set_wrenches_callback_;
      if (step_physics_func != nullptr) {
        set_wrenches_physics_func();  // Store Wrench on physics bodies
      }

      // 6. Let the renderer capture the finished step
      if (step_finished_callback_ != nullptr) {
        step_finished_callback_(sim_time_);
      }

      // // This is just for test logging the ticks
      // if (sim_dt_nanos > 0) {
      //   auto& robot1 = static_cast<Robot&>(*(actors_[0]));
      //   auto kin = robot1.GetKinematics();
      //   auto rpy = TransformUtils::ToRPY(kin.pose.orientation);
      //   logger_.LogVerbose(
      //       name_,
      //       "simtime: %lld, (%f), "
      //       "xyz: %f, %f, %f, rpy: %f, %f, %f, "
      //       "vlin_xyz: %f, %f, %f, vang_xyz: %f, %f, %f",
      //       sim_time_, executor_.GetSleepTimeAve(), kin.pose.position.x(),
      //       kin.pose.position.y(), kin.pose.position.z(),
      //       TransformUtils::ToDegrees(rpy.x()),
      //       TransformUtils::ToDegrees(rpy.y()),
      //       TransformUtils::ToDegrees(rpy.z()), kin.twist.linear.x(),
      //       kin.twist.linear.y(), kin.twist.linear.z(),
      //       kin.twist.angular.x(), kin.twist.angular.y(),
      //       kin.twist.angular.z());
      // }  // end logging
    } catch (const Error& e) {
      logger_.LogError(name_, "Error occured while ticking scene: %s",
                       e.what());
      return false;  // respond as abnormal operation to scheduled executor
    } catch (const std::exception& e) {
      logger_.LogError(name_, "std::exception occured while ticking scene: %s",
                       e.what());
      return false;  // respond as abnormal operation to scheduled executor
    } catch (...) {
      logger_.LogError(name_, "Unknown exception occurred while ticking scene");
      return false;  // respond as abnormal operation to scheduled executor
    }
  }

  return true;  // respond as normal operation to scheduled executor
}

// -----------------------------------------------------------------------------
// class Scene::Loader

namespace {

// How much room a drone needs from above wherever its nose shows, or 0 if it
// has no rotors
double GetSizeOverRotors(const Robot& robot) {
  double farthest = 0.0;
  for (const Actuator& actuator : robot.GetActuators()) {
    if (actuator.GetType() != ActuatorType::kRotor) continue;
    const auto& rotor = static_cast<const Rotor&>(actuator);
    const auto& refframe = static_cast<const TransformTree::RefFrame&>(rotor);
    Pose pose;
    refframe.GetTransformTree()->Convert(pose, refframe, robot, &pose);
    farthest = std::max<double>(
        farthest, pose.position.head<2>().norm() +
                      0.5f * rotor.GetRotorSettings().propeller_diameter);
  }
  return 2.0 * farthest;
}

// A generated world has things in places that nobody knows who writes a scene
// file. Vehicles that start in one of them would never get out.
void CheckStart(const Robot& robot, const GeneratedWorld& world) {
  constexpr double kSmallest = 0.2;  // m, without rotors
  constexpr double kDeepest = 0.25;  // m, contacts lift it out of the ground
  const Eigen::Vector3d place =
      robot.GetKinematics().pose.position.cast<double>();
  std::ostringstream problem;
  const double below = place.z() - world.GetFloor(place.x(), place.y());
  const std::string thing =
      world.FindThingAt(place, std::max(kSmallest, GetSizeOverRotors(robot)));
  if (world.is_indoors && !world.area.contains(place))
    problem << "outside of the building";
  else if (below > kDeepest)
    problem << std::fixed << std::setprecision(1) << below
            << " m below the ground";
  else if (!thing.empty())
    problem << "in '" << thing << "'";
  else
    return;
  problem.unsetf(std::ios::floatfield);
  problem << std::setprecision(6) << " of the generated world, at " << place.x()
          << " " << place.y() << " " << place.z();
  throw Error("The robot '" + robot.GetID() + "' starts " + problem.str() +
              ". It needs another 'origin', or the world another 'seed'.");
}

// Robots with wheels always stay level and at the height where they landed
void TellIfHilly(const Robot& robot, GeneratedWorld* world) {
  constexpr double kFlat = 0.1;  // m
  const auto [highest, lowest] = std::minmax_element(
      world->ground.depths.begin(), world->ground.depths.end());
  if (!robot.HasWheels() || world->ground.depths.empty() ||
      *lowest - *highest < kFlat)
    return;
  world->remarks.push_back("The robot '" + robot.GetID() +
                           "' has wheels, which only roll on flat ground, but "
                           "this world has hills.");
}

}  // namespace

Scene::Loader::Loader(Scene::Impl& impl) : impl_(impl) {}

// Loads scene and actors straight from provided json instead of off the disk

void Scene::Loader::LoadSceneWithJSON(const json& json) {
  // Load scene ID
  LoadID(json);

  // Load home geo point for load_actors() to use it below
  LoadHomeGeoPoint(json);
  impl_.geodetic_converter_->setHome(impl_.home_geo_point_.geo_point.latitude,
                                     impl_.home_geo_point_.geo_point.longitude,
                                     impl_.home_geo_point_.geo_point.altitude);

  LoadWindSettings(json);
  // Load scene clock settings and reset singleton before actors use it
  LoadClockSettings(json);
  if (impl_.clock_settings_.type == ClockType::kRealTime) {
    // Initialize a real-time clock
    SimClock::Get(std::make_shared<RealTimeClock>());
  } else if (impl_.clock_settings_.type == ClockType::kSteppable) {
    // Initialize a steppable clock
    SimClock::Get(std::make_shared<SteppableClock>(impl_.clock_settings_.step));
    if (impl_.clock_settings_.pause_on_start) {
      SimClock::Get()->SimPause(true);
    }
  } else if (impl_.clock_settings_.type == ClockType::kEngineDriven ||
             impl_.clock_settings_.type == ClockType::kExternalClock) {
    SimClock::Get(
        std::make_shared<EngineDrivenClock>(impl_.clock_settings_.step));
  } else {
    // Default to steppable clock
    SimClock::Get(std::make_shared<SteppableClock>());
  }

  impl_.CreateTopics();

  // Load segmentation settings for initializing scene object segmentation IDs
  LoadSegmentationSettings(json);
  const auto& segmentation = impl_.segmentation_settings_;
  impl_.segmentation_ids_ = std::make_shared<SegmentationIds>(
      segmentation.unique_ids       ? SegmentationIds::Kind::kUnique
      : segmentation.initialize_ids ? SegmentationIds::Kind::kFromName
                                    : SegmentationIds::Kind::kNone);

  // Load is-gis-scene, to know whether GIS tiles should be rendered
  LoadGISSettings(json);

  // Load all of the actors and env actors in the scene from their config JSON
  // files
  LoadActorsWithJSON(json);

  LoadEnvActorsWithJSON(json);

  LoadWorld(json);

  LoadDistributedSimSettings(json);

  LoadVRMode(json);

  LoadTileServerSettings(json);

  // TODO Move to LoadSimTopicCallbackSettings() if adding ability to configure
  // a set of topic paths to enable
  bool enable_sim_topic_callback = JsonUtils::GetInteger(
      json, Constant::Config::enable_sim_topic_callback, false);
  impl_.topic_manager_.SetTopicPublishedCallbackEnabled(
      enable_sim_topic_callback);

  impl_.is_loaded_ = true;
}

void Scene::Loader::UnloadScene() {
  if (impl_.clock_topic_registered_) {
    impl_.topic_manager_.UnregisterTopic(impl_.clock_topic_);
    impl_.clock_topic_ = Topic();
    impl_.clock_topic_registered_ = false;
  }
  impl_.topic_manager_.SetTopicPublishedCallbackEnabled(false);
  impl_.topic_manager_.SetCallbackTopicPublished(nullptr);

  // A controller holds its robot, and the robot its controller. So both would
  // stay in memory with all their sensors. They have to if a request still runs
  // in a controller, for example one that waits for an answer of PX4.
  if (impl_.service_manager_.WaitForRequests(std::chrono::milliseconds(0))) {
    for (auto& actor : impl_.actors_) {
      if (actor->GetType() == ActorType::kRobot)
        static_cast<Robot&>(*actor).SetController(nullptr);
    }
  }
  impl_.actors_.clear();
  impl_.actors_ref_.clear();
  impl_.actor_index_by_id_.clear();
  impl_.env_actors_.clear();
  impl_.env_actors_ref_.clear();
  impl_.env_actor_index_by_id_.clear();
  impl_.trajectories_.clear();
  impl_.world_ = nullptr;
  impl_.surroundings_ = nullptr;
  impl_.is_loaded_ = false;
}

void Scene::Loader::LoadID(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "Loading 'id'.");

  impl_.id_ = JsonUtils::GetIdentifier(json, Constant::Config::id);
  impl_.SetTopicPath();

  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'id' loaded.", impl_.id_.c_str());
}

void Scene::Loader::LoadActorsWithJSON(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'actors'.",
                           impl_.id_.c_str());
  auto actors_json = JsonUtils::GetArray(json, Constant::Config::actors);
  if (JsonUtils::IsEmptyArray(actors_json)) {
    impl_.logger_.LogVerbose(impl_.name_, "[%s] 'actors' missing or empty.",
                             impl_.id_.c_str());
  }

  std::transform(actors_json.begin(), actors_json.end(),
                 std::back_inserter(impl_.actors_),
                 [this](auto& json) { return LoadActorWithJSON(json); });

  impl_.actors_ref_ = ToRefs(impl_.actors_);

  for (int i = 0; i < impl_.actors_.size(); ++i) {
    impl_.actor_index_by_id_.emplace(impl_.actors_[i]->GetID(), i);
  }
}

void Scene::Loader::LoadEnvActorsWithJSON(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'Enviroment Actors'.",
                           impl_.id_.c_str());
  auto env_actors_json =
      JsonUtils::GetArray(json, Constant::Config::env_actors);
  if (JsonUtils::IsEmptyArray(env_actors_json)) {
    impl_.logger_.LogVerbose(impl_.name_,
                             "[%s] 'environment-actors' missing or empty.",
                             impl_.id_.c_str());
  }
  std::transform(env_actors_json.begin(), env_actors_json.end(),
                 std::back_inserter(impl_.env_actors_),
                 [this](auto& json) { return LoadEnvActorWithJSON(json); });

  impl_.env_actors_ref_ = ToRefs(impl_.env_actors_);

  for (int i = 0; i < impl_.env_actors_.size(); ++i) {
    impl_.env_actor_index_by_id_.emplace(impl_.env_actors_[i]->GetID(), i);
  }
}

void Scene::Loader::LoadClockSettings(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'clock' settings.",
                           impl_.id_.c_str());

  impl_.clock_settings_ = ClockSettings();

  auto clock_json = JsonUtils::GetJsonObject(json, Constant::Config::clock);
  if (JsonUtils::IsEmpty(clock_json)) {
    impl_.logger_.LogVerbose(
        impl_.name_,
        "[%s] 'clock' missing or empty. Using default clock settings.",
        impl_.id_.c_str());
    // Use clock_settings_ default values set from the ClockSettings struct
    // definition in clock.hpp
    return;
  }

  try {
    auto clock_type = JsonUtils::GetIdentifier(
        clock_json, Constant::Config::type, Constant::Config::steppable);

    if (clock_type == Constant::Config::steppable) {
      impl_.clock_settings_.type = ClockType::kSteppable;
    } else if (clock_type == Constant::Config::real_time) {
      impl_.clock_settings_.type = ClockType::kRealTime;
    } else if (clock_type == Constant::Config::engine_driven) {
      impl_.clock_settings_.type = ClockType::kEngineDriven;
    } else if (clock_type == Constant::Config::external_clock) {
      impl_.clock_settings_.type = ClockType::kExternalClock;
    } else {
      impl_.logger_.LogWarning(
          impl_.name_,
          "[%s] invalid 'clock' type. Using default clock settings.",
          impl_.id_.c_str());
      // Use clock_settings_ default values set from the ClockSettings struct
      // definition in clock.hpp
      return;
    }

    impl_.clock_settings_.step = JsonUtils::GetInteger(
        clock_json, Constant::Config::step, ClockBase::kDefaultStepNanos);

    impl_.clock_settings_.scene_tick_period = JsonUtils::GetInteger(
        clock_json, Constant::Config::real_time_update_rate,
        ClockBase::kDefaultStepNanos);

    impl_.clock_settings_.pause_on_start =
        JsonUtils::GetInteger(clock_json, Constant::Config::pause_on_start, 0);

    impl_.clock_settings_.engine_substepping = JsonUtils::GetBoolean(
        clock_json, Constant::Config::engine_substepping, false);
    if (impl_.clock_settings_.engine_substepping &&
        impl_.clock_settings_.step <= 0) {
      throw Error(
          "'clock.step-ns' must be positive when "
          "'clock.engine-substepping' is enabled.");
    }

    if (JsonUtils::HasKey(clock_json, Constant::Config::engine_fixed_fps)) {
      impl_.clock_settings_.engine_fixed_fps = JsonUtils::GetNumber<float>(
          clock_json, Constant::Config::engine_fixed_fps,
          impl_.clock_settings_.engine_fixed_fps);
      if (impl_.clock_settings_.engine_fixed_fps <= 0.0f) {
        throw Error("'clock.engine-fixed-fps' must be positive.");
      }
      impl_.clock_settings_.engine_fixed_fps_enabled = true;
    }
  } catch (...) {
    throw;
  }

  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'clock' settings loaded.",
                           impl_.id_.c_str());
}

void Scene::Loader::LoadWindSettings(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'wind-settings'.",
                           impl_.id_.c_str());
  Environment::wind_settings = WindSettings();
  auto wind_settings = JsonUtils::GetJsonObject(json, Constant::Config::wind);
  if (JsonUtils::IsEmpty(wind_settings)) {
    impl_.logger_.LogVerbose(impl_.name_,
                             "[%s] 'wind-settings' missing or empty. Using "
                             "default wind setting.",
                             impl_.id_.c_str());
    Environment::wind_velocity = Vector3::Zero();
    return;
  }

  try {
    auto wind_velocity =
        JsonUtils::GetVector3(wind_settings, Constant::Config::velocity);
    Environment::wind_velocity = wind_velocity;

    WindSettings settings;
    settings.height_exponent = JsonUtils::GetNumber<float>(
        wind_settings, Constant::Config::height_exponent,
        settings.height_exponent);
    if (settings.height_exponent < 0.0f) {
      throw Error("'wind.height-exponent' must not be negative.");
    }
    settings.reference_height = JsonUtils::GetNumber<float>(
        wind_settings, Constant::Config::reference_height,
        settings.reference_height);
    if (settings.reference_height <= 0.0f) {
      throw Error("'wind.reference-height' must be positive.");
    }
    settings.turbulence_wind_speed = WindSettings::GetTurbulenceWindSpeed(
        JsonUtils::GetString(wind_settings, Constant::Config::turbulence,
                             "none"));
    settings.turbulence_seed = JsonUtils::GetNumber<uint32_t>(
        wind_settings, Constant::Config::turbulence_seed,
        settings.turbulence_seed);
    Environment::wind_settings = settings;
  } catch (...) {
    throw;
  }
  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'wind-settings' settings loaded.",
                           impl_.id_.c_str());
}
void Scene::Loader::LoadWorld(const json& json) {
  if (json.count(Constant::Config::world) == 0) return;
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'world'.",
                           impl_.id_.c_str());

  std::vector<Eigen::Vector3d> robot_places;
  double drone_size = 0.0;
  for (const auto& actor : impl_.actors_) {
    if (actor->GetType() != ActorType::kRobot) continue;
    const auto& robot = static_cast<const Robot&>(*actor);
    robot_places.push_back(robot.GetKinematics().pose.position.cast<double>());
    drone_size = std::max(drone_size, GetSizeOverRotors(robot));
  }
  if (drone_size <= 0.0) drone_size = 1.0;
  GeneratedWorld world =
      MakeWorld(json.at(Constant::Config::world), robot_places, drone_size);
  for (const auto& actor : impl_.actors_) {
    if (actor->GetType() != ActorType::kRobot) continue;
    const auto& robot = static_cast<const Robot&>(*actor);
    CheckStart(robot, world);
    TellIfHilly(robot, &world);
  }
  impl_.world_ = std::make_shared<const GeneratedWorld>(std::move(world));

  const WorldMeasures& measures = impl_.world_->measures;
  impl_.logger_.LogVerbose(
      impl_.name_,
      "[%s] Made the world '%s' with seed %llu. A drone gets %.1f m on average "
      "if it flies straight on, and the narrowest gap on the widest way to the "
      "goal is %.2f m.",
      impl_.id_.c_str(), impl_.world_->type.c_str(),
      static_cast<unsigned long long>(impl_.world_->seed),
      measures.free_distance, measures.narrowest_gap);
  if (measures.narrowest_gap < measures.drone_size) {
    impl_.logger_.LogWarning(
        impl_.name_,
        "[%s] The drone is %.2f m wide, so it cannot get to the goal.",
        impl_.id_.c_str(), measures.drone_size);
  }

  for (const std::string& remark : impl_.world_->remarks) {
    impl_.logger_.LogWarning(impl_.name_, "[%s] In the world '%s': %s",
                             impl_.id_.c_str(), impl_.world_->type.c_str(),
                             remark.c_str());
  }

  for (const WorldMover& mover : impl_.world_->movers) AddMover(mover);
  impl_.env_actors_ref_ = ToRefs(impl_.env_actors_);
}

void Scene::Loader::AddMover(const WorldMover& mover) {
  if (impl_.actor_index_by_id_.count(mover.name) > 0 ||
      impl_.env_actor_index_by_id_.count(mover.name) > 0) {
    throw Error("The scene has an actor with the name '" + mover.name +
                "', but somebody in its world has the same name.");
  }

  std::vector<float> times, x, y, z, yaw, speeds[3];
  const size_t last = mover.places.size() - 1;
  for (size_t i = 0; i <= last; ++i) {
    // From the place before this one to the next one. The path goes on at its
    // start.
    const bool is_end = i == 0 || i == last;
    const size_t before = is_end ? last - 1 : i - 1;
    const size_t after = is_end ? 1 : i + 1;
    const double time = mover.times[after] - mover.times[before] +
                        (is_end ? mover.times[last] : 0.0);
    const Eigen::Vector3d speed =
        (mover.places[after] - mover.places[before]) / time;
    times.push_back(static_cast<float>(mover.times[i]));
    x.push_back(static_cast<float>(mover.places[i].x()));
    y.push_back(static_cast<float>(mover.places[i].y()));
    z.push_back(static_cast<float>(mover.places[i].z()));
    yaw.push_back(static_cast<float>(mover.headings[i]));
    for (int axis = 0; axis < 3; ++axis)
      speeds[axis].push_back(static_cast<float>(speed[axis]));
  }
  const auto get_angles = [&](const std::vector<double>& angles) {
    return angles.empty() ? std::vector<float>(times.size(), 0.0f)
                          : std::vector<float>(angles.begin(), angles.end());
  };
  const auto roll = get_angles(mover.rolls), pitch = get_angles(mover.pitches);
  impl_.AddNEDTrajectory(mover.name, times, x, y, z, roll, pitch, yaw,
                         speeds[0], speeds[1], speeds[2]);

  const Transform start(
      Vector3(x[0], y[0], z[0]),
      TransformUtils::ToQuaternion(roll[0], pitch[0], yaw[0]));
  std::unique_ptr<EnvActor> actor(
      new EnvActor(mover.name, start, impl_.logger_, impl_.topic_manager_,
                   impl_.topic_path_ + "/env_actors", impl_.service_manager_,
                   impl_.state_manager_));
  actor->SetTrajectory(impl_.trajectories_.back(), true);
  impl_.env_actor_index_by_id_.emplace(
      mover.name, static_cast<int>(impl_.env_actors_.size()));
  impl_.env_actors_.push_back(std::move(actor));
}

void Scene::Loader::LoadHomeGeoPoint(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'home-geo-point'.",
                           impl_.id_.c_str());

  auto home_pt_json =
      JsonUtils::GetJsonObject(json, Constant::Config::home_geo_point);
  if (JsonUtils::IsEmpty(home_pt_json)) {
    impl_.logger_.LogVerbose(impl_.name_,
                             "[%s] 'home-geo-point' missing or empty. Using "
                             "default home geo point.",
                             impl_.id_.c_str());

    impl_.home_geo_point_ = HomeGeoPoint(GeoPoint(47.642101, -122.137001, 0.f));

    return;
  }

  try {
    auto latitude = JsonUtils::GetNumber<double>(
        home_pt_json, Constant::Config::latitude, 47.642101);

    auto longitude = JsonUtils::GetNumber<double>(
        home_pt_json, Constant::Config::longitude, -122.137001);

    auto altitude = JsonUtils::GetNumber<float>(
        home_pt_json, Constant::Config::altitude, 0.f);

    impl_.home_geo_point_ =
        HomeGeoPoint(GeoPoint(latitude, longitude, altitude));
  } catch (...) {
    throw;
  }

  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'clock' settings loaded.",
                           impl_.id_.c_str());
}

void Scene::Loader::LoadSegmentationSettings(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'segmentation' settings.",
                           impl_.id_.c_str());

  auto seg_json =
      JsonUtils::GetJsonObject(json, Constant::Config::segmentation);
  if (JsonUtils::IsEmpty(seg_json)) {
    impl_.logger_.LogVerbose(impl_.name_,
                             "[%s] 'segmentation' missing or empty. Using "
                             "default segmentation settings.",
                             impl_.id_.c_str());
    return;
  }

  try {
    impl_.segmentation_settings_.initialize_ids = JsonUtils::GetBoolean(
        seg_json, Constant::Config::initialize_ids, false);

    impl_.segmentation_settings_.ignore_existing = JsonUtils::GetBoolean(
        seg_json, Constant::Config::ignore_existing, false);

    impl_.segmentation_settings_.use_owner_name =
        JsonUtils::GetBoolean(seg_json, Constant::Config::use_owner_name, true);

    impl_.segmentation_settings_.unique_ids =
        JsonUtils::GetBoolean(seg_json, Constant::Config::unique_ids, false);
  } catch (...) {
    throw;
  }

  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'segmentation' settings loaded.",
                           impl_.id_.c_str());
}

void Scene::Loader::LoadGISSettings(const json& json) {
  // Resolve scene type
  impl_.logger_.LogVerbose(impl_.name_, "Loading 'scene-type'.");
  // Get json value directly it uses the macro to deserialize into the enum
  impl_.scene_type_ =
      json.value(Constant::Config::scene_type, SceneType::kUnrealNative);
  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'scene-type' loaded.",
                           impl_.id_.c_str());

  // Get tile directory if any
  impl_.logger_.LogVerbose(impl_.name_, "Loading 'tiles-dir'.");
  impl_.tiles_dir_ =
      JsonUtils::GetString(json, Constant::Config::tiles_dir, "");
  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'tiles-dir' loaded.",
                           impl_.id_.c_str());

  // Get horizon/DEM tile directory if any
  impl_.logger_.LogVerbose(impl_.name_, "Loading 'horizon-tiles-dir'.");
  impl_.horizon_tiles_dir_ =
      JsonUtils::GetString(json, Constant::Config::horizon_tiles_dir, "");
  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'horizon-tiles-dir' loaded.",
                           impl_.id_.c_str());

  // Get tile altitude offset if any
  impl_.logger_.LogVerbose(impl_.name_, "Loading 'tiles-altitude-offset'.");
  impl_.tiles_altitude_offset_ = JsonUtils::GetNumber<float>(
      json, Constant::Config::tiles_altitude_offset, 0.f);
  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'tiles-altitude-offset' loaded.",
                           impl_.id_.c_str());

  // Get tiles lod max if any
  impl_.logger_.LogVerbose(impl_.name_, "Loading 'tiles-lod-max'.");
  impl_.tiles_lod_max_ =
      JsonUtils::GetInteger(json, Constant::Config::tiles_lod_max, 19);
  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'tiles-lod-max' loaded.",
                           impl_.id_.c_str());

  // Get tiles lod min if any
  impl_.logger_.LogVerbose(impl_.name_, "Loading 'tiles-lod-min'.");
  impl_.tiles_lod_min_ =
      JsonUtils::GetInteger(json, Constant::Config::tiles_lod_min, 13);
  impl_.logger_.LogVerbose(impl_.name_, "[%s] 'tiles-lod-min' loaded.",
                           impl_.id_.c_str());
}

std::unique_ptr<Actor> Scene::Loader::LoadActorWithJSON(const json& jsonIn) {
  auto id = GetActorID(jsonIn);
  auto type = GetActorType(jsonIn, id);
  auto origin = GetActorOrigin(jsonIn, id);
  // Read ref JSON data and write it as a string
  json robot_config;

  try {
    robot_config = JsonUtils::GetArray(jsonIn, Constant::Config::robot_config);
    impl_.logger_.LogVerbose(
        impl_.name_,
        "[%s][%s] Loading 'Enviroment Actor'. is_array [%d], is_object [%d]",
        impl_.id_.c_str(), id.c_str(), robot_config.is_array(),
        robot_config.is_object());
    //
    //  If env_actor_config is an array, update the first object using all the
    //  other objects, and then set env_actor_config to the final object
    //
    if (robot_config.is_array()) {
      auto final_config = robot_config[0];
      for (int i = 1; i < robot_config.size(); i++) {
        final_config.update(robot_config[i]);
      }
      robot_config = final_config;
      impl_.logger_.LogVerbose(
          impl_.name_,
          "[%s][%s] Merged 'Robot Actor'. is_array [%d], is_object [%d]",
          impl_.id_.c_str(), id.c_str(), robot_config.is_array(),
          robot_config.is_object());
      std::string test_output = robot_config.dump();
      impl_.logger_.LogVerbose(
          impl_.name_, "[%s][%s] Merged 'Robot Actor'. contents [%s]",
          impl_.id_.c_str(), id.c_str(), test_output.c_str());
    }
  } catch (...) {
    robot_config =
        JsonUtils::GetJsonObject(jsonIn, Constant::Config::robot_config);
  }

  auto physics_connection_json =
      JsonUtils::GetJsonObject(jsonIn, Constant::Config::physics_connection);

  auto control_connection_json =
      JsonUtils::GetJsonObject(jsonIn, Constant::Config::control_connection);

  bool start_landed_flag =
      JsonUtils::GetBoolean(jsonIn, Constant::Config::start_landed, false);

  impl_.logger_.LogVerbose(impl_.name_, "[%s][%s] Loading 'actor'.",
                           impl_.id_.c_str(), id.c_str());

  if (type == Constant::Config::robot) {
    auto robot =
        new Robot(id, origin, impl_.logger_, impl_.topic_manager_,
                  impl_.topic_path_ + "/robots", impl_.service_manager_,
                  impl_.state_manager_, impl_.home_geo_point_,
                  impl_.working_simulation_path_);
    robot->Load(robot_config);
    robot->SetPhysicsConnectionSettings(physics_connection_json.dump());
    robot->SetControlConnectionSettings(control_connection_json.dump());
    robot->SetStartLanded(start_landed_flag);

    // Register robot's current, home, and child reference frames
    impl_.GetTransformTree()->Register(*robot, TransformTree::kRefFrameGlobal);
    impl_.GetTransformTree()->Register(robot->GetHomeRefFrame(),
                                       TransformTree::kRefFrameGlobal);
    robot->RegisterChildTransformNodes(*impl_.GetTransformTree());
    // impl_.GetTransformTree()->Dump();

    return std::unique_ptr<Actor>(robot);

  } else {
    impl_.logger_.LogError(impl_.name_, "[%s] Invalid actor type '%s'.",
                           impl_.id_.c_str(), type.c_str());
    throw Error("Invalid actor type.");
  }

  impl_.logger_.LogVerbose(impl_.name_, "[%s][%s] 'actor' loaded.",
                           impl_.id_.c_str(), id.c_str());
}

std::unique_ptr<Actor> Scene::Loader::LoadEnvActorWithJSON(const json& json) {
  auto id = GetActorID(json);
  auto type = GetActorType(json, id);
  auto origin = GetActorOrigin(json, id);
  auto env_actor_config = JsonUtils::GetJsonObject(json, "env-actor-config");

  impl_.logger_.LogVerbose(impl_.name_, "[%s][%s] Loading 'Enviroment Actor'.",
                           impl_.id_.c_str(), id.c_str());

  try {
    env_actor_config =
        JsonUtils::GetArray(json, Constant::Config::env_actor_config);
    impl_.logger_.LogVerbose(
        impl_.name_,
        "[%s][%s] Loading 'Enviroment Actor'. is_array [%d], is_object [%d]",
        impl_.id_.c_str(), id.c_str(), env_actor_config.is_array(),
        env_actor_config.is_object());
    //
    //  If env_actor_config is an array, update the first object using all the
    //  other objects, and then set env_actor_config to the final object
    //
    if (env_actor_config.is_array()) {
      auto final_config = env_actor_config[0];
      for (int i = 1; i < env_actor_config.size(); i++) {
        final_config.update(env_actor_config[i]);
      }
      env_actor_config = final_config;
      impl_.logger_.LogVerbose(
          impl_.name_,
          "[%s][%s] Merged 'Enviroment Actor'. is_array [%d], is_object [%d]",
          impl_.id_.c_str(), id.c_str(), env_actor_config.is_array(),
          env_actor_config.is_object());
      std::string test_output = env_actor_config.dump();
      impl_.logger_.LogVerbose(
          impl_.name_, "[%s][%s] Merged 'Enviroment Actor'. contents [%s]",
          impl_.id_.c_str(), id.c_str(), test_output.c_str());
    }
  } catch (...) {
    env_actor_config =
        JsonUtils::GetJsonObject(json, Constant::Config::env_actor_config);
  }

  if (type == Constant::Config::env_actor) {
    auto env_actor =
        new EnvActor(id, origin, impl_.logger_, impl_.topic_manager_,
                     impl_.topic_path_ + "/env_actors", impl_.service_manager_,
                     impl_.state_manager_);

    env_actor->Load(env_actor_config);

    std::shared_ptr<Trajectory> traj_ptr = env_actor->GetTrajectoryPtr();
    if (traj_ptr) impl_.trajectories_.push_back(traj_ptr);

    return std::unique_ptr<Actor>(env_actor);

  } else {
    impl_.logger_.LogError(impl_.name_,
                           "[%s] Invalid Enviroment Actor type '%s'.",
                           impl_.id_.c_str(), type.c_str());
    throw Error("Invalid actor type.");
  }

  impl_.logger_.LogVerbose(impl_.name_, "[%s][%s] 'Environment Actor' loaded.",
                           impl_.id_.c_str(), id.c_str());
}

void Scene::Loader::LoadDistributedSimSettings(const json& json) {
  impl_.state_manager_.Load(json);
}

std::string Scene::Loader::GetActorID(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'actor.name'.",
                           impl_.id_.c_str());
  auto name = JsonUtils::GetIdentifier(json, Constant::Config::name);
  impl_.logger_.LogVerbose(impl_.name_, "[%s][%s] 'actor.name' loaded.",
                           impl_.id_.c_str(), name.c_str());

  return name;
}

void Scene::Loader::LoadVRMode(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'vr-mode'.",
                           impl_.id_.c_str());
  impl_.vr_mode_ = JsonUtils::GetBoolean(json, Constant::Config::vr_mode);
  impl_.logger_.LogVerbose(impl_.name_, "[%s][%d] 'vr-mode' loaded.",
                           impl_.id_.c_str(), impl_.vr_mode_);
}

void Scene::Loader::LoadTileServerSettings(const json& json) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s] Loading 'tile-server'.",
                           impl_.id_.c_str());
  impl_.tile_server_settings_ = TileServerSettings();

  const auto tile_json =
      JsonUtils::GetJsonObject(json, Constant::Config::tile_server);
  if (JsonUtils::IsEmpty(tile_json)) return;

  const auto enabled = tile_json.find(Constant::Config::enabled);
  if (enabled != tile_json.end()) {
    if (!enabled->is_boolean()) {
      throw Error("Scene setting 'tile-server.enabled' must be true or false.");
    }
    impl_.tile_server_settings_.enabled = enabled->get<bool>();
  }

  const auto port = tile_json.find(Constant::Config::port);
  if (port != tile_json.end()) {
    if (!port->is_number_integer()) {
      throw Error(
          "Scene setting 'tile-server.port' must be an integer in 1-65535.");
    }
    const auto value = port->get<int64_t>();
    if (value < 1 || value > 65535) {
      throw Error("Scene setting 'tile-server.port' must be in 1-65535, got " +
                  std::to_string(value) + ".");
    }
    impl_.tile_server_settings_.port = static_cast<int>(value);
  }

  impl_.logger_.LogVerbose(impl_.name_,
                           "[%s] 'tile-server' loaded: enabled=%d port=%d.",
                           impl_.id_.c_str(),
                           impl_.tile_server_settings_.enabled,
                           impl_.tile_server_settings_.port);
}

std::string Scene::Loader::GetActorType(const json& json,
                                        const std::string& actor_id) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s][%s] Loading 'actor.type'.",
                           impl_.id_.c_str(), actor_id.c_str());
  auto type = JsonUtils::GetIdentifier(json, Constant::Config::type);
  impl_.logger_.LogVerbose(impl_.name_, "[%s][%s] 'actor.type' loaded.",
                           impl_.id_.c_str(), actor_id.c_str());

  return type;
}

Transform Scene::Loader::GetActorOrigin(const json& json,
                                        const std::string& actor_id) {
  impl_.logger_.LogVerbose(impl_.name_, "[%s][%s] Loading 'actor.origin'.",
                           impl_.id_.c_str(), actor_id.c_str());
  auto origin = JsonUtils::GetTransform(json, Constant::Config::origin,
                                        impl_.home_geo_point_.geo_point);
  impl_.logger_.LogVerbose(impl_.name_, "[%s][%s] 'actor.origin' loaded.",
                           impl_.id_.c_str(), actor_id.c_str());

  return origin;
}

}  // namespace projectairsim
}  // namespace microsoft
