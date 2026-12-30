// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include "sim_unity_wrapper.hpp"

#include <algorithm>
#include <functional>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "core_sim/actor/env_actor.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/clock.hpp"
#include "core_sim/error.hpp"
#include "core_sim/geodetic_converter.hpp"
#include "core_sim/message/image_message.hpp"
#include "core_sim/rays/visible_things.hpp"
#include "core_sim/segmentation_ids.hpp"
#include "core_sim/sensors/camera.hpp"
#include "core_sim/service_method.hpp"
#include "core_sim/time_of_day.hpp"
#include "core_sim/world/generated_world.hpp"
#include "core_sim/world/world_light.hpp"
#include "nng/nng.h"
#include "physics_world.hpp"
#include "tile_manager.hpp"

namespace projectairsim = microsoft::projectairsim;
namespace rendering = microsoft::projectairsim::rendering::scene;

void LoggingCallback(const std::string& component,
                     projectairsim::LogLevel level,
                     const std::string& message) {
  std::cout << "[" << component << "]"
            << " " << message << std::endl;
}

bool LoadServer(int topics_port, int services_port) {
  if (simserver != nullptr) {
    delete simserver;
    simserver = nullptr;
  }

  simserver = new projectairsim::SimServer(LoggingCallback,
                                           projectairsim::LogLevel::kVerbose);
  simserver->LetSensorsLookAround(true);

  std::cout << "Loading simulator with topics_port=" << topics_port
            << ", services_port=" << services_port << "..." << std::endl;
  simserver->LoadSimulator(topics_port, services_port);

  std::cout << "Loading default scene..." << std::endl;
  simserver->LoadScene();

  return true;
}

bool StartServer() {
  if (simserver == nullptr) return false;

  std::cout << "Starting simulator..." << std::endl;
  simserver->StartSimulator();

  std::cout << "Starting scene..." << std::endl;
  simserver->StartScene();

  std::cout << "Simulation is now running." << std::endl;
  return true;
}

bool StopServer() {
  if (simserver == nullptr) return false;

  std::cout << "Stopping scene..." << std::endl;
  simserver->StopScene();

  std::cout << "Stopping simulator..." << std::endl;
  simserver->StopSimulator();

  // Deallocate static simserver object pointer
  delete simserver;
  simserver = nullptr;

  // Release all NNG resources to prevent hanging on application close
  nng_fini();

  std::cout << "Simulation is now stopped." << std::endl;
  return true;
}

void SetCallbackLoadExternalScene(void (*load_unreal_scene_func)()) {
  if (simserver == nullptr) return;
  simserver->SetCallbackLoadExternalScene(load_unreal_scene_func);
}

void SetCallbackStartExternalScene(void (*start_unreal_scene_func)()) {
  if (simserver == nullptr) return;
  simserver->SetCallbackStartExternalScene(start_unreal_scene_func);
}

void SetCallbackStopExternalScene(void (*stop_unreal_scene_func)()) {
  if (simserver == nullptr) return;
  simserver->SetCallbackStopExternalScene(stop_unreal_scene_func);
}

void SetCallbackUnloadExternalScene(void (*unload_unreal_scene_func)()) {
  if (simserver == nullptr) return;
  simserver->SetCallbackUnloadExternalScene(unload_unreal_scene_func);
}

void SetStepFinishedCallback(void (*step_finished_func)(int64_t sim_time)) {
  if (simserver == nullptr) return;
  simserver->GetScene().SetCallbackStepFinished(step_finished_func);
}

const char* GetSceneConfigJSON() {
  if (simserver == nullptr) return "";

  const std::string& scene_config = simserver->GetSceneConfigJSON();
  return scene_config.c_str();
}

int GetActorIndex(const char* actor_name) {
  if (simserver == nullptr) {
    // TODO Log warning
    return -1;
  }

  auto& scene = simserver->GetScene();
  int actor_idx = scene.GetActorIndex(actor_name);
  return actor_idx;
}

bool GetRobotByActorIndex(int actor_index, projectairsim::Robot& out_robot) {
  if (simserver == nullptr) {
    // TODO Log warning
    return false;
  }

  auto& actors = simserver->GetScene().GetActors();
  if (actor_index < 0 || actor_index >= actors.size()) {
    // TODO Log warning
    return false;
  }

  auto& actor = actors[actor_index];
  if (actor.get().GetType() == projectairsim::ActorType::kRobot) {
    out_robot = static_cast<projectairsim::Robot&>(actor.get());
    return true;
  }

  // TODO Log warning
  return false;
}

int GetEnvActorIndex(const char* name) {
  return simserver ? simserver->GetScene().GetEnvActorIndex(name) : -1;
}

int GetSensorIndex(int actor_index, const char* sensor_name) {
  if (simserver == nullptr) {
    // TODO Log warning
    return -1;
  }

  projectairsim::Robot robot;
  if (GetRobotByActorIndex(actor_index, robot)) {
    return robot.GetSensorIndex(sensor_name);
  } else {
    // TODO Log warning
    return -1;
  }
}

void InvokeCollisionDetection(
    int actor_index, UnityInterop::InteropCollisionInfo collision_info) {
  projectairsim::Robot robot;
  if (GetRobotByActorIndex(actor_index, robot)) {
    projectairsim::CollisionInfo collisionInfo =
        UnityInterop::ToSimCollisionInfo(collision_info);
    robot.UpdateCollisionInfo(collisionInfo);
  } else {
    // TODO Log warning
  }
}

void SetRobotKinematicsCallback(
    int actor_index,
    bool (*set_unity_robot_kinematics_func)(UnityInterop::InteropKinematics kin,
                                            int64_t timestamp)) {
  projectairsim::Robot robot;
  if (GetRobotByActorIndex(actor_index, robot)) {
    robot.SetCallbackKinematicsUpdated(
        [set_unity_robot_kinematics_func](const projectairsim::Kinematics& kin,
                                          TimeNano timestamp) {
          if (set_unity_robot_kinematics_func == nullptr) return;
          set_unity_robot_kinematics_func(kin, timestamp);
        });
  } else {
    // TODO Log warning
  }
}

void SetActuatedTransformCallback(
    int actor_index,
    bool (*set_unity_robot_actuated_transform_func)(
        UnityInterop::InteropActuatedTransform actuated_transform,
        int64_t timestamp)) {
  projectairsim::Robot robot;
  if (GetRobotByActorIndex(actor_index, robot)) {
    robot.SetCallbackActuatorOutputUpdated(
        [set_unity_robot_actuated_transform_func](
            const projectairsim::ActuatedTransforms& actuated_transforms,
            TimeNano timestamp) {
          if (set_unity_robot_actuated_transform_func == nullptr) return;

          for (auto& pair : actuated_transforms) {
            UnityInterop::InteropActuatedTransform interop_actuated_transform;
            auto translation = pair.second.affine3.translation();
            auto& pos = interop_actuated_transform.actuated_transform.position;
            pos.x = translation.x();
            pos.y = translation.y();
            pos.z = translation.z();

            auto quat =
                projectairsim::Quaternion(pair.second.affine3.rotation());
            auto& ori =
                interop_actuated_transform.actuated_transform.orientation;
            ori.w = quat.w();
            ori.x = quat.x();
            ori.y = quat.y();
            ori.z = quat.z();

            interop_actuated_transform.apply_order = pair.second.applyorder;

            interop_actuated_transform.actuated_link_id = pair.first.c_str();

            set_unity_robot_actuated_transform_func(interop_actuated_transform,
                                                    timestamp);
          }
        });
  } else {
    // TODO Log warning
  }
}

void SetRobotHasCollided(int actor_index, bool has_collided) {
  projectairsim::Robot robot;
  if (GetRobotByActorIndex(actor_index, robot)) {
    robot.SetHasCollided(has_collided);
  } else {
    // TODO Log warning
  }
}

namespace {

projectairsim::Obstacles* GetObstacles() {
  return simserver ? &simserver->GetPhysicsWorld()->GetObstacles() : nullptr;
}

std::vector<Eigen::Vector3d> ToVectors(
    const UnityInterop::InteropVector3* points, int count) {
  std::vector<Eigen::Vector3d> vectors;
  for (int i = 0; points != nullptr && i < count; ++i)
    vectors.emplace_back(points[i].x, points[i].y, points[i].z);
  return vectors;
}

// The columns are three axes and the origin
Eigen::Affine3d ToPlace(const UnityInterop::InteropVector3* columns) {
  const auto axes = ToVectors(columns, 4);
  Eigen::Affine3d place;
  place.linear() << axes[0], axes[1], axes[2];
  place.translation() = axes[3];
  return place;
}

}  // namespace

namespace {

std::unique_ptr<projectairsim::WorldLight> world_light;

const projectairsim::GeneratedWorld* GetWorld() {
  return simserver ? simserver->GetScene().GetWorld().get() : nullptr;
}

template <typename Matrix>
nlohmann::json ToJson(const Matrix& numbers) {
  return std::vector<typename Matrix::Scalar>(numbers.data(),
                                              numbers.data() + numbers.size());
}

nlohmann::json ToJson(const projectairsim::GeneratedWorld& world) {
  nlohmann::json json = {{"is-indoors", world.is_indoors},
                         {"models", nlohmann::json::array()},
                         {"things", nlohmann::json::array()},
                         {"movers", nlohmann::json::array()},
                         {"lamps", nlohmann::json::array()}};
  for (const auto& model : world.models) {
    std::vector<size_t> looks, parts;
    for (const auto& look : model.looks) looks.push_back(look.size());
    for (const auto& part : model.parts) parts.push_back(part.look.size());
    json["models"].push_back(
        {{"name", model.name}, {"looks", looks}, {"parts", parts}});
  }
  for (const auto& thing : world.things) {
    json["things"].push_back({{"name", thing.name},
                              {"model", thing.model},
                              {"place", ToJson(thing.place)},
                              {"turn", ToJson(thing.turn.coeffs())},
                              {"size", thing.size}});
  }
  for (const auto& mover : world.movers)
    json["movers"].push_back({{"name", mover.name}, {"model", mover.model}});
  for (const auto& lamp : world.lamps) {
    json["lamps"].push_back({{"place", ToJson(lamp.place)},
                             {"color", ToJson(lamp.color)},
                             {"lumens", lamp.lumens},
                             {"straight-down", lamp.GetLight(1.0f)},
                             {"reach", lamp.reach},
                             {"angle", lamp.angle}});
  }
  json["ground"] = {{"place", ToJson(world.ground.place)},
                    {"step", world.ground.step},
                    {"count", world.ground.count},
                    {"materials", world.ground.materials}};
  return json;
}

template <typename Item>
const Item* GetItem(const std::vector<Item>& list, int index) {
  const bool has_it = index >= 0 && index < static_cast<int>(list.size());
  return has_it ? &list[index] : nullptr;
}

const projectairsim::WorldModel* GetModel(int model) {
  const auto* world = GetWorld();
  return world != nullptr ? GetItem(world->models, model) : nullptr;
}

bool Give(const std::vector<projectairsim::WorldMesh>* meshes, int mesh,
          UnityInterop::InteropWorldMesh* out_mesh) {
  const auto* source = meshes != nullptr ? GetItem(*meshes, mesh) : nullptr;
  if (source == nullptr || out_mesh == nullptr) return false;
  out_mesh->material = source->material.c_str();
  out_mesh->point_count = static_cast<int>(source->points.size());
  out_mesh->points = source->points.data()->data();
  out_mesh->normals = source->normals.data()->data();
  out_mesh->picture_places = source->picture_places.data()->data();
  out_mesh->index_count = static_cast<int>(source->triangles.size());
  out_mesh->triangles = source->triangles.data();
  return true;
}

}  // namespace

const char* GetWorldJSON() {
  static std::string text;  // what C# gets has to stay for a while
  world_light.reset();      // that of the world before
  const auto* world = GetWorld();
  text = world != nullptr ? ToJson(*world).dump() : "";
  return text.c_str();
}

bool GetWorldMesh(int model, int look, int mesh,
                  UnityInterop::InteropWorldMesh* out_mesh) {
  const auto* source = GetModel(model);
  return source != nullptr &&
         Give(GetItem(source->looks, look), mesh, out_mesh);
}

bool GetWorldPartMesh(int model, int part, int mesh,
                      UnityInterop::InteropWorldMesh* out_mesh) {
  const auto* source = GetModel(model);
  const auto* moving = source ? GetItem(source->parts, part) : nullptr;
  return moving != nullptr && Give(&moving->look, mesh, out_mesh);
}

bool GetWorldGround(UnityInterop::InteropWorldGround* out_ground) {
  const auto* world = GetWorld();
  if (world == nullptr || out_ground == nullptr || world->ground.depths.empty())
    return false;
  out_ground->depths = world->ground.depths.data();
  out_ground->shares = world->ground.shares.data();
  return true;
}

float MakeWorldLight() {
  const auto* world = GetWorld();
  if (world == nullptr || world->lamps.empty()) return 0.0f;
  world_light = std::make_unique<projectairsim::WorldLight>(*world);
  return world_light->GetBrightness();
}

bool GetWorldLight(int thing, int look, int number_count, float* light) {
  const auto* world = GetWorld();
  if (world_light == nullptr || world == nullptr || light == nullptr ||
      thing < 0 || thing >= static_cast<int>(world->things.size())) {
    return false;
  }
  const auto& looks = world->models[world->things[thing].model].looks;
  if (look < 0 || look >= static_cast<int>(looks.size())) return false;
  const auto lights = world_light->GetLight(thing, look);
  if (static_cast<int>(3 * lights.size()) != number_count) return false;
  for (const Eigen::Vector3f& color : lights)
    light = std::copy(color.data(), color.data() + 3, light);
  return true;
}

bool GetWorldLightAt(const float* place, float* light) {
  if (world_light == nullptr || place == nullptr || light == nullptr)
    return false;
  const projectairsim::WorldLight::LightFromAround around =
      world_light->GetLightAt(Eigen::Vector3f(place).cast<double>());
  std::copy(around.data(), around.data() + around.size(), light);
  return true;
}

// Returns null if there is none with this number
static const projectairsim::EnvActor* GetEnvActor(int index) {
  if (simserver == nullptr) return nullptr;
  const auto* actor = GetItem(simserver->GetScene().GetEnvActors(), index);
  if (actor == nullptr ||
      actor->get().GetType() != projectairsim::ActorType::kEnvActor) {
    return nullptr;
  }
  return &static_cast<const projectairsim::EnvActor&>(actor->get());
}

bool GetEnvActorPlaces(int env_actor_index, UnityInterop::InteropPose* places,
                       int count) {
  const auto* actor = GetEnvActor(env_actor_index);
  if (actor == nullptr || places == nullptr) return false;
  const auto state = actor->GetState();
  auto parts = state.links;
  if (const auto* world = GetWorld()) {
    for (const auto& mover : world->movers) {
      if (mover.name != actor->GetID()) continue;
      for (const auto& part : GetPartPlaces(world->models[mover.model],
                                            state.way_length, state.time)) {
        parts.emplace_back(
            part.translation().cast<float>(),
            projectairsim::Quaternion(part.linear().cast<float>()));
      }
    }
  }
  if (count != 1 + static_cast<int>(parts.size())) return false;
  *places = UnityInterop::InteropPose(state.pose);
  for (const auto& part : parts) *++places = UnityInterop::InteropPose(part);
  return true;
}

void ClearObstacles() {
  if (simserver != nullptr) simserver->GetPhysicsWorld()->ClearObstacles();
}

int AddObstacle(const char* name, const UnityInterop::InteropVector3* points,
                int point_count, float radius,
                const UnityInterop::InteropVector3* columns) {
  auto* obstacles = GetObstacles();
  if (obstacles == nullptr || name == nullptr || columns == nullptr) return -1;
  return obstacles->Add(name, ToVectors(points, point_count), radius,
                        ToPlace(columns));
}

int AddObstacleMesh(const UnityInterop::InteropVector3* points, int point_count,
                    const int* triangles, int triangle_count) {
  auto* obstacles = GetObstacles();
  if (obstacles == nullptr || triangles == nullptr || triangle_count <= 0)
    return -1;
  const auto* end = triangles + 3 * static_cast<size_t>(triangle_count);
  return obstacles->AddMesh(ToVectors(points, point_count),
                            std::vector<int>(triangles, end));
}

int PlaceObstacleMesh(const char* name, int mesh,
                      const UnityInterop::InteropVector3* columns) {
  auto* obstacles = GetObstacles();
  if (obstacles == nullptr || name == nullptr || columns == nullptr) return -1;
  return obstacles->Place(name, mesh, ToPlace(columns));
}

bool MoveObstacle(int number, const UnityInterop::InteropVector3* columns) {
  auto* obstacles = GetObstacles();
  return obstacles != nullptr && columns != nullptr &&
         obstacles->Move(number, ToPlace(columns));
}

int AddObstacleHeights(const char* name, UnityInterop::InteropVector3 origin,
                       UnityInterop::InteropVector3 step, int count_x,
                       int count_y, const float* heights,
                       const unsigned char* is_solid) {
  auto* obstacles = GetObstacles();
  if (obstacles == nullptr || name == nullptr || heights == nullptr ||
      is_solid == nullptr || count_x < 2 || count_y < 2) {
    return -1;
  }
  projectairsim::HeightField field;
  field.place = Eigen::Vector2d(origin.x, origin.y);
  field.step = Eigen::Vector2d(step.x, step.y);
  field.count_x = count_x;
  field.count_y = count_y;
  field.depths.assign(heights,
                      heights + static_cast<size_t>(count_x) * count_y);
  for (float& depth : field.depths) depth = origin.z + step.z * depth;
  const auto* end = is_solid + static_cast<size_t>(count_x - 1) * (count_y - 1);
  if (std::find(is_solid, end, 0) != end) {
    field.holes.assign(is_solid, end);
    field.holes.flip();
  }
  return obstacles->AddHeightField(name, std::move(field));
}

void SetObstacleReflectivity(int number, float reflectivity) {
  if (auto* obstacles = GetObstacles())
    obstacles->SetReflectivity(number, reflectivity);
}

void RemoveObstacle(int number) {
  if (auto* obstacles = GetObstacles()) obstacles->Remove(number);
}

bool SetRobotBody(int actor_index, const UnityInterop::InteropVector3* points,
                  int point_count) {
  projectairsim::Robot robot;
  return GetRobotByActorIndex(actor_index, robot) &&
         simserver->GetPhysicsWorld()->SetRobotBody(
             robot.GetID(), ToVectors(points, point_count));
}

bool SetEnvActorBody(int env_actor_index,
                     const UnityInterop::InteropVector3* points,
                     int point_count) {
  const auto* actor = GetEnvActor(env_actor_index);
  return actor != nullptr &&
         simserver->GetPhysicsWorld()->SetActorBody(
             actor->GetID(), {ToVectors(points, point_count)});
}

bool GetCameraByIndex(int actor_index, int sensor_index,
                      projectairsim::Camera& out_camera) {
  projectairsim::Robot robot;
  if (GetRobotByActorIndex(actor_index, robot)) {
    auto& sensors = robot.GetSensors();
    if (sensor_index < 0 || sensor_index >= sensors.size()) {
      return false;
    }
    auto& sensor = sensors[sensor_index];
    if (sensor.get().GetType() == projectairsim::SensorType::kCamera) {
      out_camera = static_cast<projectairsim::Camera&>(sensor.get());
      return true;
    }
  }
  return false;
}

template <typename TSensorClass>
bool GetSensorByIndex(int actor_index, int sensor_index,
                      TSensorClass& out_sensor) {
  projectairsim::Robot robot;
  if (GetRobotByActorIndex(actor_index, robot)) {
    auto& sensors = robot.GetSensors();
    if (sensor_index < 0 || sensor_index >= sensors.size()) {
      return false;
    }

    auto& sensor = sensors[sensor_index];
    out_sensor = static_cast<TSensorClass&>(sensor.get());
    return true;
  }

  return false;
}

// TODO: support other kinds of captures
void PublishImages(int actor_index, int sensor_index,
                   UnityInterop::InteropImageMessage* interop_image_messages,
                   int64_t request_count) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  std::map<projectairsim::ImageType, projectairsim::ImageMessage> imageMessages;

  for (int i = 0; i < projectairsim::MathUtils::ToNumeric(
                          projectairsim::ImageType::kCount);
       ++i) {
    if (interop_image_messages[i].image_data_uint) {  // if data's not empty
      auto imageType =
          projectairsim::MathUtils::ToEnum<projectairsim::ImageType>(i);
      auto sim_image_message =
          UnityInterop::ToSimImageMessage(interop_image_messages[i]);
      imageMessages.emplace(imageType, sim_image_message);
    }
  }

  projectairsim::Camera camera;
  if (GetCameraByIndex(actor_index, sensor_index, camera)) {
    camera.PublishImages(std::move(imageMessages), request_count);
  } else {
    // TODO: log warning
  }
}

void AddCameraRequestToCaptureQueue(int actor_index, int sensor_index,
                                    int64_t captured_time) {
  projectairsim::Camera camera;
  if (GetCameraByIndex(actor_index, sensor_index, camera)) {
    camera.AddRequestToCaptureQueue(captured_time);
  } else {
    // TODO: log warning
  }
}

bool IsCameraCaptureQueueFull(int actor_index, int sensor_index) {
  projectairsim::Camera camera;
  if (GetCameraByIndex(actor_index, sensor_index, camera)) {
    return camera.IsCaptureQueueFull();
  } else {
    // TODO: log warning
    return false;
  }
}

int64_t GetSimTimeNanos() {
  if (simserver == nullptr) {
    // TODO Log warning
    return -1;
  }

  return projectairsim::SimClock::Get()->NowSimNanos();
}

void EcefToNed(const double x, const double y, const double z, double* north,
               double* east, double* down) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  auto geo_converter = simserver->GetScene().GetGeodeticConverter();
  geo_converter->ecef2Ned(x, y, z, north, east, down);
}

void GetHomeGeoPointInECEF(double* x, double* y, double* z) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  auto home = simserver->GetScene().GetHomeGeoPoint().geo_point;
  auto geo_converter = simserver->GetScene().GetGeodeticConverter();
  geo_converter->geodetic2Ecef(home.latitude, home.longitude, home.altitude, x,
                               y, z);
}

double* GetEcefToNeuRotationMatrix() {
  if (simserver == nullptr) {
    // TODO Log warning
    return nullptr;
  }

  auto home = simserver->GetScene().GetHomeGeoPoint().geo_point;
  auto geo_converter = simserver->GetScene().GetGeodeticConverter();
  auto sourceArr = geo_converter->getEcefToNeuRotationMatrix().data();
  auto destArr = new double[9];
  std::copy_n(sourceArr, 9, destArr);
  return destArr;
}

int* GetTileKeysToRender(int* size) {
  if (simserver == nullptr) {
    // TODO Log warning
    return 0;
  }

  auto tileManager = simserver->GetTileManager();
  if (tileManager == nullptr) {
    *size = 0;
    return nullptr;
  }

  auto tileKeysVector = tileManager->GetTileKeysToRender();
  const int tileKeysArrSize = tileKeysVector.size() * 3;
  auto outTileKeys = new int[tileKeysArrSize];

  if (outTileKeys) {
    int arrayIndex = 0;
    for (const auto& tileKey : tileKeysVector) {
      outTileKeys[arrayIndex++] = tileKey.x;
      outTileKeys[arrayIndex++] = tileKey.y;
      outTileKeys[arrayIndex++] = tileKey.lod;
    }
  }

  *size = tileKeysArrSize;
  return outTileKeys;
}

bool CameraHasSubscribers(int actor_index, int sensor_index) {
  projectairsim::Camera camera;
  if (!GetCameraByIndex(actor_index, sensor_index, camera)) return false;

  for (const auto& capture : camera.GetCameraSettings().capture_settings) {
    if (capture.capture_enabled && camera.HasSubscribers(capture.image_type)) {
      return true;
    }
  }
  return false;
}

int64_t CameraGetImageRequestCount(int actor_index, int sensor_index) {
  projectairsim::Camera camera;
  if (!GetCameraByIndex(actor_index, sensor_index, camera)) return 0;
  return camera.GetImageRequestCount();
}

bool CameraIsSettingsUpdatePending(int actor_index, int sensor_index) {
  projectairsim::Camera camera;
  return GetCameraByIndex(actor_index, sensor_index, camera) &&
         camera.IsSettingsUpdatePending();
}

void CameraMarkSettingsUpdateAsCompleted(int actor_index, int sensor_index) {
  projectairsim::Camera camera;
  if (GetCameraByIndex(actor_index, sensor_index, camera)) {
    camera.MarkSettingsUpdateAsCompleted();
  }
}

float CameraGetFieldOfView(int actor_index, int sensor_index, int image_type) {
  projectairsim::Camera camera;
  if (!GetCameraByIndex(actor_index, sensor_index, camera)) return 0;
  return camera.GetCameraSettings().capture_settings.at(image_type).fov_degrees;
}

float CameraGetChromaticAberration(int actor_index, int sensor_index,
                                   int image_type) {
  projectairsim::Camera camera;
  if (!GetCameraByIndex(actor_index, sensor_index, camera)) return 0;
  return camera.GetCameraSettings()
      .capture_settings.at(image_type)
      .chromatic_aberration_intensity;
}

bool CameraGetChip(int actor_index, int sensor_index,
                   UnityInterop::InteropChip* chip) {
  *chip = {};
  projectairsim::Camera camera;
  if (!GetCameraByIndex(actor_index, sensor_index, camera)) return false;
  const auto& settings = camera.GetCameraSettings().capture_settings.at(
      static_cast<int>(projectairsim::ImageType::kScene));
  const projectairsim::CameraExposure exposure(settings);
  chip->longest_exposure_time = exposure.GetLongestTime();
  chip->readout_time = settings.chip.readout_time;
  chip->full_well = settings.chip.full_well;
  chip->read_noise = settings.chip.read_noise;
  chip->is_automatic = exposure.IsAutomatic();
  return true;
}

UnityInterop::InteropExposure CameraGetExposure(int actor_index,
                                                int sensor_index, int64_t time,
                                                const float* brightness,
                                                int count) {
  projectairsim::Exposure exposure;
  projectairsim::Camera camera;
  if (GetCameraByIndex(actor_index, sensor_index, camera))
    exposure = camera.GetExposure(time, {brightness, brightness + count});
  return {exposure.time, exposure.light, exposure.gain};
}

int CameraGetLens(int actor_index, int sensor_index, int image_type, int width,
                  int height, int border, float margin, float* matrix,
                  float* directions, UnityInterop::InteropFlatView* views) {
  projectairsim::Camera camera;
  if (!GetCameraByIndex(actor_index, sensor_index, camera)) return -1;
  const auto& all_settings = camera.GetCameraSettings().capture_settings;
  if (image_type < 0 || image_type >= static_cast<int>(all_settings.size()))
    return -1;
  const auto& settings = all_settings[image_type];
  if (static_cast<int>(settings.width) != width ||
      static_cast<int>(settings.height) != height)
    return -1;

  const auto lens =
      camera.GetLens(static_cast<projectairsim::ImageType>(image_type));
  const auto& camera_matrix = lens.GetCameraMatrix();
  matrix[0] = static_cast<float>(camera_matrix[0]);
  matrix[1] = static_cast<float>(camera_matrix[4]);
  // The simulator counts from the middle of the upper left pixel
  matrix[2] = static_cast<float>(camera_matrix[2] + 0.5);
  matrix[3] = static_cast<float>(height - 0.5 - camera_matrix[5]);

  const auto all_directions = lens.GetDirections(border);
  const size_t columns = width + 2 * border;
  const size_t rows = height + 2 * border;
  for (size_t row = 0; row < rows; ++row) {
    const auto* direction = &all_directions[(rows - 1 - row) * columns];
    for (size_t column = 0; column < columns; ++column, ++direction) {
      const bool is_lit = direction->allFinite();
      *directions++ = is_lit ? static_cast<float>(direction->x()) : 0.0f;
      *directions++ = is_lit ? static_cast<float>(-direction->y()) : 0.0f;
      *directions++ = is_lit ? static_cast<float>(direction->z()) : 0.0f;
      *directions++ = is_lit ? 1.0f : 0.0f;
    }
  }

  // The simulator has y down
  const auto to_unity = [](const Eigen::Vector3d& axis) {
    return UnityInterop::InteropVector3(static_cast<float>(axis.x()),
                                        static_cast<float>(-axis.y()),
                                        static_cast<float>(axis.z()));
  };
  const auto flat_views = lens.GetFlatViews(all_directions, border, margin);
  for (const auto& flat_view : flat_views) {
    UnityInterop::InteropFlatView view;
    view.right = to_unity(flat_view.axes.row(0));
    view.up = to_unity(-flat_view.axes.row(1));
    view.ahead = to_unity(flat_view.axes.row(2));
    view.left_edge = static_cast<float>(flat_view.low.x());
    view.right_edge = static_cast<float>(flat_view.high.x());
    view.lower_edge = static_cast<float>(-flat_view.high.y());
    view.upper_edge = static_cast<float>(-flat_view.low.y());
    view.width = flat_view.width;
    view.height = flat_view.height;
    view.side = flat_view.side;
    *views++ = view;
  }
  return static_cast<int>(flat_views.size());
}

bool CameraIsPoseUpdatePending(int actor_index, int sensor_index) {
  if (simserver == nullptr) {
    // TODO Log warning
    return false;
  }

  projectairsim::Robot robot;
  projectairsim::Camera camera;
  if (GetRobotByActorIndex(actor_index, robot)) {
    if (GetSensorByIndex<projectairsim::Camera>(actor_index, sensor_index, camera))
      return camera.IsPoseUpdatePending();
  }
  
  // TODO Log warning
  return false;
}

const char* CameraGetLookAtObject(int actor_index, int sensor_index) {
   if (simserver == nullptr) {
    // TODO Log warning
    return "";
  }

  projectairsim::Robot robot;
  projectairsim::Camera camera;
  if (GetRobotByActorIndex(actor_index, robot)) {
    if (GetSensorByIndex<projectairsim::Camera>(actor_index, sensor_index, camera))
    {
      static std::string look_at_object;
      look_at_object = camera.GetLookAtObject();
      return look_at_object.c_str();
    }
  }
  
  // TODO Log warning
  return "";
}

bool CameraResetPose(int actor_index, int sensor_index, bool wait_for_pose_update) {
  if (simserver == nullptr) {
    // TODO Log warning
    return false;
  }

  projectairsim::Robot robot;
  projectairsim::Camera camera;
  if (GetRobotByActorIndex(actor_index, robot)) {
    if (GetSensorByIndex<projectairsim::Camera>(actor_index, sensor_index, camera))
      return camera.ResetCameraPose(wait_for_pose_update);
  }
  
  // TODO Log warning
  return false;
}

void CameraMarkPoseUpdateAsCompleted(int actor_index, int sensor_index) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  projectairsim::Robot robot;
  projectairsim::Camera camera;
  if (GetRobotByActorIndex(actor_index, robot)) {
    if (GetSensorByIndex<projectairsim::Camera>(actor_index, sensor_index, camera))
      camera.MarkPoseUpdateAsCompleted();
  }
  
  // TODO Log warning
}

UnityInterop::InteropPose CameraGetDesiredPose(int actor_index, int sensor_index) {
  if (simserver == nullptr) {
    // TODO Log warning
    return UnityInterop::InteropPose();
  }

  projectairsim::Robot robot;
  projectairsim::Camera camera;
  if (GetRobotByActorIndex(actor_index, robot)) {
    if (GetSensorByIndex<projectairsim::Camera>(actor_index, sensor_index, camera))
    {
      const projectairsim::Transform& transformPose = camera.GetDesiredPose();
      UnityInterop::InteropPose pose = UnityInterop::InteropPose(transformPose);
      return pose;
    }
  }
  
  // TODO Log warning
  return UnityInterop::InteropPose();
}

void SetSpawnObjectCallback(const char* (*spawn_object_unity)(
    const char* object_name, const char* asset_path,
    UnityInterop::InteropPose pose, UnityInterop::InteropVector3 scale)) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  std::function<const char*(const std::string&, const std::string&,
                            const projectairsim::Transform&,
                            const std::vector<float>&, bool)>
      spawn_object_wrapper =
          [spawn_object_unity](
              const std::string& object_name, const std::string& asset_path,
              const projectairsim::Transform& pose,
              const std::vector<float>& scale, bool enable_physics) {
            return spawn_object_unity(
                object_name.c_str(), asset_path.c_str(),
                UnityInterop::InteropPose(pose),
                UnityInterop::InteropVector3(scale[0], scale[1], scale[2]));
          };

  auto& scene = simserver->GetScene();
  auto spawn_object_method = projectairsim::ServiceMethod(
      "SpawnObject",
      {"object_name", "asset_path", "pose", "scale", "enable_physics"});
  auto spawn_object_handler =
      spawn_object_method.CreateMethodHandler(spawn_object_wrapper);
  scene.RegisterServiceMethod(spawn_object_method, spawn_object_handler);
}

void SetSpawnObjectAtGeoCallback(const char* (*spawn_object_unity)(
    const char* object_name, const char* asset_path,
    UnityInterop::InteropPose pose, UnityInterop::InteropVector3 scale)) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  auto& scene = simserver->GetScene();
  auto geo_converter = scene.GetGeodeticConverter();
  std::function<const char*(
      const std::string&, const std::string&, const double, const double,
      const float, const std::vector<float>&, const std::vector<float>&, bool)>
      spawn_object_at_geo_wrapper =
          [spawn_object_unity, geo_converter](
              const std::string& object_name, const std::string& asset_path,
              const double lat, const double lon, const float alt,
              const std::vector<float>& rotation,
              const std::vector<float>& scale, bool enable_physics) {
            // Convert geo coordinate to pose
            double n, e, d;
            geo_converter->geodetic2Ned(lat, lon, alt, &n, &e, &d);
            auto translation = projectairsim::Vector3(n, e, d);
            auto pose = projectairsim::Pose(
                translation,
                projectairsim::Quaternion(rotation[0], rotation[1], rotation[2],
                                          rotation[3]));

            return spawn_object_unity(
                object_name.c_str(), asset_path.c_str(),
                UnityInterop::InteropPose(pose),
                UnityInterop::InteropVector3(scale[0], scale[1], scale[2]));
          };

  auto spawn_object_at_geo_method = projectairsim::ServiceMethod(
      "spawnObjectAtGeo", {"object_name", "asset_path", "latitude", "longitude",
                           "altitude", "rotation", "scale", "enable_physics"});
  auto spawn_object_at_geo_handler =
      spawn_object_at_geo_method.CreateMethodHandler(
          spawn_object_at_geo_wrapper);
  scene.RegisterServiceMethod(spawn_object_at_geo_method,
                              spawn_object_at_geo_handler);
}

void SetDestroyObjectCallback(
    bool (*destroy_object_unity)(const char* object_name)) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  std::function<bool(const std::string&)> destroy_object_wrapper =
      [destroy_object_unity](const std::string& object_name) {
        return destroy_object_unity(object_name.c_str());
      };

  auto& scene = simserver->GetScene();
  auto destroy_object_method =
      projectairsim::ServiceMethod("DestroyObject", {"object_name"});
  auto destroy_object_handler =
      destroy_object_method.CreateMethodHandler(destroy_object_wrapper);
  scene.RegisterServiceMethod(destroy_object_method, destroy_object_handler);
}

void SetEnableWeatherVisualEffectsCallback(
    bool (*enable_weather_effects_unity)(bool)) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  std::function<bool(bool)> enable_weather_effects_wrapper =
      [enable_weather_effects_unity](bool status) {
        return enable_weather_effects_unity(status);
      };

  auto& scene = simserver->GetScene();
  auto enable_weather_effects_method = projectairsim::ServiceMethod(
      "SimSetWeatherVisualEffectsStatus", {"status"});
  auto enable_weather_effects_handler =
      enable_weather_effects_method.CreateMethodHandler(
          enable_weather_effects_wrapper);
  scene.RegisterServiceMethod(enable_weather_effects_method,
                              enable_weather_effects_handler);
}

void SetSetWeatherVisualEffectsParamCallback(
    bool (*set_weather_param_unity)(int param, float value)) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  std::function<bool(int, float)> set_weather_param_wrapper =
      [set_weather_param_unity](int param, float value) {
        return set_weather_param_unity(param, value);
      };

  auto& scene = simserver->GetScene();
  auto set_weather_param_method = projectairsim::ServiceMethod(
      "SetWeatherVisualEffectsParameter", {"param", "value"});
  auto set_weather_param_handler =
      set_weather_param_method.CreateMethodHandler(set_weather_param_wrapper);
  scene.RegisterServiceMethod(set_weather_param_method,
                              set_weather_param_handler);
}

void SetResetWeatherEffectsCallback(bool (*reset_weather_effects_unity)()) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  std::function<bool(void)> reset_weather_effects_wrapper =
      [reset_weather_effects_unity]() { return reset_weather_effects_unity(); };

  auto& scene = simserver->GetScene();
  auto reset_weather_effects_method =
      projectairsim::ServiceMethod("ResetWeatherEffects", {});
  auto reset_weather_effects_handler =
      reset_weather_effects_method.CreateMethodHandler(
          reset_weather_effects_wrapper);
  scene.RegisterServiceMethod(reset_weather_effects_method,
                              reset_weather_effects_handler);
}

namespace {

// The clients set it and Unity reads it
std::mutex time_of_day_mutex;
std::optional<projectairsim::TimeOfDay> time_of_day;

TimeNano GetSimTime() { return projectairsim::SimClock::Get()->NowSimNanos(); }

// Nothing changes if this is not possible
bool SetTimeOfDay(const projectairsim::TimeOfDay& time, float update_interval,
                  bool (*move_sun)(float)) {
  std::optional<projectairsim::TimeOfDay> before;
  {
    std::lock_guard<std::mutex> lock(time_of_day_mutex);
    before = time_of_day;
    time_of_day = time;
  }
  if (move_sun(update_interval)) return true;

  std::lock_guard<std::mutex> lock(time_of_day_mutex);
  time_of_day = before;
  return false;
}

projectairsim::TimeOfDay ReadTimeOfDay(const projectairsim::GeoPoint& place,
                                       const std::string& text,
                                       const std::string& format, bool is_dst,
                                       float speed) {
  projectairsim::TimeOfDay time(place);
  if (!time.Set(text, format, is_dst, GetSimTime(), speed)) {
    throw projectairsim::Error("'" + text + "' is no time like '" + format +
                               "'.");
  }
  return time;
}

}  // namespace

void SetMoveSunCallback(bool (*move_sun)(float update_interval)) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  auto& scene = simserver->GetScene();
  const auto place = scene.GetHomeGeoPoint().geo_point;
  {
    // The scene before had its own time
    std::lock_guard<std::mutex> lock(time_of_day_mutex);
    time_of_day.reset();
  }

  std::function<bool(const std::string&, const std::string&, bool)> set_sun =
      [=](const std::string& datetime, const std::string& format, bool is_dst) {
        return SetTimeOfDay(ReadTimeOfDay(place, datetime, format, is_dst, 0),
                            -1, move_sun);
      };
  projectairsim::ServiceMethod set_sun_method("SetSunPositionFromDateTime",
                                              {"datetime", "format", "is_dst"});
  scene.RegisterServiceMethod(set_sun_method,
                              set_sun_method.CreateMethodHandler(set_sun));

  std::function<bool(bool, const std::string&, bool, float, float, bool)>
      set_time = [=](bool status, const std::string& datetime, bool is_dst,
                     float clock_speed, float update_interval, bool moves_sun) {
        if (status) {
          return SetTimeOfDay(
              ReadTimeOfDay(place, datetime, projectairsim::TimeOfDay::kFormat,
                            is_dst, clock_speed),
              moves_sun ? std::max(update_interval, 0.0f) : -1, move_sun);
        }

        // The sun stays where it is
        auto time = [] {
          std::lock_guard<std::mutex> lock(time_of_day_mutex);
          return time_of_day;
        }();
        if (!time) return true;
        time->Stop(GetSimTime());
        return SetTimeOfDay(*time, -1, move_sun);
      };
  projectairsim::ServiceMethod set_time_method(
      "SetTimeOfDay", {"status", "datetime", "is_dst", "clock_speed",
                       "update_interval", "move_sun"});
  scene.RegisterServiceMethod(set_time_method,
                              set_time_method.CreateMethodHandler(set_time));

  std::function<std::string()> get_time = [] {
    std::lock_guard<std::mutex> lock(time_of_day_mutex);
    return time_of_day ? time_of_day->GetText(GetSimTime()) : std::string();
  };
  projectairsim::ServiceMethod get_time_method("GetSimTimeofDay", {});
  scene.RegisterServiceMethod(get_time_method,
                              get_time_method.CreateMethodHandler(get_time));
}

bool GetSunAndMoon(float* numbers) {
  std::lock_guard<std::mutex> lock(time_of_day_mutex);
  if (!time_of_day) return false;

  const auto sky = time_of_day->GetSunAndMoon(GetSimTime());
  std::copy_n(sky.to_sun.data(), 3, numbers);
  std::copy_n(sky.to_moon.data(), 3, numbers + 3);
  numbers[6] = sky.lit_moon;
  return true;
}

void SetSetCloudShadowStrengthCallback(
    bool (*set_cloud_shadows_unity)(float strength)) {
  if (simserver == nullptr) {
    // TODO Log warning
    return;
  }

  std::function<bool(float)> set_cloud_shadows_wrapper =
      [set_cloud_shadows_unity](float strength) {
        return set_cloud_shadows_unity(strength);
      };

  auto& scene = simserver->GetScene();
  auto set_cloud_shadows_method =
      projectairsim::ServiceMethod("SetCloudShadowStrength", {"strength"});
  auto set_cloud_shadows_handler =
      set_cloud_shadows_method.CreateMethodHandler(set_cloud_shadows_wrapper);
  scene.RegisterServiceMethod(set_cloud_shadows_method,
                              set_cloud_shadows_handler);
}

namespace {

std::vector<std::string> SplitLines(const char* text) {
  std::vector<std::string> lines(1);
  for (; *text != '\0'; ++text) {
    if (*text == '\n')
      lines.emplace_back();
    else
      lines.back() += *text;
  }
  return lines;
}

// Does something with each name, and writes down what comes out if somebody
// wants to know it
void ForEachName(const char* names, int* results, int count,
                 const std::function<int(const std::string&)>& action) {
  if (names == nullptr) return;
  const auto lines = SplitLines(names);
  for (int i = 0; i < count && i < static_cast<int>(lines.size()); ++i) {
    const int result = action(lines[i]);
    if (results != nullptr) results[i] = result;
  }
}

std::shared_ptr<projectairsim::SegmentationIds> GetSegmentationIds() {
  if (simserver == nullptr)
    return std::make_shared<projectairsim::SegmentationIds>();
  return simserver->GetScene().GetSegmentationIds();
}

}  // namespace

void AddLabels(const char* names, int* ids, int count) {
  const auto known = GetSegmentationIds();
  ForEachName(names, ids, count,
              [&](const std::string& name) { return known->Add(name); });
}

void RemoveLabels(const char* names, int count) {
  const auto known = GetSegmentationIds();
  ForEachName(names, nullptr, count, [&](const std::string& name) {
    known->Remove(name);
    return 0;
  });
}

void GetLabels(const char* names, int* ids, int count) {
  const auto known = GetSegmentationIds();
  ForEachName(names, ids, count,
              [&](const std::string& name) { return known->Get(name); });
}

int GetLabelsVersion() { return GetSegmentationIds()->GetVersion(); }

void CompareNames(const char* names, const char* wanted, int* results,
                  int count) {
  if (wanted == nullptr) return;
  const projectairsim::HiddenThings hidden(SplitLines(wanted));
  ForEachName(names, results, count, [&](const std::string& name) {
    return hidden.Has(name) ? 1 : 0;
  });
}
