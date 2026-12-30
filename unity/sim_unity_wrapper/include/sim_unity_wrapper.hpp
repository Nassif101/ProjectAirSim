// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef UNITY_SIM_UNITY_WRAPPER_INCLUDE_SIM_UNITY_WRAPPER_HPP_
#define UNITY_SIM_UNITY_WRAPPER_INCLUDE_SIM_UNITY_WRAPPER_HPP_

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT __attribute__((visibility("default")))
#endif

#include "simserver.hpp"
#include "tile_info.hpp"
#include "unity_interop.hpp"

static microsoft::projectairsim::SimServer* simserver = nullptr;

extern "C" EXPORT bool LoadServer(int topics_port, int services_port);

extern "C" EXPORT bool StartServer();

extern "C" EXPORT bool StopServer();

extern "C" EXPORT void SetCallbackLoadExternalScene(
    void (*load_unreal_scene_func)());

extern "C" EXPORT void SetCallbackStartExternalScene(
    void (*start_unreal_scene_func)());

extern "C" EXPORT void SetCallbackStopExternalScene(
    void (*stop_unreal_scene_func)());

extern "C" EXPORT void SetCallbackUnloadExternalScene(
    void (*unload_unreal_scene_func)());

// Called at the end of every simulation step of the current scene. The
// simulation waits until the function returns.
extern "C" EXPORT void SetStepFinishedCallback(
    void (*step_finished_func)(int64_t sim_time));

extern "C" EXPORT const char* GetSceneConfigJSON();

extern "C" EXPORT int GetActorIndex(const char* actor_name);

// Environment actors have numbers of their own
extern "C" EXPORT int GetEnvActorIndex(const char* name);

extern "C" EXPORT int GetSensorIndex(int actor_index, const char* sensor_name);

extern "C" EXPORT void InvokeCollisionDetection(
    int actor_index, UnityInterop::InteropCollisionInfo collision_info);

extern "C" EXPORT void SetRobotKinematicsCallback(
    int actor_index,
    bool (*set_unity_robot_kinematics_func)(UnityInterop::InteropKinematics kin,
                                            int64_t timestamp));

extern "C" EXPORT void SetActuatedTransformCallback(
    int actor_index,
    bool (*set_unity_robot_actuated_transform_func)(
        UnityInterop::InteropActuatedTransform actuated_transform,
        int64_t timestamp));

extern "C" EXPORT void SetRobotHasCollided(int actor_index, bool has_collided);

// The world that the simulator has made itself for the scene, as JSON: its
// models, things, movers, lamps and ground, but without their meshes and
// heights. It is empty if the scene has no such world. All places are in NED
// coordinates, and turns are quaternions with w at the end, see
// core_sim/world/generated_world.hpp.
extern "C" EXPORT const char* GetWorldJSON();

// Tells where one mesh of a model of this world is. Returns false if there is
// no such mesh.
extern "C" EXPORT bool GetWorldMesh(int model, int look, int mesh,
                                    UnityInterop::InteropWorldMesh* out_mesh);

// The same for a part of a model that moves, such as a leg
extern "C" EXPORT bool GetWorldPartMesh(
    int model, int part, int mesh, UnityInterop::InteropWorldMesh* out_mesh);

extern "C" EXPORT bool GetWorldGround(
    UnityInterop::InteropWorldGround* out_ground);

// Works out the light that the surfaces in a building throw on each other, see
// core_sim/world/world_light.hpp. That takes up to 2 s in most buildings, and
// 15 s in the largest halls. Returns how much light there is where it is
// brightly lit, in lux. That is 0 without lamps.
extern "C" EXPORT float MakeWorldLight();

// What gets to each point of a thing: red, green and blue in lux, for all
// meshes of this look one after the other. Returns false if these are not as
// many numbers as `light` has room for.
extern "C" EXPORT bool GetWorldLight(int thing, int look, int number_count,
                                     float* light);

// What gets to something small at a place. There are 12 numbers. The first
// three are the red, green and blue that all of its sides get. A side also gets
// the next three times how much it faces to the north, and so on for the east
// and down.
extern "C" EXPORT bool GetWorldLightAt(const float* place, float* light);

// Tells where an environment actor was after the last step, and then where each
// link, or each part of its model if it belongs to a world, was in relation to
// it. Returns false if these are not as many places as `count`.
extern "C" EXPORT bool GetEnvActorPlaces(int env_actor_index,
                                         UnityInterop::InteropPose* places,
                                         int count);

// The following functions tell what robots can hit. Points are in global NED
// coordinates. All obstacles are gone when a scene is unloaded, or before that
// with ClearObstacles. What the simulator has made itself stays.
extern "C" EXPORT void ClearObstacles();

// Adds the solid around some points, made thicker by a radius. `columns` are
// its three axes and its origin in the scene, which cannot stretch it. Returns
// its number, or -1 if that makes no sense.
extern "C" EXPORT int AddObstacle(const char* name,
                                  const UnityInterop::InteropVector3* points,
                                  int point_count, float radius,
                                  const UnityInterop::InteropVector3* columns);

// Adds triangles that PlaceObstacleMesh can put into the scene several times.
// Returns the number of the mesh or -1.
extern "C" EXPORT int AddObstacleMesh(
    const UnityInterop::InteropVector3* points, int point_count,
    const int* triangles, int triangle_count);

// `columns` are the three axes and the origin of the mesh in the scene.
// Returns the number of the obstacle or -1.
extern "C" EXPORT int PlaceObstacleMesh(
    const char* name, int mesh, const UnityInterop::InteropVector3* columns);

// Adds the surface of the ground: count_x * count_y heights, all with the first
// x, then all with the next one. `step` is the way from one to the next in x
// and y, and from a height of 0 to one of 1 in z. `origin` is where the first
// one would be with a height of 0. `is_solid` has a 0 for each cell between
// them that is a hole. Returns the number of the obstacle or -1.
extern "C" EXPORT int AddObstacleHeights(const char* name,
                                         UnityInterop::InteropVector3 origin,
                                         UnityInterop::InteropVector3 step,
                                         int count_x, int count_y,
                                         const float* heights,
                                         const unsigned char* is_solid);

// Puts an obstacle somewhere else. Returns false if it cannot be there.
extern "C" EXPORT bool MoveObstacle(
    int number, const UnityInterop::InteropVector3* columns);

// Says how much of the light of a laser comes back from an obstacle, from 0
// to 1. Lasers do not see one with 0. Before that it is 0.5.
extern "C" EXPORT void SetObstacleReflectivity(int number, float reflectivity);

extern "C" EXPORT void RemoveObstacle(int number);

// Gives a robot the shape of the solid around these points, seen from its
// origin. Without points the box of its configuration stands for its body. To
// be called after a scene has been loaded and before it starts. Returns false
// if the robot does not look for obstacles itself. Then
// InvokeCollisionDetection has to tell what it touches.
extern "C" EXPORT bool SetRobotBody(int actor_index,
                                    const UnityInterop::InteropVector3* points,
                                    int point_count);

// The same for an environment actor of a scene file. Without this, robots move
// through it.
extern "C" EXPORT bool SetEnvActorBody(
    int env_actor_index, const UnityInterop::InteropVector3* points,
    int point_count);

// `request_count` tells how many requests CameraGetImageRequestCount() had
// counted before somebody noted where everything is
extern "C" EXPORT void PublishImages(
    int actor_index, int sensor_index,
    UnityInterop::InteropImageMessage* interop_image_messages,
    int64_t request_count);

extern "C" EXPORT void AddCameraRequestToCaptureQueue(int actor_index,
                                                      int sensor_index,
                                                      int64_t captured_time);

extern "C" EXPORT bool IsCameraCaptureQueueFull(int actor_index,
                                                int sensor_index);

extern "C" EXPORT int64_t GetSimTimeNanos();

extern "C" EXPORT void EcefToNed(const double x, const double y, const double z,
                                 double* north, double* east, double* down);

extern "C" EXPORT void GetHomeGeoPointInECEF(double* x, double* y, double* z);

extern "C" EXPORT double* GetEcefToNeuRotationMatrix();

extern "C" EXPORT int* GetTileKeysToRender(int* size);

// True if someone wants images of a type that this camera captures
extern "C" EXPORT bool CameraHasSubscribers(int actor_index, int sensor_index);

// How many images clients have asked this camera for with GetImages()
extern "C" EXPORT int64_t CameraGetImageRequestCount(int actor_index,
                                                     int sensor_index);

extern "C" EXPORT bool CameraIsSettingsUpdatePending(int actor_index,
                                                     int sensor_index);

extern "C" EXPORT void CameraMarkSettingsUpdateAsCompleted(int actor_index,
                                                           int sensor_index);

// Horizontal, in degrees
extern "C" EXPORT float CameraGetFieldOfView(int actor_index, int sensor_index,
                                             int image_type);

// From 0. It is NaN if nobody has set it.
extern "C" EXPORT float CameraGetChromaticAberration(int actor_index,
                                                     int sensor_index,
                                                     int image_type);

// Tells how the light gets to the pixels of the images of this type.
//
// `matrix` gets the focal length to the right and up, and the place where the
// axis of the lens meets the image. All of it is in pixels, and the place is
// seen from the lower left corner of the image.
//
// `directions` gets four numbers for each pixel, first those of the lowest row:
// where it looks, with x to the right, y up and z ahead, and 1. No light gets
// to pixels with only zeros. There are also `border` pixels more on each side.
//
// `views` gets up to 6 flat views in which all of these directions can be
// looked up, also after a turn by up to `margin`, in rad and at most 0.3.
// Returns their number, or -1 if there are no such images.
extern "C" EXPORT int CameraGetLens(int actor_index, int sensor_index,
                                    int image_type, int width, int height,
                                    int border, float margin, float* matrix,
                                    float* directions,
                                    UnityInterop::InteropFlatView* views);

// What it does with the light of an image in color. False if there is no such
// camera.
extern "C" EXPORT bool CameraGetChip(int actor_index, int sensor_index,
                                     UnityInterop::InteropChip* chip);

// How it takes the image in color of this moment. `brightness` tells how bright
// `count` parts of the image are with the usual exposure, where 1 is white, or
// -1 where no light gets. It isn't needed if the exposure is not automatic.
extern "C" EXPORT UnityInterop::InteropExposure CameraGetExposure(
    int actor_index, int sensor_index, int64_t time, const float* brightness,
    int count);

extern "C" EXPORT bool CameraIsPoseUpdatePending(int actor_index, int sensor_index);

extern "C" EXPORT const char* CameraGetLookAtObject(int actor_index, int sensor_index);

extern "C" EXPORT bool CameraResetPose(int actor_index, int sensor_index, bool wait_for_pose_update);

extern "C" EXPORT void CameraMarkPoseUpdateAsCompleted(int actor_index, int sensor_index);

// InteropPose is trivially copyable and safe to return from C-linkage functions
#ifdef __clang__
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
#endif
extern "C" EXPORT UnityInterop::InteropPose CameraGetDesiredPose(int actor_index, int sensor_index);
#ifdef __clang__
#pragma clang diagnostic pop
#endif

////////////////////////////// WorldSimApi ///////////////////////////////////

extern "C" EXPORT void SetSpawnObjectCallback(const char* (*spawn_object_func)(
    const char* object_name, const char* asset_path,
    UnityInterop::InteropPose pose, UnityInterop::InteropVector3 scale));

extern "C" EXPORT void SetSpawnObjectAtGeoCallback(const char* (
    *spawn_object_func)(const char* object_name, const char* asset_path,
                        UnityInterop::InteropPose pose,
                        UnityInterop::InteropVector3 scale));

extern "C" EXPORT void SetDestroyObjectCallback(
    bool (*destroy_object_func)(const char* object_name));

extern "C" EXPORT void SetEnableWeatherVisualEffectsCallback(
    bool (*enable_weather_effects_func)(bool));

extern "C" EXPORT void SetSetWeatherVisualEffectsParamCallback(
    bool (*set_weather_param_func)(int param, float value));

extern "C" EXPORT void SetResetWeatherEffectsCallback(
    bool (*reset_weather_effects_func)());

// The function has to move the sun to where GetSunAndMoon() has it. It is
// called when a client sets the time of day, with the seconds of the simulation
// after which it has to be moved again. If they are negative, it stays there.
extern "C" EXPORT void SetMoveSunCallback(
    bool (*move_sun_func)(float update_interval));

// Gives the directions in NED to the sun (3 numbers) and to the moon (3), and
// how much of the moon is lit up. Returns false if nobody has set the time.
extern "C" EXPORT bool GetSunAndMoon(float* numbers);

extern "C" EXPORT void SetSetCloudShadowStrengthCallback(
    bool (*set_cloud_shadow_strength_func)(float strength));

//////////////////////////// End: WorldSimApi ////////////////////////////////

//////////////////////////// Begin: Labels ///////////////////////////////////

// The simulator knows the segmentation IDs of all objects. `names` are `count`
// names of objects that are separated by line breaks, and `ids` gets the ID of
// each, or -1.

// There are new objects with these names
extern "C" EXPORT void AddLabels(const char* names, int* ids, int count);

// They are gone
extern "C" EXPORT void RemoveLabels(const char* names, int count);

extern "C" EXPORT void GetLabels(const char* names, int* ids, int count);

// Another number as soon as an object has got another ID
extern "C" EXPORT int GetLabelsVersion();

// For each name, 1 if it is one of `wanted` and 0 if not. A * in those stands
// for any letters.
extern "C" EXPORT void CompareNames(const char* names, const char* wanted,
                                    int* results, int count);

//////////////////////////// End: Labels /////////////////////////////////////

#endif  // UNITY_SIM_UNITY_WRAPPER_SRC_SIM_UNITY_WRAPPER_HPP_
