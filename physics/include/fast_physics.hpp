// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_FAST_PHYSICS_HPP_
#define PHYSICS_INCLUDE_FAST_PHYSICS_HPP_

#include <map>
#include <vector>

#include "base_physics.hpp"
#include "collision_stepper.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/actuators/rotor.hpp"
#include "core_sim/environment.hpp"
#include "core_sim/math_utils.hpp"
#include "core_sim/physics_common_types.hpp"
#include "core_sim/transforms/transform_tree.hpp"
#include "obstacles.hpp"
#include "reported_surfaces.hpp"

namespace microsoft {
namespace projectairsim {

// -----------------------------------------------------------------------------
// class FastPhysicsBody

class FastPhysicsBody : public BasePhysicsBody {
 public:
  FastPhysicsBody() {}
  explicit FastPhysicsBody(const Robot& robot);
  ~FastPhysicsBody() override {}

  void InitializeFastPhysicsBody();

  // Aggregate all externally applied wrenches on body CG into wrench_
  void CalculateExternalWrench() override;

  Matrix3x3 CalculateInertia(const std::vector<Link>& links);

  std::vector<DragFace> InitializeDragFaces(const std::vector<Link>& links);

  std::vector<std::reference_wrapper<const Link>> InitializeLiftDragLinks(
      const std::vector<Link>& links);

  // The corners of the body, seen from its centre of gravity
  std::vector<Vector3> InitializeCorners(const std::vector<Link>& links);

  void ReadRobotData();
  void WriteRobotData(const Kinematics& kinematics,
                      TimeNano external_time_stamp = -1);

  bool IsStillGrounded();
  bool IsLandingCollision();
  bool NeedsCollisionResponse(const Kinematics& next_kin);

  // Makes the body look itself for what is in its way. It gets the shape of the
  // solid around these points, or a simple one if there are none. Otherwise
  // somebody else has to report its contacts. That is always so for robots
  // with wheels: then this returns false.
  bool SetObstacles(const Obstacles* obstacles,
                    const std::vector<Eigen::Vector3d>& points);
  bool FindsObstacles() const { return stepper_.HasShape(); }

  // Changes a step of the body so that it stays out of all obstacles
  void AvoidObstacles(TimeSec dt_sec, Kinematics* next_kin);

  // Tells the robot when it begins to touch an obstacle and when nothing
  // touches it any more
  void ReportTouches();

  // Where the body touches a reported obstacle or will do so in the next step
  std::vector<Contact> FindContacts(const Kinematics& next_kin, TimeSec dt_sec);

  // These conversion operators allow this object to be passed directly to
  // TransformTree methods
  operator TransformTree::RefFrame&(void);
  operator const TransformTree::RefFrame&(void) const;

 protected:
  // Entry for each external wrench
  struct ExternalWrenchEntry {
    const TransformTree::RefFrame*
        refframe;  // External wrench point's reference frame
    const WrenchPoint*
        wrench_point;  // External wrench point, relative to refframe

    ExternalWrenchEntry(const WrenchPoint* wrench_point_in,
                        const TransformTree::RefFrame* refframe_in)
        : refframe(refframe_in), wrench_point(wrench_point_in) {}
  };  // struct ExternalWrenchEntry

 protected:
  float CalculateWheelCollisionZ(void);
  void UpdateCollisionState(void);

 protected:
  friend class FastPhysicsModel;

  Robot sim_robot_;

  bool is_grounded_;
  Vector3 env_gravity_;
  float env_air_density_;
  Vector3 env_wind_velocity_;
  Vector3 ext_force_ = Vector3::Zero();
  std::vector<DragFace> drag_faces_;
  std::vector<std::reference_wrapper<const Link>> lift_drag_links_;
  std::unordered_map<std::string, const float*> lift_drag_control_angles_;
  std::vector<std::reference_wrapper<const Rotor>> airflow_rotors_;
  std::vector<ExternalWrenchEntry> external_wrench_entries_;

  const Obstacles* obstacles_ = nullptr;
  CollisionStepper stepper_;
  std::map<int, TimeNano> touched_;  // which obstacles, and when the last time

  CollisionInfo collision_info_;
  ReportedSurfaces reported_surfaces_;

  // Where it last put the robot, to notice when somebody else moves it
  Pose last_pose_;
  bool has_last_pose_ = false;

  static constexpr float kGroundCollisionAxisTol = 0.01f;
  static constexpr float kCollisionOffset = 0.001f;  // land with 1 mm air gap
  float rover_length_;                               //  for rovers
};

// -----------------------------------------------------------------------------
// class FastPhysicsModel

class FastPhysicsModel {
 public:
  FastPhysicsModel() {}
  ~FastPhysicsModel() {}

  void SetWrenchesOnPhysicsBody(std::shared_ptr<BasePhysicsBody> body);

  void StepPhysicsBody(TimeNano dt_nanos,
                       std::shared_ptr<BasePhysicsBody> body);

  Kinematics CalcNextKinematicsGrounded(const Vector3& position,
                                        const Quaternion& orientation);

  Kinematics CalcNextKinematicsNoCollision(
      TimeSec dt_sec, std::shared_ptr<FastPhysicsBody>& fp_body);

  Kinematics CalcNextKinematicsWithCollision(
      TimeSec dt_sec, std::shared_ptr<FastPhysicsBody>& fp_body);

  Kinematics CalcNextKinematicsWithWheels(
      TimeSec dt_sec, std::shared_ptr<FastPhysicsBody>& fp_body,
      const Vector3& landed_pos);

  Wrench CalcDragFaceWrench(const Vector3& ave_vel_lin,
                            const Vector3& ave_vel_ang,
                            const std::vector<DragFace>& drag_faces,
                            const Quaternion& orientation, float air_density,
                            const Vector3& wind_velocity);

  Wrench CalcLiftDragWrench(
      const std::vector<std::reference_wrapper<const Link>>& lift_drag_links,
      const std::unordered_map<std::string, const float*>&
          lift_drag_control_angles,
      const Quaternion& body_orientation, const Vector3& body_velocity,
      float air_density, const Vector3& wind_velocity);

  Wrench CalcRotorAirflowWrench(const Vector3& ave_vel_lin,
                                const Vector3& ave_vel_ang,
                                std::shared_ptr<FastPhysicsBody>& fp_body);

 protected:
  static constexpr float kDragMinVelocity = 0.1f;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_FAST_PHYSICS_HPP_
