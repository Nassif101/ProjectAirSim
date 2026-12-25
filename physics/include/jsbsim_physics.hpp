// Copyright (C) IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_JSBSIM_PHYSICS_HPP_
#define PHYSICS_INCLUDE_JSBSIM_PHYSICS_HPP_

#include <vector>

#include "base_physics.hpp"
#include "core_sim/actor/robot.hpp"
#include "core_sim/environment.hpp"
#include "core_sim/math_utils.hpp"
#include "core_sim/physics_common_types.hpp"
#include "obstacles.hpp"
#include "robot_contacts.hpp"

namespace microsoft {
namespace projectairsim {

class JSBSimConstantGroundCallback;
class JSBSimUprightGroundCallback;

// -----------------------------------------------------------------------------
// class JSBSimPhysicsBody

class JSBSimPhysicsBody : public BasePhysicsBody {
 public:
  JSBSimPhysicsBody() {}
  explicit JSBSimPhysicsBody(const Robot& robot);
  ~JSBSimPhysicsBody() override {}

  void InitializeJSBSimPhysicsBody(const Robot& robot);
  double GetJSBSimDtSec() const { return jsbsim_dt_sec_; }

  // Aggregate all externally applied wrenches on body CG into wrench_
  void CalculateExternalWrench() override;

  void ReadRobotData();
  // Returns false and changes nothing if somebody else has moved the robot
  // since it was read
  bool WriteRobotData(const Kinematics& kinematics,
                      TimeNano external_time_stamp = -1);

  bool IsStillGrounded();
  bool IsLandingCollision();
  bool NeedsCollisionResponse(const Kinematics& next_kin);

  // Tells its wheels where the ground is: whatever lies lower than its centre
  // of gravity is ground for them. To be called before the first step.
  void SetGround(const Obstacles* ground) { ground_ = ground; }

  // Makes the airplane look itself for what is in its way. It gets the shape of
  // the solid around these points, the box of its configuration, the wing of
  // its JSBSim model and the places with which that touches the ground. Only
  // the wheels stay with JSBSim as long as the airplane stands on them. To be
  // called before the first step.
  bool SetObstacles(const Obstacles* obstacles,
                    const std::vector<Eigen::Vector3d>& points);
  bool FindsObstacles() const { return contacts_.KnowsObstacles(); }

  // Changes a step of the airplane so that it stays out of all obstacles
  void AvoidObstacles(TimeSec dt_sec, Kinematics* next_kin);

 protected:
  friend class JSBSimPhysicsModel;

  Robot sim_robot_;

  bool is_grounded_;
  Vector3 env_gravity_;
  float env_air_density_;
  Vector3 env_wind_velocity_;
  std::vector<DragFace> drag_faces_;
  std::vector<std::reference_wrapper<const Link>> lift_drag_links_;
  std::unordered_map<std::string, const float*> lift_drag_control_angles_;
  std::vector<const WrenchPoint*> external_wrench_points_;

  CollisionInfo collision_info_;

  const Obstacles* ground_ = nullptr;
  JSBSimConstantGroundCallback* constant_ground_ = nullptr;  // JSBSim owns it
  RobotContacts contacts_;                // which it finds itself if told to
  uint64_t kinematics_version_ = 0;       // of the robot's, after the last step
  std::vector<Eigen::Vector3d> corners_;  // that others have told
  JSBSimUprightGroundCallback* wheel_ground_ = nullptr;  // JSBSim owns it
  bool is_upright_ = true;

  static constexpr float kGroundCollisionAxisTol = 0.01f;
  static constexpr float kCollisionOffset = 0.001f;  // land with 1 mm air gap

 private:
  void EnsureJSBSimInitialized();
  void InitializeJSBSim();
  // The program that shows the world may not tell what is in it
  bool KnowsGround() const { return ground_ != nullptr && !ground_->IsEmpty(); }
  double GetDeepestWheel() const;
  std::vector<Eigen::Vector3d> GetCorners() const;
  bool HasRoomFor(const std::vector<Eigen::Vector3d>& corners) const;
  bool IsTakeoffCommandActive() const;
  void SyncJSBSimStateToKinematics(const Kinematics& kinematics);

  // Lets the ground push as it does in the state in which JSBSim is now
  void UpdateGroundForces();
  Kinematics GetKinematicsFromModel();
  Vector3 GetModelAngularAcceleration();
  Vector3 GetModelLinearAcceleration();
  Vector3 GetModelAngularVelocity();
  Vector3 GetModelLinearVelocity();
  Quaternion GetModelOrientation();
  Vector3 GetModelPosition();
  Vector3 GetModelCoordinates();
  void SetJSBSimAltitudeGrounded(float delta_altitude);

  Vector3d home_geopoint_;
  std::shared_ptr<JSBSim::FGFDMExec> model_;
  double jsbsim_dt_sec_ = kDefaultJSBSimDtSec;
  bool jsbsim_initialized_ = false;
};

// -----------------------------------------------------------------------------
// class JSBSimPhysicsModel

class JSBSimPhysicsModel {
 public:
  JSBSimPhysicsModel() {}
  ~JSBSimPhysicsModel() {}

  void SetWrenchesOnPhysicsBody(std::shared_ptr<BasePhysicsBody> body);

  void StepPhysicsBody(TimeNano dt_nanos,
                       std::shared_ptr<BasePhysicsBody> body);

  Kinematics CalcNextKinematicsGrounded(const Vector3& position,
                                        const Quaternion& orientation);

  Kinematics CalcNextKinematicsNoCollision(
      TimeSec dt_sec, std::shared_ptr<JSBSimPhysicsBody>& fp_body);

  Kinematics CalcNextKinematicsWithCollision(
      TimeSec dt_sec, std::shared_ptr<JSBSimPhysicsBody>& fp_body);

 protected:
  static constexpr float kDragMinVelocity = 0.1f;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_JSBSIM_PHYSICS_HPP_
