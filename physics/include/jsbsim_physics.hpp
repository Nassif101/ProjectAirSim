// Copyright (C) IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_JSBSIM_PHYSICS_HPP_
#define PHYSICS_INCLUDE_JSBSIM_PHYSICS_HPP_

#include <optional>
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
  ~JSBSimPhysicsBody() override;

  void InitializeJSBSimPhysicsBody(const Robot& robot);
  double GetJSBSimDtSec() const { return jsbsim_dt_sec_; }

  // Aggregate all externally applied wrenches on body CG into wrench_
  void CalculateExternalWrench() override;

  void ReadRobotData();
  // Returns false and changes nothing if somebody else has moved the robot
  // since it was read
  bool WriteRobotData(const Kinematics& kinematics,
                      TimeNano external_time_stamp = -1);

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
  RobotContacts& GetContacts() { return contacts_; }

  // Changes a step of the airplane so that it stays out of all obstacles
  void AvoidObstacles(TimeSec dt_sec, Kinematics* next_kin);

  // True once JSBSim produced a non-physical state. The body is then frozen
  // at its last valid pose and JSBSim is no longer stepped.
  bool HasDivergedState() const { return state_diverged_; }

 protected:
  friend class JSBSimPhysicsModel;

  Robot sim_robot_;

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
  std::optional<Kinematics> planned_;     // where the step ends without them
  bool has_impulse_ = false;              // from the host, in this step
  uint64_t kinematics_version_ = 0;       // of the robot's, after the last step
  std::vector<Eigen::Vector3d> corners_;  // that others have told
  Eigen::Vector3d balance_;               // from where its places are told
  JSBSimUprightGroundCallback* wheel_ground_ = nullptr;  // JSBSim owns it
  bool is_upright_ = true;
  // What the obstacles added to its acceleration in the last step
  Accelerations push_ = Accelerations::Zero();
  int wheels_ = 0;  // that were out when it got its shape

  static constexpr float kGroundCollisionAxisTol = 0.01f;
  // NED normal of the steepest slope treated as ground (45 deg)
  static constexpr float kMaxGroundSlopeNormalZ = -0.7071f;
  // How far a surface may be from JSBSim's ground and still be that ground
  static constexpr float kGroundHeightTolerance = 0.5f;

 private:
  void EnsureJSBSimInitialized();
  void InitializeJSBSim();
  // The program that shows the world may not tell what is in it
  bool KnowsGround() const { return ground_ != nullptr && !ground_->IsEmpty(); }
  double FindGroundAltitude(const Vector3& position);
  int CountWheels() const;
  double GetDeepestContact(bool only_wheels) const;
  std::vector<Eigen::Vector3d> GetCorners() const;
  bool HasRoomFor(const std::vector<Eigen::Vector3d>& corners) const;
  bool IsTakeoffCommandActive() const;
  // `push` is what the obstacles add to its acceleration
  void SyncJSBSimStateToKinematics(
      const Kinematics& kinematics,
      const Accelerations& push = Accelerations::Zero());
  // Lets the ground push as it does in the state in which JSBSim is now
  void UpdateGroundForces(const Accelerations& push);
  // Takes mass and inertia from JSBSim, which owns them (they change with fuel)
  void UpdateMassPropertiesFromModel();
  bool IsModelTouchingGround() const;
  // Whether JSBSim's ground reactions hold the vehicle on the surface that was
  // hit. False for models without contacts and for roofs and other objects that
  // JSBSim's ground does not include.
  bool IsHitOnModelGround() const;
  Kinematics GetKinematicsFromModel();
  Vector3 GetModelAngularAcceleration();
  Vector3 GetModelLinearAcceleration();
  Vector3 GetModelAngularVelocity();
  Vector3 GetModelLinearVelocity();
  Quaternion GetModelOrientation();
  Vector3 GetModelPosition();
  Vector3 GetModelCoordinates();
  void SetJSBSimAltitudeGrounded(float delta_altitude);
  // Empty when JSBSim's state is usable, otherwise why it is not.
  std::string CheckModelState() const;
  void MarkStateDiverged(const std::string& reason);
  Kinematics GetFrozenKinematics() const;

  Vector3d home_geopoint_;
  std::shared_ptr<JSBSim::FGFDMExec> model_;
  double jsbsim_dt_sec_ = kDefaultJSBSimDtSec;
  bool jsbsim_initialized_ = false;
  bool state_diverged_ = false;
};

// -----------------------------------------------------------------------------
// class JSBSimPhysicsModel

class JSBSimPhysicsModel {
 public:
  JSBSimPhysicsModel() {}
  ~JSBSimPhysicsModel() {}

  void SetWrenchesOnPhysicsBody(std::shared_ptr<BasePhysicsBody> body);

  // The whole step of a body that is alone
  void StepPhysicsBody(TimeNano dt_nanos,
                       std::shared_ptr<BasePhysicsBody> body);

  // The same in two parts: first where the body gets to if nothing is in its
  // way, and then what the obstacles make of that. In between, others that it
  // would hit can push it.
  void PlanStep(TimeNano dt_nanos, std::shared_ptr<BasePhysicsBody> body);
  void FinishStep(TimeNano dt_nanos, std::shared_ptr<BasePhysicsBody> body);

  Kinematics CalcNextKinematicsGrounded(const Vector3& position,
                                        const Quaternion& orientation);

  Kinematics CalcNextKinematicsNoCollision(
      TimeNano dt_nanos, std::shared_ptr<JSBSimPhysicsBody>& fp_body);

  Kinematics CalcNextKinematicsWithCollision(
      TimeSec dt_sec, std::shared_ptr<JSBSimPhysicsBody>& fp_body);

 protected:
  static constexpr float kDragMinVelocity = 0.1f;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_JSBSIM_PHYSICS_HPP_
