// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#include "physics_world.hpp"

#include <algorithm>
#include <utility>

#include "core_sim/actor/robot.hpp"
#include "core_sim/physics_common_types.hpp"
#include "core_sim/scene.hpp"
#include "fast_physics.hpp"
#include "jsbsim_physics.hpp"
#include "obstacle_surfaces.hpp"
#include "unreal_physics.hpp"
#include "world_obstacles.hpp"

namespace microsoft {
namespace projectairsim {

void PhysicsWorld::AddRobot(const Robot& robot) {
  // TODO Handle case of blank robot object with nullptr to impl
  robots_.push_back(robot);

  // Note: The model variants need to be constructed  in place to avoid move
  // semantics to allow for atomic/mutex data members).
  if (robot.GetPhysicsType() == PhysicsType::kFastPhysics) {
    // Construct physics body passing params from robot JSON physics params
    auto fast_physics_body = std::make_shared<FastPhysicsBody>(robot);

    // Add physics body pointer to physics world
    AddPhysicsBody(fast_physics_body);

    // Add FastPhysics model to the world's models if not already added
    if (physics_models_.count(PhysicsType::kFastPhysics) == 0) {
      physics_models_.emplace(PhysicsType::kFastPhysics,
                              std::in_place_type<FastPhysicsModel>);
    }
  } else if (robot.GetPhysicsType() == PhysicsType::kMatlabPhysics) {
    // Construct physics body passing params from robot JSON physics params
    auto matlab_physics_body = std::make_shared<MatlabPhysicsBody>(robot);

    // Add physics body pointer to physics world
    AddPhysicsBody(matlab_physics_body);

    // Add MatlabPhysics model to the world's models if not already added
    if (physics_models_.count(PhysicsType::kMatlabPhysics) == 0) {
      physics_models_.emplace(PhysicsType::kMatlabPhysics,
                              std::in_place_type<MatlabPhysicsModel>);
    }
  } else if (robot.GetPhysicsType() == PhysicsType::kUnrealPhysics) {
    if (!robot.GetUnrealVehicleClass().empty()) {
      // Unreal vehicle actors own their Chaos physics in UE. ProjectAirSim only
      // mirrors kinematics and sensor state, so no core sim body is needed.
      return;
    }

    // Make an UnrealPhysicsBody to aggregate actuator outputs and pass wrench
    // to UnrealRobot to be applied at Unreal's next physics step
    auto unreal_physics_body = std::make_shared<UnrealPhysicsBody>(robot);

    // Add physics body pointer to physics world
    AddPhysicsBody(unreal_physics_body);

    // Add UnrealPhysics model to the world's models if not already added.
    if (physics_models_.count(PhysicsType::kUnrealPhysics) == 0) {
      physics_models_.emplace(PhysicsType::kUnrealPhysics,
                              std::in_place_type<UnrealPhysicsModel>);
    }
  } else if (robot.GetPhysicsType() == PhysicsType::kJSBSimPhysics) {
    // Construct physics body passing params from robot JSON physics params
    auto jsb_physics_body =
        std::make_shared<JSBSimPhysicsBody>(robot);
    jsb_physics_body->SetGround(&obstacles_);

    // Add physics body pointer to physics world
    AddPhysicsBody(jsb_physics_body);

    // Add FastPhysics model to the world's models if not already added
    if (physics_models_.count(PhysicsType::kJSBSimPhysics) == 0) {
      physics_models_.emplace(PhysicsType::kJSBSimPhysics,
                              std::in_place_type<JSBSimPhysicsModel>);
    }
  }
}

void PhysicsWorld::AddPhysicsBody(
    std::shared_ptr<BasePhysicsBody> physics_body) {
  physics_bodies_.push_back(physics_body);
  physics_bodies_ref_.push_back(physics_body.get());
}

const std::vector<BasePhysicsBody*>& PhysicsWorld::GetPhysicsBodies() const {
  return physics_bodies_ref_;
}

bool PhysicsWorld::SetRobotBody(const std::string& robot_id,
                                const std::vector<Eigen::Vector3d>& points) {
  const auto robot = std::find_if(
      robots_.begin(), robots_.end(),
      [&](const Robot& other) { return other.GetID() == robot_id; });
  const auto body = std::find_if(
      physics_bodies_.begin(), physics_bodies_.end(),
      [&](const auto& other) { return other->GetName() == robot_id; });
  if (robot == robots_.end() || body == physics_bodies_.end()) return false;

  RobotContacts* contacts = nullptr;
  if (auto* fast = dynamic_cast<FastPhysicsBody*>(body->get())) {
    if (fast->SetObstacles(&obstacles_, points))
      contacts = &fast->GetContacts();
  } else if (auto* jsbsim = dynamic_cast<JSBSimPhysicsBody*>(body->get())) {
    if (jsbsim->SetObstacles(&obstacles_, points))
      contacts = &jsbsim->GetContacts();
  }
  if (contacts != nullptr) {
    movers_.AddRobot(*robot, *body, contacts);
    return true;
  }
  movers_.AddRobot(*robot, *body,
                   MakeConvexShape(GetRobotCorners(*robot, points)));
  return false;
}

void PhysicsWorld::AddActor(const EnvActor& actor) { actors_.push_back(actor); }

const EnvActor* PhysicsWorld::FindActor(const std::string& actor_id) const {
  for (const EnvActor& actor : actors_)
    if (actor.GetID() == actor_id) return &actor;
  return nullptr;
}

bool PhysicsWorld::SetActorBody(
    const std::string& actor_id,
    const std::vector<std::vector<Eigen::Vector3d>>& solids) {
  const EnvActor* actor = FindActor(actor_id);
  if (actor == nullptr) return false;
  std::vector<ConvexShape> shapes;
  for (const auto& points : solids) {
    for (const auto& point : points)
      if (!point.allFinite()) return false;
    shapes.push_back(MakeConvexShape(points));
  }
  return movers_.AddActor(*actor, std::move(shapes));
}

void PhysicsWorld::SetWorld(std::shared_ptr<const GeneratedWorld> world) {
  world_ = std::move(world);
  ClearObstacles();
  if (world_ == nullptr) return;
  for (const WorldMover& mover : world_->movers) {
    if (const EnvActor* actor = FindActor(mover.name))
      movers_.AddActor(*actor, MakeShapes(world_->models[mover.model]), false);
  }
}

void PhysicsWorld::ClearObstacles() {
  obstacles_.Clear();
  if (world_ != nullptr) AddWorld(*world_, &obstacles_);
  movers_.ForgetObstacles();
}

void PhysicsWorld::RemoveAllBodiesAndModels() {
  movers_.Clear();
  robots_.clear();
  actors_.clear();
  physics_bodies_.clear();
  physics_bodies_ref_.clear();
  physics_models_.clear();
  SetWorld(nullptr);
}

void PhysicsWorld::ShowTo(Surroundings* surroundings) {
  surroundings->Add(std::make_shared<ObstacleSurfaces>(
      obstacles_, movers_, &surroundings->GetThings()));
}

void PhysicsWorld::SetSceneTickCallbacks(Scene& scene) {
  // Link callback functions for scene tick to call physics world functions
  scene.SetCallbackPhysicsStart([this]() { this->Start(); });

  scene.SetCallbackPhysicsSetWrenches(
      [this]() { this->SetWrenchesOnPhysicsBodies(); });

  scene.SetCallbackPhysicsStep(
      [this](TimeNano dt_nanos) { this->StepPhysicsWorld(dt_nanos); });

  scene.SetCallbackPhysicsStop([this]() { this->Stop(); });
}

void PhysicsWorld::Start() {
  for (auto body : physics_bodies_) {
    switch (body->GetPhysicsType()) {
      case PhysicsType::kFastPhysics: {
        break;
      }
      case PhysicsType::kMatlabPhysics: {
        // Matlab physics needs to start with sim scene to handle starting the
        // NNG communication loops.
        std::shared_ptr<MatlabPhysicsBody> matlab_body =
            std::dynamic_pointer_cast<MatlabPhysicsBody>(body);
        if (matlab_body) {
          auto& matlab_model = std::get<MatlabPhysicsModel>(
              physics_models_.at(PhysicsType::kMatlabPhysics));

          matlab_model.Start(matlab_body);
        }
        break;
      }
      case PhysicsType::kUnrealPhysics: {
        break;
      }
      case PhysicsType::kJSBSimPhysics: {
        break;
      }
      default: {
        break;
      }
    }
  }
}

void PhysicsWorld::SetWrenchesOnPhysicsBodies() {
  for (auto body : physics_bodies_) {
    switch (body->GetPhysicsType()) {
      case PhysicsType::kFastPhysics: {
        auto& fp_model = std::get<FastPhysicsModel>(
            physics_models_.at(PhysicsType::kFastPhysics));
        fp_model.SetWrenchesOnPhysicsBody(body);
        break;
      }
      case PhysicsType::kMatlabPhysics: {
        auto& matlab_model = std::get<MatlabPhysicsModel>(
            physics_models_.at(PhysicsType::kMatlabPhysics));
        matlab_model.SetWrenchesOnPhysicsBody(body);
        break;
      }
      case PhysicsType::kUnrealPhysics: {
        auto& up_model = std::get<UnrealPhysicsModel>(
            physics_models_.at(PhysicsType::kUnrealPhysics));
        up_model.SetWrenchesOnPhysicsBody(body);
        break;
      }
      case PhysicsType::kJSBSimPhysics: {
        auto& jsb_model = std::get<JSBSimPhysicsModel>(
            physics_models_.at(PhysicsType::kJSBSimPhysics));
        jsb_model.SetWrenchesOnPhysicsBody(body);
        break;
      }
      default: {
        break;
      }
    }
  }
}

void PhysicsWorld::StepPhysicsWorld(TimeNano dt_nanos) {
  // First everybody finds out where it gets to alone. Those who would meet on
  // the way push each other, and only then they go there.
  for (const auto& body : physics_bodies_) {
    if (auto* fast_physics = FindModel<FastPhysicsModel>(*body)) {
      fast_physics->PlanStep(dt_nanos, body);
    } else if (auto* jsbsim = FindModel<JSBSimPhysicsModel>(*body)) {
      jsbsim->PlanStep(dt_nanos, body);
    }
  }
  movers_.Meet(SimClock::Get()->NanosToSec(dt_nanos));
  for (const auto& body : physics_bodies_) {
    if (auto* fast_physics = FindModel<FastPhysicsModel>(*body)) {
      fast_physics->FinishStep(dt_nanos, body);
    } else if (auto* jsbsim = FindModel<JSBSimPhysicsModel>(*body)) {
      jsbsim->FinishStep(dt_nanos, body);
    } else if (auto* matlab = FindModel<MatlabPhysicsModel>(*body)) {
      matlab->StepPhysicsBody(dt_nanos, body);
    }  // Unreal moves its bodies itself
    movers_.FinishStepOf(*body);
  }
}

void PhysicsWorld::Stop() {
  for (auto body : physics_bodies_) {
    switch (body->GetPhysicsType()) {
      case PhysicsType::kFastPhysics: {
        break;
      }
      case PhysicsType::kMatlabPhysics: {
        // Matlab physics needs to stop with sim scene to handle stopping the
        // NNG communication loops.
        std::shared_ptr<MatlabPhysicsBody> matlab_body =
            std::dynamic_pointer_cast<MatlabPhysicsBody>(body);
        if (matlab_body) {
          auto& matlab_model = std::get<MatlabPhysicsModel>(
              physics_models_.at(PhysicsType::kMatlabPhysics));

          matlab_model.Stop(matlab_body);
        }
        break;
      }
      case PhysicsType::kUnrealPhysics: {
        break;
      }
      default: {
        break;
      }
    }
  }
}

}  // namespace projectairsim
}  // namespace microsoft
