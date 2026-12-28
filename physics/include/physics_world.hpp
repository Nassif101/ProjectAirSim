// Copyright (C) Microsoft Corporation. 
// Copyright (C) 2025 IAMAI CONSULTING CORP

// MIT License. All rights reserved.

#ifndef PHYSICS_INCLUDE_PHYSICS_WORLD_HPP_
#define PHYSICS_INCLUDE_PHYSICS_WORLD_HPP_

#include <memory>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

#include "core_sim/actor/robot.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/scene.hpp"
#include "core_sim/world/generated_world.hpp"
#include "fast_physics.hpp"
#include "jsbsim_physics.hpp"
#include "matlab_physics.hpp"
#include "movers.hpp"
#include "obstacles.hpp"
#include "unreal_physics.hpp"

namespace microsoft {
namespace projectairsim {

// Use physics model classes as std::variant so that they can have unique
// methods and not force a common base class interface. If a common interface
// is decided that could work for all physics types, this could be changed to
// use standard base-class inheritance instead of variants.
using ModelVariant =
    std::variant<FastPhysicsModel, UnrealPhysicsModel, MatlabPhysicsModel, JSBSimPhysicsModel>;

class PhysicsWorld {
 public:
  PhysicsWorld() {}
  ~PhysicsWorld() {}

  void AddRobot(const Robot& robot);

  void AddPhysicsBody(std::shared_ptr<BasePhysicsBody> physics_body);

  const std::vector<BasePhysicsBody*>& GetPhysicsBodies() const;

  // What the robots can hit. The program that shows the world fills it, and
  // SetWorld() does.
  Obstacles& GetObstacles() { return obstacles_; }

  // Adds somebody who moves on its own path. Robots can hit it when its body is
  // known: SetWorld() tells it for those who belong to the world, and the
  // program that shows the others has to call SetActorBody().
  void AddActor(const EnvActor& actor);

  // Its body are the solids around these groups of points, seen from its place.
  // Returns false if there is no such actor or if they are no solids.
  bool SetActorBody(const std::string& actor_id,
                    const std::vector<std::vector<Eigen::Vector3d>>& solids);

  // Adds the world that the simulator has made for a scene, after its actors.
  // Can be nullptr.
  void SetWorld(std::shared_ptr<const GeneratedWorld> world);

  // Forgets all obstacles but those of SetWorld() and those that move
  void ClearObstacles();

  // Puts a robot in the way of all others for which this was called too, so
  // they can hit each other, push each other and stand on each other.
  //
  // It also makes the robot look itself for obstacles in its way. It gets the
  // shape of the solid around these points, seen from its origin, and its
  // propellers or wing. If there are no points, a simple box stands for its
  // body. If this returns false, the program that shows the world has to report
  // what it touches: that is so for robots with wheels in fast physics, and for
  // all in other physics than fast physics and JSBSim. Others still hit those,
  // but can't push them. To be called before the simulation starts.
  bool SetRobotBody(const std::string& robot_id,
                    const std::vector<Eigen::Vector3d>& points);

  // Also forgets the obstacles and the world
  void RemoveAllBodiesAndModels();

  // Lets the rays of sensors get to everything that is an obstacle, and to the
  // robots and actors. The world of SetWorld() has to show itself.
  void ShowTo(Surroundings* surroundings);

  void SetSceneTickCallbacks(Scene& scene);

  void Start();

  void SetWrenchesOnPhysicsBodies();

  void StepPhysicsWorld(TimeNano dt_nanos);

  void Stop();

 protected:
  // Returns nullptr if there is none with this name
  const EnvActor* FindActor(const std::string& actor_id) const;

  // Finds the model that moves a body, or nullptr if it is of another kind
  template <typename Model>
  Model* FindModel(const BasePhysicsBody& body) {
    const auto found = physics_models_.find(body.GetPhysicsType());
    if (found == physics_models_.end()) return nullptr;
    return std::get_if<Model>(&found->second);
  }

  std::shared_ptr<const GeneratedWorld> world_;
  Obstacles obstacles_;
  Movers movers_{&obstacles_};
  std::vector<Robot> robots_;
  std::vector<EnvActor> actors_;
  std::vector<std::shared_ptr<BasePhysicsBody>> physics_bodies_;
  std::vector<BasePhysicsBody*> physics_bodies_ref_;
  std::unordered_map<PhysicsType, ModelVariant> physics_models_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // PHYSICS_INCLUDE_PHYSICS_WORLD_HPP_
