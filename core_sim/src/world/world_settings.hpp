// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_WORLD_SETTINGS_HPP_
#define CORE_SIM_SRC_WORLD_WORLD_SETTINGS_HPP_

#include <cstdint>
#include <string>

#include "core_sim/world/generated_world.hpp"
#include "json.hpp"

namespace microsoft {
namespace projectairsim {

// What the scene file says about a world. Everything that it does not say
// follows from the difficulty, from 0 for easy to 1 for hard.
class WorldSettings {
 public:
  explicit WorldSettings(const nlohmann::json& given);

  const std::string& GetType() const { return type_; }
  uint64_t GetSeed() const { return seed_; }
  double GetDifficulty() const { return difficulty_; }

  // The value of a setting. Without one in the file it lies between those for
  // an easy and for a hard world.
  double Get(const std::string& name, double easy, double hard, double lowest,
             double highest);
  int GetCount(const std::string& name, double easy, double hard, int least,
               int most);

  // Lets the world tell if it has fewer of something than this setting says
  void TellIfFewer(const std::string& name, int count,
                   GeneratedWorld* world) const;

  // Everything that was used so far. Throws an error if the file has a setting
  // that nobody has asked for, for example because of a typing mistake.
  nlohmann::json Finish() const;

 private:
  double Read(const std::string& name, double otherwise, double lowest,
              double highest);

  nlohmann::json given_;
  nlohmann::json used_;
  std::string type_;
  uint64_t seed_ = 0;
  double difficulty_ = 0.5;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_WORLD_SETTINGS_HPP_
