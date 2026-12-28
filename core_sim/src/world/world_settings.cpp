// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_settings.hpp"

#include <cmath>
#include <sstream>

#include "core_sim/error.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

constexpr double kBiggestSeed = 9007199254740992.0;  // exact in every language

std::string Write(double number) {
  std::ostringstream text;
  text << number;
  return text.str();
}

// To the next whole number. The last digit of `number` depends on the
// processor. So from the middle between two it always goes up, also if it is a
// tiny bit below that.
double Round(double number) { return std::floor(number + 0.5 + 1e-6); }

}  // namespace

WorldSettings::WorldSettings(const nlohmann::json& given) : given_(given) {
  if (!given.is_object()) throw Error("'world' has to be a group of settings.");
  const auto type = given.find("type");
  if (type == given.end() || !type->is_string())
    throw Error("'world' needs a 'type', for example \"forest\".");
  type_ = type->get<std::string>();
  used_["type"] = type_;

  const double seed = Read("seed", 0.0, 0.0, kBiggestSeed);
  if (seed != std::floor(seed))
    throw Error("'seed' of the world has to be a whole number.");
  seed_ = static_cast<uint64_t>(seed);
  used_["seed"] = seed_;
  difficulty_ = Read("difficulty", 0.5, 0.0, 1.0);
}

double WorldSettings::Read(const std::string& name, double otherwise,
                           double lowest, double highest) {
  double value = otherwise;
  const auto found = given_.find(name);
  if (found != given_.end()) {
    if (!found->is_number())
      throw Error("'" + name + "' of the world has to be a number.");
    value = found->get<double>();
    if (!(value >= lowest && value <= highest)) {
      throw Error("'" + name + "' of the world has to be between " +
                  Write(lowest) + " and " + Write(highest) + ", not " +
                  Write(value) + ".");
    }
  }
  used_[name] = value;
  return value;
}

double WorldSettings::Get(const std::string& name, double easy, double hard,
                          double lowest, double highest) {
  // To the millimetre, so that nobody has to read 0.8999999999999999
  const double value = easy + difficulty_ * (hard - easy);
  return Read(name, Round(1000.0 * value) / 1000.0, lowest, highest);
}

int WorldSettings::GetCount(const std::string& name, double easy, double hard,
                            int least, int most) {
  const double value = easy + difficulty_ * (hard - easy);
  const double count = Read(name, Round(value), least, most);
  if (count != std::floor(count))
    throw Error("'" + name + "' of the world has to be a whole number.");
  used_[name] = static_cast<int>(count);
  return static_cast<int>(count);
}

void WorldSettings::TellIfFewer(const std::string& name, int count,
                                GeneratedWorld* world) const {
  const int wanted = used_.at(name).get<int>();
  if (count >= wanted) return;
  if (count == 0) {
    world->remarks.push_back("There is no room for any '" + name + "'.");
  } else {
    world->remarks.push_back("There is only room for " + std::to_string(count) +
                             " of " + std::to_string(wanted) + " '" + name +
                             "'.");
  }
}

nlohmann::json WorldSettings::Finish() const {
  for (const auto& setting : given_.items()) {
    if (used_.contains(setting.key())) continue;
    std::string names;
    for (const auto& used : used_.items())
      names += (names.empty() ? "" : ", ") + used.key();
    throw Error("'" + setting.key() + "' is no setting of the world '" + type_ +
                "'. It has these: " + names + ".");
  }
  return used_;
}

}  // namespace projectairsim
}  // namespace microsoft
