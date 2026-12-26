// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_WORLD_WORLD_RANDOM_HPP_
#define CORE_SIM_SRC_WORLD_WORLD_RANDOM_HPP_

#include <cstdint>
#include <string>

namespace microsoft {
namespace projectairsim {

// Random numbers that are the same for the same seed, whatever compiler or
// computer it is. Those of the standard library are not. C++ does not say which
// part of an expression comes first, so none may use this twice.
class WorldRandom {
 public:
  // Every part of a world, like "trees", has its own numbers. So more trees do
  // not change the hills.
  WorldRandom(uint64_t seed, const std::string& part);

  double Get(double low, double high);
  int GetInt(int low, int high);  // `high` is possible too
  bool IsTrue(double chance);
  double GetNormal(double mean, double deviation);

  uint64_t GetNumber();

 private:
  uint64_t state_;
};

// Smooth hills and patches between about -1 and 1. It changes over a distance
// of about 1.
class WorldNoise {
 public:
  WorldNoise(uint64_t seed, const std::string& part);

  double Get(double x, double y) const;

  // Adds smaller and smaller ones, each half as large as the one before
  double GetRough(double x, double y, int layers) const;

 private:
  // A direction for each corner of the grid
  double GetSlope(int64_t x, int64_t y, double from_x, double from_y) const;

  uint64_t seed_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_WORLD_WORLD_RANDOM_HPP_
