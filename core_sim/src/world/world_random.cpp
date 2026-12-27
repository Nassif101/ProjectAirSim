// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "world_random.hpp"

#include <array>
#include <cmath>

#include "core_sim/math_utils.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

constexpr uint64_t kStep = 0x9e3779b97f4a7c15;

// SplitMix64, https://doi.org/10.1145/2714064.2660195
uint64_t Mix(uint64_t number) {
  number = (number ^ (number >> 30)) * 0xbf58476d1ce4e5b9;
  number = (number ^ (number >> 27)) * 0x94d049bb133111eb;
  return number ^ (number >> 31);
}

uint64_t MixWithName(uint64_t seed, const std::string& name) {
  uint64_t mixed = 0xcbf29ce484222325;  // FNV-1a
  for (unsigned char letter : name) mixed = (mixed ^ letter) * 0x100000001b3;
  return Mix(Mix(seed + kStep) ^ mixed);
}

double Smooth(double part) {
  return part * part * part * (part * (6.0 * part - 15.0) + 10.0);
}

double Blend(double a, double b, double part) { return a + part * (b - a); }

}  // namespace

WorldRandom::WorldRandom(uint64_t seed, const std::string& part)
    : state_(MixWithName(seed, part)) {}

uint64_t WorldRandom::GetNumber() { return Mix(state_ += kStep); }

double WorldRandom::Get(double low, double high) {
  const double part = static_cast<double>(GetNumber() >> 11) * 0x1.0p-53;
  return low + part * (high - low);
}

int WorldRandom::GetInt(int low, int high) {
  return low + static_cast<int>(Get(0.0, 1.0) * (high - low + 1));
}

bool WorldRandom::IsTrue(double chance) { return Get(0.0, 1.0) < chance; }

double WorldRandom::GetNormal(double mean, double deviation) {
  const double size = std::sqrt(-2.0 * std::log(1.0 - Get(0.0, 1.0)));
  return mean + deviation * size * std::cos(Get(0.0, 2.0 * M_PI));
}

WorldNoise::WorldNoise(uint64_t seed, const std::string& part)
    : seed_(MixWithName(seed, part)) {}

double WorldNoise::GetSlope(int64_t x, int64_t y, double from_x,
                            double from_y) const {
  const uint64_t corner =
      Mix(seed_ ^ Mix(static_cast<uint64_t>(x) * kStep +
                      Mix(static_cast<uint64_t>(y) + kStep)));
  // Places next to each other ask for the same corners again and again, and the
  // cosine takes longer than everything else here
  struct Direction {
    uint64_t corner = 0;
    double x = 1.0, y = 0.0;
  };
  thread_local std::array<Direction, 1024> known;
  Direction& direction = known[corner % known.size()];
  if (direction.corner != corner) {
    const double angle =
        static_cast<double>(corner >> 11) * 0x1.0p-53 * 2 * M_PI;
    direction = {corner, std::cos(angle), std::sin(angle)};
  }
  return direction.x * from_x + direction.y * from_y;
}

double WorldNoise::Get(double x, double y) const {
  const double low_x = std::floor(x), low_y = std::floor(y);
  const double in_x = x - low_x, in_y = y - low_y;
  const auto cell_x = static_cast<int64_t>(low_x);
  const auto cell_y = static_cast<int64_t>(low_y);
  const double part = Smooth(in_x);
  const double noise = Blend(
      Blend(GetSlope(cell_x, cell_y, in_x, in_y),
            GetSlope(cell_x + 1, cell_y, in_x - 1.0, in_y), part),
      Blend(GetSlope(cell_x, cell_y + 1, in_x, in_y - 1.0),
            GetSlope(cell_x + 1, cell_y + 1, in_x - 1.0, in_y - 1.0), part),
      Smooth(in_y));
  return noise * std::sqrt(2.0);
}

double WorldNoise::GetRough(double x, double y, int layers) const {
  double sum = 0.0, size = 1.0;
  for (int layer = 0; layer < layers; ++layer) {
    // Shifted, so that not all of them are zero at the same places
    sum += size * Get(x + 17.3 * layer, y - 9.1 * layer);
    size *= 0.5;
    x *= 2.0;
    y *= 2.0;
  }
  return sum;
}

}  // namespace projectairsim
}  // namespace microsoft
