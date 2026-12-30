// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SENSORS_STEREO_ERRORS_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SENSORS_STEREO_ERRORS_HPP_

#include <cstddef>
#include <limits>
#include <random>
#include <vector>

namespace microsoft {
namespace projectairsim {

// What a depth camera is like that compares the images of two lenses
struct StereoSettings {
  float baseline = 0.0f;  // m from the left lens to the right one

  // Such a camera measures how far the places of the same thing in both images
  // are apart. That is called disparity and counted in pixels.
  float disparity_noise = 0.0f;  // standard deviation
  float disparity_step = 0.0f;   // only multiples of it are known, 0 for any

  // Patches of this many pixels in a square are compared. An odd number.
  int patch_size = 5;

  // Depths that the camera can tell, in m
  float nearest = 0.0f;
  float farthest = std::numeric_limits<float>::infinity();
};

// Turns the true depths of an image into those that a stereo camera measures:
// - The farther away something is, the less its two places are apart. So the
//   error grows with the square of the depth.
// - Pixels beside each other are compared with nearly the same patch, so they
//   have nearly the same error. A wall looks like an egg carton.
// - Things that are thinner than half a patch get lost.
// - What only the left lens sees has no depth. That is a shadow on the left
//   side of everything near, and the left edge of the image.
class StereoErrors {
 public:
  static constexpr int kLargestPatch = 15;  // pixels

  // `focal_length` is in pixels. Depths are measured straight ahead, along the
  // axis of the lens. If an image has the distance from the camera instead,
  // `ahead` tells for each pixel, row by row from the top, which part of it is
  // straight ahead.
  StereoErrors(const StereoSettings& settings, int width, int height,
               double focal_length, std::vector<float> ahead = {});

  // `depths` points to the upper left pixel. From each row to the next one are
  // `to_next_row` numbers, also less than 0. Finite numbers above 0 are depths,
  // everything else is nothing. Where the camera measures nothing, the result
  // is not a number.
  void AddTo(float* depths, std::ptrdiff_t to_next_row,
             std::mt19937 random) const;

 private:
  // Things that fill less than half of a patch disappear
  void LookAtPatches(std::vector<float>* disparities) const;

  // Takes away what the right lens doesn't see
  void HideFromRightLens(float* row) const;

  // With a standard deviation of 1, and alike within a patch
  std::vector<float> MakeNoise(std::mt19937* random) const;

  StereoSettings settings_;
  int width_;
  int height_;
  float disparity_at_1m_;
  std::vector<float> ahead_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SENSORS_STEREO_ERRORS_HPP_
