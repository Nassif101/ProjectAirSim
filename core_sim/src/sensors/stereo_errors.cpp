// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/sensors/stereo_errors.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {
constexpr float kNothing = std::numeric_limits<float>::quiet_NaN();

// Sorts `count` rows of numbers, which lie one behind the other, column by
// column, until the middle one has the number in the middle. `count` is odd.
void FindMiddle(float* rows, int count, int width) {
  for (int last = count - 1; last >= count / 2; --last) {
    for (int i = 0; i < last;
         ++i) {  // the largest number moves to the last row
      float* const low = rows + i * width;
      float* const high = low + width;
      for (int x = 0; x < width; ++x) {
        const float a = low[x];
        const float b = high[x];
        low[x] = std::min(a, b);
        high[x] = std::max(a, b);
      }
    }
  }
}

// The sum of four equally likely numbers is already close to a normal
// distribution. The average is 0.
int32_t Roll(std::mt19937* random) {
  const uint32_t a = (*random)();
  const uint32_t b = (*random)();
  return static_cast<int32_t>((a & 0xFFFF) + (a >> 16) + (b & 0xFFFF) +
                              (b >> 16)) -
         2 * 0xFFFF;
}
constexpr double kRollDeviation = 37837.23;  // sqrt(4 * (65536^2 - 1) / 12)
}  // namespace

StereoErrors::StereoErrors(const StereoSettings& settings, int width,
                           int height, double focal_length,
                           std::vector<float> ahead)
    : settings_(settings),
      width_(width),
      height_(height),
      disparity_at_1m_(static_cast<float>(focal_length * settings.baseline)),
      ahead_(std::move(ahead)) {}

void StereoErrors::AddTo(float* depths, std::ptrdiff_t to_next_row,
                         std::mt19937 random) const {
  const auto get_ahead = [this](int x, int y) {
    return ahead_.empty() ? 1.0f : ahead_[static_cast<size_t>(y) * width_ + x];
  };

  // 0 where there is nothing. That is also right for the sky: far away, the
  // difference between both images disappears.
  std::vector<float> disparities(static_cast<size_t>(width_) * height_, 0.0f);
  for (int y = 0; y < height_; ++y) {
    const float* const row = depths + y * to_next_row;
    float* const disparity = &disparities[static_cast<size_t>(y) * width_];
    for (int x = 0; x < width_; ++x) {
      const float depth = row[x] * get_ahead(x, y);
      if (depth > 0.0f && std::isfinite(depth))
        disparity[x] = disparity_at_1m_ / depth;
    }
  }

  if (settings_.patch_size > 1) LookAtPatches(&disparities);
  std::vector<float> noise;
  if (settings_.disparity_noise > 0.0f) noise = MakeNoise(&random);

  for (int y = 0; y < height_; ++y) {
    float* const row = depths + y * to_next_row;
    const size_t first = static_cast<size_t>(y) * width_;
    HideFromRightLens(&disparities[first]);
    for (int x = 0; x < width_; ++x) {
      float disparity = disparities[first + x];
      const float ahead = get_ahead(x, y);
      row[x] = kNothing;
      if (!(disparity > 0.0f && ahead > 0.0f)) continue;

      if (!noise.empty())
        disparity += settings_.disparity_noise * noise[first + x];
      if (settings_.disparity_step > 0.0f) {
        disparity = settings_.disparity_step *
                    std::round(disparity / settings_.disparity_step);
      }
      if (disparity <= 0.0f) continue;
      const float depth = disparity_at_1m_ / disparity;
      if (depth >= settings_.nearest && depth <= settings_.farthest)
        row[x] = depth / ahead;
    }
  }
}

void StereoErrors::LookAtPatches(std::vector<float>* disparities) const {
  // The middle number of a square would take long to find. First along the rows
  // and then along the columns is nearly the same.
  const int size = settings_.patch_size;
  const int half = size / 2;
  std::vector<float> rows(static_cast<size_t>(size) * width_);
  const float* const middle = &rows[static_cast<size_t>(half) * width_];
  auto& image = *disparities;

  for (int y = 0; y < height_; ++y) {
    float* const row = &image[static_cast<size_t>(y) * width_];
    for (int i = 0; i < size; ++i) {
      for (int x = 0; x < width_; ++x)
        rows[static_cast<size_t>(i) * width_ + x] =
            row[std::clamp(x + i - half, 0, width_ - 1)];
    }
    FindMiddle(rows.data(), size, width_);
    std::copy_n(middle, width_, row);
  }

  const auto before = image;
  for (int y = 0; y < height_; ++y) {
    for (int i = 0; i < size; ++i) {
      const size_t from = std::clamp(y + i - half, 0, height_ - 1);
      std::copy_n(&before[from * width_], width_,
                  &rows[static_cast<size_t>(i) * width_]);
    }
    FindMiddle(rows.data(), size, width_);
    std::copy_n(middle, width_, &image[static_cast<size_t>(y) * width_]);
  }
}

void StereoErrors::HideFromRightLens(float* row) const {
  // In the image of the right lens, everything is farther to the left by its
  // disparity. Where two things meet there, only the nearer one can be seen.
  std::vector<float> seen(width_ + 1, 0.0f);
  for (int x = 0; x < width_; ++x) {
    const float place = x - row[x];
    if (place < 0.0f) continue;
    const int column = static_cast<int>(place);
    seen[column] = std::max(seen[column], row[x]);
    seen[column + 1] = std::max(seen[column + 1], row[x]);
  }
  for (int x = 0; x < width_; ++x) {
    const float place = x - row[x];
    const int column = static_cast<int>(std::max(place, 0.0f));
    // On the same surface, neighbors differ by less than a pixel
    if (place < 0.0f ||
        std::min(seen[column], seen[column + 1]) > row[x] + 1.0f)
      row[x] = 0.0f;
  }
}

std::vector<float> StereoErrors::MakeNoise(std::mt19937* random) const {
  // Each pixel gets the sum of all random numbers in the patch around it.
  // They are integers: floats would drift away, because each sum is made from
  // the one before by adding what is new and taking away what is not in it any
  // more.
  const int size = settings_.patch_size;
  const auto scale = static_cast<float>(1.0 / (kRollDeviation * size));
  std::vector<int32_t> numbers(width_ + size - 1);
  std::vector<int32_t> rows(static_cast<size_t>(size) * width_, 0);
  std::vector<int32_t> sums(width_, 0);
  std::vector<float> noise;
  noise.reserve(static_cast<size_t>(width_) * height_);
  for (int y = 0; y < height_ + size - 1; ++y) {
    for (auto& number : numbers) number = Roll(random);
    int32_t* const row = &rows[static_cast<size_t>(y % size) * width_];
    int32_t sum = 0;
    for (int i = 0; i < size - 1; ++i) sum += numbers[i];
    for (int x = 0; x < width_; ++x) {
      sum += numbers[x + size - 1];
      sums[x] += sum - row[x];
      row[x] = sum;
      sum -= numbers[x];
    }
    if (y < size - 1) continue;
    for (int x = 0; x < width_; ++x) noise.push_back(scale * sums[x]);
  }
  return noise;
}

}  // namespace projectairsim
}  // namespace microsoft
