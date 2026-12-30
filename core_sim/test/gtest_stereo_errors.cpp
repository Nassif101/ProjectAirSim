// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <set>
#include <vector>

#include "core_sim/sensors/stereo_errors.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

namespace {
constexpr int kWidth = 160;
constexpr int kHeight = 120;
constexpr double kFocalLength = 400.0;  // pixels
constexpr float kDisparityAt1m = 20.0f;
constexpr float kInfinite = std::numeric_limits<float>::infinity();
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

using Image = std::vector<float>;

// Of a camera that makes no errors, but only has two lenses
projectairsim::StereoSettings GetSettings() {
  projectairsim::StereoSettings settings;
  settings.baseline = kDisparityAt1m / kFocalLength;
  settings.patch_size = 1;
  return settings;
}

Image MakeWall(float depth) { return Image(kWidth * kHeight, depth); }

// Something in front, from one column up to another one, in all rows
void AddPole(Image* image, int from, int to, float depth) {
  for (int i = 0; i < kWidth * kHeight; ++i) {
    if (i % kWidth >= from && i % kWidth < to) (*image)[i] = depth;
  }
}

Image Measure(const projectairsim::StereoSettings& settings, Image image,
              unsigned int seed = 1) {
  const projectairsim::StereoErrors errors(settings, kWidth, kHeight,
                                           kFocalLength);
  errors.AddTo(image.data(), kWidth, std::mt19937(seed));
  return image;
}

// The columns without any depth. They have to be the same in all rows.
std::set<int> GetEmptyColumns(const Image& image) {
  std::set<int> columns;
  for (int x = 0; x < kWidth; ++x) {
    int count = 0;
    for (int y = 0; y < kHeight; ++y)
      count += std::isnan(image[y * kWidth + x]);
    EXPECT_TRUE(count == 0 || count == kHeight) << "column " << x;
    if (count > 0) columns.insert(x);
  }
  return columns;
}

std::set<int> MakeRange(int from, int to) {
  std::set<int> range;
  for (int i = from; i < to; ++i) range.insert(i);
  return range;
}

// How far the disparities are off, as a share of the noise in the settings.
// Without the left edge, where there are none.
std::vector<std::vector<double>> GetNoise(
    const projectairsim::StereoSettings& settings, unsigned int seed) {
  constexpr float kDepth = 4.0f;
  constexpr int kEdge = 5;
  const auto image = Measure(settings, MakeWall(kDepth), seed);
  std::vector<std::vector<double>> noise(kHeight);
  for (int i = 0; i < kWidth * kHeight; ++i) {
    if (i % kWidth < kEdge) continue;
    noise[i / kWidth].push_back(
        (kDisparityAt1m / image[i] - kDisparityAt1m / kDepth) /
        settings.disparity_noise);
  }
  return noise;
}
}  // namespace

TEST(StereoErrors, OnlyLosesTheLeftEdgeOfAWall) {
  for (const float depth : {1.0f, 4.0f, 20.0f}) {
    const auto image = Measure(GetSettings(), MakeWall(depth));
    // There, the right lens would have to look farther to the left
    const int edge = static_cast<int>(kDisparityAt1m / depth);
    EXPECT_EQ(GetEmptyColumns(image), MakeRange(0, edge)) << depth;
    for (const float number : image) {
      if (std::isnan(number)) continue;
      EXPECT_NEAR(number, depth, 1e-5 * depth);
    }
  }
}

TEST(StereoErrors, LeavesAShadowOnTheLeftOfNearThings) {
  auto image = MakeWall(5.0f);     // 4 pixels apart
  AddPole(&image, 60, 100, 2.0f);  // 10 pixels
  const auto measured = Measure(GetSettings(), image);
  auto empty = MakeRange(0, 4);
  empty.merge(MakeRange(54, 60));
  EXPECT_EQ(GetEmptyColumns(measured), empty);
  for (int i = 0; i < kWidth * kHeight; ++i) {
    if (std::isnan(measured[i])) continue;
    EXPECT_NEAR(measured[i], image[i], 1e-4);
  }
}

TEST(StereoErrors, SeesTheWallOnBothSidesOfAThinThing) {
  // The right lens sees the wall right beside the pole, and only behind it not
  auto image = MakeWall(5.0f);
  AddPole(&image, 60, 63, 2.0f);
  auto empty = MakeRange(0, 4);
  empty.merge(MakeRange(54, 57));
  EXPECT_EQ(GetEmptyColumns(Measure(GetSettings(), image)), empty);
}

TEST(StereoErrors, SeesSlantedSurfaces) {
  // How many more pixels apart from one column to the next one, from 2 on
  for (const float slope : {-0.5f, 0.02f, 0.5f}) {
    Image image;
    for (int i = 0; i < kWidth * kHeight; ++i) {
      const int x = slope < 0.0f ? i % kWidth - kWidth : i % kWidth;
      image.push_back(kDisparityAt1m / (2.0f + slope * x));
    }
    const auto measured = Measure(GetSettings(), image);
    int count = 0;
    for (int x = 90; x < kWidth - 2; ++x)
      count += !std::isnan(measured[50 * kWidth + x]);
    EXPECT_EQ(count, kWidth - 2 - 90) << slope;
  }
}

TEST(StereoErrors, DoesNotSeeSidesThatTurnAwayFromTheRightLens) {
  // The left side of a box that begins between both lenses. From column 90 to
  // 110, the left lens sees it. The right lens sees only the front, and that
  // covers the last 10 columns of the wall too.
  Image image;
  for (int i = 0; i < kWidth * kHeight; ++i) {
    const float apart =
        std::clamp(2.0f + 1.5f * (i % kWidth - 90), 2.0f, 32.0f);
    image.push_back(kDisparityAt1m / apart);
  }
  auto empty = MakeRange(0, 2);
  empty.merge(MakeRange(80, 110));
  EXPECT_EQ(GetEmptyColumns(Measure(GetSettings(), image)), empty);
}

TEST(StereoErrors, GrowWithTheSquareOfTheDepth) {
  auto settings = GetSettings();
  settings.disparity_noise = 0.1f;
  settings.patch_size = 5;
  for (const float depth : {2.0f, 4.0f, 8.0f}) {
    double sum = 0.0;
    double squares = 0.0;
    int count = 0;
    for (unsigned int seed = 0; seed < 4; ++seed) {
      for (const float number : Measure(settings, MakeWall(depth), seed)) {
        if (std::isnan(number)) continue;
        sum += number - depth;
        squares += (number - depth) * (number - depth);
        ++count;
      }
    }
    const double expected =
        settings.disparity_noise * depth * depth / kDisparityAt1m;
    EXPECT_NEAR(std::sqrt(squares / count), expected, 0.06 * expected) << depth;
    EXPECT_NEAR(sum / count, 0.0, 0.1 * expected) << depth;
  }
}

TEST(StereoErrors, AreNormallyDistributed) {
  for (const int patch_size : {1, 7}) {
    auto settings = GetSettings();
    settings.disparity_noise = 0.1f;
    settings.patch_size = patch_size;
    double count = 0.0;
    double within[3] = {};
    for (unsigned int seed = 0; seed < 20; ++seed) {
      for (const auto& row : GetNoise(settings, seed)) {
        count += row.size();
        for (const double number : row) {
          for (int i = 0; i < 3; ++i) within[i] += std::abs(number) < i + 1;
        }
      }
    }
    // Without a patch, there are a bit too few very large errors
    const double tolerance = patch_size > 1 ? 1.0 : 2.0;
    EXPECT_NEAR(within[0] / count, 0.683, 0.01 * tolerance) << patch_size;
    EXPECT_NEAR(within[1] / count, 0.954, 0.005 * tolerance) << patch_size;
    EXPECT_NEAR(within[2] / count, 0.997, 0.0015 * tolerance) << patch_size;
  }
}

TEST(StereoErrors, AreAlikeWithinAPatch) {
  auto settings = GetSettings();
  settings.disparity_noise = 0.1f;
  settings.patch_size = 5;
  for (const int apart : {1, 3, 5, 8}) {
    double along = 0.0;
    double down = 0.0;
    double count_along = 0.0;
    double count_down = 0.0;
    for (unsigned int seed = 0; seed < 20; ++seed) {
      const auto noise = GetNoise(settings, seed);
      for (size_t y = 0; y < noise.size(); ++y) {
        for (size_t x = 0; x < noise[y].size(); ++x) {
          if (x + apart < noise[y].size()) {
            along += noise[y][x] * noise[y][x + apart];
            ++count_along;
          }
          if (y + apart < noise.size()) {
            down += noise[y][x] * noise[y + apart][x];
            ++count_down;
          }
        }
      }
    }
    const double shared = std::max(0.0, 1.0 - apart / 5.0);  // of both patches
    EXPECT_NEAR(along / count_along, shared, 0.03) << apart;
    EXPECT_NEAR(down / count_down, shared, 0.03) << apart;
  }
}

TEST(StereoErrors, ComeInSteps) {
  auto settings = GetSettings();
  settings.disparity_step = 0.25f;
  const auto wall = Measure(settings, MakeWall(3.0f));  // 6.67 pixels apart
  EXPECT_NEAR(wall[kWidth / 2], kDisparityAt1m / 6.75f, 1e-5);

  settings.disparity_noise = 0.5f;
  std::set<float> steps;
  for (const float number : Measure(settings, MakeWall(3.0f))) {
    if (std::isnan(number)) continue;
    const float count = kDisparityAt1m / number / settings.disparity_step;
    EXPECT_NEAR(count, std::round(count), 1e-3);
    steps.insert(std::round(count));
  }
  EXPECT_GT(steps.size(), 8u);
}

TEST(StereoErrors, HaveNoDepthsOutsideOfTheRange) {
  auto settings = GetSettings();
  settings.nearest = 0.5f;
  settings.farthest = 8.0f;
  const auto count = [&settings](float depth) {
    const auto image = Measure(settings, MakeWall(depth));
    return std::count_if(image.begin(), image.end(),
                         [](float number) { return !std::isnan(number); });
  };
  EXPECT_EQ(count(0.49f), 0);
  EXPECT_GT(count(0.51f), 0);
  EXPECT_GT(count(7.9f), 0);
  EXPECT_EQ(count(8.1f), 0);

  // What counts is the measured depth, because it doesn't know the true one
  settings.disparity_noise = 0.1f;
  const auto edge = count(8.0f);
  EXPECT_GT(edge, 0.4 * kWidth * kHeight);
  EXPECT_LT(edge, 0.6 * kWidth * kHeight);
}

TEST(StereoErrors, NeverMeasureLessThanNoDisparity) {
  // At 200 m, the noise is as large as the disparity
  auto settings = GetSettings();
  settings.disparity_noise = 0.1f;
  int empty = 0;
  for (const float number : Measure(settings, MakeWall(200.0f))) {
    empty += std::isnan(number);
    EXPECT_FALSE(number <= 0.0f || std::isinf(number));
  }
  EXPECT_NEAR(empty, 0.159 * kWidth * kHeight, 0.02 * kWidth * kHeight);
}

TEST(StereoErrors, LoseThinThings) {
  auto settings = GetSettings();
  settings.patch_size = 5;
  // Up and down
  for (const int width : {1, 2, 3, 8}) {
    auto image = MakeWall(5.0f);
    AddPole(&image, 60, 60 + width, 2.0f);
    const auto measured = Measure(settings, image);
    const auto row = measured.begin() + 50 * kWidth;
    const auto near_ones = std::count_if(
        row, row + kWidth, [](float number) { return number < 3.0f; });
    EXPECT_EQ(near_ones, width > 2 ? width : 0) << width;
  }
  // From left to right
  for (const int height : {1, 2, 3, 8}) {
    auto image = MakeWall(5.0f);
    std::fill_n(image.begin() + 50 * kWidth, height * kWidth, 2.0f);
    const auto measured = Measure(settings, image);
    int near_ones = 0;
    for (int y = 0; y < kHeight; ++y)
      near_ones += measured[y * kWidth + 80] < 3.0f;
    EXPECT_EQ(near_ones, height > 2 ? height : 0) << height;
  }
}

TEST(StereoErrors, HaveNothingBetweenNearAndFar) {
  auto settings = GetSettings();
  settings.patch_size = 7;
  auto image = MakeWall(5.0f);
  AddPole(&image, 60, 100, 2.0f);
  for (const float number : Measure(settings, image)) {
    EXPECT_TRUE(std::isnan(number) || std::abs(number - 5.0f) < 1e-4 ||
                std::abs(number - 2.0f) < 1e-4)
        << number;
  }
}

TEST(StereoErrors, MeasureNothingWhereThereIsNothing) {
  auto settings = GetSettings();
  settings.disparity_noise = 0.1f;
  for (const float nothing : {kInfinite, 0.0f, -1.0f, kNaN}) {
    for (const int patch_size : {1, 5}) {
      settings.patch_size = patch_size;
      for (const float number : Measure(settings, MakeWall(nothing)))
        EXPECT_TRUE(std::isnan(number)) << nothing;
    }
  }
}

TEST(StereoErrors, AreTheSameForDistancesFromTheCamera) {
  auto settings = GetSettings();
  settings.disparity_noise = 0.1f;
  settings.patch_size = 5;
  settings.farthest = 4.1f;
  auto depths = MakeWall(4.0f);
  AddPole(&depths, 60, 100, 2.0f);

  std::vector<float> ahead;
  auto distances = depths;
  for (int i = 0; i < kWidth * kHeight; ++i) {
    const double x = (i % kWidth - kWidth / 2) / kFocalLength;
    const double y = (i / kWidth - kHeight / 2) / kFocalLength;
    ahead.push_back(static_cast<float>(1.0 / std::hypot(1.0, x, y)));
    distances[i] /= ahead.back();
  }
  const projectairsim::StereoErrors errors(settings, kWidth, kHeight,
                                           kFocalLength, ahead);
  errors.AddTo(distances.data(), kWidth, std::mt19937(1));

  const auto measured = Measure(settings, depths);
  for (int i = 0; i < kWidth * kHeight; ++i) {
    ASSERT_EQ(std::isnan(distances[i]), std::isnan(measured[i])) << i;
    if (std::isnan(measured[i])) continue;
    EXPECT_NEAR(distances[i] * ahead[i], measured[i], 1e-4);
  }

  // Beside or behind the camera, there is no depth
  ahead.assign(ahead.size(), -0.1f);
  projectairsim::StereoErrors(settings, kWidth, kHeight, kFocalLength, ahead)
      .AddTo(distances.data(), kWidth, std::mt19937(1));
  for (const float number : distances) EXPECT_TRUE(std::isnan(number));
}

TEST(StereoErrors, AreTheSameIfTheLowestRowComesFirst) {
  auto settings = GetSettings();
  settings.disparity_noise = 0.1f;
  settings.patch_size = 3;
  Image image;
  for (int i = 0; i < kWidth * kHeight; ++i)
    image.push_back(2.0f + 0.01f * (i / kWidth) + (i % kWidth > 80));
  Image turned;
  for (int y = kHeight - 1; y >= 0; --y) {
    turned.insert(turned.end(), image.begin() + y * kWidth,
                  image.begin() + (y + 1) * kWidth);
  }
  const projectairsim::StereoErrors errors(settings, kWidth, kHeight,
                                           kFocalLength);
  errors.AddTo(image.data(), kWidth, std::mt19937(1));
  errors.AddTo(&turned[(kHeight - 1) * kWidth], -kWidth, std::mt19937(1));
  for (int i = 0; i < kWidth * kHeight; ++i) {
    const float other =
        turned[(kHeight - 1 - i / kWidth) * kWidth + i % kWidth];
    ASSERT_EQ(std::isnan(image[i]), std::isnan(other)) << i;
    if (std::isnan(other)) continue;
    EXPECT_EQ(image[i], other) << i;
  }
}

TEST(StereoErrors, AreAnotherOnesWithAnotherSeed) {
  auto settings = GetSettings();
  settings.disparity_noise = 0.1f;
  const auto first = GetNoise(settings, 1);
  EXPECT_EQ(first, GetNoise(settings, 1));
  const auto second = GetNoise(settings, 2);
  double shared = 0.0;
  int count = 0;
  for (size_t y = 0; y < first.size(); ++y) {
    for (size_t x = 0; x < first[y].size(); ++x) {
      shared += first[y][x] * second[y][x];
      ++count;
    }
  }
  EXPECT_NEAR(shared / count, 0.0, 0.03);
}
