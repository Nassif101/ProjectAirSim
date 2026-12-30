// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <cmath>
#include <limits>
#include <vector>

#include "core_sim/sensors/camera.hpp"
#include "core_sim/sensors/camera_exposure.hpp"
#include "gtest/gtest.h"

namespace {

namespace projectairsim = microsoft::projectairsim;
using projectairsim::CameraExposure;
using projectairsim::CaptureSettings;
using projectairsim::Exposure;

constexpr int kHistogram = 0;
constexpr int kBasic = 1;
constexpr int kManual = 2;
constexpr TimeNano kSecond = 1000000000;

CaptureSettings MakeAutomatic(int method = kBasic) {
  CaptureSettings settings;
  settings.has_auto_exposure = true;
  settings.auto_exposure_method = method;
  return settings;
}

// How much brighter the image gets than with the usual exposure
float GetBrightness(const Exposure& exposure) {
  return exposure.light * exposure.gain;
}

}  // namespace

TEST(CameraExposure, IsAlwaysTheSameWithoutAutomatic) {
  // Arrange: cameras that nobody has told to adapt, and one that may not.
  CaptureSettings settings;
  settings.chip.exposure_time = 0.01f;
  CameraExposure usual(settings);
  settings.auto_exposure_bias = -1.0f;
  CameraExposure darker(settings);
  settings.has_auto_exposure = true;
  settings.auto_exposure_method = kManual;
  CameraExposure manual(settings);
  settings.auto_exposure_method = 3;  // that's what the docs once said
  CameraExposure also_manual(settings);

  // Act and assert: the brightness of the scene makes no difference.
  for (const float brightness : {0.001f, 0.18f, 50.0f}) {
    const auto exposure = usual.GetNext(kSecond, {brightness});
    EXPECT_EQ(exposure.time, 0.01f);
    EXPECT_EQ(exposure.light, 1.0f);
    EXPECT_EQ(exposure.gain, 1.0f);
    for (auto* camera : {&darker, &manual, &also_manual}) {
      const auto half = camera->GetNext(kSecond, {brightness});
      EXPECT_FLOAT_EQ(half.time, 0.005f);
      EXPECT_FLOAT_EQ(half.light, 0.5f);
      EXPECT_EQ(half.gain, 1.0f);
    }
  }
  EXPECT_FALSE(usual.IsAutomatic());
  EXPECT_FALSE(manual.IsAutomatic());
  EXPECT_TRUE(CameraExposure(MakeAutomatic(kHistogram)).IsAutomatic());
  EXPECT_TRUE(CameraExposure(MakeAutomatic(kBasic)).IsAutomatic());
}

TEST(CameraExposure, TakesLongerBeforeItAmplifies) {
  // Arrange: a camera that can collect light for twice as long as usual and
  // make the signal up to 8 times as strong.
  CaptureSettings settings;
  settings.chip.exposure_time = 0.01f;
  settings.chip.longest_exposure_time = 0.02f;
  settings.chip.highest_gain = 8.0f;
  const auto get = [&settings](float stops) {
    settings.auto_exposure_bias = stops;
    return CameraExposure(settings).GetNext(0, {});
  };

  // Act and assert
  auto exposure = get(-3);
  EXPECT_FLOAT_EQ(exposure.time, 0.00125f);
  EXPECT_FLOAT_EQ(exposure.light, 0.125f);
  EXPECT_FLOAT_EQ(exposure.gain, 1.0f);

  exposure = get(1);
  EXPECT_FLOAT_EQ(exposure.time, 0.02f);
  EXPECT_FLOAT_EQ(exposure.light, 2.0f);
  EXPECT_FLOAT_EQ(exposure.gain, 1.0f);

  exposure = get(3);
  EXPECT_FLOAT_EQ(exposure.time, 0.02f);
  EXPECT_FLOAT_EQ(exposure.light, 2.0f);
  EXPECT_FLOAT_EQ(exposure.gain, 4.0f);

  exposure = get(6);  // more than it can do
  EXPECT_FLOAT_EQ(exposure.light, 2.0f);
  EXPECT_FLOAT_EQ(exposure.gain, 8.0f);

  settings.chip.longest_exposure_time = 0.005f;  // less than usual
  EXPECT_FLOAT_EQ(get(1).time, 0.01f);
  EXPECT_FLOAT_EQ(get(1).gain, 2.0f);
}

TEST(CameraExposure, KnowsTheLongestTime) {
  // It can't get longer than it always is,
  CaptureSettings settings;
  EXPECT_EQ(CameraExposure(settings).GetLongestTime(), 0.0f);
  settings.chip.exposure_time = 0.01f;
  EXPECT_FLOAT_EQ(CameraExposure(settings).GetLongestTime(), 0.01f);
  settings.auto_exposure_bias = 1.0f;
  EXPECT_FLOAT_EQ(CameraExposure(settings).GetLongestTime(), 0.02f);
  settings.auto_exposure_bias = 2.0f;
  EXPECT_FLOAT_EQ(CameraExposure(settings).GetLongestTime(), 1.0f / 30);

  // unless the camera adapts.
  settings = MakeAutomatic();
  EXPECT_EQ(CameraExposure(settings).GetLongestTime(), 0.0f);
  settings.chip.exposure_time = 0.01f;
  EXPECT_FLOAT_EQ(CameraExposure(settings).GetLongestTime(), 1.0f / 30);
  settings.chip.exposure_time = 0.05f;
  EXPECT_FLOAT_EQ(CameraExposure(settings).GetLongestTime(), 0.05f);
  settings.chip.longest_exposure_time = 0.2f;
  EXPECT_FLOAT_EQ(CameraExposure(settings).GetLongestTime(), 0.2f);
}

TEST(CameraExposure, OnlyAmplifiesIfNothingGetsBlurred) {
  // Without an exposure time there is none that could get longer
  auto settings = MakeAutomatic();
  settings.chip.longest_exposure_time = 0.1f;
  CameraExposure camera(settings);
  const auto exposure = camera.GetNext(0, {0.045f});
  EXPECT_EQ(exposure.time, 0.0f);
  EXPECT_EQ(exposure.light, 1.0f);
  EXPECT_NEAR(exposure.gain, 4.0f, 1e-3f);
}

TEST(CameraExposure, AdaptsToTheLight) {
  // Arrange
  auto settings = MakeAutomatic();
  settings.chip.exposure_time = 0.01f;
  settings.auto_exposure_speed = 2.0f;
  CameraExposure camera(settings);

  // Act and assert: the first image is right,
  EXPECT_NEAR(GetBrightness(camera.GetNext(kSecond, {0.18f})), 1.0f, 1e-3f);
  // and when it gets 16 times as bright, it takes a while: 2 f-stops in a
  // second, so that the brightness is half of it after half a second.
  auto time = kSecond;
  for (const float expected : {0.5f, 0.25f, 0.125f, 0.0625f, 0.0625f}) {
    for (int i = 0; i < 5; ++i) camera.GetNext(time += kSecond / 10, {2.88f});
    const auto exposure = camera.GetNext(time, {2.88f});  // no time has passed
    EXPECT_NEAR(GetBrightness(exposure), expected, expected * 1e-3f);
    EXPECT_NEAR(exposure.time, 0.01f * expected, 1e-5f);
  }

  // The way back is just as fast.
  EXPECT_NEAR(GetBrightness(camera.GetNext(time += kSecond, {0.18f})), 0.25f,
              1e-3f);
  // Between images on request a lot can have changed.
  EXPECT_NEAR(GetBrightness(camera.GetNext(time += 60 * kSecond, {0.09f})),
              2.0f, 1e-3f);
  // Time that runs backwards changes nothing.
  EXPECT_NEAR(GetBrightness(camera.GetNext(time - kSecond, {2.88f})), 2.0f,
              1e-3f);
}

TEST(CameraExposure, AdaptsBy3StopsPerSecondIfNobodySaysHowFast) {
  CameraExposure camera(MakeAutomatic());
  camera.GetNext(0, {0.18f});
  const auto exposure = camera.GetNext(kSecond, {0.18f / 1024});
  EXPECT_NEAR(GetBrightness(exposure), 8.0f, 0.01f);
}

TEST(CameraExposure, NoticesTheLightAtOnceAfterDarkness) {
  // Arrange: it has been so dark for long that even the most that the chip can
  // do wasn't enough.
  auto settings = MakeAutomatic();
  settings.chip.highest_gain = 4.0f;
  CameraExposure camera(settings);
  for (int i = 0; i < 100; ++i) camera.GetNext(i * kSecond, {0.0f});
  EXPECT_FLOAT_EQ(GetBrightness(camera.GetNext(100 * kSecond, {0.0f})), 4.0f);

  // Act and assert: 3 f-stops darker after a second in normal light
  EXPECT_NEAR(GetBrightness(camera.GetNext(101 * kSecond, {1.0f})), 0.5f,
              1e-3f);
}

TEST(CameraExposure, MeasuresInFStops) {
  // Three parts are 0, 2 and 7 f-stops darker than white, on average 3
  CameraExposure camera(MakeAutomatic());
  const auto exposure = camera.GetNext(0, {1.0f, 0.25f, 0.0078125f});
  EXPECT_NEAR(GetBrightness(exposure), 0.18f * 8, 1e-3f);
}

TEST(CameraExposure, LeavesOutWhatGetsNoLight) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  CameraExposure camera(MakeAutomatic());
  EXPECT_NEAR(GetBrightness(camera.GetNext(0, {-1.0f, 0.36f, nan, -1.0f})),
              0.5f, 1e-3f);
  // There is nothing at all to go by, so it stays.
  EXPECT_NEAR(GetBrightness(camera.GetNext(kSecond, {-1.0f})), 0.5f, 1e-3f);
  EXPECT_NEAR(GetBrightness(camera.GetNext(2 * kSecond, {})), 0.5f, 1e-3f);

  CameraExposure without_light(MakeAutomatic());
  EXPECT_EQ(GetBrightness(without_light.GetNext(0, {})), 1.0f);
}

TEST(CameraExposure, LooksOnlyAtTheMiddleOfTheHistogram) {
  // Arrange: most of the scene is grey, a tenth is black and a tenth is the
  // sun.
  std::vector<float> scene(80, 0.18f);
  scene.insert(scene.begin(), 10, 1e-4f);
  scene.insert(scene.begin() + 40, 10, 100.0f);

  // Act and assert
  CameraExposure usual(MakeAutomatic(kHistogram));
  EXPECT_NEAR(GetBrightness(usual.GetNext(0, scene)), 1.0f, 1e-3f);

  auto settings = MakeAutomatic(kHistogram);
  settings.auto_exposure_low_percent = 95.0f;
  settings.auto_exposure_high_percent = 100.0f;
  EXPECT_NEAR(GetBrightness(CameraExposure(settings).GetNext(0, scene)),
              0.0018f, 1e-6f);

  // Never none at all
  settings.auto_exposure_low_percent = 100.0f;
  EXPECT_NEAR(GetBrightness(CameraExposure(settings).GetNext(0, scene)),
              0.0018f, 1e-6f);

  // The other method takes all of it
  settings.auto_exposure_method = kBasic;
  const double mean =
      (80 * std::log2(0.18) + 10 * std::log2(1e-4) + 10 * std::log2(100.0)) /
      100;
  EXPECT_NEAR(GetBrightness(CameraExposure(settings).GetNext(0, scene)),
              0.18 / std::exp2(mean), 1e-3);
}

TEST(CameraExposure, AdaptsOnlyWithinTheGivenBrightness) {
  auto settings = MakeAutomatic();
  settings.auto_exposure_min_brightness = 0.09f;
  settings.auto_exposure_max_brightness = 0.72f;
  const auto get = [&settings](float brightness) {
    return GetBrightness(CameraExposure(settings).GetNext(0, {brightness}));
  };
  EXPECT_NEAR(get(0.36f), 0.5f, 1e-3f);
  EXPECT_NEAR(get(10.0f), 0.25f, 1e-3f);
  EXPECT_NEAR(get(0.001f), 2.0f, 1e-3f);

  // An image can also be brighter than usual on purpose.
  settings.auto_exposure_bias = 1.0f;
  EXPECT_NEAR(get(0.36f), 1.0f, 1e-3f);
}
