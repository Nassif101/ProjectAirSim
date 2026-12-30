// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/sensors/camera_exposure.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

#include "core_sim/math_utils.hpp"
#include "core_sim/sensors/camera.hpp"

namespace microsoft {
namespace projectairsim {

namespace {
// How bright an image should be on average, as for the grey cards of
// photographers
constexpr double kMiddleGrey = 0.18;

// As in the Unreal version, where it gets brighter this fast
constexpr double kUsualSpeed = 3.0;  // f-stops/s

// Of cameras for videos
constexpr float kLongestTime = 1.0f / 30;  // s

// Nothing is measured beyond these
constexpr double kDarkest = 1e-6;
constexpr double kBrightest = 1e6;

constexpr double kSecondsPerNano = 1e-9;

double ValueOr(float value, double otherwise) {
  return std::isnan(value) ? otherwise : value;
}

bool HasMethod(const CaptureSettings& settings, ExposureMethod method) {
  return settings.has_auto_exposure &&
         settings.auto_exposure_method == MathUtils::ToNumeric(method);
}
}  // namespace

CameraExposure::CameraExposure(const CaptureSettings& settings)
    : is_automatic_(HasMethod(settings, ExposureMethod::kHistogram) ||
                    HasMethod(settings, ExposureMethod::kBasic)),
      usual_time_(settings.chip.exposure_time),
      highest_gain_(settings.chip.highest_gain),
      bias_(ValueOr(settings.auto_exposure_bias, 0.0)),
      speed_(ValueOr(settings.auto_exposure_speed, kUsualSpeed)),
      darkest_(std::max(
          kDarkest, ValueOr(settings.auto_exposure_min_brightness, kDarkest))),
      brightest_(std::max(
          darkest_,
          ValueOr(settings.auto_exposure_max_brightness, kBrightest))) {
  if (usual_time_ > 0.0f) {
    const double longest =
        ValueOr(settings.chip.longest_exposure_time, kLongestTime);
    most_light_ = std::max(1.0f, static_cast<float>(longest / usual_time_));
  }
  if (HasMethod(settings, ExposureMethod::kHistogram)) {
    low_share_ = ValueOr(settings.auto_exposure_low_percent, 10.0) / 100.0;
    high_share_ = ValueOr(settings.auto_exposure_high_percent, 90.0) / 100.0;
  }
}

float CameraExposure::GetLongestTime() const {
  constexpr double kNoEnd = std::numeric_limits<double>::infinity();
  return Expose(is_automatic_ ? kNoEnd : bias_).time;
}

Exposure CameraExposure::GetNext(TimeNano time,
                                 const std::vector<float>& brightness) {
  double stops = bias_;
  if (is_automatic_) {
    const auto measured = Measure(brightness);
    if (measured) {
      // Not beyond what the chip can do, or it would take a while until it
      // notices that there is enough light again
      const double wanted =
          std::min(std::log2(kMiddleGrey) + bias_ - *measured,
                   std::log2(1.0 * most_light_ * highest_gain_));
      if (stops_) {
        const double farthest =
            speed_ * std::max(0.0, (time - last_time_) * kSecondsPerNano);
        *stops_ += std::clamp(wanted - *stops_, -farthest, farthest);
      } else {
        stops_ = wanted;  // it was on before the first image
      }
      last_time_ = time;
    }
    stops = stops_.value_or(bias_);
  }
  return Expose(stops);
}

Exposure CameraExposure::Expose(double stops) const {
  const float light = static_cast<float>(std::exp2(stops));
  Exposure exposure;
  exposure.light = std::min(light, most_light_);
  exposure.gain = std::clamp(light / exposure.light, 1.0f, highest_gain_);
  exposure.time = usual_time_ * exposure.light;
  return exposure;
}

std::optional<double> CameraExposure::Measure(
    const std::vector<float>& brightness) const {
  std::vector<double> stops;
  stops.reserve(brightness.size());
  for (const float value : brightness) {
    if (value >= 0.0f)
      stops.push_back(std::log2(std::clamp(1.0 * value, kDarkest, kBrightest)));
  }
  if (stops.empty()) return std::nullopt;

  std::sort(stops.begin(), stops.end());
  const double count = static_cast<double>(stops.size());
  const auto first =
      std::min(static_cast<size_t>(low_share_ * count), stops.size() - 1);
  const auto last =
      std::clamp(static_cast<size_t>(std::ceil(high_share_ * count)), first + 1,
                 stops.size());
  const double sum =
      std::accumulate(stops.begin() + first, stops.begin() + last, 0.0);
  return std::clamp(sum / static_cast<double>(last - first),
                    std::log2(darkest_), std::log2(brightest_));
}

}  // namespace projectairsim
}  // namespace microsoft
