// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SENSORS_CAMERA_EXPOSURE_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SENSORS_CAMERA_EXPOSURE_HPP_

#include <limits>
#include <optional>
#include <vector>

#include "core_sim/clock.hpp"

namespace microsoft {
namespace projectairsim {

struct CaptureSettings;

// What the chip of a camera is like. Scenes tell no brightness in lux, so all
// light is compared with the usual one: that of a scene whose image looks right
// after `exposure_time`, without any amplification.
struct ChipSettings {
  // Seconds in which the chip collects light. What moves meanwhile is blurred.
  float exposure_time = 0.0f;

  // How far an exposure that needs more light can go. First it takes longer,
  // and if that isn't enough, it amplifies the signal together with its noise.
  float longest_exposure_time = std::numeric_limits<float>::quiet_NaN();
  float highest_gain = 16.0f;

  // Seconds from the first row of the image to the last one. 0 if all of them
  // get their light at the same time.
  float readout_time = 0.0f;

  // Electrons in a white pixel without amplification, and how much the number
  // that is read from a pixel is off. There is no noise if a pixel holds 0.
  float full_well = 0.0f;
  float read_noise = 0.0f;
};

// How the chip takes one image
struct Exposure {
  float time = 0.0f;   // s
  float light = 1.0f;  // that the chip collects, compared with the usual time
  float gain = 1.0f;
};

// Decides how each image of a camera is taken: always in the same way, or so
// that it gets neither too dark nor too bright.
class CameraExposure {
 public:
  explicit CameraExposure(const CaptureSettings& settings);

  bool IsAutomatic() const { return is_automatic_; }

  // That any image of this camera takes, in seconds
  float GetLongestTime() const;

  // For the image of this moment. `brightness` tells how bright all parts of it
  // would be with the usual exposure, from 0 for black to 1 for white, and more
  // if it is brighter than that. Parts with a negative number don't count.
  // It isn't needed if the exposure is always the same.
  Exposure GetNext(TimeNano time, const std::vector<float>& brightness);

 private:
  // So many f-stops above the usual exposure, as far as the chip can do that
  Exposure Expose(double stops) const;

  // The average in f-stops, where 0 is white and each one is twice as bright as
  // the one before. None if no part counts.
  std::optional<double> Measure(const std::vector<float>& brightness) const;

  bool is_automatic_ = false;
  float usual_time_ = 0.0f;
  float most_light_ = 1.0f;
  float highest_gain_ = 1.0f;

  double bias_ = 0.0;   // f-stops
  double speed_ = 0.0;  // f-stops/s
  double darkest_ = 0.0;
  double brightest_ = 0.0;
  double low_share_ = 0.0;  // of all parts, from the darkest to the brightest
  double high_share_ = 1.0;

  // f-stops above the usual exposure. None before the first image.
  std::optional<double> stops_;
  TimeNano last_time_ = 0;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SENSORS_CAMERA_EXPOSURE_HPP_
