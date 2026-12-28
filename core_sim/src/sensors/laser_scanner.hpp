// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#ifndef CORE_SIM_SRC_SENSORS_LASER_SCANNER_HPP_
#define CORE_SIM_SRC_SENSORS_LASER_SCANNER_HPP_

#include <Eigen/Geometry>
#include <cstdint>
#include <string>
#include <vector>

#include "core_sim/clock.hpp"
#include "core_sim/message/lidar_message.hpp"
#include "core_sim/rays/moving_place.hpp"
#include "core_sim/rays/surroundings.hpp"
#include "core_sim/sensors/lidar.hpp"
#include "core_sim/sensors/noise_model_utils.hpp"

namespace microsoft {
namespace projectairsim {

// One laser that a scanner fires
struct Laser {
  TimeNano time = 0;
  int channel = 0;
  double azimuth = 0.0;    // rad, 0 to 2 pi, from ahead to the right
  double elevation = 0.0;  // rad, up from the horizon
  double height = 0.0;     // m, of its place above the middle of the scanner
};

// When a scanner fires its lasers and where they point. Depends only on the
// time, not on the steps of the simulation.
class ScanPattern {
 public:
  explicit ScanPattern(const LidarSettings& settings);

  // The lasers from `start` until right before `end`, in the order of time. All
  // channels are fired together.
  std::vector<Laser> GetLasers(TimeNano start, TimeNano end) const;

 private:
  // Firings are numbered from time 0 on
  int64_t GetFirstFiring(TimeNano time) const;
  TimeNano GetTime(int64_t firing) const;

  void AddCylinder(TimeNano time, std::vector<Laser>* lasers) const;
  void AddRosette(TimeNano time, std::vector<Laser>* lasers) const;
  bool IsInView(double azimuth_deg) const;

  LidarSettings settings_;
  double view_start_ = 0.0;  // deg, 0 to 360
  double view_end_ = 0.0;
};

// Fires the lasers and gathers what comes back until a scan is whole
class LaserScanner {
 public:
  // `path` is the full name of the sensor. With `disable_self_hits` it doesn't
  // see the thing that is called `robot`.
  LaserScanner(const LidarSettings& settings, const std::string& path,
               const std::string& robot);

  // Everything between two times, while its robot goes this way. Gives the
  // scans that became whole. The first one begins when a report is due, also
  // after a time that it was not asked for.
  std::vector<LidarMessage> Scan(TimeNano start, TimeNano end,
                                 const MovingPlace& robot,
                                 Surroundings* surroundings);

 private:
  // A laser in the frame of the scanner
  struct Beam {
    Eigen::Vector3d from;
    Eigen::Vector3d direction;       // that it should have
    Eigen::Vector3d real_direction;  // with its error
  };
  Beam GetBeam(const Laser& laser);

  void AddPoint(const Laser& laser, const Beam& beam, const RayHit& hit,
                double echo, const VisibleThings& things);
  // How strong an echo has to be from this distance, so that it sees it nine
  // times out of ten
  double GetNeededEcho(double distance) const;
  // The standard deviation of a range, in m
  double GetRangeNoise(double distance, double echo) const;

  // The points of the scan so far, as they stand in the message
  struct Points {
    std::vector<float> places;
    std::vector<float> angles;
    std::vector<int> labels;
    std::vector<float> intensities;
    std::vector<int> channels;
    std::vector<float> times;
  };

  LidarSettings settings_;
  ScanPattern pattern_;
  TimeNano interval_ = 0;    // ns, between two reports
  double weakening_ = 2.0;   // how fast an echo gets weaker with the distance
  double dark_range_ = 1.0;  // m, for surfaces that give back 10 %
  Eigen::Isometry3d origin_ = Eigen::Isometry3d::Identity();  // on the robot
  Eigen::Matrix3d scan_turn_ = Eigen::Matrix3d::Identity();
  HiddenThings hidden_;
  SensorNoise noise_;

  TimeNano scan_end_ = 0;    // when the scan that it has begun is whole
  TimeNano last_time_ = -1;  // the end of the last step
  Points points_;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_SRC_SENSORS_LASER_SCANNER_HPP_
