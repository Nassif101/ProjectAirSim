// Copyright (C) 2025 IAMAI CONSULTING CORP
//
// MIT License. All rights reserved.

#include "sensors/laser_scanner.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace microsoft {
namespace projectairsim {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr TimeNano kSecond = 1000000000;
constexpr TimeNano kRosetteSpreadTime = 20000000;  // ns, see AddRosette()
constexpr TimeNano kShortestInterval = 20000000;   // ns, between two reports

// How much light the surfaces give back for which data sheets tell the range
constexpr double kBrightSurface = 0.8;
constexpr double kDarkSurface = 0.1;

// No two echoes are the same, so there is no sharp limit: a scanner sees 90 %
// of the echoes that have the needed strength, which is what data sheets mean
// by a range, and 50 % of those that have kHalfSeen of it.
constexpr double kEchoNoise = 0.22;
constexpr double kHalfSeen = 1.0 - 1.2816 * kEchoNoise;

double ToRadians(double degrees) { return degrees * kPi / 180.0; }

// The same direction between 0 and 360 degrees
double GetWithinOneTurn(double degrees) {
  const double within = std::fmod(degrees, 360.0);
  if (within >= 0.0) return within;
  return within + 360.0 < 360.0 ? within + 360.0 : 0.0;
}

// Where something points that turns so many times per second, in degrees
double GetTurn(double frequency, TimeNano time) {
  return GetWithinOneTurn(360.0 * frequency * time / kSecond);
}

// What comes back of the light, 0 to 1. Less if it falls on something flatly.
double GetEcho(const Ray& ray, const RayHit& hit) {
  if (hit.thing < 0) return 0.0;
  const double straightness = -ray.direction.dot(hit.normal.cast<double>());
  return hit.reflectivity * std::max(0.0, std::min(1.0, straightness));
}

}  // namespace

ScanPattern::ScanPattern(const LidarSettings& settings)
    : settings_(settings),
      view_start_(GetWithinOneTurn(settings.horizontal_fov_start_deg)),
      view_end_(GetWithinOneTurn(settings.horizontal_fov_end_deg)) {}

std::vector<Laser> ScanPattern::GetLasers(TimeNano start, TimeNano end) const {
  std::vector<Laser> lasers;
  if (settings_.points_per_second <= 0 || settings_.number_of_channels <= 0) {
    return lasers;
  }
  const int64_t last = GetFirstFiring(end);
  for (int64_t firing = GetFirstFiring(start); firing < last; ++firing) {
    if (settings_.lidar_kind == LidarKind::kGenericRosette) {
      AddRosette(GetTime(firing), &lasers);
    } else {
      AddCylinder(GetTime(firing), &lasers);
    }
  }
  return lasers;
}

// The first one that isn't before this time. Whole numbers only, so that two
// steps never leave out a firing between them and never fire it twice.
int64_t ScanPattern::GetFirstFiring(TimeNano time) const {
  const int64_t channels = settings_.number_of_channels;
  const int64_t points = settings_.points_per_second;
  const int64_t until_second = time / kSecond * points;
  const int64_t rest =
      until_second % channels * kSecond + time % kSecond * points;
  return until_second / channels +
         (rest + channels * kSecond - 1) / (channels * kSecond);
}

TimeNano ScanPattern::GetTime(int64_t firing) const {
  const int64_t points_before = firing * settings_.number_of_channels;
  const int64_t points = settings_.points_per_second;
  return points_before / points * kSecond +
         points_before % points * kSecond / points;
}

// Like the scanners that turn: the lasers sit above each other
void ScanPattern::AddCylinder(TimeNano time, std::vector<Laser>* lasers) const {
  const double azimuth = GetTurn(settings_.horizontal_rotation_frequency, time);
  if (!IsInView(azimuth)) return;

  const int channels = settings_.number_of_channels;
  const double upper = settings_.vertical_fov_upper_deg;
  const double lower = settings_.vertical_fov_lower_deg;
  const double between = channels > 1 ? (upper - lower) / (channels - 1) : 0.0;
  for (int channel = 0; channel < channels; ++channel) {
    Laser laser;
    laser.time = time;
    laser.channel = channel;
    laser.azimuth = ToRadians(azimuth);
    laser.elevation = ToRadians(upper - channel * between);
    lasers->push_back(laser);
  }
}

// A point that runs around on a small circle, while the middle of this circle
// runs around on a large one in the other direction. Both have the radius 0.5.
// How far the point is from the middle gives the elevation, and where it is
// around the middle the azimuth.
void ScanPattern::AddRosette(TimeNano time, std::vector<Laser>* lasers) const {
  const double major = GetTurn(settings_.horizontal_rotation_frequency, time);
  const double minor = GetTurn(settings_.vertical_rotation_frequency, time);
  const double half = 0.5 * (major + minor);
  const double radius = std::abs(std::cos(ToRadians(half)));
  // Seen from the middle, it is never more than 90 degrees away from the large
  // circle's direction. The scaling makes the petals wider or narrower.
  const double away = -std::remainder(half, 180.0);
  const double azimuth =
      GetWithinOneTurn(major + away * settings_.radial_scaling);
  if (!IsInView(azimuth)) return;
  const double elevation = settings_.vertical_fov_lower_deg +
                           radius * (settings_.vertical_fov_upper_deg -
                                     settings_.vertical_fov_lower_deg);

  // Several lasers lie in a line that turns and changes its length
  const double progress =
      kPi * (time % kRosetteSpreadTime) / kRosetteSpreadTime;
  const double pitch_between = settings_.angle_between_lasers_pitch_min +
                               (settings_.angle_between_lasers_pitch_max -
                                settings_.angle_between_lasers_pitch_min) *
                                   std::cos(progress);
  const double yaw_between = settings_.angle_between_lasers_yaw_min +
                             (settings_.angle_between_lasers_yaw_max -
                              settings_.angle_between_lasers_yaw_min) *
                                 std::sin(progress);
  const double middle = 0.5 * (settings_.number_of_channels - 1);
  for (int channel = 0; channel < settings_.number_of_channels; ++channel) {
    Laser laser;
    laser.time = time;
    laser.channel = channel;
    laser.azimuth =
        ToRadians(GetWithinOneTurn(azimuth + (channel - middle) * yaw_between));
    laser.elevation = ToRadians(elevation + (channel - middle) * pitch_between);
    laser.height =
        (channel - middle) * settings_.distance_between_lasers * 0.01;
    lasers->push_back(laser);
  }
}

// A view whose end isn't after its start goes on past the front
bool ScanPattern::IsInView(double azimuth_deg) const {
  if (view_start_ < view_end_) {
    return view_start_ <= azimuth_deg && azimuth_deg <= view_end_;
  }
  return view_start_ <= azimuth_deg || azimuth_deg <= view_end_;
}

LaserScanner::LaserScanner(const LidarSettings& settings,
                           const std::string& path, const std::string& robot)
    : settings_(settings), pattern_(settings) {
  interval_ = settings.report_frequency < 0.01f
                  ? kShortestInterval
                  : static_cast<TimeNano>(kSecond / settings.report_frequency);
  if (settings.range_at_10_percent > 0.0f &&
      settings.range_at_10_percent < settings.range) {
    weakening_ = std::log(kBrightSurface / kDarkSurface) /
                 std::log(settings.range / settings.range_at_10_percent);
  }
  dark_range_ = settings.range_at_10_percent > 0.0f
                    ? settings.range_at_10_percent
                    : settings.range * std::sqrt(kDarkSurface / kBrightSurface);
  origin_ = Eigen::Translation3d(settings.origin.translation_.cast<double>()) *
            settings.origin.rotation_.cast<double>().normalized();
  scan_turn_ =
      settings.scan_orientation.cast<double>().normalized().toRotationMatrix();
  if (settings.disable_self_hits) hidden_ = HiddenThings({robot});
  noise_.Seed(path, settings.noise_seed);
}

std::vector<LidarMessage> LaserScanner::Scan(TimeNano start, TimeNano end,
                                             const MovingPlace& robot,
                                             Surroundings* surroundings) {
  std::vector<LidarMessage> scans;
  if (end <= start) return scans;
  if (start != last_time_) {
    points_ = Points();
    const TimeNano scan_start = (start + interval_ - 1) / interval_ * interval_;
    scan_end_ = scan_start + interval_;
  }
  last_time_ = end;

  const auto lasers =
      pattern_.GetLasers(std::max(start, scan_end_ - interval_), end);
  const auto get_place = [&](TimeNano time) -> Eigen::Isometry3d {
    const double still_to_come =
        static_cast<double>(end - time) / static_cast<double>(end - start);
    return robot.Get(still_to_come) * origin_;
  };

  std::vector<Beam> beams;
  std::vector<Ray> rays;
  beams.reserve(lasers.size());
  rays.reserve(lasers.size());
  Eigen::Isometry3d place;
  for (size_t i = 0; i < lasers.size(); ++i) {
    const auto& laser = lasers[i];
    if (i == 0 || laser.time != lasers[i - 1].time) {
      place = get_place(laser.time);
    }
    beams.push_back(GetBeam(laser));
    Ray ray;
    ray.from = place * beams.back().from;
    ray.direction = (place.linear() * beams.back().real_direction).normalized();
    ray.farthest = settings_.range;
    ray.still_to_come = static_cast<double>(end - laser.time) /
                        static_cast<double>(end - start);
    rays.push_back(ray);
  }
  const auto hits = surroundings->Look(rays, &hidden_);

  const auto finish_scan = [&]() {
    const Eigen::Isometry3d place = get_place(scan_end_);
    const Pose pose(place.translation().cast<float>(),
                    Eigen::Quaterniond(place.linear()).cast<float>());
    scans.emplace_back(
        scan_end_, std::move(points_.places), std::move(points_.angles),
        std::move(points_.labels), std::move(points_.intensities),
        std::move(points_.channels), pose, std::move(points_.times));
    points_ = Points();
    scan_end_ += interval_;
  };
  for (size_t i = 0; i < lasers.size(); ++i) {
    while (lasers[i].time >= scan_end_) finish_scan();
    AddPoint(lasers[i], beams[i], hits[i], GetEcho(rays[i], hits[i]),
             surroundings->GetThings());
  }
  while (scan_end_ <= end) finish_scan();
  return scans;
}

LaserScanner::Beam LaserScanner::GetBeam(const Laser& laser) {
  const double cos_azimuth = std::cos(laser.azimuth);
  const double sin_azimuth = std::sin(laser.azimuth);
  const double cos_elevation = std::cos(laser.elevation);
  const double sin_elevation = std::sin(laser.elevation);
  const Eigen::Vector3d direction(cos_elevation * cos_azimuth,
                                  cos_elevation * sin_azimuth, -sin_elevation);
  const Eigen::Vector3d up(-sin_elevation * cos_azimuth,
                           -sin_elevation * sin_azimuth, -cos_elevation);
  Beam beam;
  beam.from = scan_turn_ * (up * laser.height);
  beam.direction = scan_turn_ * direction;
  beam.real_direction = beam.direction;
  if (settings_.angle_noise_sigma_deg > 0.0f) {
    const Eigen::Vector3d right(-sin_azimuth, cos_azimuth, 0.0);
    const double sigma = ToRadians(settings_.angle_noise_sigma_deg);
    const double off_right = sigma * noise_.Next();
    const double off_up = sigma * noise_.Next();
    beam.real_direction =
        scan_turn_ * (direction + right * off_right + up * off_up).normalized();
  }
  return beam;
}

void LaserScanner::AddPoint(const Laser& laser, const Beam& beam,
                            const RayHit& hit, double echo,
                            const VisibleThings& things) {
  const double needed = GetNeededEcho(hit.distance);
  bool is_seen = hit.thing >= 0 && hit.distance >= settings_.min_range;
  double distance = hit.distance;
  // Every laser takes its random numbers, whether it gets to something or not.
  // So its errors don't depend on what the others get to.
  if (settings_.range_at_10_percent > 0.0f) {
    const double noise = kEchoNoise * std::min(echo, needed) * noise_.Next();
    if (echo + noise < needed * kHalfSeen) is_seen = false;
  }
  if (settings_.range_noise_sigma > 0.0f ||
      settings_.range_noise_sigma_max > 0.0f) {
    const double sigma = GetRangeNoise(hit.distance, echo);
    distance = std::max(0.0, distance + sigma * noise_.Next());
  }
  if (!is_seen && !settings_.report_no_return_points) return;

  const Eigen::Vector3f point =
      is_seen ? Eigen::Vector3f(
                    (beam.from + beam.direction * distance).cast<float>())
              : Eigen::Vector3f(settings_.no_return_point_value);
  if (settings_.report_point_cloud) {
    points_.places.insert(points_.places.end(),
                          {point.x(), point.y(), point.z()});
  }
  if (settings_.report_azimuth_elevation_range) {
    points_.angles.insert(
        points_.angles.end(),
        {static_cast<float>(laser.azimuth), static_cast<float>(laser.elevation),
         is_seen ? point.norm() : -1.0f});
  }
  points_.labels.push_back(is_seen ? things.GetLabel(hit.thing) : -1);
  points_.intensities.push_back(is_seen ? static_cast<float>(echo) : 0.0f);
  points_.channels.push_back(laser.channel);
  if (settings_.report_point_times) {
    points_.times.push_back(static_cast<float>(
        static_cast<double>(laser.time - scan_end_) / kSecond));
  }
}

double LaserScanner::GetNeededEcho(double distance) const {
  return kBrightSurface * std::pow(distance / settings_.range, weakening_);
}

double LaserScanner::GetRangeNoise(double distance, double echo) const {
  // Four times as much at twice the distance, and half as much if a surface
  // gives back twice as much. That fits the curves in data sheets.
  const double part = distance / dark_range_;
  const double weakness = std::min(1.0, part * part * kDarkSurface / echo);
  return settings_.range_noise_sigma +
         (settings_.range_noise_sigma_max - settings_.range_noise_sigma) *
             weakness;
}

}  // namespace projectairsim
}  // namespace microsoft
