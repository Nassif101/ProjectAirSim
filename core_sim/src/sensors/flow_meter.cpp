// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "sensors/flow_meter.hpp"

#include <algorithm>
#include <cmath>

namespace microsoft {
namespace projectairsim {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr TimeNano kSecond = 1000000000;
constexpr double kFarthest = 500.0;  // m, behind that nothing seems to move
constexpr int kRows = 5;             // of its rays, and as many in each row

// Rays to the middles of equal squares that make up its picture
std::vector<Eigen::Vector3d> GetGrid(double fov_deg) {
  const double size = 2.0 * std::tan(0.5 * fov_deg * kPi / 180.0) / kRows;
  std::vector<Eigen::Vector3d> directions;
  for (int row = 0; row < kRows; ++row) {
    for (int column = 0; column < kRows; ++column) {
      directions.push_back(Eigen::Vector3d(1.0, size * (column - kRows / 2),
                                           size * (row - kRows / 2))
                               .normalized());
    }
  }
  return directions;
}

// Where something is in the picture: right and down, seen from its middle
Eigen::Vector2d GetPixel(const Eigen::Vector3d& place) {
  return place.tail<2>() / place.x();
}

}  // namespace

FlowMeter::FlowMeter(const OpticalFlowSettings& settings,
                     const std::string& path, const std::string& robot)
    : settings_(settings),
      directions_(GetGrid(settings.fov_deg)),
      hidden_(settings.hidden_objects) {
  hidden_.Add(robot);
  if (settings.report_frequency >= 0.01f)
    interval_ = static_cast<TimeNano>(kSecond / settings.report_frequency);
  origin_ = Eigen::Translation3d(settings.origin.translation_.cast<double>()) *
            settings.origin.rotation_.cast<double>().normalized();
  noise_.Seed(path, settings.noise_seed);
}

std::vector<OpticalFlowMessage> FlowMeter::Measure(TimeNano start, TimeNano end,
                                                   const MovingPlace& robot,
                                                   Surroundings* surroundings) {
  // A measurement can end in the middle of the step
  std::vector<Part> parts;
  std::vector<Ray> rays;
  double still_to_come = 1.0;
  for (TimeNano time = start; time < end;) {
    const TimeNano next =
        interval_ > 0 ? std::min((time / interval_ + 1) * interval_, end) : end;
    Part part;
    part.end = next;
    part.duration = static_cast<double>(next - time) / kSecond;
    part.share =
        static_cast<double>(next - time) / static_cast<double>(end - start);
    part.from = robot.Get(still_to_come) * origin_;
    still_to_come =
        static_cast<double>(end - next) / static_cast<double>(end - start);
    part.to = robot.Get(still_to_come) * origin_;
    parts.push_back(part);

    Ray ray;
    ray.from = part.to.translation();
    ray.farthest = kFarthest;
    ray.still_to_come = still_to_come;
    for (const auto& direction : directions_) {
      ray.direction = (part.to.linear() * direction).normalized();
      rays.push_back(ray);
    }
    time = next;
  }
  const auto hits = surroundings->Look(rays, &hidden_);

  std::vector<OpticalFlowMessage> measured;
  for (size_t i = 0; i < parts.size(); ++i) {
    AddUp(parts[i], &hits[i * directions_.size()]);
    if (interval_ == 0 || parts[i].end % interval_ == 0)
      measured.push_back(Finish(parts[i].end));
  }
  return measured;
}

void FlowMeter::AddUp(const Part& part, const RayHit* hits) {
  duration_ += part.duration;

  // Turning the sensor moves its whole picture
  const Eigen::AngleAxisd turn(part.from.linear().transpose() *
                               part.to.linear());
  const Eigen::Vector3d turned = turn.angle() * turn.axis();
  const Eigen::Vector2d by_turning(-turned.z(), turned.y());

  // The rest depends on what it sees and how far away that is
  const Eigen::Matrix3d to_sensor = part.to.linear().transpose();
  const Eigen::Vector3d way = part.to.translation() - part.from.translation();
  const double most = settings_.max_flow_rate * part.duration;
  Eigen::Vector2d sum = Eigen::Vector2d::Zero();
  int count = 0;
  for (size_t i = 0; i < directions_.size(); ++i) {
    const Eigen::Vector3d place = hits[i].distance * directions_[i];
    const Eigen::Vector3d last_place =
        place +
        to_sensor * (way - part.share * hits[i].movement.cast<double>());
    if (hits[i].thing < 0 || place.x() < settings_.min_distance) continue;
    const Eigen::Vector2d moved = GetPixel(place) - GetPixel(last_place);
    if ((by_turning + moved).norm() > most) continue;
    sum += moved;
    ++count;
  }
  if (count == 0) return;
  flow_ += by_turning + sum / count;
  seen_ += part.duration * count / static_cast<double>(directions_.size());
}

OpticalFlowMessage FlowMeter::Finish(TimeNano time) {
  // The random numbers are taken whatever it sees, so that the errors do not
  // depend on it
  const float noise_right = noise_.Next(), noise_down = noise_.Next();
  const Eigen::Vector2d noise(noise_right, noise_down);
  const Eigen::Vector2d flow = settings_.scale_factor * flow_ +
                               settings_.flow_noise_sigma * duration_ * noise;
  // The part of its picture that it could follow, on average over the time
  const int quality = static_cast<int>(std::lround(255.0 * seen_ / duration_));
  const OpticalFlowMessage message(
      time, static_cast<float>(duration_),
      quality > 0 ? static_cast<float>(flow.x()) : 0.0f,
      quality > 0 ? static_cast<float>(flow.y()) : 0.0f, quality);
  duration_ = seen_ = 0.0;
  flow_.setZero();
  return message;
}

}  // namespace projectairsim
}  // namespace microsoft
