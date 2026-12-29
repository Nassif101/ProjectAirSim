// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/rays/moving_place.hpp"

namespace microsoft {
namespace projectairsim {

MovingPlace::MovingPlace(const Pose& start, const Pose& end)
    : start(start.position.cast<double>()),
      end(end.position.cast<double>()),
      start_turn(start.orientation.cast<double>().normalized()),
      end_turn(end.orientation.cast<double>().normalized()) {}

Eigen::Isometry3d MovingPlace::Get(double still_to_come) const {
  // Nothing turns by much in one step, so there is no need for a real slerp
  const double sign = start_turn.dot(end_turn) < 0.0 ? -1.0 : 1.0;
  Eigen::Quaterniond turn;
  turn.coeffs() = (1.0 - still_to_come) * end_turn.coeffs() +
                  still_to_come * sign * start_turn.coeffs();
  Eigen::Isometry3d place;
  place.linear() = turn.normalized().toRotationMatrix();
  place.translation() = end + still_to_come * (start - end);
  return place;
}

Eigen::Vector3d MovingPlace::GetMovement(const Eigen::Vector3d& place) const {
  return end - start + end_turn * place - start_turn * place;
}

}  // namespace projectairsim
}  // namespace microsoft
