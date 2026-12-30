// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include "core_sim/sensors/camera_lens.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "core_sim/error.hpp"

namespace microsoft {
namespace projectairsim {

namespace {

using Eigen::AlignedBox2d;
using Eigen::Array2d;
using Eigen::Matrix2d;
using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;

constexpr double kPi = 3.14159265358979323846;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInfinite = std::numeric_limits<double>::infinity();

// One flat view is enough as long as it needs no more than this times the
// pixels of the image. The wider the lens, the more of them it wastes.
constexpr double kMostPixels = 5.0;

// Pixels of a flat view next to those that are looked up, to read between them.
// With this number the pixels of a lens without distortion are exactly those of
// its flat view.
constexpr double kPixelsAround = 2.5;

// A flat view is as fine as the finest part of the image, but not finer than
// this times its middle
constexpr double kFinest = 1.5;

// Of a flat view. No graphics card draws much more.
constexpr double kLongestSide = 8192.0;

// How far one flat view that shows everything gets to each side, on a plane
// that is 1 ahead. That are 85 degrees.
constexpr double kWidest = 11.43;

double ToRadians(double degrees) { return degrees * kPi / 180.0; }

void Refuse(const std::string& reason) {
  throw Error("This lens calibration can't be right: " + reason);
}

Matrix3d GetAxes(const Vector3d& ahead, const Vector3d& down) {
  Matrix3d axes;
  axes << down.cross(ahead).transpose(), down.transpose(), ahead.transpose();
  return axes;
}

// A ray meets a plane that is 1 ahead at `place`. Then it turns to anywhere by
// up to the angle with this sine, which makes a cone of rays. The edges of the
// result are where planes through the camera touch that cone.
AlignedBox2d GetReach(const Vector2d& place, double sine) {
  const double share = sine * sine * (1.0 + place.squaredNorm());
  if (share >= 1.0) {
    return {Vector2d::Constant(-kInfinite), Vector2d::Constant(kInfinite)};
  }
  const Array2d middle = place.array() / (1.0 - share);
  const Array2d more =
      (share * (1.0 + place.array().square() - share)).sqrt() / (1.0 - share);
  return {(middle - more).matrix(), (middle + more).matrix()};
}

}  // namespace

CameraLens::CameraLens(int width, int height, double fov_deg)
    : width_(width), height_(height), distortion_(5, 0.0) {
  const double focal_length = 0.5 * width / std::tan(0.5 * ToRadians(fov_deg));
  matrix_ = {focal_length,
             0,
             0.5 * (width - 1),
             0,
             focal_length,
             0.5 * (height - 1),
             0,
             0,
             1};
  FindLimit(0.0);
}

CameraLens::CameraLens(int width, int height,
                       const LensCalibration& calibration)
    : width_(width),
      height_(height),
      model_name_(calibration.distortion_model),
      matrix_(calibration.camera_matrix),
      distortion_(calibration.distortion_coefficients) {
  if (calibration.image_width < 1 || calibration.image_height < 1)
    Refuse("its images have no size.");
  const double scale_x = static_cast<double>(width) / calibration.image_width;
  const double scale_y = static_cast<double>(height) / calibration.image_height;
  if (!(std::abs(scale_x / scale_y - 1.0) < 0.01)) {
    Refuse("it is for images with " + std::to_string(calibration.image_width) +
           " x " + std::to_string(calibration.image_height) +
           " pixels. Those with " + std::to_string(width) + " x " +
           std::to_string(height) + " have another shape.");
  }

  const auto& m = calibration.camera_matrix;
  if (!(m[0] > 0 && m[4] > 0 && std::isfinite(m[0] + m[4] + m[2] + m[5])) ||
      m[1] != 0 || m[3] != 0 || m[6] != 0 || m[7] != 0 || m[8] != 1)
    Refuse("the camera matrix has to be fx, 0, cx, 0, fy, cy, 0, 0, 1.");
  matrix_[0] *= scale_x;
  matrix_[4] *= scale_y;
  // The image begins half a pixel before the middle of the first one
  matrix_[2] = (m[2] + 0.5) * scale_x - 0.5;
  matrix_[5] = (m[5] + 0.5) * scale_y - 0.5;

  const size_t count = distortion_.size();
  if (model_name_ == "plumb_bob") {
    model_ = Model::kPlumbBob;
    if (count != 0 && count != 4 && count != 5)
      Refuse("plumb_bob needs 4 or 5 coefficients: k1, k2, p1, p2, k3.");
    distortion_.resize(5, 0.0);
  } else if (model_name_ == "rational_polynomial") {
    model_ = Model::kRationalPolynomial;
    if (count != 8) {
      Refuse(
          "rational_polynomial needs 8 coefficients: k1, k2, p1, p2, k3, k4, "
          "k5, k6.");
    }
  } else if (model_name_ == "equidistant") {
    model_ = Model::kEquidistant;
    if (count != 4) Refuse("equidistant needs 4 coefficients: k1, k2, k3, k4.");
  } else {
    Refuse("there is no distortion model '" + model_name_ +
           "', only plumb_bob, rational_polynomial and equidistant.");
  }
  for (const double coefficient : distortion_)
    if (!std::isfinite(coefficient)) Refuse("a coefficient is no number.");
  if (!(calibration.lens_fov_deg >= 0.0 && calibration.lens_fov_deg <= 360.0))
    Refuse("the lens has to see between 0 and 360 degrees.");
  FindLimit(calibration.lens_fov_deg);
}

void CameraLens::FindLimit(double lens_fov_deg) {
  constexpr double kStep = 0.1;  // degrees
  const bool is_angle = model_ == Model::kEquidistant;
  // What is 90 degrees off the axis would be infinitely far outside in a flat
  // image
  double widest = is_angle ? 180.0 : 89.9;
  if (lens_fov_deg > 0.0) widest = std::min(widest, 0.5 * lens_fov_deg);
  const auto get_radius = [is_angle](double degrees) {
    return is_angle ? ToRadians(degrees) : std::tan(ToRadians(degrees));
  };
  const int steps = static_cast<int>(std::ceil(widest / kStep));
  for (int i = 1; i <= steps; ++i) {
    const double radius = get_radius(std::min(i * kStep, widest));
    if (!(GetSlope(radius) > 0.0) || !(Distort(radius) > Distort(limit_)))
      return;
    limit_ = radius;
  }
}

double CameraLens::Distort(double radius) const {
  const auto& d = distortion_;
  const double s = radius * radius;
  if (model_ == Model::kEquidistant)
    return radius * (1 + s * (d[0] + s * (d[1] + s * (d[2] + s * d[3]))));
  double factor = 1 + s * (d[0] + s * (d[1] + s * d[4]));
  if (model_ == Model::kRationalPolynomial)
    factor /= 1 + s * (d[5] + s * (d[6] + s * d[7]));
  return radius * factor;
}

double CameraLens::GetSlope(double radius) const {
  const auto& d = distortion_;
  const double s = radius * radius;
  if (model_ == Model::kEquidistant) {
    return 1 + s * (3 * d[0] + s * (5 * d[1] + s * (7 * d[2] + s * 9 * d[3])));
  }
  const double above = 1 + s * (d[0] + s * (d[1] + s * d[4]));
  const double above_slope = d[0] + s * (2 * d[1] + s * 3 * d[4]);
  if (model_ == Model::kPlumbBob) return above + 2 * s * above_slope;
  const double below = 1 + s * (d[5] + s * (d[6] + s * d[7]));
  const double below_slope = d[5] + s * (2 * d[6] + s * 3 * d[7]);
  return above / below +
         2 * s * (above_slope * below - above * below_slope) / (below * below);
}

double CameraLens::Undistort(double distorted) const {
  if (!(distorted <= Distort(limit_))) return kNaN;
  // Newton's method, and halves where that would lead out of the range that is
  // still possible
  double low = 0.0, high = limit_;
  double radius = std::min(distorted, limit_);
  for (int i = 0; i < 100; ++i) {
    const double error = Distort(radius) - distorted;
    (error > 0 ? high : low) = radius;
    double next = radius - error / GetSlope(radius);
    if (!(next >= low && next <= high)) next = 0.5 * (low + high);
    const double change = std::abs(next - radius);
    radius = next;
    if (change <= 1e-14 * (1.0 + radius)) break;
  }
  return radius;
}

Vector2d CameraLens::DistortPoint(const Vector2d& point) const {
  const double radius = point.norm();
  const double factor = radius > 0.0 ? Distort(radius) / radius : 1.0;
  const double x = point.x(), y = point.y(), s = radius * radius;
  const double p1 = distortion_[2], p2 = distortion_[3];
  return {x * factor + 2 * p1 * x * y + p2 * (s + 2 * x * x),
          y * factor + p1 * (s + 2 * y * y) + 2 * p2 * x * y};
}

Matrix2d CameraLens::GetSlopes(const Vector2d& point) const {
  const double radius = point.norm();
  const double factor = radius > 0.0 ? Distort(radius) / radius : 1.0;
  // How the factor changes with half the square of the radius
  const double change =
      radius > 0.0 ? (GetSlope(radius) - factor) / (radius * radius) : 0.0;
  const double x = point.x(), y = point.y();
  const double p1 = distortion_[2], p2 = distortion_[3];
  Matrix2d slopes;
  slopes(0, 0) = factor + x * x * change + 2 * p1 * y + 6 * p2 * x;
  slopes(1, 1) = factor + y * y * change + 6 * p1 * y + 2 * p2 * x;
  slopes(0, 1) = slopes(1, 0) = x * y * change + 2 * p1 * x + 2 * p2 * y;
  return slopes;
}

Vector2d CameraLens::GetPixel(const Vector3d& direction) const {
  Vector2d point(kNaN, kNaN);
  const double off_axis = direction.head<2>().norm();
  if (model_ == Model::kEquidistant) {
    const double angle = std::atan2(off_axis, direction.z());
    if (angle <= limit_) {
      point.setZero();
      if (off_axis > 0.0)
        point = direction.head<2>() / off_axis * Distort(angle);
    }
  } else if (direction.z() > 0.0 && off_axis <= limit_ * direction.z()) {
    point = DistortPoint(direction.head<2>() / direction.z());
  }
  return {matrix_[0] * point.x() + matrix_[2],
          matrix_[4] * point.y() + matrix_[5]};
}

Vector3d CameraLens::GetDirection(const Vector2d& pixel) const {
  const Vector2d wanted((pixel.x() - matrix_[2]) / matrix_[0],
                        (pixel.y() - matrix_[5]) / matrix_[4]);
  const double distorted = wanted.norm();
  const double radius = Undistort(distorted);
  if (!(radius >= 0.0)) return {kNaN, kNaN, kNaN};
  if (distorted == 0.0 && model_ == Model::kEquidistant)
    return Vector3d::UnitZ();
  if (model_ == Model::kEquidistant) {
    const Vector2d off_axis = wanted / distorted * std::sin(radius);
    return {off_axis.x(), off_axis.y(), std::cos(radius)};
  }

  Vector2d point =
      distorted > 0.0 ? Vector2d(wanted / distorted * radius) : wanted;
  // p1 and p2 move it a bit to one side. Newton's method finds it from here.
  Vector2d error = DistortPoint(point) - wanted;
  for (int i = 0; i < 50 && error.norm() > 1e-13; ++i) {
    point -= GetSlopes(point).inverse() * error;
    error = DistortPoint(point) - wanted;
  }
  if (!(error.norm() < 1e-9 && point.norm() <= limit_))
    return {kNaN, kNaN, kNaN};
  return Vector3d(point.x(), point.y(), 1.0).normalized();
}

std::vector<Vector3d> CameraLens::GetDirections(int border) const {
  std::vector<Vector3d> directions;
  directions.reserve(static_cast<size_t>(width_ + 2 * border) *
                     (height_ + 2 * border));
  for (int row = -border; row < height_ + border; ++row) {
    for (int column = -border; column < width_ + border; ++column)
      directions.push_back(GetDirection({column, row}));
  }
  return directions;
}

std::vector<FlatView> CameraLens::GetFlatViews(
    const std::vector<Vector3d>& directions, int border, double margin) const {
  const size_t columns = width_ + 2 * border;
  const double focal_length = std::max(matrix_[0], matrix_[4]);

  // A picture with these axes, just large enough for what it has to show
  const auto frame = [&](const Matrix3d& axes, bool is_side_of_cube) {
    const AlignedBox2d side(Vector2d::Constant(-1), Vector2d::Constant(1));
    AlignedBox2d pixels, shown;
    double shortest_step = kInfinite;  // from one pixel to the next
    std::vector<Vector2d> above(columns, {kNaN, kNaN});
    Vector2d before(kNaN, kNaN);
    for (size_t i = 0; i < directions.size(); ++i) {
      if (i % columns == 0) before.setConstant(kNaN);
      const Vector3d direction = axes * directions[i];
      Vector2d place(kNaN, kNaN);
      if (direction.z() > 0.0) {
        const Vector2d here = direction.head<2>() / direction.z();
        const auto reach = GetReach(here, std::sin(margin));
        // It has no end for directions that are far away from this side
        if (!is_side_of_cube ||
            (reach.sizes().allFinite() && reach.intersects(side))) {
          place = here;
          pixels.extend(place);
          shown.extend(reach);
          for (const auto& next : {before, above[i % columns]}) {
            const double step = (place - next).norm();
            if (step < shortest_step) shortest_step = step;  // not if it is NaN
          }
        }
      }
      before = above[i % columns] = place;
    }

    FlatView view;
    view.axes = axes;
    if (pixels.isEmpty()) return view;
    // More than the margin beyond its side of the cube belongs to other views
    const double widest =
        is_side_of_cube ? std::tan(0.25 * kPi + margin) : kWidest;
    shown = shown.intersection(
        {Vector2d::Constant(-widest), Vector2d::Constant(widest)});

    double density = std::min(1.0 / shortest_step, kFinest * focal_length);
    if (!(density > 0.0)) density = focal_length;  // there is only one pixel
    density = std::min(density, (kLongestSide - 2 * kPixelsAround - 2) /
                                    shown.sizes().maxCoeff());
    // Whole pixels, so that those of the image stay in the middle of its own
    constexpr double kTiny = 1e-6;
    const Array2d around =
        ((pixels.min() - shown.min()).array() * density - kTiny).ceil() +
        kPixelsAround;
    view.low = pixels.min().array() - around / density;
    const Array2d size =
        ((shown.max() - view.low).array() * density + kPixelsAround - kTiny)
            .ceil();
    view.width = static_cast<int>(size.x());
    view.height = static_cast<int>(size.y());
    view.high = view.low.array() + size / density;
    return view;
  };

  const Vector3d right = Vector3d::UnitX();
  const Vector3d down = Vector3d::UnitY();
  const Vector3d ahead = Vector3d::UnitZ();
  const bool is_all_ahead = std::none_of(
      directions.begin(), directions.end(),
      [](const Vector3d& direction) { return direction.z() <= 0; });
  if (is_all_ahead) {
    const auto view = frame(GetAxes(ahead, down), false);
    if (view.width == 0) return {};
    if (1.0 * view.width * view.height <= kMostPixels * directions.size())
      return {view};
  }

  std::vector<FlatView> views;
  int side = 0;
  for (const auto& axes :
       {GetAxes(ahead, down), GetAxes(right, down), GetAxes(-right, down),
        GetAxes(-down, ahead), GetAxes(down, -ahead), GetAxes(-ahead, down)}) {
    auto view = frame(axes, true);
    view.side = side++;
    if (view.width > 0) views.push_back(view);
  }
  return views;
}

}  // namespace projectairsim
}  // namespace microsoft
