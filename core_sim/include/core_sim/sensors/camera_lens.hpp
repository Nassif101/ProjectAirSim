// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#ifndef CORE_SIM_INCLUDE_CORE_SIM_SENSORS_CAMERA_LENS_HPP_
#define CORE_SIM_INCLUDE_CORE_SIM_SENSORS_CAMERA_LENS_HPP_

#include <Eigen/Geometry>
#include <array>
#include <string>
#include <vector>

namespace microsoft {
namespace projectairsim {

// What the calibration of a real camera has found out, in the terms of OpenCV
// and ROS
struct LensCalibration {
  int image_width = 0;  // of the images from which it was made
  int image_height = 0;
  std::array<double, 9> camera_matrix{};  // fx 0 cx, 0 fy cy, 0 0 1
  std::string distortion_model = "plumb_bob";
  std::vector<double> distortion_coefficients;

  // Between the two outermost directions from which light gets through the
  // lens. With 0 that is as far as the distortion model makes sense.
  double lens_fov_deg = 0.0;
};

// A flat picture of a part of what a lens sees, as graphics programs draw it.
// Every pixel of the lens can be looked up in one of them.
struct FlatView {
  // Its rows point to the right, down and ahead in this picture. So this times
  // a direction of the lens is the direction in this picture.
  Eigen::Matrix3d axes;

  // Its upper left and its lower right corner on a plane that is 1 ahead
  Eigen::Vector2d low;
  Eigen::Vector2d high;

  int width = 0;
  int height = 0;

  // If it takes several, each shows one side of a cube around the camera: 0 is
  // ahead, 1 to the right, 2 to the left, 3 above, 4 below and 5 behind. What
  // is on an edge belongs to the first of them. -1 if this one shows all.
  int side = -1;
};

// Which direction every pixel of a camera looks in. x points to the right of
// the image, y down and z ahead. The middle of the first pixel is at 0, 0. All
// this is as in OpenCV and ROS.
class CameraLens {
 public:
  // One without any distortion, that sees this much from left to right
  CameraLens(int width, int height, double fov_deg);

  // One like that of a real camera. The images can have another size than
  // those of the calibration, but not another shape. Throws an Error if the
  // calibration can't be right.
  CameraLens(int width, int height, const LensCalibration& calibration);

  // For images of this size
  const std::array<double, 9>& GetCameraMatrix() const { return matrix_; }

  // One of the names that ROS uses
  const std::string& GetDistortionModel() const { return model_name_; }

  const std::vector<double>& GetDistortion() const { return distortion_; }

  // Where the image shows what is in this direction. That can also be outside
  // of the image. Not a number if this lens can't see it.
  Eigen::Vector2d GetPixel(const Eigen::Vector3d& direction) const;

  // The direction that this place in the image shows, 1 long. Not a number if
  // no light gets there.
  Eigen::Vector3d GetDirection(const Eigen::Vector2d& pixel) const;

  // The same for the middle of every pixel, row by row from the top. The image
  // gets this many more pixels on every side.
  std::vector<Eigen::Vector3d> GetDirections(int border = 0) const;

  // The pictures to draw for these directions, which are those of
  // GetDirections(). They also show everything that is up to `margin` away from
  // these directions, in rad and at most 0.3, so that the lens can still be
  // looked up after it has turned a bit. None if there is no light in the whole
  // image.
  std::vector<FlatView> GetFlatViews(
      const std::vector<Eigen::Vector3d>& directions, int border = 0,
      double margin = 0.0) const;

 private:
  enum class Model { kPlumbBob, kRationalPolynomial, kEquidistant };

  void FindLimit(double lens_fov_deg);

  // How far from the middle of the image something is that would be at
  // `radius` without distortion. That is the tangent of the angle to the axis,
  // or the angle itself for kEquidistant. Both for a focal length of 1.
  double Distort(double radius) const;

  // The reverse, not a number beyond the limit
  double Undistort(double distorted) const;

  // How much it grows with the radius
  double GetSlope(double radius) const;

  Eigen::Vector2d DistortPoint(const Eigen::Vector2d& point) const;

  // How the result changes with the point
  Eigen::Matrix2d GetSlopes(const Eigen::Vector2d& point) const;

  const int width_;
  const int height_;
  Model model_ = Model::kPlumbBob;
  std::string model_name_ = "plumb_bob";
  std::array<double, 9> matrix_{};
  std::vector<double> distortion_;

  // The formulas only make sense up to this radius. Behind it, what is farther
  // outside would be closer to the middle.
  double limit_ = 0.0;
};

}  // namespace projectairsim
}  // namespace microsoft

#endif  // CORE_SIM_INCLUDE_CORE_SIM_SENSORS_CAMERA_LENS_HPP_
