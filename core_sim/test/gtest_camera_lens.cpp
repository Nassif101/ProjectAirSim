// Copyright (C) 2026 IAMAI CONSULTING CORP
// MIT License. All rights reserved.

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "core_sim/error.hpp"
#include "core_sim/sensors/camera_lens.hpp"
#include "gtest/gtest.h"

namespace projectairsim = microsoft::projectairsim;

using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;
using projectairsim::CameraLens;
using projectairsim::FlatView;
using projectairsim::LensCalibration;

namespace {

// Camera 0 of the drone that recorded the EuRoC data set
LensCalibration MakeEuroc() {
  LensCalibration lens;
  lens.image_width = 752;
  lens.image_height = 480;
  lens.camera_matrix = {458.654, 0, 367.215, 0, 457.296, 248.375, 0, 0, 1};
  lens.distortion_model = "plumb_bob";
  lens.distortion_coefficients = {-0.28340811, 0.07395907, 0.00019359,
                                  1.76187114e-05};
  return lens;
}

LensCalibration MakeRational() {
  auto lens = MakeEuroc();
  lens.camera_matrix = {520, 0, 367.215, 0, 519, 248.375, 0, 0, 1};
  lens.distortion_model = "rational_polynomial";
  lens.distortion_coefficients = {0.46,  -0.12, 0.0008, -0.0004,
                                  0.011, 0.71,  -0.03,  0.002};
  return lens;
}

LensCalibration MakeFisheye() {
  LensCalibration lens;
  lens.image_width = 512;
  lens.image_height = 512;
  lens.camera_matrix = {190.978, 0, 254.932, 0, 190.973, 256.897, 0, 0, 1};
  lens.distortion_model = "equidistant";
  lens.distortion_coefficients = {0.0034823894, 0.0007150348, -0.0020532361,
                                  0.0002029367};
  return lens;
}

// Its lines are bent to one side near the middle and to the other one farther
// out. That makes it hard to find what a pixel sees.
LensCalibration MakeWavy() {
  auto lens = MakeEuroc();
  lens.camera_matrix = {320, 0, 375.5, 0, 320, 239.5, 0, 0, 1};
  lens.distortion_coefficients = {-0.5, 0.17, 0, 0, -0.015};
  return lens;
}

CameraLens MakeLens(const LensCalibration& calibration) {
  return CameraLens(calibration.image_width, calibration.image_height,
                    calibration);
}

bool IsLit(const Vector3d& direction) { return direction.norm() > 0.5; }

std::string GetError(const LensCalibration& calibration, int width = 752,
                     int height = 480) {
  try {
    CameraLens(width, height, calibration);
  } catch (const projectairsim::Error& error) {
    return error.what();
  }
  return "";
}

// Where a flat view shows this direction, in its pixels from its upper left
// corner. The middle of the first one is at 0.5, 0.5.
Vector2d GetPlace(const FlatView& view, const Vector3d& direction) {
  const Vector3d local = view.axes * direction;
  if (!(local.z() > 0.0)) return {-1.0, -1.0};
  return (local.head<2>() / local.z() - view.low)
      .cwiseQuotient(view.high - view.low)
      .cwiseProduct(Vector2d(view.width, view.height));
}

// The side of a cube that shows this direction, see FlatView
int GetSide(const Vector3d& direction) {
  const std::vector<Vector3d> sides = {{0, 0, 1},  {1, 0, 0}, {-1, 0, 0},
                                       {0, -1, 0}, {0, 1, 0}, {0, 0, -1}};
  const double largest = direction.cwiseAbs().maxCoeff();
  for (size_t i = 0; i < sides.size(); ++i)
    if (sides[i].dot(direction) == largest) return static_cast<int>(i);
  return -1;
}

// Whether the pixels around this place are there as well
bool IsInside(const FlatView& view, const Vector2d& place) {
  return place.minCoeff() >= 2.0 && place.x() <= view.width - 2.0 &&
         place.y() <= view.height - 2.0;
}

}  // namespace

// The numbers come from cv2.projectPoints and cv2.fisheye.projectPoints of
// OpenCV 5.1
TEST(CameraLens, ShowsThingsWhereOpenCvDoes) {
  const std::vector<Vector3d> directions = {
      {0, 0, 1}, {0.3, -0.2, 1}, {-0.7, 0.45, 1}, {0.8, 0.5, 1}, {2, 1, 4}};
  const std::vector<Vector2d> plumb_bob = {{367.215, 248.375},
                                           {499.9055685393, 160.1887446901},
                                           {97.7384896762, 421.1618714752},
                                           {663.1720029883, 432.8747596547},
                                           {577.9167390563, 353.4403487924}};
  const std::vector<Vector2d> rational = {{367.215, 248.375},
                                          {518.2423804795, 147.9196885271},
                                          {55.1370578859, 448.805830502},
                                          {708.8042169894, 461.9427021556},
                                          {608.6708139314, 369.0329254138}};
  const auto euroc = MakeLens(MakeEuroc());
  const auto webcam = MakeLens(MakeRational());
  for (size_t i = 0; i < directions.size(); ++i) {
    EXPECT_LT((euroc.GetPixel(directions[i]) - plumb_bob[i]).norm(), 1e-6);
    EXPECT_LT((webcam.GetPixel(directions[i]) - rational[i]).norm(), 1e-6);
  }

  const std::vector<Vector3d> wide = {
      {0, 0, 1}, {0.3, -0.2, 1}, {-1.5, 0.45, 1}, {2, 1, 0.5}, {0.8, -3, 0.2}};
  const std::vector<Vector2d> equidistant = {{254.932, 256.897},
                                             {309.9433024843, 220.223758512},
                                             {71.1187699852, 312.0395252788},
                                             {485.3279246524, 372.0919463253},
                                             {328.5410361909, -19.1296588657}};
  const auto fisheye = MakeLens(MakeFisheye());
  for (size_t i = 0; i < wide.size(); ++i)
    EXPECT_LT((fisheye.GetPixel(wide[i]) - equidistant[i]).norm(), 1e-6);
}

TEST(CameraLens, KnowsWhereEveryPixelLooks) {
  for (const auto& calibration :
       {MakeEuroc(), MakeRational(), MakeFisheye(), MakeWavy()}) {
    const auto lens = MakeLens(calibration);
    double worst = 0.0;
    for (int row = 0; row < calibration.image_height; row += 7) {
      for (int column = 0; column < calibration.image_width; column += 5) {
        const Vector2d pixel(column, row);
        const Vector3d direction = lens.GetDirection(pixel);
        ASSERT_NEAR(direction.norm(), 1.0, 1e-12) << pixel.transpose();
        worst = std::max(worst, (lens.GetPixel(direction) - pixel).norm());
      }
    }
    EXPECT_LT(worst, 1e-8) << calibration.distortion_model;
  }
}

TEST(CameraLens, HasNoDistortionWithoutCalibration) {
  const CameraLens lens(640, 480, 90.0);
  const std::array<double, 9> matrix = {320, 0, 319.5, 0, 320, 239.5, 0, 0, 1};
  for (size_t i = 0; i < matrix.size(); ++i)
    EXPECT_NEAR(lens.GetCameraMatrix()[i], matrix[i], 1e-9) << i;
  EXPECT_EQ(lens.GetDistortionModel(), "plumb_bob");
  EXPECT_EQ(lens.GetDistortion(), std::vector<double>(5, 0.0));

  EXPECT_LT((lens.GetPixel({2, 1, 2}) - Vector2d(639.5, 399.5)).norm(), 1e-9);
  EXPECT_LT((lens.GetDirection({319.5, 239.5}) - Vector3d::UnitZ()).norm(),
            1e-12);
  // From one edge to the other one are 90 degrees
  EXPECT_LT((lens.GetDirection({-0.5, 239.5}) - Vector3d(-1, 0, 1).normalized())
                .norm(),
            1e-12);
  EXPECT_TRUE(std::isnan(lens.GetPixel({1, 0, -1}).x()));
}

TEST(CameraLens, CanMakeImagesOfAnotherSize) {
  const auto calibration = MakeEuroc();
  const auto whole = MakeLens(calibration);
  const CameraLens half(376, 240, calibration);
  const CameraLens thrice(2256, 1440, calibration);
  EXPECT_NEAR(half.GetCameraMatrix()[0], 458.654 / 2, 1e-9);
  EXPECT_EQ(half.GetDistortion(), whole.GetDistortion());

  // The corners of the image stay where they are, not the middles of its pixels
  const Vector2d to_corner(0.5, 0.5);
  for (const auto& direction :
       {Vector3d(0, 0, 1), Vector3d(0.3, -0.2, 1), Vector3d(-0.7, 0.45, 1)}) {
    const Vector2d place = whole.GetPixel(direction) + to_corner;
    EXPECT_LT((half.GetPixel(direction) + to_corner - 0.5 * place).norm(),
              1e-9);
    EXPECT_LT((thrice.GetPixel(direction) + to_corner - 3.0 * place).norm(),
              1e-9);
  }
}

// With a k1 of -0.3 nothing is farther from the middle than 0.7027 focal
// lengths. What is more than 46.5 degrees off the axis would come closer again.
TEST(CameraLens, EndsWhereTheFormulaMakesNoSenseAnyMore) {
  auto calibration = MakeEuroc();
  calibration.camera_matrix = {100, 0, 375.5, 0, 100, 239.5, 0, 0, 1};
  calibration.distortion_coefficients = {-0.3, 0, 0, 0};
  const auto lens = MakeLens(calibration);
  EXPECT_TRUE(IsLit(lens.GetDirection({375.5 + 70.2, 239.5})));
  EXPECT_FALSE(IsLit(lens.GetDirection({375.5 + 70.4, 239.5})));
  EXPECT_FALSE(IsLit(lens.GetDirection({0, 0})));
  EXPECT_NEAR(lens.GetPixel({std::tan(0.8), 0, 1}).x(), 375.5 + 70.2165, 1e-3);
  EXPECT_TRUE(std::isnan(lens.GetPixel({std::tan(0.83), 0, 1}).x()));
}

TEST(CameraLens, CanSeeLessThanTheImageShows) {
  for (auto calibration : {MakeEuroc(), MakeFisheye()}) {
    calibration.lens_fov_deg = 60.0;
    const auto lens = MakeLens(calibration);
    const auto see = [&lens](double degrees) {
      const double angle = degrees * 3.14159265358979 / 180.0;
      return lens.GetPixel({0, std::sin(angle), std::cos(angle)});
    };
    EXPECT_FALSE(std::isnan(see(29.9).y()));
    EXPECT_TRUE(std::isnan(see(30.1).y()));

    const double farthest = see(29.99).y();
    const double middle = calibration.camera_matrix[2];
    EXPECT_TRUE(IsLit(lens.GetDirection({middle, farthest - 1})));
    EXPECT_FALSE(IsLit(lens.GetDirection({middle, farthest + 1})));
  }
}

TEST(CameraLens, RefusesCalibrationsThatCantBeRight) {
  const auto refuses = [](const std::string& reason, auto change,
                          int width = 752, int height = 480) {
    auto calibration = MakeEuroc();
    change(calibration);
    const auto error = GetError(calibration, width, height);
    EXPECT_NE(error.find("can't be right"), std::string::npos) << reason;
    EXPECT_NE(error.find(reason), std::string::npos) << error;
  };
  EXPECT_EQ(GetError(MakeEuroc()), "");

  refuses("no size", [](auto& lens) { lens.image_width = 0; });
  refuses("no size", [](auto& lens) { lens.image_height = -480; });
  refuses("752 x 480 pixels. Those with 640 x 480", [](auto&) {}, 640, 480);
  refuses("camera matrix", [](auto& lens) { lens.camera_matrix[0] = 0; });
  refuses("camera matrix", [](auto& lens) { lens.camera_matrix[4] = -457; });
  refuses("camera matrix", [](auto& lens) { lens.camera_matrix[1] = 0.5; });
  refuses("camera matrix", [](auto& lens) { lens.camera_matrix[8] = 0; });
  refuses("camera matrix", [](auto& lens) {
    lens.camera_matrix[2] = std::numeric_limits<double>::quiet_NaN();
  });
  refuses("no distortion model 'thin_prism'",
          [](auto& lens) { lens.distortion_model = "thin_prism"; });
  refuses("plumb_bob needs 4 or 5",
          [](auto& lens) { lens.distortion_coefficients.resize(8); });
  refuses("plumb_bob needs 4 or 5",
          [](auto& lens) { lens.distortion_coefficients.resize(3); });
  refuses("rational_polynomial needs 8",
          [](auto& lens) { lens.distortion_model = "rational_polynomial"; });
  refuses("equidistant needs 4", [](auto& lens) {
    lens.distortion_model = "equidistant";
    lens.distortion_coefficients.resize(5);
  });
  refuses("no number", [](auto& lens) {
    lens.distortion_coefficients[1] = std::numeric_limits<double>::infinity();
  });
  refuses("360 degrees", [](auto& lens) { lens.lens_fov_deg = 361; });
  refuses("360 degrees", [](auto& lens) { lens.lens_fov_deg = -1; });
}

// Its pixels are those of the only flat view that it needs, so nothing gets
// blurred
TEST(CameraLens, IsTheSameAsAFlatViewWithoutDistortion) {
  const CameraLens lens(640, 480, 90.0);
  const auto directions = lens.GetDirections();
  const auto views = lens.GetFlatViews(directions);
  ASSERT_EQ(views.size(), 1u);
  const auto& view = views[0];
  EXPECT_EQ(view.axes, Matrix3d::Identity());
  EXPECT_EQ(view.side, -1);
  EXPECT_EQ(view.width, 640 + 4);
  EXPECT_EQ(view.height, 480 + 4);
  EXPECT_LT((GetPlace(view, directions.front()) - Vector2d(2.5, 2.5)).norm(),
            1e-6);
  EXPECT_LT((GetPlace(view, directions.back()) - Vector2d(641.5, 481.5)).norm(),
            1e-6);

  // That stays if it shows some more pixels around them.
  const auto wide = lens.GetFlatViews(directions, 0, 0.05).at(0);
  const Vector2d first = GetPlace(wide, directions.front());
  EXPECT_LT(
      (first.array() - 0.5 - (first.array() - 0.5).round()).matrix().norm(),
      1e-6);
  EXPECT_LT(
      (GetPlace(wide, directions.back()) - first - Vector2d(639, 479)).norm(),
      1e-6);
}

TEST(CameraLens, CanBeLookedUpInFlatViews) {
  auto narrow = MakeFisheye();
  narrow.lens_fov_deg = 100;
  auto wide = MakeFisheye();  // too wide for one flat view
  wide.lens_fov_deg = 170;
  auto backwards = MakeFisheye();
  backwards.camera_matrix[0] = backwards.camera_matrix[4] = 110;
  const std::vector<std::pair<LensCalibration, size_t>> lenses = {
      {MakeEuroc(), 1},
      {MakeRational(), 1},
      {narrow, 1},
      {wide, 5},
      {MakeFisheye(), 5},  // the front and all sides, but
                           // nothing behind
      {backwards, 6}};
  for (const auto& [calibration, count] : lenses) {
    const auto lens = MakeLens(calibration);
    const auto directions = lens.GetDirections();
    const size_t columns = calibration.image_width;
    ASSERT_EQ(directions.size(), columns * calibration.image_height);
    const auto views = lens.GetFlatViews(directions);
    ASSERT_EQ(views.size(), count);

    double pixels = 0.0;
    std::vector<bool> is_shown(directions.size());
    for (const auto& view : views) {
      EXPECT_LT(
          (view.axes * view.axes.transpose() - Matrix3d::Identity()).norm(),
          1e-12);
      EXPECT_NEAR(view.axes.determinant(), 1.0, 1e-12);  // no mirror
      const Vector2d size(view.width, view.height);
      const Vector2d density = size.cwiseQuotient(view.high - view.low);
      EXPECT_NEAR(density.x() / density.y(), 1.0, 1e-9);
      pixels += size.prod();

      // Two pixels of the image are never closer than two of the flat view.
      // Only far off the axis they may be, before it gets much too large.
      double shortest_step = 100.0;
      Vector2d before(-1, -1);
      for (size_t i = 0; i < directions.size(); ++i) {
        Vector2d place(-1, -1);
        const bool is_here =
            IsLit(directions[i]) &&
            (count == 1 || view.side == GetSide(directions[i]));
        if (is_here) place = GetPlace(view, directions[i]);
        const bool is_inside = IsInside(view, place);
        EXPECT_EQ(is_inside, is_here) << i;
        if (is_inside) is_shown[i] = true;
        if (i % columns != 0 && is_inside && before.x() > 0)
          shortest_step = std::min(shortest_step, (place - before).norm());
        before = place;
      }
      const double fineness = density.x() / calibration.camera_matrix[0];
      EXPECT_LT(fineness, 1.51);
      if (view.side <= 0 || fineness < 1.49) {
        EXPECT_GT(shortest_step, 0.95);
      }
    }
    for (size_t i = 0; i < directions.size(); ++i)
      ASSERT_EQ(is_shown[i], IsLit(directions[i])) << i;
    EXPECT_LT(pixels, (count == 1 ? 5.0 : 6.0) * directions.size());
  }
}

TEST(CameraLens, CanShowMoreThanTheImage) {
  const auto lens = MakeLens(MakeEuroc());
  const auto directions = lens.GetDirections(3);
  ASSERT_EQ(directions.size(), size_t{(752 + 6) * (480 + 6)});
  EXPECT_EQ(directions.front(), lens.GetDirection({-3, -3}));
  EXPECT_EQ(directions[758 * 3 + 3], lens.GetDirection({0, 0}));
  EXPECT_EQ(directions.back(), lens.GetDirection({754, 482}));

  const auto view = lens.GetFlatViews(directions, 3).at(0);
  EXPECT_TRUE(IsInside(view, GetPlace(view, directions.front())));
}

// If a camera turns while it takes an image, its pixels get light from around
// the image as well, and from other sides of the cube
TEST(CameraLens, ShowsWhatItSeesAfterATurn) {
  const std::vector<std::pair<CameraLens, size_t>> lenses = {
      {CameraLens(640, 480, 90.0), 1},
      {MakeLens(MakeEuroc()), 1},
      {MakeLens(MakeFisheye()), 5}};
  for (const auto& [lens, count] : lenses) {
    const auto directions = lens.GetDirections();
    for (const double margin : {0.02, 0.15}) {
      const auto views = lens.GetFlatViews(directions, 0, margin);
      ASSERT_EQ(views.size(), count);
      std::vector<Vector2d> least_space(count, {1e9, 1e9});  // at the edges
      for (size_t i = 0; i < directions.size(); i += 11) {
        if (!IsLit(directions[i])) continue;
        const Vector3d across = directions[i].unitOrthogonal();
        for (int step = 0; step < 16; ++step) {
          const Vector3d axis =
              Eigen::AngleAxisd(step * EIGEN_PI / 8, directions[i]) * across;
          const Vector3d turned =
              Eigen::AngleAxisd(0.9999 * margin, axis) * directions[i];
          const auto view =
              std::find_if(views.begin(), views.end(), [&](const auto& view) {
                return view.side < 0 || view.side == GetSide(turned);
              });
          ASSERT_NE(view, views.end());
          const Vector2d place = GetPlace(*view, turned);
          ASSERT_TRUE(IsInside(*view, place)) << margin << " " << i;
          auto& space = least_space[view - views.begin()];
          space = space.cwiseMin(place).cwiseMin(
              Vector2d(view->width, view->height) - place);
        }
      }
      // But not much more than that, because it costs time.
      if (count == 1) {
        EXPECT_LT(least_space[0].maxCoeff(), 8.0) << margin;
      }
    }
  }
}

// What gets nearer can also move from one side of the cube to another
TEST(CameraLens, LetsFlatViewsOverlap) {
  const auto lens = MakeLens(MakeFisheye());
  const auto directions = lens.GetDirections();
  const auto views = lens.GetFlatViews(directions, 0, 0.1);
  for (const auto& view : views) {
    double farthest = 0.0;
    for (const auto& corner : {view.low, view.high})
      farthest = std::max(farthest, corner.cwiseAbs().maxCoeff());
    EXPECT_GT(farthest, std::tan(EIGEN_PI / 4 + 0.1));
    EXPECT_LT(farthest, std::tan(EIGEN_PI / 4 + 0.1) + 0.05);
  }
}

TEST(CameraLens, NeedsNoFlatViewWithoutLight) {
  auto calibration = MakeEuroc();
  calibration.lens_fov_deg = 10;
  calibration.camera_matrix[2] = -100;  // left of the image
  const auto lens = MakeLens(calibration);
  EXPECT_TRUE(lens.GetFlatViews(lens.GetDirections()).empty());
}

// Even if a lens needs a very large one
TEST(CameraLens, NeedsNoFlatViewThatIsTooLargeToDraw) {
  const CameraLens lens(9000, 20, 100.0);
  const auto directions = lens.GetDirections();
  const auto views = lens.GetFlatViews(directions);
  ASSERT_EQ(views.size(), 1u);
  EXPECT_LE(views[0].width, 8192);
  EXPECT_GT(views[0].width, 8000);
  EXPECT_TRUE(IsInside(views[0], GetPlace(views[0], directions.front())));
  EXPECT_TRUE(IsInside(views[0], GetPlace(views[0], directions.back())));
}
