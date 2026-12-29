// Copyright 2026 A Team
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <gtest/gtest.h>

#include <cmath>
#include <numeric>
#include <vector>

#include <ssl_league_msgs/msg/vision_geometry_camera_calibration.hpp>

#include "camera_model.hpp"

using ateam_vision_filter::CameraModel;

namespace
{

constexpr uint32_t kImageWidth = 1000;
constexpr uint32_t kImageHeight = 800;

// Synthetic overhead cameras: each one sees a 10m x 8m patch of field centered on its
// position, at exactly 100 pixels per meter. Test positions are multiples of 0.01m so
// they land on whole pixels.
constexpr double kPixelsPerMeter = 100.0;

struct SyntheticCamera
{
  Eigen::Vector2d center;
  CameraModel model;
};

SyntheticCamera makeCamera(double cx, double cy)
{
  return SyntheticCamera{Eigen::Vector2d{cx, cy},
    CameraModel{.image_width = kImageWidth, .image_height = kImageHeight}};
}

// Pixel where a camera would see a field position. Positions outside the camera's view
// map to pixels outside [0, width] x [0, height].
Eigen::Vector2d toPixel(const SyntheticCamera & cam, const Eigen::Vector2d & field_pos)
{
  const Eigen::Vector2d offset = (field_pos - cam.center) * kPixelsPerMeter;
  return Eigen::Vector2d{
    static_cast<int>(std::lround(kImageWidth / 2.0 + offset.x())),
    static_cast<int>(std::lround(kImageHeight / 2.0 - offset.y()))};
}

double weightAt(const CameraModel & cam, int x, int y)
{
  return cam.weight(Eigen::Vector2d{x, y});
}

// Each camera's share of the blend at a field position: w_i / sum(w).
std::vector<double> shares(
  const std::vector<SyntheticCamera> & cams,
  const Eigen::Vector2d & pos)
{
  std::vector<double> weights;
  for (const auto & cam : cams) {
    weights.push_back(cam.model.weight(toPixel(cam, pos)));
  }
  const auto sum = std::accumulate(weights.begin(), weights.end(), 0.0);
  EXPECT_GT(sum, 0.0) << "No camera has weight at (" << pos.x() << ", " << pos.y() << ")";
  for (auto & w : weights) {
    w /= sum;
  }
  return weights;
}

// Two cameras side by side along x. Overlap is x in [-1, 1].
std::vector<SyntheticCamera> twoCameraLayout()
{
  return {makeCamera(-4.0, 0.0), makeCamera(4.0, 0.0)};
}

// 2x2 grid. Index 0 = top-left, 1 = top-right, 2 = bottom-left, 3 = bottom-right.
// Overlap is x in [-1, 1] between columns and y in [-1, 1] between rows.
std::vector<SyntheticCamera> fourCameraLayout()
{
  return {
    makeCamera(-4.0, 3.0), makeCamera(4.0, 3.0),
    makeCamera(-4.0, -3.0), makeCamera(4.0, -3.0)};
}

double leftShareTwoCamera(double x, double y = 0.0)
{
  return shares(twoCameraLayout(), Eigen::Vector2d{x, y})[0];
}

}  // namespace

// ----------------------------------------------------------------------------
// Construction from calibration
// ----------------------------------------------------------------------------

TEST(CameraModelTests, ImageSizeTakenFromCalibration)
{
  ssl_league_msgs::msg::VisionGeometryCameraCalibration msg;
  msg.image_width = 1280;
  msg.image_height = 1024;
  msg.principal_point.x = 600.0;
  msg.principal_point.y = 500.0;
  const auto cam = CameraModel::fromCalibrationMessage(msg);
  EXPECT_EQ(cam.image_width, 1280u);
  EXPECT_EQ(cam.image_height, 1024u);
}

TEST(CameraModelTests, ImageSizeFallsBackToTwicePrincipalPoint)
{
  // pixel_image_width/height are optional in the protobuf and arrive as 0 when missing
  ssl_league_msgs::msg::VisionGeometryCameraCalibration msg;
  msg.image_width = 0;
  msg.image_height = 0;
  msg.principal_point.x = 640.0;
  msg.principal_point.y = 512.0;
  const auto cam = CameraModel::fromCalibrationMessage(msg);
  EXPECT_EQ(cam.image_width, 1280u);
  EXPECT_EQ(cam.image_height, 1024u);
}

// ----------------------------------------------------------------------------
// Single camera weight
// ----------------------------------------------------------------------------

TEST(CameraModelTests, WeightPositiveAtImageCenter)
{
  const auto cam = makeCamera(0.0, 0.0).model;
  EXPECT_GT(weightAt(cam, 500, 400), 0.0);
}

TEST(CameraModelTests, WeightZeroAtImageEdges)
{
  const auto cam = makeCamera(0.0, 0.0).model;
  EXPECT_EQ(weightAt(cam, 0, 400), 0.0);
  EXPECT_EQ(weightAt(cam, 1000, 400), 0.0);
  EXPECT_EQ(weightAt(cam, 500, 0), 0.0);
  EXPECT_EQ(weightAt(cam, 500, 800), 0.0);
}

TEST(CameraModelTests, WeightZeroOutsideImage)
{
  const auto cam = makeCamera(0.0, 0.0).model;
  EXPECT_EQ(weightAt(cam, -5, 400), 0.0);
  EXPECT_EQ(weightAt(cam, 1005, 400), 0.0);
  EXPECT_EQ(weightAt(cam, 500, -5), 0.0);
  EXPECT_EQ(weightAt(cam, 500, 805), 0.0);
  EXPECT_EQ(weightAt(cam, -5, -5), 0.0);
  EXPECT_EQ(weightAt(cam, 1005, 805), 0.0);
}

TEST(CameraModelTests, WeightDecreasesTowardEachEdge)
{
  const auto cam = makeCamera(0.0, 0.0).model;
  EXPECT_GT(weightAt(cam, 500, 400), weightAt(cam, 700, 400));
  EXPECT_GT(weightAt(cam, 700, 400), weightAt(cam, 950, 400));
  EXPECT_GT(weightAt(cam, 950, 400), 0.0);
  EXPECT_GT(weightAt(cam, 500, 400), weightAt(cam, 300, 400));
  EXPECT_GT(weightAt(cam, 300, 400), weightAt(cam, 50, 400));
  EXPECT_GT(weightAt(cam, 500, 400), weightAt(cam, 500, 600));
  EXPECT_GT(weightAt(cam, 500, 600), weightAt(cam, 500, 750));
  EXPECT_GT(weightAt(cam, 500, 400), weightAt(cam, 500, 200));
  EXPECT_GT(weightAt(cam, 500, 200), weightAt(cam, 500, 50));
}

TEST(CameraModelTests, WeightSymmetricAboutImageCenter)
{
  const auto cam = makeCamera(0.0, 0.0).model;
  for (const auto & [dx, dy] : std::vector<std::pair<int, int>>{{100, 0}, {0, 150}, {320, 270}}) {
    const auto w = weightAt(cam, 500 + dx, 400 + dy);
    EXPECT_DOUBLE_EQ(w, weightAt(cam, 500 - dx, 400 + dy));
    EXPECT_DOUBLE_EQ(w, weightAt(cam, 500 + dx, 400 - dy));
    EXPECT_DOUBLE_EQ(w, weightAt(cam, 500 - dx, 400 - dy));
  }
}

// ----------------------------------------------------------------------------
// Two cameras side by side
// ----------------------------------------------------------------------------

TEST(CameraModelTests, TwoCamerasOnlyOneCameraOutsideOverlap)
{
  EXPECT_NEAR(leftShareTwoCamera(-1.5), 1.0, 1e-9);
  EXPECT_NEAR(leftShareTwoCamera(1.5), 0.0, 1e-9);
}

TEST(CameraModelTests, TwoCamerasEvenSplitAtOverlapCenter)
{
  EXPECT_NEAR(leftShareTwoCamera(0.0), 0.5, 1e-9);
  EXPECT_NEAR(leftShareTwoCamera(0.0, 2.0), 0.5, 1e-9);
}

TEST(CameraModelTests, TwoCamerasShareSymmetricAboutOverlapCenter)
{
  for (const double x : {0.1, 0.3, 0.6, 0.9, 1.2}) {
    EXPECT_NEAR(leftShareTwoCamera(x) + leftShareTwoCamera(-x), 1.0, 1e-9) << "x = " << x;
  }
}

TEST(CameraModelTests, TwoCamerasShareDecreasesAcrossOverlap)
{
  double prev = leftShareTwoCamera(-1.5);
  for (int i = -14; i <= 15; ++i) {
    const double x = i * 0.1;
    const double share = leftShareTwoCamera(x);
    EXPECT_LE(share, prev + 1e-12) << "x = " << x;
    prev = share;
  }
  EXPECT_GT(leftShareTwoCamera(-0.4), leftShareTwoCamera(0.4));
}

TEST(CameraModelTests, TwoCamerasShareIsLinearAcrossOverlap)
{
  const double s0 = leftShareTwoCamera(0.0);
  const double s2 = leftShareTwoCamera(0.2);
  const double s4 = leftShareTwoCamera(0.4);
  EXPECT_NEAR(s2 - s0, s4 - s2, 1e-9);
}

TEST(CameraModelTests, TwoCamerasShareUnaffectedByDistanceToSharedOuterEdge)
{
  // Near the top of both images, the top edge is each camera's closest edge. The blend
  // should still depend only on position across the overlap (a min-over-all-edges weight
  // fails this).
  for (const double x : {-0.5, -0.2, 0.3}) {
    EXPECT_NEAR(leftShareTwoCamera(x, 3.4), leftShareTwoCamera(x, 0.0), 1e-9) << "x = " << x;
  }
}

TEST(CameraModelTests, TwoCamerasShareContinuousAcrossOverlap)
{
  double prev = leftShareTwoCamera(-1.5);
  for (int i = -150; i <= 150; ++i) {
    const double x = i * 0.01;
    const double share = leftShareTwoCamera(x);
    EXPECT_LT(std::abs(share - prev), 0.02) << "Jump at x = " << x;
    prev = share;
  }
}

// ----------------------------------------------------------------------------
// Four cameras in a 2x2 grid
// ----------------------------------------------------------------------------

TEST(CameraModelTests, FourCamerasOnlyOneCameraInEachQuadrantInterior)
{
  const auto cams = fourCameraLayout();
  for (std::size_t i = 0; i < cams.size(); ++i) {
    const auto s = shares(cams, cams[i].center);
    for (std::size_t j = 0; j < s.size(); ++j) {
      EXPECT_NEAR(s[j], i == j ? 1.0 : 0.0, 1e-9) << "quadrant " << i << ", camera " << j;
    }
  }
}

TEST(CameraModelTests, FourCamerasEvenSplitAtGridCenter)
{
  const auto s = shares(fourCameraLayout(), Eigen::Vector2d{0.0, 0.0});
  for (const auto share : s) {
    EXPECT_NEAR(share, 0.25, 1e-9);
  }
}

TEST(CameraModelTests, FourCamerasVerticalStripUsesOnlyTopRow)
{
  // In the overlap between top-left and top-right, well above the bottom row's images
  const auto s = shares(fourCameraLayout(), Eigen::Vector2d{0.3, 2.0});
  EXPECT_NEAR(s[2], 0.0, 1e-9);
  EXPECT_NEAR(s[3], 0.0, 1e-9);
  EXPECT_LT(s[0], s[1]);
  // Same left/right split as two cameras alone
  EXPECT_NEAR(s[0], leftShareTwoCamera(0.3), 1e-9);
}

TEST(CameraModelTests, FourCamerasHorizontalStripUsesOnlyLeftColumn)
{
  // In the overlap between top-left and bottom-left, far left of the right column's images
  const auto s = shares(fourCameraLayout(), Eigen::Vector2d{-2.0, 0.2});
  EXPECT_NEAR(s[1], 0.0, 1e-9);
  EXPECT_NEAR(s[3], 0.0, 1e-9);
  EXPECT_GT(s[0], s[2]);
  EXPECT_NEAR(s[0] + s[2], 1.0, 1e-9);
}

TEST(CameraModelTests, FourCamerasBlendIsBilinearInCenterRegion)
{
  // Off-center inside the region all four cameras see
  const auto s = shares(fourCameraLayout(), Eigen::Vector2d{0.4, 0.3});
  const double left = s[0] + s[2];
  const double top = s[0] + s[1];
  EXPECT_NEAR(s[0], left * top, 1e-9);
  EXPECT_NEAR(s[1], (1.0 - left) * top, 1e-9);
  EXPECT_NEAR(s[2], left * (1.0 - top), 1e-9);
  EXPECT_NEAR(s[3], (1.0 - left) * (1.0 - top), 1e-9);
  // The left/right split matches the two-camera case at the same x
  EXPECT_NEAR(left, leftShareTwoCamera(0.4), 1e-9);
  EXPECT_LT(left, 0.5);
  EXPECT_GT(top, 0.5);
}

TEST(CameraModelTests, FourCamerasBlendSymmetricAboutGridCenter)
{
  const auto cams = fourCameraLayout();
  const auto s = shares(cams, Eigen::Vector2d{0.4, 0.3});
  const auto mirrored = shares(cams, Eigen::Vector2d{-0.4, -0.3});
  EXPECT_NEAR(s[0], mirrored[3], 1e-9);
  EXPECT_NEAR(s[1], mirrored[2], 1e-9);
  EXPECT_NEAR(s[2], mirrored[1], 1e-9);
  EXPECT_NEAR(s[3], mirrored[0], 1e-9);
}

TEST(CameraModelTests, FourCamerasBlendContinuousAlongDiagonal)
{
  const auto cams = fourCameraLayout();
  auto prev = shares(cams, Eigen::Vector2d{-2.0, 2.0});
  for (int i = -200; i <= 200; ++i) {
    const double t = i * 0.01;
    const auto s = shares(cams, Eigen::Vector2d{t, -t});
    for (std::size_t j = 0; j < s.size(); ++j) {
      EXPECT_LT(std::abs(s[j] - prev[j]), 0.03) << "Jump for camera " << j << " at t = " << t;
    }
    prev = s;
  }
}
