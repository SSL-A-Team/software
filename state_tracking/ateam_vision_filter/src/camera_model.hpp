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

#ifndef CAMERA_MODEL_HPP_
#define CAMERA_MODEL_HPP_

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>

#include <ssl_league_msgs/msg/vision_geometry_camera_calibration.hpp>

namespace ateam_vision_filter
{

struct CameraModel
{
  uint32_t image_width = 0;  // pixels
  uint32_t image_height = 0;  // pixels
  uint32_t margin = 0;  // pixels

  static CameraModel fromCalibrationMessage(
    const ssl_league_msgs::msg::VisionGeometryCameraCalibration & msg)
  {
    return CameraModel {
      .image_width = static_cast<uint32_t>(msg.image_width >
        0 ? msg.image_width : 2 * msg.principal_point.x),
      .image_height = static_cast<uint32_t>(msg.image_height >
        0 ? msg.image_height : 2 * msg.principal_point.y)
    };
  }

  // Blend weight for a detection location in image coordinates (pixels)
  double weight(const Eigen::Vector2d & position) const
  {
    if(image_width == 0 || image_height == 0) {
      return 0.0;
    }
    const auto x_dist = std::min(position.x() - margin, (image_width - margin) - position.x());
    const auto y_dist = std::min(position.y() - margin, (image_height - margin) - position.y());
    if (x_dist <= 0 || y_dist <= 0) {
      return 0.0;
    }
    return x_dist * y_dist;
  }
};

}  // namespace ateam_vision_filter

#endif  // CAMERA_MODEL_HPP_
