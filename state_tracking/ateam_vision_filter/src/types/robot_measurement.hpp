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

#ifndef TYPES__ROBOT_MEASUREMENT_HPP_
#define TYPES__ROBOT_MEASUREMENT_HPP_

#include <Eigen/Dense>
#include <angles/angles.h>

namespace ateam_vision_filter
{

struct RobotMeasurement
{
  std::chrono::steady_clock::time_point record_time;
  uint32_t camera_id = 0;
  double capture_time = 0.0;
  Eigen::Vector2d position = Eigen::Vector2d::Zero();
  double theta = 0.0;
  Eigen::Vector2d pixel_position = Eigen::Vector2d::Zero();
  double weight = 0.0;
};

}  // namespace ateam_vision_filter

#endif  // TYPES__ROBOT_MEASUREMENT_HPP_
