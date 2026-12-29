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

#ifndef TYPES__ROBOT_HPP_
#define TYPES__ROBOT_HPP_

#include <Eigen/Dense>
#include "robot_measurement.hpp"

namespace ateam_vision_filter
{

struct Robot
{
  bool visible = false;
  bool visible_raw = false;

  Eigen::Vector2d position = Eigen::Vector2d::Zero();
  double theta = 0.0;

  Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
  double omega = 0.0;

  Eigen::Vector2d acceleration = Eigen::Vector2d::Zero();
  double alpha = 0.0;

  Robot inverted() const
  {
    return Robot{
      visible,
      visible_raw,
      position * -1.0,
      angles::normalize_angle_positive(theta + M_PI),
      velocity * -1.0,
      omega,
      acceleration * -1.0,
      alpha
    };
  }
};

}  // namespace ateam_vision_filter

#endif  // TYPES__ROBOT_HPP_
