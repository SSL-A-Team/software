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

#ifndef TYPES__MEASUREMENT_FRAME_HPP_
#define TYPES__MEASUREMENT_FRAME_HPP_

#include <array>
#include <vector>

#include <ateam_msgs/msg/field_info.hpp>

#include "types/ball_measurement.hpp"
#include "types/robot_measurement.hpp"

namespace ateam_vision_filter
{

struct MeasurementFrame
{
  std::chrono::steady_clock::time_point record_time;
  uint32_t camera_id;
  double capture_time;
  std::array<std::vector<RobotMeasurement>, 16> yellow_robots;
  std::array<std::vector<RobotMeasurement>, 16> blue_robots;
  std::vector<BallMeasurement> ball;

  void invert()
  {
    auto invert_array = [&](auto & target_array) {
        for (auto & data : target_array) {
          data.invert();
        }
      };

    for (auto & measurement_array : yellow_robots) {
      invert_array(measurement_array);
    }

    for (auto & measurement_array : blue_robots) {
      invert_array(measurement_array);
    }

    invert_array(ball);
  }

  void remove_ignored(const ateam_msgs::msg::FieldInfo::_ignore_side_type ignored_side)
  {
    auto should_ignore = [&ignored_side](auto & measurement) {
        switch(ignored_side) {
          case ateam_msgs::msg::FieldInfo::IGNORE_SIDE_NONE:
            return false;
          case ateam_msgs::msg::FieldInfo::IGNORE_SIDE_OURS:
            return measurement.position.x() < 0.0;
          case ateam_msgs::msg::FieldInfo::IGNORE_SIDE_THEIRS:
            return measurement.position.x() > 0.0;
        }
        return false;
      };
    const auto ball_remove_range = std::ranges::remove_if(ball, should_ignore);
    ball.erase(ball_remove_range.begin(), ball_remove_range.end());
    for(auto & bot_measurements : blue_robots) {
      const auto blue_remove_range = std::ranges::remove_if(bot_measurements, should_ignore);
      bot_measurements.erase(blue_remove_range.begin(), blue_remove_range.end());
    }
    for(auto & bot_measurements : yellow_robots) {
      const auto yellow_remove_range = std::ranges::remove_if(bot_measurements, should_ignore);
      bot_measurements.erase(yellow_remove_range.begin(), yellow_remove_range.end());
    }
  }
};

}  // namespace ateam_vision_filter

#endif  // TYPES__MEASUREMENT_FRAME_HPP_
