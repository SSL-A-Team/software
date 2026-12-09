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

#ifndef PUBLISHER_HPP_
#define PUBLISHER_HPP_

#include <ateam_msgs/msg/vision_state_ball.hpp>
#include <ateam_msgs/msg/vision_state_robot.hpp>
#include <rclcpp/rclcpp.hpp>

#include "types/world.hpp"

namespace ateam_vision_filter
{

class Publisher {
public:
  explicit Publisher(rclcpp::Node & node);

  void publish(const World & world);

private:
  rclcpp::Publisher<ateam_msgs::msg::VisionStateBall>::SharedPtr ball_publisher_;
  std::array<rclcpp::Publisher<ateam_msgs::msg::VisionStateRobot>::SharedPtr,
    16> blue_robots_publisher_;
  std::array<rclcpp::Publisher<ateam_msgs::msg::VisionStateRobot>::SharedPtr,
    16> yellow_robots_publisher_;
};

}  // namespace ateam_vision_filter

#endif  // PUBLISHER_HPP_
