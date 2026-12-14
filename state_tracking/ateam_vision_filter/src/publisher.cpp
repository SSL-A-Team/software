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

#include "publisher.hpp"

#include <string>

#include <ateam_common/indexed_topic_helpers.hpp>
#include <ateam_common/topic_names.hpp>

#include "message_conversions.hpp"

namespace ateam_vision_filter
{

Publisher::Publisher(rclcpp::Node & node)
{
  ball_publisher_ = node.create_publisher<ateam_msgs::msg::VisionStateBall>(
      std::string(Topics::kBall),
      rclcpp::SystemDefaultsQoS());

  ateam_common::indexed_topic_helpers::create_indexed_publishers
  <ateam_msgs::msg::VisionStateRobot>(
      blue_robots_publisher_,
      Topics::kBlueTeamRobotPrefix,
      rclcpp::SystemDefaultsQoS(),
      &node
  );
  ateam_common::indexed_topic_helpers::create_indexed_publishers
  <ateam_msgs::msg::VisionStateRobot>(
      yellow_robots_publisher_,
      Topics::kYellowTeamRobotPrefix,
      rclcpp::SystemDefaultsQoS(),
      &node
  );
}

void Publisher::publish(const World & world)
{
  ball_publisher_->publish(message_conversions::toMsg(world.ball));
  for(auto i = 0uz; i < world.blue_robots.size(); ++i) {
    blue_robots_publisher_[i]->publish(message_conversions::toMsg(world.blue_robots[i]));
  }
  for(auto i = 0uz; i < world.yellow_robots.size(); ++i) {
    yellow_robots_publisher_[i]->publish(message_conversions::toMsg(world.yellow_robots[i]));
  }
}

}  // namespace ateam_vision_filter
