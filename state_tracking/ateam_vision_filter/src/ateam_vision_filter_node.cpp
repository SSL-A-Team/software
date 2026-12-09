// Copyright 2021 A Team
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

#include <chrono>
#include <functional>
#include <mutex>
#include <iostream>
#include <string>

#include <ateam_common/topic_names.hpp>
#include <ateam_common/indexed_topic_helpers.hpp>
#include <ateam_common/game_controller_listener.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "message_conversions.hpp"

namespace ateam_vision_filter
{

class VisionFilterNode : public rclcpp::Node
{
public:
  explicit VisionFilterNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("ateam_vision_filter", options)
  {
    ball_publisher_ = create_publisher<ateam_msgs::msg::VisionStateBall>(
      std::string(Topics::kBall),
      rclcpp::SystemDefaultsQoS());

    ateam_common::indexed_topic_helpers::create_indexed_publishers
    <ateam_msgs::msg::VisionStateRobot>(
      blue_robots_publisher_,
      Topics::kBlueTeamRobotPrefix,
      rclcpp::SystemDefaultsQoS(),
      this
    );
    ateam_common::indexed_topic_helpers::create_indexed_publishers
    <ateam_msgs::msg::VisionStateRobot>(
      yellow_robots_publisher_,
      Topics::kYellowTeamRobotPrefix,
      rclcpp::SystemDefaultsQoS(),
      this
    );

    ssl_vision_subscription_ =
      create_subscription<ssl_league_msgs::msg::VisionWrapper>(
      std::string(Topics::kVisionMessages),
      10,
      std::bind(&VisionFilterNode::vision_callback, this, std::placeholders::_1));

    field_subscription_ =
      create_subscription<ateam_msgs::msg::FieldInfo>(
      std::string(Topics::kField),
      10,
      std::bind(&VisionFilterNode::field_callback, this, std::placeholders::_1));

    const auto publish_frequency = declare_parameter<double>("publish_frequency", 100.0);
    const auto timer_period = std::chrono::milliseconds(static_cast<uint64_t>(1'000 /
        publish_frequency));
    timer_ = create_wall_timer(timer_period, std::bind(&VisionFilterNode::timer_callback, this));
  }

  void vision_callback(
    const ssl_league_msgs::msg::VisionWrapper::SharedPtr vision_wrapper_msg)
  {

  }

  void field_callback(
    const ateam_msgs::msg::FieldInfo::SharedPtr field_info_msg)
  {

  }

  void timer_callback()
  {

  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<ateam_msgs::msg::VisionStateBall>::SharedPtr ball_publisher_;
  std::array<rclcpp::Publisher<ateam_msgs::msg::VisionStateRobot>::SharedPtr,
    16> blue_robots_publisher_;
  std::array<rclcpp::Publisher<ateam_msgs::msg::VisionStateRobot>::SharedPtr,
    16> yellow_robots_publisher_;
  rclcpp::Subscription<ssl_league_msgs::msg::VisionWrapper>::SharedPtr ssl_vision_subscription_;
  rclcpp::Subscription<ssl_league_msgs::msg::VisionWrapper>::SharedPtr ssl_vision_subs_;
  rclcpp::Subscription<ateam_msgs::msg::FieldInfo>::SharedPtr field_subscription_;
};
}  // namespace ateam_vision_filter

RCLCPP_COMPONENTS_REGISTER_NODE(ateam_vision_filter::VisionFilterNode)
