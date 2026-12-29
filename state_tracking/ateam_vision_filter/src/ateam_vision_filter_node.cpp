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
#include "publisher.hpp"
#include "tracker.hpp"

namespace ateam_vision_filter
{

class VisionFilterNode : public rclcpp::Node
{
public:
  explicit VisionFilterNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("ateam_vision_filter", options),
    last_pub_time_(std::chrono::steady_clock::now()),
    tracker_(*this),
    publisher_(*this)
  {
    declare_parameter<int>("camera_blending_margin", 10);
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

private:
  ateam_msgs::msg::FieldInfo::_team_side_type team_side_ =
    ateam_msgs::msg::FieldInfo::TEAM_SIDE_NEG;
  ateam_msgs::msg::FieldInfo::_ignore_side_type ignored_side_ =
    ateam_msgs::msg::FieldInfo::IGNORE_SIDE_NONE;
  std::chrono::steady_clock::time_point last_pub_time_;
  Tracker tracker_;
  Publisher publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<ssl_league_msgs::msg::VisionWrapper>::SharedPtr ssl_vision_subscription_;
  rclcpp::Subscription<ssl_league_msgs::msg::VisionWrapper>::SharedPtr ssl_vision_subs_;
  rclcpp::Subscription<ateam_msgs::msg::FieldInfo>::SharedPtr field_subscription_;


  void vision_callback(
    const ssl_league_msgs::msg::VisionWrapper::SharedPtr vision_wrapper_msg)
  {
    if(!vision_wrapper_msg->geometry.empty()) {
      for(const auto & calibration : vision_wrapper_msg->geometry.front().calibration) {
        auto model = CameraModel::fromCalibrationMessage(calibration);
        model.margin = get_parameter("camera_blending_margin").as_int();
        tracker_.set_camera_model(calibration.camera_id, model);
      }
    }
    if(!vision_wrapper_msg->detection.empty()) {
      const auto & frame = vision_wrapper_msg->detection.front();
      auto measurement_frame = message_conversions::fromMsg(frame,
          std::chrono::steady_clock::now());
      measurement_frame.remove_ignored(ignored_side_, team_side_);
      tracker_.add_frame(measurement_frame);
    }
  }

  void field_callback(
    const ateam_msgs::msg::FieldInfo::SharedPtr field_info_msg)
  {
    if(field_info_msg->team_side != team_side_) {
      tracker_.clear_all_measurements();
      tracker_.reset_estimate();
    }
    team_side_ = field_info_msg->team_side;
    ignored_side_ = field_info_msg->ignore_side;
  }

  void timer_callback()
  {
    const auto now = std::chrono::steady_clock::now();
    const auto delta_t = std::chrono::duration_cast<std::chrono::duration<double>>(now -
        last_pub_time_).count();
    auto world = tracker_.calculate_world(delta_t);
    if(team_side_ == ateam_msgs::msg::FieldInfo::TEAM_SIDE_POS) {
      world = world.inverted();
    }
    publisher_.publish(world);
    tracker_.clear_old_measurements();
    last_pub_time_ = now;
  }
};
}  // namespace ateam_vision_filter

RCLCPP_COMPONENTS_REGISTER_NODE(ateam_vision_filter::VisionFilterNode)
