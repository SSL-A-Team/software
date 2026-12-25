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

#include "tracker.hpp"
#include <algorithm>
#include <vector>

namespace ateam_vision_filter
{

TrackerParameters TrackerParameters::fromRosParams(rclcpp::Node & node)
{
  TrackerParameters params;
  params.ball_distance_threshold = node.declare_parameter<double>("ball_distance_threshold",
      params.ball_distance_threshold);
  params.ball_expiration_time = DoubleSeconds(node.declare_parameter<double>("ball_expiration_time",
      params.ball_expiration_time.count()));
  params.ball_alpha = node.declare_parameter<double>("ball_alpha", params.ball_alpha);
  params.robot_distance_threshold = node.declare_parameter<double>("robot_distance_threshold",
      params.robot_distance_threshold);
  params.robot_duplicate_distance_threshold =
    node.declare_parameter<double>("robot_duplicate_distance_threshold",
      params.robot_duplicate_distance_threshold);
  params.robot_expiration_time =
    DoubleSeconds(node.declare_parameter<double>("robot_expiration_time",
      params.robot_expiration_time.count()));
  params.robot_alpha = node.declare_parameter<double>("robot_alpha", params.robot_alpha);
  params.measurement_expiration_time =
    DoubleSeconds(node.declare_parameter<double>("measurement_expiration_time",
      params.measurement_expiration_time.count()));
  return params;
}

Tracker::Tracker(TrackerParameters params)
: params_(params)
{
}

Tracker::Tracker(rclcpp::Node & node)
: params_(TrackerParameters::fromRosParams(node))
{
}

void Tracker::add_frame(const MeasurementFrame & frame)
{
  remove_measurements_by_cam_id(frame.camera_id);
  add_ball_measurements(frame.ball);
  for(auto i = 0uz; i < blue_measurements_.size(); ++i) {
    std::ranges::copy(frame.blue_robots[i], std::back_inserter(blue_measurements_[i]));
  }
  for(auto i = 0uz; i < yellow_measurements_.size(); ++i) {
    std::ranges::copy(frame.yellow_robots[i], std::back_inserter(yellow_measurements_[i]));
  }
}

void Tracker::clear_old_measurements()
{
  const auto now = std::chrono::steady_clock::now();
  const auto record_too_old = [this, &now](const auto & m) {
      return (now - m.record_time) > params_.measurement_expiration_time;
    };
  const auto balls_to_remove = std::ranges::remove_if(ball_measurements_, record_too_old);
  ball_measurements_.erase(balls_to_remove.begin(), balls_to_remove.end());

  for(auto & v : blue_measurements_) {
    const auto blues_to_remove = std::ranges::remove_if(v, record_too_old);
    v.erase(blues_to_remove.begin(), blues_to_remove.end());
  }

  for(auto & v : yellow_measurements_) {
    const auto yellows_to_remove = std::ranges::remove_if(v, record_too_old);
    v.erase(yellows_to_remove.begin(), yellows_to_remove.end());
  }
}

void Tracker::clear_all_measurements()
{
  ball_measurements_.clear();
  for(auto & v : blue_measurements_) {
    v.clear();
  }
  for(auto & v : yellow_measurements_) {
    v.clear();
  }
}

World Tracker::calculate_world(double delta_t)
{
  update_ball_estimate(delta_t);
  update_robot_estimates(delta_t);
  return estimate_;
}

void Tracker::remove_measurements_by_cam_id(const uint32_t id)
{
  const auto get_id = [](const auto & m) {return m.camera_id;};
  const auto ball_remove_range = std::ranges::remove(ball_measurements_, id, get_id);
  ball_measurements_.erase(ball_remove_range.begin(), ball_remove_range.end());
  for(auto & v : blue_measurements_) {
    const auto blue_remove_range = std::ranges::remove(v, id, get_id);
    v.erase(blue_remove_range.begin(), blue_remove_range.end());
  }
  for(auto & v : yellow_measurements_) {
    const auto yellow_remove_range = std::ranges::remove(v, id, get_id);
    v.erase(yellow_remove_range.begin(), yellow_remove_range.end());
  }
}

void Tracker::add_ball_measurements(const std::vector<BallMeasurement> & measurements)
{
  if(measurements.empty()) {
    return;
  }
  const auto dist_to_estimate = [this](const auto & m) {
      return (m.position - estimate_.ball.position).norm();
    };
  const auto closest_measurement = *std::ranges::min_element(measurements, {}, dist_to_estimate);
  const auto closest_distance = dist_to_estimate(closest_measurement);
  if(estimate_.ball.visible && closest_distance > params_.ball_distance_threshold) {
    return;
  }
  ball_measurements_.push_back(closest_measurement);
}

template<typename T>
void alpha_filter_update(T & field, T value, double alpha)
{
  field = (value * alpha) + (field * (1.0 - alpha));
}

void Tracker::update_ball_estimate(double delta_t)
{
  const auto now = std::chrono::steady_clock::now();
  if(ball_measurements_.empty()) {
    if((now - ball_last_seen_time_) > params_.ball_expiration_time) {
      estimate_.ball.visible = false;
    }
    return;
  }
  // GCC bug thinks this assignment can cause a dangling pointer
  #pragma GCC diagnostic push
  #pragma GCC diagnostic ignored "-Wdangling-pointer"
  ball_last_seen_time_ = now;
  #pragma GCC diagnostic pop
  const auto pos_sum = std::ranges::fold_left(ball_measurements_, Eigen::Vector2d::Zero().eval(),
      [](const auto & s, const auto & m) {
        return (s + m.position).eval();
  });
  const auto new_pos = (pos_sum / ball_measurements_.size()).eval();
  const auto new_vel = ((new_pos - estimate_.ball.position) / delta_t).eval();
  const auto new_acc = ((new_vel - estimate_.ball.velocity) / delta_t).eval();
  estimate_.ball.visible = true;
  const auto alpha = params_.ball_alpha;
  alpha_filter_update(estimate_.ball.position, new_pos, alpha);
  alpha_filter_update(estimate_.ball.velocity, new_vel, alpha);
  alpha_filter_update(estimate_.ball.acceleration, new_acc, alpha);
}

void Tracker::update_robot_estimates(double delta_t)
{
  for(auto i = 0uz; i < estimate_.blue_robots.size(); ++i) {
    update_robot_estimate(blue_measurements_[i], delta_t, estimate_.blue_robots[i],
        blue_bots_last_seen_times_[i], i);
  }
  for(auto i = 0uz; i < estimate_.yellow_robots.size(); ++i) {
    update_robot_estimate(yellow_measurements_[i], delta_t, estimate_.yellow_robots[i],
        yellow_bots_last_seen_times_[i], i);
  }
}

void Tracker::update_robot_estimate(
  const std::vector<RobotMeasurement> & measurements, double delta_t,
  Robot & estimate, std::chrono::steady_clock::time_point & last_seen, uint8_t id)
{
  auto visible = true;
  if(measurements.empty()) {
    visible = false;
  }
  const auto now = std::chrono::steady_clock::now();
  const auto dist_between = [](const auto & a, const auto & b) {
      return (a.position - b.position).norm();
    };
  if(visible) {
    for(auto a = 0uz; a < measurements.size() - 1; ++a) {
      for(auto b = a; b < measurements.size(); ++b) {
        if(dist_between(measurements[a],
            measurements[b]) > params_.robot_duplicate_distance_threshold)
        {
          visible = false;
        }
      }
    }
  }

  const auto new_pos = robot_position_from_measurements(measurements);
  const auto jump_too_big = (new_pos - estimate.position).norm() > params_.robot_distance_threshold;
  if(visible && estimate.visible && jump_too_big) {
    visible = false;
  }

  if(!visible) {
    if((now - last_seen) > params_.robot_expiration_time) {
      estimate.visible = false;
    }
    return;
  }

  const auto new_vel = ((new_pos - estimate.position) / delta_t).eval();
  const auto new_acc = ((new_vel - estimate.velocity) / delta_t).eval();
  const auto theta_sum = std::ranges::fold_left(measurements, 0.0,
      [](const auto & s, const auto & m){
        return  s + m.theta;
  });
  const auto new_theta = theta_sum / measurements.size();
  const auto new_omega = (new_theta - estimate.theta) / delta_t;
  const auto new_alpha = (new_omega - estimate.omega) / delta_t;
  estimate.visible = true;
  last_seen = now;
  alpha_filter_update(estimate.position, new_pos, params_.robot_alpha);
  alpha_filter_update(estimate.velocity, new_vel, params_.robot_alpha);
  alpha_filter_update(estimate.acceleration, new_acc, params_.robot_alpha);
  alpha_filter_update(estimate.theta, new_theta, params_.robot_alpha);
  alpha_filter_update(estimate.omega, new_omega, params_.robot_alpha);
  alpha_filter_update(estimate.alpha, new_alpha, params_.robot_alpha);
}

Eigen::Vector2d Tracker::robot_position_from_measurements(
  const std::vector<RobotMeasurement> & measurements)
{
  if(measurements.empty()) {
    return Eigen::Vector2d::Zero();
  }
  // TODO(barulicm): lerp in overlaps between cameras
  const auto pos_sum = std::ranges::fold_left(measurements, Eigen::Vector2d::Zero().eval(),
      [](const auto & s, const auto & m){
        return (s + m.position).eval();
  });
  return (pos_sum / measurements.size()).eval();
}

void Tracker::reset_estimate()
{
  estimate_ = World{};
}

}  // namespace ateam_vision_filter
