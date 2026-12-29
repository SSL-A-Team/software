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

#ifndef TRACKER_HPP_
#define TRACKER_HPP_

#include <vector>
#include <unordered_map>

#include <ateam_common/robot_constants.hpp>
#include <rclcpp/rclcpp.hpp>

#include "types/ball_measurement.hpp"
#include "types/robot_measurement.hpp"
#include "types/measurement_frame.hpp"
#include "types/world.hpp"

#include "camera_model.hpp"

namespace ateam_vision_filter
{

struct TrackerParameters
{
  using DoubleSeconds = std::chrono::duration<double>;

  double ball_distance_threshold = 1.0;
  DoubleSeconds ball_expiration_time = DoubleSeconds(0.2);
  double ball_alpha = 0.8;
  double robot_distance_threshold = 1.0;
  double robot_duplicate_distance_threshold = kRobotDiameter * 2;
  DoubleSeconds robot_expiration_time = DoubleSeconds(0.2);
  double robot_alpha = 0.8;
  DoubleSeconds measurement_expiration_time = DoubleSeconds(0.18);

  static TrackerParameters fromRosParams(rclcpp::Node & node);
};

class Tracker {
public:
  explicit Tracker(TrackerParameters params);

  explicit Tracker(rclcpp::Node & node);

  void set_camera_model(const uint32_t id, const CameraModel model);

  void add_frame(const MeasurementFrame & frame);

  void clear_old_measurements();

  void clear_all_measurements();

  World calculate_world(double delta_t);

  void reset_estimate();

private:
  TrackerParameters params_;
  std::unordered_map<uint32_t, CameraModel> cameras_;
  std::vector<BallMeasurement> ball_measurements_;
  std::array<std::vector<RobotMeasurement>, 16> blue_measurements_;
  std::array<std::vector<RobotMeasurement>, 16> yellow_measurements_;
  std::chrono::steady_clock::time_point ball_last_seen_time_;
  std::array<std::chrono::steady_clock::time_point, 16> blue_bots_last_seen_times_;
  std::array<std::chrono::steady_clock::time_point, 16> yellow_bots_last_seen_times_;
  World estimate_;

  void remove_measurements_by_cam_id(const uint32_t id);
  void add_ball_measurements(const MeasurementFrame & frame);
  void add_weighted_robot_measurements(const MeasurementFrame & frame);
  void update_ball_estimate(double delta_t);
  void update_robot_estimates(double delta_t);
  void update_robot_estimate(
    const std::vector<RobotMeasurement> & measurements, double delta_t,
    Robot & estimate, std::chrono::steady_clock::time_point & last_seen);

  template<typename MeasurementT>
  Eigen::Vector2d weighted_average_position(const std::vector<MeasurementT> & measurements);

  double weighted_average_theta(const std::vector<RobotMeasurement> & measurements);
};

}  // namespace ateam_vision_filter

#endif  // TRACKER_HPP_
