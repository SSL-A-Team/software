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

#include "message_conversions.hpp"

#include <tf2/utils.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <limits>
#include <string>
#include <vector>
#include <ateam_geometry/ateam_geometry.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace ateam_vision_filter::message_conversions
{

ateam_msgs::msg::VisionStateBall toMsg(const Ball & ball)
{
  ateam_msgs::msg::VisionStateBall ball_state_msg;
  ball_state_msg.visible = ball.visible;
  ball_state_msg.pose.position.x = ball.position.x();
  ball_state_msg.pose.position.y = ball.position.y();
  ball_state_msg.twist.linear.x = ball.velocity.x();
  ball_state_msg.twist.linear.y = ball.velocity.y();
  ball_state_msg.accel.linear.x = ball.acceleration.x();
  ball_state_msg.accel.linear.y = ball.acceleration.y();

  return ball_state_msg;
}

ateam_msgs::msg::VisionStateRobot toMsg(const Robot & robot)
{
  ateam_msgs::msg::VisionStateRobot robot_state_msg;
  robot_state_msg.visible = robot.visible;
  robot_state_msg.visible_raw = robot.visible_raw;
  robot_state_msg.pose.position.x = robot.position.x();
  robot_state_msg.pose.position.y = robot.position.y();
  robot_state_msg.twist.linear.x = robot.velocity.x();
  robot_state_msg.twist.linear.y = robot.velocity.y();
  robot_state_msg.accel.linear.x = robot.acceleration.x();
  robot_state_msg.accel.linear.y = robot.acceleration.y();
  robot_state_msg.pose.orientation =
    tf2::toMsg(tf2::Quaternion(tf2::Vector3(0, 0, 1), robot.theta));
  robot_state_msg.twist.angular.z = robot.omega;
  robot_state_msg.accel.angular.z = robot.alpha;

  ateam_geometry::Vector velocity(robot_state_msg.twist.linear.x, robot_state_msg.twist.linear.y);
  CGAL::Aff_transformation_2<ateam_geometry::Kernel> transformation(CGAL::ROTATION,
    std::sin(-robot.theta), std::cos(-robot.theta));
  const auto velocity_trans = velocity.transform(transformation);
  robot_state_msg.twist_body.linear.x = velocity_trans.x();
  robot_state_msg.twist_body.linear.y = velocity_trans.y();
  robot_state_msg.twist_body.angular.z = robot_state_msg.twist.angular.z;

  return robot_state_msg;
}

MeasurementFrame fromMsg(
  const ssl_league_msgs::msg::VisionDetectionFrame & ros_msg,
  const std::chrono::steady_clock::time_point & record_time)
{
  MeasurementFrame cameraFrame;
  cameraFrame.record_time = record_time;
  const auto capture_time = ros_msg.t_capture.sec + (1e-9 * ros_msg.t_capture.nanosec);
  cameraFrame.camera_id = ros_msg.camera_id;
  cameraFrame.capture_time = capture_time;
  for (const auto & ball_detection : ros_msg.balls) {
    cameraFrame.ball.push_back(fromMsg(ball_detection, record_time));
    cameraFrame.ball.back().camera_id = ros_msg.camera_id;
    cameraFrame.ball.back().capture_time = capture_time;
  }

  for (const auto & yellow_robot_detection : ros_msg.robots_yellow) {
    std::size_t robot_id = yellow_robot_detection.robot_id;
    cameraFrame.yellow_robots.at(robot_id).push_back(fromMsg(yellow_robot_detection, record_time));
    cameraFrame.yellow_robots.at(robot_id).back().camera_id = ros_msg.camera_id;
    cameraFrame.yellow_robots.at(robot_id).back().capture_time = capture_time;
  }

  for (const auto & blue_robot_detection : ros_msg.robots_blue) {
    std::size_t robot_id = blue_robot_detection.robot_id;
    cameraFrame.blue_robots.at(robot_id).push_back(fromMsg(blue_robot_detection, record_time));
    cameraFrame.blue_robots.at(robot_id).back().camera_id = ros_msg.camera_id;
    cameraFrame.blue_robots.at(robot_id).back().capture_time = capture_time;
  }

  return cameraFrame;
}

RobotMeasurement fromMsg(
  const ssl_league_msgs::msg::VisionDetectionRobot & ros_msg,
  const std::chrono::steady_clock::time_point & record_time)
{
  tf2::Quaternion tf2_quat;
  RobotMeasurement robotDetection;
  robotDetection.record_time = record_time;
  robotDetection.position.x() = ros_msg.pose.position.x;
  robotDetection.position.y() = ros_msg.pose.position.y;
  tf2::fromMsg(ros_msg.pose.orientation, tf2_quat);
  robotDetection.theta = tf2::getYaw(tf2_quat);
  robotDetection.pixel_position.x() = ros_msg.pixel.x;
  robotDetection.pixel_position.y() = ros_msg.pixel.y;
  return robotDetection;
}

BallMeasurement fromMsg(
  const ssl_league_msgs::msg::VisionDetectionBall & ros_msg,
  const std::chrono::steady_clock::time_point & record_time)
{
  BallMeasurement ballDetection;
  ballDetection.record_time = record_time;
  ballDetection.position.x() = ros_msg.pos.x;
  ballDetection.position.y() = ros_msg.pos.y;
  ballDetection.pixel_position.x() = ros_msg.pixel.x;
  ballDetection.pixel_position.y() = ros_msg.pixel.y;
  return ballDetection;
}

}  // namespace ateam_vision_filter::message_conversions
