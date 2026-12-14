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


#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include <chrono>
#include <thread>

#include "tracker.hpp"

using ateam_vision_filter::BallMeasurement;
using ateam_vision_filter::MeasurementFrame;
using ateam_vision_filter::Robot;
using ateam_vision_filter::RobotMeasurement;
using ateam_vision_filter::Tracker;
using ateam_vision_filter::TrackerParameters;
using ateam_vision_filter::World;

namespace
{

constexpr double kTol = 1e-9;
constexpr double kDt = 0.1;

MeasurementFrame makeFrame(uint32_t camera_id)
{
  MeasurementFrame frame;
  frame.camera_id = camera_id;
  frame.capture_time = 0.0;
  return frame;
}

void addBall(MeasurementFrame & frame, double x, double y)
{
  frame.ball.push_back(BallMeasurement{frame.camera_id, 0.0, Eigen::Vector2d{x, y}});
}

void addRobot(
  std::vector<RobotMeasurement> & robot_measurements, uint32_t camera_id, double x,
  double y, double theta)
{
  robot_measurements.push_back(RobotMeasurement{camera_id, 0.0, Eigen::Vector2d{x, y}, theta});
}

MeasurementFrame makeBallFrame(uint32_t camera_id, double x, double y)
{
  auto frame = makeFrame(camera_id);
  addBall(frame, x, y);
  return frame;
}

MeasurementFrame makeBlueRobotFrame(
  uint32_t camera_id, std::size_t robot_id, double x, double y,
  double theta)
{
  auto frame = makeFrame(camera_id);
  addRobot(frame.blue_robots[robot_id], camera_id, x, y, theta);
  return frame;
}

// Mirrors the node's update cycle: add frames, calculate, clear
World step(Tracker & tracker, const std::vector<MeasurementFrame> & frames, double dt = kDt)
{
  for (const auto & frame : frames) {
    tracker.add_frame(frame);
  }
  const auto world = tracker.calculate_world(dt);
  tracker.clear_measurements();
  return world;
}

void expectNoRobotsVisible(const World & world)
{
  for (const auto & robot : world.blue_robots) {
    EXPECT_FALSE(robot.visible);
  }
  for (const auto & robot : world.yellow_robots) {
    EXPECT_FALSE(robot.visible);
  }
}

}  // namespace

// ----------------------------------------------------------------------------
// Ball tests
// ----------------------------------------------------------------------------

TEST(TrackerTests, BallNotVisibleWithNoMeasurements)
{
  Tracker tracker{TrackerParameters{}};
  const auto world = tracker.calculate_world(kDt);
  EXPECT_FALSE(world.ball.visible);
}

TEST(TrackerTests, BallVisibleAfterSingleMeasurement)
{
  Tracker tracker{TrackerParameters{}};
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 2.0)});
  ASSERT_TRUE(world.ball.visible);
  // Estimate starts at zero, alpha = 0.8
  EXPECT_NEAR(world.ball.position.x(), 0.8, kTol);
  EXPECT_NEAR(world.ball.position.y(), 1.6, kTol);
}

TEST(TrackerTests, BallFarMeasurementAcceptedWhenNotVisible)
{
  Tracker tracker{TrackerParameters{}};
  // 5m from the zero estimate is beyond the 1m threshold, but the ball is not yet visible
  const auto world = step(tracker, {makeBallFrame(0, 5.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 4.0, kTol);
  EXPECT_NEAR(world.ball.position.y(), 0.0, kTol);
}

TEST(TrackerTests, BallVelocityAndAccelerationEstimated)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8, kTol);
  EXPECT_NEAR(world.ball.velocity.x(), 8.0, kTol);
  EXPECT_NEAR(world.ball.acceleration.x(), 80.0, kTol);

  world = step(tracker, {makeBallFrame(0, 1.5, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  // new_vel = (1.5 - 0.8) / 0.1 = 7, new_acc = (7 - 8) / 0.1 = -10
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 1.5 + 0.2 * 0.8, kTol);
  EXPECT_NEAR(world.ball.velocity.x(), 0.8 * 7.0 + 0.2 * 8.0, kTol);
  EXPECT_NEAR(world.ball.acceleration.x(), 0.8 * -10.0 + 0.2 * 80.0, kTol);
  EXPECT_NEAR(world.ball.position.y(), 0.0, kTol);
  EXPECT_NEAR(world.ball.velocity.y(), 0.0, kTol);
  EXPECT_NEAR(world.ball.acceleration.y(), 0.0, kTol);
}

TEST(TrackerTests, BallConvergesToStationaryMeasurement)
{
  Tracker tracker{TrackerParameters{}};
  World world;
  for (int i = 0; i < 50; ++i) {
    world = step(tracker, {makeBallFrame(0, 0.5, -0.5)});
  }
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.5, 1e-6);
  EXPECT_NEAR(world.ball.position.y(), -0.5, 1e-6);
  EXPECT_NEAR(world.ball.velocity.norm(), 0.0, 1e-6);
  EXPECT_NEAR(world.ball.acceleration.norm(), 0.0, 1e-6);
}

TEST(TrackerTests, BallClosestMeasurementInFrameSelected)
{
  Tracker tracker{TrackerParameters{}};
  // Establish a visible estimate at the origin
  auto world = step(tracker, {makeBallFrame(0, 0.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);

  auto frame = makeFrame(0);
  addBall(frame, 0.9, 0.0);
  addBall(frame, 0.5, 0.0);
  addBall(frame, -0.8, 0.0);
  world = step(tracker, {frame});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.4, kTol);
  EXPECT_NEAR(world.ball.position.y(), 0.0, kTol);
}

TEST(TrackerTests, BallMeasurementsFromMultipleCamerasAveraged)
{
  Tracker tracker{TrackerParameters{}};
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0), makeBallFrame(1, 3.0, 2.0)});
  ASSERT_TRUE(world.ball.visible);
  // Mean is (2, 1)
  EXPECT_NEAR(world.ball.position.x(), 1.6, kTol);
  EXPECT_NEAR(world.ball.position.y(), 0.8, kTol);
}

TEST(TrackerTests, BallFrameReplacesMeasurementsFromSameCamera)
{
  Tracker tracker{TrackerParameters{}};
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0), makeBallFrame(0, 3.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  // Only the second measurement should be used
  EXPECT_NEAR(world.ball.position.x(), 2.4, kTol);
}

TEST(TrackerTests, BallEmptyFrameRemovesMeasurementsFromSameCamera)
{
  Tracker tracker{TrackerParameters{}};
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0), makeFrame(0)});
  EXPECT_FALSE(world.ball.visible);
}

TEST(TrackerTests, BallEmptyFrameKeepsMeasurementsFromOtherCameras)
{
  Tracker tracker{TrackerParameters{}};
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0), makeFrame(1)});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8, kTol);
}

TEST(TrackerTests, BallMeasurementBeyondThresholdRejectedWhenVisible)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  const Eigen::Vector2d prev_position = world.ball.position;
  const Eigen::Vector2d prev_velocity = world.ball.velocity;

  // 0.8 + 1.5 is more than 1m from the estimate
  world = step(tracker, {makeBallFrame(0, 2.3, 0.0)});
  // Rejected, but not yet expired
  EXPECT_TRUE(world.ball.visible);
  EXPECT_TRUE(world.ball.position.isApprox(prev_position));
  EXPECT_TRUE(world.ball.velocity.isApprox(prev_velocity));
}

TEST(TrackerTests, BallMeasurementWithinThresholdAcceptedWhenVisible)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);

  // 0.9m from the estimate at 0.8
  world = step(tracker, {makeBallFrame(0, 1.7, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 1.7 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, BallStaysVisibleBeforeExpiration)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  const Eigen::Vector2d prev_position = world.ball.position;

  world = step(tracker, {});
  EXPECT_TRUE(world.ball.visible);
  EXPECT_TRUE(world.ball.position.isApprox(prev_position));
}

TEST(TrackerTests, BallNotVisibleAfterExpiration)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);

  std::this_thread::sleep_for(TrackerParameters{}.ball_expiration_time +
    std::chrono::milliseconds(50));
  world = step(tracker, {});
  EXPECT_FALSE(world.ball.visible);
}

TEST(TrackerTests, BallReacquiredAnywhereAfterExpiration)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);

  std::this_thread::sleep_for(TrackerParameters{}.ball_expiration_time +
    std::chrono::milliseconds(50));
  world = step(tracker, {});
  ASSERT_FALSE(world.ball.visible);

  // Far from the old estimate, but accepted because the ball is no longer visible
  world = step(tracker, {makeBallFrame(0, 5.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 5.0 + 0.2 * 0.8, kTol);
}

// ----------------------------------------------------------------------------
// Robot tests
// ----------------------------------------------------------------------------

TEST(TrackerTests, RobotsNotVisibleWithNoMeasurements)
{
  Tracker tracker{TrackerParameters{}};
  const auto world = tracker.calculate_world(kDt);
  expectNoRobotsVisible(world);
}

TEST(TrackerTests, BlueRobotVisibleAfterSingleMeasurement)
{
  Tracker tracker{TrackerParameters{}};
  const auto world = step(tracker, {makeBlueRobotFrame(0, 3, 1.0, 2.0, 0.5)});
  for (auto i = 0uz; i < world.blue_robots.size(); ++i) {
    EXPECT_EQ(world.blue_robots[i].visible, i == 3) << "blue robot " << i;
  }
  for (const auto & robot : world.yellow_robots) {
    EXPECT_FALSE(robot.visible);
  }
  const auto & robot = world.blue_robots[3];
  EXPECT_NEAR(robot.position.x(), 0.8, kTol);
  EXPECT_NEAR(robot.position.y(), 1.6, kTol);
  EXPECT_NEAR(robot.theta, 0.4, kTol);
}

TEST(TrackerTests, YellowRobotVisibleAfterSingleMeasurement)
{
  Tracker tracker{TrackerParameters{}};
  auto frame = makeFrame(0);
  addRobot(frame.yellow_robots[7], 0, -1.0, 0.5, 1.0);
  const auto world = step(tracker, {frame});
  for (auto i = 0uz; i < world.yellow_robots.size(); ++i) {
    EXPECT_EQ(world.yellow_robots[i].visible, i == 7) << "yellow robot " << i;
  }
  for (const auto & robot : world.blue_robots) {
    EXPECT_FALSE(robot.visible);
  }
  const auto & robot = world.yellow_robots[7];
  EXPECT_NEAR(robot.position.x(), -0.8, kTol);
  EXPECT_NEAR(robot.position.y(), 0.4, kTol);
  EXPECT_NEAR(robot.theta, 0.8, kTol);
}

TEST(TrackerTests, SameIdOnBothTeamsTrackedIndependently)
{
  Tracker tracker{TrackerParameters{}};
  auto frame = makeFrame(0);
  addRobot(frame.blue_robots[2], 0, 1.0, 0.0, 0.0);
  addRobot(frame.yellow_robots[2], 0, -1.0, 0.0, 0.0);
  const auto world = step(tracker, {frame});
  ASSERT_TRUE(world.blue_robots[2].visible);
  ASSERT_TRUE(world.yellow_robots[2].visible);
  EXPECT_NEAR(world.blue_robots[2].position.x(), 0.8, kTol);
  EXPECT_NEAR(world.yellow_robots[2].position.x(), -0.8, kTol);
}

TEST(TrackerTests, RobotVelocitiesAndAccelerationsEstimated)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 1.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  EXPECT_NEAR(world.blue_robots[0].position.x(), 0.8, kTol);
  EXPECT_NEAR(world.blue_robots[0].velocity.x(), 8.0, kTol);
  EXPECT_NEAR(world.blue_robots[0].acceleration.x(), 80.0, kTol);
  EXPECT_NEAR(world.blue_robots[0].theta, 0.8, kTol);
  EXPECT_NEAR(world.blue_robots[0].omega, 8.0, kTol);
  EXPECT_NEAR(world.blue_robots[0].alpha, 80.0, kTol);

  world = step(tracker, {makeBlueRobotFrame(0, 0, 1.5, 0.0, 1.5)});
  const auto & robot = world.blue_robots[0];
  ASSERT_TRUE(robot.visible);
  // new_vel = (1.5 - 0.8) / 0.1 = 7, new_acc = (7 - 8) / 0.1 = -10
  EXPECT_NEAR(robot.position.x(), 0.8 * 1.5 + 0.2 * 0.8, kTol);
  EXPECT_NEAR(robot.velocity.x(), 0.8 * 7.0 + 0.2 * 8.0, kTol);
  EXPECT_NEAR(robot.acceleration.x(), 0.8 * -10.0 + 0.2 * 80.0, kTol);
  EXPECT_NEAR(robot.theta, 0.8 * 1.5 + 0.2 * 0.8, kTol);
  EXPECT_NEAR(robot.omega, 0.8 * 7.0 + 0.2 * 8.0, kTol);
  EXPECT_NEAR(robot.alpha, 0.8 * -10.0 + 0.2 * 80.0, kTol);
}

TEST(TrackerTests, RobotMeasurementsFromMultipleCamerasAveraged)
{
  Tracker tracker{TrackerParameters{}};
  // 0.2m apart, within the duplicate threshold
  const auto world = step(tracker, {
    makeBlueRobotFrame(0, 5, 1.0, 1.0, 0.2),
    makeBlueRobotFrame(1, 5, 1.2, 1.0, 0.4)});
  const auto & robot = world.blue_robots[5];
  ASSERT_TRUE(robot.visible);
  EXPECT_NEAR(robot.position.x(), 0.8 * 1.1, kTol);
  EXPECT_NEAR(robot.position.y(), 0.8, kTol);
  EXPECT_NEAR(robot.theta, 0.8 * 0.3, kTol);
}

TEST(TrackerTests, RobotNotVisibleWhenMeasurementsDisagree)
{
  Tracker tracker{TrackerParameters{}};
  // 0.5m apart, beyond the duplicate threshold
  const auto world = step(tracker, {
    makeBlueRobotFrame(0, 5, 1.0, 1.0, 0.0),
    makeBlueRobotFrame(1, 5, 1.5, 1.0, 0.0)});
  EXPECT_FALSE(world.blue_robots[5].visible);
}

TEST(TrackerTests, RobotFrameReplacesMeasurementsFromSameCamera)
{
  Tracker tracker{TrackerParameters{}};
  // Would disagree if both were kept
  const auto world = step(tracker, {
    makeBlueRobotFrame(0, 1, 1.0, 0.0, 0.0),
    makeBlueRobotFrame(0, 1, 2.0, 0.0, 0.0)});
  const auto & robot = world.blue_robots[1];
  ASSERT_TRUE(robot.visible);
  EXPECT_NEAR(robot.position.x(), 1.6, kTol);
}

TEST(TrackerTests, RobotEmptyFrameRemovesMeasurementsFromSameCamera)
{
  Tracker tracker{TrackerParameters{}};
  auto yellow_frame = makeFrame(0);
  addRobot(yellow_frame.yellow_robots[4], 0, 1.0, 0.0, 0.0);
  const auto world = step(tracker, {
    makeBlueRobotFrame(0, 1, 1.0, 0.0, 0.0),
    yellow_frame,
    makeFrame(0)});
  expectNoRobotsVisible(world);
}

TEST(TrackerTests, RobotMeasurementBeyondThresholdRejectedWhenVisible)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 1.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  const auto prev = world.blue_robots[0];

  // 0.8 + 1.5 is more than 1m from the estimate
  world = step(tracker, {makeBlueRobotFrame(0, 0, 2.3, 0.0, 0.0)});
  const auto & robot = world.blue_robots[0];
  EXPECT_TRUE(robot.visible);
  EXPECT_TRUE(robot.position.isApprox(prev.position));
  EXPECT_TRUE(robot.velocity.isApprox(prev.velocity));
  EXPECT_TRUE(robot.acceleration.isApprox(prev.acceleration));
  EXPECT_DOUBLE_EQ(robot.theta, prev.theta);
  EXPECT_DOUBLE_EQ(robot.omega, prev.omega);
  EXPECT_DOUBLE_EQ(robot.alpha, prev.alpha);
}

TEST(TrackerTests, RobotMeasurementWithinThresholdAcceptedWhenVisible)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);

  // 0.9m from the estimate at 0.8
  world = step(tracker, {makeBlueRobotFrame(0, 0, 1.7, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  EXPECT_NEAR(world.blue_robots[0].position.x(), 0.8 * 1.7 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, RobotStaysVisibleBeforeExpiration)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 1.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  const auto prev = world.blue_robots[0];

  world = step(tracker, {});
  const auto & robot = world.blue_robots[0];
  EXPECT_TRUE(robot.visible);
  EXPECT_TRUE(robot.position.isApprox(prev.position));
  EXPECT_TRUE(robot.velocity.isApprox(prev.velocity));
  EXPECT_DOUBLE_EQ(robot.theta, prev.theta);
}

TEST(TrackerTests, RobotNotVisibleAfterExpiration)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);

  std::this_thread::sleep_for(
    TrackerParameters{}.robot_expiration_time + std::chrono::milliseconds(50));
  world = step(tracker, {});
  EXPECT_FALSE(world.blue_robots[0].visible);
}

TEST(TrackerTests, RobotFarMeasurementAcceptedAfterExpiration)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  std::this_thread::sleep_for(
    TrackerParameters{}.robot_expiration_time + std::chrono::milliseconds(50));
  world = step(tracker, {});
  ASSERT_FALSE(world.blue_robots[0].visible);

  world = step(tracker, {makeBlueRobotFrame(0, 0, 5.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  EXPECT_NEAR(world.blue_robots[0].position.x(), 0.8 * 5.0 + 0.2 * 0.8, kTol);
}

// ----------------------------------------------------------------------------
// clear_measurements
// ----------------------------------------------------------------------------

TEST(TrackerTests, ClearMeasurementsRemovesAllMeasurements)
{
  Tracker tracker{TrackerParameters{}};
  auto frame = makeFrame(0);
  addBall(frame, 1.0, 0.0);
  addRobot(frame.blue_robots[0], 0, 1.0, 0.0, 0.0);
  addRobot(frame.yellow_robots[15], 0, -1.0, 0.0, 0.0);
  tracker.add_frame(frame);
  tracker.clear_measurements();

  const auto world = tracker.calculate_world(kDt);
  EXPECT_FALSE(world.ball.visible);
  expectNoRobotsVisible(world);
}

TEST(TrackerTests, MeasurementsPersistWithoutClear)
{
  Tracker tracker{TrackerParameters{}};
  tracker.add_frame(makeBallFrame(0, 1.0, 0.0));
  auto world = tracker.calculate_world(kDt);
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8, kTol);

  // Same measurement is reused on the next calculation
  world = tracker.calculate_world(kDt);
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 1.0 + 0.2 * 0.8, kTol);
}
