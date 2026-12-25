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

using Clock = std::chrono::steady_clock;
using DoubleSeconds = TrackerParameters::DoubleSeconds;

constexpr double kTol = 1e-9;
constexpr double kDt = 0.1;

// Timing parameters with a wide window between a measurement expiring and the
// object it measures expiring, so sleep-based tests are not sensitive to scheduling jitter
TrackerParameters makeTimingParams()
{
  TrackerParameters params;
  params.measurement_expiration_time = DoubleSeconds(0.05);
  params.ball_expiration_time = DoubleSeconds(0.3);
  params.robot_expiration_time = DoubleSeconds(0.3);
  return params;
}

void sleepPast(DoubleSeconds duration)
{
  std::this_thread::sleep_for(duration + std::chrono::milliseconds(50));
}

MeasurementFrame makeFrame(uint32_t camera_id, Clock::time_point record_time = Clock::now())
{
  MeasurementFrame frame;
  frame.record_time = record_time;
  frame.camera_id = camera_id;
  frame.capture_time = 0.0;
  return frame;
}

void addBall(MeasurementFrame & frame, double x, double y)
{
  frame.ball.push_back(
    BallMeasurement{frame.record_time, frame.camera_id, 0.0, Eigen::Vector2d{x, y}});
}

void addRobot(
  std::vector<RobotMeasurement> & robot_measurements, uint32_t camera_id, double x,
  double y, double theta, Clock::time_point record_time = Clock::now())
{
  robot_measurements.push_back(
    RobotMeasurement{record_time, camera_id, 0.0, Eigen::Vector2d{x, y}, theta});
}

MeasurementFrame makeBallFrame(
  uint32_t camera_id, double x, double y,
  Clock::time_point record_time = Clock::now())
{
  auto frame = makeFrame(camera_id, record_time);
  addBall(frame, x, y);
  return frame;
}

MeasurementFrame makeBlueRobotFrame(
  uint32_t camera_id, std::size_t robot_id, double x, double y,
  double theta, Clock::time_point record_time = Clock::now())
{
  auto frame = makeFrame(camera_id, record_time);
  addRobot(frame.blue_robots[robot_id], camera_id, x, y, theta, record_time);
  return frame;
}

// Mirrors the node's update cycle: add frames, calculate, clear old measurements
World step(Tracker & tracker, const std::vector<MeasurementFrame> & frames, double dt = kDt)
{
  for (const auto & frame : frames) {
    tracker.add_frame(frame);
  }
  const auto world = tracker.calculate_world(dt);
  tracker.clear_old_measurements();
  return world;
}

// Waits until all current measurements are older than the measurement expiration time
// and removes them, as the node's next update cycle would
void expireMeasurements(Tracker & tracker, const TrackerParameters & params)
{
  sleepPast(params.measurement_expiration_time);
  tracker.clear_old_measurements();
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

TEST(TrackerTests, BallMeasurementReusedUntilMeasurementExpires)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);

  // No new frames, but the measurement has not expired yet
  world = step(tracker, {});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 1.0 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, BallMeasurementsFromCamerasInDifferentCyclesAveraged)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);

  // Camera 0's measurement is still fresh, so it is averaged with camera 1's
  world = step(tracker, {makeBallFrame(1, 1.4, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 1.2 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, BallStaysVisibleAfterMeasurementExpiresBeforeBallExpires)
{
  const auto params = makeTimingParams();
  Tracker tracker{params};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  const Eigen::Vector2d prev_position = world.ball.position;
  const Eigen::Vector2d prev_velocity = world.ball.velocity;

  expireMeasurements(tracker, params);
  world = step(tracker, {});
  EXPECT_TRUE(world.ball.visible);
  EXPECT_TRUE(world.ball.position.isApprox(prev_position));
  EXPECT_TRUE(world.ball.velocity.isApprox(prev_velocity));
}

TEST(TrackerTests, BallNotVisibleAfterExpiration)
{
  const auto params = makeTimingParams();
  Tracker tracker{params};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);

  expireMeasurements(tracker, params);
  sleepPast(params.ball_expiration_time);
  world = step(tracker, {});
  EXPECT_FALSE(world.ball.visible);
}

TEST(TrackerTests, BallReacquiredAnywhereAfterExpiration)
{
  const auto params = makeTimingParams();
  Tracker tracker{params};
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);

  expireMeasurements(tracker, params);
  sleepPast(params.ball_expiration_time);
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

TEST(TrackerTests, RobotMeasurementReusedUntilMeasurementExpires)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 1.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);

  // No new frames, but the measurement has not expired yet
  world = step(tracker, {});
  const auto & robot = world.blue_robots[0];
  ASSERT_TRUE(robot.visible);
  EXPECT_NEAR(robot.position.x(), 0.8 * 1.0 + 0.2 * 0.8, kTol);
  EXPECT_NEAR(robot.theta, 0.8 * 1.0 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, RobotMeasurementsFromCamerasInDifferentCyclesAveraged)
{
  Tracker tracker{TrackerParameters{}};
  auto world = step(tracker, {makeBlueRobotFrame(0, 2, 1.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[2].visible);

  // Camera 0's measurement is still fresh, so it is averaged with camera 1's
  world = step(tracker, {makeBlueRobotFrame(1, 2, 1.1, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[2].visible);
  EXPECT_NEAR(world.blue_robots[2].position.x(), 0.8 * 1.05 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, RobotStaysVisibleAfterMeasurementExpiresBeforeRobotExpires)
{
  const auto params = makeTimingParams();
  Tracker tracker{params};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 1.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  const auto prev = world.blue_robots[0];

  expireMeasurements(tracker, params);
  world = step(tracker, {});
  const auto & robot = world.blue_robots[0];
  EXPECT_TRUE(robot.visible);
  EXPECT_TRUE(robot.position.isApprox(prev.position));
  EXPECT_TRUE(robot.velocity.isApprox(prev.velocity));
  EXPECT_DOUBLE_EQ(robot.theta, prev.theta);
}

TEST(TrackerTests, RobotNotVisibleAfterExpiration)
{
  const auto params = makeTimingParams();
  Tracker tracker{params};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);

  expireMeasurements(tracker, params);
  sleepPast(params.robot_expiration_time);
  world = step(tracker, {});
  EXPECT_FALSE(world.blue_robots[0].visible);
}

TEST(TrackerTests, RobotFarMeasurementAcceptedAfterExpiration)
{
  const auto params = makeTimingParams();
  Tracker tracker{params};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);

  expireMeasurements(tracker, params);
  sleepPast(params.robot_expiration_time);
  world = step(tracker, {});
  ASSERT_FALSE(world.blue_robots[0].visible);

  world = step(tracker, {makeBlueRobotFrame(0, 0, 5.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  EXPECT_NEAR(world.blue_robots[0].position.x(), 0.8 * 5.0 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, RobotExpiresWhenMeasurementsStayBeyondThreshold)
{
  const auto params = makeTimingParams();
  Tracker tracker{params};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 1.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  const auto prev = world.blue_robots[0];

  // Rejected jumps count as not seeing the robot, so it is held until it expires
  world = step(tracker, {makeBlueRobotFrame(0, 0, 5.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  EXPECT_TRUE(world.blue_robots[0].position.isApprox(prev.position));
  EXPECT_DOUBLE_EQ(world.blue_robots[0].theta, prev.theta);

  // The far measurements keep arriving, but the robot still expires
  sleepPast(params.robot_expiration_time);
  world = step(tracker, {makeBlueRobotFrame(0, 0, 5.0, 0.0, 0.0)});
  EXPECT_FALSE(world.blue_robots[0].visible);
}

TEST(TrackerTests, RobotReacquiredAtJumpedPositionAfterExpiration)
{
  const auto params = makeTimingParams();
  Tracker tracker{params};
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);

  world = step(tracker, {makeBlueRobotFrame(0, 0, 5.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  sleepPast(params.robot_expiration_time);
  world = step(tracker, {makeBlueRobotFrame(0, 0, 5.0, 0.0, 0.0)});
  ASSERT_FALSE(world.blue_robots[0].visible);

  // Once expired, the jumped position is accepted
  world = step(tracker, {makeBlueRobotFrame(0, 0, 5.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  EXPECT_NEAR(world.blue_robots[0].position.x(), 0.8 * 5.0 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, RobotExpiresWhenMeasurementsKeepDisagreeing)
{
  const auto params = makeTimingParams();
  Tracker tracker{params};
  auto world = step(tracker, {makeBlueRobotFrame(0, 5, 1.0, 1.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[5].visible);

  // Disagreeing cameras count as not seeing the robot
  const auto disagreeing_frames = [] {
      return std::vector<MeasurementFrame>{
      makeBlueRobotFrame(0, 5, 1.0, 1.0, 0.0),
      makeBlueRobotFrame(1, 5, 1.5, 1.0, 0.0)};
    };
  world = step(tracker, disagreeing_frames());
  ASSERT_TRUE(world.blue_robots[5].visible);
  sleepPast(params.robot_expiration_time);
  world = step(tracker, disagreeing_frames());
  EXPECT_FALSE(world.blue_robots[5].visible);
}

// ----------------------------------------------------------------------------
// Measurement clearing and estimate reset
// ----------------------------------------------------------------------------

TEST(TrackerTests, ClearAllMeasurementsRemovesAllMeasurements)
{
  Tracker tracker{TrackerParameters{}};
  auto frame = makeFrame(0);
  addBall(frame, 1.0, 0.0);
  addRobot(frame.blue_robots[0], 0, 1.0, 0.0, 0.0);
  addRobot(frame.yellow_robots[15], 0, -1.0, 0.0, 0.0);
  tracker.add_frame(frame);
  tracker.clear_all_measurements();

  const auto world = tracker.calculate_world(kDt);
  EXPECT_FALSE(world.ball.visible);
  expectNoRobotsVisible(world);
}

TEST(TrackerTests, ClearOldMeasurementsRemovesExpiredMeasurements)
{
  Tracker tracker{TrackerParameters{}};
  const auto old_time = Clock::now() - std::chrono::seconds(1);
  auto frame = makeFrame(0, old_time);
  addBall(frame, 1.0, 0.0);
  addRobot(frame.blue_robots[0], 0, 1.0, 0.0, 0.0, old_time);
  addRobot(frame.yellow_robots[15], 0, -1.0, 0.0, 0.0, old_time);
  tracker.add_frame(frame);
  tracker.clear_old_measurements();

  const auto world = tracker.calculate_world(kDt);
  EXPECT_FALSE(world.ball.visible);
  expectNoRobotsVisible(world);
}

TEST(TrackerTests, ClearOldMeasurementsKeepsFreshMeasurements)
{
  Tracker tracker{TrackerParameters{}};
  const auto old_time = Clock::now() - std::chrono::seconds(1);
  auto old_frame = makeFrame(0, old_time);
  addBall(old_frame, 3.0, 0.0);
  addRobot(old_frame.blue_robots[0], 0, 3.0, 0.0, 0.0, old_time);
  auto fresh_frame = makeFrame(1);
  addBall(fresh_frame, 1.0, 0.0);
  addRobot(fresh_frame.blue_robots[0], 1, 1.0, 0.0, 0.0);
  tracker.add_frame(old_frame);
  tracker.add_frame(fresh_frame);
  tracker.clear_old_measurements();

  // Only the fresh measurements remain, so nothing is averaged with the old ones
  const auto world = tracker.calculate_world(kDt);
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8, kTol);
  ASSERT_TRUE(world.blue_robots[0].visible);
  EXPECT_NEAR(world.blue_robots[0].position.x(), 0.8, kTol);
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

TEST(TrackerTests, ResetEstimateClearsEstimate)
{
  Tracker tracker{TrackerParameters{}};
  auto frame = makeFrame(0);
  addBall(frame, 1.0, 0.0);
  addRobot(frame.blue_robots[0], 0, 1.0, 0.0, 1.0);
  addRobot(frame.yellow_robots[15], 0, -1.0, 0.0, 1.0);
  auto world = step(tracker, {frame});
  ASSERT_TRUE(world.ball.visible);
  ASSERT_TRUE(world.blue_robots[0].visible);
  ASSERT_TRUE(world.yellow_robots[15].visible);

  // Mirrors the node's response to a team side change
  tracker.clear_all_measurements();
  tracker.reset_estimate();
  world = tracker.calculate_world(kDt);
  EXPECT_FALSE(world.ball.visible);
  EXPECT_TRUE(world.ball.position.isZero());
  EXPECT_TRUE(world.ball.velocity.isZero());
  expectNoRobotsVisible(world);
  EXPECT_TRUE(world.blue_robots[0].position.isZero());
  EXPECT_DOUBLE_EQ(world.blue_robots[0].theta, 0.0);
  EXPECT_TRUE(world.yellow_robots[15].position.isZero());
}

TEST(TrackerTests, FarMeasurementsAcceptedAfterResetEstimate)
{
  Tracker tracker{TrackerParameters{}};
  auto frame = makeFrame(0);
  addBall(frame, 1.0, 0.0);
  addRobot(frame.blue_robots[0], 0, 1.0, 0.0, 0.0);
  auto world = step(tracker, {frame});
  ASSERT_TRUE(world.ball.visible);
  ASSERT_TRUE(world.blue_robots[0].visible);

  tracker.clear_all_measurements();
  tracker.reset_estimate();

  // Mirrored positions, far beyond the distance thresholds from the old estimates
  auto mirrored_frame = makeFrame(0);
  addBall(mirrored_frame, -5.0, 0.0);
  addRobot(mirrored_frame.blue_robots[0], 0, -5.0, 0.0, 0.0);
  world = step(tracker, {mirrored_frame});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), -4.0, kTol);
  ASSERT_TRUE(world.blue_robots[0].visible);
  EXPECT_NEAR(world.blue_robots[0].position.x(), -4.0, kTol);
}
