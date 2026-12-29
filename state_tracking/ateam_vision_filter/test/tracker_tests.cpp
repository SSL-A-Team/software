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
using ateam_vision_filter::CameraModel;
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

// Every test camera is 1000x800 px. Unless a test says otherwise, detections sit at the
// image center, so measurements from different cameras get equal weights.
constexpr int kImageWidth = 1000;
constexpr int kImageHeight = 800;
const Eigen::Vector2d kCenterPixel{kImageWidth / 2, kImageHeight / 2};
constexpr uint32_t kNumCameras = 4;

Tracker makeTracker(const TrackerParameters & params = TrackerParameters{})
{
  Tracker tracker{params};
  for (uint32_t id = 0; id < kNumCameras; ++id) {
    tracker.set_camera_model(id, CameraModel{.image_width = kImageWidth,
        .image_height = kImageHeight});
  }
  return tracker;
}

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
    BallMeasurement{frame.record_time, frame.camera_id, 0.0, Eigen::Vector2d{x, y},
      kCenterPixel});
}

void addRobot(
  std::vector<RobotMeasurement> & robot_measurements, uint32_t camera_id, double x,
  double y, double theta, Clock::time_point record_time = Clock::now())
{
  robot_measurements.push_back(
    RobotMeasurement{record_time, camera_id, 0.0, Eigen::Vector2d{x, y}, theta,
      kCenterPixel});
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
  auto tracker = makeTracker();
  const auto world = tracker.calculate_world(kDt);
  EXPECT_FALSE(world.ball.visible);
}

TEST(TrackerTests, BallVisibleAfterSingleMeasurement)
{
  auto tracker = makeTracker();
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 2.0)});
  ASSERT_TRUE(world.ball.visible);
  // Estimate starts at zero, alpha = 0.8
  EXPECT_NEAR(world.ball.position.x(), 0.8, kTol);
  EXPECT_NEAR(world.ball.position.y(), 1.6, kTol);
}

TEST(TrackerTests, BallFarMeasurementAcceptedWhenNotVisible)
{
  auto tracker = makeTracker();
  // 5m from the zero estimate is beyond the 1m threshold, but the ball is not yet visible
  const auto world = step(tracker, {makeBallFrame(0, 5.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 4.0, kTol);
  EXPECT_NEAR(world.ball.position.y(), 0.0, kTol);
}

TEST(TrackerTests, BallVelocityAndAccelerationEstimated)
{
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0), makeBallFrame(1, 3.0, 2.0)});
  ASSERT_TRUE(world.ball.visible);
  // Mean is (2, 1)
  EXPECT_NEAR(world.ball.position.x(), 1.6, kTol);
  EXPECT_NEAR(world.ball.position.y(), 0.8, kTol);
}

TEST(TrackerTests, BallFrameReplacesMeasurementsFromSameCamera)
{
  auto tracker = makeTracker();
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0), makeBallFrame(0, 3.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  // Only the second measurement should be used
  EXPECT_NEAR(world.ball.position.x(), 2.4, kTol);
}

TEST(TrackerTests, BallEmptyFrameRemovesMeasurementsFromSameCamera)
{
  auto tracker = makeTracker();
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0), makeFrame(0)});
  EXPECT_FALSE(world.ball.visible);
}

TEST(TrackerTests, BallEmptyFrameKeepsMeasurementsFromOtherCameras)
{
  auto tracker = makeTracker();
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0), makeFrame(1)});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8, kTol);
}

TEST(TrackerTests, BallMeasurementBeyondThresholdRejectedWhenVisible)
{
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);

  // 0.9m from the estimate at 0.8
  world = step(tracker, {makeBallFrame(0, 1.7, 0.0)});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 1.7 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, BallMeasurementReusedUntilMeasurementExpires)
{
  auto tracker = makeTracker();
  auto world = step(tracker, {makeBallFrame(0, 1.0, 0.0)});
  ASSERT_TRUE(world.ball.visible);

  // No new frames, but the measurement has not expired yet
  world = step(tracker, {});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 1.0 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, BallMeasurementsFromCamerasInDifferentCyclesAveraged)
{
  auto tracker = makeTracker();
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
  auto tracker = makeTracker(params);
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
  auto tracker = makeTracker(params);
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
  auto tracker = makeTracker(params);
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
  auto tracker = makeTracker();
  const auto world = tracker.calculate_world(kDt);
  expectNoRobotsVisible(world);
}

TEST(TrackerTests, BlueRobotVisibleAfterSingleMeasurement)
{
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
  // 0.5m apart, beyond the duplicate threshold
  const auto world = step(tracker, {
    makeBlueRobotFrame(0, 5, 1.0, 1.0, 0.0),
    makeBlueRobotFrame(1, 5, 1.5, 1.0, 0.0)});
  EXPECT_FALSE(world.blue_robots[5].visible);
}

TEST(TrackerTests, RobotFrameReplacesMeasurementsFromSameCamera)
{
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
  auto world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);

  // 0.9m from the estimate at 0.8
  world = step(tracker, {makeBlueRobotFrame(0, 0, 1.7, 0.0, 0.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  EXPECT_NEAR(world.blue_robots[0].position.x(), 0.8 * 1.7 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, RobotMeasurementReusedUntilMeasurementExpires)
{
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker(params);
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
  auto tracker = makeTracker(params);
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
  auto tracker = makeTracker(params);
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
  auto tracker = makeTracker(params);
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
  auto tracker = makeTracker(params);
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
  auto tracker = makeTracker(params);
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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
  auto tracker = makeTracker();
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

// ----------------------------------------------------------------------------
// Weighted multi-camera blending
//
// The tracker weights each measurement by how deep its pixel position is inside the
// detecting camera's image (CameraModel::weight) and blends sum(w_i * p_i) / sum(w_i).
// Theta uses the weighted circular mean. A detection at pixel (dx, 400) in a 1000x800
// image is dx pixels from the nearest side edge, so weights scale with dx. If every
// weight is zero, measurements fall back to an unweighted average.
// ----------------------------------------------------------------------------

namespace
{

Eigen::Vector2d pixelAtEdgeDistance(int dx)
{
  return Eigen::Vector2d{dx, kImageHeight / 2};
}

MeasurementFrame makeBlueRobotFrameAtPixel(
  uint32_t camera_id, std::size_t robot_id, double x, double y, double theta,
  const Eigen::Vector2d & pixel, Clock::time_point record_time = Clock::now())
{
  auto frame = makeFrame(camera_id, record_time);
  frame.blue_robots[robot_id].push_back(
    RobotMeasurement{record_time, camera_id, 0.0, Eigen::Vector2d{x, y}, theta, pixel});
  return frame;
}

MeasurementFrame makeBallFrameAtPixel(
  uint32_t camera_id, double x, double y, const Eigen::Vector2d & pixel,
  Clock::time_point record_time = Clock::now())
{
  auto frame = makeFrame(camera_id, record_time);
  frame.ball.push_back(
    BallMeasurement{record_time, camera_id, 0.0, Eigen::Vector2d{x, y}, pixel});
  return frame;
}

double weightedMeanAngle(const std::vector<std::pair<double, double>> & angles_and_weights)
{
  double s = 0.0;
  double c = 0.0;
  for (const auto & [angle, weight] : angles_and_weights) {
    s += weight * std::sin(angle);
    c += weight * std::cos(angle);
  }
  return std::atan2(s, c);
}

}  // namespace

TEST(TrackerTests, RobotTwoCameraMeasurementsBlendedByWeight)
{
  auto tracker = makeTracker();
  // Weights 3:1
  const auto world = step(tracker, {
    makeBlueRobotFrameAtPixel(0, 5, 1.0, 1.0, 0.2, pixelAtEdgeDistance(300)),
    makeBlueRobotFrameAtPixel(1, 5, 1.2, 1.0, 0.4, pixelAtEdgeDistance(100))});
  const auto & robot = world.blue_robots[5];
  ASSERT_TRUE(robot.visible);
  // x = (3 * 1.0 + 1 * 1.2) / 4 = 1.05
  EXPECT_NEAR(robot.position.x(), 0.8 * 1.05, kTol);
  EXPECT_NEAR(robot.position.y(), 0.8 * 1.0, kTol);
  EXPECT_NEAR(robot.theta, 0.8 * weightedMeanAngle({{0.2, 3.0}, {0.4, 1.0}}), kTol);
}

TEST(TrackerTests, RobotMeasurementAtImageEdgeDoesNotContribute)
{
  auto tracker = makeTracker();
  const auto world = step(tracker, {
    makeBlueRobotFrameAtPixel(0, 5, 1.0, 1.0, 0.2, pixelAtEdgeDistance(0)),
    makeBlueRobotFrameAtPixel(1, 5, 1.2, 1.0, 0.4, pixelAtEdgeDistance(200))});
  const auto & robot = world.blue_robots[5];
  ASSERT_TRUE(robot.visible);
  EXPECT_NEAR(robot.position.x(), 0.8 * 1.2, kTol);
  EXPECT_NEAR(robot.position.y(), 0.8 * 1.0, kTol);
  EXPECT_NEAR(robot.theta, 0.8 * 0.4, kTol);
}

TEST(TrackerTests, RobotAllMeasurementsAtImageEdgesFallBackToPlainAverage)
{
  auto tracker = makeTracker();
  const auto world = step(tracker, {
    makeBlueRobotFrameAtPixel(0, 5, 1.0, 1.0, 0.2, pixelAtEdgeDistance(0)),
    makeBlueRobotFrameAtPixel(1, 5, 1.2, 1.0, 0.4, pixelAtEdgeDistance(0))});
  const auto & robot = world.blue_robots[5];
  ASSERT_TRUE(robot.visible);
  EXPECT_NEAR(robot.position.x(), 0.8 * 1.1, kTol);
  EXPECT_NEAR(robot.position.y(), 0.8 * 1.0, kTol);
  EXPECT_NEAR(robot.theta, 0.8 * 0.3, kTol);
}

TEST(TrackerTests, RobotFourCameraMeasurementsBlendedByWeight)
{
  auto tracker = makeTracker();
  // 2x2 grid, robot in the region all four cameras see. Weights 1:2:3:4.
  const auto world = step(tracker, {
    makeBlueRobotFrameAtPixel(0, 7, 1.0, 1.0, 0.0, pixelAtEdgeDistance(100)),
    makeBlueRobotFrameAtPixel(1, 7, 1.1, 1.0, 0.1, pixelAtEdgeDistance(200)),
    makeBlueRobotFrameAtPixel(2, 7, 1.0, 1.1, 0.2, pixelAtEdgeDistance(300)),
    makeBlueRobotFrameAtPixel(3, 7, 1.1, 1.1, 0.3, pixelAtEdgeDistance(400))});
  const auto & robot = world.blue_robots[7];
  ASSERT_TRUE(robot.visible);
  // x = (1.0 + 2.2 + 3.0 + 4.4) / 10 = 1.06
  // y = (1.0 + 2.0 + 3.3 + 4.4) / 10 = 1.07
  EXPECT_NEAR(robot.position.x(), 0.8 * 1.06, kTol);
  EXPECT_NEAR(robot.position.y(), 0.8 * 1.07, kTol);
  EXPECT_NEAR(robot.theta,
    0.8 * weightedMeanAngle({{0.0, 1.0}, {0.1, 2.0}, {0.2, 3.0}, {0.3, 4.0}}), kTol);
}

TEST(TrackerTests, RobotWeightedMeasurementsFromDifferentCyclesBlended)
{
  auto tracker = makeTracker();
  auto world = step(tracker, {
    makeBlueRobotFrameAtPixel(0, 2, 1.0, 0.0, 0.0, pixelAtEdgeDistance(100))});
  ASSERT_TRUE(world.blue_robots[2].visible);

  // Camera 0's measurement is still fresh and keeps its weight. Weights 1:3.
  world = step(tracker, {
    makeBlueRobotFrameAtPixel(1, 2, 1.1, 0.0, 0.0, pixelAtEdgeDistance(300))});
  ASSERT_TRUE(world.blue_robots[2].visible);
  // x = (1 * 1.0 + 3 * 1.1) / 4 = 1.075
  EXPECT_NEAR(world.blue_robots[2].position.x(), 0.8 * 1.075 + 0.2 * 0.8, kTol);
}

TEST(TrackerTests, RobotWeightsUseEachCamerasOwnImageSize)
{
  auto tracker = makeTracker();
  tracker.set_camera_model(9, CameraModel{.image_width = 2000, .image_height = 800});
  // Pixel x = 900 is 100 px from the edge of a 1000 px image but 900 px from the edge
  // of a 2000 px image. Weights 1:9.
  const auto world = step(tracker, {
    makeBlueRobotFrameAtPixel(0, 3, 1.0, 0.0, 0.0, pixelAtEdgeDistance(900)),
    makeBlueRobotFrameAtPixel(9, 3, 1.1, 0.0, 0.0, pixelAtEdgeDistance(900))});
  ASSERT_TRUE(world.blue_robots[3].visible);
  // x = (1 * 1.0 + 9 * 1.1) / 10 = 1.09
  EXPECT_NEAR(world.blue_robots[3].position.x(), 0.8 * 1.09, kTol);
}

TEST(TrackerTests, BallTwoCameraMeasurementsBlendedByWeight)
{
  auto tracker = makeTracker();
  // Weights 3:1
  const auto world = step(tracker, {
    makeBallFrameAtPixel(0, 1.0, 1.0, pixelAtEdgeDistance(300)),
    makeBallFrameAtPixel(1, 1.2, 1.0, pixelAtEdgeDistance(100))});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 1.05, kTol);
  EXPECT_NEAR(world.ball.position.y(), 0.8 * 1.0, kTol);
}

TEST(TrackerTests, BallMeasurementAtImageEdgeDoesNotContribute)
{
  auto tracker = makeTracker();
  const auto world = step(tracker, {
    makeBallFrameAtPixel(0, 1.0, 1.0, pixelAtEdgeDistance(0)),
    makeBallFrameAtPixel(1, 1.2, 1.0, pixelAtEdgeDistance(200))});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 1.2, kTol);
}

// ----------------------------------------------------------------------------
// Before calibration arrives
//
// Geometry packets arrive less often than detections, and some sources may never send
// one. Until a camera's model is known, its measurements are still used, with weight 0
// (so they fall back to the unweighted average).
// ----------------------------------------------------------------------------

TEST(TrackerTests, RobotTrackedBeforeCameraModelReceived)
{
  Tracker tracker{TrackerParameters{}};
  const auto world = step(tracker, {
    makeBlueRobotFrame(0, 5, 1.0, 1.0, 0.2),
    makeBlueRobotFrame(1, 5, 1.2, 1.0, 0.4)});
  const auto & robot = world.blue_robots[5];
  ASSERT_TRUE(robot.visible);
  EXPECT_NEAR(robot.position.x(), 0.8 * 1.1, kTol);
  EXPECT_NEAR(robot.theta, 0.8 * 0.3, kTol);
}

TEST(TrackerTests, BallTrackedBeforeCameraModelReceived)
{
  Tracker tracker{TrackerParameters{}};
  const auto world = step(tracker, {makeBallFrame(0, 1.0, 2.0), makeBallFrame(1, 1.2, 2.0)});
  ASSERT_TRUE(world.ball.visible);
  EXPECT_NEAR(world.ball.position.x(), 0.8 * 1.1, kTol);
  EXPECT_NEAR(world.ball.position.y(), 0.8 * 2.0, kTol);
}

// ----------------------------------------------------------------------------
// Angle wrap-around
//
// Theta is kept in [-pi, pi]. Filtering, omega and averaging must all treat angles on
// either side of +/-pi as close together, not ~2*pi apart.
// ----------------------------------------------------------------------------

namespace
{

// Run enough steps of a single stationary measurement that the estimate converges on it,
// with velocities ~0.
World convergeBlueRobot(Tracker & tracker, std::size_t robot_id, double theta)
{
  World world;
  for (int i = 0; i < 50; ++i) {
    world = step(tracker, {makeBlueRobotFrame(0, robot_id, 1.0, 0.0, theta)});
  }
  return world;
}

void expectAngleNear(double actual, double expected, double tol)
{
  EXPECT_NEAR(angles::shortest_angular_distance(actual, expected), 0.0, tol)
    << "actual = " << actual << ", expected = " << expected;
  EXPECT_GE(actual, -M_PI - 1e-12);
  EXPECT_LE(actual, M_PI + 1e-12);
}

}  // namespace

TEST(TrackerTests, RobotThetaFilteredAcrossWrapAround)
{
  auto tracker = makeTracker();
  auto world = convergeBlueRobot(tracker, 0, 3.0);
  ASSERT_TRUE(world.blue_robots[0].visible);
  const double prev = world.blue_robots[0].theta;

  // -3.0 is 2*pi - 6 ~= 0.283 rad counter-clockwise of 3.0, across the wrap
  world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, -3.0)});
  ASSERT_TRUE(world.blue_robots[0].visible);
  const double expected = prev + 0.8 * (2.0 * M_PI - 6.0);
  expectAngleNear(world.blue_robots[0].theta, expected, 1e-9);
}

TEST(TrackerTests, RobotOmegaAndAlphaSmallAcrossWrapAround)
{
  auto tracker = makeTracker();
  auto world = convergeBlueRobot(tracker, 0, 3.0);
  ASSERT_TRUE(world.blue_robots[0].visible);
  const auto prev = world.blue_robots[0];

  world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, -3.0)});
  const auto & robot = world.blue_robots[0];
  ASSERT_TRUE(robot.visible);
  // The robot turned ~0.283 rad counter-clockwise, not ~6 rad clockwise
  const double new_omega = angles::shortest_angular_distance(prev.theta, -3.0) / kDt;
  const double new_alpha = (new_omega - prev.omega) / kDt;
  EXPECT_GT(new_omega, 0.0);
  EXPECT_NEAR(robot.omega, 0.8 * new_omega + 0.2 * prev.omega, 1e-9);
  EXPECT_NEAR(robot.alpha, 0.8 * new_alpha + 0.2 * prev.alpha, 1e-9);
}

TEST(TrackerTests, RobotSteadyRotationThroughWrapAroundHasNoOmegaSpike)
{
  auto tracker = makeTracker();
  // Turn counter-clockwise at 1 rad/s (0.1 rad per 0.1s step), starting at 2.0 rad and
  // crossing +pi -> -pi partway through
  World world = convergeBlueRobot(tracker, 0, 2.0);
  double measured = 2.0;
  for (int i = 1; i <= 40; ++i) {
    measured = angles::normalize_angle(measured + 0.1);
    world = step(tracker, {makeBlueRobotFrame(0, 0, 1.0, 0.0, measured)});
    const auto & robot = world.blue_robots[0];
    ASSERT_TRUE(robot.visible) << "step " << i;
    EXPECT_GE(robot.theta, -M_PI - 1e-12) << "step " << i;
    EXPECT_LE(robot.theta, M_PI + 1e-12) << "step " << i;
    if (i > 10) {
      // Settled: omega tracks the true rate (the filter's lag adds a constant offset)
      EXPECT_GT(robot.omega, 0.5) << "step " << i;
      EXPECT_LT(robot.omega, 2.0) << "step " << i;
      EXPECT_LT(std::abs(robot.alpha), 5.0) << "step " << i;
    }
  }
  // Ended well past the wrap
  EXPECT_LT(measured, 0.0);
}

TEST(TrackerTests, RobotThetaAveragedAcrossWrapAroundBetweenCameras)
{
  auto tracker = makeTracker();
  auto world = convergeBlueRobot(tracker, 4, 3.1);
  ASSERT_TRUE(world.blue_robots[4].visible);
  const double prev = world.blue_robots[4].theta;

  // Equal weights. The mean of pi - 0.1 and -pi + 0.1 is pi, not 0.
  world = step(tracker, {
    makeBlueRobotFrame(0, 4, 1.0, 0.0, M_PI - 0.1),
    makeBlueRobotFrame(1, 4, 1.0, 0.0, -M_PI + 0.1)});
  ASSERT_TRUE(world.blue_robots[4].visible);
  const double expected = prev + 0.8 * angles::shortest_angular_distance(prev, M_PI);
  expectAngleNear(world.blue_robots[4].theta, expected, 1e-9);
}

TEST(TrackerTests, RobotThetaWeightedAcrossWrapAroundBetweenCameras)
{
  auto tracker = makeTracker();
  auto world = convergeBlueRobot(tracker, 4, 3.1);
  ASSERT_TRUE(world.blue_robots[4].visible);
  const double prev = world.blue_robots[4].theta;

  // Weights 3:1
  world = step(tracker, {
    makeBlueRobotFrameAtPixel(0, 4, 1.0, 0.0, M_PI - 0.1, pixelAtEdgeDistance(300)),
    makeBlueRobotFrameAtPixel(1, 4, 1.0, 0.0, -M_PI + 0.1, pixelAtEdgeDistance(100))});
  ASSERT_TRUE(world.blue_robots[4].visible);
  const double mean = weightedMeanAngle({{M_PI - 0.1, 3.0}, {-M_PI + 0.1, 1.0}});
  // Closer to camera 0's reading, on the near side of pi
  EXPECT_GT(mean, M_PI - 0.1);
  const double expected = prev + 0.8 * angles::shortest_angular_distance(prev, mean);
  expectAngleNear(world.blue_robots[4].theta, expected, 1e-9);
}
