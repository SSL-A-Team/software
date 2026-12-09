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


#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <mutex>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <ateam_radio_msgs/msg/connection_status.hpp>
#include <ateam_radio_msgs/msg/basic_telemetry.hpp>
#include <ateam_radio_msgs/msg/extended_telemetry.hpp>
#include <ateam_radio_msgs/msg/error_telemetry.hpp>
#include <ateam_radio_msgs/srv/get_firmware_parameter.hpp>
#include <ateam_radio_msgs/srv/set_firmware_parameter.hpp>
#include <ateam_radio_msgs/srv/send_robot_power_request.hpp>
#include <ateam_radio_msgs/conversion.hpp>
#include <ateam_radio_msgs/version.hpp>
#include <ateam_msgs/msg/robot_motion_command.hpp>
#include <ateam_msgs/msg/joystick_control_status.hpp>
#include <ssl_league_msgs/msg/vision_wrapper.hpp>
#include <ateam_common/indexed_topic_helpers.hpp>
#include <ateam_common/multicast_receiver.hpp>
#include <ateam_common/bi_directional_udp.hpp>
#include <ateam_common/game_controller_listener.hpp>
#include <ateam_common/topic_names.hpp>

#include "rnp_packet_helpers.hpp"
#include "ip_address_helpers.hpp"
#include "nan_helpers.hpp"
#include "firmware_parameter_server.hpp"

// TODO(barulicm) add warning if we see another instance of this running via multicast

using namespace std::string_literals;

namespace ateam_radio_bridge
{

enum class ConnectionState
{
  Disconnected,
  Connecting,
  Connected,
  ReadyToClose
};

class RadioBridgeNode : public rclcpp::Node
{
public:
  RadioBridgeNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("radio_bridge", options),
    sustain_timeout_threshold_(declare_parameter("sustain_timeout_ms", 500)),
    connect_timeout_threshold_(declare_parameter("connect_timeout_ms", 750)),
    command_timeout_threshold_(declare_parameter("command_timeout_ms", 100)),
    last_side_change_timestamp_(std::chrono::steady_clock::now()),
    game_controller_listener_(*this,
      std::bind_front(&RadioBridgeNode::TeamColorChangeCallback, this),
      std::bind_front(&RadioBridgeNode::TeamSideChangeCallback, this)
    ),
    discovery_receiver_(declare_parameter<std::string>("discovery_address", "224.4.20.69"),
      declare_parameter<uint16_t>("discovery_port", 42069),
      std::bind(&RadioBridgeNode::DiscoveryMessageCallback, this, std::placeholders::_1,
      std::placeholders::_2, std::placeholders::_3, std::placeholders::_4),
      declare_parameter<std::string>("net_interface_address", "")),
    firmware_parameter_server_(*this, connections_)
  {
    declare_parameter<bool>("use_hello_source_port", false);
    camera_switch_timeout_ns_ =
      declare_parameter<int64_t>("vision_camera_switch_timeout_ms", 100) * 1'000'000;
    std::fill(shutdown_requested_.begin(), shutdown_requested_.end(), false);
    std::fill(reboot_requested_.begin(), reboot_requested_.end(), false);
    std::fill(connection_states_.begin(), connection_states_.end(), ConnectionState::Disconnected);

    declare_parameters<bool>("controls_enabled", {
        {"wheel_vel", true}
    });

    joy_status_sub_ = create_subscription<ateam_msgs::msg::JoystickControlStatus>(
      std::string(Topics::kJoystickControlStatus),
      rclcpp::QoS(1).transient_local(),
      std::bind(&RadioBridgeNode::JoyStatusCallback, this, std::placeholders::_1));

    ateam_common::indexed_topic_helpers::create_indexed_subscribers<ateam_msgs::msg::RobotMotionCommand>(
      motion_command_subscriptions_,
      "~/robot_motion_commands/robot",
      rclcpp::SystemDefaultsQoS(),
      &RadioBridgeNode::MotionCommandCallback,
      this);

    ateam_common::indexed_topic_helpers::create_indexed_publishers<ateam_radio_msgs::msg::ConnectionStatus>(
      connection_publishers_,
      "~/robot_feedback/connection/robot",
      rclcpp::SystemDefaultsQoS(),
      this);

    ateam_common::indexed_topic_helpers::create_indexed_publishers<ateam_radio_msgs::msg::BasicTelemetry>(
      feedback_publishers_,
      "~/robot_feedback/basic/robot",
      rclcpp::SystemDefaultsQoS(),
      this);

    ateam_common::indexed_topic_helpers::create_indexed_publishers<ateam_radio_msgs::msg::ExtendedTelemetry>(
      motion_feedback_publishers_,
      "~/robot_feedback/extended/robot",
      rclcpp::SystemDefaultsQoS(),
      this);

    ateam_common::indexed_topic_helpers::create_indexed_publishers<ateam_radio_msgs::msg::ErrorTelemetry>(
      error_feedback_publishers_,
      "~/robot_feedback/error/robot",
      rclcpp::SystemDefaultsQoS(),
      this);

    power_request_service_ = create_service<ateam_radio_msgs::srv::SendRobotPowerRequest>(
      "~/send_power_request",
      std::bind(&RadioBridgeNode::SendPowerRequestCallback, this, std::placeholders::_1,
        std::placeholders::_2));

    connection_check_timer_ =
      create_wall_timer(
      std::chrono::duration<double>(
        1.0 /
        declare_parameter<double>("connection_check_frequency", 10.0)),
      std::bind(&RadioBridgeNode::ConnectionCheckCallback, this));

    command_send_timer_ =
      create_wall_timer(
      std::chrono::duration<double>(1.0 / declare_parameter<double>("command_frequency", 60.0)),
      std::bind(&RadioBridgeNode::SendCommandsCallback, this));

    SetupVisionSubscribers(game_controller_listener_.GetTeamColor());

    RCLCPP_INFO(get_logger(), "Radio bridge node ready.");
  }

private:
  // Incoming timeouts
  const std::chrono::milliseconds sustain_timeout_threshold_;
  const std::chrono::milliseconds connect_timeout_threshold_;
  // Outgoing timeouts
  const std::chrono::milliseconds command_timeout_threshold_;

  std::mutex mutex_;
  std::array<ateam_msgs::msg::RobotMotionCommand, 16> motion_commands_;
  std::array<std::chrono::steady_clock::time_point, 16> motion_command_timestamps_;

  // Raw (unfiltered) vision measurement for a single robot, in our team's
  // coordinate convention. Forwarded straight to the robot along with the
  // absolute time-of-capture so the robot can do its own filtering.
  struct RawVisionMeasurement
  {
    bool valid = false;
    bool sent = false;  // true once this exact measurement has been forwarded to the robot
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    int64_t capture_time_ns = 0;  // absolute, nanoseconds since Unix epoch
    uint32_t camera_id = 0;  // camera currently selected for this robot
  };
  std::array<RawVisionMeasurement, 16> vision_states_;
  // How long the selected camera must have lost a robot before switching cameras
  int64_t camera_switch_timeout_ns_;
  std::array<bool, 16> shutdown_requested_;
  std::array<bool, 16> reboot_requested_;
  std::chrono::steady_clock::time_point last_side_change_timestamp_;
  ateam_msgs::msg::JoystickControlStatus joy_status_;

  ateam_common::GameControllerListener game_controller_listener_;
  rclcpp::Subscription<ateam_msgs::msg::JoystickControlStatus>::SharedPtr joy_status_sub_;
  std::array<rclcpp::Subscription<ateam_msgs::msg::RobotMotionCommand>::SharedPtr,
    16> motion_command_subscriptions_;
  rclcpp::Subscription<ssl_league_msgs::msg::VisionWrapper>::SharedPtr vision_messages_subscription_;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::ConnectionStatus>::SharedPtr,
    16> connection_publishers_;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::BasicTelemetry>::SharedPtr,
    16> feedback_publishers_;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::ExtendedTelemetry>::SharedPtr,
    16> motion_feedback_publishers_;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::ErrorTelemetry>::SharedPtr,
    16> error_feedback_publishers_;
  ateam_common::MulticastReceiver discovery_receiver_;
  FirmwareParameterServer firmware_parameter_server_;
  rclcpp::Service<ateam_radio_msgs::srv::SendRobotPowerRequest>::SharedPtr power_request_service_;
  std::array<std::unique_ptr<ateam_common::BiDirectionalUDP>, 16> connections_;
  std::array<std::chrono::steady_clock::time_point, 16> last_heartbeat_timestamps_;
  std::array<ConnectionState, 16> connection_states_;
  rclcpp::TimerBase::SharedPtr connection_check_timer_;
  rclcpp::TimerBase::SharedPtr command_send_timer_;

  void MotionCommandCallback(
    const ateam_msgs::msg::RobotMotionCommand::SharedPtr command_msg,
    int robot_id)
  {
    const std::lock_guard lock(mutex_);
    motion_commands_[robot_id] = *command_msg;
    auto & command = motion_commands_[robot_id];
    REPLACE_NAN_WITH_ZERO(command);
    motion_command_timestamps_[robot_id] = std::chrono::steady_clock::now();
  }

  void VisionMessagesCallback(const ssl_league_msgs::msg::VisionWrapper::SharedPtr vision_msg)
  {
    const auto team_color = game_controller_listener_.GetTeamColor();
    if (team_color == ateam_common::TeamColor::Unknown) {
      // Without a known team color we can't tell which detections are our robots.
      return;
    }
    const auto team_side = game_controller_listener_.GetTeamSide();

    const std::lock_guard lock(mutex_);

    // Each robot is streamed from a single camera so the robot never gets interleaved
    // measurements from cameras with different calibration errors and latencies. Stay on
    // the selected camera until it hasn't seen the robot for camera_switch_timeout_ns_,
    // then switch to whichever camera sees it next.
    for (const auto & detection : vision_msg->detection) {
      const auto & robots = (team_color == ateam_common::TeamColor::Blue) ?
        detection.robots_blue : detection.robots_yellow;
      const int64_t capture_time_ns = rclcpp::Time(detection.t_capture).nanoseconds();

      for (const auto & robot : robots) {
        if (robot.robot_id >= vision_states_.size()) {
          continue;
        }

        double x = robot.pose.position.x;
        double y = robot.pose.position.y;
        double theta = GetYaw(robot.pose);

        // Match the vision filter's convention: when we play on the positive
        // half, rotate measurements 180 degrees into our coordinate frame.
        if (team_side == ateam_common::TeamSide::PositiveHalf) {
          x *= -1.0;
          y *= -1.0;
          theta = std::atan2(std::sin(theta + M_PI), std::cos(theta + M_PI));
        }

        if (std::isnan(x) || std::isnan(y) || std::isnan(theta)) {
          continue;
        }

        auto & vision_state = vision_states_[robot.robot_id];
        const bool selected_camera_lost = capture_time_ns - vision_state.capture_time_ns >
          camera_switch_timeout_ns_;
        if (vision_state.valid && detection.camera_id != vision_state.camera_id &&
          !selected_camera_lost)
        {
          continue;
        }
        vision_state.valid = true;
        vision_state.sent = false;
        vision_state.x = x;
        vision_state.y = y;
        vision_state.theta = theta;
        vision_state.capture_time_ns = capture_time_ns;
        vision_state.camera_id = detection.camera_id;
      }
    }
  }

  void JoyStatusCallback(const ateam_msgs::msg::JoystickControlStatus::SharedPtr msg)
  {
    joy_status_ = *msg;
  }

  void CloseConnection(const std::size_t & connection_index, bool send_goodbye = true)
  {
    std::unique_ptr<ateam_common::BiDirectionalUDP> connection;
    {
      std::lock_guard lock(mutex_);
      connections_.at(connection_index).swap(connection);
      connection_states_[connection_index] = ConnectionState::Disconnected;
    }
    if(!connection) {
      // Connection already closed
      // lock released by destructor
      return;
    }
    RCLCPP_INFO(
      get_logger(), "Closing connection to robot %ld (%s:%d)", connection_index,
      connection->GetRemoteIPAddress().c_str(), connection->GetRemotePort());
    if (send_goodbye) {
      const auto packet = CreateEmptyPacket(CC_GOODBYE);
      connection->send(
        reinterpret_cast<const uint8_t *>(&packet),
        GetPacketSize(packet.header.command_code));
      // Give some time for the message to actually send before closing the connection
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }

  /**
   * Close any connections whose last heartbeat time is too old.
   * Send 'not connected' messages for appropriate robots.
   */
  void ConnectionCheckCallback()
  {
    for (auto i = 0ul; i < connections_.size(); ++i) {
      std::unique_lock lock(mutex_);
      if (!connections_[i]) {
        ateam_radio_msgs::msg::ConnectionStatus connection_message;
        connection_message.radio_connected = false;
        connection_publishers_[i]->publish(connection_message);
        shutdown_requested_[i] = false;
        reboot_requested_[i] = false;
        connection_states_[i] = ConnectionState::Disconnected;
        continue;
      }
      const auto & last_heartbeat_time = last_heartbeat_timestamps_[i];
      const auto time_since_heartbeat = std::chrono::steady_clock::now() - last_heartbeat_time;
      const auto effective_timeout = connection_states_[i] == ConnectionState::Connected ?
        sustain_timeout_threshold_ : connect_timeout_threshold_;
      if (time_since_heartbeat > effective_timeout) {
        RCLCPP_WARN(get_logger(), "Connection to robot %ld timed out.", i);
        // release lock early so CloseConnection can grab it
        lock.unlock();
        CloseConnection(i);
      }
      if(connection_states_[i] == ConnectionState::ReadyToClose) {
        // release lock early so CloseConnection can grab it
        lock.unlock();
        CloseConnection(i, false);
      }
      // lock released by destructor
    }
  }

  void SendCommandsCallback()
  {
    const std::lock_guard lock(mutex_);
    const auto now = std::chrono::steady_clock::now();
    for (auto id = 0; id < 16; ++id) {
      if (connections_[id] == nullptr) {
        continue;
      }
      if ((now - motion_command_timestamps_[id]) >
        command_timeout_threshold_)
      {
        RCLCPP_WARN(get_logger(), "Robot %d command topic inactive. Sending zeros.", id);
        motion_commands_[id] = ateam_msgs::msg::RobotMotionCommand();
        motion_commands_[id].body_control_mode = ateam_msgs::msg::RobotMotionCommand::BCM_OFF;
        motion_commands_[id].kick_request = ateam_msgs::msg::RobotMotionCommand::KR_DISABLE;
        motion_commands_[id].dribbler_mode = ateam_msgs::msg::RobotMotionCommand::DC_DISABLE;
      }
      BasicControl control_msg{};
      control_msg.request_shutdown = shutdown_requested_[id];
      control_msg.reboot_robot = reboot_requested_[id];

      if(joy_status_.is_active && joy_status_.active_id == id) {
        control_msg.game_state_in_stop = false;
        control_msg.game_state_in_halt = false;
      } else {
        control_msg.game_state_in_stop = game_controller_listener_.GetGameCommand() ==
          ateam_common::GameCommand::Stop;
        control_msg.game_state_in_halt = game_controller_listener_.GetGameCommand() ==
          ateam_common::GameCommand::Halt;
      }

      control_msg.emergency_stop = false;
      control_msg.wheel_vel_control_enabled = get_parameter("controls_enabled.wheel_vel").as_bool();
      control_msg.reset_controller = (last_side_change_timestamp_ + sustain_timeout_threshold_) >= now;
      control_msg.reserved1 = 0;
      FillVisionUpdate(control_msg, id);
      control_msg.kick_request = static_cast<KickRequest>(motion_commands_[id].kick_request);
      control_msg.play_song = 0;
      control_msg.kick_vel = motion_commands_[id].kick_speed;
      control_msg.dribbler_setpoint = motion_commands_[id].dribbler_setpoint;
      control_msg.dribbler_mode = static_cast<DribblerCommand>(motion_commands_[id].dribbler_mode);
      FillBodyControl(control_msg, motion_commands_[id]);

      const auto control_packet = CreatePacket(CC_CONTROL, control_msg);
      connections_[id]->send(
        reinterpret_cast<const uint8_t *>(&control_packet),
        GetPacketSize(control_packet.header.command_code));
    }
  }

  void FillBodyControl(BasicControl & control_msg, const ateam_msgs::msg::RobotMotionCommand & command) {
    switch(command.body_control_mode) {
        case ateam_msgs::msg::RobotMotionCommand::BCM_OFF:
          control_msg.body_control_mode = BCM_OFF;
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_ESTOP_BRAKE:
          control_msg.body_control_mode = BCM_ESTOP_BRAKE;
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_GLOBAL_POSITION:
          control_msg.body_control_mode = BCM_GLOBAL_POSITION;
          control_msg.cmd.global_pos = {
            static_cast<float>(command.pose.x),
            static_cast<float>(command.pose.y),
            static_cast<float>(command.pose.theta),
            static_cast<float>(command.limit_vel_linear),
            static_cast<float>(command.limit_vel_angular),
            static_cast<float>(command.limit_acc_linear),
            static_cast<float>(command.limit_acc_angular)
          };
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_GLOBAL_VELOCITY:
          control_msg.body_control_mode = BCM_GLOBAL_VELOCITY;
          control_msg.cmd.global_vel = {
            static_cast<float>(command.velocity.x),
            static_cast<float>(command.velocity.y),
            static_cast<float>(command.velocity.theta),
            // velocity commands carry acceleration limits
            static_cast<float>(command.limit_acc_linear),
            static_cast<float>(command.limit_acc_angular)
          };
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_LOCAL_VELOCITY:
          control_msg.body_control_mode = BCM_LOCAL_VELOCITY;
          control_msg.cmd.local_vel = {
            static_cast<float>(command.velocity.x),
            static_cast<float>(command.velocity.y),
            static_cast<float>(command.velocity.theta),
            // velocity commands carry acceleration limits
            static_cast<float>(command.limit_acc_linear),
            static_cast<float>(command.limit_acc_angular)
          };
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_GLOBAL_ACCEL:
          control_msg.body_control_mode = BCM_GLOBAL_ACCEL;
          control_msg.cmd.global_acc = {
            static_cast<float>(command.acceleration.x),
            static_cast<float>(command.acceleration.y),
            static_cast<float>(command.acceleration.theta),
          };
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_LOCAL_ACCEL:
          control_msg.body_control_mode = BCM_LOCAL_ACCEL;
          control_msg.cmd.local_acc = {
            static_cast<float>(command.acceleration.x),
            static_cast<float>(command.acceleration.y),
            static_cast<float>(command.acceleration.theta),
          };
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_GLOBAL_ACCEL_OPEN_LOOP:
          control_msg.body_control_mode = BCM_GLOBAL_ACCEL_OPEN_LOOP;
          control_msg.cmd.global_acc_open_loop = {
            static_cast<float>(command.acceleration.x),
            static_cast<float>(command.acceleration.y),
            static_cast<float>(command.acceleration.theta),
          };
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_LOCAL_ACCEL_OPEN_LOOP:
          control_msg.body_control_mode = BCM_LOCAL_ACCEL_OPEN_LOOP;
          control_msg.cmd.local_acc_open_loop = {
            static_cast<float>(command.acceleration.x),
            static_cast<float>(command.acceleration.y),
            static_cast<float>(command.acceleration.theta),
          };
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_HEADING_PIVOT:
          control_msg.body_control_mode = BCM_HEADING_PIVOT;
          control_msg.cmd.heading_pivot = {
            static_cast<float>(command.pivot_global_theta),
            static_cast<float>(command.pivot_max_angular_vel),
            static_cast<float>(command.pivot_max_angular_acc),
            static_cast<float>(command.pivot_orbit_radius),
            static_cast<float>(command.pivot_inset_angle),
            static_cast<PivotDirection>(command.pivot_direction),
            {0, 0, 0}
          };
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_POINT_PIVOT:
          control_msg.body_control_mode = BCM_POINT_PIVOT;
          control_msg.cmd.point_pivot = {
            static_cast<float>(command.pivot_target_x),
            static_cast<float>(command.pivot_target_y),
            static_cast<float>(command.pivot_max_angular_vel),
            static_cast<float>(command.pivot_max_angular_acc),
            static_cast<float>(command.pivot_orbit_radius),
            static_cast<float>(command.pivot_inset_angle),
            static_cast<PivotDirection>(command.pivot_direction),
            {0, 0, 0}
          };
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_HEADING_LINE:
          control_msg.body_control_mode = BCM_HEADING_LINE;
          control_msg.cmd.heading_line = {
            static_cast<float>(command.line_start_x),
            static_cast<float>(command.line_start_y),
            static_cast<float>(command.line_dir_x),
            static_cast<float>(command.line_dir_y),
            static_cast<float>(command.line_velocity),
            static_cast<float>(command.line_global_theta),
            static_cast<float>(command.line_max_vel_colinear),
            static_cast<float>(command.line_max_vel_perp),
            static_cast<float>(command.line_max_vel_angular),
            static_cast<float>(command.line_max_accel_colinear),
            static_cast<float>(command.line_max_accel_perp),
            static_cast<float>(command.line_max_accel_angular),
            static_cast<float>(command.line_colinear_start_thresh)
          };
          break;
        case ateam_msgs::msg::RobotMotionCommand::BCM_POINT_LINE:
          control_msg.body_control_mode = BCM_POINT_LINE;
          control_msg.cmd.point_line = {
            static_cast<float>(command.line_start_x),
            static_cast<float>(command.line_start_y),
            static_cast<float>(command.line_dir_x),
            static_cast<float>(command.line_dir_y),
            static_cast<float>(command.line_velocity),
            static_cast<float>(command.line_target_x),
            static_cast<float>(command.line_target_y),
            static_cast<float>(command.line_max_vel_colinear),
            static_cast<float>(command.line_max_vel_perp),
            static_cast<float>(command.line_max_vel_angular),
            static_cast<float>(command.line_max_accel_colinear),
            static_cast<float>(command.line_max_accel_perp),
            static_cast<float>(command.line_max_accel_angular),
            static_cast<float>(command.line_colinear_start_thresh)
          };
          break;
        default:
          RCLCPP_WARN(get_logger(), "Unknown body control mode: %d", command.body_control_mode);
          control_msg.body_control_mode = BCM_OFF;
          break;
      }
  }

  void FillVisionUpdate(BasicControl & control_msg, const int id) {
    auto & vision_state = vision_states_[id];
    // Only forward each raw measurement once: skip if invalid or already sent
    // in a previous command cycle. Firmware determines measurement age from the
    // absolute time-of-capture below.
    if (!vision_state.valid || vision_state.sent) {
      control_msg.vision_update = 0;
      control_msg.vision_position_update[0] = 0;
      control_msg.vision_position_update[1] = 0;
      control_msg.vision_position_update[2] = 0;
      control_msg.vision_capture_us_lo = 0;
      control_msg.vision_capture_us_hi = 0;
      return;
    }
    control_msg.vision_update = 1;
    control_msg.vision_position_update[0] = static_cast<float>(vision_state.x);
    control_msg.vision_position_update[1] = static_cast<float>(vision_state.y);
    control_msg.vision_position_update[2] = static_cast<float>(vision_state.theta);

    // Absolute time-of-capture in microseconds since the Unix epoch. The robot
    // firmware uses this to determine how old the measurement is.
    const uint64_t capture_us = static_cast<uint64_t>(vision_state.capture_time_ns / 1000);
    control_msg.vision_capture_us_lo = static_cast<uint32_t>(capture_us & 0xFFFFFFFFu);
    control_msg.vision_capture_us_hi = static_cast<uint32_t>((capture_us >> 32) & 0xFFFFFFFFu);

    // Mark consumed so it isn't re-sent on the next command cycle.
    vision_state.sent = true;
  }

  void DiscoveryMessageCallback(
    const std::string & sender_address, const uint16_t sender_port,
    uint8_t * udp_packet_data, size_t udp_packet_size)
  {
    std::string parsing_error;
    RadioPacket packet = ParsePacket(udp_packet_data, udp_packet_size, parsing_error);
    if (!parsing_error.empty()) {
      RCLCPP_WARN(get_logger(), "Ignoring discovery packet. %s", parsing_error.c_str());
      return;
    }

    if (packet.header.command_code != CC_HELLO_REQ) {
      RCLCPP_WARN(
        get_logger(), "Ignoring discovery packet. Unexpected command code: %d",
        packet.header.command_code);
      return;
    }

    auto data_variant = ExtractData(packet, parsing_error);
    if (!parsing_error.empty()) {
      RCLCPP_WARN(get_logger(), "Ignoring discovery packet. %s", parsing_error.c_str());
      return;
    }

    if (!std::holds_alternative<HelloRequest>(data_variant)) {
      RCLCPP_WARN(get_logger(), "Ignoring discovery packet. Unexpected data type.");
      return;
    }

    HelloRequest hello_data = std::get<HelloRequest>(data_variant);

    const uint32_t incoming_coms_hash = hello_data.coms_hash[0] << 24 | hello_data.coms_hash[1] << 16 | hello_data.coms_hash[2] << 8 | hello_data.coms_hash[3];
    if (incoming_coms_hash != ateam_radio_msgs::kComsHash) {
      RCLCPP_WARN(get_logger(), "Ignoring discovery packet. Packet version hash mismatch. Robot: %x  Local: %x", incoming_coms_hash, ateam_radio_msgs::kComsHash);
      return;
    }

    if (ateam_radio_msgs::kComsDirty) {
      RCLCPP_WARN(get_logger(), "Local packet version is dirty. Compatibility check may be unreliable.");
    }

    if (hello_data.coms_repo_dirty) {
      RCLCPP_WARN(get_logger(), "Remote robot's packet version is dirty. Compatibility check may be unreliable.");
    }

    if (!(game_controller_listener_.GetTeamColor() == ateam_common::TeamColor::Blue &&
      hello_data.color == TC_BLUE) &&
      !(game_controller_listener_.GetTeamColor() == ateam_common::TeamColor::Yellow &&
      hello_data.color == TC_YELLOW))
    {
      RCLCPP_WARN(get_logger(), "Ignoring discovery packet. Wrong team.");
      // Quietly ignore discovery packets for the other team
      return;
    }

    const auto robot_id = hello_data.robot_id;

    if (robot_id >= connections_.size()) {
      // invalid robot ID requested
      const auto reply_packet = CreateEmptyPacket(CC_NACK);
      discovery_receiver_.SendTo(
        sender_address, sender_port,
        reinterpret_cast<const char *>(&reply_packet), GetPacketSize(reply_packet.header.command_code));
      RCLCPP_WARN(get_logger(), "Rejecting discovery packet. Invalid robot ID: %d", robot_id);
      return;
    }

    const std::lock_guard lock(mutex_);

    if (connections_[robot_id] != nullptr &&
      sender_address != connections_[robot_id]->GetRemoteIPAddress())
    {
      // a connection for this robot ID already exists with a different robot
      const auto reply_packet = CreateEmptyPacket(CC_NACK);
      discovery_receiver_.SendTo(
        sender_address, sender_port,
        reinterpret_cast<const char *>(&reply_packet), GetPacketSize(reply_packet.header.command_code));
      RCLCPP_WARN(get_logger(), "Rejecting discovery packet. Robot ID already connected: %d",
          robot_id);
      return;
    }

    // Reuse an existing connection to the same robot address: a robot re-sending hellos
    // (e.g. several queued during a link outage) must keep getting the same port. This
    // also avoids destroying a connection while holding mutex_ (its receive thread may be
    // waiting on it).
    const bool reuse_connection = connections_[robot_id] != nullptr;
    RCLCPP_INFO(
      get_logger(), "%s connection for robot %d (%s:%d)",
      reuse_connection ? "Reusing" : "Creating", robot_id,
      sender_address.c_str(), sender_port);

    motion_command_timestamps_[robot_id] = {};
    last_heartbeat_timestamps_[robot_id] = std::chrono::steady_clock::now();
    connection_states_[robot_id] = ConnectionState::Connecting;
    // Use the agreed robot listen port rather than the hello source port.
    // Robots bind their data socket to this fixed port so software can reach them
    // reliably. Compatible with ODIN (which also uses this port as its source port).
    // Simulated robots share one host, so they listen on their hello source port instead.
    const uint16_t robot_listen_port = get_parameter("use_hello_source_port").as_bool() ?
      sender_port : static_cast<uint16_t>(get_parameter("discovery_port").as_int());
    if (!reuse_connection) {
      connections_[hello_data.robot_id] = std::make_unique<ateam_common::BiDirectionalUDP>(
        sender_address, robot_listen_port,
        std::bind(
          &RadioBridgeNode::RobotIncomingPacketCallback, this, hello_data.robot_id,
          std::placeholders::_1, std::placeholders::_2));
    }

    HelloResponse response;
    response.port = connections_[hello_data.robot_id]->GetLocalPort();
    const auto local_ip_address = GetClosestIpAddress(GetIpAddresses(), sender_address);
    const auto local_address_bytes =
      boost::asio::ip::make_address(local_ip_address).to_v4().to_bytes();
    std::copy_n(local_address_bytes.begin(), 4, response.ipv4);

    const auto reply_packet = CreatePacket(CC_HELLO_RESP, response);
    discovery_receiver_.SendTo(
      sender_address, robot_listen_port,
      reinterpret_cast<const char *>(&reply_packet), GetPacketSize(reply_packet.header.command_code));
  }

  void RobotIncomingPacketCallback(
    const uint8_t robot_id, const uint8_t * udp_packet_data,
    const std::size_t udp_packet_size)
  {
    std::string error;
    const auto packet = ParsePacket(udp_packet_data, udp_packet_size, error);
    if (!error.empty()) {
      RCLCPP_WARN(get_logger(), "Ignoring incoming message from robot %d. %s", robot_id, error.c_str());
      return;
    }

    const std::lock_guard lock(mutex_);

    switch (packet.header.command_code) {
      case CC_GOODBYE:
        // close connection. No need to send our own goodbye
        RCLCPP_INFO(get_logger(), "Received goodbye from robot %d.", robot_id);
        connection_states_[robot_id] = ConnectionState::ReadyToClose;
        break;
      case CC_TELEMETRY:
        {
          OnHeartbeatQualifiedMessageReceived(robot_id);
          const auto data_var = ExtractData(packet, error);
          if (!error.empty()) {
            RCLCPP_WARN(get_logger(), "Ignoring basic telemetry message from robot %d. %s", robot_id, error.c_str());
            return;
          }
          if (std::holds_alternative<BasicTelemetry>(data_var)) {
            feedback_publishers_[robot_id]->publish(ateam_radio_msgs::Convert(
              std::get<BasicTelemetry>(data_var)));
            ateam_radio_msgs::msg::ConnectionStatus connection_message;
            connection_message.radio_connected = true;
            connection_publishers_[robot_id]->publish(connection_message);
          }
          break;
        }
      case CC_CONTROL_DEBUG_TELEMETRY:
        {
          const auto data_var = ExtractData(packet, error);
          if (!error.empty()) {
            RCLCPP_WARN(get_logger(), "Ignoring extended telemetry message from robot %d. %s", robot_id, error.c_str());
            return;
          }

          if (std::holds_alternative<ExtendedTelemetry>(data_var)) {
            motion_feedback_publishers_[robot_id]->publish(ateam_radio_msgs::Convert(
              std::get<ExtendedTelemetry>(data_var)));
          }
          break;
        }
      case CC_ERROR_TELEMETRY:
        {
          const auto data_var = ExtractData(packet, error);
          if (!error.empty()) {
            RCLCPP_WARN(get_logger(), "Ignoring error telemetry message from robot %d. %s", robot_id, error.c_str());
            return;
          }

          if (std::holds_alternative<ErrorTelemetry>(data_var)) {
            const auto & telem_data = std::get<ErrorTelemetry>(data_var);
            error_feedback_publishers_[robot_id]->publish(ateam_radio_msgs::Convert(telem_data));
            RCLCPP_WARN(get_logger(), "Error message from robot %d: %s", robot_id, telem_data.error_message);
          }
          break;
        }
      case CC_ROBOT_PARAMETER_COMMAND:
        {
          const auto data_var = ExtractData(packet, error);
          if (!error.empty()) {
            RCLCPP_WARN(get_logger(), "Ignoring parameter command response message from robot %d. %s",
              robot_id, error.c_str());
            return;
          }
          if(std::holds_alternative<ParameterCommand>(data_var)) {
            firmware_parameter_server_.HandleIncomingParameterPacket(robot_id,
              std::get<ParameterCommand>(data_var));
          }
          break;
        }
      case CC_KEEPALIVE:
        OnHeartbeatQualifiedMessageReceived(robot_id);
        break;
      default:
        RCLCPP_WARN(
          get_logger(), "Ignoring telemetry message from robot %d. Unsupported command code: %d",
          robot_id, packet.header.command_code);
        return;
    }
  }

  void TeamColorChangeCallback(const ateam_common::TeamColor color)
  {
    for (auto i = 0ul; i < connections_.size(); ++i) {
      CloseConnection(i);
    }
    SetupVisionSubscribers(color);
  }

  void TeamSideChangeCallback(const ateam_common::TeamSide)
  {
    last_side_change_timestamp_ = std::chrono::steady_clock::now();
  }

  void SendPowerRequestCallback(
    const std::shared_ptr<ateam_radio_msgs::srv::SendRobotPowerRequest::Request> request,
    std::shared_ptr<ateam_radio_msgs::srv::SendRobotPowerRequest::Response> response)
  {
    const auto robot_id = request->robot_id;

    if(robot_id == ateam_radio_msgs::srv::SendRobotPowerRequest::Request::ROBOT_ID_ALL) {
      switch (request->request_type) {
        case ateam_radio_msgs::srv::SendRobotPowerRequest::Request::REQUEST_TYPE_SHUTDOWN:
          std::fill(shutdown_requested_.begin(), shutdown_requested_.end(), true);
          break;
        case ateam_radio_msgs::srv::SendRobotPowerRequest::Request::REQUEST_TYPE_REBOOT:
          std::fill(reboot_requested_.begin(), reboot_requested_.end(), true);
          break;
        default:
          response->success = false;
          response->reason = "Invalid request type";
          return;
      }
    } else {
      if ((robot_id >= (int8_t)connections_.size() || robot_id < 0)) {
        response->success = false;
        response->reason = "Invalid robot ID";
        return;
      }

      switch (request->request_type) {
        case ateam_radio_msgs::srv::SendRobotPowerRequest::Request::REQUEST_TYPE_SHUTDOWN:
          shutdown_requested_[robot_id] = true;
          break;
        case ateam_radio_msgs::srv::SendRobotPowerRequest::Request::REQUEST_TYPE_REBOOT:
          reboot_requested_[robot_id] = true;
          break;
        default:
          response->success = false;
          response->reason = "Invalid request type";
          return;
      }
    }

    response->success = true;
  }

  void OnHeartbeatQualifiedMessageReceived(int robot_id) {
    last_heartbeat_timestamps_[robot_id] = std::chrono::steady_clock::now();
    if(connection_states_[robot_id] == ConnectionState::Connecting) {
      connection_states_[robot_id] = ConnectionState::Connected;
    }
  }

  void SetupVisionSubscribers(const ateam_common::TeamColor /*color*/) {
    // The raw vision topic is not team-specific; team color/side are applied
    // per-detection in the callback. Subscribe once and reuse.
    if (vision_messages_subscription_) {
      return;
    }
    vision_messages_subscription_ = create_subscription<ssl_league_msgs::msg::VisionWrapper>(
      std::string(Topics::kVisionMessages),
      rclcpp::SystemDefaultsQoS(),
      std::bind(&RadioBridgeNode::VisionMessagesCallback, this, std::placeholders::_1));
  }

  double GetYaw(const geometry_msgs::msg::Pose & pose)
  {
    tf2::Quaternion quat;
    tf2::fromMsg(pose.orientation, quat);
    double yaw, pitch, roll;
    tf2::Matrix3x3(quat).getEulerYPR(yaw, pitch, roll);
    return yaw;
  }

};

}  // namespace ateam_radio_bridge

RCLCPP_COMPONENTS_REGISTER_NODE(ateam_radio_bridge::RadioBridgeNode)
