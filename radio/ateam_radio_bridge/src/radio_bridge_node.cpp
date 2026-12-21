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
#include <atomic>
#include <chrono>
#include <optional>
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
#include <ateam_radio_msgs/msg/bench_telemetry.hpp>
#include <ateam_radio_msgs/msg/link_status.hpp>
#include <ateam_radio_msgs/srv/get_firmware_parameter.hpp>
#include <ateam_radio_msgs/srv/set_firmware_parameter.hpp>
#include <ateam_radio_msgs/srv/send_robot_power_request.hpp>
#include <ateam_radio_msgs/conversion.hpp>
#include <ateam_radio_msgs/version.hpp>
#include <ateam_msgs/msg/robot_motion_command.hpp>
#include <ateam_msgs/msg/vision_state_robot.hpp>
#include <ateam_msgs/msg/joystick_control_status.hpp>
#include <ateam_common/indexed_topic_helpers.hpp>
#include <ateam_common/multicast_receiver.hpp>
#include <ateam_common/bi_directional_udp.hpp>
#include <ateam_common/game_controller_listener.hpp>
#include <ateam_common/topic_names.hpp>

#include "rnp_packet_helpers.hpp"
#include "ip_address_helpers.hpp"
#include "nan_helpers.hpp"
#include "firmware_parameter_server.hpp"
#include "usb_link.hpp"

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
    vision_state_staleness_threshold_(declare_parameter("vision_state_staleness_ms", 100)),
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
    firmware_parameter_server_(*this, std::bind_front(&RadioBridgeNode::SendParameterPacket, this))
  {
    declare_parameter<bool>("use_hello_source_port", false);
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

    SetupUsbLink();

    RCLCPP_INFO(get_logger(), "Radio bridge node ready.");
  }

private:
  // Incoming timeouts
  const std::chrono::milliseconds sustain_timeout_threshold_;
  const std::chrono::milliseconds connect_timeout_threshold_;
  const std::chrono::milliseconds vision_state_staleness_threshold_;

  // Outgoing timeouts
  const std::chrono::milliseconds command_timeout_threshold_;

  std::mutex mutex_;
  std::array<ateam_msgs::msg::RobotMotionCommand, 16> motion_commands_;
  std::array<std::chrono::steady_clock::time_point, 16> motion_command_timestamps_;
  std::array<ateam_msgs::msg::VisionStateRobot, 16> vision_states_;
  std::array<std::chrono::steady_clock::time_point, 16> vision_state_timestamps_;
  std::array<bool, 16> shutdown_requested_;
  std::array<bool, 16> reboot_requested_;
  std::chrono::steady_clock::time_point last_side_change_timestamp_;
  ateam_msgs::msg::JoystickControlStatus joy_status_;

  ateam_common::GameControllerListener game_controller_listener_;
  rclcpp::Subscription<ateam_msgs::msg::JoystickControlStatus>::SharedPtr joy_status_sub_;
  std::array<rclcpp::Subscription<ateam_msgs::msg::RobotMotionCommand>::SharedPtr,
    16> motion_command_subscriptions_;
  std::array<rclcpp::Subscription<ateam_msgs::msg::VisionStateRobot>::SharedPtr,
    16> vision_state_subscriptions_;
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

  // USB bench link (usb_port parameter); see SetupUsbLink()
  // robot id from the image's hello (or the usb_robot_id override); -1 until then
  std::atomic_int usb_robot_id_ = -1;
  int usb_robot_id_override_ = -1;
  std::atomic_bool usb_id_clash_ = false;
  std::atomic_uint64_t usb_dropped_packets_ = 0;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::BenchTelemetry>::SharedPtr,
    16> bench_feedback_publishers_;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::LinkStatus>::SharedPtr,
    16> link_status_publishers_;
  // used instead of the normal robot topics while a radio connection holds the same id
  struct BenchNamespacePublishers
  {
    rclcpp::Publisher<ateam_radio_msgs::msg::BasicTelemetry>::SharedPtr basic;
    rclcpp::Publisher<ateam_radio_msgs::msg::ExtendedTelemetry>::SharedPtr extended;
    rclcpp::Publisher<ateam_radio_msgs::msg::BenchTelemetry>::SharedPtr bench;
    rclcpp::Publisher<ateam_radio_msgs::msg::ErrorTelemetry>::SharedPtr error;
  };
  std::mutex bench_namespace_mutex_;
  std::array<std::optional<BenchNamespacePublishers>, 16> bench_namespace_publishers_;
  rclcpp::TimerBase::SharedPtr link_status_timer_;
  UsbLink::Stats last_usb_stats_;
  std::chrono::steady_clock::time_point last_usb_stats_time_;
  // last, so its thread stops before anything it publishes to is destroyed
  std::unique_ptr<UsbLink> usb_link_;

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

  void VisionStateCallback(
    const ateam_msgs::msg::VisionStateRobot::SharedPtr vision_msg,
    int robot_id)
  {
    const std::lock_guard lock(mutex_);
    vision_states_[robot_id] = *vision_msg;
    REPLACE_NAN_WITH_ZERO(vision_states_[robot_id]);
    vision_state_timestamps_[robot_id] = std::chrono::steady_clock::now();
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
    const auto & vision_state = vision_states_[id];
    const auto timestamp = vision_state_timestamps_[id];
    const auto now = std::chrono::steady_clock::now();
    if (now - timestamp > vision_state_staleness_threshold_ || !vision_state.visible) {
      control_msg.vision_update = 0;
      control_msg.vision_position_update[0] = 0;
      control_msg.vision_position_update[1] = 0;
      control_msg.vision_position_update[2] = 0;
      return;
    }
    if(joy_status_.is_active && joy_status_.active_id == id) {
      // Do not send vision updates to robots under joystick control
      control_msg.vision_update = 0;
      control_msg.vision_position_update[0] = 0;
      control_msg.vision_position_update[1] = 0;
      control_msg.vision_position_update[2] = 0;
      return;
    }
    control_msg.vision_update = 1;
    control_msg.vision_position_update[0] = static_cast<float>(vision_state.pose.position.x);
    control_msg.vision_position_update[1] = static_cast<float>(vision_state.pose.position.y);
    control_msg.vision_position_update[2] = static_cast<float>(GetYaw(vision_state.pose));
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
            const auto & basic = std::get<BasicTelemetry>(data_var);
            if (basic.motor_commutation_lock) {
              // a profiling-only motor mode; no match image sets it
              RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "Robot %d reports a wheel motor in commutation lock, a profiling-only mode. "
                "This is a firmware bug.", robot_id);
            }
            feedback_publishers_[robot_id]->publish(ateam_radio_msgs::Convert(basic));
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

  /**
   * A robot on the bench over USB (usb_port, e.g. /dev/ateam_bench; empty is
   * off). Its packets publish on the normal per-robot topics, so layouts,
   * converters and bags work as they do over radio, and the firmware parameter
   * services reach it. The robot id comes from the image's HelloRequest; the
   * link sends nothing back. If a radio connection holds the same id, the USB
   * packets publish under ~/bench/robotN/ instead, so the streams never mix.
   */
  void SetupUsbLink()
  {
    const auto usb_port = declare_parameter<std::string>("usb_port", "");
    usb_robot_id_override_ = declare_parameter<int>("usb_robot_id", -1);

    ateam_common::indexed_topic_helpers::create_indexed_publishers<ateam_radio_msgs::msg::BenchTelemetry>(
      bench_feedback_publishers_,
      "~/robot_feedback/bench/robot",
      rclcpp::SystemDefaultsQoS(),
      this);

    ateam_common::indexed_topic_helpers::create_indexed_publishers<ateam_radio_msgs::msg::LinkStatus>(
      link_status_publishers_,
      "~/robot_link_status/robot",
      rclcpp::SystemDefaultsQoS(),
      this);

    if (usb_port.empty()) {
      return;
    }
    if (usb_robot_id_override_ >= static_cast<int>(connections_.size())) {
      RCLCPP_ERROR(get_logger(), "usb_robot_id %d is out of range; ignoring it.", usb_robot_id_override_);
      usb_robot_id_override_ = -1;
    }
    last_usb_stats_time_ = std::chrono::steady_clock::now();
    usb_link_ = std::make_unique<UsbLink>(usb_port, get_logger(),
        std::bind_front(&RadioBridgeNode::UsbIncomingPacketCallback, this));
    link_status_timer_ = create_wall_timer(std::chrono::seconds(1),
        std::bind(&RadioBridgeNode::PublishUsbLinkStatus, this));
  }

  bool SendParameterPacket(const int robot_id, const RadioPacket & packet)
  {
    if (usb_link_ && usb_robot_id_ == robot_id) {
      return usb_link_->Send(packet);
    }
    // the connection check timer can close the connection meanwhile
    const std::lock_guard lock(mutex_);
    if (robot_id < 0 || robot_id >= static_cast<int>(connections_.size()) || !connections_[robot_id]) {
      return false;
    }
    connections_[robot_id]->send(
      reinterpret_cast<const uint8_t *>(&packet),
      GetPacketSize(packet.header.command_code));
    return true;
  }

  BenchNamespacePublishers & GetBenchNamespacePublishers(const int robot_id)
  {
    std::lock_guard lock(bench_namespace_mutex_);
    auto & slot = bench_namespace_publishers_[robot_id];
    if (!slot) {
      const auto prefix = "~/bench/robot"s + std::to_string(robot_id) + "/robot_feedback/";
      const auto qos = rclcpp::SystemDefaultsQoS();
      slot = BenchNamespacePublishers{
        create_publisher<ateam_radio_msgs::msg::BasicTelemetry>(prefix + "basic", qos),
        create_publisher<ateam_radio_msgs::msg::ExtendedTelemetry>(prefix + "extended", qos),
        create_publisher<ateam_radio_msgs::msg::BenchTelemetry>(prefix + "bench", qos),
        create_publisher<ateam_radio_msgs::msg::ErrorTelemetry>(prefix + "error", qos),
      };
    }
    return *slot;
  }

  void UsbIncomingPacketCallback(const RadioPacket & packet)
  {
    std::string error;
    const auto data_var = ExtractData(packet, error);
    if (!error.empty()) {
      ++usb_dropped_packets_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "USB link: ignoring packet. %s", error.c_str());
      return;
    }

    if (packet.header.command_code == CC_HELLO_REQ) {
      const auto & hello = std::get<HelloRequest>(data_var);
      const uint32_t coms_hash = hello.coms_hash[0] << 24 | hello.coms_hash[1] << 16 |
        hello.coms_hash[2] << 8 | hello.coms_hash[3];
      if (coms_hash != ateam_radio_msgs::kComsHash) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "USB link: packet version hash mismatch. Robot: %x  Local: %x. Ignoring the robot.",
          coms_hash, ateam_radio_msgs::kComsHash);
        usb_robot_id_ = -1;
        return;
      }
      const int id = usb_robot_id_override_ >= 0 ? usb_robot_id_override_ : hello.robot_id;
      if (id >= static_cast<int>(connections_.size())) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "USB link: invalid robot id %d", id);
        usb_robot_id_ = -1;
        return;
      }
      if (usb_robot_id_.exchange(id) != id) {
        RCLCPP_INFO(get_logger(), "USB link: robot %d on %s%s", id, usb_link_->Device().c_str(),
          usb_robot_id_override_ >= 0 ? " (usb_robot_id override)" : "");
      }
      return;
    }

    const int id = usb_robot_id_;
    if (id < 0) {
      ++usb_dropped_packets_;
      return;  // waiting for a hello
    }

    bool clash;
    {
      const std::lock_guard lock(mutex_);
      clash = connections_[id] != nullptr;
    }
    if (usb_id_clash_.exchange(clash) != clash) {
      if (clash) {
        RCLCPP_WARN(get_logger(), "USB link: robot %d is also connected over radio; "
          "publishing USB data under ~/bench/robot%d/ instead.", id, id);
      } else {
        RCLCPP_INFO(get_logger(), "USB link: robot %d no longer on radio; publishing on the normal topics.", id);
      }
    }

    switch (packet.header.command_code) {
      case CC_TELEMETRY:
        {
          // bench images may hold a wheel in commutation lock on purpose, so no
          // lock error here; the radio path keeps it
          auto msg = ateam_radio_msgs::Convert(std::get<BasicTelemetry>(data_var));
          if (clash) {
            GetBenchNamespacePublishers(id).basic->publish(msg);
          } else {
            feedback_publishers_[id]->publish(msg);
          }
          break;
        }
      case CC_CONTROL_DEBUG_TELEMETRY:
        {
          auto msg = ateam_radio_msgs::Convert(std::get<ExtendedTelemetry>(data_var));
          if (clash) {
            GetBenchNamespacePublishers(id).extended->publish(msg);
          } else {
            motion_feedback_publishers_[id]->publish(msg);
          }
          break;
        }
      case CC_BENCH_TELEMETRY:
        {
          auto msg = ateam_radio_msgs::Convert(std::get<BenchTelemetry>(data_var));
          if (clash) {
            GetBenchNamespacePublishers(id).bench->publish(msg);
          } else {
            bench_feedback_publishers_[id]->publish(msg);
          }
          break;
        }
      case CC_ERROR_TELEMETRY:
        {
          const auto & telem = std::get<ErrorTelemetry>(data_var);
          auto msg = ateam_radio_msgs::Convert(telem);
          if (clash) {
            GetBenchNamespacePublishers(id).error->publish(msg);
          } else {
            error_feedback_publishers_[id]->publish(msg);
          }
          RCLCPP_WARN(get_logger(), "Error message from robot %d over USB: %s", id, telem.error_message);
          break;
        }
      case CC_ROBOT_PARAMETER_COMMAND:
        firmware_parameter_server_.HandleIncomingParameterPacket(id, std::get<ParameterCommand>(data_var));
        break;
      default:
        ++usb_dropped_packets_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "USB link: ignoring unsupported command code %d", packet.header.command_code);
        break;
    }
  }

  void PublishUsbLinkStatus()
  {
    const auto now = std::chrono::steady_clock::now();
    const auto stats = usb_link_->GetStats();
    usb_link_->ResetMaxTimestampStep();
    const double dt = std::chrono::duration<double>(now - last_usb_stats_time_).count();

    ateam_radio_msgs::msg::LinkStatus msg;
    msg.link_type = ateam_radio_msgs::msg::LinkStatus::LINK_TYPE_USB;
    msg.device = usb_link_->Device();
    msg.port_open = stats.port_open;
    msg.robot_id = usb_robot_id_;
    msg.id_clash = usb_id_clash_;
    if (dt > 0.0) {
      msg.rx_packets_per_s = static_cast<float>((stats.rx_packets - last_usb_stats_.rx_packets) / dt);
      msg.rx_bytes_per_s = static_cast<float>((stats.rx_bytes - last_usb_stats_.rx_bytes) / dt);
    }
    msg.max_timestamp_step_us = stats.max_timestamp_step_us;
    msg.rx_packets = stats.rx_packets;
    msg.tx_packets = stats.tx_packets;
    msg.crc_errors = stats.crc_errors;
    msg.framing_errors = stats.framing_errors;
    msg.timestamp_gaps = stats.timestamp_gaps;
    msg.dropped_packets = usb_dropped_packets_;
    msg.reopens = stats.reopens;

    if (stats.crc_errors != last_usb_stats_.crc_errors ||
      stats.framing_errors != last_usb_stats_.framing_errors ||
      stats.timestamp_gaps != last_usb_stats_.timestamp_gaps)
    {
      RCLCPP_WARN(get_logger(), "USB link: crc errors %lu (+%lu), framing errors %lu (+%lu), gaps %lu (+%lu)",
        stats.crc_errors, stats.crc_errors - last_usb_stats_.crc_errors,
        stats.framing_errors, stats.framing_errors - last_usb_stats_.framing_errors,
        stats.timestamp_gaps, stats.timestamp_gaps - last_usb_stats_.timestamp_gaps);
    }
    last_usb_stats_ = stats;
    last_usb_stats_time_ = now;

    if (msg.robot_id >= 0) {
      link_status_publishers_[msg.robot_id]->publish(msg);
    } else {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
        "USB link: %s %s, no hello yet", msg.device.c_str(), stats.port_open ? "open" : "not open");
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

  void SetupVisionSubscribers(const ateam_common::TeamColor color) {
    for(auto & sub : vision_state_subscriptions_) {
      sub.reset();
    }
    if(color == ateam_common::TeamColor::Unknown) {
      return;
    }
    const auto topic_prefix = color == ateam_common::TeamColor::Yellow ? Topics::kYellowTeamRobotPrefix : Topics::kBlueTeamRobotPrefix;
    ateam_common::indexed_topic_helpers::create_indexed_subscribers<ateam_msgs::msg::VisionStateRobot>(
      vision_state_subscriptions_,
      topic_prefix,
      rclcpp::SystemDefaultsQoS(),
      &RadioBridgeNode::VisionStateCallback,
      this);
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
