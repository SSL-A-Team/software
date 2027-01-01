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

#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <ateam_radio_msgs/msg/basic_telemetry.hpp>
#include <ateam_radio_msgs/msg/bench_telemetry.hpp>
#include <ateam_radio_msgs/msg/error_telemetry.hpp>
#include <ateam_radio_msgs/msg/extended_telemetry.hpp>
#include <ateam_radio_msgs/msg/link_status.hpp>
#include <ateam_radio_msgs/conversion.hpp>
#include <ateam_radio_msgs/version.hpp>
#include <ateam_common/indexed_topic_helpers.hpp>
#include <std_msgs/msg/string.hpp>

#include "rnp_packet_helpers.hpp"
#include "firmware_parameter_server.hpp"
#include "usb_link.hpp"

namespace ateam_radio_bridge
{

constexpr int kMaxRobots = 16;

/**
 * One robot on the bench over USB (usb_port, e.g. /dev/ateam_bench). Its
 * packets publish on the same per-robot topics as the radio bridge's, and the
 * firmware parameter services reach it. The robot id comes from the image's
 * hello unless usb_robot_id overrides it.
 */
class UsbBridgeNode : public rclcpp::Node
{
public:
  explicit UsbBridgeNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("usb_bridge", options),
    firmware_parameter_server_(*this, std::bind_front(&UsbBridgeNode::SendParameterPacket, this))
  {
    usb_robot_id_override_ = declare_parameter<int>("usb_robot_id", -1);
    if (usb_robot_id_override_ >= kMaxRobots) {
      RCLCPP_ERROR(get_logger(), "usb_robot_id %d is out of range; ignoring it.",
          usb_robot_id_override_);
      usb_robot_id_override_ = -1;
    }

    const auto qos = rclcpp::SystemDefaultsQoS();
    using ateam_common::indexed_topic_helpers::create_indexed_publishers;
    create_indexed_publishers<ateam_radio_msgs::msg::BasicTelemetry>(
      basic_publishers_, "~/robot_feedback/basic/robot", qos, this);
    create_indexed_publishers<ateam_radio_msgs::msg::ExtendedTelemetry>(
      extended_publishers_, "~/robot_feedback/extended/robot", qos, this);
    create_indexed_publishers<ateam_radio_msgs::msg::BenchTelemetry>(
      bench_publishers_, "~/robot_feedback/bench/robot", qos, this);
    create_indexed_publishers<ateam_radio_msgs::msg::ErrorTelemetry>(
      error_publishers_, "~/robot_feedback/error/robot", qos, this);
    create_indexed_publishers<ateam_radio_msgs::msg::LinkStatus>(
      link_status_publishers_, "~/robot_link_status/robot", qos, this);

    // latched: why the robot on the link is being ignored, empty when it isn't
    error_publisher_ = create_publisher<std_msgs::msg::String>("~/error",
        rclcpp::QoS(1).transient_local());

    last_stats_time_ = std::chrono::steady_clock::now();
    usb_link_ = std::make_unique<UsbLink>(
      declare_parameter<std::string>("usb_port", "/dev/ateam_bench"), get_logger(),
      std::bind_front(&UsbBridgeNode::IncomingPacketCallback, this));
    link_status_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {PublishLinkStatus();});

    RCLCPP_INFO(get_logger(), "USB bridge node ready on %s.", usb_link_->Device().c_str());
  }

private:
  // robot id from the image's hello (or the usb_robot_id override); -1 until then
  std::atomic_int usb_robot_id_ = -1;
  int usb_robot_id_override_ = -1;
  std::atomic_uint64_t dropped_packets_ = 0;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::BasicTelemetry>::SharedPtr,
    kMaxRobots> basic_publishers_;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::ExtendedTelemetry>::SharedPtr,
    kMaxRobots> extended_publishers_;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::BenchTelemetry>::SharedPtr,
    kMaxRobots> bench_publishers_;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::ErrorTelemetry>::SharedPtr,
    kMaxRobots> error_publishers_;
  std::array<rclcpp::Publisher<ateam_radio_msgs::msg::LinkStatus>::SharedPtr,
    kMaxRobots> link_status_publishers_;
  rclcpp::TimerBase::SharedPtr link_status_timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr error_publisher_;
  std::mutex error_mutex_;  // set from the link thread and the status timer
  std::string last_error_;
  UsbLink::Stats last_stats_;
  std::chrono::steady_clock::time_point last_stats_time_;
  FirmwareParameterServer firmware_parameter_server_;
  // last, so its thread stops before anything it publishes to is destroyed
  std::unique_ptr<UsbLink> usb_link_;

  bool SendParameterPacket(const int robot_id, const RadioPacket & packet)
  {
    return usb_link_ && usb_robot_id_ == robot_id && usb_link_->Send(packet);
  }

  void IncomingPacketCallback(const RadioPacket & packet)
  {
    std::string error;
    const auto data_var = ExtractData(packet, error);
    if (!error.empty()) {
      ++dropped_packets_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Ignoring packet. %s", error.c_str());
      return;
    }

    if (packet.header.command_code == CC_HELLO_REQ) {
      HandleHello(std::get<HelloRequest>(data_var));
      return;
    }

    const int id = usb_robot_id_;
    if (id < 0) {
      ++dropped_packets_;
      return;  // waiting for a hello
    }

    switch (packet.header.command_code) {
      case CC_TELEMETRY:
        // no commutation lock error: bench images lock wheels on purpose
        basic_publishers_[id]->publish(
          ateam_radio_msgs::Convert(std::get<BasicTelemetry>(data_var)));
        break;
      case CC_CONTROL_DEBUG_TELEMETRY:
        extended_publishers_[id]->publish(
          ateam_radio_msgs::Convert(std::get<ExtendedTelemetry>(data_var)));
        break;
      case CC_BENCH_TELEMETRY:
        bench_publishers_[id]->publish(
          ateam_radio_msgs::Convert(std::get<BenchTelemetry>(data_var)));
        break;
      case CC_ERROR_TELEMETRY:
        {
          const auto & telem = std::get<ErrorTelemetry>(data_var);
          error_publishers_[id]->publish(ateam_radio_msgs::Convert(telem));
          RCLCPP_WARN(get_logger(), "Error message from robot %d: %s", id, telem.error_message);
          break;
        }
      case CC_ROBOT_PARAMETER_COMMAND:
        firmware_parameter_server_.HandleIncomingParameterPacket(
          id, std::get<ParameterCommand>(data_var));
        break;
      default:
        ++dropped_packets_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Ignoring unsupported command code %d", packet.header.command_code);
        break;
    }
  }

  void HandleHello(const HelloRequest & hello)
  {
    const uint32_t coms_hash = hello.coms_hash[0] << 24 | hello.coms_hash[1] << 16 |
      hello.coms_hash[2] << 8 | hello.coms_hash[3];
    if (coms_hash != ateam_radio_msgs::kComsHash) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Packet version hash mismatch. Robot: %x  Local: %x. Ignoring the robot.",
        coms_hash, ateam_radio_msgs::kComsHash);
      std::array<char, 256> text;
      std::snprintf(text.data(), text.size(),
        "Packet version mismatch: the robot is %08x, this workspace is %08x, so the robot is "
        "ignored. Flash firmware with the same software-communication commit, or rebuild the "
        "workspace to match.", coms_hash, ateam_radio_msgs::kComsHash);
      SetError(text.data());
      usb_robot_id_ = -1;
      return;
    }
    const int id = usb_robot_id_override_ >= 0 ? usb_robot_id_override_ : hello.robot_id;
    if (id >= kMaxRobots) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid robot id %d", id);
      usb_robot_id_ = -1;
      return;
    }
    SetError("");
    if (usb_robot_id_.exchange(id) != id) {
      RCLCPP_INFO(get_logger(), "Robot %d on %s%s", id, usb_link_->Device().c_str(),
        usb_robot_id_override_ >= 0 ? " (usb_robot_id override)" : "");
    }
  }

  void SetError(const std::string & error)
  {
    const std::lock_guard<std::mutex> lock(error_mutex_);
    if (error == last_error_) {
      return;
    }
    last_error_ = error;
    std_msgs::msg::String msg;
    msg.data = error;
    error_publisher_->publish(msg);
  }

  void PublishLinkStatus()
  {
    const auto now = std::chrono::steady_clock::now();
    const auto stats = usb_link_->GetStats();
    usb_link_->ResetMaxTimestampStep();
    if (!stats.port_open) {
      SetError("");  // whatever was wrong left with the robot
    }
    const double dt = std::chrono::duration<double>(now - last_stats_time_).count();

    ateam_radio_msgs::msg::LinkStatus msg;
    msg.link_type = ateam_radio_msgs::msg::LinkStatus::LINK_TYPE_USB;
    msg.device = usb_link_->Device();
    msg.port_open = stats.port_open;
    msg.robot_id = usb_robot_id_;
    if (dt > 0.0) {
      msg.rx_packets_per_s = static_cast<float>((stats.rx_packets - last_stats_.rx_packets) / dt);
      msg.rx_bytes_per_s = static_cast<float>((stats.rx_bytes - last_stats_.rx_bytes) / dt);
    }
    msg.max_timestamp_step_us = stats.max_timestamp_step_us;
    msg.rx_packets = stats.rx_packets;
    msg.tx_packets = stats.tx_packets;
    msg.crc_errors = stats.crc_errors;
    msg.framing_errors = stats.framing_errors;
    msg.timestamp_gaps = stats.timestamp_gaps;
    msg.dropped_packets = dropped_packets_;
    msg.reopens = stats.reopens;

    if (stats.crc_errors != last_stats_.crc_errors ||
      stats.framing_errors != last_stats_.framing_errors ||
      stats.timestamp_gaps != last_stats_.timestamp_gaps)
    {
      RCLCPP_WARN(get_logger(), "crc errors %" PRIu64 " (+%" PRIu64 "), framing errors %"
        PRIu64 " (+%" PRIu64 "), gaps %" PRIu64 " (+%" PRIu64 ")",
        stats.crc_errors, stats.crc_errors - last_stats_.crc_errors,
        stats.framing_errors, stats.framing_errors - last_stats_.framing_errors,
        stats.timestamp_gaps, stats.timestamp_gaps - last_stats_.timestamp_gaps);
    }
    last_stats_ = stats;
    last_stats_time_ = now;

    if (msg.robot_id >= 0) {
      link_status_publishers_[msg.robot_id]->publish(msg);
    } else {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
        "%s %s, no hello yet", msg.device.c_str(), stats.port_open ? "open" : "not open");
    }
  }
};

}  // namespace ateam_radio_bridge

RCLCPP_COMPONENTS_REGISTER_NODE(ateam_radio_bridge::UsbBridgeNode)
