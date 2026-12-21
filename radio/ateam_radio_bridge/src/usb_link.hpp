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

#ifndef USB_LINK_HPP_
#define USB_LINK_HPP_

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <ateam_software_communication/packets/radio.h>

namespace ateam_radio_bridge
{

/**
 * A robot on the bench over USB: the control board's test images stream
 * RadioPackets over CDC-ACM, COBS framed with 0x00 delimiters, at up to 1 kHz.
 *
 * One thread reads the port, reopening it if the board resets or the cable is
 * pulled, and hands each packet that passes its CRC to the callback. The board
 * starts sending once the host raises DTR, which opening the port does.
 *
 * There is no handshake: the image sends a HelloRequest on connect and every
 * second, and the owner takes the robot id from it.
 */
class UsbLink
{
public:
  using PacketCallback = std::function<void (const RadioPacket &)>;

  struct Stats
  {
    bool port_open = false;
    uint64_t rx_bytes = 0;
    uint64_t rx_packets = 0;
    uint64_t crc_errors = 0;
    // COBS errors, impossible lengths and unknown command codes
    uint64_t framing_errors = 0;
    // extended telemetry timestamp steps longer than the gap threshold
    uint64_t timestamp_gaps = 0;
    uint32_t max_timestamp_step_us = 0;
    uint64_t tx_packets = 0;
    uint64_t reopens = 0;
  };

  UsbLink(std::string device, rclcpp::Logger logger, PacketCallback callback);
  ~UsbLink();

  UsbLink(const UsbLink &) = delete;
  UsbLink & operator=(const UsbLink &) = delete;

  /// Frame and write one packet. False if the port is closed or the write fails.
  bool Send(const RadioPacket & packet);

  Stats GetStats() const;

  /// Restart the largest timestamp step, for a per-period report.
  void ResetMaxTimestampStep();

  const std::string & Device() const {return device_;}

  /// Extended telemetry arrives every 1 ms; a step past this is a gap.
  static constexpr uint32_t kGapThresholdUs = 1500;

private:
  const std::string device_;
  rclcpp::Logger logger_;
  PacketCallback callback_;

  std::atomic_bool stop_ = false;
  std::thread thread_;

  std::mutex fd_mutex_;
  int fd_ = -1;

  mutable std::mutex stats_mutex_;
  Stats stats_;
  uint64_t last_extended_timestamp_us_ = 0;

  void Run();
  bool Open();
  void Close();
  void HandleFrame(const std::vector<uint8_t> & frame);
};

}  // namespace ateam_radio_bridge

#endif  // USB_LINK_HPP_
