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

#include "usb_link.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <limits>
#include <span>
#include <stdexcept>

#include "cobs.hpp"
#include "rnp_packet_helpers.hpp"

namespace ateam_radio_bridge
{

namespace
{
constexpr auto kReopenPeriod = std::chrono::milliseconds(500);
constexpr int kPollTimeoutMs = 100;
// give up on a board that stops reading, so it can't hold the port
constexpr auto kSendTimeout = std::chrono::milliseconds(100);
// a frame longer than the largest packet plus COBS overhead is garbage
constexpr std::size_t kMaxFrameSize = sizeof(RadioPacket) + sizeof(RadioPacket) / 254 + 2;
}  // namespace

UsbLink::UsbLink(std::string device, rclcpp::Logger logger, PacketCallback callback)
: device_(std::move(device)),
  logger_(std::move(logger)),
  callback_(std::move(callback))
{
  thread_ = std::thread(&UsbLink::Run, this);
}

UsbLink::~UsbLink()
{
  stop_ = true;
  if (thread_.joinable()) {
    thread_.join();
  }
  Close();
}

bool UsbLink::Send(const RadioPacket & packet)
{
  const auto size = sizeof(RadioHeader) + packet.header.data_length;
  const auto encoded = cobs::Encode({reinterpret_cast<const uint8_t *>(&packet), size});
  // a leading delimiter ends any partial frame the board holds
  std::vector<uint8_t> frame;
  frame.reserve(encoded.size() + 2);
  frame.push_back(0);
  frame.insert(frame.end(), encoded.begin(), encoded.end());
  frame.push_back(0);

  std::lock_guard lock(fd_mutex_);
  if (fd_ < 0) {
    return false;
  }
  const auto deadline = std::chrono::steady_clock::now() + kSendTimeout;
  std::size_t written = 0;
  while (written < frame.size()) {
    const auto n = ::write(fd_, frame.data() + written, frame.size() - written);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN) {
        if (std::chrono::steady_clock::now() >= deadline) {
          // the next frame's leading delimiter resyncs the board
          RCLCPP_WARN(logger_, "USB link %s: write timed out; the board is not reading",
            device_.c_str());
          return false;
        }
        pollfd p{fd_, POLLOUT, 0};
        ::poll(&p, 1, 10);
        continue;
      }
      RCLCPP_WARN(logger_, "USB link %s: write failed: %s", device_.c_str(), std::strerror(errno));
      return false;
    }
    written += static_cast<std::size_t>(n);
  }
  std::lock_guard stats_lock(stats_mutex_);
  ++stats_.tx_packets;
  return true;
}

UsbLink::Stats UsbLink::GetStats() const
{
  std::lock_guard lock(stats_mutex_);
  return stats_;
}

void UsbLink::ResetMaxTimestampStep()
{
  std::lock_guard lock(stats_mutex_);
  stats_.max_timestamp_step_us = 0;
}

bool UsbLink::Open()
{
  const int fd = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    return false;
  }
  termios tio{};
  if (::tcgetattr(fd, &tio) == 0) {
    ::cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    ::tcsetattr(fd, TCSANOW, &tio);
  }
  // the board starts streaming on DTR; open raises it, but be explicit
  int dtr = TIOCM_DTR | TIOCM_RTS;
  ::ioctl(fd, TIOCMBIS, &dtr);
  {
    std::lock_guard lock(fd_mutex_);
    fd_ = fd;
  }
  {
    std::lock_guard lock(stats_mutex_);
    stats_.port_open = true;
    ++stats_.reopens;
  }
  last_extended_timestamp_us_ = 0;
  RCLCPP_INFO(logger_, "USB link: opened %s", device_.c_str());
  return true;
}

void UsbLink::Close()
{
  std::lock_guard lock(fd_mutex_);
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
    std::lock_guard stats_lock(stats_mutex_);
    stats_.port_open = false;
  }
}

void UsbLink::Run()
{
  std::vector<uint8_t> frame;
  std::array<uint8_t, 4096> buffer;
  bool warned_missing = false;

  while (!stop_) {
    if (!Open()) {
      if (!warned_missing) {
        RCLCPP_WARN(logger_, "USB link: cannot open %s (%s); retrying", device_.c_str(),
          std::strerror(errno));
        warned_missing = true;
      }
      std::this_thread::sleep_for(kReopenPeriod);
      continue;
    }
    warned_missing = false;
    // bytes before the first delimiter are the tail of a frame we missed
    bool synced = false;
    frame.clear();

    while (!stop_) {
      int fd;
      {
        std::lock_guard lock(fd_mutex_);
        fd = fd_;
      }
      pollfd p{fd, POLLIN, 0};
      const int ready = ::poll(&p, 1, kPollTimeoutMs);
      if (ready < 0 && errno != EINTR) {
        break;
      }
      if (ready <= 0) {
        continue;
      }
      if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        RCLCPP_WARN(logger_, "USB link: %s closed (board reset or unplugged)", device_.c_str());
        break;
      }
      const auto n = ::read(fd, buffer.data(), buffer.size());
      if (n < 0) {
        if (errno == EAGAIN || errno == EINTR) {
          continue;
        }
        RCLCPP_WARN(logger_, "USB link: read from %s failed: %s", device_.c_str(),
          std::strerror(errno));
        break;
      }
      if (n == 0) {
        RCLCPP_WARN(logger_, "USB link: %s returned EOF", device_.c_str());
        break;
      }
      {
        std::lock_guard lock(stats_mutex_);
        stats_.rx_bytes += static_cast<uint64_t>(n);
      }
      for (ssize_t i = 0; i < n; ++i) {
        const uint8_t b = buffer[i];
        if (b != 0) {
          if (frame.size() < kMaxFrameSize) {
            frame.push_back(b);
          } else if (synced) {
            // runaway frame: count once, then drop bytes to the next delimiter
            synced = false;
            std::lock_guard lock(stats_mutex_);
            ++stats_.framing_errors;
          }
          continue;
        }
        if (synced && !frame.empty()) {
          HandleFrame(frame);
        }
        synced = true;
        frame.clear();
      }
    }
    Close();
    if (!stop_) {
      std::this_thread::sleep_for(kReopenPeriod);
    }
  }
}

void UsbLink::HandleFrame(const std::vector<uint8_t> & frame)
{
  const auto decoded = cobs::Decode(frame);
  auto framing_error = [this] {
      std::lock_guard lock(stats_mutex_);
      ++stats_.framing_errors;
    };
  if (!decoded || decoded->size() < sizeof(RadioHeader) || decoded->size() > sizeof(RadioPacket)) {
    framing_error();
    return;
  }

  RadioPacket packet{};
  std::memcpy(&packet, decoded->data(), decoded->size());
  if (packet.header.data_length != decoded->size() - sizeof(RadioHeader)) {
    framing_error();
    return;
  }
  try {
    if (GetPacketSize(packet.header.command_code) != decoded->size()) {
      framing_error();
      return;
    }
  } catch (const std::invalid_argument &) {
    framing_error();
    return;
  }
  if (!HasCorrectCRC(packet)) {
    std::lock_guard lock(stats_mutex_);
    ++stats_.crc_errors;
    return;
  }

  {
    std::lock_guard lock(stats_mutex_);
    ++stats_.rx_packets;
    if (packet.header.command_code == CC_CONTROL_DEBUG_TELEMETRY) {
      const auto & ext = packet.data.extended_telemetry;
      const uint64_t ts = (static_cast<uint64_t>(ext.timestamp_us_hi) << 32) | ext.timestamp_us_lo;
      if (last_extended_timestamp_us_ != 0 && ts > last_extended_timestamp_us_) {
        const auto step = static_cast<uint32_t>(std::min<uint64_t>(ts - last_extended_timestamp_us_,
          std::numeric_limits<uint32_t>::max()));
        stats_.max_timestamp_step_us = std::max(stats_.max_timestamp_step_us, step);
        if (step > kGapThresholdUs) {
          ++stats_.timestamp_gaps;
        }
      }
      last_extended_timestamp_us_ = ts;
    }
  }

  callback_(packet);
}

}  // namespace ateam_radio_bridge
