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

#ifndef COBS_HPP_
#define COBS_HPP_

#include <cstdint>
#include <optional>
#include <vector>

namespace ateam_radio_bridge::cobs
{

// Consistent overhead byte stuffing, as the control board's usb_link frames
// packets: the encoded frame holds no 0x00, so 0x00 delimits frames.

/// Encode `data`. The result carries no delimiter.
std::vector<uint8_t> Encode(const uint8_t * data, std::size_t size);

/// Decode one frame (without its delimiter). Empty optional if malformed.
std::optional<std::vector<uint8_t>> Decode(const uint8_t * data, std::size_t size);

}  // namespace ateam_radio_bridge::cobs

#endif  // COBS_HPP_
