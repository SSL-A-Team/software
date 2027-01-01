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

#include "cobs.hpp"

#include <algorithm>

namespace ateam_radio_bridge::cobs
{

std::vector<uint8_t> Encode(std::span<const uint8_t> data)
{
  std::vector<uint8_t> out;
  out.reserve(data.size() + data.size() / 254 + 2);
  std::size_t code_index = 0;
  out.push_back(0);
  uint8_t code = 1;
  for (const uint8_t b : data) {
    if (b == 0) {
      out[code_index] = code;
      code_index = out.size();
      out.push_back(0);
      code = 1;
      continue;
    }
    out.push_back(b);
    ++code;
    if (code == 0xFF) {
      out[code_index] = code;
      code_index = out.size();
      out.push_back(0);
      code = 1;
    }
  }
  out[code_index] = code;
  return out;
}

std::optional<std::vector<uint8_t>> Decode(std::span<const uint8_t> frame)
{
  if (std::ranges::find(frame, 0) != frame.end()) {
    return std::nullopt;
  }
  std::vector<uint8_t> out;
  out.reserve(frame.size());
  std::size_t i = 0;
  while (i < frame.size()) {
    const uint8_t code = frame[i];
    if (i + code > frame.size()) {
      return std::nullopt;
    }
    const auto block = frame.subspan(i + 1, code - 1);
    out.insert(out.end(), block.begin(), block.end());
    i += code;
    if (code != 0xFF && i < frame.size()) {
      out.push_back(0);
    }
  }
  return out;
}

}  // namespace ateam_radio_bridge::cobs
