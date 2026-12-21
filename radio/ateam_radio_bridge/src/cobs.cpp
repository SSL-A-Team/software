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

std::vector<uint8_t> Encode(const uint8_t * data, std::size_t size)
{
  std::vector<uint8_t> out;
  out.reserve(size + size / 254 + 2);
  std::size_t code_index = out.size();
  out.push_back(0);
  uint8_t code = 1;
  for (std::size_t i = 0; i < size; ++i) {
    if (data[i] == 0) {
      out[code_index] = code;
      code_index = out.size();
      out.push_back(0);
      code = 1;
      continue;
    }
    out.push_back(data[i]);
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

std::optional<std::vector<uint8_t>> Decode(const uint8_t * data, std::size_t size)
{
  // 0x00 is the delimiter, so it never appears inside a frame
  if (std::find(data, data + size, 0) != data + size) {
    return std::nullopt;
  }
  std::vector<uint8_t> out;
  out.reserve(size);
  std::size_t i = 0;
  while (i < size) {
    const uint8_t code = data[i];
    if (i + code > size) {
      // a block running past the end
      return std::nullopt;
    }
    for (uint8_t k = 1; k < code; ++k) {
      out.push_back(data[i + k]);
    }
    i += code;
    if (code != 0xFF && i < size) {
      out.push_back(0);
    }
  }
  return out;
}

}  // namespace ateam_radio_bridge::cobs
