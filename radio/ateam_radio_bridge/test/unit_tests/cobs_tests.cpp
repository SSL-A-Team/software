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

#include <cobs.hpp>

#include <vector>

using ateam_radio_bridge::cobs::Decode;
using ateam_radio_bridge::cobs::Encode;
using Bytes = std::vector<uint8_t>;

namespace
{
Bytes EncodeVec(const Bytes & in) {return Encode(in.data(), in.size());}
}  // namespace

// Reference vectors from Cheshire and Baker's COBS paper (as listed on Wikipedia)
TEST(Cobs, KnownVectors)
{
  EXPECT_EQ(EncodeVec({0x00}), (Bytes{0x01, 0x01}));
  EXPECT_EQ(EncodeVec({0x00, 0x00}), (Bytes{0x01, 0x01, 0x01}));
  EXPECT_EQ(EncodeVec({0x00, 0x11, 0x00}), (Bytes{0x01, 0x02, 0x11, 0x01}));
  EXPECT_EQ(EncodeVec({0x11, 0x22, 0x00, 0x33}), (Bytes{0x03, 0x11, 0x22, 0x02, 0x33}));
  EXPECT_EQ(EncodeVec({0x11, 0x22, 0x33, 0x44}), (Bytes{0x05, 0x11, 0x22, 0x33, 0x44}));
  EXPECT_EQ(EncodeVec({0x11, 0x00, 0x00, 0x00}), (Bytes{0x02, 0x11, 0x01, 0x01, 0x01}));
}

TEST(Cobs, LongRunsWithoutZeros)
{
  Bytes in(254);
  for (std::size_t i = 0; i < in.size(); ++i) {
    in[i] = static_cast<uint8_t>(i % 255 + 1);
  }
  const auto out = EncodeVec(in);
  ASSERT_EQ(out.size(), 256u);
  EXPECT_EQ(out[0], 0xFF);
  EXPECT_EQ(out[255], 0x01);
  EXPECT_EQ(Decode(out.data(), out.size()), in);
}

TEST(Cobs, RoundTrip)
{
  for (std::size_t len : {0u, 1u, 7u, 253u, 254u, 255u, 256u, 600u, 1032u}) {
    for (int pattern = 0; pattern < 3; ++pattern) {
      Bytes in(len);
      for (std::size_t i = 0; i < len; ++i) {
        in[i] = pattern == 0 ? 0 : pattern == 1 ? static_cast<uint8_t>(i * 37 + 1) :
          static_cast<uint8_t>((i % 300 == 0) ? 0 : 0xA5);
      }
      const auto encoded = EncodeVec(in);
      for (auto b : encoded) {
        ASSERT_NE(b, 0) << "len " << len << " pattern " << pattern;
      }
      const auto decoded = Decode(encoded.data(), encoded.size());
      ASSERT_TRUE(decoded.has_value());
      EXPECT_EQ(*decoded, in) << "len " << len << " pattern " << pattern;
    }
  }
}

TEST(Cobs, RejectsMalformed)
{
  const Bytes zero_inside{0x03, 0x11, 0x00};
  EXPECT_FALSE(Decode(zero_inside.data(), zero_inside.size()).has_value());
  const Bytes runs_past_end{0x05, 0x11, 0x22};
  EXPECT_FALSE(Decode(runs_past_end.data(), runs_past_end.size()).has_value());
}
