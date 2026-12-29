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

#ifndef TYPES__WORLD_HPP_
#define TYPES__WORLD_HPP_

#include <algorithm>

#include "ball.hpp"
#include "robot.hpp"

namespace ateam_vision_filter
{

struct World
{
  Ball ball;
  std::array<Robot, 16> blue_robots;
  std::array<Robot, 16> yellow_robots;

  World inverted() const
  {
    World res;
    res.ball = ball.inverted();
    std::ranges::transform(blue_robots, res.blue_robots.begin(),
      [](const auto & r){
        return r.inverted();
      });
    std::ranges::transform(yellow_robots, res.yellow_robots.begin(),
      [](const auto & r){
        return r.inverted();
      });
    return res;
  }
};

}  // namespace ateam_vision_filter

#endif  // TYPES__WORLD_HPP_
