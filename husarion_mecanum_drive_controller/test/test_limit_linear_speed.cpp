// Copyright 2026 Husarion S.A.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "husarion_mecanum_drive_controller/speed_limiter.hpp"

using husarion_mecanum_drive_controller::limit_linear_speed;

TEST(LimitLinearSpeed, ScalesDiagonalAndKeepsDirection)
{
  double x = 0.8, y = -0.4;
  limit_linear_speed(x, y, 0.8);
  EXPECT_NEAR(std::hypot(x, y), 0.8, 1e-9);
  EXPECT_NEAR(y / x, -0.5, 1e-9);
}

TEST(LimitLinearSpeed, LeavesSpeedWithinLimit)
{
  double x = -0.8, y = 0.0;
  limit_linear_speed(x, y, 0.8);
  EXPECT_DOUBLE_EQ(x, -0.8);
  EXPECT_DOUBLE_EQ(y, 0.0);
}

TEST(LimitLinearSpeed, ZeroLimitStops)
{
  double x = 0.3, y = 0.3;
  limit_linear_speed(x, y, 0.0);
  EXPECT_DOUBLE_EQ(x, 0.0);
  EXPECT_DOUBLE_EQ(y, 0.0);
}

TEST(LimitLinearSpeed, NanDisablesLimit)
{
  double x = 2.0, y = 2.0;
  limit_linear_speed(x, y, std::numeric_limits<double>::quiet_NaN());
  EXPECT_DOUBLE_EQ(x, 2.0);
  EXPECT_DOUBLE_EQ(y, 2.0);
}
