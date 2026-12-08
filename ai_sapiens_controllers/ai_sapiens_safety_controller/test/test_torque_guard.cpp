// Copyright 2026 ROBOTIS CO., LTD.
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
//
// Author: Woojin Wie

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "ai_sapiens_safety_controller/torque_guard.hpp"

using ai_sapiens_safety_controller::TorqueGuard;
using ai_sapiens_safety_controller::YieldProfile;

namespace
{
constexpr double nan_value = std::numeric_limits<double>::quiet_NaN();
constexpr ai_sapiens_safety_controller::ProfileSettings settings{
  -47, 1, 96.33};
constexpr double rad = 0.017453292519943295;
}  // namespace

TEST(YieldProfile, RejectsMissingInvalidAndUnsafeParameters)
{
  YieldProfile p;
  std::vector<double> bins(94, 10.0);
  EXPECT_FALSE(p.configure({}, 1, settings));
  EXPECT_FALSE(p.configure(bins, 0.99, settings));
  EXPECT_FALSE(p.configure(bins, nan_value, settings));
  EXPECT_FALSE(p.configure(bins, 2000, settings));
  for (double value : {0.0, 0.009, -1.0, 100.0, nan_value}) {
    bins[40] = value;
    EXPECT_FALSE(p.configure(bins, 1, settings));
    EXPECT_EQ(p.limit(0), 0);
  }
}

TEST(YieldProfile, UsesMeasuredAngleBinAndRoundsDown)
{
  YieldProfile p;
  std::vector<double> bins(94, 20.0);
  bins[48] = 10.01;
  bins.back() = 4.5;
  ASSERT_TRUE(p.configure(bins, 1.5, settings));
  EXPECT_DOUBLE_EQ(p.minimum_limit(), 3);
  EXPECT_DOUBLE_EQ(p.limit(0), 13.33);
  EXPECT_DOUBLE_EQ(p.limit(1.25 * rad), 6.67);
  EXPECT_DOUBLE_EQ(p.limit(2.25 * rad), 13.33);
  EXPECT_DOUBLE_EQ(p.limit(47 * rad), 3);
  EXPECT_DOUBLE_EQ(p.limit(-47 * rad), 13.33);
  for (double angle_deg : {47.01, 55.0, 90.0}) {
    EXPECT_DOUBLE_EQ(p.limit(angle_deg * rad), 3);
    EXPECT_DOUBLE_EQ(p.limit(-angle_deg * rad), 13.33);
  }
  EXPECT_EQ(p.limit(nan_value), 0);
}

TEST(TorqueGuard, AcceptsRepeatedAnglesAndHoldsLastLimitForInvalidAngles)
{
  YieldProfile p;
  std::vector<double> bins(94, 20.0);
  bins[48] = 7.5;
  ASSERT_TRUE(p.configure(bins, 1, settings));
  TorqueGuard g;
  const double next_angle = 1.25 * rad;
  EXPECT_FALSE(g.update(p, nan_value).has_value());
  ASSERT_EQ(g.update(p, 0), 20.0);
  for (int i = 0; i < 500; ++i) {
    EXPECT_EQ(g.update(p, 0), 20.0);
  }
  EXPECT_EQ(g.update(p, next_angle), 7.5);

  const double inf = std::numeric_limits<double>::infinity();
  for (double angle : {nan_value, inf, -inf}) {
    EXPECT_EQ(g.update(p, angle), 7.5);
  }
  EXPECT_EQ(g.update(p, 0), 20.0);
}

TEST(YieldProfile, AcceptsDifferentModelGridAndTorqueRating)
{
  YieldProfile p;
  ai_sapiens_safety_controller::ProfileSettings other{-50, 5, 60};
  std::vector<double> bins(20, 18);
  bins[10] = 7;
  ASSERT_TRUE(p.configure(bins, 1, other));
  EXPECT_DOUBLE_EQ(p.minimum_limit(), 7);
  EXPECT_DOUBLE_EQ(p.limit(.03), 7);
  EXPECT_DOUBLE_EQ(p.limit(-.5), 18);
  EXPECT_DOUBLE_EQ(p.limit(.9), 18);
  other.bin_width_deg = 0;
  EXPECT_FALSE(p.configure(bins, 1, other));
}
