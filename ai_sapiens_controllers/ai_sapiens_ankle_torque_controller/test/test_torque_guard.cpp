// Copyright 2026 ROBOTIS CO., LTD.
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "torque_guard.hpp"

using ai_sapiens_ankle_torque_controller::TorqueGuard;
using ai_sapiens_ankle_torque_controller::YieldProfile;

namespace
{
constexpr double nan_value = std::numeric_limits<double>::quiet_NaN();
constexpr ai_sapiens_ankle_torque_controller::ProfileSettings settings{
  -47, 1, 96.33};
constexpr double dt = 0.001;
constexpr double rad = 0.017453292519943295;
}  // namespace

TEST(YieldProfile, RejectsMissingInvalidAndUnsafeParameters)
{
  YieldProfile p;
  std::vector<double> bins(94, 10.0);
  EXPECT_FALSE(p.configure({}, 1, settings));
  EXPECT_FALSE(p.configure(bins, 0.99, settings));
  EXPECT_FALSE(p.configure(bins, nan_value, settings));
  for (double value : {0.0, -1.0, 100.0, nan_value}) {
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

TEST(TorqueGuard, RequiresFreshZeroEchoAndHandlesWrapAndReenable)
{
  YieldProfile p;
  TorqueGuard g;
  ASSERT_TRUE(p.configure(std::vector<double>(94, 12.0), 1, settings));
  EXPECT_EQ(g.update(p, 0, 32766, 0, dt), 0);
  EXPECT_EQ(g.update(p, 0, 32767, 96.33, dt), 0);
  EXPECT_EQ(g.update(p, 0, 0, 0, dt), 12);
  EXPECT_EQ(g.update(p, 0, 1, 12, dt), 12);
  EXPECT_EQ(g.update(p, 0, 2, 96.33, dt), 0);
  EXPECT_EQ(g.update(p, 0, 3, 96.33, dt), 0);
  EXPECT_EQ(g.update(p, 0, 4, 0, dt), 12);
  EXPECT_EQ(g.update(p, 0, 2, 12, dt), 0);
}

TEST(TorqueGuard, InvalidOrFrozenFeedbackClosesAndMustRearm)
{
  YieldProfile p;
  ASSERT_TRUE(p.configure(std::vector<double>(94, 10.0), 1, settings));
  TorqueGuard g;
  auto arm = [&]() {
      g.reset();
      EXPECT_EQ(g.update(p, 0, 0, 0, dt), 0);
      EXPECT_EQ(g.update(p, 0, 1, 0, dt), 10);
    };
  arm();
  for (int i = 0; i < 9; ++i) {
    EXPECT_EQ(g.update(p, 0, 1, 10, dt), 10);
  }
  EXPECT_EQ(g.update(p, 0, 1, 10, dt), 0);
  EXPECT_EQ(g.update(p, 0, 2, 10, dt), 0);
  EXPECT_EQ(g.update(p, 0, 3, 0, dt), 10);
  const double inf = std::numeric_limits<double>::infinity();
  for (double angle : {nan_value, inf, -inf}) {
    arm();
    EXPECT_EQ(g.update(p, angle, 2, 10, dt), 0);
  }
  arm();
  EXPECT_EQ(g.update(p, 0, 2, nan_value, dt), 0);
  arm();
  EXPECT_EQ(g.update(p, 0, 2, 10, 0.0021), 0);
}

TEST(YieldProfile, AcceptsDifferentModelGridAndTorqueRating)
{
  YieldProfile p;
  ai_sapiens_ankle_torque_controller::ProfileSettings other{-50, 5, 60};
  std::vector<double> bins(20, 18);
  bins[10] = 7;
  ASSERT_TRUE(p.configure(bins, 1, other));
  EXPECT_DOUBLE_EQ(p.limit(.03), 7);
  EXPECT_DOUBLE_EQ(p.limit(-.5), 18);
  EXPECT_DOUBLE_EQ(p.limit(.9), 18);
  other.bin_width_deg = 0;
  EXPECT_FALSE(p.configure(bins, 1, other));
}
