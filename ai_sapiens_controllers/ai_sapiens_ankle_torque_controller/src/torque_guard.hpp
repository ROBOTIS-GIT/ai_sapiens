// Copyright 2026 ROBOTIS CO., LTD.
// SPDX-License-Identifier: Apache-2.0

#ifndef AI_SAPIENS_ANKLE_TORQUE_CONTROLLER__TORQUE_GUARD_HPP_
#define AI_SAPIENS_ANKLE_TORQUE_CONTROLLER__TORQUE_GUARD_HPP_

#include <array>
#include <vector>

namespace ai_sapiens_ankle_torque_controller
{

struct ProfileSettings
{
  double first_bin_deg;
  double bin_width_deg;
  double max_velocity_rad_s;
  double max_torque_nm;
};

class YieldProfile
{
public:
  bool configure(const std::vector<double> & bins, double safety_factor, const ProfileSettings & settings);
  const ProfileSettings & settings() const {return settings_;}
  double limit(double position_rad, double feedback_age_s) const;

private:
  ProfileSettings settings_{};
  std::vector<double> limits_;
};

class TorqueGuard
{
public:
  double update(const YieldProfile & profile, double position_rad, double velocity_rad_s,
    double tick_ms, double readback_nm, double period_s);
  void reset();

private:
  int previous_tick_{-1};
  double age_s_{0.0};
  bool armed_{false};
  std::array<double, 2> previous_limits_{};
};

}  // namespace ai_sapiens_ankle_torque_controller

#endif  // AI_SAPIENS_ANKLE_TORQUE_CONTROLLER__TORQUE_GUARD_HPP_
