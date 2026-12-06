// Copyright 2026 ROBOTIS CO., LTD.
// SPDX-License-Identifier: Apache-2.0

#ifndef AI_SAPIENS_ANKLE_TORQUE_CONTROLLER__TORQUE_GUARD_HPP_
#define AI_SAPIENS_ANKLE_TORQUE_CONTROLLER__TORQUE_GUARD_HPP_

#include <optional>
#include <vector>

namespace ai_sapiens_ankle_torque_controller
{

struct ProfileSettings
{
  double first_bin_deg;
  double bin_width_deg;
  double max_torque_nm;
};

class YieldProfile
{
public:
  bool configure(const std::vector<double> & bins, double safety_factor, const ProfileSettings & settings);
  double limit(double position_rad) const;

private:
  ProfileSettings settings_{};
  std::vector<double> limits_;
};

class TorqueGuard
{
public:
  std::optional<double> update(const YieldProfile & profile, double position_rad);

private:
  std::optional<double> last_limit_;
};

}  // namespace ai_sapiens_ankle_torque_controller

#endif  // AI_SAPIENS_ANKLE_TORQUE_CONTROLLER__TORQUE_GUARD_HPP_
