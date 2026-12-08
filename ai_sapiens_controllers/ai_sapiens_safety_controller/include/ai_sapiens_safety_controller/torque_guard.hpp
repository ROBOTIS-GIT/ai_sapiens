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

#ifndef AI_SAPIENS_SAFETY_CONTROLLER__TORQUE_GUARD_HPP_
#define AI_SAPIENS_SAFETY_CONTROLLER__TORQUE_GUARD_HPP_

#include <optional>
#include <vector>

namespace ai_sapiens_safety_controller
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
  bool configure(
    const std::vector<double> & bins, double safety_factor,
    const ProfileSettings & settings);
  double limit(double position_rad) const;
  double minimum_limit() const;

private:
  ProfileSettings settings_{};
  std::vector<double> limits_;
};

class TorqueGuard
{
public:
  bool has_limit() const {return last_limit_.has_value();}
  std::optional<double> update(const YieldProfile & profile, double position_rad);

private:
  std::optional<double> last_limit_;
};

}  // namespace ai_sapiens_safety_controller

#endif  // AI_SAPIENS_SAFETY_CONTROLLER__TORQUE_GUARD_HPP_
