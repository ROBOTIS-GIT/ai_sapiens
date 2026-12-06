// Copyright 2026 ROBOTIS CO., LTD.
// SPDX-License-Identifier: Apache-2.0

#include "torque_guard.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ai_sapiens_ankle_torque_controller
{
namespace
{
constexpr double degrees_per_radian = 57.29577951308232;
}  // namespace

bool YieldProfile::configure(
  const std::vector<double> & bins, double safety_factor, const ProfileSettings & settings)
{
  limits_.clear();
  const double end = settings.first_bin_deg + bins.size() * settings.bin_width_deg;
  if (bins.empty() || !std::isfinite(safety_factor) || safety_factor < 1.0 ||
    !std::isfinite(settings.first_bin_deg) || !std::isfinite(end) ||
    !std::isfinite(settings.bin_width_deg) || settings.bin_width_deg <= 0.0 ||
    !std::isfinite(settings.max_torque_nm) || settings.max_torque_nm <= 0.0)
  {
    return false;
  }
  settings_ = settings;
  for (double value : bins) {
    if (!std::isfinite(value) || value <= 0.0 || value > settings.max_torque_nm) {
      limits_.clear();
      return false;
    }
    // Round down to the QC080 goal register resolution after applying the requested margin.
    const double counts = value * 100.0 / safety_factor;
    const double whole_counts = std::floor(
      std::nextafter(counts, std::numeric_limits<double>::infinity()));
    if (!std::isfinite(whole_counts) || whole_counts < 1.0) {
      limits_.clear();
      return false;
    }
    limits_.push_back(whole_counts / 100.0);
  }
  return true;
}

double YieldProfile::limit(double position_rad) const
{
  if (limits_.empty() || !std::isfinite(position_rad)) {
    return 0.0;
  }
  const double angle = position_rad * degrees_per_radian;
  const double bin = (angle - settings_.first_bin_deg) / settings_.bin_width_deg;
  const double last_bin = static_cast<double>(limits_.size() - 1);
  return limits_[static_cast<size_t>(std::clamp(bin, 0.0, last_bin))];
}

std::optional<double> TorqueGuard::update(
  const YieldProfile & profile, double position_rad)
{
  const double cap = profile.limit(position_rad);
  if (cap > 0.0) {
    last_limit_ = cap;
  }
  return last_limit_;
}

}  // namespace ai_sapiens_ankle_torque_controller
