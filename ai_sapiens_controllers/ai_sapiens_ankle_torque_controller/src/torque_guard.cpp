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
constexpr double command_latency_s = 0.002;       // 1 kHz loop plus one bus period
constexpr double feedback_timeout_s = 0.010;
constexpr int tick_modulus = 32768;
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

void TorqueGuard::reset()
{
  previous_tick_ = -1;
  age_s_ = 0.0;
  armed_ = false;
  previous_limits_ = {};
}

double TorqueGuard::update(const YieldProfile & profile, double position_rad,
  double tick_ms, double readback_nm, double period_s)
{
  if (!std::isfinite(position_rad) ||
    !std::isfinite(tick_ms) || tick_ms < 0 || tick_ms >= tick_modulus ||
    std::trunc(tick_ms) != tick_ms ||
    !std::isfinite(readback_nm) || readback_nm < 0.0 || readback_nm > profile.settings().max_torque_nm + 0.005 ||
    !std::isfinite(period_s) || period_s <= 0.0 || period_s > command_latency_s)
  {
    reset();
    return 0.0;
  }

  const int tick = static_cast<int>(tick_ms);
  if (previous_tick_ < 0) {
    previous_tick_ = tick;
    return 0.0;
  }
  const int delta = (tick - previous_tick_ + tick_modulus) % tick_modulus;
  age_s_ += period_s;
  if (age_s_ >= feedback_timeout_s || delta > 10) {
    reset();
    previous_tick_ = tick;
    return 0.0;
  }
  if (delta > 0) {
    previous_tick_ = tick;
    age_s_ = 0.0;
    // A torque-enable edge can restore the EEPROM ceiling. Require a fresh zero echo
    // on startup/rearm; allow two in-flight writes during normal operation.
    if (armed_ && readback_nm > std::max(previous_limits_[0], previous_limits_[1]) + 0.005) {
      armed_ = false;
      previous_limits_ = {};
    }
    if (!armed_ && readback_nm < 0.005) {
      armed_ = true;
    }
  }
  const double cap = armed_ ? profile.limit(position_rad) : 0.0;
  if (armed_ && cap <= 0.0) {
    reset();
    return 0.0;
  }
  previous_limits_[1] = previous_limits_[0];
  previous_limits_[0] = cap;
  return cap;
}

}  // namespace ai_sapiens_ankle_torque_controller
