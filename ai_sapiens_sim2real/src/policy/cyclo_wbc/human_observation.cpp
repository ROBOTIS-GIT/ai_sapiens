// SPDX-License-Identifier: Apache-2.0
#include "ai_sapiens_sim2real/policy/cyclo_wbc/human_observation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ai_sapiens_sim2real
{
namespace
{
constexpr auto kTrackingTimeout = std::chrono::seconds(3);
}  // namespace

CycloHumanObservation::CycloHumanObservation(
  rclcpp::Node::SharedPtr node, const Sim2RealConfig & config,
  const std::vector<std::string> & joints, const SharedControlData * data)
: clock_(node->get_clock()), data_(data),
  joints_(make_source_indices_for_target(joints, config.policy_joints(), "controller", "policy")),
  defaults_(config.joint_properties().default_position)
{
  const auto cfg = config.observations()["cyclo_wbc_human"];
  const auto schema = cfg["schema"].as<std::string>();
  const bool full_body = schema == "cyclo.wbc.human.fullbody.v2";
  preview_ = schema == "cyclo.wbc.smpl24.preview.v2";
  frame_width_ = full_body ? 83 : 17;
  if (preview_) {
    const auto & names = config.policy_joints();
    const auto it = std::find(names.begin(), names.end(), "waist_yaw_joint");
    if (it == names.end()) {throw std::invalid_argument("Missing K1 waist yaw joint");}
    waist_index_ = static_cast<size_t>(it - names.begin());
  }
  if (!data || joints_.size() != 23 || !std::isfinite(config.step_dt()) ||
    std::abs(config.step_dt() - 0.02) > 1e-9 ||
    config.observations().size() != 1 ||
    (schema != "cyclo.wbc.human.v1" && !full_body && !preview_) ||
    config.action_properties().offset != defaults_)
  {
    throw std::invalid_argument("Cyclo WBC requires a 23-joint, 50 Hz human policy contract");
  }
  const std::string frame_id =
    preview_ ? "cyclo_wbc_smpl24_zup" : full_body ? "cyclo_wbc_fullbody_soma" : "cyclo_wbc_heading";
  const auto receive = [this, frame_id](const auto & msg) {
    // The bridge emits valid=false on every tick without tracking. These
    // heartbeats must neither erase the last pose nor extend its deadline.
      if (!msg->valid) {return;}
      Sample sample;
      sample.received = std::chrono::steady_clock::now();
      sample.stamp = msg->header.stamp;
      std::copy(msg->command.begin(), msg->command.end(), sample.command.begin());
      sample.valid = msg->header.stamp.sec >= 0 &&
        msg->header.stamp.nanosec < 1000000000U && msg->header.frame_id == frame_id &&
        std::all_of(msg->command.begin(), msg->command.end(), [](float x) {
            return std::isfinite(x);
    });
      if (sample.valid && preview_) {
        for (size_t i = 3; i < sample.command.size(); i += 7) {
          const Eigen::Vector4f q(sample.command[i], sample.command[i + 1], sample.command[i + 2],
            sample.command[i + 3]);
          if (std::abs(q.squaredNorm() - 1.0f) > 0.02f) {sample.valid = false; break;}
        }
      }
      if (sample.valid) {
        const auto stamp = rclcpp::Time(msg->header.stamp, clock_->get_clock_type()).nanoseconds();
        const auto now_ns = clock_->now().nanoseconds();
        sample.valid = stamp > 0 && stamp <= now_ns;
        if (sample.valid) {
          if ((now_ns - stamp) >= std::chrono::duration_cast<std::chrono::nanoseconds>(
            kTrackingTimeout).count() ||
            stamp == last_capture_ns_ ||
            (stamp < last_capture_ns_ && sample.received - last_received_ < kTrackingTimeout))
          {
            return;
          }
          last_capture_ns_ = stamp;
          last_received_ = sample.received;
        }
      }
      latest_.writeFromNonRT(sample);
    };
  const auto topic = cfg["topic"].as<std::string>();
  const auto qos = rclcpp::SensorDataQoS().keep_last(1);
  if (preview_) {
    using Preview = ai_sapiens_interfaces::msg::CycloWbcPreviewCommand;
    subscription_ = node->create_subscription<Preview>(
      topic, qos, [receive](Preview::ConstSharedPtr msg) {receive(msg);});
  } else if (full_body) {
    using FullBody = ai_sapiens_interfaces::msg::CycloWbcFullBodyCommand;
    subscription_ = node->create_subscription<FullBody>(
      topic, qos, [receive](FullBody::ConstSharedPtr msg) {receive(msg);});
  } else {
    subscription_ = node->create_subscription<Message>(
      topic, qos, [receive](Message::ConstSharedPtr msg) {receive(msg);});
  }
}

std::chrono::nanoseconds CycloHumanObservation::age(const Sample & sample) const
{
  if (!sample.valid) {return std::chrono::nanoseconds::max();}
  const auto stamp = rclcpp::Time(sample.stamp, clock_->get_clock_type());
  const auto capture_age = std::chrono::nanoseconds((clock_->now() - stamp).nanoseconds());
  if (capture_age.count() < 0) {return std::chrono::nanoseconds::max();}
  return std::max(capture_age, std::chrono::duration_cast<std::chrono::nanoseconds>(
           std::chrono::steady_clock::now() - sample.received));
}

bool CycloHumanObservation::fresh(const Sample & sample) const
{
  return data_->sensors.is_imu_usable && age(sample) < kTrackingTimeout;
}

bool CycloHumanObservation::available()
{
  return fresh(*latest_.readFromRT());
}

std::vector<float> CycloHumanObservation::compute()
{
  const auto & sample = *latest_.readFromRT();
  const auto sample_age = age(sample);
  if (!data_->sensors.is_imu_usable || sample_age >= kTrackingTimeout) {
    throw std::runtime_error("Cyclo WBC human tracking unavailable");
  }
  const float age_ms = std::chrono::duration<float, std::milli>(sample_age).count();
  if (age_ms > max_age_ms_.load(std::memory_order_relaxed)) {
    max_age_ms_.store(age_ms, std::memory_order_relaxed);
  }
  const auto & sensors = data_->sensors;
  const auto & quat = sensors.orientation;
  if (!quat.coeffs().allFinite() || std::abs(quat.squaredNorm() - 1.0f) > 0.02f) {
    throw std::runtime_error("Invalid pelvis IMU orientation");
  }
  std::vector<float> frame;
  frame.reserve(75);
  for (size_t j = 0; j < joints_.size(); ++j) {
    frame.push_back(sensors.joint_pos[joints_[j]] - defaults_[j]);
  }
  for (auto index : joints_) {
    frame.push_back(sensors.joint_vel[index]);
  }
  for (auto x : sensors.angular_velocity) {
    frame.push_back(x);
  }
  const Eigen::Vector3f gravity = -(quat.normalized().toRotationMatrix().row(2).transpose());
  for (auto x : gravity) {
    frame.push_back(x);
  }
  for (size_t j = 0; j < joints_.size(); ++j) {
    frame.push_back(data_->policy.last_action.at(j));
  }
  if (!std::all_of(frame.begin(), frame.end(), [](float v) {return std::isfinite(v);})) {
    throw std::runtime_error("Nonfinite Cyclo WBC sensor input");
  }
  history_.begin_sample();
  history_.append(frame);
  auto values = history_.frames();
  const auto & command = sample.command;
  const auto end = command.begin() + 5 * frame_width_;
  const auto stamp = rclcpp::Time(sample.stamp, clock_->get_clock_type()).nanoseconds();
  if (preview_) {
    // Age the window from the newest capture, including transport delay and mode re-entry.
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(sample_age).count();
    const size_t held = std::min<int64_t>(9, (ms + 10) / 20);
    for (size_t k = 0; k < 10; ++k) {
      const auto begin = command.begin() + 168 * std::min<size_t>(k + held, 9);
      values.insert(values.end(), begin, begin + 168);
    }
    previous_alignment_ = alignment_yaw_;
    if (!alignment_yaw_) {
      const float * r = values.data() + 750 + 3;
      const auto pelvis = Eigen::Quaternionf(r[0], r[1], r[2],
          r[3]).normalized().toRotationMatrix();
      // Robot-forward is SMPL +Z in the Rz(90) Rx(90) rest convention.
      const auto robot = quat.normalized().toRotationMatrix();
      alignment_yaw_ = std::atan2(pelvis(1, 2), pelvis(0, 2)) -
        std::atan2(robot(1, 0), robot(0, 0));
    }
    const Eigen::Quaternionf torso = Eigen::AngleAxisf(*alignment_yaw_, Eigen::Vector3f::UnitZ()) *
      quat.normalized() * Eigen::AngleAxisf(sensors.joint_pos[joints_[waist_index_]],
        Eigen::Vector3f::UnitZ());
    values.insert(values.end(), {torso.w(), torso.x(), torso.y(), torso.z()});
    return values;
  }
  if (stamp != last_used_capture_ns_) {
    values.insert(values.end(), command.begin(), end);
    last_used_capture_ns_ = stamp;
    first_used_at_ = std::chrono::steady_clock::now();
  } else {
    // Age one command frame at a time during a hold. A single missed packet
    // must not discard the four still-relevant frames of actual motion.
    constexpr size_t pose_width = 13;
    constexpr int frame_count = 5;
    const auto elapsed = std::chrono::steady_clock::now() - first_used_at_;
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(elapsed).count();
    const auto held = std::clamp<int>(static_cast<int>((ms + 10) / 20), 1, frame_count);
    values.insert(values.end(), command.begin() + held * frame_width_, end);
    const auto last_frame = end - frame_width_;
    for (int i = 0; i < held; ++i) {
      values.insert(values.end(), last_frame, last_frame + pose_width);
      values.insert(values.end(), 4, 0.0f);
      values.insert(values.end(), last_frame + 17, end);
    }
  }
  return values;
}
}  // namespace ai_sapiens_sim2real
