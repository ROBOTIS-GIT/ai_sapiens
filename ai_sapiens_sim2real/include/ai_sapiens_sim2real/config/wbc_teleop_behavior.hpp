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

#ifndef AI_SAPIENS_SIM2REAL__CONFIG__WBC_TELEOP_BEHAVIOR_HPP_
#define AI_SAPIENS_SIM2REAL__CONFIG__WBC_TELEOP_BEHAVIOR_HPP_

#include <filesystem>
#include <string>
#include <vector>

#include "ai_sapiens_sim2real/config/action_transition_config.hpp"

namespace ai_sapiens_sim2real
{

// A kind: wbc_teleop state resolved from the root config: a whole-body
// teleoperation policy (GR00T SONIC encoder/decoder family, MorphMimic) that
// sim2real runs itself, fed by an operator device relay's reference stream.
struct WbcTeleopBehavior
{
  std::string name;
  std::string model{"sonic"};          // "sonic": GEAR-SONIC; "morph": MorphMimic;
  std::filesystem::path model_dir;     // the model's WBC deployment folder
  // optional: true lets sim2real start without the model asset; the state is
  // then unavailable and its selection is rejected.
  bool optional{false};
  bool available{true};
  // "operator": a device relay's reference window drives POSE (PICO teleop).
  // "latent": external motion tokens (ai_sapiens_interfaces/WbcLatentCommand, for
  // example a VLA) drive the SONIC decoder; no operator device is required.
  // "motion": a generated robot motion (trajectory_msgs/JointTrajectory windows, for
  // example from Motion Mamba) drives the SONIC robot encoder; no operator device.
  std::string input{"operator"};
  std::string reference_topic;         // operator: std_msgs/Float64MultiArray from the device
                                       // relay (smpl_reference: sonic, human_reference:
                                       // morph); latent: the WbcLatentCommand topic;
                                       // motion: the JointTrajectory topic
  std::string teleop_source;           // root teleop_sources entry (required for operator)
  // Every policy step's token (ai_sapiens_interfaces/WbcLatent) for SONIC models;
  // empty disables it.
  std::string latent_topic{"/ai_sapiens/wbc/latent"};
  std::string on_loss;                 // state requested when the operator session ends
  double policy_dt{0.02};              // the contract's 50 Hz policy rate
  // Defaults follow the WBC deployments (K1_WBC_* of each deploy branch); a state
  // sets what its model's deployment ran with.
  double ramp_seconds{1.5};            // action ramp after entry (K1_WBC_RAMP_SECONDS, 0: none)
  double mode_transition_seconds{2.0};  // IDLE <-> POSE blend (K1_WBC_MODE_TRANSITION_SECONDS)
  // How the blend runs: "crossfade" from the previous target (GR00T WBC server) or
  // "initial_offset": the live target plus the switch-time difference, decaying
  // (MorphMimic guard), which passes the policy's corrections through at once.
  // Empty: the model's own (SONIC crossfade, MorphMimic initial_offset).
  std::string mode_transition;
  double reference_timeout{0.2};       // POSE needs a reference this fresh, else IDLE;
                                       // LATENT holds the last token this long,
                                       // MOTION the last received frame
  // input: motion. true: a motion that ends (or whose generator stalls) requests
  // on_loss instead of returning to the model's stand; the state is entered again
  // for the next motion.
  bool exit_after_motion{false};
  // Per-joint target slew limit in K1 order (K1_WBC_ACTIVE_TARGET_SLEW_RATES_RAD_S),
  // applied when enforce_slew_limits (K1_WBC_ENFORCE_ACTIVE_TARGET_SLEW_LIMITS).
  std::vector<double> slew_rates;
  bool enforce_slew_limits{true};
  // Estimated effort check (K1_WBC_ENFORCE_ESTIMATED_EFFORT).
  bool enforce_effort_limit{true};
  // Entry: "transition" blends the previous command into the policy target over
  // policy_action_transition (sim2real's policy entry). "initial_offset" (MorphMimic
  // K1_MORPH_STARTUP_METHOD) follows the live target plus the entry-time difference
  // to the measured posture, decaying over startup_seconds.
  std::string startup{"transition"};
  double startup_seconds{3.0};         // K1_WBC_TRANSITION_SECONDS
  // Entered while the operator is already in POSE (back from Velocity): run the
  // model's stand (IDLE) this long, then cross into POSE over mode_transition_seconds,
  // so the robot settles before it follows the operator. Default (negative): the
  // entry's own length (startup_seconds for initial_offset, else the transition).
  double pose_entry_hold_seconds{-1.0};
  // In POSE, a reference gap up to this long keeps POSE on the last window
  // (MorphMimic ages it onto its newest frame; SONIC replays it as it is)
  // instead of falling back to the stand; IDLE <-> POSE
  // otherwise follows the operator. Entering POSE still needs a reference younger
  // than reference_timeout. Short PICO / relay gaps (0.3-0.7 s, 2026-12-02 robot)
  // restarted the stand crossfade at every gap.
  double reference_hold_seconds{1.0};
  // Entry from a moving robot is rejected (teleop_robot_moving): the fastest joint
  // (rad/s), the base angular speed (rad/s) and the largest normalized operator velocity
  // command must all be at most these. Reselecting the state retries. In simulation a
  // standing K1 reads 0.0 rad/s, 0.1-0.4 rad/s one second after the stick is released and
  // 1.5-5 rad/s while walking (base 0.15-0.3 rad/s): entry needs a robot that has stopped.
  double entry_max_joint_speed{0.5};
  double entry_max_angular_speed{0.15};
  double entry_max_command{0.05};
  ActionTransitionConfig action_transition;
};

}  // namespace ai_sapiens_sim2real

#endif  // AI_SAPIENS_SIM2REAL__CONFIG__WBC_TELEOP_BEHAVIOR_HPP_
