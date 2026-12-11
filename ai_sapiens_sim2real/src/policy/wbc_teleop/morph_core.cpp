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

// The math follows the MorphMimic native engine (ai_sapiens_groot_wbc
// morph_mimic branch, build_context/native/morph_core.h and policy_engine.h)
// term for term; test_wbc_teleop.cpp checks it against that core and the
// deployment's Python reference on recorded inputs.

#include "ai_sapiens_sim2real/policy/wbc_teleop/morph_core.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>

namespace ai_sapiens_sim2real::wbc_teleop
{
namespace
{

// ---- quaternion helpers (morph_core.h) ----

Quat mul(const Quat & a, const Quat & b)
{
  return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

Quat inv(const Quat & q) {return {q[0], -q[1], -q[2], -q[3]};}

Quat readq(const double * p) {return {p[0], p[1], p[2], p[3]};}

// Rejects a quaternion more than 5 % off unit norm, as the native core does.
Quat unit(Quat q)
{
  double n = 0.0;
  for (double x : q) {
    n += x * x;
  }
  if (!std::isfinite(n) || std::abs(std::sqrt(n) - 1.0) > 0.05) {
    throw std::invalid_argument("quaternion norm");
  }
  for (double & x : q) {
    x /= std::sqrt(n);
  }
  return q;
}

Quat rz(double yaw) {return {std::cos(yaw / 2), 0.0, 0.0, std::sin(yaw / 2)};}

double yaw(const Quat & q)
{
  return std::atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}

std::array<double, 3> apply(const Quat & q, const std::array<double, 3> & v)
{
  const Quat p = mul(mul(q, {0.0, v[0], v[1], v[2]}), inv(q));
  return {p[1], p[2], p[3]};
}

void rot6(const Quat & q, float * out)
{
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  const double s = 2 / (w * w + x * x + y * y + z * z);
  const double v[] = {1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * y + z * w),
    1 - s * (x * x + z * z), s * (x * z - y * w), s * (y * z + x * w)};
  for (int j = 0; j < 6; ++j) {
    out[j] = static_cast<float>(v[j]);
  }
}

constexpr Quat kUndo{0.5, -0.5, -0.5, -0.5};

void require_finite(const float * values, size_t count, const char * what)
{
  for (size_t i = 0; i < count; ++i) {
    if (!std::isfinite(values[i])) {
      throw std::invalid_argument(std::string(what) + " nonfinite");
    }
  }
}

// ---- release files ----

// SHA-256 (FIPS 180-4), for the manifest checksums.
class Sha256
{
public:
  void update(const unsigned char * data, size_t size)
  {
    for (size_t i = 0; i < size; ++i) {
      block_[used_++] = data[i];
      if (used_ == 64) {
        compress();
        used_ = 0;
      }
    }
    bits_ += static_cast<uint64_t>(size) * 8;
  }

  std::string hex()
  {
    const uint64_t bits = bits_;
    const unsigned char pad = 0x80;
    update(&pad, 1);
    const unsigned char zero = 0;
    while (used_ != 56) {
      update(&zero, 1);
    }
    unsigned char length[8];
    for (int i = 0; i < 8; ++i) {
      length[i] = static_cast<unsigned char>(bits >> (56 - 8 * i));
    }
    update(length, 8);
    std::string out;
    char byte[3];
    for (uint32_t word : h_) {
      for (int shift = 24; shift >= 0; shift -= 8) {
        std::snprintf(byte, sizeof(byte), "%02x", (word >> shift) & 0xffU);
        out += byte;
      }
    }
    return out;
  }

private:
  static uint32_t rotr(uint32_t x, int n) {return (x >> n) | (x << (32 - n));}

  void compress()
  {
    static constexpr uint32_t k[64] = {
      0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
      0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
      0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
      0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
      0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
      0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
      0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
      0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
      0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
      0xc67178f2};
    uint32_t w[64];
    for (int i = 0; i < 16; ++i) {
      w[i] = (uint32_t{block_[4 * i]} << 24) | (uint32_t{block_[4 * i + 1]} << 16) |
        (uint32_t{block_[4 * i + 2]} << 8) | uint32_t{block_[4 * i + 3]};
    }
    for (int i = 16; i < 64; ++i) {
      const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h_[0], b = h_[1], c = h_[2], d = h_[3], e = h_[4], f = h_[5], g = h_[6],
      h = h_[7];
    for (int i = 0; i < 64; ++i) {
      const uint32_t t1 = h + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + ((e & f) ^ (~e & g)) +
        k[i] + w[i];
      const uint32_t t2 = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
      h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    const uint32_t add[] = {a, b, c, d, e, f, g, h};
    for (int i = 0; i < 8; ++i) {
      h_[i] += add[i];
    }
  }

  uint32_t h_[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c,
    0x1f83d9ab, 0x5be0cd19};
  unsigned char block_[64]{};
  size_t used_{0};
  uint64_t bits_{0};
};

}  // namespace

size_t morph_late_frames(double seconds)
{
  return seconds > 0.0 ? std::min<size_t>(
    static_cast<size_t>(std::floor((seconds * 1000.0 + 10.0) / 20.0)), kMorphHistoryFrames - 1) :
         0U;
}

void shift_morph_window(const float * window, size_t frames, float * shifted)
{
  for (size_t f = 0; f < kMorphHistoryFrames; ++f) {
    const size_t from = std::min(f + frames, kMorphHistoryFrames - 1);
    std::copy_n(window + from * kMorphHumanFrame, kMorphHumanFrame,
      shifted + f * kMorphHumanFrame);
  }
}

std::string file_sha256(const std::filesystem::path & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("cannot read " + path.string());
  }
  Sha256 sha;
  std::vector<char> chunk(1 << 20);
  while (in) {
    in.read(chunk.data(), static_cast<std::streamsize>(chunk.size()));
    sha.update(reinterpret_cast<const unsigned char *>(chunk.data()),
      static_cast<size_t>(in.gcount()));
  }
  return sha.hex();
}

namespace
{

// model_constants.h as prepare.py writes it: one `inline constexpr` array per line.
struct Constants
{
  std::map<std::string, std::vector<double>> arrays;
  std::map<std::string, int> scalars;
};

Constants parse_constants(const std::filesystem::path & path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot read " + path.string());
  }
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  Constants out;
  const std::regex array(
    R"(inline constexpr (?:double|int) (\w+)\[(\d+)\] = \{([^}]*)\};)");
  for (auto it = std::sregex_iterator(text.begin(), text.end(), array);
    it != std::sregex_iterator(); ++it)
  {
    std::vector<double> values;
    std::stringstream list((*it)[3].str());
    std::string item;
    while (std::getline(list, item, ',')) {
      values.push_back(std::stod(item));
    }
    if (values.size() != std::stoul((*it)[2].str())) {
      throw std::runtime_error(path.string() + ": " + (*it)[1].str() + " has a wrong size");
    }
    out.arrays[(*it)[1].str()] = std::move(values);
  }
  const std::regex scalars(
    R"(inline constexpr int bodies=(\d+), nj=(\d+), imu=(\d+), anchor=(\d+);)");
  std::smatch m;
  if (!std::regex_search(text, m, scalars)) {
    throw std::runtime_error(path.string() + ": missing bodies/nj/imu/anchor");
  }
  out.scalars = {{"bodies", std::stoi(m[1])}, {"nj", std::stoi(m[2])},
    {"imu", std::stoi(m[3])}, {"anchor", std::stoi(m[4])}};
  return out;
}

// `name` is a literal: a std::string temporary would trip -Wdangling-reference.
const std::vector<double> & constant(const Constants & c, const char * name, size_t size)
{
  const auto it = c.arrays.find(name);
  if (it == c.arrays.end() || it->second.size() != size) {
    throw std::runtime_error(std::string("model_constants.h: ") + name + " must have " +
            std::to_string(size) + " values");
  }
  return it->second;
}

std::vector<double> json_list(const YAML::Node & node, const std::string & what, size_t size)
{
  if (!node || !node.IsSequence() || node.size() != size) {
    throw std::runtime_error("k1.json: " + what + " must list " + std::to_string(size) +
            " values");
  }
  return node.as<std::vector<double>>();
}

void require_same(
  const std::vector<double> & frozen, const std::vector<double> & robot, const std::string & what)
{
  for (size_t i = 0; i < frozen.size(); ++i) {
    if (std::abs(frozen[i] - robot[i]) > 1e-9) {
      throw std::runtime_error("model_constants.h " + what + " differs from k1.json");
    }
  }
}

}  // namespace

void pitch_chest(double * frame, double radians)
{
  // SMPL parents; every slot past 11 hangs below the chest (9).
  static constexpr std::array<int, kMorphHumanJoints> kParent{
    -1, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 9, 9, 12, 13, 14, 16, 17, 18, 19, 20, 21};
  double ax = frame[7] - frame[14], ay = frame[8] - frame[15];  // right hip -> left hip
  const double n = std::hypot(ax, ay);
  if (n < 1e-9) {
    return;
  }
  const double s = std::sin(radians / 2) / n;
  const Quat turn{std::cos(radians / 2), s * ax, s * ay, 0.0};
  double * chest = frame + 9 * 7;
  // The chest's children swing about it; deeper slots keep their own orientation, so they
  // follow their branch's shift.
  std::array<std::array<double, 3>, kMorphHumanJoints> shift{};
  for (size_t j = 12; j < kMorphHumanJoints; ++j) {
    double * slot = frame + j * 7;
    if (kParent[j] == 9) {
      const std::array<double, 3> arm{slot[0] - chest[0], slot[1] - chest[1], slot[2] - chest[2]};
      const auto turned = apply(turn, arm);
      for (int k = 0; k < 3; ++k) {
        shift[j][k] = turned[k] - arm[k];
      }
    } else {
      shift[j] = shift[kParent[j]];
    }
    for (int k = 0; k < 3; ++k) {
      slot[k] += shift[j][k];
    }
  }
  const Quat q = unit(mul(turn, readq(chest + 3)));
  std::copy(q.begin(), q.end(), chest + 3);
}

MorphContract load_morph_contract(const std::filesystem::path & model_dir)
{
  const auto manifest_path = model_dir / "manifest.json";
  if (!std::filesystem::is_regular_file(manifest_path)) {
    throw std::runtime_error("missing " + manifest_path.string());
  }
  const YAML::Node manifest = YAML::LoadFile(manifest_path.string());  // JSON is YAML
  if (manifest["idle_interface"].as<std::string>("") != "motion_nominal" ||
    manifest["pose_interface"].as<std::string>("") != "human")
  {
    throw std::runtime_error(
        "manifest.json: needs the motion_nominal IDLE and human POSE branches");
  }
  const std::vector<std::pair<std::string, size_t>> layout{
    {"obs_history", kMorphHistory}, {"goal_human", kMorphGoalHuman},
    {"human_heading", kMorphHeading}, {"goal_motion", kMorphGoalMotion}, {"use_human", 1}};
  const auto packed = manifest["packed_input"];
  bool same_layout = packed && packed.IsSequence() && packed.size() == layout.size();
  for (size_t i = 0; same_layout && i < layout.size(); ++i) {
    same_layout = packed[i][0].as<std::string>() == layout[i].first &&
      packed[i][1].as<size_t>() == layout[i].second;
  }
  if (!same_layout || manifest["output"][1].as<size_t>(0) != kMorphActions) {
    throw std::runtime_error("manifest.json: packed input/output layout differs from the runtime");
  }
  // The files this runtime reads must be the ones the release was frozen with.
  for (const char * name : {"human_packed.onnx", "model_constants.h", "k1.json"}) {
    const auto expected = manifest["files"][name];
    if (!expected) {
      throw std::runtime_error(std::string("manifest.json: no checksum for ") + name);
    }
    const auto path = model_dir / name;
    if (!std::filesystem::is_regular_file(path)) {
      throw std::runtime_error("missing " + path.string());
    }
    if (file_sha256(path) != expected.as<std::string>()) {
      throw std::runtime_error(std::string("MorphMimic release checksum mismatch: ") + name);
    }
  }

  const YAML::Node doc = YAML::LoadFile((model_dir / "k1.json").string());
  const auto r = doc["robot"];
  MorphContract c;
  c.model_sha256 = manifest["files"]["human_packed.onnx"].as<std::string>("");
  const auto names = r["native_joint_names"];
  if (!names || !names.IsSequence() || names.size() != kTeleopJoints) {
    throw std::runtime_error("k1.json: native_joint_names must list 23 joints");
  }
  c.joints.joint_names = names.as<std::vector<std::string>>();
  if (r["imu_body"].as<std::string>("") != "pelvis") {
    throw std::runtime_error("k1.json: the policy expects the pelvis IMU");
  }
  const auto default_pos = json_list(r["default_joint_pos"], "default_joint_pos", kTeleopJoints);
  const auto scale = json_list(r["action_scale"], "action_scale", kTeleopJoints);
  const auto kp = json_list(r["pd"]["kp"], "pd.kp", kTeleopJoints);
  const auto kd = json_list(r["pd"]["kd"], "pd.kd", kTeleopJoints);
  const auto effort = json_list(r["pd"]["effort_limit"], "pd.effort_limit", kTeleopJoints);
  const auto perm = json_list(r["translator"]["perm"], "translator.perm", kMorphActions);
  const auto sign = json_list(r["translator"]["sign"], "translator.sign", kMorphActions);
  const auto offset = json_list(r["translator"]["offset"], "translator.offset", kMorphActions);
  if (std::any_of(offset.begin(), offset.end(), [](double x) {return x != 0.0;})) {
    throw std::runtime_error(
        "k1.json: translator.offset must be zero (the native core ignores it)");
  }
  const auto limits = r["position_limits"];
  if (!limits || !limits.IsSequence() || limits.size() != kTeleopJoints) {
    throw std::runtime_error("k1.json: position_limits must list 23 ranges");
  }
  for (size_t i = 0; i < kTeleopJoints; ++i) {
    c.joints.kp[i] = static_cast<float>(kp[i]);
    c.joints.kd[i] = static_cast<float>(kd[i]);
    c.joints.effort_limit[i] = static_cast<float>(effort[i]);
    c.joints.position_lower[i] = limits[i][0].as<float>();
    c.joints.position_upper[i] = limits[i][1].as<float>();
    if (!(c.joints.position_lower[i] < c.joints.position_upper[i])) {
      throw std::runtime_error("k1.json: empty position range for " + c.joints.joint_names[i]);
    }
  }
  c.epoch = doc["human_adaptation"]["epoch"].as<int>(0);
  const double chest_deg = manifest["pico_chest_pitch_deg"].as<double>(0.0);
  if (!std::isfinite(chest_deg) || std::abs(chest_deg) > 15.0) {
    throw std::runtime_error("manifest.json: pico_chest_pitch_deg must be within 15 degrees");
  }
  c.chest_pitch = chest_deg * std::acos(-1.0) / 180.0;

  // The constants compiled into the native engine for this checkpoint.
  const auto k = parse_constants(model_dir / "model_constants.h");
  const auto & nominal = constant(k, "nominal", kTeleopJoints);
  const auto & frozen_scale = constant(k, "scale", kTeleopJoints);
  const auto & frozen_perm = constant(k, "perm", kMorphActions);
  const auto & frozen_sign = constant(k, "sign", kMorphActions);
  require_same(nominal, default_pos, "nominal");
  require_same(frozen_scale, scale, "scale");
  require_same(frozen_perm, perm, "perm");
  require_same(frozen_sign, sign, "sign");
  std::copy(nominal.begin(), nominal.end(), c.nominal.begin());
  std::copy(frozen_scale.begin(), frozen_scale.end(), c.scale.begin());
  std::copy(frozen_sign.begin(), frozen_sign.end(), c.sign.begin());
  std::array<bool, kTeleopJoints> covered{};
  for (size_t i = 0; i < kMorphActions; ++i) {
    const int joint = static_cast<int>(frozen_perm[i]);
    if (joint < -1 || joint >= static_cast<int>(kTeleopJoints) || (joint >= 0 && covered[joint])) {
      throw std::runtime_error("model_constants.h: invalid action permutation");
    }
    if (joint >= 0) {
      covered[joint] = true;
    }
    c.perm[i] = joint;
  }
  if (!std::all_of(covered.begin(), covered.end(), [](bool b) {return b;})) {
    throw std::runtime_error("model_constants.h: the actions do not drive every joint");
  }
  const auto & stand = constant(k, "stand", kMorphHumanFrame);
  std::copy(stand.begin(), stand.end(), c.stand.begin());
  const auto & idle_q = constant(k, "idle_q", kMorphActions);
  std::copy(idle_q.begin(), idle_q.end(), c.idle_q.begin());
  const auto & anchor_pos = constant(k, "idle_anchor_pos", 3);
  std::copy(anchor_pos.begin(), anchor_pos.end(), c.idle_anchor_pos.begin());
  const auto & anchor_quat = constant(k, "idle_anchor_quat", 4);
  std::copy(anchor_quat.begin(), anchor_quat.end(), c.idle_anchor_quat.begin());

  const int bodies = k.scalars.at("bodies"), nj = k.scalars.at("nj");
  c.imu = k.scalars.at("imu");
  c.anchor = k.scalars.at("anchor");
  if (bodies < 1 || c.imu >= bodies || c.anchor >= bodies) {
    throw std::runtime_error("model_constants.h: invalid torso kinematics");
  }
  for (double p : constant(k, "parents", static_cast<size_t>(bodies))) {
    const int parent = static_cast<int>(p);
    if (parent >= static_cast<int>(c.parents.size())) {  // parents precede children
      throw std::runtime_error("model_constants.h: invalid torso kinematics");
    }
    c.parents.push_back(parent);
  }
  c.rest = constant(k, "rest", static_cast<size_t>(4 * bodies));
  const auto & joints = constant(k, "fk_joints", static_cast<size_t>(6 * nj));
  for (int j = 0; j < nj; ++j) {
    std::array<double, 6> row{};
    std::copy_n(joints.begin() + 6 * j, 6, row.begin());
    if (row[0] < 0 || row[0] >= bodies || row[1] < 0 || row[1] >= kTeleopJoints) {
      throw std::runtime_error("model_constants.h: invalid torso kinematics");
    }
    c.fk_joints.push_back(row);
  }
  c.model_path = model_dir / "human_packed.onnx";
  return c;
}

MorphCore::MorphCore(const MorphContract & contract)
: c_(contract), relative_(contract.parents.size()) {}

void MorphCore::reset()
{
  filled_ = false;
  last_.fill(0.0f);
  mode_ = -1;
}

Quat MorphCore::torso(const float * q, const Quat & root)
{
  for (size_t b = 0; b < c_.parents.size(); ++b) {
    Quat v = c_.parents[b] < 0 ? Quat{1.0, 0.0, 0.0, 0.0} :
    mul(relative_[c_.parents[b]], readq(c_.rest.data() + 4 * b));
    for (const auto & j : c_.fk_joints) {
      if (static_cast<size_t>(j[0]) != b) {
        continue;
      }
      const double a = (q[static_cast<int>(j[1])] - j[5]) / 2;
      v = mul(v, {std::cos(a), j[2] * std::sin(a), j[3] * std::sin(a), j[4] * std::sin(a)});
    }
    relative_[b] = v;
  }
  return mul(mul(root, inv(relative_[c_.imu])), relative_[c_.anchor]);
}

void MorphCore::build_input(
  const RobotState & robot, ReferenceMode mode, const float * window, float * packed)
{
  // The native engine receives float32 IMU orientation.
  const float quat[4] = {static_cast<float>(robot.orientation[0]),
    static_cast<float>(robot.orientation[1]), static_cast<float>(robot.orientation[2]),
    static_cast<float>(robot.orientation[3])};
  const float * q = robot.q.data();
  const int pose = mode == ReferenceMode::Pose ? 1 : 0;
  if (pose) {
    require_finite(window, kMorphWindow, "human");
  }

  // PolicyEngine::step: heading and origin are fixed when the mode changes.
  const Quat orientation = unit({quat[0], quat[1], quat[2], quat[3]});
  if (pose != mode_) {
    if (pose) {
      const Quat human = mul({window[3], window[4], window[5], window[6]}, kUndo);
      turn_ = yaw(orientation) - yaw(human);
      origin_x_ = window[0];
      origin_y_ = window[1];
    } else {
      turn_ = yaw(orientation);
      origin_x_ = origin_y_ = 0.0;
    }
    mode_ = pose;
  }
  const Quat rot = rz(turn_);
  for (size_t k = 0; k < kMorphWindow / 7; ++k) {
    const double * stand = c_.stand.data() + (k % kMorphHumanJoints) * 7;
    double raw[7];
    for (int j = 0; j < 7; ++j) {
      raw[j] = pose ? window[k * 7 + j] : stand[j];
    }
    const auto pos = apply(rot, {raw[0] - origin_x_, raw[1] - origin_y_, raw[2]});
    const auto turned = mul(rot, readq(raw + 3));
    for (int j = 0; j < 3; ++j) {
      window_[k * 7 + j] = pos[j];
    }
    for (int j = 0; j < 4; ++j) {
      window_[k * 7 + 3 + j] = turned[j];
    }
  }

  if (pose && c_.chest_pitch != 0.0) {
    for (size_t f = 0; f < kMorphWindow / kMorphHumanFrame; ++f) {
      pitch_chest(window_.data() + f * kMorphHumanFrame, c_.chest_pitch);
    }
  }

  // morph::Core::prepare
  require_finite(q, kTeleopJoints, "feedback");
  require_finite(robot.v.data(), kTeleopJoints, "feedback");
  const auto gravity = apply(inv(orientation), {0.0, 0.0, -1.0});
  std::array<float, kMorphFrame> frame{};
  for (size_t k = 0; k < kMorphActions; ++k) {
    if (c_.perm[k] >= 0) {
      frame[k] = static_cast<float>(c_.sign[k] * (q[c_.perm[k]] - c_.nominal[c_.perm[k]]));
      frame[29 + k] = static_cast<float>(c_.sign[k] * robot.v[c_.perm[k]]);
    }
    frame[64 + k] = last_[k];
  }
  require_finite(robot.gyro.data(), 3, "gyro");
  for (int k = 0; k < 3; ++k) {
    frame[58 + k] = robot.gyro[k];
    frame[61 + k] = static_cast<float>(gravity[k]);
  }
  if (!filled_) {
    for (size_t k = 0; k < kMorphHistoryFrames; ++k) {
      std::copy(frame.begin(), frame.end(), history_.begin() + kMorphFrame * k);
    }
    filled_ = true;
  } else {
    std::move(history_.begin() + kMorphFrame, history_.end(), history_.begin());
    std::copy(frame.begin(), frame.end(), history_.end() - kMorphFrame);
  }
  std::copy(history_.begin(), history_.end(), packed);

  const double * w = window_.data();
  const Quat heading = inv(rz(yaw(readq(w + 3))));
  const Quat anchor_inv = inv(torso(q, orientation));
  for (size_t f = 0; f < kMorphHistoryFrames; ++f) {
    for (size_t j = 0; j < kMorphHumanJoints; ++j) {
      const double * slot = w + f * kMorphHumanFrame + j * 7;
      static_cast<void>(unit(readq(slot + 3)));
      const auto pos = apply(heading, {slot[0] - w[0], slot[1] - w[1], slot[2]});
      float * dst = packed + kMorphHumanOffset + (f * kMorphHumanJoints + j) * 9;
      for (int k = 0; k < 3; ++k) {
        dst[k] = static_cast<float>(pos[k]);
      }
      rot6(mul(heading, readq(slot + 3)), dst + 3);
    }
    rot6(mul(anchor_inv, mul(readq(w + f * kMorphHumanFrame + 9 * 7 + 3), kUndo)),
      packed + kMorphHeadingOffset + f * 6);
  }

  // morph::Core::idle_goal at the epoch heading.
  const Quat relative = mul(inv(torso(q, orientation)), mul(rz(turn_), c_.idle_anchor_quat));
  for (size_t t = 0; t < kMorphHistoryFrames; ++t) {
    float * dst = packed + kMorphMotionOffset + t * 67;
    for (size_t j = 0; j < kMorphActions; ++j) {
      dst[j] = static_cast<float>(c_.idle_q[j]);
      dst[29 + j] = 0.0f;
    }
    for (int j = 0; j < 3; ++j) {
      dst[58 + j] = static_cast<float>(c_.idle_anchor_pos[j]);
    }
    rot6(relative, dst + 61);
  }
  packed[kMorphUseHumanOffset] = pose ? 1.0f : 0.0f;
}

void MorphCore::decode(const float * raw, double ramp, float * target)
{
  // PolicyEngine::step: history and target both use the clipped, ramped action.
  const float gain = static_cast<float>(std::clamp(ramp, 0.0, 1.0));
  for (size_t j = 0; j < kMorphActions; ++j) {
    if (!std::isfinite(raw[j])) {
      throw std::invalid_argument("nonfinite action");
    }
    action_[j] = std::clamp(raw[j], -c_.action_clip, c_.action_clip) * gain;
  }
  // morph::Core::action (enabled: the robot is driven by this target).
  for (size_t j = 0; j < kTeleopJoints; ++j) {
    target[j] = static_cast<float>(c_.nominal[j]);
  }
  for (size_t k = 0; k < kMorphActions; ++k) {
    if (c_.perm[k] >= 0) {
      target[c_.perm[k]] += c_.sign[k] * action_[k] * c_.scale[c_.perm[k]];
    }
    last_[k] = action_[k];
  }
}

}  // namespace ai_sapiens_sim2real::wbc_teleop
