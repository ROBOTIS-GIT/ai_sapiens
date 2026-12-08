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
// Author: Kiwoong Park, Woojin Wie

#include "ai_sapiens_sim2real/sim2real_node.hpp"

#include <exception>
#include <future>
#include <stdexcept>

#include <rcpputils/scope_exit.hpp>

#include "ai_sapiens_sim2real/exception_diagnostics.hpp"
#include "ai_sapiens_sim2real/mode_runtime/node_executor.hpp"
#include "ai_sapiens_sim2real/command_publishers/joint_command_publisher.hpp"
#include "ai_sapiens_sim2real/controllers/mode_controller.hpp"
#include "ai_sapiens_sim2real/controllers/policy_controller.hpp"
#include "ai_sapiens_sim2real/policy/onnx_inference.hpp"
#include "ai_sapiens_sim2real/sensor_handles/imu_sensor_handle.hpp"
#include "ai_sapiens_sim2real/sensor_handles/joint_states_sensor_handle.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/wbc_teleop_model.hpp"
#include "ai_sapiens_sim2real/sensor_handles/teleop_reference_input_handle.hpp"
#include "ai_sapiens_sim2real/policy/wbc_teleop/sonic_core.hpp"
#include "ai_sapiens_sim2real/sensor_handles/latent_command_input_handle.hpp"
#include "ai_sapiens_sim2real/sensor_handles/motion_reference_input_handle.hpp"
#include "ai_sapiens_sim2real/sensor_handles/teleop_source_input_handle.hpp"
#include "ai_sapiens_sim2real/config/root_config.hpp"
#include "ai_sapiens_sim2real/config/config_utils.hpp"

namespace ai_sapiens_sim2real
{

// sim2real runtime wiring:
//
// ROS feedback topics   -> robot feedback inputs   -> SharedControlData::sensors
// Teleop/API topics     -> operator command inputs -> SharedControlData::teleop/api
// Teleop device status  -> teleop source inputs    -> SharedControlData::teleop_sources
// WBC teleop topics     -> reference/latent inputs -> SharedControlData::teleop_references
// ModeController        -> selects mode, authority, and velocity source
// PolicyController      -> runs the active policy behavior
// JointCommandPublisher -> publishes the final joint command

Sim2RealNode::Sim2RealNode()
: node_(std::make_shared<rclcpp::Node>("ai_sapiens_sim2real_node")), input_executor_(node_)
{
  declare_node_parameters();
}

int Sim2RealNode::run()
{
  try {
    options_ = read_node_options();
    log_startup_options();
    configure();
    run_control_loop_until_shutdown();
  } catch (const YamlConfigError & e) {
    RCLCPP_ERROR(node_->get_logger(), "%s", e.what());
    return 1;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node_->get_logger(), "Error: %s", e.what());
    return 1;
  } catch (...) {
    RCLCPP_FATAL(node_->get_logger(), "Sim2RealNode::run failed: unknown exception");
    return 1;
  }

  return 0;
}

void Sim2RealNode::declare_node_parameters()
{
  node_->declare_parameter<std::string>("device", kDefaultInferenceDevice);
  node_->declare_parameter<bool>("gpu_wakeup", true);
  node_->declare_parameter<std::string>("config_path", "");
  node_->declare_parameter<std::string>("imu_topic", "/imu_sensor_broadcaster/imu");
  node_->declare_parameter<std::string>("joint_states_topic", "/joint_states");
  node_->declare_parameter<double>("imu_timeout", 0.5);
  node_->declare_parameter<double>("joint_states_timeout", 0.5);

  rcl_interfaces::msg::ParameterDescriptor input_rate_descriptor;
  input_rate_descriptor.read_only = true;
  node_->declare_parameter<double>("imu_expected_rate_hz", 1000.0, input_rate_descriptor);
  node_->declare_parameter<double>("joint_states_expected_rate_hz", 1000.0, input_rate_descriptor);

  node_->declare_parameter<int>("thread_priority", 50);
  node_->declare_parameter<bool>("lock_memory", true);
  node_->declare_parameter<double>("wait_for_ready_timeout", 30.0);
  node_->declare_parameter<double>("control_rate", 1000.0);
  node_->declare_parameter<bool>("status_log_enabled", false);
  node_->declare_parameter<bool>("detailed_status_log", false);
  node_->declare_parameter<bool>("debug_publish_enabled", false);
  rcl_interfaces::msg::ParameterDescriptor diagnostics_descriptor;
  diagnostics_descriptor.read_only = true;
  node_->declare_parameter<std::string>("action_fault_directory", "", diagnostics_descriptor);
  node_->declare_parameter<double>("debug_publish_rate", 50.0);
  node_->declare_parameter<std::string>(
    "joint_command_topic", "/joint_group_impedance_controller/commands");
  node_->declare_parameter<bool>("command_publisher_enabled", true);
  node_->declare_parameter<bool>("enforce_position_limits", false);
  node_->declare_parameter<std::string>(
    "api_heartbeat_topic", "/ai_sapiens/api_heartbeat");
  node_->declare_parameter<bool>("require_api_heartbeat", true);
  node_->declare_parameter<double>("api_heartbeat_timeout", 0.2);
  node_->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
  node_->declare_parameter<std::string>("teleop_input_plugin", "");
  node_->declare_parameter<std::string>("teleop_input_config_path", "");
  node_->declare_parameter<std::string>(
    "set_mode_by_name_service", "/ai_sapiens/set_mode_by_name");
  node_->declare_parameter<std::string>("list_modes_service", "/ai_sapiens/list_modes");
  node_->declare_parameter<std::string>("mode_status_topic", "/ai_sapiens/mode_status");
  node_->declare_parameter<double>("mode_status_publish_period", 0.1);
}

NodeOptions Sim2RealNode::read_node_options() const
{
  NodeOptions options;
  options.config_path = node_->get_parameter("config_path").as_string();
  if (options.config_path.empty()) {
    throw std::runtime_error("config_path parameter is required");
  }

  options.imu_topic = node_->get_parameter("imu_topic").as_string();
  options.joint_states_topic = node_->get_parameter("joint_states_topic").as_string();
  options.imu_timeout = node_->get_parameter("imu_timeout").as_double();
  options.joint_states_timeout = node_->get_parameter("joint_states_timeout").as_double();
  options.imu_expected_rate_hz = node_->get_parameter("imu_expected_rate_hz").as_double();
  options.joint_states_expected_rate_hz =
    node_->get_parameter("joint_states_expected_rate_hz").as_double();
  options.thread_priority = node_->get_parameter("thread_priority").as_int();
  options.lock_memory = node_->get_parameter("lock_memory").as_bool();
  options.wait_timeout = node_->get_parameter("wait_for_ready_timeout").as_double();
  options.control_rate = node_->get_parameter("control_rate").as_double();
  options.status_log_enabled = node_->get_parameter("status_log_enabled").as_bool();
  options.detailed_status_log = node_->get_parameter("detailed_status_log").as_bool();
  options.debug_publish_enabled = node_->get_parameter("debug_publish_enabled").as_bool();
  options.debug_publish_rate = node_->get_parameter("debug_publish_rate").as_double();
  options.joint_command_topic = node_->get_parameter("joint_command_topic").as_string();
  options.command_publisher_enabled =
    node_->get_parameter("command_publisher_enabled").as_bool();
  options.enforce_position_limits = node_->get_parameter("enforce_position_limits").as_bool();
  options.require_api_heartbeat = node_->get_parameter("require_api_heartbeat").as_bool();
  options.api_heartbeat_topic =
    node_->get_parameter("api_heartbeat_topic").as_string();
  options.api_heartbeat_timeout =
    node_->get_parameter("api_heartbeat_timeout").as_double();
  options.cmd_vel_topic = node_->get_parameter("cmd_vel_topic").as_string();
  options.teleop_input_plugin =
    node_->get_parameter("teleop_input_plugin").as_string();
  options.teleop_input_config_path =
    node_->get_parameter("teleop_input_config_path").as_string();
  options.set_mode_by_name_service =
    node_->get_parameter("set_mode_by_name_service").as_string();
  options.list_modes_service = node_->get_parameter("list_modes_service").as_string();
  options.mode_status_topic = node_->get_parameter("mode_status_topic").as_string();
  options.mode_status_publish_period =
    node_->get_parameter("mode_status_publish_period").as_double();
  return options;
}

void Sim2RealNode::log_startup_options() const
{
  RCLCPP_INFO(node_->get_logger(), "=== ai_sapiens_sim2real node ===");
  RCLCPP_INFO(node_->get_logger(), "Config: %s", options_.config_path.c_str());
  RCLCPP_INFO(node_->get_logger(), "IMU topic: %s", options_.imu_topic.c_str());
  RCLCPP_INFO(node_->get_logger(), "Joint states topic: %s", options_.joint_states_topic.c_str());
  if (!options_.teleop_input_plugin.empty()) {
    RCLCPP_INFO(
      node_->get_logger(), "Teleop plugin override: %s",
      options_.teleop_input_plugin.c_str());
  }
}

void Sim2RealNode::configure()
{
  root_config_ = std::make_unique<RootConfig>(options_.config_path);
  runtime_config_ = load_runtime_config();
  RCLCPP_INFO(node_->get_logger(), "Control publish rate: %.1f Hz", options_.control_rate);

  create_control_loop();
  shared_data_ = control_loop_->get_shared_data();

  initialize_shared_control_data();
  add_robot_feedback_inputs();
  add_operator_command_inputs();
  add_wbc_teleop_inputs();
  add_mode_controller();
  add_policy_controller();
  add_joint_command_output();

  RCLCPP_INFO(
    node_->get_logger(),
    "[startup_preflight] configuration, policy assets, and ONNX models are ready");

  wait_for_teleop_input();
  add_mode_ros_interface();
}

RuntimeConfig Sim2RealNode::load_runtime_config() const
{
  RuntimeConfig runtime_config;
  runtime_config.operator_command_input_options = root_config_->operator_command_input_options();
  runtime_config.controller_joints = root_config_->controller_joints();
  return runtime_config;
}

void Sim2RealNode::create_control_loop()
{
  control_loop_ = std::make_shared<ControlLoop>(node_, static_cast<float>(options_.control_rate));
  control_loop_->set_thread_priority(options_.thread_priority);
  control_loop_->set_lock_memory(options_.lock_memory);
  control_loop_->set_wait_for_ready_timeout(options_.wait_timeout);
  control_loop_->set_status_log_enabled(options_.status_log_enabled);
  control_loop_->set_detailed_status_log(options_.detailed_status_log);
  control_loop_->set_debug_publish_rate(options_.debug_publish_rate);
  control_loop_->set_debug_publish_enabled(options_.debug_publish_enabled);
}

void Sim2RealNode::initialize_shared_control_data()
{
  shared_data_->joint_map.controller_joint_names = runtime_config_.controller_joints;
  const size_t num_joints = runtime_config_.controller_joints.size();
  shared_data_->resize(num_joints, num_joints);
  RCLCPP_INFO(
    node_->get_logger(), "Policy action transition: %s, duration=%.3f s",
    root_config_->policy_action_transition().enabled ? "enabled" : "disabled",
    root_config_->policy_action_transition().duration);
  RCLCPP_INFO(node_->get_logger(), "Configured %zu controller joints", num_joints);
}

void Sim2RealNode::add_robot_feedback_inputs()
{
  control_loop_->add_sensor_handle(
    std::make_shared<ImuSensorHandle>(
      node_,
      &shared_data_->sensors,
      &shared_data_->requests,
      options_.imu_timeout,
      options_.imu_topic, input_executor_.subscription_options(), options_.imu_expected_rate_hz),
    true);
  control_loop_->add_sensor_handle(
    std::make_shared<JointStatesSensorHandle>(
      node_,
      &shared_data_->sensors,
      &shared_data_->requests,
      options_.joint_states_timeout,
      runtime_config_.controller_joints,
      options_.joint_states_topic, input_executor_.subscription_options(),
      options_.joint_states_expected_rate_hz),
    true);
}

void Sim2RealNode::add_operator_command_inputs()
{
  auto input_options = runtime_config_.operator_command_input_options;

  input_options.api_heartbeat_topic = options_.api_heartbeat_topic;
  input_options.api_heartbeat_timeout = options_.api_heartbeat_timeout;
  input_options.cmd_vel_topic = options_.cmd_vel_topic;
  if (!options_.teleop_input_plugin.empty()) {
    input_options.teleop_input_plugin = options_.teleop_input_plugin;
  }
  if (!options_.teleop_input_config_path.empty()) {
    input_options.teleop_input_config_path = options_.teleop_input_config_path;
  }

  operator_command_inputs_ =
    add_operator_command_input_handles(
    control_loop_, node_, shared_data_, input_options, input_executor_.subscription_options());
}

void Sim2RealNode::add_wbc_teleop_inputs()
{
  // Device slots first: the entry gates point at them.
  for (const auto & source : root_config_->teleop_sources()) {
    auto & input = shared_data_->add_teleop_source_input(source.name);
    input.pose_switch = source.pose_switch;
    control_loop_->add_sensor_handle(
      std::make_shared<TeleopSourceInputHandle>(
        node_,
        &input,
        source,
        input_executor_.subscription_options()),
      false);
  }
  // Operator-driven ONNX policies (Cyclo-BFM): the same entry gate on their device.
  for (const auto & behavior : root_config_->policy_behaviors()) {
    if (!behavior.teleop_source.empty() && behavior.available) {
      shared_data_->behavior_teleop_sources[behavior.name] =
        &shared_data_->teleop_sources.at(behavior.teleop_source);
    }
  }

  // Teleoperation policies: one reference handle per topic, gated by their device.
  for (const auto & behavior : root_config_->wbc_teleop_behaviors()) {
    if (!behavior.available) {
      RCLCPP_WARN(
        node_->get_logger(), "[wbc_teleop] %s disabled: model asset not installed (optional)",
        behavior.name.c_str());
      continue;
    }
    // The entry gate checks the named device; a latent state without one has a
    // null gate (the model is loaded, nothing else to check).
    shared_data_->behavior_teleop_sources[behavior.name] = behavior.teleop_source.empty() ?
      nullptr : &shared_data_->teleop_sources.at(behavior.teleop_source);
    if (behavior.input == "latent") {
      if (shared_data_->latent_commands.count(behavior.reference_topic) == 0U) {
        control_loop_->add_sensor_handle(
          std::make_shared<LatentCommandInputHandle>(
            node_, &shared_data_->latent_commands[behavior.reference_topic],
            behavior.reference_topic, input_executor_.subscription_options()),
          false);
      }
      continue;
    }
    if (behavior.input == "motion") {
      if (shared_data_->motion_references.count(behavior.reference_topic) == 0U) {
        control_loop_->add_sensor_handle(
          std::make_shared<MotionReferenceInputHandle>(
            node_, &shared_data_->motion_references[behavior.reference_topic],
            behavior.reference_topic,
            wbc_teleop::load_sonic_contract(behavior.model_dir).joint_names,
            input_executor_.subscription_options()),
          false);
      }
      continue;
    }
    if (shared_data_->teleop_references.count(behavior.reference_topic) != 0U) {
      continue;
    }
    control_loop_->add_sensor_handle(
      std::make_shared<TeleopReferenceInputHandle>(
        node_, &shared_data_->teleop_references[behavior.reference_topic],
        behavior.reference_topic, wbc_teleop::reference_values_for_model(behavior.model),
        input_executor_.subscription_options()),
      false);
  }
}

void Sim2RealNode::wait_for_teleop_input()
{
  if (!wait_for_teleop_input_sample(
      node_, operator_command_inputs_.teleop_input_plugin, options_.wait_timeout, input_executor_))
  {
    throw std::runtime_error("timed out waiting for teleop input plugin sample");
  }
}

void Sim2RealNode::add_mode_controller()
{
  mode_controller_ = std::make_shared<ModeController>(
    node_, *root_config_, shared_data_, options_.require_api_heartbeat);
  control_loop_->set_mode_controller(mode_controller_);
}

void Sim2RealNode::add_mode_ros_interface()
{
  mode_ros_interface_ = std::make_unique<ModeRosInterface>(
    node_,
    *mode_controller_,
    options_.set_mode_by_name_service,
    options_.list_modes_service,
    options_.mode_status_topic,
    options_.mode_status_publish_period);
}

void Sim2RealNode::add_policy_controller()
{
  control_loop_->set_policy_controller(
    std::make_shared<PolicyController>(node_, *root_config_, shared_data_));
}

void Sim2RealNode::add_joint_command_output()
{
  control_loop_->add_command_publisher(
    std::make_shared<JointCommandPublisher>(
      node_,
      &shared_data_->output,
      options_.joint_command_topic,
      runtime_config_.controller_joints,
      options_.enforce_position_limits,
      options_.command_publisher_enabled));
}

void Sim2RealNode::run_control_loop_until_shutdown()
{
  std::future<void> rt_completion;
  std::exception_ptr executor_failure;
  const char * operation = "Input executor startup";
  try {
    input_executor_.start();
    operation = "Node executor setup";
    NodeExecutor executor(node_);
    auto diagnostics_timer = node_->create_wall_timer(std::chrono::milliseconds(20), [this]() {
          control_loop_->flush_diagnostics();
    });

    operation = "Control loop startup";
    control_loop_->start();
    rt_completion = std::async(std::launch::async, [this]() {
          // Wake the executors before a potentially blocking fatal log.
          {
            const auto shutdown_on_exit = rcpputils::make_scope_exit([] {rclcpp::shutdown();});
            control_loop_->wait();
          }
          control_loop_->log_exit();
    });

    operation = "Node executor";
    executor.spin();
  } catch (...) {
    executor_failure = std::current_exception();
    rclcpp::shutdown();
    log_executor_exception(node_->get_logger(), operation);
  }

  if (rt_completion.valid()) {
    rt_completion.wait();
  }
  control_loop_->stop();
  input_executor_.stop();

  if (executor_failure) {
    std::rethrow_exception(executor_failure);
  }
  rt_completion.get();

  if (input_executor_.has_failed()) {
    throw std::runtime_error("input executor failed");
  }

  // Propagate RT-thread aborts as process failures.
  if (control_loop_->faulted()) {
    throw std::runtime_error("control loop aborted; see RT fatal log above");
  }
}

}  // namespace ai_sapiens_sim2real
