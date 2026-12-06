// Copyright 2026 ROBOTIS CO., LTD.
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

using controller_interface::CallbackReturn;
using controller_interface::return_type;

TEST(AnkleTorqueController, WritesIndependentCeilingsUsingNamedInterfaces)
{
  rclcpp::init(0, nullptr);
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  auto ctrl = loader.createSharedInstance("ai_sapiens_ankle_torque_controller/AnkleTorqueController");
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "ankle_guard_test";
  params.controller_manager_update_rate = 1000;
  params.node_options = ctrl->define_custom_node_options();
  std::vector<double> bins(94, 20.0);
  std::fill(bins.begin() + 47, bins.end(), 8.0);
  params.node_options.parameter_overrides({rclcpp::Parameter("joints", std::vector<std::string>{"left_ankle_pitch_joint", "right_ankle_pitch_joint"}),
    rclcpp::Parameter("motor_gpios", std::vector<std::string>{"dxl25", "dxl35"}),
    rclcpp::Parameter("yield_limits_nm", bins),
    rclcpp::Parameter("first_bin_deg", -47.), rclcpp::Parameter("bin_width_deg", 1.),
    rclcpp::Parameter("max_torque_nm", 96.33)});
  ASSERT_EQ(ctrl->init(params), return_type::OK);
  rclcpp_lifecycle::State state;
  ASSERT_EQ(ctrl->on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_FALSE(ctrl->get_node()->set_parameter(rclcpp::Parameter("safety_factor", 0.5)).successful);

  EXPECT_EQ(ctrl->command_interface_configuration().names,
    (std::vector<std::string>{"dxl25/Goal Torque", "dxl35/Goal Torque"}));

  EXPECT_EQ(ctrl->state_interface_configuration().names,
    (std::vector<std::string>{"left_ankle_pitch_joint/position", "right_ankle_pitch_joint/position"}));

  std::array<double, 2> cap{96.33, 96.33};
  std::array<double, 2> q{-0.3, 0.3};
  std::vector<hardware_interface::CommandInterface> commands;
  std::vector<hardware_interface::StateInterface> states;
  for (int i : {1, 0}) {
    const std::string j = i == 0 ? "left_ankle_pitch_joint" : "right_ankle_pitch_joint";
    const std::string dxl = i == 0 ? "dxl25" : "dxl35";
    commands.emplace_back(dxl, "Goal Torque", &cap[i]);
    states.emplace_back(j, "position", &q[i]);
  }
  std::vector<hardware_interface::LoanedCommandInterface> cmd_if;
  std::vector<hardware_interface::LoanedStateInterface> state_if;
  for (auto & h : commands) {cmd_if.emplace_back(h);}
  for (auto & h : states) {state_if.emplace_back(h);}
  ctrl->assign_interfaces(std::move(cmd_if), std::move(state_if));
  const double missing = std::numeric_limits<double>::quiet_NaN();
  q[1] = missing;
  EXPECT_EQ(ctrl->on_activate(state), CallbackReturn::FAILURE);
  EXPECT_EQ(cap, (std::array<double, 2>{96.33, 96.33}));
  q[1] = 0.3;
  ASSERT_EQ(ctrl->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(cap, (std::array<double, 2>{20, 8}));

  auto step = [&](double dt) {
      EXPECT_EQ(ctrl->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(dt)), return_type::OK);
    };
  q = {0.02, -0.3};
  step(0.0021);
  EXPECT_EQ(cap, (std::array<double, 2>{8, 20}));
  for (int i = 0; i < 500; ++i) {
    step(0.001);
    ASSERT_EQ(cap, (std::array<double, 2>{8, 20}));
  }
  q = {missing, 0.3};
  step(0.050);
  EXPECT_EQ(cap, (std::array<double, 2>{8, 8}));
  q = {-0.3, missing};
  step(0.004);
  EXPECT_EQ(cap, (std::array<double, 2>{20, 8}));
  q = {0.3, -0.3};
  step(0.001);
  EXPECT_EQ(cap, (std::array<double, 2>{8, 20}));
  ASSERT_EQ(ctrl->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(cap, (std::array<double, 2>{8, 20}));
  ASSERT_EQ(ctrl->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(cap, (std::array<double, 2>{8, 20}));
  ctrl->release_interfaces();
  ctrl.reset();
  rclcpp::shutdown();
}
