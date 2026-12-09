cmake_minimum_required(VERSION 3.16)
project(ai_sapiens_safety_controller)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(${PROJECT_NAME} SHARED src/safety_controller.cpp src/torque_guard.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}
  controller_interface hardware_interface pluginlib rcl_interfaces rclcpp rclcpp_lifecycle)
pluginlib_export_plugin_description_file(controller_interface plugin.xml)

install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(motor_limits test/test_motor_limits.py)
  ament_add_gtest(test_torque_guard test/test_torque_guard.cpp src/torque_guard.cpp)
  target_compile_features(test_torque_guard PRIVATE cxx_std_17)
  target_include_directories(test_torque_guard PRIVATE include)

  ament_add_gtest(test_controller test/test_controller.cpp)
  target_compile_features(test_controller PRIVATE cxx_std_17)
  ament_target_dependencies(test_controller controller_interface hardware_interface pluginlib rclcpp)
endif()

ament_package()
