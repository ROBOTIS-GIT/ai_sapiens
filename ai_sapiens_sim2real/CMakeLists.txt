cmake_minimum_required(VERSION 3.8)
project(ai_sapiens_sim2real)

# Default to C++17 (required for ONNX Runtime)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rcutils REQUIRED)
find_package(realtime_tools 3.2.0 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(ai_sapiens_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Threads REQUIRED)

# ONNX Runtime (https://github.com/microsoft/onnxruntime/releases).
# Install under /usr/local or pass -DONNXRUNTIME_ROOT=<extracted dir>.
find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
  HINTS ${ONNXRUNTIME_ROOT}/include
  PATHS /usr/local/include/onnxruntime /usr/include/onnxruntime)
find_library(ONNXRUNTIME_LIBRARY onnxruntime
  HINTS ${ONNXRUNTIME_ROOT}/lib
  PATHS /usr/local/lib)
if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY)
  message(FATAL_ERROR "ONNX Runtime not found. Download a release from "
    "https://github.com/microsoft/onnxruntime/releases and install it under "
    "/usr/local, or pass -DONNXRUNTIME_ROOT=<extracted directory>.")
endif()
include_directories(${ONNXRUNTIME_INCLUDE_DIR})

# Keep GPU dependencies in a loadable library so CPU-only hosts can always start.
# Missing pieces only drop the GPU backend; the node then falls back to CPU at runtime.
find_path(TENSORRT_INCLUDE_DIR NvInfer.h)
find_path(TENSORRT_PARSER_INCLUDE_DIR NvOnnxParser.h)
find_path(CUDART_INCLUDE_DIR cuda_runtime_api.h HINTS /usr/local/cuda/include)
find_library(CUDART_LIBRARY cudart HINTS /usr/local/cuda/lib64)
find_library(TENSORRT_LIBRARY nvinfer)
find_library(TENSORRT_PARSER_LIBRARY nvonnxparser)
if(TENSORRT_LIBRARY OR TENSORRT_INCLUDE_DIR)
  # The engine cache hashes ONNX models with OpenSSL after parsing them with ONNX protobuf.
  find_package(OpenSSL QUIET)
  find_package(Protobuf QUIET)
  find_package(ONNX QUIET)
endif()
set(TENSORRT_BACKEND_MISSING)
foreach(requirement TENSORRT_INCLUDE_DIR TENSORRT_PARSER_INCLUDE_DIR CUDART_INCLUDE_DIR
    CUDART_LIBRARY TENSORRT_LIBRARY TENSORRT_PARSER_LIBRARY)
  if(NOT ${requirement})
    list(APPEND TENSORRT_BACKEND_MISSING ${requirement})
  endif()
endforeach()
foreach(package OpenSSL Protobuf ONNX)
  if(NOT ${package}_FOUND)
    list(APPEND TENSORRT_BACKEND_MISSING ${package})
  endif()
endforeach()
# The backend uses TensorRT 10+ APIs, where every network is explicit-batch.
if(TENSORRT_INCLUDE_DIR AND EXISTS "${TENSORRT_INCLUDE_DIR}/NvInferVersion.h")
  file(READ "${TENSORRT_INCLUDE_DIR}/NvInferVersion.h" TENSORRT_VERSION_HEADER)
  string(REGEX MATCH "define (TRT_MAJOR_ENTERPRISE|NV_TENSORRT_MAJOR) ([0-9]+)"
    TENSORRT_MAJOR_DEFINE "${TENSORRT_VERSION_HEADER}")
  if(NOT CMAKE_MATCH_2 OR CMAKE_MATCH_2 LESS 10)
    list(APPEND TENSORRT_BACKEND_MISSING "TensorRT>=10 (found ${CMAKE_MATCH_2})")
  endif()
endif()
if(NOT TENSORRT_BACKEND_MISSING)
  message(STATUS "TensorRT GPU backend enabled")
  add_library(ai_sapiens_tensorrt SHARED
    src/policy/tensorrt/engine_cache.cpp
    src/policy/tensorrt/gpu_inference.cpp)
  target_include_directories(ai_sapiens_tensorrt SYSTEM PRIVATE
    ${TENSORRT_INCLUDE_DIR} ${TENSORRT_PARSER_INCLUDE_DIR} ${CUDART_INCLUDE_DIR})
  target_link_libraries(ai_sapiens_tensorrt PRIVATE ${CUDART_LIBRARY}
    ${TENSORRT_LIBRARY} ${TENSORRT_PARSER_LIBRARY} ${ONNXRUNTIME_LIBRARY}
    onnx_proto protobuf::libprotobuf OpenSSL::Crypto Threads::Threads)
  install(TARGETS ai_sapiens_tensorrt LIBRARY DESTINATION lib)
elseif(TENSORRT_LIBRARY OR TENSORRT_INCLUDE_DIR)
  message(WARNING "TensorRT GPU backend disabled; missing: ${TENSORRT_BACKEND_MISSING}")
else()
  message(STATUS "TensorRT not found; building the CPU-only inference backend")
endif()

# Include directories
include_directories(include)

# Keep diagnostic files in this checkout regardless of the launch directory.
set_source_files_properties(src/policy/diagnostics/action_fault_recorder.cpp PROPERTIES
  COMPILE_DEFINITIONS "AI_SAPIENS_SIM2REAL_SOURCE_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}\"")

add_library(input_gap_monitor STATIC src/sensor_handles/input_gap_monitor.cpp)
set_target_properties(input_gap_monitor PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_target_dependencies(input_gap_monitor rclcpp)

# ============================================================================
# Runtime library and executable
# ============================================================================
add_library(sim2real_core STATIC
  src/command_publishers/command_publish_diagnostics.cpp
  src/command_publishers/joint_command_publisher.cpp
  src/config/config_utils.cpp
  src/config/root_config.cpp
  src/config/root_config_validator.cpp
  src/config/root_sections/selectors_config.cpp
  src/config/root_sections/state_behaviors_config.cpp
  src/config/root_sections/state_machine_config.cpp
  src/config/root_sections/teleop_conditions_config.cpp
  src/config/sim2real_config.cpp
  src/controllers/mode_controller.cpp
  src/controllers/policy_controller.cpp
  src/mode_runtime/authority_runtime.cpp
  src/mode_runtime/input_executor.cpp
  src/mode_runtime/mode_state_machine.cpp
  src/mode_runtime/node_executor.cpp
  src/mode_runtime/startup_gate.cpp
  src/observation/configured_observation_group.cpp
  src/observation/observation_manager.cpp
  src/observation/observations.cpp
  src/policy/action_pipeline.cpp
  src/policy/blinkmimic/blinkmimic_config.cpp
  src/policy/blinkmimic/blinkmimic_motion.cpp
  src/policy/blinkmimic/blinkmimic_observation.cpp
  src/policy/blinkmimic/blinkmimic_policy_runtime.cpp
  src/policy/diagnostics/action_fault_diagnostics.cpp
  src/policy/diagnostics/action_fault_recorder.cpp
  src/policy/diagnostics/policy_diagnostics.cpp
  src/policy/diagnostics/policy_fault_capture.cpp
  src/policy/cyclo_wbc/human_observation.cpp
  src/policy/cyclo_wbc/split_inference.cpp
  src/policy/operator_session_runtime.cpp
  src/policy/wbc_teleop/morph_core.cpp
  src/policy/wbc_teleop/sonic_core.cpp
  src/policy/wbc_teleop/wbc_teleop_models.cpp
  src/policy/wbc_teleop/wbc_teleop_runtime.cpp
  src/policy/gait_clock.cpp
  src/policy/mimic/mimic_policy_runtime.cpp
  src/policy/mimic/motion_reference.cpp
  src/policy/onnx_inference.cpp
  src/policy/policy_entry_validator.cpp
  src/policy/policy_runtime.cpp
  src/policy/policy_runtime_loader.cpp
  src/policy/supermimic/supermimic_config.cpp
  src/policy/supermimic/supermimic_motion.cpp
  src/policy/supermimic/supermimic_observation.cpp
  src/policy/supermimic/supermimic_policy_runtime.cpp
  src/sensor_handles/teleop_source_input_handle.cpp
  src/sensor_handles/latent_command_input_handle.cpp
  src/sensor_handles/motion_reference_input_handle.cpp
  src/sensor_handles/teleop_reference_input_handle.cpp
  src/sensor_handles/imu_sensor_handle.cpp
  src/sensor_handles/joint_states_diagnostics.cpp
  src/sensor_handles/joint_states_sensor_handle.cpp
  src/sensor_handles/teleop_input_handle.cpp
  src/sensor_handles/twist_command_handle.cpp
)

ament_target_dependencies(sim2real_core
  rclcpp rcpputils rcutils realtime_tools sensor_msgs geometry_msgs std_msgs
  trajectory_msgs ai_sapiens_interfaces ament_index_cpp)
target_link_libraries(sim2real_core
  input_gap_monitor
  yaml-cpp
  Eigen3::Eigen
  ${ONNXRUNTIME_LIBRARY}
  Threads::Threads
)

add_executable(ai_sapiens_sim2real_node
  src/control_loop.cpp
  src/controllers/mode_ros_interface.cpp
  src/main.cpp
  src/sim2real_node.cpp
  src/mode_runtime/operator_command_inputs.cpp
  src/sensor_handles/api_heartbeat_handle.cpp
)

ament_target_dependencies(ai_sapiens_sim2real_node
  rclcpp
  rcpputils
  rcutils
  realtime_tools
  sensor_msgs
  geometry_msgs
  std_msgs
  control_msgs
  ai_sapiens_interfaces
  pluginlib
)

target_link_libraries(ai_sapiens_sim2real_node sim2real_core)

# ============================================================================
# teleop input plugins
# ============================================================================
add_library(radiomaster_pocket_teleop_input_plugin SHARED
  src/plugins/teleop_input/radiomaster_pocket_teleop_input_plugin.cpp
)

add_library(dualsense_teleop_input_plugin SHARED
  src/teleop_devtools/dualsense/dualsense_teleop_input_plugin.cpp
)

add_library(dualsense_teleop_ui_core SHARED
  src/teleop_devtools/dualsense/dualsense_teleop_ui.cpp
)

add_executable(dualsense_teleop_ui_node
  src/teleop_devtools/dualsense/dualsense_teleop_ui_node.cpp
)

add_library(keyboard_teleop_core SHARED
  src/teleop_devtools/keyboard/keyboard_teleop.cpp
)

add_library(keyboard_teleop_input_plugin SHARED
  src/teleop_devtools/keyboard/keyboard_teleop_input_plugin.cpp
)

add_executable(keyboard_teleop_node
  src/teleop_devtools/keyboard/keyboard_teleop_node.cpp
)

ament_target_dependencies(radiomaster_pocket_teleop_input_plugin
  rclcpp
  realtime_tools
  ai_sapiens_interfaces
  pluginlib
)

ament_target_dependencies(dualsense_teleop_input_plugin
  rclcpp
  realtime_tools
  sensor_msgs
  std_msgs
  pluginlib
)

ament_target_dependencies(dualsense_teleop_ui_node
  rclcpp
  ai_sapiens_interfaces
  ament_index_cpp
  std_msgs
)

ament_target_dependencies(keyboard_teleop_core
  ai_sapiens_interfaces
)

ament_target_dependencies(keyboard_teleop_input_plugin
  rclcpp
  realtime_tools
  ai_sapiens_interfaces
  pluginlib
)

ament_target_dependencies(keyboard_teleop_node
  rclcpp
  ai_sapiens_interfaces
  ament_index_cpp
)

target_link_libraries(radiomaster_pocket_teleop_input_plugin input_gap_monitor
  yaml-cpp
  Eigen3::Eigen
)

target_link_libraries(dualsense_teleop_input_plugin
  yaml-cpp
  Eigen3::Eigen
)

target_link_libraries(keyboard_teleop_core
  yaml-cpp
)

target_link_libraries(keyboard_teleop_input_plugin
  keyboard_teleop_core
  yaml-cpp
  Eigen3::Eigen
)

target_link_libraries(dualsense_teleop_ui_core
  yaml-cpp
  Eigen3::Eigen
)

target_link_libraries(dualsense_teleop_ui_node
  dualsense_teleop_input_plugin
  dualsense_teleop_ui_core
  yaml-cpp
)

target_link_libraries(keyboard_teleop_node
  keyboard_teleop_core
  yaml-cpp
)

pluginlib_export_plugin_description_file(${PROJECT_NAME} plugins/teleop_input_plugins.xml)
pluginlib_export_plugin_description_file(${PROJECT_NAME} plugins/dualsense_teleop_input_plugin.xml)
pluginlib_export_plugin_description_file(
  ${PROJECT_NAME} plugins/keyboard_teleop_input_plugin.xml)

# ============================================================================
# Install
# ============================================================================
install(TARGETS
  ai_sapiens_sim2real_node
  radiomaster_pocket_teleop_input_plugin
  dualsense_teleop_input_plugin
  dualsense_teleop_ui_core
  dualsense_teleop_ui_node
  keyboard_teleop_core
  keyboard_teleop_input_plugin
  keyboard_teleop_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)

# Install include directory
install(DIRECTORY include/
  DESTINATION include
)

# Install config directory
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Install runtime assets when present. Policy assets are often managed outside
# git, but a local install should still carry whatever is available.
install(DIRECTORY assets/
  DESTINATION share/${PROJECT_NAME}/assets
  OPTIONAL
)

# Install launch directory
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(PROGRAMS scripts/run_dualsense_teleop.sh
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # A MorphMimic release header kept byte-for-byte (its manifest checksum is tested).
  set(AMENT_LINT_AUTO_FILE_EXCLUDE test/data/wbc_teleop/morph/model_constants.h)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(rcl REQUIRED)

  ament_add_gtest(test_inference_device test/test_inference_device.cpp)
  target_link_libraries(test_inference_device sim2real_core)
  target_compile_definitions(test_inference_device PRIVATE
    POLICY_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/test/data/common/two_joint_policy/policy.onnx")

  ament_add_gtest(test_input_gap_monitor test/test_input_gap_monitor.cpp)
  ament_target_dependencies(test_input_gap_monitor rclcpp)
  target_link_libraries(test_input_gap_monitor input_gap_monitor)

  ament_add_gtest(test_input_executor test/test_input_executor.cpp)
  target_link_libraries(test_input_executor sim2real_core)

  ament_add_gtest(test_node_executor test/test_node_executor.cpp
    test/ros_test_main.cpp SKIP_LINKING_MAIN_LIBRARIES)
  ament_target_dependencies(test_node_executor rcl)
  target_link_libraries(test_node_executor
    sim2real_core ${CMAKE_DL_LIBS} "-Wl,--wrap=rcl_send_response")

  ament_add_gtest(test_joint_states_sensor_handle test/test_joint_states_sensor_handle.cpp)
  target_link_libraries(test_joint_states_sensor_handle sim2real_core)

  ament_add_gtest(test_joint_command_publisher test/test_joint_command_publisher.cpp
    test/ros_test_main.cpp SKIP_LINKING_MAIN_LIBRARIES)
  ament_target_dependencies(test_joint_command_publisher rcl)
  target_link_libraries(test_joint_command_publisher sim2real_core "-Wl,--wrap=rcl_publish")

  ament_add_gtest(test_twist_command_handle test/test_twist_command_handle.cpp)
  target_link_libraries(test_twist_command_handle sim2real_core)

  # RealtimeRequestGate: accept/consume/discard/busy semantics (header-only).
  ament_add_gtest(test_request_gate test/test_request_gate.cpp)
  ament_target_dependencies(test_request_gate realtime_tools)

  # GaitClock: free-running phase advance/wrap/reset and config parsing.
  ament_add_gtest(test_gait_clock test/test_gait_clock.cpp)
  target_link_libraries(test_gait_clock sim2real_core)
  target_compile_definitions(test_gait_clock PRIVATE
    PHASE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data/command_only_phase")
  ament_add_gtest(test_gait_phase_observation test/test_gait_phase_observation.cpp)
  target_link_libraries(test_gait_phase_observation sim2real_core)
  target_compile_definitions(test_gait_phase_observation PRIVATE
    PHASE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data/command_only_phase")

  ament_add_gtest(test_observation_history test/test_observation_history.cpp)
  target_link_libraries(test_observation_history sim2real_core)

  # StateMachineConfig/RootConfig: config validation and mimic-state detection.
  ament_add_gtest(test_state_machine_config test/test_state_machine_config.cpp)
  target_link_libraries(test_state_machine_config sim2real_core)

  # Startup teleop gate: only Damping/ReadyPose positions release the gate, and
  # an unavailable input never does.
  ament_add_gtest(test_startup_gate test/test_startup_gate.cpp)
  target_link_libraries(test_startup_gate sim2real_core)

  # ModeController: exercise the actual decide/apply path for startup, teleop
  # transitions, and failsafes.
  ament_add_gtest(test_mode_controller test/test_mode_controller.cpp
    test/ros_test_main.cpp SKIP_LINKING_MAIN_LIBRARIES)
  target_link_libraries(test_mode_controller sim2real_core)

  # MotionPlayback: absolute-motion-time seek/completion window.
  ament_add_gtest(test_action_transition test/test_action_transition.cpp)

  ament_add_gtest(test_mimic_heading_alignment test/test_mimic_heading_alignment.cpp)
  target_link_libraries(test_mimic_heading_alignment Eigen3::Eigen)
  ament_add_gtest(test_mimic_entry_guard test/test_mimic_entry_guard.cpp)
  target_link_libraries(test_mimic_entry_guard Eigen3::Eigen)
  ament_add_gtest(test_policy_entry_validator test/test_policy_entry_validator.cpp)
  target_link_libraries(test_policy_entry_validator Eigen3::Eigen yaml-cpp)
  ament_add_gtest(test_imu_validation test/test_imu_validation.cpp)
  target_link_libraries(test_imu_validation sim2real_core)

  ament_add_gtest(test_motion_playback test/test_motion_playback.cpp)
  target_link_libraries(test_motion_playback sim2real_core)

  ament_add_gtest(test_action_fault_recorder test/test_action_fault_recorder.cpp)
  target_link_libraries(test_action_fault_recorder sim2real_core)

  ament_add_gtest(test_policy_action_fault test/test_policy_action_fault.cpp
    test/ros_test_main.cpp SKIP_LINKING_MAIN_LIBRARIES
    test/test_policy_observation_flow.cpp
    test/test_blinkmimic.cpp
    test/test_supermimic.cpp)
  target_link_libraries(test_policy_action_fault sim2real_core)
  target_compile_definitions(test_policy_action_fault PRIVATE
    SUPERMIMIC_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data/supermimic"
    BLINK_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data/blinkmimic"
    COMMON_POLICY_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data/common/two_joint_policy"
    HISTORY_POLICY_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data/common/four_frame_policy")

  # wbc_teleop: SONIC core parity with the GR00T native core, config, entry gate,
  # runtime on shape-only stub models, and the reference handle.
  ament_add_gtest(test_wbc_teleop test/test_wbc_teleop.cpp
    test/ros_test_main.cpp SKIP_LINKING_MAIN_LIBRARIES)
  target_link_libraries(test_wbc_teleop sim2real_core)
  target_compile_definitions(test_wbc_teleop PRIVATE
    WBC_TELEOP_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data/wbc_teleop")

  # Cyclo-BFM human observation (ola31 feature-cyclo-wbc 57a6098, unmodified test).
  ament_add_gtest(test_cyclo_wbc test/test_cyclo_wbc.cpp
    test/ros_test_main.cpp SKIP_LINKING_MAIN_LIBRARIES)
  target_link_libraries(test_cyclo_wbc sim2real_core)

  # AxisRange: zero-preserving normalize/scale/clamp helpers (header-only).
  ament_add_gtest(test_axis_range test/test_axis_range.cpp)

  # TeleopInputHandle: zero stale velocity before the full input-loss failsafe.
  ament_add_gtest(test_teleop_input_handle test/test_teleop_input_handle.cpp)
  target_link_libraries(test_teleop_input_handle sim2real_core)

  ament_add_gtest(
    test_dualsense_teleop_input_plugin
    test/test_dualsense_teleop_input_plugin.cpp)
  target_link_libraries(
    test_dualsense_teleop_input_plugin
    dualsense_teleop_input_plugin
    yaml-cpp)
  ament_target_dependencies(
    test_dualsense_teleop_input_plugin
    rclcpp
    sensor_msgs)

  ament_add_gtest(
    test_dualsense_teleop_ui
    test/test_dualsense_teleop_ui.cpp)
  target_link_libraries(
    test_dualsense_teleop_ui
    dualsense_teleop_ui_core
    yaml-cpp)

  ament_add_gtest(
    test_keyboard_teleop
    test/test_keyboard_teleop.cpp)
  target_link_libraries(
    test_keyboard_teleop
    keyboard_teleop_core
    yaml-cpp)
  ament_target_dependencies(
    test_keyboard_teleop
    ai_sapiens_interfaces)

  ament_add_gtest(
    test_keyboard_teleop_input_plugin
    test/test_keyboard_teleop_input_plugin.cpp)
  target_link_libraries(
    test_keyboard_teleop_input_plugin
    keyboard_teleop_input_plugin
    yaml-cpp)
  ament_target_dependencies(
    test_keyboard_teleop_input_plugin
    rclcpp
    ai_sapiens_interfaces)
endif()

ament_package()
