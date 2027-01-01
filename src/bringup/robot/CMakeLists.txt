cmake_minimum_required(VERSION 3.8)
project(robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(mission_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(dwb_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(heading_rate_critic SHARED src/heading_rate_critic.cpp)
target_compile_features(heading_rate_critic PUBLIC cxx_std_17)
ament_target_dependencies(heading_rate_critic dwb_core pluginlib)
pluginlib_export_plugin_description_file(dwb_core heading_critic.xml)
install(TARGETS heading_rate_critic LIBRARY DESTINATION lib)

add_library(se2_docking_controller SHARED src/se2_docking_controller.cpp)
target_compile_features(se2_docking_controller PUBLIC cxx_std_17)
target_include_directories(se2_docking_controller PRIVATE include)
ament_target_dependencies(se2_docking_controller
  geometry_msgs mission_interfaces nav_msgs nav2_core nav2_costmap_2d pluginlib rclcpp
  rclcpp_lifecycle tf2_ros tf2_geometry_msgs)
pluginlib_export_plugin_description_file(nav2_core controller_plugin.xml)
install(TARGETS se2_docking_controller LIBRARY DESTINATION lib)
install(FILES controller_plugin.xml DESTINATION share/${PROJECT_NAME})

add_executable(localization_input_guard src/localization_input_guard.cpp)
ament_target_dependencies(localization_input_guard
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
)

install(TARGETS localization_input_guard
  DESTINATION lib/${PROJECT_NAME}
)

add_library(pass_through_goal_checker SHARED
  src/pass_through_goal_checker.cpp
)
set_target_properties(pass_through_goal_checker PROPERTIES
  INTERPROCEDURAL_OPTIMIZATION OFF
)
ament_target_dependencies(pass_through_goal_checker
  geometry_msgs nav2_core nav2_costmap_2d pluginlib rclcpp rclcpp_lifecycle
)
pluginlib_export_plugin_description_file(nav2_core goal_checker_plugin.xml)
install(TARGETS pass_through_goal_checker
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(FILES goal_checker_plugin.xml DESTINATION share/${PROJECT_NAME})

install(DIRECTORY
  launch config urdf runtime_params
  DESTINATION share/${PROJECT_NAME}
)

# Zenoh bridge configuration is shared by the three physical-machine
# bringups.  Keep the source-of-truth at the workspace-level config path,
# while installing it with robot so launch files work from an installed tree.
install(DIRECTORY
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../config/zenoh
  DESTINATION share/${PROJECT_NAME}/config
)

# GLIM only accepts a single config directory containing a "config.json"
# that it reads at startup, so the CPU-backend variant needs its own
# directory (glim_config_cpu) rather than a config-file switch. Install a
# second copy of glim_config/ with config.json / config_ros.json swapped
# for their CPU-backend + headless-viewer counterparts.
install(DIRECTORY config/glim_config/
  DESTINATION share/${PROJECT_NAME}/config/glim_config_cpu
  PATTERN "config.json" EXCLUDE
  PATTERN "config_ros.json" EXCLUDE
)

install(FILES config/glim_config/config_cpu.json
  DESTINATION share/${PROJECT_NAME}/config/glim_config_cpu
  RENAME config.json
)

install(FILES config/glim_config/config_ros_cpu.json
  DESTINATION share/${PROJECT_NAME}/config/glim_config_cpu
  RENAME config_ros.json
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_heading_rate test/test_heading_rate.cpp)
  ament_target_dependencies(test_heading_rate dwb_core pluginlib)
  ament_add_gtest(test_se2_tracking test/test_se2_tracking.cpp)
  target_include_directories(test_se2_tracking PRIVATE include)
  target_compile_features(test_se2_tracking PUBLIC cxx_std_17)
  ament_add_gtest(test_selective_heading_goal_checker test/test_selective_heading_goal_checker.cpp)
  ament_target_dependencies(test_selective_heading_goal_checker
    geometry_msgs nav2_core nav2_costmap_2d pluginlib rclcpp rclcpp_lifecycle)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_livox_config test/test_livox_config.py)
  ament_add_pytest_test(test_launch_roles test/test_launch_roles.py)
  ament_add_pytest_test(test_ntrip_relay test/test_ntrip_relay.py)
  ament_add_pytest_test(test_glim_sensor_pose_contract test/test_glim_sensor_pose_contract.py)
  ament_add_pytest_test(test_gnss_antenna_geometry test/test_gnss_antenna_geometry.py)
  ament_add_pytest_test(test_platform_manifest test/test_platform_manifest.py)
  ament_add_pytest_test(test_thruster_profile_guard test/test_thruster_profile_guard.py)
  ament_add_pytest_test(test_pool_map_heading test/test_pool_map_heading.py)
endif()

install(PROGRAMS scripts/gnss_heading_imu.py DESTINATION lib/${PROJECT_NAME} RENAME gnss_heading_imu)

install(PROGRAMS scripts/runtime_parameter_sync.py DESTINATION lib/robot)
install(PROGRAMS scripts/agx_rosbag_record_manager.py DESTINATION lib/robot RENAME agx_rosbag_record_manager)

install(PROGRAMS scripts/ntrip_relay.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/pool_map_heading.py DESTINATION lib/robot RENAME pool_map_heading)

# The AGX engine is already versioned as a compressed archive. Keep best.engine for Jetson.
set(agx_engine best.trt11-agx-orin.fast.engine)
set(agx_archive "${CMAKE_CURRENT_SOURCE_DIR}/config/yolo_model/${agx_engine}.gz")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${agx_archive}")
execute_process(COMMAND gzip -dc "${agx_archive}"
  OUTPUT_FILE "${CMAKE_CURRENT_BINARY_DIR}/${agx_engine}" RESULT_VARIABLE gzip_result)
file(SHA256 "${CMAKE_CURRENT_BINARY_DIR}/${agx_engine}" agx_hash)
if(NOT gzip_result EQUAL 0 OR NOT agx_hash STREQUAL "403f061cf029dd6578da582e30268a00cd30f43c6806aa87e5785028084adba8")
  message(FATAL_ERROR "Invalid AGX TensorRT engine archive")
endif()
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/${agx_engine}" DESTINATION share/${PROJECT_NAME}/config/yolo_model)

ament_package()
