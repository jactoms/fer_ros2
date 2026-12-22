cmake_minimum_required(VERSION 3.10)
project(fer_handover)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Core: no ROS, Eigen only (target provider, success detector, age check of the gripper pose).
# The hand estimator is robot_localization's EKF (config/hand_estimator.yaml,
# launch/hand_estimator.launch.py).
add_library(handover_core STATIC
  src/core/target_provider.cpp
  src/core/settled_detector.cpp
  src/core/pose_age.cpp
)
set_target_properties(handover_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(handover_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(handover_core Eigen3::Eigen)

set(node_dependencies geometry_msgs nav_msgs rcl_interfaces rclcpp std_msgs tf2 tf2_ros)

add_executable(handover_target src/handover_target_node.cpp)
target_link_libraries(handover_target handover_core)
ament_target_dependencies(handover_target ${node_dependencies})

add_executable(handover_settled src/handover_settled_node.cpp)
target_link_libraries(handover_settled handover_core)
ament_target_dependencies(handover_settled ${node_dependencies} std_srvs)

install(TARGETS handover_target handover_settled
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../.clang-format")
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_target_provider test/test_target_provider.cpp)
  target_link_libraries(test_target_provider handover_core)
  ament_add_gtest(test_settled_detector test/test_settled_detector.cpp)
  target_link_libraries(test_settled_detector handover_core)
  ament_add_gtest(test_pose_age test/test_pose_age.cpp)
  target_link_libraries(test_pose_age handover_core)

  # Both nodes against an old gripper pose: the real executables, driven by a gtest binary.
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest_executable(test_gripper_age_nodes test/test_gripper_age_nodes.cpp)
  ament_target_dependencies(test_gripper_age_nodes ${node_dependencies} std_srvs)
  add_launch_test(test/gripper_age_nodes_test.launch.py
    TIMEOUT 120
    ARGS "test_binary:=$<TARGET_FILE:test_gripper_age_nodes>")
  # The same tests with the gripper from the motion server's TCP pose topic instead of TF.
  add_launch_test(test/gripper_age_nodes_test.launch.py
    TARGET test_gripper_age_nodes_topic
    TIMEOUT 120
    ARGS "test_binary:=$<TARGET_FILE:test_gripper_age_nodes>" "gripper_source:=topic")
endif()

ament_export_dependencies(eigen3_cmake_module Eigen3)
ament_package()
