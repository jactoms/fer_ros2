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
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Core: no ROS, Eigen only (filters, fault model, target provider).
add_library(handover_core STATIC
  src/core/kalman.cpp
  src/core/fault_model.cpp
  src/core/target_provider.cpp
  src/core/reach_predictor.cpp
  src/core/settled_detector.cpp
)
set_target_properties(handover_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(handover_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(handover_core Eigen3::Eigen)

set(node_dependencies geometry_msgs nav_msgs rclcpp std_msgs tf2 tf2_ros)

add_executable(hand_estimator src/hand_estimator_node.cpp)
target_link_libraries(hand_estimator handover_core)
ament_target_dependencies(hand_estimator ${node_dependencies})

add_executable(hand_faults src/hand_faults_node.cpp)
target_link_libraries(hand_faults handover_core)
ament_target_dependencies(hand_faults ${node_dependencies})

add_executable(handover_target src/handover_target_node.cpp)
target_link_libraries(handover_target handover_core)
ament_target_dependencies(handover_target ${node_dependencies})

add_executable(handover_settled src/handover_settled_node.cpp)
target_link_libraries(handover_settled handover_core)
ament_target_dependencies(handover_settled ${node_dependencies} std_srvs)

install(TARGETS hand_estimator hand_faults handover_target handover_settled
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/handover_demo.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../.clang-format")
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_kalman test/test_kalman.cpp)
  target_link_libraries(test_kalman handover_core)
  ament_add_gtest(test_fault_model test/test_fault_model.cpp)
  target_link_libraries(test_fault_model handover_core)
  ament_add_gtest(test_target_provider test/test_target_provider.cpp)
  target_link_libraries(test_target_provider handover_core)
  ament_add_gtest(test_imm test/test_imm.cpp)
  target_link_libraries(test_imm handover_core)
  ament_add_gtest(test_reach_predictor test/test_reach_predictor.cpp)
  target_link_libraries(test_reach_predictor handover_core)
  ament_add_gtest(test_settled_detector test/test_settled_detector.cpp)
  target_link_libraries(test_settled_detector handover_core)
endif()

ament_export_dependencies(eigen3_cmake_module Eigen3)
ament_package()
