cmake_minimum_required(VERSION 3.16)
project(hope_planner_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hope_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(hope_planner_core
  src/batch_physics_estimator.cpp
  src/spin_estimator.cpp
  src/trajectory_predictor.cpp
  src/racket_target_planner.cpp
  src/reach_permission.cpp
  src/schema2_packer.cpp
  src/schema3_packer.cpp
  src/audit_logger.cpp
  src/post_net_one_shot.cpp
  src/incoming_trajectory.cpp
  src/adaptive_flight_commit.cpp
  src/flight_packet.cpp
  src/question_bank_fixture.cpp
)
find_path(HOPE_RECORDING_INCLUDE_DIR a3_deploy/recording_file.hpp
  HINTS "${CMAKE_CURRENT_SOURCE_DIR}/../../../a3_deploy/a3_deploy_example/src/a3/a3_deploy_onnx_ref/include"
  REQUIRED)
target_include_directories(hope_planner_core PUBLIC $<BUILD_INTERFACE:${HOPE_RECORDING_INCLUDE_DIR}>)
install(FILES "${HOPE_RECORDING_INCLUDE_DIR}/a3_deploy/session_home_contract.hpp" DESTINATION include/a3_deploy)
target_include_directories(hope_planner_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(hope_planner_core PUBLIC
  Eigen3::Eigen
  ${hope_msgs_TARGETS}
)

add_executable(hope_planner_cpp_node
  src/planner_node.cpp
  src/main.cpp
)
target_include_directories(hope_planner_cpp_node PRIVATE include)
target_link_libraries(hope_planner_cpp_node PRIVATE
  hope_planner_core
  Eigen3::Eigen
  rclcpp::rclcpp
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${hope_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${rcl_interfaces_TARGETS}
  ${visualization_msgs_TARGETS}
)

add_executable(hope_planner_cpp_replay src/replay_main.cpp)
target_include_directories(hope_planner_cpp_replay PRIVATE include)
target_link_libraries(hope_planner_cpp_replay PRIVATE hope_planner_core Eigen3::Eigen yaml-cpp)
ament_target_dependencies(hope_planner_cpp_replay PUBLIC ament_index_cpp)

add_executable(hope_ball_flight_packetizer
  src/laptop_play_state.cpp
  src/flight_packetizer_node.cpp
  src/flight_packetizer_main.cpp
)
target_include_directories(hope_ball_flight_packetizer PRIVATE include)
target_link_libraries(hope_ball_flight_packetizer PRIVATE
  hope_planner_core
  Eigen3::Eigen
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${hope_msgs_TARGETS}
  ${std_msgs_TARGETS} ${std_srvs_TARGETS}
)

install(TARGETS
  hope_planner_core
  hope_planner_cpp_node
  hope_planner_cpp_replay
  hope_ball_flight_packetizer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/audit_bounce_transition.py
  scripts/audit_model21800_replay.py
  scripts/audit_spin_observability.py
  scripts/compare_cpp_python_planner.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_swing_side_support test/test_swing_side_support.cpp)
  target_include_directories(test_swing_side_support PRIVATE include)
  ament_add_gtest(test_local_play_state_status test/test_local_play_state_status.cpp)
  target_include_directories(test_local_play_state_status PRIVATE include)
  ament_add_gtest(test_laptop_play_state test/test_laptop_play_state.cpp src/laptop_play_state.cpp)
  target_link_libraries(test_laptop_play_state hope_planner_core Eigen3::Eigen)
  # ROS age/watchdog checks require wall-paced trajectories. The rate/scheduler
  # matrix and one-second inter-point holds need margin on slower CI hosts.
  ament_add_gtest(test_laptop_state_gate test/test_laptop_state_gate.cpp
    src/flight_packetizer_node.cpp src/laptop_play_state.cpp TIMEOUT 120)
  target_link_libraries(test_laptop_state_gate hope_planner_core Eigen3::Eigen rclcpp::rclcpp
    ${geometry_msgs_TARGETS} ${hope_msgs_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS})
  ament_add_gtest(test_ball_y_filter_controls test/test_ball_y_filter_controls.cpp src/planner_node.cpp)
  target_include_directories(test_ball_y_filter_controls PRIVATE include)
  target_link_libraries(test_ball_y_filter_controls hope_planner_core Eigen3::Eigen rclcpp::rclcpp
    ${diagnostic_msgs_TARGETS} ${geometry_msgs_TARGETS} ${hope_msgs_TARGETS}
    ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${rcl_interfaces_TARGETS} ${visualization_msgs_TARGETS})
  ament_add_gtest(test_ball_y_filter test/test_ball_y_filter.cpp)
  target_include_directories(test_ball_y_filter PRIVATE include)
  ament_add_gtest(test_spin_physics test/test_spin_physics.cpp)
  target_link_libraries(test_spin_physics hope_planner_core Eigen3::Eigen)
  ament_add_gtest(test_future_contact_predictor test/test_future_contact_predictor.cpp)
  target_link_libraries(test_future_contact_predictor hope_planner_core Eigen3::Eigen)
  ament_add_gtest(test_batch_physics_estimator test/test_batch_physics_estimator.cpp)
  target_link_libraries(test_batch_physics_estimator hope_planner_core Eigen3::Eigen)
  target_include_directories(test_batch_physics_estimator PRIVATE include)

  ament_add_gtest(test_trajectory_and_stage3 test/test_trajectory_and_stage3.cpp)
  target_link_libraries(test_trajectory_and_stage3 hope_planner_core Eigen3::Eigen yaml-cpp)
  target_compile_definitions(test_trajectory_and_stage3 PRIVATE
    HOPE_PLANNER_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  target_include_directories(test_trajectory_and_stage3 PRIVATE include)

  ament_add_gtest(test_runtime_plane_reference test/test_runtime_plane_reference.cpp)
  target_include_directories(test_runtime_plane_reference PRIVATE include)

  ament_add_gtest(test_target_turn_guard test/test_target_turn_guard.cpp)
  target_link_libraries(test_target_turn_guard hope_planner_core Eigen3::Eigen)
  target_include_directories(test_target_turn_guard PRIVATE include)

  ament_add_gtest(test_prediction_event_order test/test_prediction_event_order.cpp)
  target_link_libraries(test_prediction_event_order hope_planner_core Eigen3::Eigen)
  target_include_directories(test_prediction_event_order PRIVATE include)

  ament_add_gtest(test_schema2 test/test_schema2.cpp)
  target_link_libraries(test_schema2 hope_planner_core Eigen3::Eigen)
  target_include_directories(test_schema2 PRIVATE include)

  ament_add_gtest(test_spin_estimator test/test_spin_estimator.cpp)
  target_link_libraries(test_spin_estimator hope_planner_core Eigen3::Eigen)
  target_include_directories(test_spin_estimator PRIVATE include)

  ament_add_gtest(test_audit_logger test/test_audit_logger.cpp)
  target_link_libraries(test_audit_logger hope_planner_core Eigen3::Eigen)
  target_include_directories(test_audit_logger PRIVATE include)

  ament_add_gtest(test_post_net_one_shot test/test_post_net_one_shot.cpp)
  target_link_libraries(test_post_net_one_shot hope_planner_core Eigen3::Eigen)
  target_include_directories(test_post_net_one_shot PRIVATE include)

  ament_add_gtest(test_incoming_trajectory test/test_incoming_trajectory.cpp)
  target_link_libraries(test_incoming_trajectory hope_planner_core Eigen3::Eigen)
  target_include_directories(test_incoming_trajectory PRIVATE include)

  ament_add_gtest(test_first_bounce_spin test/test_first_bounce_spin.cpp)
  target_link_libraries(test_first_bounce_spin hope_planner_core Eigen3::Eigen)
  target_include_directories(test_first_bounce_spin PRIVATE include)
  ament_add_gtest(test_flight_spin test/test_flight_spin.cpp)
  target_link_libraries(test_flight_spin hope_planner_core Eigen3::Eigen)
  target_include_directories(test_flight_spin PRIVATE include)
  ament_add_gtest(test_own_bounce_spin test/test_own_bounce_spin.cpp)
  target_link_libraries(test_own_bounce_spin hope_planner_core Eigen3::Eigen)
  target_include_directories(test_own_bounce_spin PRIVATE include)

  ament_add_gtest(test_adaptive_flight_commit test/test_adaptive_flight_commit.cpp)
  target_link_libraries(test_adaptive_flight_commit hope_planner_core Eigen3::Eigen)
  target_include_directories(test_adaptive_flight_commit PRIVATE include)

  ament_add_gtest(test_flight_packet test/test_flight_packet.cpp)
  target_link_libraries(test_flight_packet hope_planner_core Eigen3::Eigen)
  target_include_directories(test_flight_packet PRIVATE include)
  ament_add_gtest(test_flight_packet_qos test/test_flight_packet_qos.cpp)
  target_include_directories(test_flight_packet_qos PRIVATE include)
  target_link_libraries(test_flight_packet_qos rclcpp::rclcpp ${hope_msgs_TARGETS})

  ament_add_gtest(test_question_bank_fixture test/test_question_bank_fixture.cpp)
  target_link_libraries(test_question_bank_fixture hope_planner_core Eigen3::Eigen)
  target_include_directories(test_question_bank_fixture PRIVATE include)

  ament_add_gtest(test_planner_runtime_plane test/test_planner_runtime_plane.cpp src/planner_node.cpp)
  target_include_directories(test_planner_runtime_plane PRIVATE include)
  target_link_libraries(test_planner_runtime_plane hope_planner_core Eigen3::Eigen rclcpp::rclcpp
    ${diagnostic_msgs_TARGETS} ${geometry_msgs_TARGETS} ${hope_msgs_TARGETS} ${std_msgs_TARGETS}
    ${std_srvs_TARGETS} ${rcl_interfaces_TARGETS} ${visualization_msgs_TARGETS})

  ament_add_gtest(test_planner_node_one_shot
    test/test_planner_node_one_shot.cpp
    src/planner_node.cpp
  )
  target_include_directories(test_planner_node_one_shot PRIVATE include)
  target_link_libraries(test_planner_node_one_shot
    hope_planner_core
    Eigen3::Eigen
    rclcpp::rclcpp
    ${diagnostic_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${hope_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
  ${rcl_interfaces_TARGETS}
  ${visualization_msgs_TARGETS}
  )

  ament_add_gtest(test_planner_node_turn_guard
    test/test_planner_node_turn_guard.cpp
    src/planner_node.cpp
  )
  target_include_directories(test_planner_node_turn_guard PRIVATE include)
  target_link_libraries(test_planner_node_turn_guard
    hope_planner_core
    Eigen3::Eigen
    rclcpp::rclcpp
    ${diagnostic_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${hope_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
  ${rcl_interfaces_TARGETS}
  ${visualization_msgs_TARGETS}
  )

  ament_add_gtest(test_flight_packet_pipeline
    src/laptop_play_state.cpp
    test/test_flight_packet_pipeline.cpp
    src/planner_node.cpp
    src/flight_packetizer_node.cpp
  )
  target_include_directories(test_flight_packet_pipeline PRIVATE include)
  target_link_libraries(test_flight_packet_pipeline
    hope_planner_core
    Eigen3::Eigen
    rclcpp::rclcpp
    ${diagnostic_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${hope_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
  ${rcl_interfaces_TARGETS}
  ${visualization_msgs_TARGETS}
  )
  foreach(test_target test_planner_runtime_plane test_planner_node_one_shot
                      test_planner_node_turn_guard test_flight_packet_pipeline)
    target_compile_definitions(${test_target} PRIVATE
      HOPE_PLANNER_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
  endforeach()
endif()

ament_export_include_directories(include)
ament_export_libraries(hope_planner_core)
ament_export_dependencies(Eigen3 hope_msgs)
ament_package()
