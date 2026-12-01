cmake_minimum_required(VERSION 3.16)
project(hexapod_core VERSION 0.1.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 核心库不依赖 ROS。ROS 环境提供 ament 导出；普通电脑也能独立构建。
find_package(ament_cmake QUIET)
find_package(nlohmann_json 3.10 REQUIRED)

add_library(hexapod_core src/robot_model.cpp src/joint_mapper.cpp src/leg_kinematics.cpp src/leg_candidate_selector.cpp src/body_ik_solver.cpp
            src/joint_interpolation.cpp src/leg_path_sampler.cpp src/leg_path_checker.cpp src/body_segment_planner.cpp src/foot_trajectory.cpp
            src/tripod_phase.cpp src/body_pose.cpp src/body_motion.cpp src/body_foot_targets.cpp src/gait_foot_state.cpp src/swing_landing.cpp src/tripod_timing.cpp src/tripod_sampling.cpp src/tripod_foot_cycle.cpp src/tripod_cycle_planner.cpp src/foot_clearance_policy.cpp)
target_sources(hexapod_core PRIVATE src/body_segment_constraints.cpp src/tripod_sequence_planner.cpp src/tripod_sequence_timeline.cpp src/walking_plan.cpp)
target_compile_features(hexapod_core PUBLIC cxx_std_17)
target_include_directories(hexapod_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(hexapod_core PRIVATE nlohmann_json::nlohmann_json)
if(MSVC)
  target_compile_options(hexapod_core PRIVATE /W4 /utf-8)
else()
  target_compile_options(hexapod_core PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

install(TARGETS hexapod_core EXPORT hexapod_core_targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(EXPORT hexapod_core_targets
  NAMESPACE hexapod_core:: DESTINATION share/${PROJECT_NAME}/cmake)
if(ament_cmake_FOUND)
  ament_export_targets(hexapod_core_targets HAS_LIBRARY_TARGET)
  ament_export_dependencies(nlohmann_json)
  ament_package()
endif()
