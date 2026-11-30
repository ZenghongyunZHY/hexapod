cmake_minimum_required(VERSION 3.16)
project(hexapod_bringup LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
include(CTest)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  enable_language(CXX)
  find_package(ament_index_cpp REQUIRED)
  find_package(nlohmann_json 3.10 REQUIRED)
  find_package(rcl_yaml_param_parser REQUIRED)
  find_package(rcutils REQUIRED)
  add_executable(hexapod_launch src/hexapod_launch.cpp)
  target_compile_features(hexapod_launch PRIVATE cxx_std_17)
  target_compile_options(hexapod_launch PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_link_libraries(hexapod_launch PRIVATE
    ament_index_cpp::ament_index_cpp nlohmann_json::nlohmann_json
    rcl_yaml_param_parser::rcl_yaml_param_parser rcutils::rcutils)
  install(TARGETS hexapod_launch DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

  if(BUILD_TESTING)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME hardware_v1_pty
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/hardware_v1_pty.py"
        "${CMAKE_CURRENT_SOURCE_DIR}/../../config/robot_hardware.json")
    set_tests_properties(hardware_v1_pty PROPERTIES TIMEOUT 85)
  endif()
endif()

ament_package()
