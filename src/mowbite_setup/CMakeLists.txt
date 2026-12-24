cmake_minimum_required(VERSION 3.8)
project(mowbite_setup)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
# No fused multiply-add, so amd64 and arm64 compute the same results
add_compile_options(-ffp-contract=off)

find_package(ament_cmake REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(mowbite_api REQUIRED)
find_package(mowbite_hold REQUIRED)
find_package(mowbite_bridge REQUIRED)
find_package(mowbite_map REQUIRED)
find_package(mowbite_ntrip REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(mowbite_component REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(mowbite_msgs REQUIRED)
find_package(mowbite_watch REQUIRED)
find_package(mowbite_serial REQUIRED)

# The step list of a platform, the program over it and the parameter file it writes, without ROS.
add_library(mowbite_setup_core STATIC src/steps.cpp src/program.cpp src/motion.cpp src/ground.cpp src/blade.cpp
            src/summary.cpp src/hardware.cpp src/firmware.cpp src/layer.cpp src/platform_choice.cpp src/ports.cpp
            src/report.cpp src/link_sum.cpp src/firmware_proof.cpp)
target_include_directories(mowbite_setup_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mowbite_setup_core mowbite_api::mowbite_api_core mowbite_hold::mowbite_hold_core
  mowbite_serial::mowbite_serial nlohmann_json::nlohmann_json)
set_target_properties(mowbite_setup_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Checks a step list (JSON on stdin) and its images (folder as argument) by the rules of the node.
add_executable(mowbite_setup_check src/check_main.cpp)
target_link_libraries(mowbite_setup_check mowbite_setup_core)

add_library(mowbite_setup_component SHARED src/setup_node.cpp)
target_link_libraries(mowbite_setup_component mowbite_setup_core mowbite_hold::mowbite_hold_core
  mowbite_bridge::mowbite_bridge_core mowbite_map::mowbite_map_core mowbite_ntrip::mowbite_ntrip_core
  mowbite_watch::mowbite_watch)
ament_target_dependencies(mowbite_setup_component rclcpp rclcpp_components geometry_msgs sensor_msgs std_msgs
                          mowbite_msgs)
mowbite_component_register(mowbite_setup_component
  PLUGIN "mowbite_setup::SetupNode"
  EXECUTABLE mowbite_setup_node)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS mowbite_setup_check DESTINATION lib/${PROJECT_NAME})
install(TARGETS mowbite_setup_core mowbite_setup_component
  EXPORT export_mowbite_setup
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Under ASan single firmware tests take up to nine minutes, the whole binary about 22.
  ament_add_gtest(mowbite_setup_test test/test_steps.cpp test/test_program.cpp test/test_motion.cpp
                  test/test_layer.cpp test/test_summary.cpp test/test_hardware.cpp test/test_platform_choice.cpp
                  test/test_ports.cpp test/test_firmware_proof.cpp
                  TIMEOUT 3600)
  target_link_libraries(mowbite_setup_test mowbite_setup_core)
endif()

ament_export_targets(export_mowbite_setup HAS_LIBRARY_TARGET)
ament_export_dependencies(mowbite_api mowbite_hold mowbite_serial nlohmann_json)
ament_package()
