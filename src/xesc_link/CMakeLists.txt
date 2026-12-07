cmake_minimum_required(VERSION 3.8)
project(xesc_link)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
# No fused multiply-add, so amd64 and arm64 compute the same results
add_compile_options(-ffp-contract=off)

find_package(ament_cmake REQUIRED)
find_package(mowbite_serial REQUIRED)

# The protocols of both regulator types without ROS, testable on any machine.
add_library(xesc_link_core STATIC src/xesc2040_codec.cpp src/vesc_codec.cpp)
target_include_directories(xesc_link_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(xesc_link_core mowbite_serial::mowbite_serial)
set_target_properties(xesc_link_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS xesc_link_core
  EXPORT export_xesc_link
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(xesc_link_test test/test_xesc2040_codec.cpp test/test_vesc_codec.cpp)
  target_link_libraries(xesc_link_test xesc_link_core)
endif()

ament_export_targets(export_xesc_link HAS_LIBRARY_TARGET)
ament_export_dependencies(mowbite_serial)
ament_package()
