cmake_minimum_required(VERSION 3.8)
project(om_v1_board)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
# No fused multiply-add, so amd64 and arm64 compute the same results
add_compile_options(-ffp-contract=off)

find_package(ament_cmake REQUIRED)
find_package(mowbite_serial REQUIRED)

# The protocol of the board without ROS, testable on any machine.
add_library(om_v1_board_core STATIC src/board_codec.cpp)
target_include_directories(om_v1_board_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(om_v1_board_core mowbite_serial::mowbite_serial)
set_target_properties(om_v1_board_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS om_v1_board_core
  EXPORT export_om_v1_board
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(om_v1_board_test test/test_board_codec.cpp)
  target_link_libraries(om_v1_board_test om_v1_board_core)
endif()

ament_export_targets(export_om_v1_board HAS_LIBRARY_TARGET)
ament_export_dependencies(mowbite_serial)
ament_package()
