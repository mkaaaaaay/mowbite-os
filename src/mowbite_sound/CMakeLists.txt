cmake_minimum_required(VERSION 3.8)
project(mowbite_sound)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
# No fused multiply-add, so amd64 and arm64 compute the same results
add_compile_options(-ffp-contract=off)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(ALSA REQUIRED)
find_package(mowbite_api REQUIRED)
find_package(mowbite_hold REQUIRED)
find_package(mowbite_bridge REQUIRED)
find_package(mowbite_map REQUIRED)
find_package(mowbite_journal REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(mowbite_component REQUIRED)
find_package(mowbite_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mowbite_time REQUIRED)
find_package(mowbite_watch REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(OPUS REQUIRED opus)
# libopus (BSD-3-Clause) linked statically: the base of a mower needs no package for the talk.
find_library(OPUS_STATIC NAMES libopus.a HINTS ${OPUS_LIBRARY_DIRS} REQUIRED)
add_library(mowbite_opus INTERFACE)
target_include_directories(mowbite_opus SYSTEM INTERFACE ${OPUS_INCLUDE_DIRS})
target_link_libraries(mowbite_opus INTERFACE ${OPUS_STATIC} m)

add_library(mowbite_sound_wav STATIC src/wav.cpp)
target_include_directories(mowbite_sound_wav PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(mowbite_sound_wav PROPERTIES POSITION_INDEPENDENT_CODE ON)

# minimp3 (CC0-1.0) from github.com/lieff/minimp3 at ea99364f61c14656440e8d77e9c233ccf3124633, only in the converter.
add_library(mowbite_sound_decode STATIC src/decode_mp3.cpp)
target_link_libraries(mowbite_sound_decode mowbite_sound_wav)
target_include_directories(mowbite_sound_decode SYSTEM PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/minimp3)

add_executable(mowbite_sound_convert src/convert_main.cpp)
target_link_libraries(mowbite_sound_convert mowbite_sound_decode mowbite_hold::mowbite_hold_core)

# Situations, the RPC methods, sounds.json, the import and the player without ROS.
add_library(mowbite_sound_core STATIC src/sound_service.cpp src/run_program.cpp src/player.cpp
  src/alsa_output.cpp src/board_sink.cpp src/talk.cpp)
target_link_libraries(mowbite_sound_core mowbite_sound_wav nlohmann_json::nlohmann_json ALSA::ALSA
  mowbite_api::mowbite_api_core mowbite_hold::mowbite_hold_core mowbite_bridge::mowbite_bridge_core
  mowbite_map::mowbite_map_core mowbite_time::mowbite_time_core)
set_target_properties(mowbite_sound_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(mowbite_sound_component SHARED src/sound_node.cpp)
target_link_libraries(mowbite_sound_component mowbite_sound_core mowbite_journal::mowbite_journal
  mowbite_watch::mowbite_watch)
ament_target_dependencies(mowbite_sound_component ament_index_cpp rclcpp rclcpp_components mowbite_msgs std_msgs
  sensor_msgs)
mowbite_component_register(mowbite_sound_component
  PLUGIN "mowbite_sound::SoundNode"
  EXECUTABLE mowbite_sound_node)

# The talk of the app from the stream server, decoded with libopus (BSD-3-Clause): a process of its own.
add_library(mowbite_sound_talk_stream STATIC src/talk_stream.cpp)
target_include_directories(mowbite_sound_talk_stream PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
add_executable(mowbite_talk src/talk_main.cpp)
target_link_libraries(mowbite_talk mowbite_sound_talk_stream mowbite_opus)

install(TARGETS mowbite_sound_convert mowbite_talk DESTINATION lib/${PROJECT_NAME})
install(TARGETS mowbite_sound_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(FILES third_party/minimp3/LICENSE DESTINATION share/${PROJECT_NAME}/minimp3)
install(FILES /usr/share/doc/libopus-dev/copyright DESTINATION share/${PROJECT_NAME}/opus)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # The talk as the app sends it, for these tests and the sims; not in the image, which builds without tests.
  add_executable(mowbite_talk_sender test/talk_sender.cpp)
  target_link_libraries(mowbite_talk_sender mowbite_sound_talk_stream mowbite_opus)
  install(TARGETS mowbite_talk_sender DESTINATION lib/${PROJECT_NAME})
  ament_add_gtest(mowbite_sound_test test/test_sound_service.cpp test/test_convert.cpp test/test_board_sink.cpp
    test/test_player.cpp test/test_talk_stream.cpp test/test_talk.cpp TIMEOUT 300)
  target_link_libraries(mowbite_sound_test mowbite_sound_core mowbite_sound_decode mowbite_sound_talk_stream
    mowbite_opus)
  target_compile_definitions(mowbite_sound_test PRIVATE
    TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data"
    CONVERTER="$<TARGET_FILE:mowbite_sound_convert>"
    TALK_PROGRAM="$<TARGET_FILE:mowbite_talk>"
    TALK_SENDER="$<TARGET_FILE:mowbite_talk_sender>")
  # For the launch test of mowbite_sim; not in the image, which builds without tests.
  install(FILES test/data/tone.mp3 DESTINATION share/${PROJECT_NAME}/test_data)
endif()

ament_package()
