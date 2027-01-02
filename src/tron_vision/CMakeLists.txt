cmake_minimum_required(VERSION 3.8)
project(tron_vision)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
# No fused multiply-add, so amd64 and arm64 compute the same results
add_compile_options(-ffp-contract=off)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mowbite_msgs REQUIRED)
find_package(mowbite_serial REQUIRED)
find_package(mowbite_watch REQUIRED)
find_package(mowbite_obstacles REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(TURBOJPEG REQUIRED IMPORTED_TARGET libturbojpeg)

# Cameras, exposure, NPU model, detection decoding, pictures, the H.264 stream and the marker of the docking station
# without ROS. The NPU runtime and the media library of the encoder are loaded at run time, never linked.
add_library(tron_vision_core STATIC src/npu_model.cpp src/model_check.cpp src/yolo_decode.cpp src/frame_convert.cpp
  src/exposure.cpp src/v4l2_camera.cpp src/crash_guard.cpp src/budget.cpp src/vision_loop.cpp src/tron_camera.cpp
  src/text_file.cpp src/preview.cpp src/h264_rtp.cpp src/rtsp_server.cpp src/h264_encoder.cpp src/h264_stream.cpp
  src/marked_encoder.cpp src/stereo_camera.cpp src/stereo_loop.cpp src/lens_model.cpp src/dock_marker.cpp
  src/dock_pose.cpp src/dock_exposure.cpp src/jpeg_luma.cpp src/rear_camera.cpp src/rear_loop.cpp src/preview_loop.cpp
  src/inference_worker.cpp src/video_feed.cpp src/dma_frames.cpp src/frame_recorder.cpp src/gain_level.cpp
  src/stereo_lens.cpp src/stereo_depth.cpp src/obstacle_sight.cpp src/obstacle_core.cpp src/shadow_model.cpp
  src/shape.cpp src/shape_worker.cpp src/rear_watch.cpp src/shot_ring.cpp)
target_include_directories(tron_vision_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(tron_vision_core ${CMAKE_DL_LIBS} PkgConfig::TURBOJPEG mowbite_obstacles::mowbite_obstacles_ground)
set_target_properties(tron_vision_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The node, a process of its own outside the container: a crash of the NPU runtime takes nothing else along.
# The H.264 stream of the camera nodes with its parameters.
add_library(tron_video_out_lib STATIC src/video_out.cpp)
target_link_libraries(tron_video_out_lib tron_vision_core)
ament_target_dependencies(tron_video_out_lib rclcpp mowbite_msgs ament_index_cpp std_srvs)

add_library(tron_vision_node_lib STATIC src/vision_node.cpp)
target_link_libraries(tron_vision_node_lib tron_vision_core tron_video_out_lib mowbite_serial::mowbite_serial
  mowbite_watch::mowbite_watch)
ament_target_dependencies(tron_vision_node_lib rclcpp mowbite_msgs sensor_msgs std_srvs)
add_executable(tron_vision_node src/vision_node_main.cpp)
target_link_libraries(tron_vision_node tron_vision_node_lib)
install(TARGETS tron_vision_node RUNTIME DESTINATION lib/${PROJECT_NAME})

# hw/obstacles of the stereo and the rear camera.
add_library(tron_obstacles_message_lib STATIC src/obstacles_message.cpp)
target_link_libraries(tron_obstacles_message_lib tron_vision_core)
ament_target_dependencies(tron_obstacles_message_lib rclcpp mowbite_msgs)

# The live picture of the stereo camera, a process of its own: a crash in the media library takes nothing else along.
add_library(tron_stereo_node_lib STATIC src/stereo_node.cpp)
target_link_libraries(tron_stereo_node_lib tron_vision_core tron_obstacles_message_lib mowbite_serial::mowbite_serial
  mowbite_watch::mowbite_watch)
ament_target_dependencies(tron_stereo_node_lib rclcpp mowbite_msgs std_msgs ament_index_cpp std_srvs)
add_executable(tron_stereo_node src/stereo_node_main.cpp)
target_link_libraries(tron_stereo_node tron_stereo_node_lib)
install(TARGETS tron_stereo_node RUNTIME DESTINATION lib/${PROJECT_NAME})

# The live picture of the right side camera, a process of its own beside the camera AI on the left one.
add_library(tron_side_node_lib STATIC src/side_node.cpp)
target_link_libraries(tron_side_node_lib tron_vision_core tron_video_out_lib mowbite_serial::mowbite_serial
  mowbite_watch::mowbite_watch)
ament_target_dependencies(tron_side_node_lib rclcpp mowbite_msgs sensor_msgs ament_index_cpp std_srvs)
add_executable(tron_side_node src/side_node_main.cpp)
target_link_libraries(tron_side_node tron_side_node_lib)
install(TARGETS tron_side_node RUNTIME DESTINATION lib/${PROJECT_NAME})

# The dock marker seen by the rear camera, a process of its own: a crash in the USB camera takes nothing else along.
add_library(tron_rear_node_lib STATIC src/rear_node.cpp)
target_link_libraries(tron_rear_node_lib tron_vision_core tron_video_out_lib tron_obstacles_message_lib
  mowbite_serial::mowbite_serial mowbite_watch::mowbite_watch)
ament_target_dependencies(tron_rear_node_lib rclcpp mowbite_msgs sensor_msgs std_msgs diagnostic_msgs std_srvs)
add_executable(tron_rear_node src/rear_node_main.cpp)
target_link_libraries(tron_rear_node tron_rear_node_lib)
install(TARGETS tron_rear_node RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS tron_vision_core
  EXPORT export_tron_vision
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# With the headers of the media library at hand (TRON_VISION_MPP_INCLUDE as option or in the environment), the
# declarations in mpp_abi.h are compared with them, also in the image build.
find_path(TRON_VISION_MPP_INCLUDE rk_mpi.h HINTS ENV TRON_VISION_MPP_INCLUDE NO_DEFAULT_PATH)
if(TRON_VISION_MPP_INCLUDE)
  add_library(tron_vision_check_mpp_abi OBJECT test/check_mpp_abi.cpp)
  target_include_directories(tron_vision_check_mpp_abi PRIVATE include)
  target_include_directories(tron_vision_check_mpp_abi SYSTEM PRIVATE ${TRON_VISION_MPP_INCLUDE})
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Stand-in for the runtime library, for the tests only.
  add_library(tron_vision_fake_npu SHARED test/fake_npu_runtime.cpp)
  target_include_directories(tron_vision_fake_npu PRIVATE include)
  # Stand-in for the media library, for the tests only.
  add_library(tron_vision_fake_mpp SHARED test/fake_mpp.cpp src/h264_rtp.cpp)
  target_include_directories(tron_vision_fake_mpp PRIVATE include)
  ament_add_gtest_executable(tron_vision_test test/test_model_check.cpp test/test_yolo_decode.cpp
                             test/test_frame_convert.cpp test/test_exposure.cpp test/test_npu_model.cpp
                             test/test_crash_guard.cpp test/test_budget.cpp test/test_vision_loop.cpp
                             test/test_tron_camera.cpp test/test_preview.cpp test/test_v4l2_capture.cpp
                             test/test_h264_rtp.cpp test/test_rtsp_server.cpp test/test_h264_encoder.cpp
                             test/test_stereo_camera.cpp test/test_stereo_loop.cpp test/test_rear_camera.cpp
                             test/test_preview_loop.cpp test/test_dma_frames.cpp test/test_gain_level.cpp
                             test/test_stereo_obstacles.cpp test/test_shot_ring.cpp test/test_shape.cpp)
  # The loops are tested in real time, about a minute in all and three to four with the sanitizers; the shapes on drawn
  # images take two more with them, in a run of their own.
  ament_add_gtest_test(tron_vision_test TIMEOUT 600 ENV GTEST_FILTER=-Shape*)
  ament_add_gtest_test(tron_vision_test TEST_NAME tron_vision_shape_test TIMEOUT 300 ENV GTEST_FILTER=Shape*)
  target_link_libraries(tron_vision_test tron_vision_core)
  target_compile_definitions(tron_vision_test PRIVATE FAKE_NPU_LIB="$<TARGET_FILE:tron_vision_fake_npu>"
                             FAKE_MPP_LIB="$<TARGET_FILE:tron_vision_fake_mpp>")
  add_dependencies(tron_vision_test tron_vision_fake_npu tron_vision_fake_mpp)
  # The marker of the docking station on drawn images; a test of its own, three to four minutes with the sanitizers.
  ament_add_gtest(tron_vision_dock_test test/test_lens_model.cpp test/test_dock_marker.cpp test/test_dock_pose.cpp
                  test/test_dock_exposure.cpp test/test_jpeg_luma.cpp test/test_rear_loop.cpp
                  test/test_frame_recorder.cpp test/test_rear_watch.cpp
                  TIMEOUT 600)
  target_link_libraries(tron_vision_dock_test tron_vision_core)
  target_compile_definitions(tron_vision_dock_test PRIVATE FAKE_NPU_LIB="$<TARGET_FILE:tron_vision_fake_npu>")
  add_dependencies(tron_vision_dock_test tron_vision_fake_npu)
  # The stream without the Tron, for a trial by hand against a real RTSP client.
  add_executable(tron_stereo_trial test/stereo_trial.cpp)
  target_link_libraries(tron_stereo_trial tron_vision_core)
  ament_add_gtest(tron_vision_node_test test/test_vision_node.cpp)
  target_link_libraries(tron_vision_node_test tron_vision_node_lib)
  target_compile_definitions(tron_vision_node_test PRIVATE FAKE_NPU_LIB="$<TARGET_FILE:tron_vision_fake_npu>")
  add_dependencies(tron_vision_node_test tron_vision_fake_npu)
  ament_add_gtest(tron_side_node_test test/test_side_node.cpp)
  target_link_libraries(tron_side_node_test tron_side_node_lib)
  target_compile_definitions(tron_side_node_test PRIVATE FAKE_MPP_LIB="$<TARGET_FILE:tron_vision_fake_mpp>")
  add_dependencies(tron_side_node_test tron_vision_fake_mpp)
  # The watch of a process has 32 places and frees none: the tests of the model choice, of the camera shot and of the
  # standby run in a process of their own.
  ament_add_gtest_executable(tron_stereo_node_test test/test_stereo_node.cpp)
  ament_add_gtest_test(tron_stereo_node_test TIMEOUT 120
                       ENV GTEST_FILTER=-*.TheOwnModel*:*.TheCameraShot*:*.TheStandby*)
  ament_add_gtest_test(tron_stereo_node_test TEST_NAME tron_stereo_model_node_test TIMEOUT 60
                       ENV GTEST_FILTER=*.TheOwnModel*)
  ament_add_gtest_test(tron_stereo_node_test TEST_NAME tron_stereo_shot_node_test TIMEOUT 60
                       ENV GTEST_FILTER=*.TheCameraShot*)
  ament_add_gtest_test(tron_stereo_node_test TEST_NAME tron_stereo_standby_node_test TIMEOUT 60
                       ENV GTEST_FILTER=*.TheStandby*)
  target_link_libraries(tron_stereo_node_test tron_stereo_node_lib)
  target_compile_definitions(tron_stereo_node_test PRIVATE FAKE_MPP_LIB="$<TARGET_FILE:tron_vision_fake_mpp>")
  add_dependencies(tron_stereo_node_test tron_vision_fake_mpp)
  # The watch of a process has 32 places and frees none: the tests of the watch behind the mower run in a process of
  # their own.
  ament_add_gtest_executable(tron_rear_node_test test/test_rear_node.cpp)
  ament_add_gtest_test(tron_rear_node_test TIMEOUT 120 ENV GTEST_FILTER=-*.TheWatch*)
  ament_add_gtest_test(tron_rear_node_test TEST_NAME tron_rear_watch_node_test TIMEOUT 60 ENV GTEST_FILTER=*.TheWatch*)
  target_link_libraries(tron_rear_node_test tron_rear_node_lib)
  target_compile_definitions(tron_rear_node_test PRIVATE FAKE_MPP_LIB="$<TARGET_FILE:tron_vision_fake_mpp>"
                             FAKE_NPU_LIB="$<TARGET_FILE:tron_vision_fake_npu>")
  add_dependencies(tron_rear_node_test tron_vision_fake_mpp tron_vision_fake_npu)
endif()

ament_export_targets(export_tron_vision HAS_LIBRARY_TARGET)
ament_export_dependencies(mowbite_obstacles)
ament_package()
