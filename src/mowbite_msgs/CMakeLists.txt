cmake_minimum_required(VERSION 3.8)
project(mowbite_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GnssFix.msg"
  "msg/GnssQuality.msg"
  "msg/RobotPose.msg"
  "msg/HardwareCapabilities.msg"
  "msg/HardwareInput.msg"
  "msg/HardwareInputs.msg"
  "msg/HardwareStatus.msg"
  "msg/MapStatus.msg"
  "msg/MotorState.msg"
  "msg/LeftOutPiece.msg"
  "msg/RobotState.msg"
  "msg/ReasonChange.msg"
  "msg/SpotTurn.msg"
  "msg/SensorSpec.msg"
  "msg/SensorValue.msg"
  "msg/ActionEntry.msg"
  "msg/ActionList.msg"
  "msg/RpcMethods.msg"
  "msg/RpcRequest.msg"
  "msg/RpcResponse.msg"
  "msg/RpcError.msg"
  "msg/MqttPublish.msg"
  "msg/PositionJump.msg"
  "msg/Outline.msg"
  "msg/GpsLimits.msg"
  "msg/Rtcm.msg"
  "msg/NtripStatus.msg"
  "msg/DriveCommand.msg"
  "msg/SafetyStatus.msg"
  "msg/CalibrationProblem.msg"
  "msg/CalibrationStatus.msg"
  "msg/ButtonEvent.msg"
  "msg/Detection.msg"
  "msg/Detections.msg"
  "msg/Obstacle.msg"
  "msg/Obstacles.msg"
  "msg/ObstacleImage.msg"
  "msg/ObstacleTrack.msg"
  "msg/ObstacleStatus.msg"
  "msg/ObstacleAction.msg"
  "msg/ObstacleBearing.msg"
  "msg/DriveGate.msg"
  "msg/Camera.msg"
  "msg/DockMarker.msg"
  "msg/DockHint.msg"
  "msg/ClockStatus.msg"
  "msg/RunStatus.msg"
  "msg/WeatherRequest.msg"
  "msg/Weather.msg"
  "msg/ScheduleNotice.msg"
  "msg/PartUse.msg"
  "msg/PartsUse.msg"
  "msg/SetupMotion.msg"
  "msg/FirmwareMeasure.msg"
  "msg/LinkStats.msg"
  "msg/SoundState.msg"
  "msg/SoundPlay.msg"
  "msg/SoundTone.msg"
  "srv/AddArea.srv"
  "srv/ReplaceMap.srv"
  "srv/SetBlade.srv"
  "srv/SetCharge.srv"
  "srv/SetDatum.srv"
  "srv/SetDock.srv"
  "srv/SetEmergency.srv"
  "srv/SetPose.srv"
  "srv/SetRecordedBody.srv"
  "srv/SetHeading.srv"
  "srv/DriveTo.srv"
  "srv/StartRun.srv"
  "srv/DropTasks.srv"
  "srv/SilenceDriver.srv"
  "srv/EndDriver.srv"
  "srv/RemoteStop.srv"
  "srv/WaysOut.srv"
  "srv/SoundFile.srv"
  "srv/CameraShot.srv"
  "srv/TalkSeat.srv"
  "action/FollowPath.action"
  "action/Calibrate.action"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs diagnostic_msgs action_msgs
)

# Rules on the messages for their users, beside the generated headers.
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
  ament_add_gtest(mowbite_msgs_test test/test_align.cpp test/test_blade.cpp)
  target_include_directories(mowbite_msgs_test PRIVATE include)
  target_link_libraries(mowbite_msgs_test ${cpp_typesupport_target})
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
