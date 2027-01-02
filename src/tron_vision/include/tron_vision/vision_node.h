#ifndef TRON_VISION_VISION_NODE_H
#define TRON_VISION_VISION_NODE_H

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mowbite_msgs/msg/camera.hpp>
#include <mowbite_msgs/msg/detections.hpp>
#include <mowbite_msgs/msg/sensor_spec.hpp>
#include <mowbite_msgs/msg/sensor_value.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <string>
#include <thread>

#include "mowbite_watch/attach.h"
#include "tron_vision/budget.h"
#include "tron_vision/camera.h"
#include "tron_vision/camera_node.h"
#include "tron_vision/crash_guard.h"
#include "tron_vision/tron_camera.h"
#include "tron_vision/video_out.h"
#include "tron_vision/vision_loop.h"

namespace tron_vision {

Availability CameraAvailability(VisionState state);

// The camera AI of a side camera of the Tron in a process of its own, one per camera (camera_id, npu_core, rtsp_port,
// sensor_suffix): it reports state, detections and the camera with its pictures and nothing else. It subscribes to no
// topic and calls no service, so it cannot move the mower. With `video` the pictures with the boxes also go out as
// H.264 to the client of an RTSP server on the loopback address (MediaMTX), and hw/cameras offers WebRTC before MJPEG.
// The pictures without the boxes go out the same way, under the topic and the RTSP path with kPlainSuffix.
// A loop thread runs VisionLoop; it ends the process with the exit code of the loop when the limits are broken. The
// watch of the process ends it (exit code 86) when the loop thread or the ROS thread stays silent for 2 s, or the
// model does not load within 20 s.
class VisionNode : public rclcpp::Node {
 public:
  explicit VisionNode(const rclcpp::NodeOptions& options);
  // With another camera than the one the parameters name, for tests.
  VisionNode(const rclcpp::NodeOptions& options, std::unique_ptr<Camera> camera);
  ~VisionNode() override;
  VisionNode(const VisionNode&) = delete;
  VisionNode& operator=(const VisionNode&) = delete;

  int ExitCode() const {
    return exit_code_;
  }

 private:
  void Run();
  void Report(double now);
  void PublishDetections(const VisionStatus& status);
  void PublishCamera(const VisionStatus& status);
  void PublishPicture(const std::vector<uint8_t>& jpeg,
                      const rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr& publisher);

  std::unique_ptr<Camera> camera_;
  std::unique_ptr<VideoOut> video_;
  std::unique_ptr<CrashGuard> guard_;
  std::unique_ptr<VisionLoop> loop_;
  UnlockRequests unlock_requests_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr unlock_srv_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
  std::string camera_id_;
  std::string state_sensor_;
  std::string last_sensor_;
  std::string rate_sensor_;
  mowbite_msgs::msg::Camera camera_entry_;
  bool camera_published_ = false;
  rclcpp::Publisher<mowbite_msgs::msg::SensorSpec>::SharedPtr sensor_info_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::SensorValue>::SharedPtr sensor_value_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::Detections>::SharedPtr detections_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::Camera>::SharedPtr cameras_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr picture_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr plain_pub_;
  std::unique_ptr<StandbyRequest> standby_request_;
  LogGate log_gate_{60.0};
  std::string reported_state_;
  double next_report_ = 0.0;
  uint64_t published_inferences_ = 0;
  uint64_t published_pictures_ = 0;
  uint64_t published_plain_ = 0;
  std::atomic<int> exit_code_{0};
  bool running_ = true;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::thread thread_;
};

}  // namespace tron_vision

#endif  // TRON_VISION_VISION_NODE_H
