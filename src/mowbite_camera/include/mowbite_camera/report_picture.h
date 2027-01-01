// The picture of an alarm report: the newest one of every camera side by side in one JPEG, for messages that carry one
// picture. No ROS.
#ifndef MOWBITE_CAMERA_REPORT_PICTURE_H
#define MOWBITE_CAMERA_REPORT_PICTURE_H

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_camera/camera_list.h"

namespace mowbite_camera {

// Two columns of kCellWidth x kCellHeight from two pictures on, each picture as large as fits in the middle of its
// cell; one alone may fill the whole. One that cannot be read is left out; nothing without any, then error says why.
constexpr int kCellWidth = 640;
constexpr int kCellHeight = 480;
std::optional<std::string> SideBySide(const std::vector<std::string>& jpegs, std::string* error);

// Which pictures go into the next report, and when.
class ReportPictures {
 public:
  // s the first picture waits for those of the other cameras.
  static constexpr double kWaitS = 8.0;

  // logic/alarm: report {seconds, photos}.
  void OnAlarm(const Json& alarm);
  // A picture taken for the alarm; now: steady s.
  void OnPicture(const std::string& camera_id, std::string jpeg, double now);
  // The newest picture of each of cameras in their order, once for each report; empty while none is due.
  std::vector<std::string> Take(const std::vector<std::string>& cameras, double now);

 private:
  // s between two reports, 0 while they carry no picture.
  double every_ = 0.0;
  std::map<std::string, std::string> newest_;
  // When the oldest of newest_ came first, and the next report is due.
  std::optional<double> first_;
  double next_ = 0.0;
};

}  // namespace mowbite_camera

#endif  // MOWBITE_CAMERA_REPORT_PICTURE_H
