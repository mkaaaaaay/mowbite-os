#ifndef MOWBITE_MSGS_ALIGN_HPP
#define MOWBITE_MSGS_ALIGN_HPP

#include <cmath>
#include <mowbite_msgs/msg/drive_command.hpp>

namespace mowbite_msgs {

// m base_link may get farther from the start of the alignment drive than its way: without a heading the pose places it
// on any side of the antenna (at antenna_x, antenna_y from base_link). 0 for an antenna straight ahead of it.
inline double AlignBeyond(double antenna_x, double antenna_y) {
  constexpr double kWay = msg::DriveCommand::ALIGN_DISTANCE;
  return std::hypot(kWay - antenna_x, antenna_y) + std::hypot(antenna_x, antenna_y) - kWay;
}

}  // namespace mowbite_msgs

#endif  // MOWBITE_MSGS_ALIGN_HPP
