#ifndef MOWBITE_HOLD_DRIVE_LIMITS_H
#define MOWBITE_HOLD_DRIVE_LIMITS_H

namespace mowbite_hold {

// m/s backwards at most where nothing watches behind the mower, whatever the driver allows: the follower in either
// frame (G41), the remote control and the setup on the ground while the blade may turn (H8 of manual mowing).
// mowbite_safety enforces it.
constexpr double kBlindMaxReverse = 0.12;

}  // namespace mowbite_hold

#endif  // MOWBITE_HOLD_DRIVE_LIMITS_H
