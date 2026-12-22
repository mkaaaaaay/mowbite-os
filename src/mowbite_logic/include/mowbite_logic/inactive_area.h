// Areas of the map no way goes over: which of them count, and the ways off one the mower stands on.
#ifndef MOWBITE_LOGIC_INACTIVE_AREA_H
#define MOWBITE_LOGIC_INACTIVE_AREA_H

#include <vector>

#include "mowbite_logic/undocking.h"

namespace mowbite_logic {

// m base_link may be inside the edge of an inactive area and still count as beside it: the line_tolerance of the
// follower (stack.yaml), which ends a way that starts deeper.
constexpr double kInactiveDepth = 0.1;

// Whether (x, y) lies more than depth m inside one of the rings.
bool DeepInside(const std::vector<Ring>& rings, double x, double y, double depth);

// Whether inner lies wholly in outer, with edges in common too. An area that covers another one does not count for it,
// as in the planner (mapfile).
bool Covers(const Ring& outer, const Ring& inner);

// Points next to the inactive areas (x, y) lies in, the nearest first and at least 1 m apart, at most 6: in one of the
// drivable areas, in none of keep_out and clear m off every edge of both where there is one, else at least
// kExitLeast m. inactive and keep_out may share rings. Empty: no way off, or not in one of them.
std::vector<Point2> ExitPoints(double x, double y, const std::vector<Ring>& inactive, const std::vector<Ring>& drivable,
                               const std::vector<Ring>& keep_out, double clear);
constexpr double kExitLeast = 0.25;

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_INACTIVE_AREA_H
