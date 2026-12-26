#ifndef MOWBITE_LOGIC_STATION_KEEP_OUT_H
#define MOWBITE_LOGIC_STATION_KEEP_OUT_H

#include <string>
#include <vector>

#include "mowbite_logic/area_recorder.h"

namespace mowbite_logic {

// The docking station as something no planned way may touch. The map has only its pose, and the areas around it are
// drivable: a planner that is not told plans turns and ways across it. Docking itself drives its own legs along the
// line of the station and is not checked here. Without ROS.

// The upright part of a station whose platform gives no dock_footprint: a box that begins at the charging contacts
// and reaches kStationDepth m on from them, kStationHalfWidth m to each side of the line.
constexpr double kStationDepth = 0.6;
constexpr double kStationHalfWidth = 0.35;
// m the keep-out reaches around the footprint: what the follower and the position may be off together.
constexpr double kStationClearance = 0.10;
// m the body may reach into the keep-out on a way the planner checked against it, for the steps of the check here.
constexpr double kStationTolerance = 0.03;

// The keep-out of the station in the map: the convex hull of footprint, grown by clearance m. station: as in the map
// (base_link of the docked mower, heading the way in); contacts_back: the docked mower faces against that.
// footprint: the station from above in base_link of the docked mower (geometry dock_footprint), with fewer than 3
// points the box behind the contacts at contact_x (geometry dock_contact_x). Empty without contacts (contact_x 0).
Ring StationKeepOut(const DockPose& station, bool contacts_back, const Ring& footprint, double contact_x,
                    double clearance = kStationClearance);

// Why a planned way must not be driven, empty if it may: the first pose where the body would reach more than
// tolerance m into keep_out. way: the poses of base_link in their order, each facing the next one (PlanTransit); a
// heading that differs from the one before means a turn on the spot there, and every heading of that turn is
// checked. start_heading: of the mower before the first pose. body: its outline in base_link. A way that begins with
// the body in the clearance of keep_out may lead out of it, the body never deeper in it than at the start and once out
// of it not in it again; none begins with the body further in.
std::string StationOnWay(const Ring& keep_out, const Ring& body, double start_heading, const std::vector<DockPose>& way,
                         double tolerance = kStationTolerance);

}  // namespace mowbite_logic

#endif  // MOWBITE_LOGIC_STATION_KEEP_OUT_H
