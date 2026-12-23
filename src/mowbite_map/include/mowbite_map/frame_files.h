// The step of data_dir from schema 1 to 2: everything in it that names a place on the map goes from the plane tangent
// at the datum to the grid (frame_change.h). data_store.py of mowbite_bringup runs it before any node, on data it has a
// backup of, and starts over from that backup when it was cut off.
#pragma once

#include <string>

namespace mowbite_map {

struct FrameStep {
  bool ok = false;
  // What was done, or why it failed, in one line.
  std::string text;
};

//   map.json          as ChangeFrame has it; as it is when it is still the one taken over from OpenMower
//   map_datum.json    tied to the new map.json where it was tied to the old one
//   map.json.bak      gone: it is in the old frame, and in the backup
//   checkpoint.json   the area begun starts anew, those before it stay done
//   docking_learned.json   for the station in its new place; without what it learned of a place that did not turn
//   drive-on-lock.json, obstacles/list.json    their places
// Without any datum there is nothing to turn by and nothing changes. A file no node could read stays as it is.
FrameStep ChangeFrameOfFiles(const std::string& data_dir, size_t max_map_bytes);

}  // namespace mowbite_map
