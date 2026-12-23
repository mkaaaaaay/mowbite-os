#include "mowbite_map/frame_files.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <optional>
#include <sstream>
#include <utility>
#include <vector>

#include "mowbite_hold/file_io.h"
#include "mowbite_map/frame_change.h"
#include "mowbite_map/map_store.h"
#include "mowbite_map/sha256.h"

namespace mowbite_map {

namespace {

namespace fs = std::filesystem;

constexpr size_t kMaxFileBytes = 16 * 1024 * 1024;
// More than all tracks together may take (position_history_max_mb).
constexpr size_t kMaxTrackBytes = 64 * 1024 * 1024;
// Half of what the start gives this step (STEP_TIMEOUT of data_store.py).
constexpr std::chrono::seconds kTracksTime(30);

// The JSON object in that file; nothing for a file that is missing or unusable.
std::optional<json> ReadObject(const fs::path& path) {
  std::string text, error;
  if (mowbite_hold::ReadSmallFile(path.string(), kMaxFileBytes, &text, &error) != mowbite_hold::FileRead::kText) {
    return std::nullopt;
  }
  json value = json::parse(text, nullptr, false);
  if (!value.is_object()) return std::nullopt;
  return value;
}

// Turns x and y of the object where both are numbers.
void TurnPlace(const FrameChange& change, json* object) {
  if (!object->is_object() || !object->contains("x") || !object->contains("y")) return;
  json& x = (*object)["x"];
  json& y = (*object)["y"];
  if (!x.is_number() || !y.is_number()) return;
  const Point p = change.ToGrid({x.get<double>(), y.get<double>()});
  x = p.x;
  y = p.y;
}

// The tracks of position.history (mowbite_bridge track.h) in the grid, the newest first; one that cannot be turned, or
// not within kTracksTime, goes. The planner takes the file changed last for the newest: its time stays.
void TurnTracks(const FrameChange& change, const fs::path& dir) {
  std::error_code ec;
  std::vector<std::pair<fs::file_time_type, fs::path>> files;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    if (it->path().extension() == ".jsonl") files.emplace_back(fs::last_write_time(it->path(), ec), it->path());
  }
  std::sort(files.rbegin(), files.rend());
  const auto until = std::chrono::steady_clock::now() + kTracksTime;
  for (const auto& [time, path] : files) {
    std::string text, error, turned;
    bool done = std::chrono::steady_clock::now() < until;
    done = done && mowbite_hold::ReadSmallFile(path.string(), kMaxTrackBytes, &text, &error) ==
                       mowbite_hold::FileRead::kText;
    std::istringstream lines(text);
    std::string line;
    while (done && std::getline(lines, line)) {
      json entry = json::parse(line, nullptr, false);
      // A line cut off by a power loss says nothing.
      if (!entry.is_object()) continue;
      const auto points = entry.find("points");
      if (points != entry.end() && points->is_array()) {
        for (json& p : *points) {
          if (!p.is_array() || p.size() != 2 || !p[0].is_number() || !p[1].is_number()) continue;
          const Point grid = change.ToGrid({p[0].get<double>(), p[1].get<double>()});
          p = {std::round(grid.x * 1e3) / 1e3, std::round(grid.y * 1e3) / 1e3};
        }
      }
      turned += entry.dump(-1, ' ', false, json::error_handler_t::replace) + "\n";
      done = std::chrono::steady_clock::now() < until;
    }
    done = done && mowbite_hold::WriteFileAtomic(path.string(), turned, &error);
    if (done) {
      fs::last_write_time(path, time, ec);
    } else {
      fs::remove(path, ec);
    }
  }
}

// SHA-256 of the map that came from OpenMower (migrate.json of mowbite_bringup migrate.py), empty for none.
std::string OpenMowerMap(const fs::path& dir) {
  const auto note = ReadObject(dir / "migrate.json");
  if (!note) return "";
  const json sha = note->value(json::json_pointer("/sources/ros~1map.json/sha256"), json());
  return sha.is_string() ? sha.get<std::string>() : "";
}

}  // namespace

FrameStep ChangeFrameOfFiles(const std::string& data_dir, size_t max_map_bytes) {
  const fs::path dir(data_dir);
  MapStore store(data_dir, max_map_bytes);
  MapStore::Loaded loaded = store.Load();
  const MapStore::LoadedDatum tied = store.LoadDatum();
  const std::optional<Datum> datum = tied.datum ? tied.datum : store.LoadGardenDatum().datum;
  // Data of schema 2 whose data_schema.json got lost, a backup copied by hand for one.
  if (loaded.map) {
    const auto stored = ReadObject(dir / loaded.source);
    if (stored && stored->value("frame", json()) == kMapFrame) return {true, "the map is in the grid already"};
  }
  const std::string openmower = OpenMowerMap(dir);
  const bool as_grid = loaded.map && !openmower.empty() && openmower == loaded.sha256;
  if (!datum) {
    if (!loaded.map || loaded.map->Empty() || as_grid) return {true, "no datum, nothing to turn"};
    // The map stays without a datum, then nothing drives; the app may tie it to one later, and then has to ask.
    OpenAll(&*loaded.map);
    const std::string problem = store.Save(ToText(*loaded.map));
    if (!problem.empty()) return {false, "map.json: " + problem};
    return {true, "no datum, all of the map open"};
  }
  const FrameChange change(*datum);
  std::string text = "no map";
  std::string error;
  // The docking station moved with the frame.
  bool turned = false;

  if (loaded.map) {
    ChangeFrame(change, as_grid, !openmower.empty(), &*loaded.map);
    turned = !as_grid && std::none_of(loaded.map->docking_stations.begin(), loaded.map->docking_stations.end(),
                                      [](const DockingStation& dock) { return dock.frame_open.has_value(); });
    const std::string map_text = ToText(*loaded.map);
    error = store.Save(map_text);
    if (!error.empty()) return {false, "map.json: " + error};
    // A datum of another map file stays untied, so the map stays without one.
    if (tied.datum && (tied.map_sha256.empty() || tied.map_sha256 == loaded.sha256)) {
      error = store.SaveDatum(*tied.datum, Sha256Hex(map_text));
      if (!error.empty()) return {false, "map_datum.json: " + error};
    }
    std::error_code ec;
    fs::remove(dir / "map.json.bak", ec);
    if (ec) return {false, "map.json.bak: " + ec.message()};
    size_t open = 0;
    for (const Area& area : loaded.map->areas) open += area.frame_open ? 1 : 0;
    for (const DockingStation& dock : loaded.map->docking_stations) open += dock.frame_open ? 1 : 0;
    text = std::to_string(loaded.map->areas.size()) + " areas and " +
           std::to_string(loaded.map->docking_stations.size()) + " docking stations" +
           (as_grid ? " as from OpenMower" : ", " + std::to_string(open) + " open");
  }

  const auto write = [&error](const fs::path& path, const json& value) {
    return mowbite_hold::WriteFileAtomic(path.string(), value.dump() + "\n", &error);
  };
  // What docking learned is relative to the station, so it goes on where the station turned with the mower.
  if (auto learned = ReadObject(dir / "docking_learned.json")) {
    std::optional<DockingStation> dock;
    if (loaded.map) {
      const auto& docks = loaded.map->docking_stations;
      const auto active = std::find_if(docks.begin(), docks.end(), [](const DockingStation& d) { return d.active; });
      if (active != docks.end()) dock = *active;
    }
    if (dock && turned) {
      (*learned)["for"] = {dock->position.x, dock->position.y, dock->heading};
    } else {
      (*learned)["station"] = json::array();
      (*learned)["moved_in_row"] = 0;
      (*learned)["moved_told"] = false;
    }
    if (!write(dir / "docking_learned.json", *learned)) return {false, error};
  }
  if (auto checkpoint = ReadObject(dir / "checkpoint.json")) {
    (*checkpoint)["path"] = 0;
    (*checkpoint)["index"] = 0;
    (*checkpoint)["fingerprint"] = "";
    checkpoint->erase("left_out");
    checkpoint->erase("retry_index");
    if (!write(dir / "checkpoint.json", *checkpoint)) return {false, error};
  }
  if (auto lock = ReadObject(dir / "drive-on-lock.json")) {
    TurnPlace(change, &*lock);
    if (!write(dir / "drive-on-lock.json", *lock)) return {false, error};
  }
  if (auto list = ReadObject(dir / "obstacles" / "list.json")) {
    if (list->contains("entries") && (*list)["entries"].is_array()) {
      for (json& entry : (*list)["entries"]) TurnPlace(change, &entry);
    }
    if (!write(dir / "obstacles" / "list.json", *list)) return {false, error};
  }
  const fs::path planner = dir / "planner";
  if (!as_grid) {
    const fs::path path = planner / "mowbite_planner_settings.json";
    if (auto settings = ReadObject(path)) {
      TurnAngles(change, &*settings);
      if (!write(path, *settings)) return {false, error};
    }
  }
  // Maps of before that the planner put aside and nobody reads: like map.json.bak, askew here.
  std::error_code ec;
  fs::remove_all(planner / "mowbite_map_backups", ec);
  if (ec) return {false, "mowbite_map_backups: " + ec.message()};
  // Driven under MowBite OS, whatever the map came from.
  TurnTracks(change, dir / "position_history");
  return {true, text};
}

}  // namespace mowbite_map
