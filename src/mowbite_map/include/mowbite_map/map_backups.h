// Earlier maps in <data_dir>/map_backups: one before every change by itself, more by name on demand. Each file is a line
// of JSON about the map, then its text as map/json had it.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_map/datum.h"
#include "mowbite_map/map_model.h"

namespace mowbite_map {

// What changes a map: the app, the planner, a recording, the docking station, map.frame.confirm, map.backup.restore.
inline constexpr const char* kMapChanges[] = {"app", "planner", "recording", "dock", "frame", "restore"};

struct MapBackup {
  // Never given twice: a number that counts up and the start of the SHA-256.
  std::string id;
  // Unix s by the clock of the mower, which can be wrong; the order is that of the ids.
  int64_t t = 0;
  // Made by the user, stays until the user deletes it.
  bool manual = false;
  std::string name;
  // What changed the map after an automatic one, a word of kMapChanges.
  std::string before;
  // Of the text of the map, B.
  size_t size = 0;
  std::string sha256;
  size_t areas = 0;
  size_t docking_stations = 0;
  // The datum the map was recorded in, none when it had none.
  std::optional<Datum> datum;
};

class MapBackups {
 public:
  struct Limits {
    size_t automatic = 30;
    size_t manual = 50;
    // Of all files together; only automatic ones make room.
    uintmax_t bytes = 20000000;
    // Of those made by hand, so that there is always room for some automatic ones.
    uintmax_t manual_bytes = 10000000;
  };
  enum class Result { kStored, kFull, kFailed };

  // Reads what is there; a file that is no backup of a map of at most max_map_bytes is removed.
  MapBackups(std::string dir, const Limits& limits, size_t max_map_bytes);

  // Oldest first.
  const std::vector<MapBackup>& entries() const {
    return entries_;
  }
  const MapBackup* Find(const std::string& id) const;
  // The newest one, if it is this map in this datum.
  const MapBackup* Newest(const std::string& sha256, const std::optional<Datum>& datum) const;

  // Stores the text of map: by hand under a name, or automatic before a change. kFull: no room without deleting one of
  // the user.
  Result AddManual(const std::string& text, const MapData& map, const std::optional<Datum>& datum,
                   const std::string& name, int64_t t, std::string* id, std::string* error);
  Result AddAutomatic(const std::string& text, const MapData& map, const std::optional<Datum>& datum,
                      const std::string& before, int64_t t, std::string* error);
  // The text of the map, checked against its SHA-256.
  std::optional<std::string> Read(const std::string& id, std::string* error) const;
  bool Remove(const std::string& id, std::string* error);

  // What was removed at the start, one line each.
  std::vector<std::string> TakeProblems();

 private:
  struct File {
    uintmax_t bytes = 0;
    size_t header = 0;
  };

  Result Add(const std::string& text, const MapData& map, MapBackup entry, std::string* error);
  std::string Path(const std::string& id) const;
  uintmax_t Bytes(bool manual_only) const;
  // Removes automatic ones, the oldest first, until the limits hold.
  void Prune();
  bool RemoveAt(size_t index, std::string* error);

  std::string dir_;
  Limits limits_;
  size_t max_map_bytes_;
  uint64_t next_ = 1;
  std::vector<MapBackup> entries_;
  // Same index as entries_.
  std::vector<File> files_;
  std::vector<std::string> problems_;
};

}  // namespace mowbite_map
