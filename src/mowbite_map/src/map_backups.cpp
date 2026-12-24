#include "mowbite_map/map_backups.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <utility>

#include "mowbite_hold/file_io.h"
#include "mowbite_map/sha256.h"

namespace mowbite_map {

namespace {

namespace fs = std::filesystem;

constexpr int kSchema = 1;
// The line about the map: a name of 60 characters and the numbers.
constexpr size_t kMaxHeader = 2048;
constexpr size_t kIdHash = 8;
const char kSuffix[] = ".json";

// The number of an id "<number>-<start of the SHA-256>", 0 for any other text.
uint64_t NumberOf(const std::string& id) {
  const size_t dash = id.find('-');
  if (dash == std::string::npos || dash < 6 || dash > 18 || id.size() != dash + 1 + kIdHash) return 0;
  if (!std::all_of(id.begin(), id.begin() + static_cast<std::ptrdiff_t>(dash),
                   [](char c) { return c >= '0' && c <= '9'; })) {
    return 0;
  }
  if (id.find_first_not_of("0123456789abcdef", dash + 1) != std::string::npos) return 0;
  return std::strtoull(id.c_str(), nullptr, 10);
}

json ToHeader(const MapBackup& entry) {
  json header = {{"schema", kSchema},
                 {"t", entry.t},
                 {"manual", entry.manual},
                 {"name", entry.name},
                 {"before", entry.before},
                 {"size", entry.size},
                 {"sha256", entry.sha256},
                 {"areas", entry.areas},
                 {"docking_stations", entry.docking_stations},
                 {"datum", nullptr}};
  if (entry.datum) header["datum"] = {entry.datum->lat, entry.datum->lon, entry.datum->height};
  return header;
}

// Of an image that is newer, after a way back to this one.
bool IsNewer(const std::string& line) {
  const json header = json::parse(line, nullptr, false);
  if (!header.is_object()) return false;
  const auto schema = header.find("schema");
  return schema != header.end() && schema->is_number_integer() && schema->get<int64_t>() > kSchema;
}

std::optional<MapBackup> FromHeader(const std::string& line, const std::string& id) {
  const json header = json::parse(line, nullptr, false);
  if (!header.is_object()) return std::nullopt;
  try {
    if (header.at("schema").get<int>() != kSchema) return std::nullopt;
    MapBackup entry;
    entry.id = id;
    entry.t = header.at("t").get<int64_t>();
    entry.manual = header.at("manual").get<bool>();
    entry.name = header.at("name").get<std::string>();
    entry.before = header.at("before").get<std::string>();
    entry.size = header.at("size").get<size_t>();
    entry.sha256 = header.at("sha256").get<std::string>();
    entry.areas = header.at("areas").get<size_t>();
    entry.docking_stations = header.at("docking_stations").get<size_t>();
    const json& datum = header.at("datum");
    if (!datum.is_null()) {
      entry.datum = Datum{datum.at(0).get<double>(), datum.at(1).get<double>(), datum.at(2).get<double>()};
      if (!IsValid(*entry.datum)) return std::nullopt;
    }
    if (!IsSha256Hex(entry.sha256)) return std::nullopt;
    return entry;
  } catch (const json::exception&) {
    return std::nullopt;
  }
}

// A picture that decorates the map, no area to the owner: a decor with pin.
bool IsPicture(const Area& area) {
  const auto pin = area.other_properties.find("pin");
  return area.type == "decor" && pin != area.other_properties.end() && *pin == true;
}

}  // namespace

MapBackups::MapBackups(std::string dir, const Limits& limits, size_t max_map_bytes)
    : dir_(std::move(dir)), limits_(limits), max_map_bytes_(max_map_bytes) {
  std::vector<std::string> names;
  std::error_code ec;
  for (fs::directory_iterator it(dir_, ec), end; !ec && it != end; it.increment(ec)) {
    names.push_back(it->path().filename().string());
  }
  std::vector<std::pair<uint64_t, std::string>> ids;
  for (const std::string& name : names) {
    const fs::path path = fs::path(dir_) / name;
    const bool json_file = path.extension() == kSuffix;
    const std::string id = json_file ? path.stem().string() : "";
    const uint64_t number = NumberOf(id);
    if (number > 0) {
      ids.emplace_back(number, id);
      next_ = std::max(next_, number + 1);
    } else if (path.extension() == ".tmp") {
      // Cut off while it was written.
      fs::remove(path, ec);
      ec.clear();
    }
  }
  std::sort(ids.begin(), ids.end());
  for (const auto& [number, id] : ids) {
    std::ifstream in(Path(id), std::ios::binary);
    std::string line(kMaxHeader, '\0');
    in.read(line.data(), static_cast<std::streamsize>(line.size()));
    line.resize(static_cast<size_t>(in.gcount()));
    const uintmax_t bytes = fs::file_size(Path(id), ec);
    if (ec || in.bad() || (line.empty() && bytes > 0)) {
      ec.clear();
      problems_.push_back("The map backup " + id + " cannot be read now, left as it is");
      continue;
    }
    const size_t end = line.find('\n');
    if (end != std::string::npos && IsNewer(line.substr(0, end))) {
      problems_.push_back("The map backup " + id + " is from a newer MowBite OS, left as it is");
      continue;
    }
    std::optional<MapBackup> entry;
    if (end != std::string::npos) entry = FromHeader(line.substr(0, end), id);
    if (!entry || entry->size > max_map_bytes_ || bytes != end + 1 + entry->size) {
      std::string error;
      problems_.push_back("The map backup " + id + " is damaged" +
                          (mowbite_hold::RemoveFileSynced(Path(id), &error) ? ", removed" : ": " + error));
      continue;
    }
    entries_.push_back(std::move(*entry));
    files_.push_back({bytes, end + 1});
  }
  Prune();
}

std::string MapBackups::Path(const std::string& id) const {
  return (fs::path(dir_) / (id + kSuffix)).string();
}

const MapBackup* MapBackups::Find(const std::string& id) const {
  const auto entry = std::find_if(entries_.begin(), entries_.end(), [&id](const MapBackup& e) { return e.id == id; });
  return entry == entries_.end() ? nullptr : &*entry;
}

const MapBackup* MapBackups::Newest(const std::string& sha256, const std::optional<Datum>& datum) const {
  if (entries_.empty() || entries_.back().sha256 != sha256 || !(entries_.back().datum == datum)) return nullptr;
  return &entries_.back();
}

uintmax_t MapBackups::Bytes(bool manual_only) const {
  uintmax_t bytes = 0;
  for (size_t i = 0; i < entries_.size(); ++i) bytes += manual_only && !entries_[i].manual ? 0 : files_[i].bytes;
  return bytes;
}

bool MapBackups::RemoveAt(size_t index, std::string* error) {
  if (!mowbite_hold::RemoveFileSynced(Path(entries_[index].id), error)) return false;
  entries_.erase(entries_.begin() + static_cast<std::ptrdiff_t>(index));
  files_.erase(files_.begin() + static_cast<std::ptrdiff_t>(index));
  return true;
}

void MapBackups::Prune() {
  while (true) {
    const auto automatic = [](const MapBackup& e) { return !e.manual; };
    const auto count = static_cast<size_t>(std::count_if(entries_.begin(), entries_.end(), automatic));
    if (count == 0 || (count <= limits_.automatic && Bytes(false) <= limits_.bytes)) return;
    const auto oldest = std::find_if(entries_.begin(), entries_.end(), automatic);
    std::string error;
    if (!RemoveAt(static_cast<size_t>(oldest - entries_.begin()), &error)) {
      problems_.push_back("An old map backup stays: " + error);
      return;
    }
  }
}

MapBackups::Result MapBackups::AddManual(const std::string& text, const MapData& map,
                                         const std::optional<Datum>& datum, const std::string& name, int64_t t,
                                         std::string* id, std::string* error) {
  MapBackup entry;
  entry.t = t;
  entry.manual = true;
  entry.name = name;
  entry.datum = datum;
  const Result result = Add(text, map, std::move(entry), error);
  if (result == Result::kStored) *id = entries_.back().id;
  return result;
}

MapBackups::Result MapBackups::AddAutomatic(const std::string& text, const MapData& map,
                                            const std::optional<Datum>& datum, const std::string& before, int64_t t,
                                            std::string* error) {
  MapBackup entry;
  entry.t = t;
  entry.before = before;
  entry.datum = datum;
  return Add(text, map, std::move(entry), error);
}

MapBackups::Result MapBackups::Add(const std::string& text, const MapData& map, MapBackup entry, std::string* error) {
  entry.size = text.size();
  entry.sha256 = Sha256Hex(text);
  entry.areas = static_cast<size_t>(std::count_if(map.areas.begin(), map.areas.end(), std::not_fn(IsPicture)));
  entry.docking_stations = map.docking_stations.size();
  char number[24];
  std::snprintf(number, sizeof(number), "%06llu-", static_cast<unsigned long long>(next_));
  entry.id = number + entry.sha256.substr(0, kIdHash);
  const std::string header = ToHeader(entry).dump() + "\n";
  const File file{header.size() + text.size(), header.size()};
  if (header.size() > kMaxHeader || text.size() > max_map_bytes_) {
    *error = "the map or its name is too large";
    return Result::kFailed;
  }
  const auto kept = static_cast<size_t>(
      std::count_if(entries_.begin(), entries_.end(), [](const MapBackup& e) { return e.manual; }));
  const uintmax_t room = entry.manual ? std::min(limits_.manual_bytes, limits_.bytes) : limits_.bytes;
  if ((entry.manual && kept >= limits_.manual) || Bytes(true) + file.bytes > room) {
    *error = "the backups made by hand leave no room";
    return Result::kFull;
  }
  if (!mowbite_hold::WriteFileSafely(Path(entry.id), header + text, error)) return Result::kFailed;
  ++next_;
  entries_.push_back(std::move(entry));
  files_.push_back(file);
  Prune();
  return Result::kStored;
}

std::optional<std::string> MapBackups::Read(const std::string& id, std::string* error) const {
  const MapBackup* entry = Find(id);
  if (!entry) {
    *error = "no such backup";
    return std::nullopt;
  }
  const File& file = files_[static_cast<size_t>(entry - entries_.data())];
  std::string text;
  const auto read = mowbite_hold::ReadSmallFile(Path(id), file.bytes, &text, error);
  if (read != mowbite_hold::FileRead::kText || text.size() != file.bytes) {
    if (error->empty()) *error = "the file is missing or has changed";
    return std::nullopt;
  }
  text.erase(0, file.header);
  if (Sha256Hex(text) != entry->sha256) {
    *error = "the file is damaged";
    return std::nullopt;
  }
  return text;
}

bool MapBackups::Remove(const std::string& id, std::string* error) {
  const MapBackup* entry = Find(id);
  return entry && RemoveAt(static_cast<size_t>(entry - entries_.data()), error);
}

std::vector<std::string> MapBackups::TakeProblems() {
  return std::exchange(problems_, {});
}

}  // namespace mowbite_map
