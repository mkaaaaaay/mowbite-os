#include "mowbite_map/map_service.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <random>
#include <string_view>

#include <openssl/evp.h>

#include "mowbite_api/catalog.h"
#include "mowbite_map/frame_change.h"
#include "mowbite_map/sha256.h"

namespace mowbite_map {

namespace {

using mowbite_api::kMapBackupChunkBytes;
using mowbite_api::kMapBackupMaxName;

std::string RandomId() {
  static const char alphabet[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz";
  thread_local std::mt19937 rng{std::random_device{}()};
  std::uniform_int_distribution<size_t> pick(0, sizeof(alphabet) - 2);
  std::string id(32, '\0');
  for (auto& c : id) c = alphabet[pick(rng)];
  return id;
}

RpcOutcome Failure(int code, std::string message) {
  return mowbite_bridge::Error(code, std::move(message));
}

// The SAVE_FAILED code of an edit for a failure of Commit.
std::string SaveFailedCode(int rpc_code) {
  switch (rpc_code) {
    case kRpcRefused: return "DATUM";
    case kRpcInvalidParams: return "TOO_LARGE";
    default: return "STORAGE";
  }
}

// Whether the text can go into a JSON file; json::dump throws on invalid UTF-8.
bool ValidUtf8(const std::string& text) {
  try {
    json(text).dump();
    return true;
  } catch (const json::exception&) {
    return false;
  }
}

// The recorded_body of a recording: empty for none, else a JSON object.
std::optional<json> RecordedBody(const std::string& text, std::string* error) {
  if (text.empty()) return json();
  json body = json::parse(text, nullptr, false);
  if (!body.is_object()) {
    *error = "recorded_body is not a JSON object";
    return std::nullopt;
  }
  return body;
}

bool CarriesBy(const json& body, const std::string& by) {
  return body.contains("by") && body["by"] == by;
}

// 7 decimals of a degree are about a centimetre.
std::string Describe(const Datum& datum) {
  char text[64];
  std::snprintf(text, sizeof(text), "%.7f, %.7f", datum.lat, datum.lon);
  return text;
}

// The distance between two datums in m, to the centimetre.
std::string Apart(const Datum& a, const Datum& b) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.2f", DistanceM(a, b));
  return text;
}

// Two outlines or places closer than this in every point are the same one, m.
constexpr double kSamePlace = 1e-3;

bool SamePlace(const Point& a, const Point& b) {
  return std::hypot(a.x - b.x, a.y - b.y) <= kSamePlace;
}

bool SamePlace(const Area& a, const Area& b) {
  return std::equal(a.outline.begin(), a.outline.end(), b.outline.begin(), b.outline.end(),
                    [](const Point& p, const Point& q) { return SamePlace(p, q); });
}

bool SamePlace(const DockingStation& a, const DockingStation& b) {
  return SamePlace(a.position, b.position) && std::abs(std::remainder(a.heading - b.heading, 2.0 * M_PI)) <= 1e-3;
}

template <typename Part>
const Part* FindPart(const std::vector<Part>& parts, const std::string& id) {
  const auto part = std::find_if(parts.begin(), parts.end(), [&id](const Part& p) { return p.id == id; });
  return part == parts.end() ? nullptr : &*part;
}

// Whether the part lies where the stored open one comes to lie as driven: it is turned already. With points changed
// since, most of them count.
bool Turned(const Area& open, const Area& part) {
  const auto found = [&part](const std::vector<Point>& places) {
    return std::count_if(part.outline.begin(), part.outline.end(), [&places](const Point& p) {
      return std::any_of(places.begin(), places.end(), [&p](const Point& place) { return SamePlace(p, place); });
    });
  };
  return found(open.frame_open->points) > found(open.outline);
}

bool Turned(const DockingStation& open, const DockingStation& part) {
  DockingStation driven = open;
  driven.position = open.frame_open->position;
  driven.heading = open.frame_open->heading;
  return SamePlace(driven, part) && !SamePlace(open, part);
}

// Takes frame_open over from the stored part or drops it, see MapService::KeepOpen.
template <typename Part>
void KeepPartOpen(const std::vector<Part>& stored, bool own, Part* part) {
  const Part* before = FindPart(stored, part->id);
  if (before && before->frame_open) {
    if (own && !part->frame_open) return;
    if (Turned(*before, *part)) {
      part->frame_open.reset();
      return;
    }
    part->frame_open = before->frame_open;
  } else if (before && part->frame_open && SamePlace(*before, *part)) {
    part->frame_open.reset();
  }
}

void OpenParts(const FrameChange& change, MapData* map) {
  for (Area& area : map->areas) {
    if (area.frame_open) OpenFrame(change, std::string(area.frame_open->hint), &area);
  }
  for (DockingStation& dock : map->docking_stations) {
    if (dock.frame_open) OpenFrame(change, &dock);
  }
}

std::vector<std::string> OpenIds(const MapData& map) {
  std::vector<std::string> ids;
  for (const auto& area : map.areas) {
    if (area.frame_open) ids.push_back(area.id);
  }
  for (const auto& dock : map.docking_stations) {
    if (dock.frame_open) ids.push_back(dock.id);
  }
  return ids;
}

// A member of the params that is a text, empty for none.
std::string TextOf(const json& params, const char* key) {
  if (!params.is_object()) return "";
  const auto value = params.find(key);
  return value != params.end() && value->is_string() ? value->get<std::string>() : "";
}

std::string Base64(const std::string& bytes) {
  std::string out(4 * ((bytes.size() + 2) / 3) + 1, '\0');
  const int size = EVP_EncodeBlock(reinterpret_cast<unsigned char*>(out.data()),
                                   reinterpret_cast<const unsigned char*>(bytes.data()), static_cast<int>(bytes.size()));
  out.resize(static_cast<size_t>(size));
  return out;
}

RpcOutcome Refused(const char* reason, const std::string& message) {
  return mowbite_bridge::Error(kRpcRefused, message, mowbite_bridge::RefusalData("MAP_REFUSED", reason, message));
}

}  // namespace

const char* DatumStateName(DatumState state) {
  switch (state) {
    case DatumState::kUnknown: return "unknown";
    case DatumState::kEmpty: return "empty";
    case DatumState::kMatch: return "match";
    case DatumState::kMismatch: return "mismatch";
    case DatumState::kUnbound: return "unbound";
  }
  return "unknown";
}

bool operator==(const Status& a, const Status& b) {
  return a.datum == b.datum && a.mowing_allowed == b.mowing_allowed && a.reason == b.reason && a.areas == b.areas &&
         a.docking_stations == b.docking_stations && a.frame_open == b.frame_open;
}

MapService::MapService(const Config& config)
    : store_(config.data_dir, config.max_bytes),
      tolerance_m_(config.datum_tolerance_m),
      keep_m_(config.datum_keep_m),
      new_id_(config.new_id ? config.new_id : RandomId),
      now_(config.now ? config.now : [] { return static_cast<int64_t>(std::time(nullptr)); }),
      backup_limits_(config.backups),
      backups_(config.data_dir + "/map_backups", config.backups, config.max_bytes) {
  for (std::string& problem : backups_.TakeProblems()) {
    notices_.push_back({Notice::Level::kWarn, std::move(problem)});
  }
  MapStore::Loaded loaded = store_.Load();
  if (loaded.map) {
    map_ = std::move(*loaded.map);
    on_disk_ = loaded.source == "map.json";
    const std::string summary = std::to_string(map_.areas.size()) + " areas and " +
                                std::to_string(map_.docking_stations.size()) + " docking stations from " +
                                loaded.source;
    notices_.push_back({loaded.source == "map.json" ? Notice::Level::kInfo : Notice::Level::kWarn,
                        "Loaded the map: " + summary});
    if (!loaded.problem.empty()) notices_.push_back({Notice::Level::kWarn, "Map file problem: " + loaded.problem});
  } else if (!loaded.problem.empty()) {
    notices_.push_back(
        {Notice::Level::kError, "No usable map file (" + loaded.problem + "), starting with an empty map"});
  } else {
    notices_.push_back({Notice::Level::kInfo, "No map file yet, starting with an empty map"});
  }
  MapStore::LoadedDatum datum = store_.LoadDatum();
  recorded_ = datum.datum;
  if (!datum.problem.empty()) notices_.push_back({Notice::Level::kWarn, "Datum file problem: " + datum.problem});
  // A datum of another map file: the map was written but not its datum after it (error or power loss).
  if (recorded_ && !datum.map_sha256.empty() && datum.map_sha256 != loaded.sha256) {
    lost_ = recorded_;
    recorded_.reset();
    if (loaded.map) {
      notices_.push_back({Notice::Level::kWarn, "The datum file belongs to another version of the map: the map counts "
                                                "as without a datum"});
    }
  }

  MapStore::LoadedDatum garden = store_.LoadGardenDatum();
  garden_ = garden.datum;
  garden_changed_ = garden_.has_value();
  if (const auto from = FrameDatum()) OpenParts(FrameChange(*from), &map_);
  text_ = ToText(map_);
  changed_ = true;
  if (!garden.problem.empty()) notices_.push_back({Notice::Level::kError, "Garden datum problem: " + garden.problem});
  Refresh();
}

const std::vector<std::string>& MapService::Methods() {
  static const std::vector<std::string> methods = {
      "map.replace",     "map.area_properties", "map.frame.confirm",  "map.backup.list",
      "map.backup.create", "map.backup.get",    "map.backup.restore", "map.backup.delete"};
  return methods;
}

std::optional<RpcOutcome> MapService::Call(const std::string& method, const json& params) {
  if (method == "map.replace") return Replace(params);
  if (method == "map.area_properties") return AreaProperties();
  if (method == "map.frame.confirm") return ConfirmFrame(params);
  if (method == "map.backup.list") return ListBackups();
  if (method == "map.backup.create") return CreateBackup(params);
  if (method == "map.backup.get") return GetBackup(params);
  if (method == "map.backup.restore") return RestoreBackup(params);
  if (method == "map.backup.delete") return DeleteBackup(params);
  return std::nullopt;
}

void MapService::SetDatum(const Datum& datum) {
  if (!IsValid(datum)) {
    notices_.push_back({Notice::Level::kError, "Ignoring an invalid datum from the GNSS"});
    return;
  }
  const bool had = FrameDatum().has_value();
  current_ = datum;
  // Parts that opened without a datum get their places now.
  if (!had && !OpenIds(map_).empty()) {
    OpenParts(FrameChange(datum), &map_);
    text_ = ToText(map_);
    changed_ = true;
  }
  Refresh();
}

MapService::GardenAnswer MapService::TakeGardenDatum(const Datum& measured) {
  if (!IsValid(measured)) return {false, "", "Not a valid datum", "INVALID"};
  if (hold_until_ > 0) return {false, "", "An update holds the mower", "HOLD"};
  if (!map_.Empty()) {
    return {true, "kept", "The map has areas or a docking station: the datum they were recorded in stays", ""};
  }
  if (garden_ && DistanceM(*garden_, measured) <= keep_m_) {
    return {true, "kept", "The stored datum lies " + Apart(*garden_, measured) + " m away and stays", ""};
  }
  const std::string error = store_.SaveGardenDatum(measured);
  if (!error.empty()) return {false, "", "Cannot store the datum: " + error, "STORAGE"};
  notices_.push_back({Notice::Level::kInfo, "The datum of the garden is now " + Describe(measured)});
  garden_ = measured;
  garden_changed_ = true;
  return {true, "set", "", ""};
}

bool MapService::TakeGardenChanged() {
  const bool changed = garden_changed_;
  garden_changed_ = false;
  return changed;
}

bool MapService::TakeChanged() {
  const bool changed = changed_;
  changed_ = false;
  return changed;
}

bool MapService::TakeStatusChanged() {
  const bool changed = status_changed_;
  status_changed_ = false;
  return changed;
}

std::vector<Notice> MapService::TakeNotices() {
  std::vector<Notice> notices;
  notices.swap(notices_);
  return notices;
}

std::vector<Event> MapService::TakeEvents() {
  std::vector<Event> events;
  events.swap(events_);
  return events;
}

RpcOutcome MapService::AreaProperties() const {
  std::vector<std::string> names = AreaPropertyNames();
  if (planner_offered_) names.insert(names.end(), PlannerPropertyNames().begin(), PlannerPropertyNames().end());
  RpcOutcome outcome;
  outcome.result = names;
  return outcome;
}

std::optional<RpcOutcome> MapService::HoldRefusal() const {
  if (hold_until_ <= 0) return std::nullopt;
  RpcOutcome outcome = Failure(kRpcHold, "An update holds the mower. The map changes after it");
  outcome.data = json{{"reason", "HOLD"}, {"until", hold_until_}};
  return outcome;
}

std::optional<RpcOutcome> MapService::VersionRefusal(const std::string& expected_sha256) const {
  if (!IsSha256Hex(expected_sha256)) {
    return Failure(kRpcInvalidParams, "expected_sha256 is not 64 lower-case hex digits");
  }
  const std::string current = Sha256Hex(text_);
  if (current.empty()) return Failure(kRpcInternal, "Cannot make the SHA-256 of the map");
  if (current != expected_sha256) return Failure(kRpcMapChanged, "map changed meanwhile");
  return std::nullopt;
}

// params is [map], the same shape as map/json, like with OpenMower; or [map, {"expected_sha256": the SHA-256 of
// map/json as the caller last read it}], which refuses the map when another one was stored meanwhile.
RpcOutcome MapService::Replace(const json& params) {
  if (auto held = HoldRefusal()) return *held;
  if (!params.is_array() || params.empty() || params.size() > 2) {
    return Failure(kRpcInvalidParams, "Missing map parameter");
  }
  if (params.size() == 2) {
    const json& check = params[1];
    if (!check.is_object() || !check.contains("expected_sha256") || !check["expected_sha256"].is_string()) {
      return Failure(kRpcInvalidParams, "The second parameter is {\"expected_sha256\": the SHA-256 of map/json}");
    }
    if (auto refused = VersionRefusal(check["expected_sha256"].get<std::string>())) return *refused;
  }
  return ReplaceMap(params[0], "app", false);
}

RpcOutcome MapService::ReplaceChecked(const std::string& map, const std::string& expected_sha256) {
  if (auto held = HoldRefusal()) return *held;
  if (!expected_sha256.empty()) {
    if (auto refused = VersionRefusal(expected_sha256)) return *refused;
  }
  const json parsed = json::parse(map, nullptr, false);
  if (parsed.is_discarded()) return Failure(kRpcInvalidParams, "Invalid map: not valid JSON");
  return ReplaceMap(parsed, "planner", false);
}

RpcOutcome MapService::ReplaceMap(const json& map, const char* change, bool own) {
  ParseResult parsed = ParseMap(map);
  if (!parsed.map) return Failure(kRpcInvalidParams, "Invalid map: " + parsed.error);
  // An empty map names no place.
  const auto frame = map.find("frame");
  if (!parsed.map->Empty() && (frame == map.end() || *frame != kMapFrame)) {
    return Refused("MAP_FRAME", std::string("The map is not in the frame of this mower (frame \"") + kMapFrame +
                                    "\" of map/json): it is from before the update that turned the map to grid "
                                    "north, or from another program");
  }
  // A map without a datum is not tied to the one in use by an edit of the planner, nor while the last one recorded
  // says that it lies elsewhere. A backup brings its own (map.backup.restore).
  if (!own && !parsed.map->Empty() && status_.datum == DatumState::kUnbound) {
    if (lost_ && DistanceM(*lost_, *current_) > tolerance_m_) {
      return Failure(kRpcRefused, status_.reason + ". Set datum_lat and datum_long back, or send an empty map first");
    }
    if (change == std::string_view("planner")) return Failure(kRpcRefused, Refusal(*parsed.map, false));
  }
  KeepOpen(own, &*parsed.map);
  const size_t areas = parsed.map->areas.size();
  RpcOutcome outcome = Commit(std::move(*parsed.map), true, change);
  if (!outcome.ok) return outcome;
  notices_.push_back({Notice::Level::kInfo, "Stored the map of map.replace (" + std::to_string(areas) + " areas)"});
  outcome.result = "Successfully stored map (" + std::to_string(areas) + " areas)";
  return outcome;
}

std::optional<Datum> MapService::FrameDatum() const {
  if (recorded_) return recorded_;
  if (lost_) return lost_;
  return current_ ? current_ : garden_;
}

void MapService::KeepOpen(bool own, MapData* candidate) const {
  for (Area& area : candidate->areas) KeepPartOpen(map_.areas, own, &area);
  for (DockingStation& dock : candidate->docking_stations) KeepPartOpen(map_.docking_stations, own, &dock);
  if (const auto from = FrameDatum()) OpenParts(FrameChange(*from), candidate);
}

bool MapService::DockFrameOpen() const {
  return std::any_of(map_.docking_stations.begin(), map_.docking_stations.end(),
                     [](const DockingStation& dock) { return dock.frame_open.has_value(); });
}

RpcOutcome MapService::Settle(const std::string& id, bool driven) {
  const auto from = FrameDatum();
  if (!from) return Failure(kRpcRefused, "The datum of the map is not known");
  const FrameChange change(*from);
  MapData candidate = map_;
  const auto settle = [&](auto* part) {
    if (driven) TakeToGrid(change, part);
    part->frame_open.reset();
  };
  for (Area& area : candidate.areas) {
    if (area.id == id) settle(&area);
  }
  for (DockingStation& dock : candidate.docking_stations) {
    if (dock.id == id) settle(&dock);
  }
  RpcOutcome outcome = Commit(std::move(candidate), false, "frame");
  if (outcome.ok) {
    notices_.push_back({Notice::Level::kInfo, "The frame of " + id + " is settled: " +
                                                  (driven ? "driven, turned to grid north" : "drawn, left in place")});
  }
  return outcome;
}

// params is {id, as: driven or drawn, expected_sha256: the SHA-256 of map/json as the caller last read it}.
RpcOutcome MapService::ConfirmFrame(const json& params) {
  if (auto held = HoldRefusal()) return *held;
  const std::string id = TextOf(params, "id"), as = TextOf(params, "as");
  if (id.empty() || (as != "driven" && as != "drawn")) {
    return Failure(kRpcInvalidParams, "The parameters are id, as (driven or drawn) and expected_sha256");
  }
  if (auto refused = VersionRefusal(TextOf(params, "expected_sha256"))) return *refused;
  const Area* area = FindPart(map_.areas, id);
  const DockingStation* dock = FindPart(map_.docking_stations, id);
  if (!area && !dock) return Refused("UNKNOWN_AREA", "The map has no area or docking station " + id);
  if (!(area && area->frame_open) && !(dock && dock->frame_open)) {
    return Refused("NOT_OPEN", "The frame of " + id + " is settled already");
  }
  if (!at_rest_) return Refused("BUSY", "The map turns only while the mower rests");
  RpcOutcome outcome = Settle(id, as == "driven");
  if (outcome.ok) outcome.result = json{{"open", OpenIds(map_)}};
  return outcome;
}

bool MapService::KeepBefore(const char* change) {
  const std::optional<Datum> datum = recorded_ ? recorded_ : lost_;
  backup_failure_.clear();
  if (map_.Empty() || backups_.Newest(Sha256Hex(text_), datum)) return true;
  std::string error;
  if (backups_.AddAutomatic(text_, map_, datum, change, now_(), &error) != MapBackups::Result::kStored) {
    backup_failure_ = error;
    backup_failed_at_ = now_();
    notices_.push_back({Notice::Level::kWarn, "The map before this change is not among the backups: " + error});
  }
  for (std::string& problem : backups_.TakeProblems()) {
    notices_.push_back({Notice::Level::kWarn, std::move(problem)});
  }
  return backup_failure_.empty();
}

RpcOutcome MapService::ListBackups() const {
  json list = json::array();
  const auto& entries = backups_.entries();
  for (auto entry = entries.rbegin(); entry != entries.rend(); ++entry) {
    list.push_back({{"id", entry->id},
                    {"t", entry->t},
                    {"kind", entry->manual ? "manual" : "auto"},
                    {"name", entry->manual ? json(entry->name) : json()},
                    {"before", entry->manual ? json() : json(entry->before)},
                    {"size", entry->size},
                    {"areas", entry->areas},
                    {"docking_stations", entry->docking_stations},
                    {"sha256", entry->sha256},
                    {"datum", entry->datum ? json{{"lat", entry->datum->lat}, {"lon", entry->datum->lon}} : json()},
                    {"fits", entry->datum && current_ && DistanceM(*entry->datum, *current_) <= tolerance_m_}});
  }
  return mowbite_bridge::Ok(json{{"backups", std::move(list)},
                                     {"failed", backup_failure_.empty() ? json()
                                                                        : json{{"t", backup_failed_at_},
                                                                               {"message", backup_failure_}}},
                                     {"max_auto", backup_limits_.automatic},
                                     {"max_manual", backup_limits_.manual},
                                     {"max_bytes", backup_limits_.bytes},
                                     {"max_manual_bytes", backup_limits_.manual_bytes}});
}

RpcOutcome MapService::CreateBackup(const json& params) {
  if (auto held = HoldRefusal()) return *held;
  const std::string name = TextOf(params, "name");
  const auto characters = static_cast<size_t>(
      std::count_if(name.begin(), name.end(), [](char c) { return (static_cast<unsigned char>(c) & 0xC0) != 0x80; }));
  if (name.empty() || characters > static_cast<size_t>(kMapBackupMaxName) || !ValidUtf8(name)) {
    return Failure(kRpcInvalidParams, "name has 1 to " + std::to_string(kMapBackupMaxName) + " characters");
  }
  if (map_.Empty()) return Refused("NO_MAP", "There is no map to keep");
  std::string id, error;
  switch (backups_.AddManual(text_, map_, recorded_ ? recorded_ : lost_, name, now_(), &id, &error)) {
    case MapBackups::Result::kStored:
      return mowbite_bridge::Ok(json{{"id", id}});
    case MapBackups::Result::kFull:
      return Refused("BACKUPS_FULL", "The backups made by hand take all the room: delete one first");
    case MapBackups::Result::kFailed:
      break;
  }
  return Failure(kRpcInternal, "Cannot store the backup: " + error);
}

RpcOutcome MapService::GetBackup(const json& params) const {
  const std::string id = TextOf(params, "id");
  const MapBackup* entry = backups_.Find(id);
  if (!entry) return Refused("UNKNOWN_BACKUP", "There is no backup " + id);
  int64_t offset = 0, size = kMapBackupChunkBytes;
  for (const auto& [key, value] : {std::pair<const char*, int64_t*>{"offset", &offset}, {"size", &size}}) {
    if (!params.contains(key)) continue;
    if (!params[key].is_number_integer()) return Failure(kRpcInvalidParams, std::string(key) + " is a whole number");
    *value = params[key].get<int64_t>();
  }
  if (offset < 0 || offset > static_cast<int64_t>(entry->size) || size < 1 ||
      size > kMapBackupChunkBytes) {
    return Failure(kRpcInvalidParams, "offset lies in the text, size is 1 to " + std::to_string(kMapBackupChunkBytes));
  }
  std::string error;
  const auto text = backups_.Read(id, &error);
  if (!text) return Failure(kRpcInternal, "Cannot read the backup: " + error);
  const std::string piece = text->substr(static_cast<size_t>(offset), static_cast<size_t>(size));
  return mowbite_bridge::Ok(json{{"size", entry->size},
                                 {"offset", offset},
                                 {"data", Base64(piece)},
                                 {"sha256", Sha256Hex(piece)},
                                 {"map_sha256", entry->sha256}});
}

RpcOutcome MapService::RestoreBackup(const json& params) {
  if (auto held = HoldRefusal()) return *held;
  if (auto refused = VersionRefusal(TextOf(params, "expected_sha256"))) return *refused;
  const std::string id = TextOf(params, "id");
  const MapBackup* entry = backups_.Find(id);
  if (!entry) return Refused("UNKNOWN_BACKUP", "There is no backup " + id);
  if (!at_rest_) return Refused("BUSY", "The map changes back only while the mower rests");
  if (!current_) return Failure(kRpcRefused, "The datum of the GNSS is not known yet");
  if (!entry->datum || DistanceM(*entry->datum, *current_) > tolerance_m_) {
    return Refused("BACKUP_DATUM", entry->datum ? "The backup was recorded for the datum " + Describe(*entry->datum) +
                                                      ", the datum in use is " + Describe(*current_)
                                                : "The backup has no recorded datum");
  }
  std::string error;
  const auto text = backups_.Read(id, &error);
  if (!text) return Failure(kRpcInternal, "Cannot read the backup: " + error);
  // After the read: the oldest automatic one goes when the map of now joins.
  if (!KeepBefore("restore")) {
    return Refused("BACKUP_FAILED", "The map of now cannot be kept, so the backup does not replace it: " +
                                        backup_failure_);
  }
  RpcOutcome outcome = ReplaceMap(json::parse(*text, nullptr, false), "restore", true);
  if (!outcome.ok) return outcome;
  notices_.push_back({Notice::Level::kInfo, "The map is the one of the backup " + id});
  outcome.result = json::object();
  return outcome;
}

RpcOutcome MapService::DeleteBackup(const json& params) {
  if (auto held = HoldRefusal()) return *held;
  const std::string id = TextOf(params, "id");
  if (!backups_.Find(id)) return Refused("UNKNOWN_BACKUP", "There is no backup " + id);
  std::string error;
  if (!backups_.Remove(id, &error)) return Failure(kRpcInternal, "Cannot delete the backup: " + error);
  RpcOutcome outcome;
  outcome.result = json::object();
  return outcome;
}

void MapService::OnDocked(const Point& mower, double accuracy, double beside) {
  if (!at_rest_ || hold_until_ > 0 || status_.datum != DatumState::kMatch || !std::isfinite(accuracy + beside)) {
    dock_looks_ = 0;
    return;
  }
  // Twice the expected error, and how far the contacts let the mower stand beside its recorded place.
  const double limit = 2.0 * accuracy + 0.05 + beside;
  const auto away = [&mower](const Point& p) { return std::hypot(p.x - mower.x, p.y - mower.y); };
  for (const DockingStation& dock : map_.docking_stations) {
    if (!dock.frame_open) continue;
    const double drawn = away(dock.position), driven = away(dock.frame_open->position);
    if (!(std::min(drawn, driven) <= limit && std::max(drawn, driven) > 2.0 * limit)) continue;
    dock_looks_ = dock_looks_ > 0 && dock_driven_ == (driven < drawn) ? dock_looks_ + 1 : 1;
    dock_driven_ = driven < drawn;
    if (dock_looks_ < kDockLooks) return;
    dock_looks_ = 0;
    const RpcOutcome outcome = Settle(std::string(dock.id), dock_driven_);
    if (!outcome.ok) notices_.push_back({Notice::Level::kWarn, "The docking station stays open: " + outcome.message});
    return;
  }
  dock_looks_ = 0;
}

EditResult MapService::AddArea(const std::string& type, const std::string& name, const std::vector<Point>& outline,
                               const std::vector<std::vector<Point>>& obstacles, const std::string& recorded_body,
                               const std::vector<std::string>& obstacles_recorded_body) {
  // The name goes into the map file and into the messages below.
  if (!ValidUtf8(name)) return {false, "", "Invalid area: the name is not valid UTF-8", "INVALID"};
  if (!obstacles_recorded_body.empty() && obstacles_recorded_body.size() != obstacles.size()) {
    return {false, "", "Invalid area '" + name + "': recorded_body for " +
                           std::to_string(obstacles_recorded_body.size()) + " of " + std::to_string(obstacles.size()) +
                           " obstacles", "INVALID"};
  }
  std::string error;
  const auto put_body = [&error](Area* area, const std::string& text) {
    const auto body = RecordedBody(text, &error);
    if (!body) return false;
    if (!body->is_null()) area->other_properties["recorded_body"] = *body;
    return true;
  };
  MapData candidate = map_;
  Area area;
  area.id = NewId(candidate);
  area.name = name;
  area.type = type;
  area.outline = outline;
  if (!put_body(&area, recorded_body)) return {false, "", "Invalid area '" + name + "': " + error, "INVALID"};
  const std::string id = area.id;
  candidate.areas.push_back(std::move(area));
  for (size_t i = 0; i < obstacles.size(); i++) {
    Area obstacle;
    obstacle.id = NewId(candidate);
    obstacle.type = "obstacle";
    obstacle.outline = obstacles[i];
    if (!obstacles_recorded_body.empty() && !put_body(&obstacle, obstacles_recorded_body[i])) {
      return {false, "", "Invalid obstacle of area '" + name + "': " + error, "INVALID"};
    }
    candidate.areas.push_back(std::move(obstacle));
  }
  std::string what = "area '" + name + "' (" + type + ")";
  if (!obstacles.empty()) what += " with " + std::to_string(obstacles.size()) + " obstacles";
  return Apply(candidate, id, what, "recording");
}

EditResult MapService::SetRecordedBody(const std::string& by, const std::string& body, int* areas) {
  *areas = 0;
  std::string error;
  const auto parsed = RecordedBody(body, &error);
  if (!parsed || by.empty() || !CarriesBy(*parsed, by)) {
    return {false, "", "Invalid recorded_body: " + (error.empty() ? "it needs the by " + by : error), "INVALID"};
  }
  MapData candidate = map_;
  for (auto& area : candidate.areas) {
    auto old = area.other_properties.find("recorded_body");
    if (old == area.other_properties.end() || !CarriesBy(*old, by)) continue;
    *old = *parsed;
    ++*areas;
  }
  if (*areas == 0) return {true, "", "", ""};
  return Apply(candidate, by, "recorded_body of " + std::to_string(*areas) + " areas, by", "recording");
}

EditResult MapService::SetDock(const Point& position, double heading) {
  DockingStation dock;
  dock.id = NewId(map_);
  dock.name = "Docking Station";
  dock.position = position;
  dock.heading = heading;
  MapData candidate = map_;
  candidate.docking_stations = {dock};
  return Apply(candidate, dock.id, "docking station", "dock");
}

EditResult MapService::Apply(const MapData& candidate, const std::string& id, const std::string& what,
                             const char* change) {
  // The checks of map.replace, which also close the ring of a new area.
  ParseResult parsed = ParseMap(ToJson(candidate));
  if (!parsed.map) return {false, "", "Invalid " + what + ": " + parsed.error, "INVALID"};
  KeepOpen(false, &*parsed.map);
  RpcOutcome outcome = Commit(std::move(*parsed.map), false, change);
  if (!outcome.ok) return {false, "", outcome.message, SaveFailedCode(outcome.code)};
  notices_.push_back({Notice::Level::kInfo, "Stored the " + what + ", id " + id});
  return {true, id, "", ""};
}

std::string MapService::NewId(const MapData& taken) const {
  // Not in use yet; a made-up source that repeats gives up after a few tries.
  for (int attempt = 0; attempt < 16; ++attempt) {
    std::string id = new_id_();
    bool used = false;
    for (const auto& area : taken.areas) used = used || area.id == id;
    for (const auto& dock : taken.docking_stations) used = used || dock.id == id;
    if (!used) return id;
  }
  return new_id_();
}

std::string MapService::Refusal(const MapData& candidate, bool replaces) const {
  // Emptying the map is always possible, it is the way out of a map that belongs to another datum.
  if (candidate.Empty()) return "";
  switch (status_.datum) {
    case DatumState::kUnknown:
      return "The datum of the GNSS is not known yet (datum_lat and datum_long), so the map cannot be tied to it";
    case DatumState::kMismatch:
      return status_.reason + ". Set datum_lat and datum_long back, or send an empty map to start over";
    case DatumState::kUnbound:
      if (replaces) return "";
      return "The map has no recorded datum: send it again with map.replace to tie it to the datum in use";
    case DatumState::kEmpty:
    case DatumState::kMatch: return "";
  }
  return "";
}

RpcOutcome MapService::Commit(MapData candidate, bool replaces, const char* change) {
  const std::string refusal = Refusal(candidate, replaces);
  if (!refusal.empty()) return Failure(kRpcRefused, refusal);
  std::string text = ToText(candidate);
  if (text.size() > store_.max_bytes()) {
    return Failure(kRpcInvalidParams, "The map is too large: " + std::to_string(text.size()) + " bytes, the limit is " +
                                          std::to_string(store_.max_bytes()));
  }
  // A map with areas gets the datum in use if it has none of its own (the refusal has seen to it that one is known).
  const bool bind = !candidate.Empty() && current_ && (!recorded_ || DistanceM(*recorded_, *current_) > tolerance_m_);
  // The same map again changes nothing, and does not push the previous version out of map.json.bak.
  if (text == text_ && on_disk_ && !bind) return {};
  // The change goes on without a backup; map.backup.restore has seen to one before.
  if (text != text_) KeepBefore(change);
  const std::string error = store_.Save(text);
  if (!error.empty()) return Failure(kRpcInternal, "Cannot store the map: " + error);
  map_ = std::move(candidate);
  text_ = std::move(text);
  on_disk_ = true;
  changed_ = true;
  // The datum goes after the map, tied to its file: if it fails, the map counts as without one, now and after a
  // restart, which blocks mowing until map.replace ties it to the datum in use.
  if (!map_.Empty() && (bind || recorded_)) {
    const Datum datum = bind ? *current_ : *recorded_;
    const std::string datum_error = store_.SaveDatum(datum, Sha256Hex(text_));
    if (!datum_error.empty()) {
      lost_ = datum;
      recorded_.reset();
      Refresh();
      return Failure(kRpcInternal, "Stored the map but not its datum: " + datum_error);
    }
    recorded_ = datum;
    lost_.reset();
  }
  Refresh();
  return {};
}

Status MapService::Evaluate() const {
  Status status;
  status.areas = map_.areas.size();
  status.docking_stations = map_.docking_stations.size();
  status.frame_open = OpenIds(map_);
  if (!current_) {
    status.datum = DatumState::kUnknown;
    status.reason = "The datum of the GNSS is not known yet";
  } else if (map_.Empty()) {
    status.datum = DatumState::kEmpty;
    status.reason = "The map is empty";
  } else if (!recorded_) {
    status.datum = DatumState::kUnbound;
    status.reason = "The map has no recorded datum";
    if (lost_) {
      status.reason += "; the last one recorded was " + Describe(*lost_) + ", " + Apart(*lost_, *current_) +
                       " m from the datum in use";
    }
  } else if (DistanceM(*recorded_, *current_) > tolerance_m_) {
    status.datum = DatumState::kMismatch;
    status.reason = "The map was recorded for the datum " + Describe(*recorded_) + ", the datum in use is " +
                    Describe(*current_) + " (" + Apart(*recorded_, *current_) + " m apart)";
  } else {
    status.datum = DatumState::kMatch;
    status.mowing_allowed = status.frame_open.empty();
    if (!status.mowing_allowed) {
      status.reason = std::to_string(status.frame_open.size()) + " parts of the map wait for the answer whether they "
                      "were driven or drawn";
    }
  }
  return status;
}

void MapService::Refresh() {
  Status next = Evaluate();
  if (next == status_) return;
  const DatumState before = status_.datum;
  status_ = std::move(next);
  status_changed_ = true;
  if (status_.datum == before) return;
  switch (status_.datum) {
    case DatumState::kMismatch:
    case DatumState::kUnbound:
      notices_.push_back({Notice::Level::kError, "No mowing, the map does not fit the datum: " + status_.reason});
      // Names and rating as the events of mowbite_logic (masterplan 3.1a).
      events_.push_back({"MAP_DATUM", json{{"state", DatumStateName(status_.datum)},
                                           {"reason", "MAP_MISMATCH"},
                                           {"message", status_.reason},
                                           {"severity", "error"},
                                           {"resume", "user"}}});
      break;
    case DatumState::kMatch: notices_.push_back({Notice::Level::kInfo, "The map belongs to the datum in use"}); break;
    case DatumState::kUnknown:
    case DatumState::kEmpty: break;
  }
}

}  // namespace mowbite_map
