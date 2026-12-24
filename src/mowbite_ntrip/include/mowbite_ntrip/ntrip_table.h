#ifndef MOWBITE_NTRIP_NTRIP_TABLE_H
#define MOWBITE_NTRIP_NTRIP_TABLE_H

#include <atomic>
#include <cstddef>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "mowbite_ntrip/caster_socket.h"

namespace mowbite_ntrip {

// The list of the mountpoints a caster offers (its source table), for ntrip.mountpoints. Only asked and shown: a
// mountpoint is taken with ntrip.set alone. No login goes out for it, and nothing of it goes into a log.
constexpr char kListMethod[] = "ntrip.mountpoints";
constexpr size_t kMaxTableBytes = 2000000;
constexpr size_t kMaxMountpoints = 200;
constexpr double kTableTimeout = 20.0;

struct TableTarget {
  std::string host;
  int port = 2101;
  // Why the params are refused, empty for good ones.
  std::string error;
};
TableTarget ParseTarget(const nlohmann::ordered_json& params);

std::string BuildTableRequest(const TableTarget& target);

struct Position {
  double lat = 0;
  double lon = 0;
};
// The position of a GGA sentence with a fix.
std::optional<Position> PositionOf(const std::string& gga);

struct Mountpoint {
  std::string name;
  std::string place;
  std::string format;
  std::string systems;
  // The caster picks the station for the place of the mower or computes one; the place it names says nothing then.
  bool nearest = false;
  std::string login;  // none, basic or digest
  bool fee = false;
  std::optional<double> distance;  // m
};

struct Table {
  // The streams listed, and those of them left out: no RTCM 3, or a name ntrip.set would not take.
  int total = 0;
  int skipped = 0;
  // At most kMaxMountpoints: nearest first, then by distance, then those without one.
  std::vector<Mountpoint> mountpoints;
};
// nullopt when text is no source table up to its end.
std::optional<Table> ParseTable(const std::string& text, const std::optional<Position>& position);

nlohmann::ordered_json TableAnswer(const TableTarget& target, const Table& table);

struct TableFetch {
  // The table, or reason of NTRIP_REFUSED with a message that holds no word of the other side.
  std::optional<std::string> text;
  std::string reason;
  std::string message;
};
// Asks the caster within timeout_s, over the interface route alone when one is given; last_good as for Resolve. own:
// also at an address of the mower itself (for tests).
TableFetch FetchTable(const TableTarget& target, const std::string& route, const std::optional<Address>& last_good,
                      double timeout_s, bool own, const std::atomic<bool>& running);

}  // namespace mowbite_ntrip

#endif  // MOWBITE_NTRIP_NTRIP_TABLE_H
