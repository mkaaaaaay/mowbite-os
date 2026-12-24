#include "mowbite_ntrip/ntrip_table.h"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <tuple>

#include "mowbite_ntrip/ntrip_config.h"
#include "mowbite_ntrip/ntrip_protocol.h"

namespace mowbite_ntrip {

namespace {

using json = nlohmann::ordered_json;

constexpr char kStream[] = "STR;";
constexpr char kEnd[] = "ENDSOURCETABLE";
constexpr size_t kMaxText = 60;
constexpr double kEarthRadius = 6371000.0;

// Where a field of a line STR stands.
enum StrField { kName = 1, kPlace = 2, kFormat = 3, kSystems = 6, kLat = 9, kLon = 10, kNmea = 11, kSolution = 12,
                kLogin = 15, kFee = 16 };

// The first count fields of the line, empty ones for those it does not have.
std::vector<std::string> Split(const std::string& line, char separator, size_t count) {
  std::vector<std::string> fields(count);
  size_t begin = 0;
  for (std::string& field : fields) {
    const size_t end = line.find(separator, begin);
    field = line.substr(begin, end - begin);
    if (end == std::string::npos) break;
    begin = end + 1;
  }
  return fields;
}

std::string Upper(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return std::toupper(c); });
  return text;
}

// Printable ASCII and valid UTF-8 as it is, cut to kMaxText bytes between two characters; anything else becomes '?'.
std::string Text(const std::string& raw) {
  std::string out;
  for (size_t i = 0; i < raw.size();) {
    const auto lead = static_cast<unsigned char>(raw[i]);
    const size_t size = lead >= 0xC2 && lead < 0xE0 ? 2 : lead >= 0xE1 && lead < 0xED ? 3 : 1;
    bool good = size > 1 && i + size <= raw.size();
    for (size_t k = 1; good && k < size; ++k) good = (static_cast<unsigned char>(raw[i + k]) & 0xC0) == 0x80;
    // The control characters above ASCII.
    if (good && lead == 0xC2 && static_cast<unsigned char>(raw[i + 1]) < 0xA0) good = false;
    const size_t take = good ? size : 1;
    if (out.size() + take > kMaxText) break;
    if (good) {
      out.append(raw, i, size);
    } else {
      out.push_back(lead >= ' ' && lead < 0x7F ? raw[i] : '?');
    }
    i += take;
  }
  return out;
}

std::optional<double> Number(const std::string& text) {
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  while (end && *end == ' ') ++end;
  if (end == text.c_str() || *end != '\0' || !std::isfinite(value)) return std::nullopt;
  return value;
}

// RTCM 3 however it is written: RTCM 3, RTCM3, RTCM 3.2, RTCM 3.3 MSM7.
bool IsRtcm3(const std::string& format) {
  const std::string upper = Upper(format);
  const size_t at = upper.find("RTCM");
  if (at == std::string::npos) return false;
  const size_t digit = upper.find_first_of("0123456789", at + 4);
  return digit != std::string::npos && upper[digit] == '3';
}

// Of a caster that picks the nearest station but tells of one: NEAR, NEAR4, NEAREST_MSM (Centipede).
bool IsNamedNearest(const std::string& name) {
  const std::string upper = Upper(name);
  if (upper.rfind("NEAR", 0) != 0) return false;
  return upper.size() == 4 || !std::isalpha(static_cast<unsigned char>(upper[4])) || upper.rfind("NEAREST", 0) == 0;
}

std::optional<Position> PlaceOf(const std::string& lat, const std::string& lon) {
  const auto a = Number(lat), b = Number(lon);
  if (!a || !b || std::abs(*a) > 90 || std::abs(*b) > 360 || (*a == 0 && *b == 0)) return std::nullopt;
  return Position{*a, *b};
}

double Distance(const Position& a, const Position& b) {
  const double rad = M_PI / 180.0;
  const double lat = std::sin((b.lat - a.lat) * rad / 2), lon = std::sin((b.lon - a.lon) * rad / 2);
  const double h = lat * lat + std::cos(a.lat * rad) * std::cos(b.lat * rad) * lon * lon;
  return 2 * kEarthRadius * std::asin(std::sqrt(std::min(1.0, h)));
}

// The line without the one CR or LF that ends it, from at on; at then stands behind it.
std::string NextLine(const std::string& text, size_t* at) {
  const size_t end = std::min(text.find('\n', *at), text.size());
  std::string line = text.substr(*at, end - *at);
  *at = end + 1;
  while (!line.empty() && line.back() == '\r') line.pop_back();
  return line;
}

TableFetch Refused(const std::string& reason, const std::string& message) {
  return {std::nullopt, reason, message};
}

}  // namespace

std::string BuildTableRequest(const TableTarget& target) {
  NtripConfig config;
  config.host = target.host;
  config.port = target.port;
  return BuildRequest(config);
}

std::optional<Position> PositionOf(const std::string& gga) {
  const auto fields = Split(gga, ',', 7);
  if (fields[6].empty() || fields[6] == "0") return std::nullopt;
  // ddmm.mmm and dddmm.mmm
  const auto degrees = [](const std::string& text, const std::string& side, char negative) -> std::optional<double> {
    const auto value = Number(text);
    if (!value || *value < 0 || side.size() != 1) return std::nullopt;
    const double whole = std::floor(*value / 100.0);
    const double result = whole + (*value - whole * 100.0) / 60.0;
    return side[0] == negative ? -result : result;
  };
  const auto lat = degrees(fields[2], fields[3], 'S'), lon = degrees(fields[4], fields[5], 'W');
  if (!lat || !lon || std::abs(*lat) > 90 || std::abs(*lon) > 180) return std::nullopt;
  return Position{*lat, *lon};
}

std::optional<Table> ParseTable(const std::string& text, const std::optional<Position>& position) {
  Table table;
  bool ended = false;
  for (size_t at = 0; at < text.size();) {
    const std::string line = NextLine(text, &at);
    if (line.rfind(kEnd, 0) == 0) {
      ended = true;
      break;
    }
    if (line.rfind(kStream, 0) != 0) continue;
    ++table.total;
    const auto fields = Split(line, ';', kFee + 1);
    if (!IsRtcm3(fields[kFormat]) || !CheckValue("mountpoint", fields[kName]).empty() || fields[kName][0] == '/') {
      ++table.skipped;
      continue;
    }
    Mountpoint point;
    point.name = fields[kName];
    point.place = Text(fields[kPlace]);
    point.format = Text(fields[kFormat]);
    point.systems = Text(fields[kSystems]);
    point.nearest = fields[kNmea] == "1" && (fields[kSolution] == "1" || IsNamedNearest(point.name));
    point.login = fields[kLogin] == "B" ? "basic" : fields[kLogin] == "D" ? "digest" : "none";
    point.fee = fields[kFee] == "Y";
    const auto place = PlaceOf(fields[kLat], fields[kLon]);
    if (place && position && !point.nearest) point.distance = Distance(*position, *place);
    table.mountpoints.push_back(std::move(point));
  }
  if (!ended) return std::nullopt;
  const auto order = [](const Mountpoint& p) {
    return std::make_tuple(!p.nearest, !p.distance, p.distance.value_or(0));
  };
  std::stable_sort(table.mountpoints.begin(), table.mountpoints.end(),
                   [&order](const Mountpoint& a, const Mountpoint& b) { return order(a) < order(b); });
  if (table.mountpoints.size() > kMaxMountpoints) table.mountpoints.resize(kMaxMountpoints);
  return table;
}

json TableAnswer(const TableTarget& target, const Table& table) {
  json list = json::array();
  for (const Mountpoint& p : table.mountpoints) {
    json entry = {{"name", p.name},       {"place", p.place}, {"format", p.format}, {"systems", p.systems},
                  {"nearest", p.nearest}, {"login", p.login}, {"fee", p.fee}};
    if (p.distance) entry["distance"] = std::round(*p.distance);
    list.push_back(std::move(entry));
  }
  return {{"host", target.host}, {"port", target.port}, {"total", table.total}, {"skipped", table.skipped},
          {"mountpoints", std::move(list)}};
}

TableFetch FetchTable(const TableTarget& target, const std::string& route, const std::optional<Address>& last_good,
                      double timeout_s, bool own, const std::atomic<bool>& running) {
  const double end = MonotonicSeconds() + timeout_s;
  const auto left = [end] { return std::max(0.0, end - MonotonicSeconds()); };
  std::string error;
  auto addresses = Resolve(target.host, target.port, left() / 2, running, last_good, &error);
  if (addresses.empty()) return Refused("UNREACHABLE", "The name of the caster is not known");
  if (!own) {
    const auto interfaces = InterfaceAddresses();
    const auto is_own = [&interfaces](const Address& address) { return IsOwnAddress(address, interfaces); };
    addresses.erase(std::remove_if(addresses.begin(), addresses.end(), is_own), addresses.end());
  }
  if (addresses.empty()) return Refused("UNREACHABLE", "The address is one of the mower itself");
  if (addresses.size() > 4) addresses.resize(4);
  const int fd = OpenSocket(addresses, route, left() / (addresses.size() + 1), running, nullptr, &error);
  if (fd < 0) return Refused("UNREACHABLE", "The caster cannot be reached");
  TableFetch fetch = Refused("UNREACHABLE", "The caster did not send its list in time");
  if (SendAll(fd, BuildTableRequest(target), static_cast<int>(left() * 1000), running)) {
    ResponseReader reader(true);
    std::vector<uint8_t> body, buffer(16384);
    std::string text;
    bool closed = false, answered = false;
    while (!closed && running && PollWhile(fd, POLLIN, static_cast<int>(left() * 1000), running) > 0) {
      const ssize_t n = ::recv(fd, buffer.data(), buffer.size(), 0);
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) continue;
      if (n < 0) break;
      closed = n == 0;
      body.clear();
      const auto result = closed ? ResponseReader::Result::kPending
                                 : reader.Feed(buffer.data(), static_cast<size_t>(n), body);
      if (result == ResponseReader::Result::kUnauthorized) {
        fetch = Refused("LOGIN", "The caster gives its list only with a login");
        break;
      }
      const size_t before = text.size();
      text.append(body.begin(), body.end());
      const bool told = text.find(kEnd, before > sizeof(kEnd) ? before - sizeof(kEnd) : 0) != std::string::npos;
      if (told) {
        fetch = {text, "", ""};
        break;
      }
      const bool over = closed || reader.ended();
      if (over && text.find(kStream) != std::string::npos) {
        fetch = Refused("UNREACHABLE", "The list broke off");
        break;
      }
      if (reader.status_code() >= 500 || (closed && !answered)) {
        fetch = Refused("UNREACHABLE", "The caster has a fault");
        break;
      }
      answered = true;
      if (over || result == ResponseReader::Result::kNoMountpoint || result == ResponseReader::Result::kError) {
        fetch = Refused("NO_LIST", "The answer is no list of mountpoints");
        break;
      }
      if (text.size() > kMaxTableBytes) {
        fetch = Refused("NO_LIST", "The list is too long");
        break;
      }
    }
  }
  ::close(fd);
  return fetch;
}

}  // namespace mowbite_ntrip
