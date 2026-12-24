#include "tron_gnss/nmea.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace tron {

namespace {

constexpr double kKnotsToMps = 0.514444444;
constexpr size_t kMaxIdentificationText = 96;

// Version and hardware lines of the RTK board: no coordinates, shown in full.
bool IsIdentification(const std::string& address) {
  return address == "GNVER" || address == "GHARDM";
}

std::vector<std::string> Split(const std::string& s) {
  std::vector<std::string> fields;
  size_t start = 0;
  while (true) {
    size_t comma = s.find(',', start);
    if (comma == std::string::npos) {
      fields.push_back(s.substr(start));
      return fields;
    }
    fields.push_back(s.substr(start, comma - start));
    start = comma + 1;
  }
}

// Empty or malformed fields give nullopt.
std::optional<double> Number(const std::string& s) {
  if (s.empty()) return std::nullopt;
  char* end = nullptr;
  double v = std::strtod(s.c_str(), &end);
  if (end != s.c_str() + s.size() || !std::isfinite(v)) return std::nullopt;
  return v;
}

bool AllDigits(const std::string& s, size_t from, size_t to) {
  return std::all_of(s.begin() + static_cast<std::ptrdiff_t>(from), s.begin() + static_cast<std::ptrdiff_t>(to),
                     [](char c) { return c >= '0' && c <= '9'; });
}

// A whole number of one to max_digits digits, nothing else.
std::optional<int> Whole(const std::string& s, size_t max_digits) {
  if (s.empty() || s.size() > max_digits || !AllDigits(s, 0, s.size())) return std::nullopt;
  int value = 0;
  for (char c : s) value = value * 10 + (c - '0');
  return value;
}

// hhmmss or hhmmss.ss, digits only, to seconds of the day.
std::optional<double> Time(const std::string& s) {
  if (s.size() < 6 || !AllDigits(s, 0, 6)) return std::nullopt;
  if (s.size() > 6 && (s[6] != '.' || s.size() > 16 || !AllDigits(s, 7, s.size()))) return std::nullopt;
  const int h = *Whole(s.substr(0, 2), 2), m = *Whole(s.substr(2, 2), 2), sec = *Whole(s.substr(4, 2), 2);
  if (h > 23 || m > 59 || sec > 60) return std::nullopt;
  const double fraction = s.size() > 7 ? Number("0" + s.substr(6)).value_or(0.0) : 0.0;
  return h * 3600.0 + m * 60.0 + sec + fraction;
}

// ddmm.mmmm (or dddmm.mmmm) with hemisphere to signed degrees.
std::optional<double> Coordinate(const std::string& value, const std::string& hemisphere, int degree_digits) {
  if (value.size() <= static_cast<size_t>(degree_digits) + 1 || hemisphere.size() != 1) return std::nullopt;
  auto deg = Number(value.substr(0, degree_digits));
  auto min = Number(value.substr(degree_digits));
  if (!deg || !min || *min >= 60.0) return std::nullopt;
  double result = *deg + *min / 60.0;
  char h = hemisphere[0];
  if (h == 'S' || h == 'W')
    result = -result;
  else if (h != 'N' && h != 'E')
    return std::nullopt;
  return result;
}

bool ModeValid(const std::string& mode) {
  return !mode.empty() && mode[0] != 'N';
}

bool ParseGga(const std::vector<std::string>& f, GgaData& out) {
  if (f.size() < 10) return false;
  auto time = Time(f[1]);
  auto quality = Whole(f[6], 2);
  // Left empty by some receivers; anything but digits is a damaged sentence.
  auto sats = f[7].empty() ? std::optional<int>(0) : Whole(f[7], 3);
  if (!time || !quality || !sats) return false;
  out.utc_s = *time;
  out.lat_deg = Coordinate(f[2], f[3], 2);
  out.lon_deg = Coordinate(f[4], f[5], 3);
  if (out.lat_deg && std::abs(*out.lat_deg) > 90.0) out.lat_deg.reset();
  if (out.lon_deg && std::abs(*out.lon_deg) > 180.0) out.lon_deg.reset();
  out.quality = *quality;
  out.satellites = *sats;
  out.hdop = Number(f[8]);
  out.altitude_m = Number(f[9]);
  if (f.size() > 11) out.geoid_separation_m = Number(f[11]);
  if (f.size() > 13) {
    auto age = Number(f[13]);
    if (age && *age >= 0) out.correction_age_s = age;
  }
  return true;
}

bool ParseRmc(const std::vector<std::string>& f, RmcData& out) {
  if (f.size() < 9) return false;
  auto time = Time(f[1]);
  if (!time) return false;
  out.utc_s = *time;
  out.valid = f[2] == "A" && (f.size() < 13 || f[12].empty() || ModeValid(f[12]));
  auto knots = Number(f[7]);
  if (knots) out.speed_mps = *knots * kKnotsToMps;
  out.course_deg = Number(f[8]);
  return true;
}

bool ParseVtg(const std::vector<std::string>& f, VtgData& out) {
  if (f.size() < 8) return false;
  out.valid = f.size() < 10 || f[9].empty() || ModeValid(f[9]);
  out.course_deg = Number(f[1]);
  auto knots = Number(f[5]);
  if (knots) {
    out.speed_mps = *knots * kKnotsToMps;
  } else if (auto kmh = Number(f[7])) {
    out.speed_mps = *kmh / 3.6;
  }
  return true;
}

// A sigma of GST: empty, malformed, zero or negative gives nullopt; zero is no estimate.
std::optional<double> Sigma(const std::string& s) {
  auto v = Number(s);
  if (v && *v <= 0.0) return std::nullopt;
  return v;
}

bool ParseGst(const std::vector<std::string>& f, GstData& out) {
  if (f.size() < 9) return false;
  auto time = Time(f[1]);
  if (!time) return false;
  out.utc_s = *time;
  out.semi_major_m = Sigma(f[3]);
  out.lat_m = Sigma(f[6]);
  out.lon_m = Sigma(f[7]);
  out.alt_m = Sigma(f[8]);
  return true;
}

// Three numbers of two digits each, without leading zeros; all zero is no version.
bool ParseVersion(const std::vector<std::string>& f, std::string& out) {
  if (f.size() != 2 || f[1].size() != 6 || !AllDigits(f[1], 0, 6) || f[1] == "000000") return false;
  out.clear();
  for (size_t i = 0; i < 6; i += 2) out += (i > 0 ? "." : "") + std::to_string(*Whole(f[1].substr(i, 2), 2));
  return true;
}

int HexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

}  // namespace

uint8_t NmeaChecksum(const std::string& body) {
  uint8_t sum = 0;
  for (char c : body) sum ^= static_cast<uint8_t>(c);
  return sum;
}

void NmeaParser::Feed(const uint8_t* data, size_t size, std::vector<NmeaMessage>& out) {
  for (size_t i = 0; i < size; i++) {
    char c = static_cast<char>(data[i]);
    if (c == '\n' || c == '\r') {
      if (!overflow_ && !line_.empty()) HandleLine(line_, out);
      line_.clear();
      overflow_ = false;
    } else if (c == '$') {
      // A new sentence starts, whatever came before was cut off.
      if (!line_.empty() && !overflow_) malformed_++;
      line_.assign(1, c);
      overflow_ = false;
    } else if (!overflow_) {
      if (line_.size() >= kMaxLine) {
        overflow_ = true;
        malformed_++;
        line_.clear();
      } else if (!line_.empty()) {
        // Bytes before the first '$' (binary frames of the receiver) are skipped.
        line_.push_back(c);
      }
    }
  }
}

void NmeaParser::Ignore(const std::vector<std::string>& fields) {
  ignored_++;
  if (ignored_kinds_.size() >= kMaxIgnoredKinds) return;
  std::string kind = "$" + fields[0] + " (";
  if (std::any_of(ignored_kinds_.begin(), ignored_kinds_.end(),
                  [&kind](const std::string& known) { return known.rfind(kind, 0) == 0; })) {
    return;
  }
  kind += std::to_string(fields.size() - 1) + " fields";
  if (IsIdentification(fields[0])) {
    std::string text;
    for (size_t i = 1; i < fields.size(); ++i) text += (i > 1 ? "," : "") + fields[i];
    kind += ": " + text.substr(0, kMaxIdentificationText);
  } else if (fields.size() > 1 && !fields[1].empty() && !Number(fields[1])) {
    kind += ", first " + fields[1].substr(0, 24);
  }
  ignored_kinds_.push_back(kind + ")");
}

void NmeaParser::HandleLine(const std::string& line, std::vector<NmeaMessage>& out) {
  size_t star = line.rfind('*');
  if (line[0] != '$' || star == std::string::npos || star + 3 != line.size()) {
    malformed_++;
    return;
  }
  int hi = HexValue(line[star + 1]), lo = HexValue(line[star + 2]);
  if (hi < 0 || lo < 0) {
    malformed_++;
    return;
  }
  std::string body = line.substr(1, star - 1);
  if (NmeaChecksum(body) != static_cast<uint8_t>(hi * 16 + lo)) {
    checksum_errors_++;
    return;
  }
  auto fields = Split(body);
  const std::string& address = fields[0];
  if (address.size() != 5) {
    Ignore(fields);
    return;
  }
  const std::string kind = address.substr(2);
  NmeaMessage message;
  bool ok;
  if (kind == "GGA") {
    message.type = NmeaMessage::Type::kGga;
    ok = ParseGga(fields, message.gga);
  } else if (kind == "RMC") {
    message.type = NmeaMessage::Type::kRmc;
    ok = ParseRmc(fields, message.rmc);
  } else if (kind == "VTG") {
    message.type = NmeaMessage::Type::kVtg;
    ok = ParseVtg(fields, message.vtg);
  } else if (kind == "GST") {
    message.type = NmeaMessage::Type::kGst;
    ok = ParseGst(fields, message.gst);
  } else if (kind == "RTK") {
    // Format assumed as the command the board takes ($GNRTK,ON / OFF), checked on the device in phase 5.
    message.type = NmeaMessage::Type::kBoardRtk;
    ok = fields.size() >= 2 && (fields[1] == "ON" || fields[1] == "OFF");
    message.board.on = ok && fields[1] == "ON";
  } else if (address == "GNVER" && ParseVersion(fields, message.board_version)) {
    message.type = NmeaMessage::Type::kBoardVersion;
    ok = true;
  } else {
    Ignore(fields);
    return;
  }
  if (!ok) {
    malformed_++;
    return;
  }
  decoded_++;
  message.sentence = line;
  out.push_back(message);
}

}  // namespace tron
