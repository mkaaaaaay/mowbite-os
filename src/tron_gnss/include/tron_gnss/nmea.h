#ifndef TRON_GNSS_NMEA_H
#define TRON_GNSS_NMEA_H

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace tron {

// GGA fix quality field.
enum class FixQuality : int {
  kInvalid = 0,
  kSingle = 1,
  kDgps = 2,
  kRtkFixed = 4,
  kRtkFloat = 5,
  kDeadReckoning = 6,
};

struct GgaData {
  double utc_s = 0;  // seconds since midnight UTC
  std::optional<double> lat_deg;
  std::optional<double> lon_deg;
  int quality = 0;  // raw field, see FixQuality
  int satellites = 0;
  std::optional<double> hdop;
  std::optional<double> altitude_m;        // above mean sea level
  std::optional<double> geoid_separation_m;  // mean sea level above the WGS84 ellipsoid (field 11)
  std::optional<double> correction_age_s;  // age of the differential corrections, empty without
};

struct RmcData {
  double utc_s = 0;
  bool valid = false;                // status A and a mode other than N
  std::optional<double> speed_mps;   // over ground
  std::optional<double> course_deg;  // true, clockwise from north
};

struct VtgData {
  bool valid = false;  // mode other than N
  std::optional<double> speed_mps;
  std::optional<double> course_deg;
};

// Error estimate of the receiver for one epoch (GST), 1 sigma in m; empty or zero fields stay empty.
struct GstData {
  double utc_s = 0;
  std::optional<double> semi_major_m;  // along the worst axis of the error ellipse
  std::optional<double> lat_m;
  std::optional<double> lon_m;
  std::optional<double> alt_m;
};

// $GNRTK of the RTK board (AT32 in front of the UM960): whether it passes the host's corrections (network RTK, ON) or
// uses its LoRa radio (OFF).
struct BoardRtkData {
  bool on = false;
};

struct NmeaMessage {
  enum class Type { kGga, kRmc, kVtg, kGst, kBoardRtk, kBoardVersion } type = Type::kGga;
  GgaData gga;
  RmcData rmc;
  VtgData vtg;
  GstData gst;
  BoardRtkData board;
  // $GNVER of the RTK board, which it tells unasked every few s: its firmware, 000950 as "0.9.50".
  std::string board_version;
  // The sentence as received, without line end.
  std::string sentence;
};

// Splits a byte stream into lines, checks the checksum and decodes GGA, RMC, VTG and GST of any talker and the board's
// RTK report and version. Other sentences are counted and dropped. Lines longer than kMaxLine are discarded up to their
// end.
class NmeaParser {
 public:
  static constexpr size_t kMaxLine = 256;

  // Appends the messages completed by these bytes to out.
  void Feed(const uint8_t* data, size_t size, std::vector<NmeaMessage>& out);

  uint64_t checksum_errors() const {
    return checksum_errors_;
  }
  uint64_t malformed() const {
    return malformed_;
  }
  uint64_t ignored() const {
    return ignored_;
  }
  uint64_t decoded() const {
    return decoded_;
  }
  // One text per address among the ignored sentences, in the order first seen, at most kMaxIgnoredKinds: the address,
  // the number of fields and the first field unless it is a number (no coordinates); version and hardware lines whole.
  const std::vector<std::string>& ignored_kinds() const {
    return ignored_kinds_;
  }
  static constexpr size_t kMaxIgnoredKinds = 16;

 private:
  void HandleLine(const std::string& line, std::vector<NmeaMessage>& out);
  void Ignore(const std::vector<std::string>& fields);

  std::string line_;
  bool overflow_ = false;
  uint64_t checksum_errors_ = 0;
  uint64_t malformed_ = 0;
  uint64_t ignored_ = 0;
  uint64_t decoded_ = 0;
  std::vector<std::string> ignored_kinds_;
};

// XOR of the characters between '$' and '*'.
uint8_t NmeaChecksum(const std::string& body);

}  // namespace tron

#endif  // TRON_GNSS_NMEA_H
