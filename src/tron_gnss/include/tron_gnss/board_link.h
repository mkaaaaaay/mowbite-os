#ifndef TRON_GNSS_BOARD_LINK_H
#define TRON_GNSS_BOARD_LINK_H

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace tron {

// Exactly these bytes switch the RTK board to network RTK; it compares the text, checksum included.
constexpr char kBoardRtkOn[] = "$GNRTK,ON*69\r\n";
constexpr char kBoardReset[] = "RTKRESET\r\n";
constexpr char kBoardAskVersion[] = "$GNVER\r\n";

struct BoardConfig {
  // $GNRTK,ON again this often while network RTK is wanted; the board falls back to LoRa after about 6 s of silence.
  double keepalive_s = 4.0;
  // Network RTK is wanted while RTCM came within this many s; then the keep-alive stops and the board returns to LoRa.
  double active_window_s = 10.0;
  // The board reports ON -> OFF while RTCM is wanted: RTKRESET before the next ON, as the vendor does, at most once
  // per min_reset_gap_s (a reset costs about 25 s of float); until then the keep-alive ON goes on.
  bool reset_on_off = true;
  double min_reset_gap_s = 60.0;
  // RTCM goes to the port only while the board reports ON (in LoRa mode it does not pass the host's bytes).
  bool gate = true;
  // Firmware from 0.9.49 on tells its version every 5 s, older only when asked: asked after this long without it, at
  // most version_asks times per opened port.
  double version_wait_s = 10.0;
  int version_asks = 3;
};

enum class BoardState { kUnknown, kOn, kOff };

// The handshake with the RTK board in front of the UM960, without port and clock. On activation only $GNRTK,ON (a reset
// would cost ~25 s of float), the keep-alive while RTCM comes, RTKRESET + ON after the board fell back on its own.
// Nothing goes to a port before a valid line came from it since it opened.
class BoardLink {
 public:
  explicit BoardLink(const BoardConfig& config) : config_(config) {
  }

  // The port was opened (again): the board's state is unknown, ON goes out with the next RTCM once it was heard.
  void OnPortOpened();
  // A valid line from the port.
  void OnHeard() {
    heard_ = true;
  }
  bool heard() const {
    return heard_;
  }
  // Also a valid line.
  void OnBoardReport(bool on, double now);
  // The board told its version: it is not asked for it.
  void OnVersion() {
    version_told_ = true;
  }
  // RTCM of this size came from the NTRIP client. True if it may be written now, otherwise it is dropped and counted.
  bool OnRtcm(size_t bytes, double now);
  // Board commands to write now, empty if none.
  std::string Poll(double now);

  bool wanted(double now) const;
  BoardState state() const {
    return state_;
  }
  // RTCM went to the port without a write error. It counts as a correction only while the board reports ON.
  void OnWritten(double now) {
    if (state_ != BoardState::kOn) return;
    last_forward_ = now;
    if (!first_forward_) first_forward_ = now;
  }
  // s since RTCM last went to the port while the board reported ON, the host's own age of the corrections. nullopt
  // if never, and again from a report other than ON or a port opened anew until the next such RTCM: the board may
  // have passed the corrections of its LoRa base since.
  std::optional<double> host_correction_age(double now) const;
  // s since the first such RTCM; nullopt like host_correction_age.
  std::optional<double> host_passing(double now) const;
  uint64_t forwarded_bytes() const {
    return forwarded_bytes_;
  }
  uint64_t dropped_bytes() const {
    return dropped_bytes_;
  }
  uint64_t resets() const {
    return resets_;
  }

 private:
  bool AskVersion(double now);

  BoardConfig config_;
  BoardState state_ = BoardState::kUnknown;
  bool heard_ = false;
  bool active_ = false;
  bool pending_reset_ = false;
  double next_on_ = 0;
  bool version_told_ = false;
  int version_asked_ = 0;
  std::optional<double> next_ask_;
  std::optional<double> last_rtcm_;
  std::optional<double> last_forward_;
  std::optional<double> first_forward_;
  std::optional<double> last_reset_;
  uint64_t forwarded_bytes_ = 0;
  uint64_t dropped_bytes_ = 0;
  uint64_t resets_ = 0;
};

}  // namespace tron

#endif  // TRON_GNSS_BOARD_LINK_H
