#ifndef XCORE_DRIVER_INPUT_CONFIG_H
#define XCORE_DRIVER_INPUT_CONFIG_H

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "xcore_driver/wire.h"
#include "xcore_driver/xcore_control.h"

namespace xcore {

// A GPIO input of the board and what it means.
struct GpioInput {
  // Line name as the board knows it, e.g. "GPIO10".
  std::string line;
  bool active_high = true;
  // "stop", "lift" or "collision" make the board latch its emergency; empty for none.
  std::string reason;
  uint16_t delay_ms = 0;
  // What the driver reports it as: "stop", "lift", "bumper_left", "bumper_right" or empty.
  std::string role;
};

// A setting of the cover UI driver, such as hall_mux = om; it takes an index of its own.
struct CoverSetting {
  std::string id;
  std::string value;
};

// An input of a driver of the board whose inputs have fixed names: yf_cover_ui (cover of the YardForce), sabo or worx.
struct NamedInput {
  std::string driver;
  // yf_cover_ui: latch, stop1, stop2, lift, liftx or button/<0-127>; sabo: sensor/<id> or button/<id>; worx: the id.
  std::string id;
  std::string reason;
  uint16_t delay_ms = 0;
  std::string role;
};

// ms, the longest the board may wait before it latches: no known mower needs more.
constexpr uint16_t kStopDelayMax = 100;
constexpr uint16_t kLiftDelayMax = 2500;

struct InputConfig {
  std::vector<GpioInput> gpio;
  std::vector<NamedInput> named;
  std::vector<CoverSetting> cover;
  // gpio holds the candidate lines of the platform, none with a reason or a role: the driver learns its inputs.
  bool learning = false;
};

// The candidate lines as the table of a driver that learns: active high, without reason, delay and role.
std::vector<GpioInput> CandidateInputs(const std::vector<std::string>& lines);

// nullopt with a message if the variant (robot_firmware) is unknown, a value is out of what the board accepts, or a driver of the inputs is not one the variant
// registers: the board skips such inputs without giving them an index, so every later index would be wrong.
std::optional<std::string> CheckInputConfig(const InputConfig& config, const std::string& variant);
// nullopt with a message if the table leaves the mower without a stop or a lift the board latches itself: one input of
// each at least, each with the reason of its role and no later than kStopDelayMax or kLiftDelayMax.
std::optional<std::string> CheckSafetyInputs(const InputConfig& config);
// The JSON the input service expects: GPIO inputs first, then the named inputs and the cover settings driver by
// driver. Each object takes the next index of the mask, a setting too.
std::string InputConfigJson(const InputConfig& config);
// The index of each named input in the mask, in the order of config.named.
std::vector<int> NamedIndices(const InputConfig& config);
// Which index of the service's mask is which role.
InputMap InputMapOf(const InputConfig& config);

// A heatshrink stream (window 9, lookahead 5) of literals only, which every decoder of these parameters reads.
Bytes HeatshrinkLiterals(const std::string& text);
// The same stream with back references where text repeats, for the larger blobs.
Bytes HeatshrinkEncode(const std::string& text);
// Decodes literals and back references; nullopt on a reference before the start.
std::optional<std::string> HeatshrinkDecode(const Bytes& stream);

}  // namespace xcore

#endif  // XCORE_DRIVER_INPUT_CONFIG_H
