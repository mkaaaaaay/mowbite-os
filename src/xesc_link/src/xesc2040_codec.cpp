#include "xesc_link/xesc2040_codec.h"

#include <algorithm>
#include <cmath>

#include "mowbite_serial/bytes.h"

namespace xesc {

namespace {

using mowbite_serial::BitsAs;
using mowbite_serial::LeReader;
using mowbite_serial::PutLe;

// The status body with its type byte, without the CRC.
constexpr size_t kStatusBytes = 60;

}  // namespace

std::optional<Xesc2040Status> DecodeXesc2040Status(const std::vector<uint8_t>& body) {
  if (body.size() != kStatusBytes || body[0] != static_cast<uint8_t>(Xesc2040Type::kStatus)) return std::nullopt;
  LeReader in(body, 1);
  Xesc2040Status status;
  status.seq = in.Get<uint32_t>();
  status.firmware_major = in.Get<uint8_t>();
  status.firmware_minor = in.Get<uint8_t>();
  status.voltage_v = in.F64();
  status.board_temp_c = in.F64();
  status.motor_temp_c = in.F64();
  status.current_a = in.F64();
  status.duty = in.F64();
  status.ticks = in.Get<uint32_t>();
  status.ticks_absolute = in.Get<uint32_t>();
  status.direction = in.Get<uint8_t>() != 0;
  status.faults = BitsAs<int32_t>(in.Get<uint32_t>());
  return status;
}

std::vector<uint8_t> Xesc2040DutyBody(double duty) {
  std::vector<uint8_t> out{static_cast<uint8_t>(Xesc2040Type::kDuty)};
  PutLe(out, BitsAs<uint64_t>(std::isfinite(duty) ? std::clamp(duty, -1.0, 1.0) : 0.0));
  return out;
}

std::vector<uint8_t> Xesc2040SettingsBody(const Xesc2040Settings& settings) {
  std::vector<uint8_t> out{static_cast<uint8_t>(Xesc2040Type::kSettings)};
  out.insert(out.end(), settings.hall_table.begin(), settings.hall_table.end());
  PutLe(out, BitsAs<uint32_t>(settings.current_limit_a));
  PutLe(out, BitsAs<uint32_t>(settings.acceleration));
  out.push_back(settings.has_motor_temp ? 1 : 0);
  for (float value : {settings.motor_temp_min_c, settings.motor_temp_max_c, settings.board_temp_min_c,
                      settings.board_temp_max_c}) {
    PutLe(out, BitsAs<uint32_t>(value));
  }
  return out;
}

}  // namespace xesc
