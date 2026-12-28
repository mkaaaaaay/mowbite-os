#ifndef MOWBITE_BRIDGE_SYSTEM_STATS_H
#define MOWBITE_BRIDGE_SYSTEM_STATS_H

#include <cstdint>
#include <optional>
#include <string>
#include <utility>

#include "mowbite_bridge/json_rpc.h"

namespace mowbite_bridge {

// Where system.stats reads from; tests point these at files of their own.
struct SystemSources {
  std::string proc = "/proc";
  std::string thermal = "/sys/class/thermal";
  std::string root = "/";
  // data_dir; empty leaves data_total and data_free out.
  std::string data;
};

// system.stats: memory, disks, load, temperature, uptime and network of the machine with the keys and units of the
// app's system.cgi (bytes, °C, s, dBm); a value that cannot be read is left out. cpu_percent comes from CpuUse.
Json SystemStats(const SystemSources& sources, std::optional<double> cpu_percent = std::nullopt);

// How busy all cores together were between the last two samples, waiting for a disk counts as free. Sampled at a fixed
// pace, so that several callers of system.stats do not shorten the time it is taken over.
class CpuUse {
 public:
  explicit CpuUse(std::string proc = "/proc") : proc_(std::move(proc)) {}
  void Sample();
  // 0 to 100; none before the second sample and after one that could not be read.
  std::optional<double> percent() const {
    return percent_;
  }

 private:
  struct Ticks {
    int64_t busy = 0;
    int64_t all = 0;
  };
  std::optional<Ticks> Read() const;

  std::string proc_;
  std::optional<Ticks> last_;
  std::optional<double> percent_;
};

}  // namespace mowbite_bridge

#endif  // MOWBITE_BRIDGE_SYSTEM_STATS_H
