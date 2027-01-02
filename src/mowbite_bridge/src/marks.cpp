#include "mowbite_bridge/marks.h"

#include <algorithm>
#include <charconv>
#include <cstdio>
#include <random>

namespace mowbite_bridge {

namespace {

int64_t Ms(double s) {
  return static_cast<int64_t>(s * 1000);
}

std::string RandomRun() {
  char text[9];
  std::snprintf(text, sizeof(text), "%08x", static_cast<unsigned>(std::random_device{}()));
  return text;
}

}  // namespace

Marks::Marks(std::string run) : prefix_((run.empty() ? RandomRun() : std::move(run)) + "-") {}

std::string Marks::Give(double now, uint32_t latch_count) {
  last_ms_ = std::max(Ms(now), last_ms_ + 1);
  while (!given_.empty() && last_ms_ - given_.front().ms > Ms(kMarkMaxAgeS)) given_.pop_front();
  given_.push_back({last_ms_, latch_count});
  return prefix_ + std::to_string(last_ms_);
}

Marks::Reading Marks::Read(std::string_view mark, double now) const {
  if (mark.substr(0, prefix_.size()) != prefix_) return {};
  mark.remove_prefix(prefix_.size());
  int64_t ms = 0;
  const auto [end, error] = std::from_chars(mark.data(), mark.data() + mark.size(), ms);
  if (error != std::errc() || end != mark.data() + mark.size() || ms < 0 || ms > last_ms_) return {};
  const int64_t age = Ms(now) - ms;
  if (age > Ms(kMarkMaxAgeS)) return {Verdict::kAge, static_cast<double>(age) / 1000, 0};
  const auto given = std::find_if(given_.begin(), given_.end(), [ms](const Given& g) { return g.ms == ms; });
  if (given == given_.end()) return {};
  return {Verdict::kGood, 0, given->latch_count};
}

}  // namespace mowbite_bridge
