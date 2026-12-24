#include "mowbite_setup/link_sum.h"

namespace mowbite_setup {

namespace {

// Two hw/link_stats of one driver this far apart or more count for errors only, not for rates (s).
constexpr double kLinkGap = 5.0;

}  // namespace

void LinkSum::Add(const LinkSum& other) {
  checksum_errors += other.checksum_errors;
  length_errors += other.length_errors;
  unknown_frames += other.unknown_frames;
  seconds += other.seconds;
  messages += other.messages;
  for (const auto& [module, count] : other.frames) frames[module] += count;
  for (const auto& [id, count] : other.unknown) unknown[id] += count;
}

LinkSum LinkSince(const std::optional<LinkCounts>& before_it, const LinkCounts& counts) {
  LinkSum delta;
  const LinkCounts* last = before_it ? &*before_it : nullptr;
  bool same = last && counts.checksum_errors >= last->checksum_errors &&
              counts.length_errors >= last->length_errors && counts.unknown_frames >= last->unknown_frames;
  for (const auto& [module, count] : same ? counts.frames : decltype(counts.frames)()) {
    const auto before = last->frames.find(module);
    if (before != last->frames.end() && count < before->second) same = false;
  }
  // A new driver counts from 0: its errors count, its frames only from its next message on.
  const LinkCounts zero;
  const LinkCounts& from = same ? *last : zero;
  delta.checksum_errors = counts.checksum_errors - from.checksum_errors;
  delta.length_errors = counts.length_errors - from.length_errors;
  delta.unknown_frames = counts.unknown_frames - from.unknown_frames;
  for (const auto& [id, count] : counts.unknown) {
    const auto before = from.unknown.find(id);
    const uint64_t was = before == from.unknown.end() ? 0 : before->second;
    if (count > was) delta.unknown[id] = count - was;
  }
  const double dt = same ? counts.stamp - last->stamp : 0;
  if (same && dt > 0 && dt < kLinkGap) {
    delta.seconds = dt;
    for (const auto& [module, count] : counts.frames) {
      const auto before = last->frames.find(module);
      delta.frames[module] = count - (before == last->frames.end() ? 0 : before->second);
    }
  }
  delta.messages = 1;
  return delta;
}

}  // namespace mowbite_setup
