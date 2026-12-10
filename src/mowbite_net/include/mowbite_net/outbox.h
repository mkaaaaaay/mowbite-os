#ifndef MOWBITE_NET_OUTBOX_H
#define MOWBITE_NET_OUTBOX_H

#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_net/http.h"
#include "mowbite_net/notifier.h"
#include "mowbite_net/notify_config.h"

namespace mowbite_net {

constexpr size_t kOutboxSize = 20;
constexpr int kTries = 3;
// Wait before the next try of a push that reached no target (s), times the tries so far.
constexpr double kRetryAfter = 30.0;

// The ntfy request of a push: JSON to the server with the token as Bearer; none without a topic.
std::optional<HttpRequest> NtfyRequest(const Push& push, const NotifyConfig& config);
// The request to one phone: the JSON MowBite's app reads; t in unix s.
HttpRequest PhoneRequest(const Push& push, const NotifyConfig& config, const std::string& address, double t);

// One SMS for the host on mowbite/host/sms; it keeps the last gates (cooldown per number and kind, a day's limit).
struct Sms {
  std::string number;
  std::string kind;
  std::string text;
  bool owner = false;
  // Of an alarm, which the host adds for an owner only.
  std::optional<std::pair<double, double>> position;
};

// s between the SMS of an alarm that stays taken, to the owners.
constexpr double kAlarmRepeatS = 300.0;

// The event key a push or SMS of this kind belongs to: maintenance_<part> to maintenance, alarm_taken and
// alarm_clear (SmsKind) to alarm.
std::string EventOf(const std::string& kind);
// lat, lon (deg) of the mower during an alarm.
using Position = std::optional<std::pair<double, double>>;

// The SMS of pushes: to each number whose events hold the event of a push, in its quiet time (quiet says whether it
// holds now) only for an urgent event; moved and taken of an alarm carry position.
std::vector<Sms> SmsOf(const std::vector<Push>& pushes, const NotifyConfig& config,
                       const std::function<bool(const SmsTarget&)>& quiet, const Position& position = std::nullopt);
// The kind of an SMS at the host, whose cooldown goes by number and kind: taken (again) and the clear of an alarm are
// kinds of their own, so the cooldown of moved holds back neither.
std::string SmsKind(const Push& push);
// The SMS of an alarm that stays taken: to each owner whose events hold alarm, in the quiet time too.
std::vector<Sms> AlarmRepeat(const NotifyConfig& config, const std::string& text, const Position& position);
// The payload of mowbite/host/sms; the position only for an owner.
std::string SmsPayload(const Sms& sms);

struct Delivery {
  bool sent = false;                // at least one target took it
  bool targets = false;             // there was a target at all
  bool again = false;               // worth another try: no target took it, one did not answer or was busy
  bool stopped = false;             // the stop came between two targets: not sent, not tried again
  std::vector<std::string> gone;    // phone addresses that answered 404 or 410
};

// To the topic and every phone of config, or to only (one phone, as notify.test may ask); stop is asked before each
// target after the first.
Delivery Deliver(Http& http, const Push& push, const NotifyConfig& config, double t,
                 const std::optional<std::string>& only = std::nullopt, const std::function<bool()>& stop = {});

// Pushes waiting to go out, each with the settings of when it came; the oldest goes when it is full.
class Outbox {
 public:
  struct Item {
    Push push;
    NotifyConfig config;
    double t = 0;     // wall when it came
    int tries = 0;
    double next = 0;  // mono of the next try
  };
  void Add(const Push& push, const NotifyConfig& config, double t, double mono);
  // Whether an item is due at mono.
  bool Due(double mono) const;
  // The mono of the next try, none while empty.
  std::optional<double> NextDue() const;
  // The first item due at mono, taken out.
  std::optional<Item> Take(double mono);
  // After a try that wants another: back in, unless it had kTries.
  void Again(Item item, double mono);
  bool Empty() const { return items_.empty(); }
  // Pushes given up: no room or kTries without success.
  uint64_t dropped() const { return dropped_; }

 private:
  std::deque<Item> items_;
  uint64_t dropped_ = 0;
};

}  // namespace mowbite_net

#endif  // MOWBITE_NET_OUTBOX_H
