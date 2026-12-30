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
// Tries of a push that is no problem; one of a problem is tried for kProblemKeepS, through an outage of the net.
constexpr int kTries = 3;
constexpr double kProblemKeepS = 6 * 3600.0;
// Wait before the next try of a target that did not answer (s), times the tries so far, at most kRetryMaxS.
constexpr double kRetryAfter = 30.0;
constexpr double kRetryMaxS = 300.0;
// The name of the ntfy topic among the targets; a phone goes by its address.
constexpr const char* kTopicTarget = "ntfy";

// The ntfy request of a push: JSON to the server with the token as Bearer; none without a topic.
std::optional<HttpRequest> NtfyRequest(const Push& push, const NotifyConfig& config);
// The request to one phone: the JSON MowBite's app reads; t in unix s.
HttpRequest PhoneRequest(const Push& push, const NotifyConfig& config, const std::string& address, double t);

// One SMS for the host on mowbite/host/sms; it keeps the last gates (cooldown per number, kind and phase, a day's
// limit).
struct Sms {
  std::string number;
  std::string kind;
  // As the push has it: new, again or clear of a problem, empty for one that comes once.
  std::string phase;
  std::string text;
  bool owner = false;
  // Of an alarm, which the host adds for an owner only.
  std::optional<std::pair<double, double>> position;
  // Of its entry in notify.log; the event SMS of the host carries it.
  std::string id = {};
};

// s between the SMS of an alarm that stays taken, to the owners.
constexpr double kAlarmRepeatS = 300.0;

// The event key a push of this kind belongs to: maintenance_<part> to maintenance.
std::string EventOf(const std::string& kind);
// lat, lon (deg) of the mower during an alarm.
using Position = std::optional<std::pair<double, double>>;

// The SMS of pushes: to each number whose events hold the event of a push, in its quiet time (quiet says whether it
// holds now) only for an urgent event; moved and taken of an alarm carry position.
std::vector<Sms> SmsOf(const std::vector<Push>& pushes, const NotifyConfig& config,
                       const std::function<bool(const SmsTarget&)>& quiet, const Position& position = std::nullopt);
// The SMS of an alarm that stays taken: to each owner whose events hold alarm, in the quiet time too.
std::vector<Sms> AlarmRepeat(const NotifyConfig& config, const std::string& text, const Position& position);
// The payload of mowbite/host/sms; the position only for an owner.
std::string SmsPayload(const Sms& sms);
// The entry of an SMS handed to the host at t (unix s), and what an event SMS makes of it: false without its entry.
json SmsLogEntry(const Sms& sms, int64_t t);
bool NoteSmsResult(const json& event, std::deque<json>* log);

struct Delivery {
  bool sent = false;                // at least one target took it
  bool targets = false;             // there was a target at all
  bool again = false;               // worth another try: a target did not answer or was busy
  bool stopped = false;             // the stop came between two targets: not sent, not tried again
  std::vector<std::string> gone;    // phone addresses that answered 404 or 410
  std::vector<std::string> retry;   // the targets to try again (kTopicTarget or an address)
};

// To the topic and every phone of config, or to only (one phone, as notify.test may ask), or to the targets of `to`
// when it names any; stop is asked before each target after the first.
Delivery Deliver(Http& http, const Push& push, const NotifyConfig& config, double t,
                 const std::optional<std::string>& only = std::nullopt, const std::function<bool()>& stop = {},
                 const std::vector<std::string>& to = {});

// Pushes waiting to go out, each with the settings of when it came; the oldest goes when it is full.
class Outbox {
 public:
  struct Item {
    Push push;
    NotifyConfig config;
    double t = 0;     // wall when it came
    int tries = 0;
    double next = 0;  // mono of the next try
    double since = 0;              // mono when it came
    uint64_t seq = 0;              // the order it came in
    std::vector<std::string> to;   // the targets still to reach, all when empty
  };
  void Add(const Push& push, const NotifyConfig& config, double t, double mono);
  // Whether Take gives one at mono.
  bool Due(double mono) const;
  // The mono of the next try, none while empty.
  std::optional<double> NextDue() const;
  // The first item due at mono, taken out. Each target gets those of one kind in the order they came: where an older
  // one still waits for some of its targets, it goes to the others alone and stays for these.
  std::optional<Item> Take(double mono);
  // After a try that wants another, to the targets of delivery.retry: back in, unless its time is up.
  void Again(Item item, double mono);
  bool Empty() const { return items_.empty(); }
  // Pushes given up: no room or the tries without success.
  uint64_t dropped() const { return dropped_; }

 private:
  // Whom an item goes to: its own targets, else all of its settings.
  static std::vector<std::string> TargetsOf(const Item& item);
  // Those no older item of the same kind waits for.
  std::vector<std::string> FreeTargets(const Item& item) const;
  // An older one waits for each of its targets.
  bool Held(const Item& item) const;

  std::deque<Item> items_;
  uint64_t dropped_ = 0;
  uint64_t seq_ = 0;
};

}  // namespace mowbite_net

#endif  // MOWBITE_NET_OUTBOX_H
