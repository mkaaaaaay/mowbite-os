#ifndef MOWBITE_NET_NOTIFY_CONFIG_H
#define MOWBITE_NET_NOTIFY_CONFIG_H

#include <cstdint>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace mowbite_net {

using json = nlohmann::ordered_json;

constexpr char kDefaultServer[] = "https://ntfy.sh";
// The name of the ntfy topic and of the chat of Telegram among the targets; a phone goes by its address.
constexpr const char* kTopicTarget = "ntfy";
constexpr const char* kTelegramTarget = "telegram";

// A number of notify.sms_add: its events, a quiet time in minutes of the local day (none: never quiet) and owner, who
// gets the position of an alarm. The host sends the SMS; the number goes into no log line.
struct SmsTarget {
  std::string number;
  std::string name;
  std::vector<std::string> events;
  std::optional<std::pair<int, int>> quiet;  // from, to
  bool owner = false;
  bool operator==(const SmsTarget& other) const {
    return number == other.number && name == other.name && events == other.events && quiet == other.quiet &&
           owner == other.owner;
  }
};

constexpr char kTelegramServer[] = "https://api.telegram.org";

// The bot of notify.telegram_begin and the chat it writes to; each empty until it is known.
struct TelegramChat {
  std::string token;
  std::string bot;
  std::string chat;  // its id at Telegram
  std::string name;
  // Another one only in tests, never in the file.
  std::string server = kTelegramServer;
  bool Linked() const { return !token.empty() && !chat.empty(); }
  bool operator==(const TelegramChat& o) const {
    return token == o.token && bot == o.bot && chat == o.chat && name == o.name;
  }
};

// notify.json: where the pushes go and which. Each token leaves the file only towards its server, the keys not
// at all.
struct NotifyConfig {
  bool enabled = true;
  std::string server = kDefaultServer;
  std::string topic;
  std::string token;
  std::string lang = "en";
  std::string name;
  std::string url;
  std::vector<std::string> events;
  int remind = 30;           // min, 0 none
  int emergency_wait = 10;   // s
  std::vector<std::string> pushes;
  // The keys (base64) of those of pushes that get the reports of an alarm, and the topic their pictures go to.
  std::map<std::string, std::string> keys;
  std::string drop;
  TelegramChat telegram;
  std::vector<SmsTarget> sms;
  bool stored = false;       // saved by notify.set once, or a chat of Telegram linked
  bool operator==(const NotifyConfig& other) const;
  bool operator!=(const NotifyConfig& other) const { return !(*this == other); }
};

// The events picked in the catalog until notify.set picks others.
std::vector<std::string> DefaultEvents();
// Every event key of the catalog; notify.json keeps them as offered, so an event that comes later starts picked.
std::vector<std::string> AllEvents();
NotifyConfig DefaultConfig();

// From notify.json; the default for a missing or broken file (error says why it is broken).
NotifyConfig ConfigFromJson(const json& file, std::string* error);
// The text of notify.json, token included.
json ConfigToJson(const NotifyConfig& config);

struct Rejection {
  std::string field;
  std::string reason;  // type, range, format, unknown, missing, duplicate
  std::string message;
};
Rejection Bad(std::string field, std::string reason, std::string message);
// params an object of these keys only; null passes where none_ok.
std::optional<Rejection> CheckKeys(const json& params, const std::set<std::string>& keys, bool none_ok);

// The answer of notify.get: everything but the tokens, has_token instead, and of the keys only whose there are; until:
// of the link of Telegram in unix s, null without one; snooze in unix s.
json ConfigAnswer(const NotifyConfig& config, int64_t snooze, const json& until = nullptr);
// notify.set: the keys of params on top of config, all or nothing. token: a text is the new one, empty drops it;
// without token, a server of another scheme, host or port drops it.
std::optional<Rejection> ApplySet(const json& params, NotifyConfig* config);
// A phone and its key.
void DropPush(const std::string& address, NotifyConfig* config);
// notify.push_add and notify.push_remove; the address of params checked.
std::optional<Rejection> AddPush(const json& params, NotifyConfig* config);
std::optional<Rejection> RemovePush(const json& params, NotifyConfig* config);
// notify.telegram_begin: the token of params or the stored one. notify.telegram_remove.
std::optional<Rejection> CheckTelegram(const json& params, const NotifyConfig& config, std::string* token);
std::optional<Rejection> RemoveTelegram(const json& params, NotifyConfig* config);
// notify.sms_add: a number already there is replaced in its place; refused past kNotifyMaxSms. notify.sms_remove.
std::optional<Rejection> AddSms(const json& params, NotifyConfig* config);
std::optional<Rejection> RemoveSms(const json& params, NotifyConfig* config);
// A number of the SMS as it may go into a log line: the last three digits.
std::string NumberTail(const std::string& number);
// notify.snooze: seconds from 0 to 86400.
std::optional<Rejection> CheckSnooze(const json& params, int64_t* seconds);
// notify.test: channel push (without) with an address of pushes or none for all, channel sms with a number of sms or
// none for all, or channel telegram.
struct TestTarget {
  bool sms = false;
  std::optional<std::string> only;  // an address, a number or kTelegramTarget
};
std::optional<Rejection> CheckTest(const json& params, const NotifyConfig& config, TestTarget* target);
// notify.log: limit 1 to 50, 50 without.
std::optional<Rejection> CheckLog(const json& params, size_t* limit);

}  // namespace mowbite_net

#endif  // MOWBITE_NET_NOTIFY_CONFIG_H
