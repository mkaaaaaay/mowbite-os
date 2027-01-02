#include "mowbite_net/notify_config.h"

#include <algorithm>
#include <cctype>
#include <regex>
#include <set>

#include "mowbite_api/catalog.h"
#include "mowbite_net/http.h"
#include "mowbite_net/seal.h"
#include "mowbite_time/tz.h"

namespace mowbite_net {

namespace {

constexpr size_t kMaxToken = 200;
constexpr size_t kMaxAddress = 1000;
constexpr size_t kMaxChatName = 64;
// Random bytes of the topic for the pictures: nobody finds it, and only sealed pictures are there.
constexpr size_t kDropBytes = 24;

const std::regex& WebAddress() {
  static const std::regex re("^https?://[A-Za-z0-9.:/_-]{1,200}$");
  return re;
}

// Characters, counted as UTF-8 code points.
size_t Length(const std::string& text) {
  return static_cast<size_t>(std::count_if(text.begin(), text.end(), [](char c) { return (c & 0xC0) != 0x80; }));
}

bool Printable(const std::string& text) {
  return std::none_of(text.begin(), text.end(),
                      [](char c) { return static_cast<unsigned char>(c) < 0x20 || c == 0x7f; });
}

std::string StripSlashes(std::string text) {
  while (!text.empty() && text.back() == '/') text.pop_back();
  return text;
}

// Scheme, host and port of a server that passed WebAddress, the port filled in.
std::string Origin(const std::string& server) {
  const size_t start = server.find("://") + 3;
  const std::string scheme = server.substr(0, start - 3);
  std::string authority = server.substr(start, server.find('/', start) - start);
  std::transform(authority.begin(), authority.end(), authority.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  const size_t colon = authority.find(':');
  if (colon == std::string::npos || colon + 1 == authority.size()) {
    authority = authority.substr(0, colon) + (scheme == "https" ? ":443" : ":80");
  }
  return scheme + "://" + authority;
}

std::optional<Rejection> CheckWhole(const json& params, const char* key, int64_t min, int64_t max, int64_t* out) {
  const json& value = params[key];
  if (!value.is_number_integer()) return Bad(key, "type", "a whole number");
  const int64_t n = value.get<int64_t>();
  if (n < min || n > max) {
    return Bad(key, "range", "from " + std::to_string(min) + " to " + std::to_string(max));
  }
  *out = n;
  return std::nullopt;
}

std::optional<Rejection> Address(const json& params, std::string* address) {
  if (!params.contains("address")) return Bad("address", "missing", "a UnifiedPush address");
  if (!params["address"].is_string()) return Bad("address", "type", "a UnifiedPush address");
  const std::string text = params["address"].get<std::string>();
  static const std::regex re("^https?://[^\\s\"\\\\]+$");
  if (text.size() > kMaxAddress || !std::regex_match(text, re)) return Bad("address", "format", "an http(s) URL");
  if (OnTheMower(HostOf(text))) return Bad("address", "range", "an address outside the mower");
  *address = text;
  return std::nullopt;
}

// As BotFather gives it; it goes into an address, so nothing else may be in it.
bool IsBotToken(const std::string& text) {
  static const std::regex re("^[0-9]{3,20}:[A-Za-z0-9_-]{20,100}$");
  return std::regex_match(text, re);
}

// telegram of notify.json; false and nothing taken when it is none.
bool TelegramFromJson(const json& file, TelegramChat* telegram) {
  TelegramChat read = *telegram;
  for (const auto& [key, text] : {std::pair{"token", &read.token}, std::pair{"bot", &read.bot},
                                  std::pair{"chat", &read.chat}, std::pair{"name", &read.name}}) {
    if (!file.is_object() || !file.contains(key) || !file[key].is_string()) return false;
    *text = file[key].get<std::string>();
  }
  static const std::regex name("^[A-Za-z0-9_]{1,64}$"), id("^(-?[0-9]{1,20})?$");
  if (!IsBotToken(read.token) || !std::regex_match(read.bot, name) || !std::regex_match(read.chat, id) ||
      read.name.size() > kMaxChatName) {
    return false;
  }
  *telegram = read;
  return true;
}

// A list of event keys of the catalog, each once.
std::optional<Rejection> Events(const json& value, std::vector<std::string>* out, const char* field = "events") {
  if (!value.is_array()) return Bad(field, "type", "a list of event keys");
  const auto& known = mowbite_api::NotifyEvents();
  std::vector<std::string> events;
  for (const json& event : value) {
    if (!event.is_string()) return Bad(field, "type", "a list of event keys");
    const std::string name = event.get<std::string>();
    if (std::none_of(known.begin(), known.end(), [&](const auto& e) { return e.key == name; })) {
      return Bad(field, "unknown", "no event " + name);
    }
    if (std::find(events.begin(), events.end(), name) != events.end()) {
      return Bad(field, "duplicate", name + " twice");
    }
    events.push_back(name);
  }
  *out = events;
  return std::nullopt;
}

// events as notify.set gives them: an offered event is picked when listed, the others keep their choice in before;
// without offered the events from before api 94 (since 0) count as offered. In the order of the catalog.
std::optional<Rejection> PickedEvents(const json& params, const std::vector<std::string>& before,
                                      std::vector<std::string>* out) {
  std::vector<std::string> sent;
  if (auto bad = Events(params["events"], &sent)) return bad;
  std::vector<std::string> offered;
  if (params.contains("offered")) {
    if (auto bad = Events(params["offered"], &offered, "offered")) return bad;
  } else {
    for (const auto& event : mowbite_api::NotifyEvents()) {
      if (event.since == 0) offered.push_back(event.key);
    }
  }
  const auto has = [](const std::vector<std::string>& list, const std::string& key) {
    return std::find(list.begin(), list.end(), key) != list.end();
  };
  out->clear();
  for (const auto& event : mowbite_api::NotifyEvents()) {
    const bool shown = has(offered, event.key) || has(sent, event.key);
    if (shown ? has(sent, event.key) : has(before, event.key)) out->push_back(event.key);
  }
  return std::nullopt;
}

std::optional<Rejection> Number(const json& params, std::string* number) {
  if (!params.contains("number")) return Bad("number", "missing", "a phone number");
  static const std::regex re(mowbite_api::kSmsNumberPattern);
  if (!params["number"].is_string() || !std::regex_match(params["number"].get<std::string>(), re)) {
    return Bad("number", "format", "+ and the country code, 7 to 15 digits");
  }
  *number = params["number"].get<std::string>();
  return std::nullopt;
}

json SmsToJson(const SmsTarget& target) {
  json quiet = nullptr;
  if (target.quiet) {
    quiet = {{"from", mowbite_time::FormatClockTime(target.quiet->first)},
             {"to", mowbite_time::FormatClockTime(target.quiet->second)}};
  }
  return {{"number", target.number}, {"name", target.name}, {"events", target.events}, {"quiet", quiet},
          {"owner", target.owner}};
}

json SmsList(const NotifyConfig& config) {
  json list = json::array();
  for (const SmsTarget& target : config.sms) list.push_back(SmsToJson(target));
  return list;
}

std::vector<std::string> Strings(const json& value) {
  std::vector<std::string> out;
  if (!value.is_array()) return out;
  for (const json& item : value) {
    if (item.is_string()) out.push_back(item.get<std::string>());
  }
  return out;
}

}  // namespace

Rejection Bad(std::string field, std::string reason, std::string message) {
  return {std::move(field), std::move(reason), std::move(message)};
}

std::optional<Rejection> CheckKeys(const json& params, const std::set<std::string>& keys, bool none_ok) {
  if (params.is_null() && none_ok) return std::nullopt;
  if (!params.is_object()) return Bad("params", "type", "an object");
  for (const auto& item : params.items()) {
    if (keys.count(item.key()) == 0) return Bad(item.key(), "unknown", "not a key of this method");
  }
  return std::nullopt;
}

bool NotifyConfig::operator==(const NotifyConfig& o) const {
  return enabled == o.enabled && server == o.server && topic == o.topic && token == o.token && lang == o.lang &&
         name == o.name && url == o.url && events == o.events && remind == o.remind &&
         emergency_wait == o.emergency_wait && pushes == o.pushes && keys == o.keys && drop == o.drop &&
         telegram == o.telegram && sms == o.sms && stored == o.stored;
}

std::vector<std::string> AllEvents() {
  std::vector<std::string> events;
  for (const auto& event : mowbite_api::NotifyEvents()) events.push_back(event.key);
  return events;
}

std::vector<std::string> DefaultEvents() {
  std::vector<std::string> events;
  for (const auto& event : mowbite_api::NotifyEvents()) {
    if (event.picked) events.push_back(event.key);
  }
  return events;
}

NotifyConfig DefaultConfig() {
  NotifyConfig config;
  config.events = DefaultEvents();
  return config;
}

NotifyConfig ConfigFromJson(const json& file, std::string* error) {
  NotifyConfig config = DefaultConfig();
  if (file.is_null()) return config;
  if (!file.is_object() || !file.contains("schema") || file["schema"] != 1) {
    *error = "not a notify file of schema 1";
    return config;
  }
  // Read back through the checks of notify.set, so a hand-edited file cannot hold what notify.set refuses.
  json params = file;
  params.erase("schema");
  params.erase("stored");
  const json pushes = params.contains("pushes") ? params["pushes"] : json::array();
  params.erase("pushes");
  const json keys = params.value("keys", json());
  params.erase("keys");
  const json drop = params.value("drop", json());
  params.erase("drop");
  const json telegram = params.value("telegram", json());
  params.erase("telegram");
  const json sms = params.contains("sms") ? params["sms"] : json::array();
  params.erase("sms");
  const auto known = [](const json& list) {
    json out = json::array();
    for (const json& key : list.is_array() ? list : json::array()) {
      for (const auto& event : mowbite_api::NotifyEvents()) {
        if (key == event.key) out.push_back(key);
      }
    }
    return out;
  };
  if (const std::optional<Rejection> bad = ApplySet(params, &config)) {
    // Field by field: what this version refuses (a value out of range, an event of a newer version) keeps its
    // default, topic, token and the targets stay.
    *error = bad->field + ": " + bad->message;
    for (const auto& item : params.items()) {
      if (item.key() == "offered") continue;
      json one = {{item.key(), item.value()}};
      if (item.key() == "events") {
        one["events"] = known(item.value());
        if (params.contains("offered")) one["offered"] = known(params["offered"]);
      }
      ApplySet(one, &config);
    }
  }
  for (const std::string& address : Strings(pushes)) {
    if (AddPush({{"address", address}}, &config)) *error = "a push address is not an http(s) URL";
    if (!keys.is_object() || !keys.contains(address)) continue;
    if (AddPush({{"address", address}, {"key", keys[address]}}, &config)) *error = "the key of a push address";
  }
  for (const json& target : sms.is_array() ? sms : json::array()) {
    // Like above: the number stays without what this version refuses.
    json kept = json::object();
    for (const char* field : {"number", "name", "events", "quiet", "owner"}) {
      if (target.is_object() && target.contains(field)) kept[field] = target[field];
    }
    kept["events"] = known(kept.value("events", json()));
    if (kept != target) *error = "an SMS number: not all of it is known";
    while (auto bad = AddSms(kept, &config)) {
      *error = "an SMS number: " + bad->field + ": " + bad->message;
      const std::string field = bad->field.substr(0, bad->field.find('.'));
      if (field == "number" || kept.erase(field) == 0) break;
    }
  }
  static const std::regex topic(mowbite_api::kNotifyTopicPattern);
  if (drop.is_string() && std::regex_match(drop.get<std::string>(), topic)) config.drop = drop.get<std::string>();
  if (!telegram.is_null() && !TelegramFromJson(telegram, &config.telegram)) *error = "telegram";
  config.stored = file.contains("stored") && file["stored"].is_boolean() && file["stored"].get<bool>();
  return config;
}

json ConfigToJson(const NotifyConfig& c) {
  return {{"schema", 1},       {"enabled", c.enabled}, {"server", c.server}, {"topic", c.topic},
          {"token", c.token},  {"lang", c.lang},       {"name", c.name},     {"url", c.url},
          {"events", c.events}, {"offered", AllEvents()}, {"remind", c.remind},
          {"emergency_wait", c.emergency_wait}, {"pushes", c.pushes}, {"keys", c.keys}, {"drop", c.drop},
          {"telegram", c.telegram.token.empty() ? json()
                                                : json{{"token", c.telegram.token}, {"bot", c.telegram.bot},
                                                       {"chat", c.telegram.chat}, {"name", c.telegram.name}}},
          {"sms", SmsList(c)}, {"stored", c.stored}};
}

json ConfigAnswer(const NotifyConfig& c, int64_t snooze, const json& until) {
  json sealed = json::array();
  for (const std::string& address : c.pushes) {
    if (c.keys.count(address) > 0) sealed.push_back(address);
  }
  json telegram;
  if (!c.telegram.token.empty()) {
    telegram = {{"bot", c.telegram.bot}, {"chat", nullptr}, {"until", until}};
    if (c.telegram.Linked()) telegram["chat"] = c.telegram.name;
  }
  return {{"schema", 1},
          {"enabled", c.enabled},
          {"server", c.server},
          {"topic", c.topic},
          {"lang", c.lang},
          {"name", c.name},
          {"url", c.url},
          {"events", c.events},
          {"remind", c.remind},
          {"emergency_wait", c.emergency_wait},
          {"has_token", !c.token.empty()},
          {"pushes", c.pushes},
          {"sealed", sealed},
          {"telegram", telegram},
          {"sms", SmsList(c)},
          {"snooze", snooze},
          {"stored", c.stored}};
}

std::optional<Rejection> ApplySet(const json& params, NotifyConfig* config) {
  if (auto bad = CheckKeys(params, {"enabled", "server", "topic", "token", "lang", "name", "url", "events", "offered",
                                    "remind", "emergency_wait"},
                           false)) {
    return bad;
  }
  if (params.contains("offered") && !params.contains("events")) return Bad("offered", "missing", "only with events");
  NotifyConfig next = *config;
  for (const auto& item : params.items()) {
    const std::string& key = item.key();
    const json& value = item.value();
    if (key == "enabled") {
      if (!value.is_boolean()) return Bad(key, "type", "true or false");
      next.enabled = value.get<bool>();
    } else if (key == "remind" || key == "emergency_wait") {
      int64_t n = 0;
      const bool remind = key == "remind";
      const int64_t max = remind ? mowbite_api::kNotifyMaxRemind : mowbite_api::kNotifyMaxEmergencyWait;
      if (auto bad = CheckWhole(params, key.c_str(), 0, max, &n)) return bad;
      (remind ? next.remind : next.emergency_wait) = static_cast<int>(n);
    } else if (key == "events") {
      if (auto bad = PickedEvents(params, config->events, &next.events)) return bad;
    } else if (key == "offered") {
      continue;
    } else {
      if (!value.is_string()) return Bad(key, "type", "a text");
      const std::string text = value.get<std::string>();
      if (!Printable(text)) return Bad(key, "format", "no control characters");
      if (key == "server") {
        const std::string server = StripSlashes(text);
        if (!std::regex_match(server, WebAddress())) return Bad(key, "format", "http(s)://host[:port][/path]");
        if (OnTheMower(HostOf(server))) return Bad(key, "range", "an address outside the mower");
        next.server = server;
      } else if (key == "url") {
        const std::string url = StripSlashes(text);
        if (!url.empty() && !std::regex_match(url, WebAddress())) return Bad(key, "format", "an http(s) address");
        next.url = url;
      } else if (key == "topic") {
        static const std::regex re(mowbite_api::kNotifyTopicPattern);
        if (!std::regex_match(text, re)) return Bad(key, "format", "letters, digits, - and _, at most 64");
        next.topic = text;
      } else if (key == "token") {
        if (text.size() > kMaxToken || text.find(' ') != std::string::npos) {
          return Bad(key, "format", "at most 200 characters, no space");
        }
        next.token = text;
      } else if (key == "lang") {
        if (text != "de" && text != "en") return Bad(key, "range", "de or en");
        next.lang = text;
      } else {
        if (Length(text) > mowbite_api::kNotifyMaxName) {
          return Bad(key, "range", "at most " + std::to_string(mowbite_api::kNotifyMaxName) + " characters");
        }
        next.name = text;
      }
    }
  }
  // A token only goes to the server it was given for.
  if (!params.contains("token") && Origin(next.server) != Origin(config->server)) next.token.clear();
  next.stored = true;
  *config = next;
  return std::nullopt;
}

std::optional<Rejection> AddPush(const json& params, NotifyConfig* config) {
  if (auto bad = CheckKeys(params, {"address", "key"}, false)) return bad;
  std::string address;
  if (auto bad = Address(params, &address)) return bad;
  std::string key;
  if (params.contains("key")) {
    if (!params["key"].is_string()) return Bad("key", "type", "32 bytes in base64");
    key = params["key"].get<std::string>();
    const auto bytes = FromBase64(key);
    if (!bytes || bytes->size() != kKeyBytes) return Bad("key", "format", "32 bytes in base64");
  }
  auto& pushes = config->pushes;
  if (std::find(pushes.begin(), pushes.end(), address) == pushes.end()) {
    if (pushes.size() >= static_cast<size_t>(mowbite_api::kNotifyMaxPushes)) {
      DropPush(std::string(pushes.front()), config);
    }
    pushes.push_back(address);
  }
  if (!key.empty()) {
    config->keys[address] = key;
    if (config->drop.empty()) config->drop = RandomName(kDropBytes);
  }
  return std::nullopt;
}

void DropPush(const std::string& address, NotifyConfig* config) {
  config->keys.erase(address);
  config->pushes.erase(std::remove(config->pushes.begin(), config->pushes.end(), address), config->pushes.end());
}

std::optional<Rejection> RemovePush(const json& params, NotifyConfig* config) {
  if (auto bad = CheckKeys(params, {"address"}, false)) return bad;
  if (!params.contains("address")) return Bad("address", "missing", "an address of pushes");
  if (!params["address"].is_string()) return Bad("address", "type", "an address of pushes");
  DropPush(params["address"].get<std::string>(), config);
  return std::nullopt;
}

std::optional<Rejection> CheckSnooze(const json& params, int64_t* seconds) {
  if (auto bad = CheckKeys(params, {"seconds"}, false)) return bad;
  if (!params.contains("seconds")) return Bad("seconds", "missing", "seconds from 0 to 86400");
  return CheckWhole(params, "seconds", 0, mowbite_api::kNotifyMaxSnooze, seconds);
}

std::optional<Rejection> AddSms(const json& params, NotifyConfig* config) {
  if (auto bad = CheckKeys(params, {"number", "name", "events", "quiet", "owner"}, false)) return bad;
  SmsTarget target;
  if (auto bad = Number(params, &target.number)) return bad;
  if (!params.contains("events")) return Bad("events", "missing", "a list of event keys");
  if (auto bad = Events(params["events"], &target.events)) return bad;
  if (params.contains("name")) {
    const json& name = params["name"];
    if (!name.is_string() || !Printable(name.get<std::string>())) return Bad("name", "type", "a text");
    if (Length(name.get<std::string>()) > mowbite_api::kNotifyMaxName) {
      return Bad("name", "range", "at most " + std::to_string(mowbite_api::kNotifyMaxName) + " characters");
    }
    target.name = name.get<std::string>();
  }
  if (params.contains("quiet") && !params["quiet"].is_null()) {
    const json& quiet = params["quiet"];
    if (auto bad = CheckKeys(quiet, {"from", "to"}, false)) {
      return Bad("quiet." + bad->field, bad->reason, bad->message);
    }
    std::optional<int> from, to;
    for (const auto& [field, minutes] : {std::pair{"from", &from}, std::pair{"to", &to}}) {
      const auto it = quiet.find(field);
      if (it != quiet.end() && it->is_string()) *minutes = mowbite_time::ParseClockTime(it->get<std::string>());
      if (!*minutes) return Bad(std::string("quiet.") + field, it == quiet.end() ? "missing" : "format", "HH:MM");
    }
    if (*from == *to) return Bad("quiet.to", "same", "not the same as from");
    target.quiet = std::pair{*from, *to};
  }
  if (params.contains("owner")) {
    if (!params["owner"].is_boolean()) return Bad("owner", "type", "true or false");
    target.owner = params["owner"].get<bool>();
  }
  auto& sms = config->sms;
  const auto same = std::find_if(sms.begin(), sms.end(), [&](const SmsTarget& t) { return t.number == target.number; });
  if (same != sms.end()) {
    *same = target;
  } else if (sms.size() >= static_cast<size_t>(mowbite_api::kNotifyMaxSms)) {
    return Bad("number", "range", "at most " + std::to_string(mowbite_api::kNotifyMaxSms) + " numbers");
  } else {
    sms.push_back(target);
  }
  return std::nullopt;
}

std::optional<Rejection> CheckTelegram(const json& params, const NotifyConfig& config, std::string* token) {
  if (auto bad = CheckKeys(params, {"token"}, true)) return bad;
  *token = config.telegram.token;
  if (params.is_object() && params.contains("token")) {
    if (!params["token"].is_string()) return Bad("token", "type", "the token BotFather gave");
    *token = params["token"].get<std::string>();
    if (!IsBotToken(*token)) return Bad("token", "format", "the token BotFather gave");
  }
  if (token->empty()) return Bad("token", "missing", "the token BotFather gave");
  return std::nullopt;
}

std::optional<Rejection> RemoveTelegram(const json& params, NotifyConfig* config) {
  if (auto bad = CheckKeys(params, {}, true)) return bad;
  const std::string server = config->telegram.server;
  config->telegram = {};
  config->telegram.server = server;
  return std::nullopt;
}

std::optional<Rejection> RemoveSms(const json& params, NotifyConfig* config) {
  if (auto bad = CheckKeys(params, {"number"}, false)) return bad;
  if (!params.contains("number")) return Bad("number", "missing", "a number of sms");
  if (!params["number"].is_string()) return Bad("number", "type", "a number of sms");
  const std::string number = params["number"].get<std::string>();
  auto& sms = config->sms;
  sms.erase(std::remove_if(sms.begin(), sms.end(), [&](const SmsTarget& t) { return t.number == number; }), sms.end());
  return std::nullopt;
}

std::string NumberTail(const std::string& number) {
  return "***" + number.substr(number.size() > 3 ? number.size() - 3 : 0);
}

std::optional<Rejection> CheckTest(const json& params, const NotifyConfig& config, TestTarget* target) {
  *target = TestTarget();
  if (auto bad = CheckKeys(params, {"channel", "address", "number"}, true)) return bad;
  if (params.is_null()) return std::nullopt;
  if (params.contains("channel")) {
    const json& channel = params["channel"];
    if (channel != "push" && channel != "sms" && channel != kTelegramTarget) {
      return Bad("channel", "range", "push, sms or telegram");
    }
    target->sms = channel == "sms";
    if (channel == kTelegramTarget) {
      for (const char* key : {"address", "number"}) {
        if (params.contains(key)) return Bad(key, "unknown", "not a key of channel telegram");
      }
      target->only = kTelegramTarget;
      return std::nullopt;
    }
  }
  const char* key = target->sms ? "number" : "address";
  const char* other = target->sms ? "address" : "number";
  if (params.contains(other)) {
    return Bad(other, "unknown", std::string("not a key of channel ") + (target->sms ? "sms" : "push"));
  }
  if (!params.contains(key)) return std::nullopt;
  const std::string what = target->sms ? "a number of sms" : "an address of pushes";
  if (!params[key].is_string()) return Bad(key, "type", what);
  const std::string text = params[key].get<std::string>();
  const bool known = target->sms ? std::any_of(config.sms.begin(), config.sms.end(),
                                               [&](const SmsTarget& t) { return t.number == text; })
                                 : std::find(config.pushes.begin(), config.pushes.end(), text) != config.pushes.end();
  if (!known) return Bad(key, "unknown", "not " + what);
  target->only = text;
  return std::nullopt;
}

std::optional<Rejection> CheckLog(const json& params, size_t* limit) {
  *limit = mowbite_api::kNotifyMaxLog;
  if (auto bad = CheckKeys(params, {"limit"}, true)) return bad;
  if (params.is_null() || !params.contains("limit")) return std::nullopt;
  int64_t n = 0;
  if (auto bad = CheckWhole(params, "limit", 1, mowbite_api::kNotifyMaxLog, &n)) return bad;
  *limit = static_cast<size_t>(n);
  return std::nullopt;
}

}  // namespace mowbite_net
