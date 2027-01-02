#include "mowbite_bridge/bridge_core.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <utility>

#include "mowbite_api/catalog.h"
#include "mowbite_bridge/compat.h"
#include "mowbite_bridge/event_builder.h"
#include "mowbite_bridge/rpc_outcome.h"
#include "mowbite_bridge/text.h"

namespace mowbite_bridge {

namespace {

constexpr char kResponseTopic[] = "rpc/response";
constexpr char kRequestRefused[] = "REQUEST_REFUSED";
constexpr std::size_t kMaxTokenBytes = 64;
// Return codes of a failed connect of the Paho client: its own failure, the CONNACK refusals of the protocol.
constexpr int kClientFailure = -1;
constexpr int kRefusedProtocol311 = 1;
constexpr int kRefusedProtocol5 = 0x84;
constexpr char kEventsTopic[] = "events/json";
constexpr char kCatalogMethod[] = "system.api";
constexpr std::size_t kMaxDataDepth = 64;
// Well above what a mower with a modem lists, as one past the limit is answered as unknown. More, or longer names,
// would only bloat rpc.methods and METHODS_CHANGED.
constexpr std::size_t kMaxHostMethods = 64;
constexpr std::size_t kMaxMethodBytes = 64;
constexpr double kRareLinePeriodS = 60;
// s from the answer at rest to the emergency of that stop: one for the start (mowbite_safety), the rest for its way.
constexpr double kLateLatchS = 3;
// A stop is {"client": "<id>"} with an id of 64 bytes at most.
constexpr std::size_t kMaxStopBytes = 256;

}  // namespace

std::string BridgeStatusText(bool online) {
  return Json{{"online", online}}.dump();
}

namespace {

bool ValidToken(std::string_view token) {
  if (token.empty() || token.size() > kMaxTokenBytes) return false;
  return std::all_of(token.begin(), token.end(), [](char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '_' ||
           c == '-';
  });
}

// base/<token>.
bool ValidUnder(std::string_view topic, std::string_view base) {
  return topic.size() > base.size() && topic.substr(0, base.size()) == base && topic[base.size()] == '/' &&
         ValidToken(topic.substr(base.size() + 1));
}

// The catalog of the interface as JSON Schema, written once: almost 1 MB. system.info.api tells whether a client knows
// it already.
const std::string& CatalogText() {
  static const std::string text = Json{{"api", mowbite_api::kApi},
                                       {"api_break", mowbite_api::kApiBreak},
                                       {"json_schema", mowbite_api::Schema()}}
                                      .dump();
  return text;
}

}  // namespace

bool ValidResponseTopic(std::string_view topic) {
  return ValidUnder(topic, kResponseTopic);
}

std::optional<std::string> RemoteClient(std::string_view topic) {
  const std::string_view prefix = kRemotePrefix, suffix = "/request";
  if (topic.size() <= prefix.size() + suffix.size() || topic.substr(0, prefix.size()) != prefix ||
      topic.substr(topic.size() - suffix.size()) != suffix) {
    return std::nullopt;
  }
  const std::string_view client = topic.substr(prefix.size(), topic.size() - prefix.size() - suffix.size());
  return ValidToken(client) ? std::optional(std::string(client)) : std::nullopt;
}

std::optional<std::string> AppAccount(std::string_view topic) {
  const std::string_view prefix = kAppPrefix, suffix = "/request";
  // d- and ten letters of the ids of login.py.
  constexpr std::size_t kAccountBytes = 12;
  if (topic.size() != prefix.size() + kAccountBytes + suffix.size() || topic.substr(0, prefix.size()) != prefix ||
      topic.substr(prefix.size() + kAccountBytes) != suffix) {
    return std::nullopt;
  }
  const std::string_view account = topic.substr(prefix.size(), kAccountBytes);
  if (account.substr(0, 2) != "d-") return std::nullopt;
  const bool plain = std::all_of(account.begin() + 2, account.end(),
                                 [](char c) { return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9'); });
  if (!plain) return std::nullopt;
  return std::string(account);
}

std::optional<std::string> ReadStop(std::string_view payload) {
  if (payload.size() > kMaxStopBytes) return std::nullopt;
  const Json doc = Json::parse(payload, nullptr, false);
  if (!doc.is_object()) return std::nullopt;
  const auto client = doc.find("client");
  if (client == doc.end() || !client->is_string() || !ValidToken(client->get_ref<const std::string&>())) {
    return std::nullopt;
  }
  return client->get<std::string>();
}

MqttVersion::Failure MqttVersion::Classify(int return_code, bool broker_reachable) {
  if (return_code == kRefusedProtocol311 || return_code == kRefusedProtocol5) return Failure::kRefused;
  if (return_code == kClientFailure && broker_reachable) return Failure::kDropped;
  return Failure::kNetwork;
}

bool MqttVersion::OnFailure(Failure failure) {
  if (version_ != 5) return false;
  if (failure == Failure::kNetwork) {
    dropped_ = 0;
    return false;
  }
  if (failure == Failure::kDropped && ++dropped_ < 2) return false;
  version_ = 3;
  return true;
}

void MqttVersion::OnConnected() {
  dropped_ = 0;
}

BridgeCore::BridgeCore(BridgeConfig config)
    : config_(std::move(config)),
      marks_(config_.run),
      params_(config_.params_json),
      tag_(RandomId(8) + "/") {
  local_["rpc.ping"] = [this](const Json&) {
    out_.app_seen = true;
    return Json("pong");
  };
  local_["rpc.methods"] = [this](const Json&) { return Json(methods_.All()); };
  local_["rpc.app_methods"] = [this](const Json&) {
    return Json(app_rpc_ ? methods_.App() : std::vector<std::string>{});
  };
  local_["system.info"] = [this](const Json&) {
    return SystemInfo(config_.software_version, platform_, mqtt_version_, stop_release_, blade_height_,
                      config_.update_path, config_.openmower_names,
                      config_.data_rollback ? config_.data_rollback() : Json(), setup_wifi_gesture_, board_,
                      setting_notices_, map_frame_open_, standby_);
  };
  local_["sensors.list"] = [this](const Json& params) { return SensorList(sensors_, readings_, params); };
  local_["logs.recent"] = [this](const Json& params) { return warnings_.Recent(params); };
  for (const auto& [name, method] : local_) methods_.AddLocal(name);
  methods_.AddLocal(kCatalogMethod);
  told_methods_ = Offered();
  // The app's retained texts come first after a connect, in this order; sensors and map only once there are some.
  kept_order_ = {"capabilities/json", "version/json", "params/json",     "sensor_infos/json",
                 "actions/json",      "map/json",     kBridgeStatusTopic};
  Keep("capabilities/json", CapabilitiesText());
  Keep("version/json", VersionText(config_.software_version));
  if (config_.openmower_names) params_.Apply(BoardParams());
  Keep("params/json", params_.Text());
  Keep("actions/json", ShownActionsText(actions_, config_.openmower_names));
  Keep(kBridgeStatusTopic, BridgeStatusText(true));
}

// The status of the login first: the broker sends its retained message before it takes the next subscription, so no
// request comes before the bridge knows whether a password is set.
const std::vector<std::string>& BridgeCore::CommandTopics() {
  static const std::vector<std::string> topics = {kAuthStatusTopic, "action",         "teleop",        kRequestTopic,
                                                  kHostStatusTopic, kStopTopic,       kConfirmedTopic, kHostEventTopic,
                                                  kHostRouteTopic,  kHostCellularTopic, kAppRequestFilter,
                                                  kRemoteRequestFilter};
  return topics;
}

void BridgeCore::AddLocalMethod(const std::string& name, LocalMethod method) {
  local_[name] = std::move(method);
  methods_.AddLocal(name);
  // There from the start, no change to tell.
  const auto place = std::lower_bound(told_methods_.begin(), told_methods_.end(), name);
  if (place == told_methods_.end() || *place != name) told_methods_.insert(place, name);
}

void BridgeCore::SetEventSink(EventSink sink) {
  sink_ = std::move(sink);
}

template <typename F>
void BridgeCore::Guard(const char* where, F&& f) {
  try {
    f();
  } catch (const std::exception& e) {
    Log(kLogWarn, std::string("Bridge: ") + where + " failed: " + CleanUtf8(e.what()));
  } catch (...) {
    Log(kLogWarn, std::string("Bridge: ") + where + " failed");
  }
}

void BridgeCore::Start(double t) {
  Guard("start", [&] {
    const Json booted = BuildEvent("BOOTED", Json::object(), t);
    booted_ = booted.dump(-1, ' ', false, Json::error_handler_t::replace);
    if (sink_) sink_(booted);
  });
}

void BridgeCore::Stop(double t) {
  Guard("stop", [&] {
    const Json shutdown = BuildEvent("SHUTDOWN", Json::object(), t);
    Send(kEventsTopic, shutdown.dump(-1, ' ', false, Json::error_handler_t::replace), false);
    if (sink_) sink_(shutdown);
    Keep(kBridgeStatusTopic, BridgeStatusText(false));
  });
}

void BridgeCore::Connected(int mqtt_version) {
  connected_ = true;
  mqtt_version_ = mqtt_version;
  Log(kLogInfo, mqtt_version == 5 ? "MQTT connected" : "MQTT connected with 3.1.1");
  for (const auto& topic : kept_order_) {
    const auto text = kept_.find(topic);
    if (text != kept_.end()) out_.mqtt.push_back({topic, text->second, true, 1, std::nullopt});
  }
  for (const auto& topic : cleared_) out_.mqtt.push_back({topic, "", true, 1, std::nullopt});
  cleared_.clear();
  AppAccess();
  // BOOTED once per start, after the first connect.
  if (booted_) {
    out_.mqtt.push_back({kEventsTopic, *booted_, false, 0, std::nullopt});
    booted_.reset();
  }
}

void BridgeCore::ConnectionLost() {
  if (connected_) Log(kLogWarn, "MQTT connection lost");
  connected_ = false;
  AppAccess();
}

void BridgeCore::OnMqtt(const std::string& topic, std::string_view payload, bool retained, const ResponseRoute& route) {
  // A status, retained or not.
  if (topic == kHostStatusTopic) {
    Guard("host status", [&] { OnHostStatus(payload); });
    return;
  }
  if (topic == kAuthStatusTopic) {
    Guard("auth status", [&] { OnAuthStatus(payload); });
    return;
  }
  if (topic == kHostRouteTopic) {
    Guard("host route", [&] { OnHostRoute(payload); });
    return;
  }
  if (topic == kHostCellularTopic) {
    Guard("host cellular", [&] { OnHostCellular(payload); });
    return;
  }
  // A command the broker kept from earlier would act again at every connect.
  if (retained) return;
  Guard("MQTT input", [&] {
    if (topic == "action") {
      // A NUL byte breaks the ROS publisher for good; no action id has one.
      if (payload.find('\0') != std::string_view::npos) {
        if (const std::size_t dropped = nul_actions_.Due(Now())) {
          Log(kLogWarn, "Bridge: " + std::to_string(dropped) + " action(s) with a NUL byte dropped");
        }
      } else if (auto own = OwnAction(CleanUtf8(payload), config_.openmower_names)) {
        out_.actions.push_back(std::move(*own));
      }
    } else if (topic == "teleop") {
      if (auto teleop = ReadTeleop(payload)) out_.teleop.push_back(*teleop);
    } else if (topic == kRequestTopic) {
      Request(payload, route, {});
    } else if (topic == kConfirmedTopic) {
      Request(payload, route, {true, "", ""});
    } else if (topic == kHostEventTopic) {
      OnHostEvent(payload);
    } else if (const auto account = AppAccount(topic)) {
      // Without the rights of the host the branches are no part of the interface.
      if (app_rpc_) Request(payload, route, {false, *account, ""});
    } else if (const auto client = RemoteClient(topic)) {
      Request(payload, route, {false, "", *client});
    } else if (topic == kStopTopic) {
      // Any text stops; only one with a valid client id gets an answer.
      if (open_stops_ >= kMaxOpenStops) {
        if (const std::size_t dropped = dropped_stops_.Due(Now())) {
          Log(kLogWarn, "Bridge: " + std::to_string(dropped) + " stop(s) dropped, " + std::to_string(kMaxOpenStops) +
                            " wait for mowbite_safety");
        }
        return;
      }
      ++open_stops_;
      out_.stops.push_back(ReadStop(payload).value_or(""));
    }
  });
}

void BridgeCore::Request(std::string_view payload, const ResponseRoute& route, const Origin& from) {
  const RpcReading reading = ReadRequest(payload);
  // meta.* and ext.* stay unanswered, whatever their properties.
  if (reading.kind == RpcReading::Kind::kSilent) return;
  const bool remote = !from.remote.empty();
  const std::string& account = from.account;
  // The answer to a request on an account's branch or from away stays on that branch.
  const std::string base = remote            ? kRemotePrefix + from.remote + "/response"
                           : account.empty() ? kResponseTopic
                                             : kAppPrefix + account + "/response";
  Reply to{base, std::nullopt, from.confirmed, "", account, remote};
  // From away <client> is the account once the login has a password: with the rights of its branch.
  if (remote && login_set_ && AppAccount(kAppPrefix + from.remote + "/request")) to.account = from.remote;
  if (route.topic) {
    // Checked before anything else: no request puts an answer on map/json or robot_state/json.
    if (!ValidUnder(*route.topic, base)) {
      Send(base,
           RefuseRequest(reading.call.id, "RESPONSE_TOPIC",
                         "The response topic is not " + base +
                             "/<token> with a token of 1 to 64 of [A-Za-z0-9._-]"),
           false);
      return;
    }
    to.topic = *route.topic;
    to.client = to.topic.substr(base.size() + 1);
    if (route.correlation && route.correlation->size() > kMaxCorrelationBytes) {
      SendReply(to, RefuseRequest(reading.call.id, "CORRELATION_DATA",
                                  "The correlation data is longer than " + std::to_string(kMaxCorrelationBytes) +
                                      " bytes",
                                  {{"limit", kMaxCorrelationBytes}}));
      return;
    }
    to.correlation = route.correlation;
  }
  if (reading.kind == RpcReading::Kind::kError) {
    SendReply(to, reading.reply);
  } else if (remote && mowbite_api::HomeOnly(reading.call.method)) {
    SendReply(to, RefuseRequest(reading.call.id, "HOME_ONLY",
                                reading.call.method + " goes only at home, not over " + kRemotePrefix + from.remote));
  } else if (!account.empty() && !login_set_) {
    // While the login is open anyone may write anywhere: the account in the topic proves nothing.
    SendReply(to, RefuseRequest(reading.call.id, "LOGIN_OPEN",
                                "The branch of an account takes calls only while the login has a password"));
  } else if (!account.empty() && !methods_.IsApp(reading.call.method)) {
    SendReply(to, ErrorReply(reading.call.id, kMethodNotFound,
                             "Method \"" + reading.call.method + "\" not found on the branch of an account"));
  } else if (to.account.empty() && methods_.IsApp(reading.call.method)) {
    SendReply(to, RefuseRequest(reading.call.id, "NOT_APP",
                                reading.call.method + " goes only over the branch of an account of the app"));
  } else if (!from.confirmed && login_set_ && confirm_.count(reading.call.method) &&
             methods_.Find(reading.call.method) != Route::kHost) {
    // The host refuses its own methods itself.
    const std::string message = "The login has a password: " + reading.call.method + " goes only confirmed";
    SendReply(to, ErrorReply(reading.call.id, kConfirmNeeded, message,
                             RefusalData(kRequestRefused, "AUTH_CONFIRM_NEEDED", message,
                                         {{"state", state_}, {"sub_state", sub_state_}})));
  } else {
    Answer(reading.call, to);
  }
}

void BridgeCore::OnAuthStatus(std::string_view payload) {
  const Json status =
      TooBigToParse(payload, kMaxDataDepth) ? Json() : Json::parse(payload.begin(), payload.end(), nullptr, false);
  // An empty text clears it: no login, nothing held back.
  const Json state = status.is_object() ? status.value("state", Json()) : Json();
  const bool set = state == Json("set");
  std::set<std::string> confirm;
  if (status.is_object() && status.contains("confirm") && status["confirm"].is_array()) {
    for (const auto& method : status["confirm"]) {
      if (confirm.size() >= kMaxHostMethods) break;
      if (method.is_string() && method.get_ref<const std::string&>().size() <= kMaxMethodBytes) {
        confirm.insert(method.get<std::string>());
      }
    }
  }
  if (set != login_set_) Log(kLogInfo, std::string("Login: ") + (set ? "a password is set" : "no password set"));
  login_set_ = set;
  // Any state but open, also one this bridge does not know.
  login_armed_ = state.is_string() && state != Json("open");
  confirm_ = std::move(confirm);
  AppAccess();
  const bool app_rpc = status.is_object() && status.value("app_rpc", Json()) == Json(true);
  if (app_rpc != app_rpc_) {
    app_rpc_ = app_rpc;
    NoteMethods();
  }
}

// Anything but a plain interface name counts as none: NTRIP then takes the usual way.
void BridgeCore::OnHostRoute(std::string_view payload) {
  const Json route =
      TooBigToParse(payload, kMaxDataDepth) ? Json() : Json::parse(payload.begin(), payload.end(), nullptr, false);
  std::string interface;
  if (route.is_object() && route.contains("interface") && route["interface"].is_string()) {
    const std::string name = route["interface"].get<std::string>();
    const bool plain = !name.empty() && name.size() <= 15 && std::all_of(name.begin(), name.end(), [](char c) {
      return std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-' || c == '.';
    });
    if (plain) interface = name;
  }
  out_.host_route = interface;
}

void BridgeCore::OnHostCellular(std::string_view payload) {
  const Json cellular =
      TooBigToParse(payload, kMaxDataDepth) ? Json() : Json::parse(payload.begin(), payload.end(), nullptr, false);
  const auto flag = [&](const char* key) {
    return cellular.is_object() && cellular.contains(key) && cellular[key] == Json(true);
  };
  out_.host_cellular = Json{{"route", flag("route")}, {"live_cellular", flag("live_cellular")}}.dump();
}

void BridgeCore::OnHostEvent(std::string_view payload) {
  const Json event =
      TooBigToParse(payload, kMaxDataDepth) ? Json() : Json::parse(payload.begin(), payload.end(), nullptr, false);
  if (!event.is_object() || !event.contains("type") || !event["type"].is_string()) return;
  const std::string type = event["type"].get<std::string>();
  // Only the events the catalog gives to the host.
  const auto* entry = mowbite_api::FindEvent(type);
  if (entry == nullptr || entry->emitter != "host") return;
  if (type == "AUTH_DEVICE_REVOKED" && event.value("kind", Json()) == Json("device") && event.contains("device_id") &&
      event["device_id"].is_string()) {
    if (revoked_.size() >= kMaxRevoked) revoked_.erase(revoked_.begin());
    revoked_.push_back("d-" + event["device_id"].get<std::string>());
    AppAccess();
  }
  Json details = event;
  details.erase("type");
  const double t = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  const Json built = BuildEvent(type, details, t);
  std::string text = built.dump();
  Send(kEventsTopic, text, false);
  Event(built);
  out_.host_events.push_back(std::move(text));
}

void BridgeCore::AppAccess() {
  std::string access = Json{{"online", connected_}, {"login", login_set_}, {"revoked", revoked_}}.dump();
  if (access == app_access_sent_) return;
  app_access_sent_ = access;
  out_.app_access = std::move(access);
}

Json BridgeCore::Withheld(Json answer) {
  if (!answer.is_object()) return answer;
  if (answer.contains("topic")) {
    answer["has_topic"] = answer["topic"].is_string() && !answer["topic"].get_ref<const std::string&>().empty();
    answer.erase("topic");
  }
  if (answer.contains("pushes")) {
    answer["push_count"] = answer["pushes"].is_array() ? answer["pushes"].size() : 0;
    answer.erase("pushes");
  }
  answer.erase("sealed");
  if (answer.contains("telegram")) {
    answer["has_telegram"] = !answer["telegram"].is_null();
    answer.erase("telegram");
  }
  if (answer.contains("sms")) {
    answer["sms_count"] = answer["sms"].is_array() ? answer["sms"].size() : 0;
    answer.erase("sms");
  }
  return answer;
}

void BridgeCore::OnHostStatus(std::string_view payload) {
  const Json status =
      TooBigToParse(payload, kMaxDataDepth) ? Json() : Json::parse(payload.begin(), payload.end(), nullptr, false);
  std::vector<std::string> methods;
  const bool online = status.is_object() && status.value("online", Json()) == Json(true);
  if (online) setup_wifi_gesture_ = SetupWifiGesture(status.value("setup_wifi_gesture", Json()));
  const bool updated = online && status.value("updates_open", Json()) == Json(false);
  if (updated != host_updated_) out_.host_updated = host_updated_ = updated;
  if (online && status.contains("methods") && status["methods"].is_array()) {
    for (const auto& method : status["methods"]) {
      if (methods.size() >= kMaxHostMethods) break;
      if (method.is_string() && method.get_ref<const std::string&>().size() <= kMaxMethodBytes) {
        methods.push_back(method.get<std::string>());
      }
    }
  }
  const std::size_t before = methods_.All().size();
  methods_.SetHost(methods);
  if (methods_.All().size() != before) {
    Log(kLogInfo, "mowbite-host " + std::string(methods.empty() ? "is offline" : "answers its methods") + ": " +
                      std::to_string(methods_.All().size()) + " methods in all");
  }
  NoteMethods();
}

void BridgeCore::Answer(const RpcCall& call, const Reply& to) {
  switch (methods_.Find(call.method)) {
    case Route::kLocal:
      if (call.method == kCatalogMethod) {
        // The own text of this build, about a MB and far below what the broker takes: without the limit of a result.
        SendReply(to, ResultReplyOfJson(call.id, CatalogText()));
        return;
      }
      asked_from_away_ = to.remote;
      try {
        SendResult(to, call.id, ResultReply(call.id, local_.at(call.method)(call.params)));
      } catch (const RpcFailure& e) {
        SendReply(to, ErrorReply(call.id, e.code, e.what()));
      } catch (const std::invalid_argument& e) {
        SendReply(to, ErrorReply(call.id, kInvalidParams, e.what()));
      } catch (const std::exception& e) {
        SendReply(to, ErrorReply(call.id, kInternalError, e.what()));
      }
      return;
    case Route::kNode: {
      // The node gets an id of the bridge, the answer goes out with the client's. Without an id it gets none, unless
      // the answer has a response topic to go to, or is a notify.* answer that may have to be held back.
      if (call.id.dump().size() > kMaxIdBytes) {
        SendReply(to, ErrorReply(call.id, kInvalidRequest,
                                 "The id is longer than " + std::to_string(kMaxIdBytes) + " bytes"));
        return;
      }
      const bool open =
          !call.id.is_null() || to.topic != kResponseTopic || call.method.rfind("notify.", 0) == 0;
      Json params = OwnParams(call.method, call.params);
      std::optional<uint32_t> latch_count;
      if (!MarkHolds(call, to, &params, &latch_count)) return;
      const std::string id = open ? Open(call.id, call.method, to) : "";
      // An empty list is JSON-RPC by position without arguments: no params for the node, as the app sends such calls.
      const bool none = params.is_null() || (params.is_array() && params.empty());
      out_.requests.push_back(
          {call.method, none ? "" : params.dump(), id, to.client, to.account, to.remote, latch_count});
      return;
    }
    case Route::kHost:
      // The host hears rpc/request itself, and nothing from away.
      if (to.remote && connected_) {
        const Json request = {{"jsonrpc", "2.0"}, {"method", call.method}, {"params", call.params}, {"id", call.id}};
        const Json call_of = {{"request", request}, {"response_topic", to.topic}};
        out_.mqtt.push_back({kHostRemoteTopic, call_of.dump(), false, 0, to.correlation});
      }
      return;
    case Route::kUnknown:
      SendReply(to, ErrorReply(call.id, kMethodNotFound, "Method \"" + call.method + "\" not found"));
      return;
  }
}

bool BridgeCore::MarkHolds(const RpcCall& call, const Reply& to, Json* params, std::optional<uint32_t>* latch_count) {
  if (!mowbite_api::TakesMark(call.method) || !params->is_object() || !params->contains("mark")) return true;
  const Json mark = (*params)["mark"];
  params->erase("mark");
  if (!mark.is_string()) {
    SendReply(to, ErrorReply(call.id, kInvalidParams, "mark is not a text", Json{{"field", "mark"}}));
    return false;
  }
  const double now = Now();
  const Marks::Reading reading = marks_.Read(mark.get_ref<const std::string&>(), now);
  if (reading.verdict == Marks::Verdict::kGood) {
    *latch_count = reading.latch_count;
    return true;
  }
  Json fields = {{"cause", "restart"}, {"limit_s", kMarkMaxAgeS}};
  std::string why = " came too late: its mark is not of this run";
  if (reading.verdict == Marks::Verdict::kAge) {
    const double age = std::round(reading.age_s * 10) / 10;
    fields["cause"] = "age";
    fields["age_s"] = age;
    char text[64];
    std::snprintf(text, sizeof(text), " came too late: its mark is %.1f s old", age);
    why = text;
  }
  if (const std::size_t refused = late_commands_.Due(now)) {
    Log(kLogWarn, "Bridge: " + call.method + why + ", not carried out (" + std::to_string(refused) +
                      " since the last line)");
  }
  SendReply(to, RefuseRequest(call.id, "COMMAND_LATE", call.method + why, std::move(fields)));
  return false;
}

std::string BridgeCore::RefuseRequest(const Json& id, const std::string& reason, const std::string& message,
                                      Json fields) {
  Json extra = {{"state", state_}, {"sub_state", sub_state_}};
  for (auto& [key, value] : fields.items()) extra[key] = value;
  return ErrorReply(id, kInvalidRequest, message, RefusalData(kRequestRefused, reason, message, extra));
}

void BridgeCore::OnRobotState(const RobotStateView& state) {
  state_ = state.current_state;
  sub_state_ = state.current_sub_state;
  RobotStateView marked = state;
  marked.mark = marks_.Give(Now(), state.latch_count);
  Guard("robot state", [&] { Send("robot_state/json", RobotStateText(marked), false); });
}

void BridgeCore::OnReasonChange(uint32_t before, uint32_t after, double t) {
  Guard("reason change", [&] {
    const auto remote_stop = [](uint32_t bits) {
      return mowbite_api::EmergencyNames(static_cast<int>(bits)).find("REMOTE_STOP") != std::string::npos;
    };
    if (remote_stop(before & ~after)) latch_told_ = false;
    if (at_rest_told_ && remote_stop(after & ~before)) {
      latch_told_ = Now() - *std::exchange(at_rest_told_, std::nullopt) <= kLateLatchS;
      if (latch_told_) SendRemoteStop(t);
    }
    const ReasonLine line = EmergencyReasonLine(before, after, config_.openmower_names);
    Log(line.warn ? kLogWarn : kLogInfo, line.text);
  });
}

void BridgeCore::OnSensor(const SensorDescription& own, const std::string& provider) {
  Guard("sensor", [&] {
    const SensorDescription sensor = ShownSensor(own, config_.openmower_names);
    sensor_provider_[sensor.id] = provider;
    const auto known = sensors_.find(sensor.id);
    if (known != sensors_.end() && SensorInfo(known->second) == SensorInfo(sensor)) return;
    sensors_[sensor.id] = sensor;
    Keep("sensor_infos/json", SensorInfosText(sensors_));
  });
}

void BridgeCore::OnSensorValue(const std::string& own_id, const Json& own_value, double stamp) {
  Guard("sensor value", [&] {
    const std::string id = ShownSensorId(own_id, config_.openmower_names);
    const Json value = ShownSensorValue(own_id, own_value, config_.openmower_names);
    readings_[id] = {value, stamp};
    const std::string text = value.is_string() ? value.get<std::string>() : SensorNumberText(value.get<double>());
    Send("sensors/" + id + "/data", text, false);
  });
}

void BridgeCore::OnActions(const std::string& prefix, const std::vector<ActionItem>& items,
                           const std::string& provider) {
  Guard("actions", [&] {
    actions_[prefix] = items;
    action_provider_[prefix] = provider;
    Keep("actions/json", ShownActionsText(actions_, config_.openmower_names));
  });
}

void BridgeCore::OnParams(std::string_view message) {
  Guard("params", [&] {
    if (params_.Apply(ShownParams(message, config_.openmower_names))) Keep("params/json", params_.Text());
  });
}

void BridgeCore::OnPublish(const std::string& topic, const std::string& payload, bool retain) {
  Guard("publish", [&] {
    if (retain) {
      Keep(topic, payload);
    } else {
      Send(topic, payload, false);
    }
    if (topic != kEventsTopic) return;
    if (NestingDepth(payload) > kMaxDataDepth) return;
    const Json event = Json::parse(payload, nullptr, false);
    if (event.is_object()) Event(event);
  });
}

void BridgeCore::OnMap(const std::string& text) {
  Guard("map", [&] {
    map_frame_open_ = FrameOpenCount(text);
    Keep("map/json", text);
  });
}

void BridgeCore::OnPlatform(const std::string& platform, const Json& stop_release, const Json& blade_height,
                            const Json& board, bool standby) {
  platform_ = platform;
  standby_ = standby;
  board_ = board;
  stop_release_ = stop_release;
  blade_height_ = blade_height;
}

void BridgeCore::OnSettingNotices(std::string_view text) {
  Guard("setting notices", [&] { setting_notices_ = SettingNotices(text); });
}

void BridgeCore::OnRpcMethods(const std::string& node, const std::vector<std::string>& methods,
                              const std::string& provider, const std::vector<std::string>& app) {
  Guard("rpc methods", [&] {
    const auto known = node_provider_.find(node);
    if (known != node_provider_.end() && !known->second.empty() && !provider.empty() && known->second != provider) {
      Log(kLogWarn, CleanUtf8(node) + " registered anew from another process");
      FailCalls(methods_.Of(node));
    }
    // Calls of methods the node no longer offers get no answer from it.
    std::set<std::string> dropped = methods_.Of(node);
    for (const auto& method : methods) dropped.erase(method);
    for (const auto& method : app) dropped.erase(method);
    FailCalls(dropped);
    methods_.SetNode(node, methods, app);
    if (methods.empty() && app.empty()) {
      node_provider_.erase(node);
    } else {
      node_provider_[node] = provider;
    }
    NoteMethods();
    Log(kLogInfo, CleanUtf8(node) + " registered " + std::to_string(methods.size() + app.size()) + " methods");
  });
}

void BridgeCore::OnProviders(const std::set<std::string>& alive) {
  Guard("providers", [&] {
    std::map<std::string, int> missed;
    std::set<std::string> gone;
    const auto check = [&](const std::string& provider) {
      if (provider.empty() || alive.count(provider) || missed.count(provider)) return;
      const auto before = missed_.find(provider);
      const int checks = (before == missed_.end() ? 0 : before->second) + 1;
      missed[provider] = checks;
      if (checks >= kProviderChecks) gone.insert(provider);
    };
    for (const auto& [node, provider] : node_provider_) check(provider);
    for (const auto& [id, provider] : sensor_provider_) check(provider);
    for (const auto& [prefix, provider] : action_provider_) check(provider);
    missed_ = std::move(missed);
    if (gone.empty()) return;

    std::set<std::string> methods;
    for (auto node = node_provider_.begin(); node != node_provider_.end();) {
      if (!gone.count(node->second)) {
        ++node;
        continue;
      }
      const std::set<std::string>& its = methods_.Of(node->first);
      Log(kLogWarn, CleanUtf8(node->first) + " is gone, its " + std::to_string(its.size()) +
                        " methods are no longer offered");
      methods.insert(its.begin(), its.end());
      methods_.SetNode(node->first, {});
      node = node_provider_.erase(node);
    }
    FailCalls(methods);
    NoteMethods();

    // Actions of a process that is gone are not offered by anyone any more.
    bool actions = false;
    for (auto action = action_provider_.begin(); action != action_provider_.end();) {
      if (!gone.count(action->second)) {
        ++action;
        continue;
      }
      actions = actions_.erase(action->first) != 0 || actions;
      action = action_provider_.erase(action);
    }
    if (actions) Keep("actions/json", ShownActionsText(actions_, config_.openmower_names));

    std::string sensors;
    for (auto sensor = sensor_provider_.begin(); sensor != sensor_provider_.end();) {
      if (!gone.count(sensor->second)) {
        ++sensor;
        continue;
      }
      if (sensors_.erase(sensor->first) != 0) sensors += (sensors.empty() ? "" : ", ") + CleanUtf8(sensor->first);
      readings_.erase(sensor->first);
      sensor = sensor_provider_.erase(sensor);
    }
    if (sensors.empty()) return;
    Log(kLogWarn, "Sensors no longer reported, their process is gone: " + sensors);
    Keep("sensor_infos/json", SensorInfosText(sensors_));
  });
}

void BridgeCore::Tick(double t) {
  Guard("calls", [&] { ExpireCalls(Now()); });
  Guard("methods", [&] {
    if (!methods_changed_ || !connected_ || Now() - *methods_changed_ < kMethodsCollectS) return;
    methods_changed_.reset();
    const std::vector<std::string> now = Offered();
    Json added = Json::array(), removed = Json::array();
    for (const auto& method : now) {
      if (!std::binary_search(told_methods_.begin(), told_methods_.end(), method)) added.push_back(CleanUtf8(method));
    }
    for (const auto& method : told_methods_) {
      if (!std::binary_search(now.begin(), now.end(), method)) removed.push_back(CleanUtf8(method));
    }
    told_methods_ = now;
    if (added.empty() && removed.empty()) return;
    const Json event = BuildEvent(
        "METHODS_CHANGED", {{"added", added}, {"removed", removed}, {"severity", "info"}, {"resume", "auto"}}, t);
    Send(kEventsTopic, event.dump(), false);
    Event(event);
  });
}

void BridgeCore::OnRpcResponse(const std::string& id, std::string_view result) {
  if (id.rfind(kInternalCall, 0) == 0) return;
  Guard("rpc response", [&] {
    Json client_id;
    Reply to;
    std::string method;
    if (!Close(id, &client_id, &to, &method)) return;
    if (login_set_ && !to.confirmed && method.rfind("notify.", 0) == 0) {
      const Json answer = NestingDepth(result) > kMaxDataDepth
                              ? Json()
                              : Json::parse(result.begin(), result.end(), nullptr, false);
      if (answer.is_discarded() || answer.is_null()) {
        SendReply(to, ErrorReply(client_id, kInternalError, "The answer of " + method + " is not shown outside the box"));
      } else {
        SendResult(to, client_id, ResultReply(client_id, Withheld(answer)));
      }
      return;
    }
    if (ShowsAnswer(method, config_.openmower_names) && NestingDepth(result) <= kMaxDataDepth) {
      const Json answer = Json::parse(result.begin(), result.end(), nullptr, false);
      if (!answer.is_discarded()) {
        SendResult(to, client_id, ResultReply(client_id, ShownAnswer(method, answer)));
        return;
      }
    }
    SendResult(to, client_id, ResultReplyFromText(client_id, result));
  });
}

void BridgeCore::OnRpcError(const std::string& id, int code, std::string_view message, std::string_view data) {
  if (id.rfind(kInternalCall, 0) == 0) return;
  Guard("rpc error", [&] {
    Json client_id;
    Reply to;
    if (!Close(id, &client_id, &to)) return;
    Json details;
    if (!data.empty()) {
      details = NestingDepth(data) > kMaxDataDepth ? Json() : Json::parse(data.begin(), data.end(), nullptr, false);
      if (details.is_discarded() || details.is_null()) details = Json(CleanUtf8(data));
    }
    SendReply(to, ErrorReply(client_id, code, message, details));
  });
}

void BridgeCore::OnLog(double t, int level, std::string_view node, std::string_view message) {
  Guard("log", [&] { warnings_.Add(t, level, node, message); });
}

void BridgeCore::SendPosition(double x, double y, double heading, const PoseAttributes& attributes) {
  Guard("position", [&] { Send("position/json", PositionText(x, y, heading, attributes), false); });
}

void BridgeCore::SendLive(const std::string& topic, const std::string& payload) {
  Guard("live", [&] { Send(topic, payload, false); });
}

Outbox BridgeCore::Take() {
  Outbox taken;
  std::swap(taken, out_);
  return taken;
}

void BridgeCore::OnStopAnswer(const std::string& client, const std::optional<StopAnswer>& answer, double t) {
  if (open_stops_ > 0) --open_stops_;
  Guard("stop answer", [&] {
    if (!answer || (!answer->stopped && !answer->at_rest)) {
      // The client id stays out of logs and events: it is the key to the client's answers.
      Log(kLogError, "Bridge: a stop without a login got no confirmation: " +
                         (answer ? answer->message : std::string("mowbite_safety did not answer")));
      return;
    }
    if (answer->at_rest) at_rest_told_ = Now();
    if (answer->stopped && answer->first) {
      at_rest_told_.reset();
      if (!latch_told_) SendRemoteStop(t);
    }
    if (client.empty()) return;
    Json reply = {{"stopped", answer->stopped}};
    if (!answer->stopped) reply["at_rest"] = true;
    reply["t"] = t;
    Send(std::string(kStopTopic) + "/response/" + client, reply.dump(), false);
  });
}

void BridgeCore::SendRemoteStop(double t) {
  const Json event = BuildEvent("REMOTE_STOP", {{"client", ""}, {"severity", "warning"}, {"resume", "user"}}, t);
  Send(kEventsTopic, event.dump(), false);
  Event(event);
}

void BridgeCore::Send(const std::string& topic, const std::string& payload, bool retain) {
  if (connected_) out_.mqtt.push_back({topic, payload, retain, retain ? 1 : 0, std::nullopt});
}

void BridgeCore::SendReply(const Reply& to, const std::string& payload) {
  if (connected_) out_.mqtt.push_back({to.topic, payload, false, 0, to.correlation});
}

void BridgeCore::SendResult(const Reply& to, const Json& id, const std::string& payload) {
  if (payload.size() <= kMaxReplyBytes) {
    SendReply(to, payload);
    return;
  }
  SendReply(to, ErrorReply(id, kInternalError,
                           "The answer has " + std::to_string(payload.size()) + " bytes, at most " +
                               std::to_string(kMaxReplyBytes) + " go out"));
}

void BridgeCore::Keep(const std::string& topic, const std::string& payload) {
  // An empty retained text clears the broker's copy, once; without a connection at the next connect.
  if (payload.empty()) {
    kept_.erase(topic);
    if (!connected_) cleared_.insert(topic);
  } else {
    cleared_.erase(topic);
    if (std::find(kept_order_.begin(), kept_order_.end(), topic) == kept_order_.end()) kept_order_.push_back(topic);
    kept_[topic] = payload;
  }
  Send(topic, payload, true);
}

void BridgeCore::Event(const Json& event) {
  // Against the catalog, never in the way of the event: each problem once as an ERROR in the log.
  if (event.contains("type") && event["type"].is_string()) {
    for (const auto& problem : mowbite_api::CheckEvent(event["type"].get<std::string>(), event, false)) {
      if (event_problems_.size() < 256 && event_problems_.insert(problem).second) {
        Log(kLogError, "Bridge: event not as in the catalog: " + CleanUtf8(problem));
      }
    }
  }
  if (sink_) sink_(event);
}

void BridgeCore::Log(int level, std::string text) {
  out_.logs.push_back({level, std::move(text)});
}

std::size_t BridgeCore::RareLine::Due(double now) {
  ++count;
  if (told && now - *told < kRareLinePeriodS) return 0;
  told = now;
  return std::exchange(count, 0);
}

double BridgeCore::Now() const {
  if (config_.clock) return config_.clock();
  using Seconds = std::chrono::duration<double>;
  return Seconds(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string BridgeCore::Open(const Json& id, const std::string& method, const Reply& to) {
  const double now = Now();
  ExpireCalls(now);
  if (open_.size() >= kMaxOpenCalls) {
    Log(kLogWarn, "Bridge: " + std::to_string(kMaxOpenCalls) + " calls are open, the oldest (" +
                      CleanUtf8(open_.begin()->second.method) + ") ends without the answer of its node");
    EndCall(open_.begin(), kInternalError, "Too many calls are open: the answer of the node will not come through");
  }
  const uint64_t number = ++next_call_;
  open_[number] = {id, method, now, to};
  return tag_ + std::to_string(number);
}

std::vector<std::string> BridgeCore::Offered() const {
  std::vector<std::string> all = methods_.All();
  if (app_rpc_) {
    const std::vector<std::string> app = methods_.App();
    all.insert(all.end(), app.begin(), app.end());
    std::sort(all.begin(), all.end());
  }
  return all;
}

void BridgeCore::NoteMethods() {
  if (Offered() == told_methods_) {
    methods_changed_.reset();
  } else if (!methods_changed_) {
    methods_changed_ = Now();
  }
}

void BridgeCore::ExpireCalls(double now) {
  while (!open_.empty() && now - open_.begin()->second.since > kCallWaitS) {
    EndCall(open_.begin(), kInternalError,
            "No answer of the node within " + std::to_string(static_cast<int>(kCallWaitS)) + " s");
  }
}

void BridgeCore::FailCalls(const std::set<std::string>& methods) {
  for (auto call = open_.begin(); call != open_.end();) {
    if (!methods.count(call->second.method)) {
      ++call;
      continue;
    }
    call = EndCall(call, kMethodNotFound, "The node that answers \"" + call->second.method + "\" is gone");
  }
}

std::map<uint64_t, BridgeCore::OpenCall>::iterator BridgeCore::EndCall(std::map<uint64_t, OpenCall>::iterator call,
                                                                       int code, const std::string& message) {
  SendReply(call->second.to, ErrorReply(call->second.id, code, message));
  return open_.erase(call);
}

bool BridgeCore::Close(const std::string& node_id, Json* id, Reply* to, std::string* method) {
  if (node_id.empty()) {
    *id = nullptr;
    *to = Reply{};
    to->topic = kResponseTopic;
    return true;
  }
  // Not an id of this bridge: a call of a test or a tool straight over ROS, its answer is not for MQTT.
  if (node_id.rfind(tag_, 0) != 0) return false;
  std::optional<uint64_t> number;
  if (node_id.size() > tag_.size() && node_id.size() <= tag_.size() + 19 &&
      node_id.find_first_not_of("0123456789", tag_.size()) == std::string::npos) {
    number = std::stoull(node_id.substr(tag_.size()));
  }
  const auto open = number ? open_.find(*number) : open_.end();
  if (open == open_.end()) {
    Log(kLogWarn, "Bridge: an answer to " + CleanUtf8(node_id) + " was dropped, that call is not open (any more)");
    return false;
  }
  *id = std::move(open->second.id);
  *to = std::move(open->second.to);
  if (method) *method = std::move(open->second.method);
  open_.erase(open);
  return true;
}

std::string RestartWarning(std::string_view note) {
  const Json j = NestingDepth(note) > kMaxDataDepth ? Json() : Json::parse(note.begin(), note.end(), nullptr, false);
  std::string text = "MowBite OS restarted after a crash";
  const auto number = [&](const char* key) -> std::optional<long long> {
    if (!j.is_object() || !j.contains(key) || !j[key].is_number_integer()) return std::nullopt;
    return j[key].get<long long>();
  };
  const auto code = number("exit_code"), restart = number("restart"), most = number("max_restarts");
  if (code) text += ": its container ended with exit code " + std::to_string(*code);
  if (restart && most) text += " (restart " + std::to_string(*restart) + " of " + std::to_string(*most) + ")";
  // Written by the launch when the watch ended the container for a node (mowbite_watch).
  const Json stalled = j.is_object() ? j.value("stalled", Json()) : Json();
  if (stalled.is_object() && stalled.value("node", Json()).is_string()) {
    const auto tenths = [&](const char* key) {
      const Json value = stalled.value(key, Json());
      if (!value.is_number()) return std::string("?");
      char number[32];
      std::snprintf(number, sizeof(number), "%.1f", value.get<double>());
      return std::string(number);
    };
    text += ", ended by the watch: " + CleanUtf8(stalled["node"].get<std::string>()) + " gave no sign for " +
            tenths("seconds") + " s (limit " + tenths("limit") + " s)";
  }
  return text;
}

std::string RollbackWarning(std::string_view note) {
  const Json j = NestingDepth(note) > kMaxDataDepth ? Json() : Json::parse(note.begin(), note.end(), nullptr, false);
  const auto value = [&](const char* key, bool text) -> std::string {
    if (!j.is_object() || !j.contains(key)) return "?";
    if (text) return j[key].is_string() ? CleanUtf8(j[key].get<std::string>()) : "?";
    return j[key].is_number_integer() ? std::to_string(j[key].get<long long>()) : "?";
  };
  std::string made;
  if (j.is_object() && j.contains("backup_of") && j["backup_of"].is_number_integer()) {
    const auto t = static_cast<std::time_t>(j["backup_of"].get<long long>());
    std::tm utc{};
    char date[16];
    if (gmtime_r(&t, &utc) && std::strftime(date, sizeof(date), "%Y-%m-%d", &utc) > 0) {
      made = std::string(" of ") + date + " (UTC, map included)";
    }
  }
  return "MowBite OS went back to an older image: data_dir is back at schema " + value("to", false) +
         " from its backup" + made + ", the changes since the update (schema " + value("from", false) +
         ") are in " + value("backup", true);
}

}  // namespace mowbite_bridge
