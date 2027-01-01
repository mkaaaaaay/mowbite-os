#include "mowbite_net/outbox.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <nlohmann/json.hpp>

#include "mowbite_api/catalog.h"
#include "mowbite_net/telegram.h"
#include "mowbite_net/texts.h"

namespace mowbite_net {

std::optional<HttpRequest> NtfyRequest(const Push& push, const NotifyConfig& config) {
  if (config.topic.empty()) return std::nullopt;
  nlohmann::ordered_json body = {{"topic", config.topic},
                                 {"title", push.title},
                                 {"message", push.message},
                                 {"priority", push.prio},
                                 {"tags", {push.tag}}};
  if (!config.url.empty()) {
    body["click"] = config.url + push.path;
    body["actions"] = {{{"action", "view"}, {"label", Say(config.lang, "open")}, {"url", config.url + push.path}}};
  }
  HttpRequest request{config.server + "/", {kJsonHeader}, body.dump(), true};
  if (!config.token.empty()) request.headers.push_back("Authorization: Bearer " + config.token);
  return request;
}

HttpRequest PhoneRequest(const Push& push, const NotifyConfig& config, const std::string& address, double t) {
  const nlohmann::ordered_json body = {{"title", push.title},
                                       {"message", push.message},
                                       {"kind", push.kind},
                                       {"phase", push.phase},
                                       {"problem", push.problem},
                                       {"prio", push.prio},
                                       {"t", static_cast<int64_t>(std::floor(t))},
                                       {"lang", config.lang},
                                       {"path", push.path},
                                       {"api", config.url}};
  return {address, {kJsonHeader}, body.dump(), true};
}

std::string EventOf(const std::string& kind) {
  static const std::string maintenance = "maintenance";
  return kind.rfind(maintenance + "_", 0) == 0 ? maintenance : kind;
}

std::vector<Sms> SmsOf(const std::vector<Push>& pushes, const NotifyConfig& config,
                       const std::function<bool(const SmsTarget&)>& quiet, const Position& position) {
  std::vector<Sms> out;
  const auto& known = mowbite_api::NotifyEvents();
  for (const Push& push : pushes) {
    const std::string event = EventOf(push.kind);
    const auto found = std::find_if(known.begin(), known.end(), [&](const auto& e) { return e.key == event; });
    const bool urgent = found != known.end() && found->urgent;
    const Position where = push.kind == "alarm" && push.phase != "clear" ? position : std::nullopt;
    for (const SmsTarget& target : config.sms) {
      if (std::find(target.events.begin(), target.events.end(), event) == target.events.end()) continue;
      if (!urgent && quiet(target)) continue;
      const std::string text = push.sms.empty() ? push.title + ": " + push.message : push.sms;
      out.push_back({target.number, push.kind, push.phase, text, target.owner, where});
    }
  }
  return out;
}

std::vector<Sms> AlarmRepeat(const NotifyConfig& config, const std::string& text, const Position& position) {
  std::vector<Sms> out;
  for (const SmsTarget& target : config.sms) {
    const bool alarm = std::find(target.events.begin(), target.events.end(), "alarm") != target.events.end();
    if (!target.owner || !alarm) continue;
    out.push_back({target.number, "alarm", "again", text, true, position});
  }
  return out;
}

std::string SmsPayload(const Sms& sms) {
  nlohmann::ordered_json payload{{"number", sms.number}, {"kind", sms.kind}, {"text", sms.text}, {"owner", sms.owner}};
  if (!sms.phase.empty()) payload["phase"] = sms.phase;
  if (!sms.id.empty()) payload["id"] = sms.id;
  if (sms.owner && sms.position) payload["position"] = {{"lat", sms.position->first}, {"lon", sms.position->second}};
  return payload.dump(-1, ' ', false, nlohmann::ordered_json::error_handler_t::replace);
}

json SmsLogEntry(const Sms& sms, int64_t t) {
  return {{"t", t}, {"sent", true}, {"kind", sms.kind}, {"title", sms.text}, {"channel", "sms"}, {"result", "handed"},
          {"sms_id", sms.id}};
}

bool NoteSmsResult(const json& event, std::deque<json>* log) {
  const auto text = [&event](const char* key) {
    const auto found = event.find(key);
    return found != event.end() && found->is_string() ? found->get<std::string>() : std::string();
  };
  const std::string id = text("sms_id"), result = text("result"), reason = text("reason");
  if (id.empty() || (result != "sent" && result != "failed" && result != "held")) return false;
  for (json& entry : *log) {
    if (!entry.is_object() || entry.value("sms_id", json()) != json(id)) continue;
    entry["result"] = result;
    entry["sent"] = result == "sent";
    if (!reason.empty()) entry["reason"] = reason;
    return true;
  }
  return false;
}

Delivery Deliver(Http& http, const Push& push, const NotifyConfig& config, double t,
                 const std::optional<std::string>& only, const std::function<bool()>& stop,
                 const std::vector<std::string>& to) {
  Delivery delivery;
  const auto wanted = [&to](const std::string& target) {
    return to.empty() || std::find(to.begin(), to.end(), target) != to.end();
  };
  const auto stopped = [&delivery, &stop] {
    if (!delivery.targets || !stop || !stop()) return false;
    delivery.sent = false;
    delivery.stopped = true;
    delivery.retry.clear();
    return true;
  };
  if (!only && wanted(kTopicTarget)) {
    if (const std::optional<HttpRequest> request = NtfyRequest(push, config)) {
      delivery.targets = true;
      const HttpResult result = http.Send(*request);
      delivery.sent = delivery.sent || HttpOk(result.status);
      if (HttpTransient(result.status)) delivery.retry.push_back(kTopicTarget);
    }
  }
  for (const std::string& address : config.pushes) {
    if ((only && address != *only) || !wanted(address)) continue;
    if (stopped()) return delivery;
    delivery.targets = true;
    const HttpResult result = http.Send(PhoneRequest(push, config, address, t));
    delivery.sent = delivery.sent || HttpOk(result.status);
    if (HttpTransient(result.status)) delivery.retry.push_back(address);
    if (result.status == 404 || result.status == 410) delivery.gone.push_back(address);
  }
  if (config.telegram.Linked() && (!only || *only == kTelegramTarget) && wanted(kTelegramTarget)) {
    if (stopped()) return delivery;
    delivery.targets = true;
    const HttpResult result = http.Send(TelegramPush(config.telegram, push));
    delivery.sent = delivery.sent || HttpOk(result.status);
    if (HttpTransient(result.status)) delivery.retry.push_back(kTelegramTarget);
  }
  delivery.again = !delivery.retry.empty();
  return delivery;
}

void Outbox::Add(const Push& push, const NotifyConfig& config, double t, double mono) {
  if (items_.size() >= kOutboxSize) {
    items_.pop_front();
    ++dropped_;
  }
  items_.push_back({push, config, t, 0, mono, mono, seq_++, {}});
}

std::vector<std::string> Outbox::TargetsOf(const Item& item) {
  if (!item.to.empty()) return item.to;
  std::vector<std::string> targets = item.config.pushes;
  if (!item.config.topic.empty()) targets.insert(targets.begin(), kTopicTarget);
  if (item.config.telegram.Linked()) targets.push_back(kTelegramTarget);
  return targets;
}

std::vector<std::string> Outbox::FreeTargets(const Item& item) const {
  std::vector<std::string> free = TargetsOf(item);
  for (const Item& other : items_) {
    if (other.push.kind != item.push.kind || other.seq >= item.seq) continue;
    const std::vector<std::string> taken = TargetsOf(other);
    free.erase(std::remove_if(free.begin(), free.end(), [&taken](const std::string& target) {
      return std::find(taken.begin(), taken.end(), target) != taken.end();
    }), free.end());
  }
  return free;
}

bool Outbox::Held(const Item& item) const {
  return !TargetsOf(item).empty() && FreeTargets(item).empty();
}

std::optional<double> Outbox::NextDue() const {
  std::optional<double> next;
  for (const Item& item : items_) {
    if ((!next || item.next < *next) && !Held(item)) next = item.next;
  }
  return next;
}

bool Outbox::Due(double mono) const {
  const std::optional<double> next = NextDue();
  return next && *next <= mono;
}

std::optional<Outbox::Item> Outbox::Take(double mono) {
  for (auto it = items_.begin(); it != items_.end(); ++it) {
    if (it->next > mono || Held(*it)) continue;
    Item item = *it;
    const std::vector<std::string> all = TargetsOf(item);
    const std::vector<std::string> free = FreeTargets(item);
    if (free.size() == all.size()) {
      items_.erase(it);
      return item;
    }
    // The rest of its targets stays behind the older one.
    item.to = free;
    it->to.clear();
    std::copy_if(all.begin(), all.end(), std::back_inserter(it->to), [&free](const std::string& target) {
      return std::find(free.begin(), free.end(), target) == free.end();
    });
    return item;
  }
  return std::nullopt;
}

void Outbox::Again(Item item, double mono) {
  ++item.tries;
  if (item.push.problem ? mono - item.since >= kProblemKeepS : item.tries >= kTries) {
    ++dropped_;
    return;
  }
  item.next = mono + std::min(kRetryAfter * item.tries, kRetryMaxS);
  if (items_.size() >= kOutboxSize) {
    ++dropped_;
    return;
  }
  items_.push_back(std::move(item));
}

}  // namespace mowbite_net
