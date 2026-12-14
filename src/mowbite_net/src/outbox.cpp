#include "mowbite_net/outbox.h"

#include <algorithm>
#include <cmath>
#include <nlohmann/json.hpp>

#include "mowbite_api/catalog.h"
#include "mowbite_net/texts.h"

namespace mowbite_net {

namespace {

// No answer, a server error or too many requests: it may go through later.
bool Transient(long status) {
  return status == 0 || status == 429 || status >= 500;
}

}  // namespace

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
  if (sms.owner && sms.position) payload["position"] = {{"lat", sms.position->first}, {"lon", sms.position->second}};
  return payload.dump(-1, ' ', false, nlohmann::ordered_json::error_handler_t::replace);
}

Delivery Deliver(Http& http, const Push& push, const NotifyConfig& config, double t,
                 const std::optional<std::string>& only, const std::function<bool()>& stop,
                 const std::vector<std::string>& to) {
  Delivery delivery;
  const auto wanted = [&to](const std::string& target) {
    return to.empty() || std::find(to.begin(), to.end(), target) != to.end();
  };
  if (!only && wanted(kTopicTarget)) {
    if (const std::optional<HttpRequest> request = NtfyRequest(push, config)) {
      delivery.targets = true;
      const HttpResult result = http.Send(*request);
      delivery.sent = delivery.sent || HttpOk(result.status);
      if (Transient(result.status)) delivery.retry.push_back(kTopicTarget);
    }
  }
  for (const std::string& address : config.pushes) {
    if ((only && address != *only) || !wanted(address)) continue;
    if (delivery.targets && stop && stop()) {
      delivery.sent = false;
      delivery.stopped = true;
      delivery.retry.clear();
      return delivery;
    }
    delivery.targets = true;
    const HttpResult result = http.Send(PhoneRequest(push, config, address, t));
    delivery.sent = delivery.sent || HttpOk(result.status);
    if (Transient(result.status)) delivery.retry.push_back(address);
    if (result.status == 404 || result.status == 410) delivery.gone.push_back(address);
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

bool Outbox::Due(double mono) const {
  return std::any_of(items_.begin(), items_.end(), [mono](const Item& item) { return item.next <= mono; });
}

std::optional<double> Outbox::NextDue() const {
  if (items_.empty()) return std::nullopt;
  return std::min_element(items_.begin(), items_.end(), [](const Item& a, const Item& b) { return a.next < b.next; })
      ->next;
}

std::optional<Outbox::Item> Outbox::Take(double mono) {
  for (auto it = items_.begin(); it != items_.end(); ++it) {
    if (it->next > mono) continue;
    // A retry of the same kind goes first: a newer state never arrives before an older one.
    const bool older_waits = std::any_of(items_.begin(), items_.end(), [&it](const Item& other) {
      return other.push.kind == it->push.kind && other.seq < it->seq;
    });
    if (older_waits) continue;
    Item item = *it;
    items_.erase(it);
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
