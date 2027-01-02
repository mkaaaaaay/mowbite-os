#include "mowbite_net/alarm_report.h"

#include <algorithm>
#include <utility>

#include "json_fields.h"
#include "mowbite_net/seal.h"
#include "mowbite_net/telegram.h"
#include "mowbite_net/texts.h"

namespace mowbite_net {

namespace {

constexpr int kBoxVersion = 1;
constexpr long kUploadTimeout = 60;
constexpr size_t kMaxUrl = 1000;

// The picture sealed on the server, once for all phones and again once it may be gone; its key goes into their boxes
// alone. False when it may go through later.
bool Upload(Http& http, const NotifyConfig& config, ReportOutbox::Item* item, double mono) {
  if (!item->report.picture) return true;
  if (item->uploaded_at && mono - *item->uploaded_at < ReportOutbox::kUploadLastsS) return true;
  item->uploaded = nullptr;
  const std::string key = RandomBytes(kKeyBytes);
  const HttpResult result = http.Send(UploadRequest(config, Seal(key, *item->report.picture)));
  if (HttpTransient(result.status) && result.status != 429) return false;
  item->uploaded_at = mono;
  if (const auto url = UploadedUrl(result)) {
    item->uploaded = {{"url", *url}, {"key", Base64(key)}, {"bytes", item->report.picture->size()}};
  }
  return true;
}

}  // namespace

void ReportPlan::OnAlarm(const json& alarm, double mono) {
  alarm_ = alarm;
  const json report = Get(alarm, "report");
  const json seconds = Get(report, "seconds");
  const bool was = every_ > 0;
  every_ = seconds.is_number() ? std::max(0.0, seconds.get<double>()) : 0.0;
  const bool with_position = every_ > 0 && Get(report, "position") == json(true);
  const bool with_photos = every_ > 0 && Get(report, "photos") == json(true);
  // The start, and what comes newly with the alarm (the position once it is taken), is told at once.
  if (!was || (with_position && !with_position_) || (with_photos && !with_photos_)) next_ = mono;
  next_ = std::min(next_, mono + every_);
  with_position_ = with_position;
  with_photos_ = with_photos;
  if (!with_photos_) picture_.reset();
}

void ReportPlan::OnPicture(std::string jpeg) {
  if (with_photos_ && !jpeg.empty()) picture_ = std::make_shared<const std::string>(std::move(jpeg));
}

std::optional<AlarmReport> ReportPlan::Take(double mono, int64_t t) {
  if (every_ <= 0 || mono < next_) return std::nullopt;
  if (with_photos_ && !picture_ && mono < next_ + kPictureWaitS) return std::nullopt;
  const json position = with_position_ ? Get(alarm_, "position") : json();
  if (position.is_null() && !picture_) return std::nullopt;
  next_ = mono + every_;
  return AlarmReport{Get(alarm_, "since"), t, Text(alarm_, "state"), position, std::exchange(picture_, nullptr)};
}

void ReportOutbox::Add(AlarmReport report, std::vector<std::string> to, double mono) {
  if (to.empty()) return;
  items_.push_back({std::move(report), std::move(to), mono, mono, 0, nullptr, std::nullopt, {}});
  Trim();
}

void ReportOutbox::Trim() {
  while (items_.size() > kSize) items_.erase(items_.begin() + 1);
}

std::optional<double> ReportOutbox::NextDue() const {
  std::optional<double> next;
  for (const Item& item : items_) {
    if (!next || item.next < *next) next = item.next;
  }
  return next;
}

std::optional<ReportOutbox::Item> ReportOutbox::Take(double mono) {
  const auto due = std::find_if(items_.begin(), items_.end(), [mono](const Item& item) { return item.next <= mono; });
  if (due == items_.end()) return std::nullopt;
  Item item = std::move(*due);
  items_.erase(due);
  return item;
}

void ReportOutbox::Again(Item item, double mono) {
  if (item.to.empty() || mono - item.since >= kKeepS) return;
  ++item.tries;
  item.next = mono + std::min(kRetryS * item.tries, kRetryMaxS);
  const auto after = std::find_if(items_.begin(), items_.end(),
                                  [&item](const Item& other) { return other.since > item.since; });
  items_.insert(after, std::move(item));
  Trim();
}

HttpRequest UploadRequest(const NotifyConfig& config, std::string sealed) {
  HttpRequest request{config.server + "/" + config.drop,
                      {"Content-Type: application/octet-stream", "Filename: report.bin", "Firebase: no"},
                      std::move(sealed),
                      true,
                      kUploadTimeout};
  if (!config.token.empty()) request.headers.push_back("Authorization: Bearer " + config.token);
  return request;
}

std::optional<std::string> UploadedUrl(const HttpResult& result) {
  if (!HttpOk(result.status)) return std::nullopt;
  const std::string text = Text(Get(json::parse(result.body, nullptr, false), "attachment"), "url");
  const bool web = text.rfind("https://", 0) == 0 || text.rfind("http://", 0) == 0;
  return web && text.size() <= kMaxUrl ? std::optional(text) : std::nullopt;
}

HttpRequest ReportRequest(const AlarmReport& report, const json& picture, const NotifyConfig& config,
                          const std::string& address, const std::string& key) {
  const json inside = {{"alarm", report.alarm}, {"t", report.t},         {"state", report.state}, {"name", config.name},
                       {"api", config.url},     {"lang", config.lang},   {"position", report.position},
                       {"picture", picture}};
  const json body = {{"kind", "alarm_report"}, {"v", kBoxVersion}, {"box", Base64(Seal(key, inside.dump()))}};
  return {address, {kJsonHeader}, body.dump(), true};
}

std::vector<std::string> ReportTargets(const NotifyConfig& config) {
  std::vector<std::string> targets;
  if (!config.enabled || !config.stored) return targets;
  for (const std::string& address : config.pushes) {
    if (config.keys.count(address) > 0) targets.push_back(address);
  }
  if (config.telegram.Linked()) targets.push_back(kTelegramTarget);
  return targets;
}

ReportDelivery DeliverReport(Http& http, const NotifyConfig& config, ReportOutbox::Item* item, TelegramPin* pin,
                             double mono, const std::function<bool()>& stop) {
  ReportDelivery delivery;
  const std::vector<std::string> known = ReportTargets(config);
  item->to.erase(std::remove_if(item->to.begin(), item->to.end(),
                                [&known](const std::string& address) {
                                  return std::find(known.begin(), known.end(), address) == known.end();
                                }),
                 item->to.end());
  // The chat first: it takes the picture by itself, and the upload for the phones may last a minute.
  std::stable_partition(item->to.begin(), item->to.end(),
                        [](const std::string& target) { return target == kTelegramTarget; });
  std::optional<bool> uploaded;
  std::vector<std::string> left;
  for (const std::string& address : item->to) {
    if (stop && stop()) {
      delivery.stopped = true;
      return delivery;
    }
    if (address == kTelegramTarget) {
      const std::string title = Say(config.lang, "alarm_report") + ": " + MowerName(config.lang, config.name);
      const long status = SendTelegramReport(http, config.telegram, item->report, title, pin);
      if (HttpOk(status)) ++delivery.sent;
      if (HttpTransient(status)) left.push_back(address);
      continue;
    }
    if (!uploaded) uploaded = Upload(http, config, item, mono);
    // Where the mower is counts more: without the picture the position goes now, and both at the next try.
    const bool both_later = !*uploaded && item->tries == 0;
    if (both_later && item->report.position.is_null()) {
      left.push_back(address);
      continue;
    }
    if (item->uploaded.is_null() && item->told.count(address) > 0) continue;
    const std::string key = *FromBase64(config.keys.at(address));
    const HttpResult result = http.Send(ReportRequest(item->report, item->uploaded, config, address, key));
    if (HttpOk(result.status)) {
      ++delivery.sent;
      if (both_later) item->told.insert(address);
    }
    if (HttpTransient(result.status) || (both_later && HttpOk(result.status))) left.push_back(address);
    if (result.status == 404 || result.status == 410) delivery.gone.push_back(address);
  }
  item->to = std::move(left);
  return delivery;
}

}  // namespace mowbite_net
