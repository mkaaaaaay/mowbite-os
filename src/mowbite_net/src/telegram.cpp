#include "mowbite_net/telegram.h"

#include <algorithm>

#include "mowbite_net/seal.h"

namespace mowbite_net {

namespace {

constexpr long kPhotoTimeout = 60;
// The longest Telegram moves a pin (s); after it the next report sets a new one.
constexpr int kPinLastsS = 86400;
constexpr double kMaxAccuracy = 1500.0;
constexpr size_t kCodeBytes = 16;
constexpr size_t kMaxChatName = 64;

json Get(const json& object, const char* key) {
  return object.is_object() ? object.value(key, json()) : json();
}

std::string Text(const json& object, const char* key) {
  const json value = Get(object, key);
  return value.is_string() ? value.get<std::string>() : "";
}

int64_t Whole(const json& object, const char* key) {
  const json value = Get(object, key);
  return value.is_number_integer() ? value.get<int64_t>() : 0;
}

// At most n bytes, whole characters.
std::string Short(std::string text, size_t n) {
  if (text.size() <= n) return text;
  while (n > 0 && (text[n] & 0xC0) == 0x80) --n;
  text.resize(n);
  return text;
}

// The status of setting or moving the pin to the position of report.
long Pin(Http& http, const TelegramChat& telegram, const AlarmReport& report, TelegramPin* pin) {
  json params = {{"chat_id", telegram.chat}, {"latitude", Get(report.position, "lat")},
                 {"longitude", Get(report.position, "lon")}};
  const json accuracy = Get(report.position, "accuracy");
  if (accuracy.is_number()) params["horizontal_accuracy"] = std::clamp(accuracy.get<double>(), 0.0, kMaxAccuracy);
  if (pin->message != 0) {
    json moved = params;
    moved["message_id"] = pin->message;
    const HttpResult result = http.Send(TelegramRequest(telegram, "editMessageLiveLocation", moved));
    // A mower that stands still: nothing to change is no failure.
    const bool same = Text(json::parse(result.body, nullptr, false), "description").find("not modified") !=
                      std::string::npos;
    if (HttpOk(result.status) || same) return 200;
    if (HttpTransient(result.status)) return result.status;
  }
  params["live_period"] = kPinLastsS;
  params["disable_notification"] = true;
  const HttpResult result = http.Send(TelegramRequest(telegram, "sendLocation", params));
  if (HttpOk(result.status)) pin->message = Whole(TelegramResult(result), "message_id");
  return result.status;
}

}  // namespace

HttpRequest TelegramRequest(const TelegramChat& telegram, const std::string& method, const json& params) {
  return {telegram.server + "/bot" + telegram.token + "/" + method, {kJsonHeader},
          params.dump(-1, ' ', false, json::error_handler_t::replace), true};
}

HttpRequest TelegramPhoto(const TelegramChat& telegram, const std::string& jpeg, const std::string& caption,
                          bool quiet) {
  const std::string boundary = "mowbite" + RandomName(18);
  std::string body;
  const auto part = [&body, &boundary](const std::string& head, const std::string& content) {
    body += "--" + boundary + "\r\nContent-Disposition: form-data; " + head + "\r\n\r\n" + content + "\r\n";
  };
  part("name=\"chat_id\"", telegram.chat);
  part("name=\"caption\"", caption);
  if (quiet) part("name=\"disable_notification\"", "true");
  part("name=\"photo\"; filename=\"alarm.jpg\"\r\nContent-Type: image/jpeg", jpeg);
  body += "--" + boundary + "--\r\n";
  return {telegram.server + "/bot" + telegram.token + "/sendPhoto",
          {"Content-Type: multipart/form-data; boundary=" + boundary}, std::move(body), true, kPhotoTimeout};
}

HttpRequest TelegramPush(const TelegramChat& telegram, const Push& push) {
  const json params = {{"chat_id", telegram.chat}, {"text", push.title + "\n" + push.message}};
  return TelegramRequest(telegram, "sendMessage", params);
}

json TelegramResult(const HttpResult& result) {
  const json answer = json::parse(result.body, nullptr, false);
  return HttpOk(result.status) && Get(answer, "ok") == json(true) ? Get(answer, "result") : json();
}

long SendTelegramReport(Http& http, const TelegramChat& telegram, const AlarmReport& report, const std::string& title,
                        TelegramPin* pin) {
  if (pin->chat != telegram.chat || pin->alarm != report.alarm) *pin = {telegram.chat, report.alarm, 0, 0, false};
  long photo = 0;
  if (report.picture) {
    photo = http.Send(TelegramPhoto(telegram, *report.picture, title, pin->photo)).status;
    if (HttpOk(photo)) pin->photo = true;
    // Sent again as a whole later; one it refuses leaves the position.
    if (HttpTransient(photo)) return photo;
  }
  // A report that had to wait never moves the pin back.
  if (report.position.is_null() || report.t < pin->t) return report.picture ? photo : 200;
  const long position = Pin(http, telegram, report, pin);
  if (HttpOk(position)) pin->t = report.t;
  return HttpOk(photo) ? photo : position;
}

void EndTelegramPin(Http& http, const TelegramChat& telegram, TelegramPin* pin) {
  if (pin->message != 0 && pin->chat == telegram.chat && telegram.Linked()) {
    http.Send(TelegramRequest(telegram, "stopMessageLiveLocation",
                              {{"chat_id", pin->chat}, {"message_id", pin->message}}));
  }
  *pin = {};
}

std::string TelegramLink::Begin(Http& http, const TelegramChat& telegram, double mono, int64_t wall) {
  const HttpResult me = http.Send(TelegramRequest(telegram, "getMe", json::object()));
  if (HttpTransient(me.status)) return "TELEGRAM_OFFLINE";
  const std::string bot = Text(TelegramResult(me), "username");
  if (bot.empty()) return "TELEGRAM_TOKEN";
  // Whatever was written to the bot before counts as read.
  const HttpResult last = http.Send(TelegramRequest(telegram, "getUpdates", {{"offset", -1}, {"limit", 1}}));
  if (HttpTransient(last.status)) return "TELEGRAM_OFFLINE";
  if (!HttpOk(last.status)) return "TELEGRAM_BUSY";
  const json updates = TelegramResult(last);
  offset_ = updates.is_array() && !updates.empty() ? Whole(updates.back(), "update_id") + 1 : 0;
  telegram_ = telegram;
  telegram_.bot = bot;
  telegram_.chat.clear();
  telegram_.name.clear();
  code_ = RandomName(kCodeBytes);
  end_ = mono + kOpenS;
  until_ = wall + static_cast<int64_t>(kOpenS);
  next_ = mono + kPollS;
  return "";
}

std::optional<TelegramChat> TelegramLink::Poll(Http& http, double mono) {
  if (!Waits(mono) || mono < next_) return std::nullopt;
  next_ = mono + kPollS;
  const json updates = TelegramResult(
      http.Send(TelegramRequest(telegram_, "getUpdates", {{"offset", offset_}, {"allowed_updates", {"message"}}})));
  if (!updates.is_array()) return std::nullopt;
  for (const json& update : updates) {
    offset_ = std::max(offset_, Whole(update, "update_id") + 1);
    const json message = Get(update, "message"), chat = Get(message, "chat");
    if (Text(message, "text") != "/start " + code_ || Text(chat, "type") != "private" || Whole(chat, "id") == 0) {
      continue;
    }
    TelegramChat linked = telegram_;
    linked.chat = std::to_string(Whole(chat, "id"));
    const std::string last = Text(chat, "last_name");
    linked.name = Short(Text(chat, "first_name") + (last.empty() ? "" : " " + last), kMaxChatName);
    End();
    return linked;
  }
  return std::nullopt;
}

}  // namespace mowbite_net
