#ifndef MOWBITE_NET_TELEGRAM_H
#define MOWBITE_NET_TELEGRAM_H

#include <cstdint>
#include <optional>
#include <string>

#include "mowbite_net/alarm_report.h"
#include "mowbite_net/http.h"
#include "mowbite_net/notifier.h"
#include "mowbite_net/notify_config.h"

namespace mowbite_net {

// A method of the Bot API; its url holds the token, so it goes into no log line.
HttpRequest TelegramRequest(const TelegramChat& telegram, const std::string& method, const json& params);
// A JPEG for the chat; quiet: without a sound.
HttpRequest TelegramPhoto(const TelegramChat& telegram, const std::string& jpeg, const std::string& caption,
                          bool quiet);
// A push as a message to the chat.
HttpRequest TelegramPush(const TelegramChat& telegram, const Push& push);
// result of an answer with ok, null for any other.
json TelegramResult(const HttpResult& result);

// The live location of an alarm in the chat: one pin that moves with the mower.
struct TelegramPin {
  std::string chat;
  json alarm;
  int64_t message = 0;  // 0: none
  int64_t t = 0;        // of the position it shows, unix s
  bool photo = false;   // the alarm had one already
  std::optional<int64_t> photo_of;  // t of the report whose picture went last
};
// A report to the chat: the position on the pin, and the picture with a sound for the first of an alarm. The status of
// what decides whether it went: a failure that may pass of either, else that of the picture, without one that of the
// position.
long SendTelegramReport(Http& http, const TelegramChat& telegram, const AlarmReport& report, const std::string& title,
                        TelegramPin* pin);
// The pin moves no more once the alarm ended.
void EndTelegramPin(Http& http, const TelegramChat& telegram, TelegramPin* pin);

// The way from the token of a bot to the chat that gets the pushes: a link that whoever owns the chat opens. Only who
// has the link of this time is taken, since anyone may write to a bot.
class TelegramLink {
 public:
  static constexpr double kOpenS = 600.0;
  static constexpr double kPollS = 3.0;

  // Asks Telegram about the bot and waits from then on; empty, or why not: a reason of TELEGRAM_REFUSED.
  std::string Begin(Http& http, const TelegramChat& telegram, double mono, int64_t wall);
  void End() { code_.clear(); }
  bool Waits(double mono) const { return !code_.empty() && mono < end_; }
  // Looks for the message of the link every kPollS: the chat once it came, then it waits no more.
  std::optional<TelegramChat> Poll(Http& http, double mono);

  const TelegramChat& telegram() const { return telegram_; }
  std::string link() const { return "https://t.me/" + telegram_.bot + "?start=" + code_; }
  int64_t until() const { return until_; }

 private:
  TelegramChat telegram_;
  std::string code_;
  double end_ = 0.0;
  double next_ = 0.0;
  int64_t until_ = 0;
  int64_t offset_ = 0;
};

}  // namespace mowbite_net

#endif  // MOWBITE_NET_TELEGRAM_H
