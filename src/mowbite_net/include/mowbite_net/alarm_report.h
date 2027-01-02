#ifndef MOWBITE_NET_ALARM_REPORT_H
#define MOWBITE_NET_ALARM_REPORT_H

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "mowbite_net/http.h"
#include "mowbite_net/notify_config.h"

namespace mowbite_net {

// What one report of an alarm tells.
struct AlarmReport {
  json alarm;  // since of the alarm, null without a safe clock
  int64_t t = 0;
  std::string state;
  json position;  // {lat, lon, accuracy, t} or null
  std::shared_ptr<const std::string> picture;  // JPEG, null without one
};

// When the next report of an alarm goes out and what is on it. mono: steady s.
class ReportPlan {
 public:
  // s a report waits for its picture, which the cameras may still be taking.
  static constexpr double kPictureWaitS = 20.0;

  // logic/alarm {state, since, position, report {seconds, position, photos}}.
  void OnAlarm(const json& alarm, double mono);
  // Whether Take may give one sooner or later.
  bool Active() const { return every_ > 0; }
  // camera/alarm_report; dropped while no report wants one.
  void OnPicture(std::string jpeg);
  // The report that is due; one with neither a position nor a picture waits for either.
  std::optional<AlarmReport> Take(double mono, int64_t t);

 private:
  json alarm_;
  double every_ = 0.0;  // 0: no reports
  bool with_position_ = false;
  bool with_photos_ = false;
  double next_ = 0.0;
  std::shared_ptr<const std::string> picture_;
};

// Reports on their way to the phones with a key and the chat of Telegram, each to its targets until they have it.
// Without a way out the first one stays, which shows who carried the mower off, and the newest ones.
class ReportOutbox {
 public:
  static constexpr size_t kSize = 6;
  static constexpr double kKeepS = 6 * 3600.0;
  static constexpr double kRetryS = 30.0;
  static constexpr double kRetryMaxS = 300.0;
  // s an uploaded picture is taken to be there still; ntfy keeps it for 3 h.
  static constexpr double kUploadLastsS = 2 * 3600.0;

  struct Item {
    AlarmReport report;
    std::vector<std::string> to;
    double since = 0.0;
    double next = 0.0;
    int tries = 0;
    // The sealed picture on the server: {url, key, bytes}, or null where the server did not take it.
    json uploaded;
    std::optional<double> uploaded_at;
    // Phones that have the position already, without the picture.
    std::set<std::string> told;
  };

  void Add(AlarmReport report, std::vector<std::string> to, double mono);
  std::optional<double> NextDue() const;
  std::optional<Item> Take(double mono);
  // After a try: item.to holds who is still to reach.
  void Again(Item item, double mono);
  void Clear() { items_.clear(); }
  size_t size() const { return items_.size(); }

 private:
  void Trim();
  std::deque<Item> items_;
};

// The upload of a sealed picture to the topic drop of the ntfy server of config, and the url of its answer.
HttpRequest UploadRequest(const NotifyConfig& config, std::string sealed);
std::optional<std::string> UploadedUrl(const HttpResult& result);
// The push to a phone: box is the report under its key, picture as in ReportOutbox::Item.
HttpRequest ReportRequest(const AlarmReport& report, const json& picture, const NotifyConfig& config,
                          const std::string& address, const std::string& key);

struct TelegramPin;
// The phones of config that get reports, and its chat.
std::vector<std::string> ReportTargets(const NotifyConfig& config);

struct ReportDelivery {
  size_t sent = 0;
  std::vector<std::string> gone;  // phone addresses that answered 404 or 410
  bool stopped = false;           // the stop came between two targets: not tried again
};
// One try of item at its targets with the settings now; those reached, refused or without a key leave item.to.
// pin: of the chat, kept from report to report.
ReportDelivery DeliverReport(Http& http, const NotifyConfig& config, ReportOutbox::Item* item, TelegramPin* pin,
                             double mono, const std::function<bool()>& stop = {});

}  // namespace mowbite_net

#endif  // MOWBITE_NET_ALARM_REPORT_H
