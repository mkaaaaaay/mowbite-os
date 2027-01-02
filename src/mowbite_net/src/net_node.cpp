#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <mowbite_bridge/event_builder.h>
#include <mowbite_bridge/json_rpc.h>
#include <mowbite_bridge/rpc_outcome.h>
#include <mowbite_component/node_options.h>
#include <mowbite_msgs/blade.hpp>
#include <mowbite_msgs/msg/hardware_status.hpp>
#include <mowbite_msgs/msg/mqtt_publish.hpp>
#include <mowbite_msgs/msg/parts_use.hpp>
#include <mowbite_msgs/msg/robot_state.hpp>
#include <mowbite_msgs/msg/rpc_error.hpp>
#include <mowbite_msgs/msg/rpc_methods.hpp>
#include <mowbite_msgs/msg/rpc_request.hpp>
#include <mowbite_msgs/msg/rpc_response.hpp>
#include <mowbite_msgs/msg/schedule_notice.hpp>
#include <mowbite_msgs/msg/weather.hpp>
#include <mowbite_msgs/msg/weather_request.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/string.hpp>

#include "mowbite_hold/file_io.h"
#include "mowbite_hold/file_writer.h"
#include "mowbite_net/alarm_report.h"
#include "mowbite_net/counter.h"
#include "mowbite_net/http.h"
#include "mowbite_net/modem_ask.h"
#include "mowbite_net/notifier.h"
#include "mowbite_net/notify_config.h"
#include "mowbite_net/openmower.h"
#include "mowbite_net/outbox.h"
#include "mowbite_net/telegram.h"
#include "mowbite_net/texts.h"
#include "mowbite_net/weather.h"
#include "mowbite_time/quiet.h"
#include "mowbite_time/quiet_source.h"
#include "mowbite_watch/attach.h"

namespace mowbite_net {

namespace {

constexpr char kConfigFile[] = "notify.json";
constexpr char kStateFile[] = "notify-state.json";
constexpr char kLogFile[] = "notify-log.json";
constexpr char kCountFile[] = "count.json";
// s after the start before the first look at the count, and between two looks.
constexpr double kCountFirst = 600.0;
constexpr double kCountEvery = 3600.0;
constexpr size_t kMaxFileBytes = size_t{64} * 1024;
constexpr size_t kLogSize = 50;
// Of the picture of a report; the ntfy server takes 2 MB.
constexpr size_t kMaxReportBytes = 2000000;
constexpr size_t kWeatherQueue = 8;
constexpr char kSmsTopic[] = "mowbite/host/sms";
constexpr char kModemTopic[] = "mowbite/host/modem";
// notify.test calls that may wait; more are refused, so that they cannot hold up real pushes.
constexpr size_t kMaxTests = 4;
constexpr int kInvalidParams = -32602;

double MonotonicSeconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

double WallSeconds() {
  using namespace std::chrono;
  return duration<double>(system_clock::now().time_since_epoch()).count();
}

rclcpp::QoS LatchedQos(size_t depth) {
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().transient_local();
}

const std::vector<std::string>& NetMethods() {
  static const std::vector<std::string> methods = {
      "notify.get",    "notify.set",       "notify.test",       "notify.push_add", "notify.push_remove",
      "notify.sms_add", "notify.sms_remove", "notify.snooze", "notify.log",      "notify.telegram_begin",
      "notify.telegram_remove", "count.get", "count.set"};
  return methods;
}

// Offered while the updater says MowBite OS runs in OpenMower's place.
const std::vector<std::string>& OpenMowerMethods() {
  static const std::vector<std::string> methods = {"openmower.status", "openmower.back"};
  return methods;
}

// notify.json holds the token, so only the owner may read it.
bool WriteByName(const std::string& path, const std::string& text, std::string* error) {
  return std::filesystem::path(path).filename() == kConfigFile ? mowbite_hold::WriteFileOwnerOnly(path, text, error)
                                                               : mowbite_hold::WriteFileSafely(path, text, error);
}

}  // namespace

// The only node of the OS that talks to the internet, in a process of its own: the weather of open-meteo for the
// schedule (net/weather/request, net/weather), the pushes of notify.* to an ntfy topic and the phones signed up in
// MowBite with their reports of an alarm (alarm_report.h), the chat of a bot of Telegram (telegram.h), the SMS of
// notify.sms_* through the host (mowbite/host/sms), the count of mowers (count.*, counter.h) and the way back to
// OpenMower through the updater beside the OS (openmower.*, openmower.h; 127.0.0.1 only).
// Files in data_dir: notify.json (0600, holds the token and the numbers), notify-state.json, notify-log.json and
// count.json. Neither the token, an address of a phone, a whole number nor the id of the count goes into a log line;
// the token and the id into no answer.
class NetNode : public rclcpp::Node {
 public:
  explicit NetNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("mowbite_net", mowbite_component::StartupOnly(options)),
        data_dir_(declare_parameter("data_dir", std::string())),
        // Another server for the weather only in tests.
        weather_server_(declare_parameter("weather_server", std::string(kWeatherServer))),
        // Empty: no report in this start (simulations, tests); count.* still answer.
        count_url_(declare_parameter("count_url", std::string(kCountUrl))),
        // The name of the platform as its platform.yaml gives it.
        platform_(declare_parameter("journal_platform", std::string())),
        // Another server for the chat of Telegram only in tests.
        telegram_server_(declare_parameter("telegram_server", std::string(kTelegramServer))),
        // Empty: no look at an updater (mowers without one, simulations).
        updater_url_(declare_parameter("updater_url", std::string(kUpdaterUrl))),
        writer_(WriteByName, [this](const mowbite_hold::FileWriter::Done& done) {
          if (!done.ok) RCLCPP_ERROR(get_logger(), "Cannot write %s", done.path.c_str());
        }) {
    InitCurl();
    // Only simulations: pushes to the loopback, where the test servers listen.
    PushesOnTheMower() = declare_parameter("pushes_on_the_mower", false);
    Load();
    response_pub_ = create_publisher<mowbite_msgs::msg::RpcResponse>("bridge/rpc/response", 100);
    error_pub_ = create_publisher<mowbite_msgs::msg::RpcError>("bridge/rpc/error", 100);
    methods_pub_ = create_publisher<mowbite_msgs::msg::RpcMethods>("bridge/rpc/methods", LatchedQos(50));
    weather_pub_ = create_publisher<mowbite_msgs::msg::Weather>("net/weather", 10);
    publish_pub_ = create_publisher<mowbite_msgs::msg::MqttPublish>("bridge/publish", 100);
    quiet_source_ = std::make_unique<mowbite_time::QuietSource>(
        *this, [this](const mowbite_time::QuietFacts& facts, int64_t wall) {
          std::lock_guard<std::mutex> lock(mutex_);
          quiet_facts_ = facts;
          quiet_wall_ = wall;
        });
    request_sub_ = create_subscription<mowbite_msgs::msg::RpcRequest>(
        "bridge/rpc/request", 100, [this](const mowbite_msgs::msg::RpcRequest& msg) { OnRequest(msg); });
    publish_sub_ = create_subscription<mowbite_msgs::msg::MqttPublish>(
        "bridge/publish", 100, [this](const mowbite_msgs::msg::MqttPublish& msg) {
          if (msg.topic == "mowbite/hold") return OnHold(msg.payload);
          if (msg.topic != "events/json") return;
          const json event = json::parse(msg.payload, nullptr, false);
          const double mono = MonotonicSeconds();
          notifier_.OnEvent(event, mono);
          sms_notifier_.OnEvent(event, mono);
          Flush();
        });
    host_event_sub_ = create_subscription<std_msgs::msg::String>(
        "host/event", rclcpp::QoS(50), [this](const std_msgs::msg::String& msg) { OnHostEvent(msg.data); });
    alarm_sub_ = create_subscription<std_msgs::msg::String>(
        "logic/alarm", LatchedQos(1), [this](const std_msgs::msg::String& msg) { OnAlarm(msg.data); });
    report_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
        "camera/alarm_report", 1, [this](const sensor_msgs::msg::CompressedImage& msg) {
          if (msg.format != "jpeg" || msg.data.size() > kMaxReportBytes) return;
          std::lock_guard<std::mutex> lock(mutex_);
          report_plan_.OnPicture(std::string(msg.data.begin(), msg.data.end()));
        });
    alarm_timer_ = create_wall_timer(std::chrono::seconds(5), [this] {
      AskForModem();
      TellLink();
    });
    state_sub_ = create_subscription<mowbite_msgs::msg::RobotState>(
        "bridge/robot_state", 10, [this](const mowbite_msgs::msg::RobotState& msg) { OnState(msg); });
    hw_sub_ = create_subscription<mowbite_msgs::msg::HardwareStatus>(
        "hw/status", 1, [this](const mowbite_msgs::msg::HardwareStatus& msg) {
          std::lock_guard<std::mutex> lock(om_mutex_);
          hw_at_ = MonotonicSeconds();
          mower_.telemetry_ok = msg.telemetry_ok;
          mower_.blade_may_turn = mowbite_msgs::BladeMayTurn(msg);
          mower_.dock_contact = msg.dock_contact;
        });
    parts_sub_ = create_subscription<mowbite_msgs::msg::PartsUse>(
        "stats/parts", LatchedQos(1), [this](const mowbite_msgs::msg::PartsUse& msg) { OnParts(msg); });
    notice_sub_ = create_subscription<mowbite_msgs::msg::ScheduleNotice>(
        "schedule/notice", 20, [this](const mowbite_msgs::msg::ScheduleNotice& msg) {
          for (Notifier* notifier : {&notifier_, &sms_notifier_}) {
            if (msg.kind == mowbite_msgs::msg::ScheduleNotice::KIND_CHANGED) {
              notifier->OnScheduleChanged();
            } else {
              notifier->OnScheduleLogged(msg.what, msg.at);
            }
          }
          Flush();
        });
    weather_sub_ = create_subscription<mowbite_msgs::msg::WeatherRequest>(
        "net/weather/request", 10, [this](const mowbite_msgs::msg::WeatherRequest& msg) {
          std::lock_guard<std::mutex> lock(weather_mutex_);
          if (weather_queue_.size() >= kWeatherQueue) weather_queue_.pop_front();
          weather_queue_.push_back(msg);
          weather_wake_.notify_one();
        });
    PublishMethods(false);
    weather_thread_ = std::thread([this] { WeatherLoop(); });
    push_thread_ = std::thread([this] { PushLoop(); });
    report_thread_ = std::thread([this] { ReportLoop(); });
    if (count_url_.empty()) {
      RCLCPP_INFO(get_logger(), "Count: no report in this start (count_url empty)");
    } else {
      count_thread_ = std::thread([this] { CountLoop(); });
    }
    if (updater_url_.empty()) {
      RCLCPP_INFO(get_logger(), "OpenMower: no updater to look at (updater_url empty)");
    } else {
      updater_thread_ = std::thread([this] { UpdaterLoop(); });
    }
    watch_ = mowbite_watch::Attach(*this);
  }

  ~NetNode() override {
    // Under the mutexes of the waits, so that no thread checks stop_ and blocks right after the wake.
    {
      std::lock_guard<std::mutex> lock(mutex_);
      std::lock_guard<std::mutex> weather_lock(weather_mutex_);
      std::lock_guard<std::mutex> om_lock(om_mutex_);
      stop_ = true;
    }
    weather_wake_.notify_all();
    om_wake_.notify_all();
    push_wake_.notify_all();
    report_wake_.notify_all();
    count_wake_.notify_all();
    if (weather_thread_.joinable()) weather_thread_.join();
    if (push_thread_.joinable()) push_thread_.join();
    if (report_thread_.joinable()) report_thread_.join();
    if (count_thread_.joinable()) count_thread_.join();
    if (updater_thread_.joinable()) updater_thread_.join();
  }

 private:
  struct TestJob {
    std::string id;
    NotifyConfig config;
    std::optional<std::string> address;
  };

  struct LinkJob {
    std::string id;
    TelegramChat telegram;
  };

  // Maintenance told per part as it goes into notify-state.json.
  static json Told(const Notifier& notifier) {
    json told = json::object();
    for (const auto& [key, due] : notifier.maintenance_told()) told[key] = due;
    return told;
  }

  static std::map<std::string, double> Told(const json& state, const char* key) {
    std::map<std::string, double> told;
    const auto found = state.find(key);
    if (found == state.end() || !found->is_object()) return told;
    for (const auto& item : found->items()) {
      if (item.value().is_number()) told[item.key()] = item.value().get<double>();
    }
    return told;
  }

  std::string PathOf(const char* name) const { return (std::filesystem::path(data_dir_) / name).string(); }

  // The file, or null for none; one that cannot be read is logged and kept as <name>.bad for the user, since the next
  // change writes the defaults over it.
  json Read(const char* name) {
    if (data_dir_.empty()) return json();
    std::string text, error;
    const auto read = mowbite_hold::ReadSmallFile(PathOf(name), kMaxFileBytes, &text, &error);
    if (read == mowbite_hold::FileRead::kMissing) return json();
    if (read == mowbite_hold::FileRead::kText) {
      json value = json::parse(text, nullptr, false);
      if (!value.is_discarded()) return value;
    }
    RCLCPP_ERROR(get_logger(), "%s cannot be read (%s): kept as %s.bad, the defaults hold", name,
                 read == mowbite_hold::FileRead::kText ? "not valid JSON" : error.c_str(), name);
    KeepBad(name);
    return json();
  }

  // A copy for the user: the next change writes the file anew, without what was not read.
  void KeepBad(const char* name) {
    std::error_code ec;
    const std::string bad = PathOf(name) + ".bad";
    std::filesystem::copy_file(PathOf(name), bad, std::filesystem::copy_options::overwrite_existing, ec);
    if (!ec) {
      std::filesystem::permissions(bad, std::filesystem::perms::owner_read | std::filesystem::perms::owner_write, ec);
    }
  }

  void Write(const char* name, const json& value) {
    if (!data_dir_.empty()) writer_.Submit(PathOf(name), value.dump() + "\n");
  }

  void Load() {
    std::string error;
    config_ = ConfigFromJson(Read(kConfigFile), &error);
    config_.telegram.server = telegram_server_;
    if (!error.empty()) {
      RCLCPP_ERROR(get_logger(), "%s: %s; the defaults hold there, kept as %s.bad", kConfigFile, error.c_str(),
                   kConfigFile);
      KeepBad(kConfigFile);
    }
    const json state = Read(kStateFile);
    if (state.is_object()) {
      const auto snooze = state.find("snooze");
      snooze_ = snooze != state.end() && snooze->is_number_integer() ? snooze->get<int64_t>() : 0;
      notifier_.RestoreMaintenance(Told(state, "maintenance"));
      sms_notifier_.RestoreMaintenance(Told(state, "maintenance_sms"));
    }
    const json log = Read(kLogFile);
    if (log.is_array()) {
      for (const json& entry : log) {
        if (entry.is_object()) log_.push_back(entry);
      }
      while (log_.size() > kLogSize) log_.pop_front();
    }
    Rules();
    count_ = CountFromJson(Read(kCountFile));
    const char* count_off = std::getenv("MOWBITE_COUNT_OFF");  // NOLINT(concurrency-mt-unsafe): one thread so far
    // Where this cannot be stored it is off for this start, and again at the next.
    if (count_off && TakeCountOff(count_off, &count_)) Write(kCountFile, CountToJson(count_));
    RCLCPP_INFO(get_logger(), "Count %s", count_.enabled ? "on" : "off");
    RCLCPP_INFO(get_logger(), "Pushes %s: %s, %zu phone(s), %zu event(s), %zu SMS number(s)",
                config_.enabled ? "on" : "off", config_.topic.empty() ? "no topic" : "a topic", config_.pushes.size(),
                config_.events.size(), config_.sms.size());
  }

  // The notifier's view of config_ and snooze_; mutex_ held or the threads not yet started.
  void Rules() {
    NotifyRules rules;
    rules.lang = config_.lang;
    rules.name = config_.name;
    rules.events = std::set<std::string>(config_.events.begin(), config_.events.end());
    rules.remind_s = config_.remind * 60.0;
    rules.emergency_wait_s = config_.emergency_wait;
    rules.snooze_until = static_cast<double>(snooze_);
    notifier_.SetRules(rules);
    // The SMS: the events of all numbers, no reminders (each one costs).
    rules.events.clear();
    for (const SmsTarget& target : config_.sms) rules.events.insert(target.events.begin(), target.events.end());
    rules.remind_s = 0;
    sms_notifier_.SetRules(rules);
  }

  void SaveState() {
    Write(kStateFile, {{"schema", 1},
                       {"snooze", snooze_},
                       {"maintenance", Told(notifier_)},
                       {"maintenance_sms", Told(sms_notifier_)}});
  }

  void OnState(const mowbite_msgs::msg::RobotState& msg) {
    {
      std::lock_guard<std::mutex> lock(om_mutex_);
      state_at_ = MonotonicSeconds();
      mower_.state = msg.current_state;
      mower_.sub_state = msg.current_sub_state;
      mower_.emergency = msg.emergency;
    }
    StateView state;
    state.wall = WallSeconds();
    state.mono = MonotonicSeconds();
    state.state = msg.current_state;
    state.emergency = msg.emergency;
    state.charging = msg.is_charging;
    state.pose = msg.gps_percentage > 0;
    state.x = msg.pose_x;
    state.y = msg.pose_y;
    state.pause_reason = msg.pause_reason;
    state.pause_kind = msg.pause_kind;
    notifier_.OnState(state);
    sms_notifier_.OnState(state);
    Flush();
    RepeatAlarm(state.mono);
  }

  // mowbite/hold of the logic: {"until": unix s} while it holds, empty after.
  void OnHold(const std::string& text) {
    const json hold = json::parse(text, nullptr, false);
    std::lock_guard<std::mutex> lock(om_mutex_);
    mower_.hold_until = hold.is_object() && hold.contains("until") && hold["until"].is_number()
                            ? hold["until"].get<double>()
                            : 0.0;
  }

  // logic/alarm {state, since, mobile, report, position}: the position for the SMS of an alarm, the repeat while it is
  // taken, the modem of the host, and the reports.
  void OnAlarm(const std::string& text) {
    const json alarm = json::parse(text, nullptr, false);
    if (!alarm.is_object()) return;
    {
      std::lock_guard<std::mutex> lock(om_mutex_);
      mower_.alarm = alarm.contains("state") && alarm["state"].is_string() ? alarm["state"].get<std::string>() : "";
    }
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string state = alarm.value("state", "");
    alarm_position_.reset();
    const auto position = alarm.find("position");
    if (position != alarm.end() && position->is_object() && position->value("lat", json()).is_number() &&
        position->value("lon", json()).is_number()) {
      alarm_position_ = std::pair{(*position)["lat"].get<double>(), (*position)["lon"].get<double>()};
    }
    if (state != "taken") {
      alarm_repeat_at_.reset();
    } else if (!alarm_repeat_at_) {
      alarm_repeat_at_ = MonotonicSeconds() + kAlarmRepeatS;
    }
    alarm_mobile_ = alarm.value("mobile", json()) == json(true);
    AskForModemLocked();
    report_plan_.OnAlarm(alarm, MonotonicSeconds());
    if (!report_plan_.Active()) report_told_.reset();
    report_wake_.notify_one();
  }

  void AskForModem() {
    std::lock_guard<std::mutex> lock(mutex_);
    AskForModemLocked();
  }

  void AskForModemLocked() {
    const std::optional<int> seconds = modem_ask_.Next(alarm_mobile_, MonotonicSeconds());
    if (!seconds) return;
    mowbite_msgs::msg::MqttPublish msg;
    msg.topic = kModemTopic;
    msg.payload = json{{"seconds", *seconds}}.dump();
    msg.retain = false;
    publish_pub_->publish(msg);
  }

  // The SMS of an alarm that stays taken to the owners, every kAlarmRepeatS.
  void RepeatAlarm(double mono) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!alarm_repeat_at_ || mono < *alarm_repeat_at_) return;
    alarm_repeat_at_ = mono + kAlarmRepeatS;
    if (!config_.enabled) return;
    const std::string& lang = config_.lang;
    const std::string text =
        Say(lang, "alarm.taken.title") + ": " + Say(lang, "alarm.again", {{"n", MowerName(lang, config_.name)}});
    SendSms(AlarmRepeat(config_, text, alarm_position_));
  }

  void OnParts(const mowbite_msgs::msg::PartsUse& msg) {
    std::vector<PartView> parts;
    for (const auto& part : msg.parts) parts.push_back({part.key, part.used_h, part.due_h, part.due});
    const auto before = notifier_.maintenance_told();
    const auto sms_before = sms_notifier_.maintenance_told();
    notifier_.OnParts(parts);
    sms_notifier_.OnParts(parts);
    if (notifier_.maintenance_told() != before || sms_notifier_.maintenance_told() != sms_before) {
      std::lock_guard<std::mutex> lock(mutex_);
      SaveState();
    }
    Flush();
  }

  // The pushes of the notifier into the outbox, with the settings now (or before, for a change of them), and the SMS
  // of its own notifier to the host.
  void Flush(const std::optional<NotifyConfig>& before = std::nullopt) {
    const std::vector<Push> pushes = notifier_.Take();
    const std::vector<Push> sms = sms_notifier_.Take();
    if (pushes.empty() && sms.empty()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (config_.enabled) {
      const auto quiet = [this](const SmsTarget& target) { return QuietNow(target); };
      SendSms(SmsOf(sms, config_, quiet, alarm_position_));
    }
    const NotifyConfig& config = before ? *before : config_;
    if (pushes.empty() || !config.enabled || !config.stored ||
        (config.topic.empty() && config.pushes.empty() && !config.telegram.Linked())) {
      return;
    }
    const double t = WallSeconds(), mono = MonotonicSeconds();
    for (const Push& push : pushes) outbox_.Add(push, config, t, mono);
    push_wake_.notify_one();
  }

  // Whether the quiet time of a number holds now, in the time zone of the schedule; never without a safe clock.
  // mutex_ held.
  bool QuietNow(const SmsTarget& target) const {
    if (!target.quiet) return false;
    mowbite_time::QuietTime quiet;
    quiet.mode = mowbite_time::QuietMode::kTime;
    quiet.from = target.quiet->first;
    quiet.to = target.quiet->second;
    quiet.always = true;
    return mowbite_time::QuietAt(quiet, quiet_facts_, quiet_wall_).now;
  }

  // An event of the host, which comes over the bridge alone. No SMS tells that SMS fail.
  void OnHostEvent(const std::string& text) {
    const json event = json::parse(text, nullptr, false);
    if (!event.is_object()) return;
    const double mono = MonotonicSeconds();
    notifier_.OnEvent(event, mono);
    if (event.value("type", json()) == json("SMS")) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (NoteSmsResult(event, &log_)) Write(kLogFile, json(log_));
    } else {
      sms_notifier_.OnEvent(event, mono);
    }
    Flush();
  }

  // To the host, which sends them or not (its gates); into the log as handed over, until the host tells the outcome.
  // mutex_ held.
  void SendSms(const std::vector<Sms>& all) {
    if (all.empty()) return;
    for (Sms sms : all) {
      const int64_t t = static_cast<int64_t>(WallSeconds());
      sms.id = std::to_string(t) + "-" + std::to_string(++sms_count_);
      mowbite_msgs::msg::MqttPublish msg;
      msg.topic = kSmsTopic;
      msg.payload = SmsPayload(sms);
      msg.retain = false;
      publish_pub_->publish(msg);
      AddLog(SmsLogEntry(sms, t));
      RCLCPP_INFO(get_logger(), "SMS %s to %s handed to the host", sms.kind.c_str(), NumberTail(sms.number).c_str());
    }
    Write(kLogFile, json(log_));
  }

  void OnRequest(const mowbite_msgs::msg::RpcRequest& request) {
    const auto& methods = NetMethods();
    const auto& openmower = OpenMowerMethods();
    const std::string& method = request.method;
    const bool way_back = std::find(openmower.begin(), openmower.end(), method) != openmower.end();
    if (!way_back && std::find(methods.begin(), methods.end(), method) == methods.end()) return;
    const json params = request.params.empty() ? json() : json::parse(request.params, nullptr, false);
    if (params.is_discarded()) {
      Refuse(request.id, {"params", "type", "not valid JSON"});
      return;
    }
    if (method.rfind("count.", 0) == 0) {
      OnCount(request.id, method, params);
      return;
    }
    if (way_back) {
      OnOpenMower(request.id, method, params);
      return;
    }
    std::unique_lock<std::mutex> lock(mutex_);
    const NotifyConfig before = config_;
    NotifyConfig next = config_;
    std::optional<Rejection> bad;
    if (method == "notify.get") {
      // nothing to change
    } else if (method == "notify.set") {
      bad = ApplySet(params, &next);
    } else if (method == "notify.push_add") {
      bad = AddPush(params, &next);
    } else if (method == "notify.push_remove") {
      bad = RemovePush(params, &next);
    } else if (method == "notify.telegram_begin") {
      TelegramChat telegram = config_.telegram;
      bad = CheckTelegram(params, config_, &telegram.token);
      if (!bad && link_jobs_.size() >= kMaxTests) {
        bad = Rejection{"params", "range", "at most " + std::to_string(kMaxTests) + " wait at a time"};
      }
      if (!bad) {
        link_jobs_.push_back({request.id, telegram});
        report_wake_.notify_one();
        return;
      }
    } else if (method == "notify.telegram_remove") {
      bad = RemoveTelegram(params, &next);
      if (!bad) link_until_ = 0;
    } else if (method == "notify.sms_add") {
      bad = AddSms(params, &next);
    } else if (method == "notify.sms_remove") {
      bad = RemoveSms(params, &next);
    } else if (method == "notify.snooze") {
      int64_t seconds = 0;
      bad = CheckSnooze(params, &seconds);
      if (!bad) {
        snooze_ = seconds > 0 ? static_cast<int64_t>(WallSeconds()) + seconds : 0;
        Rules();
        SaveState();
      }
    } else if (method == "notify.log") {
      size_t limit = 0;
      bad = CheckLog(params, &limit);
      if (!bad) {
        json entries = json::array();
        for (auto it = log_.rbegin(); it != log_.rend() && entries.size() < limit; ++it) entries.push_back(*it);
        lock.unlock();
        Answer(request.id, entries);
        return;
      }
    } else {
      TestTarget target;
      bad = CheckTest(params, config_, &target);
      if (!bad && target.sms) {
        const std::string result = TestSms(target.only);
        lock.unlock();
        Answer(request.id, {{"result", result}});
        return;
      }
      if (!bad && tests_.size() >= kMaxTests) {
        bad = Rejection{"params", "range", "at most " + std::to_string(kMaxTests) + " tests wait at a time"};
      }
      if (!bad) {
        tests_.push_back({request.id, config_, target.only});
        push_wake_.notify_one();
        return;
      }
    }
    if (bad) {
      lock.unlock();
      Refuse(request.id, *bad);
      return;
    }
    const bool changed = next != before;
    if (changed) {
      config_ = next;
      Write(kConfigFile, ConfigToJson(config_));
      Rules();
      RCLCPP_INFO(get_logger(), "%s: pushes %s, %s, %zu phone(s), %zu event(s), %zu SMS number(s)", method.c_str(),
                  config_.enabled ? "on" : "off", config_.topic.empty() ? "no topic" : "a topic",
                  config_.pushes.size(), config_.events.size(), config_.sms.size());
    }
    const json answer = ConfigAnswer(config_, snooze_, link_until_ > 0 ? json(link_until_) : json());
    lock.unlock();
    // G13: whoever changes where the pushes go, the targets of before hear of it.
    if (changed && before.stored) {
      notifier_.OnNotifyChanged();
      Flush(before);
    }
    Answer(request.id, answer);
  }

  // The targets of before hear of a bot or a chat of Telegram that changed; the notifier belongs to this thread.
  void TellLink() {
    std::optional<NotifyConfig> before;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      before.swap(link_before_);
    }
    if (!before || !before->stored) return;
    notifier_.OnNotifyChanged();
    Flush(before);
  }

  // count.get, count.set: the state after the call, {enabled}.
  void OnCount(const std::string& id, const std::string& method, const json& params) {
    std::unique_lock<std::mutex> lock(mutex_);
    CountState next = count_;
    const std::optional<Rejection> bad = method == "count.get" ? CheckCountGet(params) : ApplyCountSet(params, &next);
    if (bad) {
      lock.unlock();
      Refuse(id, *bad);
      return;
    }
    if (next != count_) {
      count_ = next;
      Write(kCountFile, CountToJson(count_));
      RCLCPP_INFO(get_logger(), "%s: count %s", method.c_str(), count_.enabled ? "on" : "off");
    }
    const json answer = {{"enabled", count_.enabled}};
    lock.unlock();
    Answer(id, answer);
  }

  // A look every kCountEvery s from kCountFirst on (CountReport); a failure is logged without the id, not repeated.
  void CountLoop() {
    // The version of the image and the channel the updater gives the container.
    const char* revision = std::getenv("MOWBITE_OS_REVISION");
    const char* channel_set = std::getenv("MOWBITE_OS_CHANNEL");
    const std::string version = revision ? revision : "";
    const std::string channel = channel_set ? channel_set : "";
    double wait = kCountFirst;
    while (true) {
      std::optional<std::string> body;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        count_wake_.wait_for(lock, std::chrono::duration<double>(wait), [this] { return stop_.load(); });
        if (stop_) break;
        wait = kCountEvery;
        body = CountReport(&count_, UtcDay(static_cast<int64_t>(WallSeconds())), NewCountId, platform_, version,
                           channel, ServedApp());
        if (body) Write(kCountFile, CountToJson(count_));
      }
      if (!body) continue;
      // A handle per report: nothing of curl stays between two days.
      const HttpResult result = MakeCurlHttp()->Send({count_url_, {kJsonHeader}, *body});
      if (HttpOk(result.status)) {
        RCLCPP_INFO(get_logger(), "Count: reported");
      } else {
        RCLCPP_WARN(get_logger(), "Count: not sent (%s)", HttpWhy(result).c_str());
      }
    }
  }

  // The version of the app the web server serves, empty for none.
  static std::string ServedApp() {
    for (const char* root : kAppRoots) {
      std::error_code ec;
      if (!std::filesystem::is_directory(root, ec)) continue;
      std::string text, error;
      const std::string file = (std::filesystem::path(root) / "version.json").string();
      const auto read = mowbite_hold::ReadSmallFile(file, kMaxFileBytes, &text, &error);
      return read == mowbite_hold::FileRead::kText ? AppVersion(text) : "unknown";
    }
    return "";
  }

  void PublishMethods(bool way_back) {
    mowbite_msgs::msg::RpcMethods msg;
    msg.node_id = "mowbite_net";
    msg.methods = NetMethods();
    if (way_back) msg.methods.insert(msg.methods.end(), OpenMowerMethods().begin(), OpenMowerMethods().end());
    methods_pub_->publish(msg);
  }

  // openmower.status from the last look at the updater; openmower.back to the thread, one at a time.
  void OnOpenMower(const std::string& id, const std::string& method, const json& params) {
    if (const auto bad = CheckKeys(params, {}, true)) {
      Refuse(id, *bad);
      return;
    }
    std::unique_lock<std::mutex> lock(om_mutex_);
    if (method == "openmower.status") {
      const json status = updater_.status;
      lock.unlock();
      Answer(id, status);
      return;
    }
    if (updater_url_.empty()) {
      lock.unlock();
      RefuseBack(id, {"UPDATER", "No updater beside MowBite OS on this mower"});
      return;
    }
    if (back_id_) {
      lock.unlock();
      RefuseBack(id, {"SWITCHING", "openmower.back is on its way already"});
      return;
    }
    back_id_ = id;
    om_wake_.notify_one();
  }

  // A look every kUpdaterEvery s (kUpdaterSwitching while a switch goes on) and right before each openmower.back; the
  // methods follow whether the updater offers the way back.
  void UpdaterLoop() {
    std::unique_ptr<Http> http = MakeCurlHttp();
    double wait = 0.0;
    while (true) {
      std::optional<std::string> back;
      {
        std::unique_lock<std::mutex> lock(om_mutex_);
        om_wake_.wait_for(lock, std::chrono::duration<double>(wait),
                          [this] { return stop_.load() || back_id_.has_value(); });
        if (stop_) break;
        back = back_id_;
      }
      UpdaterView view = LookAtUpdater(*http);
      if (back) {
        if (Back(*http, *back, view)) view.switching = true;
        std::lock_guard<std::mutex> lock(om_mutex_);
        back_id_.reset();
      }
      wait = view.switching ? kUpdaterSwitching : kUpdaterEvery;
    }
  }

  UpdaterView LookAtUpdater(Http& http) {
    const HttpResult result = http.Send({updater_url_, {}, ""});
    UpdaterView view = HttpOk(result.status) ? ReadUpdater(result.body) : NoUpdater();
    bool offered_before = false;
    {
      std::lock_guard<std::mutex> lock(om_mutex_);
      offered_before = updater_.offered;
      updater_ = view;
    }
    if (view.offered != offered_before) {
      RCLCPP_INFO(get_logger(), "OpenMower: the way back is %s",
                  view.offered ? "offered, MowBite OS runs in OpenMower's place" : "not offered");
      PublishMethods(view.offered);
    }
    return view;
  }

  // The mower checked, then the updater asked; true when it took the switch.
  bool Back(Http& http, const std::string& id, const UpdaterView& view) {
    MowerView mower;
    {
      std::lock_guard<std::mutex> lock(om_mutex_);
      const double now = MonotonicSeconds();
      mower = mower_;
      mower.state_age = state_at_ < 0 ? -1.0 : now - state_at_;
      mower.hw_age = hw_at_ < 0 ? -1.0 : now - hw_at_;
      mower.now = WallSeconds();
    }
    std::optional<BackRefusal> refused = CheckBack(view, mower);
    if (!refused) {
      const HttpResult result = http.Send({updater_url_ + kUpdaterBackQuery, {kJsonHeader}, "{}"});
      refused = CheckBackAnswer(result.status, result.body);
      if (refused) {
        RCLCPP_WARN(get_logger(), "OpenMower: the updater did not take the switch (%s)", HttpWhy(result).c_str());
      }
    }
    if (refused) {
      RCLCPP_INFO(get_logger(), "openmower.back refused: %s", refused->message.c_str());
      RefuseBack(id, *refused);
      return false;
    }
    RCLCPP_INFO(get_logger(), "OpenMower: the updater took the switch back to OpenMower");
    Answer(id, {{"accepted", true}});
    const json details = {{"reason", "BACK"},
                          {"message", "The updater switches back to OpenMower"},
                          {"severity", "info"},
                          {"resume", "auto"}};
    mowbite_msgs::msg::MqttPublish event;
    event.topic = "events/json";
    event.payload = mowbite_bridge::BuildEvent("OPENMOWER_SWITCH", details, WallSeconds()).dump();
    publish_pub_->publish(event);
    return true;
  }

  void RefuseBack(const std::string& id, const BackRefusal& refusal) {
    const json fields = refusal.until > 0 ? json{{"until", static_cast<int64_t>(refusal.until)}} : json::object();
    RefuseAs(id, "OPENMOWER_REFUSED", refusal.reason, refusal.message, fields);
  }

  // event: one of the refusals of the catalog.
  void RefuseAs(const std::string& id, const char* event, const std::string& reason, const std::string& message,
                const json& fields = json::object()) {
    mowbite_msgs::msg::RpcError msg;
    msg.id = id;
    msg.code = mowbite_bridge::kInvalidRequest;
    msg.message = message;
    msg.data = mowbite_bridge::RefusalData(event, reason, message, fields).dump();
    error_pub_->publish(msg);
  }

  void Answer(const std::string& id, const json& result) {
    mowbite_msgs::msg::RpcResponse msg;
    msg.id = id;
    msg.result = result.dump();
    response_pub_->publish(msg);
  }

  void Refuse(const std::string& id, const Rejection& bad) {
    mowbite_msgs::msg::RpcError msg;
    msg.id = id;
    msg.code = kInvalidParams;
    msg.message = bad.field + ": " + bad.message;
    msg.data = json{{"field", bad.field}, {"reason", bad.reason}}.dump();
    error_pub_->publish(msg);
  }

  void WeatherLoop() {
    std::unique_ptr<Http> http = MakeCurlHttp();
    WeatherCache cache;
    while (!stop_) {
      mowbite_msgs::msg::WeatherRequest request;
      {
        std::unique_lock<std::mutex> lock(weather_mutex_);
        weather_wake_.wait(lock, [this] { return stop_ || !weather_queue_.empty(); });
        if (stop_) break;
        request = weather_queue_.front();
        weather_queue_.pop_front();
      }
      const int hours = std::clamp(request.hours, 1, kWeatherHours);
      double age = 0;
      std::optional<WeatherData> data = cache.Get(request.latitude, request.longitude, hours, MonotonicSeconds(), &age);
      if (!data && cache.MayFetch(MonotonicSeconds())) {
        const std::string url = WeatherUrl(weather_server_, request.latitude, request.longitude, kWeatherHours);
        const HttpResult result = http->Send({url, {}, ""});
        WeatherData fetched = result.status == 200 ? ParseWeather(result.body, kWeatherHours) : WeatherData();
        if (!fetched.ok) {
          RCLCPP_WARN(get_logger(), "Weather: no usable answer (%s)", HttpWhy(result).c_str());
        }
        cache.Fetched(request.latitude, request.longitude, kWeatherHours, MonotonicSeconds(), fetched);
        data = cache.Get(request.latitude, request.longitude, hours, MonotonicSeconds(), &age);
      }
      mowbite_msgs::msg::Weather answer;
      answer.id = request.id;
      if (data) {
        answer.ok = true;
        answer.age_s = age;
        answer.has_rain = data->has_rain;
        answer.rain_now_mm = data->rain_now_mm;
        answer.rain_hour_mm = data->rain_hour_mm;
        answer.has_temp = data->has_temp;
        answer.temp_c = data->temp_c;
      }
      weather_pub_->publish(answer);
    }
  }

  void PushLoop() {
    std::unique_ptr<Http> http = MakeCurlHttp();
    while (!stop_) {
      std::optional<TestJob> test;
      std::optional<Outbox::Item> item;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        const auto ready = [this] { return stop_ || !tests_.empty() || outbox_.Due(MonotonicSeconds()); };
        // Asleep until a push, a test or the next try of one that did not go through.
        if (const std::optional<double> next = outbox_.NextDue()) {
          push_wake_.wait_for(lock, std::chrono::duration<double>(std::max(0.0, *next - MonotonicSeconds())), ready);
        } else {
          push_wake_.wait(lock, ready);
        }
        if (stop_) break;
        // A push that is due goes before a test.
        if (outbox_.Due(MonotonicSeconds())) {
          item = outbox_.Take(MonotonicSeconds());
        } else if (!tests_.empty()) {
          test = tests_.front();
          tests_.pop_front();
        }
      }
      if (test) {
        RunTest(*http, *test);
      } else if (item) {
        const Delivery delivery =
            Deliver(*http, item->push, item->config, item->t, std::nullopt, Stopping(), item->to);
        std::lock_guard<std::mutex> lock(mutex_);
        // A push cut short by the stop is lost with the outbox, like the ones still waiting.
        if (!delivery.stopped) Logged(item->push, delivery.sent);
        Gone(delivery.gone);
        if (delivery.again) {
          item->to = delivery.retry;
          outbox_.Again(*item, MonotonicSeconds());
        }
      }
    }
  }

  // The reports of an alarm and the link to a chat of Telegram, in a thread of their own: a slow upload holds no push
  // back.
  void ReportLoop() {
    std::unique_ptr<Http> http = MakeCurlHttp();
    TelegramLink link;
    TelegramPin pin;
    while (true) {
      std::optional<ReportOutbox::Item> item;
      std::optional<LinkJob> job;
      NotifyConfig config;
      bool over = false;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        report_wake_.wait(lock, [this, &pin] {
          return stop_ || report_plan_.Active() || report_outbox_.size() > 0 || !link_jobs_.empty() ||
                 link_until_ > 0 || pin.message != 0;
        });
        report_wake_.wait_for(lock, std::chrono::seconds(1), [this] { return stop_ || !link_jobs_.empty(); });
        if (stop_) return;
        if (!link_jobs_.empty()) {
          job = link_jobs_.front();
          link_jobs_.pop_front();
        }
        if (link_until_ == 0) link.End();
        const double mono = MonotonicSeconds();
        if (auto report = report_plan_.Take(mono, static_cast<int64_t>(WallSeconds()))) {
          report_outbox_.Add(std::move(*report), ReportTargets(config_), mono);
        }
        item = report_outbox_.Take(mono);
        over = !report_plan_.Active() && !item && report_outbox_.size() == 0;
        config = config_;
      }
      if (job) BeginLink(*http, *job, &link);
      FollowLink(*http, &link);
      if (over) EndTelegramPin(*http, config.telegram, &pin);
      if (!item) continue;
      ReportDelivery delivery;
      try {
        delivery = DeliverReport(*http, config, &*item, &pin, MonotonicSeconds(), Stopping());
      } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "No report of the alarm: %s", error.what());
        continue;
      }
      if (delivery.stopped) return;
      std::lock_guard<std::mutex> lock(mutex_);
      // In notify.log once for each alarm, and when it changes.
      const bool sent = delivery.sent > 0;
      if (report_told_ != sent) {
        report_told_ = sent;
        Push entry;
        entry.kind = "alarm_report";
        entry.title = Say(config.lang, entry.kind);
        Logged(entry, sent);
      }
      Gone(delivery.gone);
      report_outbox_.Again(std::move(*item), MonotonicSeconds());
    }
  }

  // notify.telegram_begin: another bot ends the chat of the one before; the same one keeps it until the link is opened.
  void BeginLink(Http& http, const LinkJob& job, TelegramLink* link) {
    const std::string reason = link->Begin(http, job.telegram, MonotonicSeconds(), static_cast<int64_t>(WallSeconds()));
    if (!reason.empty()) {
      RefuseAs(job.id, "TELEGRAM_REFUSED", reason, "The bot was not set up");
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      link_until_ = link->until();
      if (config_.telegram.token != link->telegram().token) TakeTelegram(link->telegram());
    }
    Answer(job.id, {{"bot", link->telegram().bot}, {"link", link->link()}, {"until", link->until()}});
  }

  void FollowLink(Http& http, TelegramLink* link) {
    const std::optional<TelegramChat> chat = link->Poll(http, MonotonicSeconds());
    Push hello;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!link->Waits(MonotonicSeconds())) link_until_ = 0;
      if (!chat || config_.telegram.token != chat->token) return;
      TakeTelegram(*chat);
      const std::string name = MowerName(config_.lang, config_.name);
      hello.title = Say(config_.lang, "telegram.title", {{"n", name}});
      hello.message = Say(config_.lang, "telegram");
    }
    http.Send(TelegramPush(*chat, hello));
  }

  // mutex_ held.
  void TakeTelegram(const TelegramChat& telegram) {
    if (!link_before_) link_before_ = config_;
    config_.telegram = telegram;
    if (telegram.Linked()) config_.stored = true;
    Write(kConfigFile, ConfigToJson(config_));
    RCLCPP_INFO(get_logger(), "Telegram: a bot %s", telegram.Linked() ? "and its chat" : "without a chat yet");
  }

  void RunTest(Http& http, const TestJob& job) {
    Push push;
    push.kind = "test";
    push.tag = "seedling";
    push.path = "/settings/";
    push.title = Say(job.config.lang, "test.title");
    push.message = Say(job.config.lang, "test", {{"n", MowerName(job.config.lang, job.config.name)}});
    const Delivery delivery = Deliver(http, push, job.config, WallSeconds(), job.address, Stopping());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (delivery.targets && !delivery.stopped) Logged(push, delivery.sent);
      Gone(delivery.gone);
    }
    if (delivery.stopped) return;
    Answer(job.id, {{"result", !delivery.targets ? "no_target" : delivery.sent ? "sent" : "failed"}});
  }

  // notify.test {channel: sms}: the probe to one number or all, in their quiet time too; handed (sent) or no_target.
  // mutex_ held.
  std::string TestSms(const std::optional<std::string>& only) {
    const std::string& lang = config_.lang;
    const std::string text = Say(lang, "test.title") + ": " + Say(lang, "test", {{"n", MowerName(lang, config_.name)}});
    std::vector<Sms> all;
    for (const SmsTarget& target : config_.sms) {
      if (!only || target.number == *only) all.push_back({target.number, "test", "", text, target.owner, std::nullopt});
    }
    SendSms(all);
    return all.empty() ? "no_target" : "sent";
  }

  // For Deliver: whether the node is being stopped.
  std::function<bool()> Stopping() const {
    return [this] { return stop_.load(); };
  }

  // mutex_ held.
  void Logged(const Push& push, bool sent) {
    AddLog({{"t", static_cast<int64_t>(WallSeconds())}, {"sent", sent}, {"kind", push.kind}, {"title", push.title}});
    Write(kLogFile, json(log_));
  }

  // One entry of notify.log, the oldest dropped beyond kLogSize; the caller writes the file. mutex_ held.
  void AddLog(json entry) {
    log_.push_back(std::move(entry));
    while (log_.size() > kLogSize) log_.pop_front();
  }

  // Phones that are no longer signed up; mutex_ held.
  void Gone(const std::vector<std::string>& gone) {
    if (gone.empty()) return;
    for (const std::string& address : gone) DropPush(address, &config_);
    Write(kConfigFile, ConfigToJson(config_));
    RCLCPP_INFO(get_logger(), "%zu phone(s) no longer signed up, %zu left", gone.size(), config_.pushes.size());
  }

  const std::string data_dir_;
  const std::string weather_server_;
  const std::string count_url_;
  const std::string platform_;
  const std::string telegram_server_;
  const std::string updater_url_;
  mowbite_hold::FileWriter writer_;
  Notifier notifier_;
  Notifier sms_notifier_;

  std::mutex mutex_;  // config_, snooze_, log_, outbox_, tests_, count_, quiet_facts_, quiet_wall_, alarm_*,
                      // modem_ask_, report_*, link_*
  NotifyConfig config_;
  CountState count_;
  int64_t snooze_ = 0;
  std::deque<json> log_;
  // SMS handed over in this start, for their ids.
  uint64_t sms_count_ = 0;
  Outbox outbox_;
  std::deque<TestJob> tests_;
  mowbite_time::QuietFacts quiet_facts_;
  int64_t quiet_wall_ = 0;
  // Of logic/alarm: the last position (lat, lon) and, while taken, when its SMS repeats (mono).
  std::optional<std::pair<double, double>> alarm_position_;
  std::optional<double> alarm_repeat_at_;
  bool alarm_mobile_ = false;
  ModemAsk modem_ask_;
  ReportPlan report_plan_;
  ReportOutbox report_outbox_;
  // Whether the last report of this alarm reached a phone, as notify.log has it.
  std::optional<bool> report_told_;
  std::condition_variable report_wake_;
  // notify.telegram_begin on its way, the end of the link in unix s (0: none waits), and the settings from before a
  // change of it that TellLink has still to tell.
  std::deque<LinkJob> link_jobs_;
  int64_t link_until_ = 0;
  std::optional<NotifyConfig> link_before_;
  std::condition_variable push_wake_;
  std::condition_variable count_wake_;

  std::mutex weather_mutex_;
  std::deque<mowbite_msgs::msg::WeatherRequest> weather_queue_;
  std::condition_variable weather_wake_;

  std::mutex om_mutex_;  // updater_, mower_ (also alarm and hold), state_at_, hw_at_, back_id_
  UpdaterView updater_ = NoUpdater();
  MowerView mower_;
  // mono of the last robot_state and hw/status, negative before the first
  double state_at_ = -1.0;
  double hw_at_ = -1.0;
  std::optional<std::string> back_id_;  // the openmower.back the thread works on
  std::condition_variable om_wake_;

  std::atomic<bool> stop_{false};
  std::thread weather_thread_;
  std::thread push_thread_;
  std::thread report_thread_;
  std::thread count_thread_;
  std::thread updater_thread_;

  rclcpp::Publisher<mowbite_msgs::msg::RpcResponse>::SharedPtr response_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcError>::SharedPtr error_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::RpcMethods>::SharedPtr methods_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::Weather>::SharedPtr weather_pub_;
  rclcpp::Publisher<mowbite_msgs::msg::MqttPublish>::SharedPtr publish_pub_;
  std::unique_ptr<mowbite_time::QuietSource> quiet_source_;
  rclcpp::Subscription<mowbite_msgs::msg::RpcRequest>::SharedPtr request_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::MqttPublish>::SharedPtr publish_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr host_event_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr alarm_sub_;
  rclcpp::TimerBase::SharedPtr alarm_timer_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr report_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::RobotState>::SharedPtr state_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::HardwareStatus>::SharedPtr hw_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::PartsUse>::SharedPtr parts_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::ScheduleNotice>::SharedPtr notice_sub_;
  rclcpp::Subscription<mowbite_msgs::msg::WeatherRequest>::SharedPtr weather_sub_;
  std::unique_ptr<mowbite_watch::Attached> watch_;
};

}  // namespace mowbite_net

RCLCPP_COMPONENTS_REGISTER_NODE(mowbite_net::NetNode)
