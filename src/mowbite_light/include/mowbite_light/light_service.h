#ifndef MOWBITE_LIGHT_LIGHT_SERVICE_H
#define MOWBITE_LIGHT_LIGHT_SERVICE_H

#include <optional>
#include <string>
#include <vector>

#include "mowbite_bridge/rpc_outcome.h"
#include "mowbite_light/effect.h"
#include "mowbite_time/quiet.h"

namespace mowbite_light {

// Longest light.preview in s.
constexpr double kMaxPreview = 10.0;
// Longest announcement of a start of the schedule the lights show, whatever its event says.
constexpr double kMaxAnnouncementS = 30.0;
// The ready signal of STOP shows at most this long after held, and this long after let go while the release runs.
constexpr double kStopReadyMaxS = 10.0;
constexpr double kStopReleasingS = 2.0;

// The STOP gesture as hw/button reports it.
enum class StopPress { kHeld, kLong, kCanceled };

using mowbite_bridge::RpcOutcome;

// The quiet time of the lights: the states dark (off) or dimmed to brightness % of their effect. An emergency, the
// ready signal of STOP, the announcement of a start and a preview show as ever.
struct LightQuiet {
  mowbite_time::QuietTime time;
  bool off = false;
  int brightness = 30;
  bool operator==(const LightQuiet& other) const {
    return time == other.time && off == other.off && brightness == other.brightness;
  }
};

struct LightConfig {
  size_t leds = 55;
  // Empty: the whole chain as one strip.
  std::vector<Strip> strips;
  // Of full scale per channel; the effects scale within it.
  double max_brightness = 0.47;
  double max_current_ma = 1200.0;
  // What one channel of an LED draws at 255.
  double ma_per_channel = 20.0;
  // Below this battery (0..1) IDLE shows BATTERY_LOW.
  double low_battery = 0.2;
  // Where the profile is kept; empty: only in memory.
  std::string profile_path;
};

// The lights of the mower without ROS: the profile per state and its file, the RPC methods light.*, a preview that
// ends by itself, and the emergency over all of it.
class LightService {
 public:
  explicit LightService(LightConfig config);

  // Reads the profile file; the defaults and why for one that is not usable, "" when it is fine or missing.
  std::string Load();

  static const std::vector<std::string>& Methods();
  // nullopt for a method of another node.
  std::optional<RpcOutcome> Call(const std::string& method, const Json& params, double now);

  void SetRobotState(const std::string& current_state, bool emergency, bool is_charging, double battery,
                     const std::string& sub_state = "");
  // The emergency of the driver (hw/status), which the logic tells only later; and robot_state too old to be
  // believed. Either shows as the emergency.
  void SetDriverEmergency(bool emergency) { driver_emergency_ = emergency; }
  void SetStateLost(bool lost) { state_lost_ = lost; }
  // The hold of an update in unix s, 0 for none: the profile is not changed meanwhile.
  void SetHold(int64_t until) { hold_until_ = until; }
  // What the quiet time needs and the wall clock (unix s); the node sets it once a second.
  void SetQuietFacts(const mowbite_time::QuietFacts& facts, int64_t wall);
  // SCHEDULE_START, CONTINUE_START, HOME_START and REMOTE_START show SCHEDULE_START for their seconds over every state
  // until their own CANCELED, a change of the state or an emergency; other events change nothing. REMOTE_START shows
  // the default one: the profile can be changed from away, a dark one would hide that the mower starts.
  void OnEvent(const Json& event, double now);
  // In an emergency held shows the ready signal over the emergency, long keeps it while the release runs, canceled
  // ends it; the end of the emergency ends it too.
  void OnStopPress(StopPress press, double now);
  // logic/alarm: the alarm flashes over everything but the ready signal of STOP and the code at the buttons, at most
  // kAlarmMaxS, and not once robot_state is lost; every press of the code goes dark for a moment.
  void OnAlarm(const Json& alarm, double now);

  // The colours of the chain at now (s), within max_brightness and max_current_ma; level shows the battery.
  std::vector<Rgb> Frame(double now);

  const Profile& profile() const { return profile_; }
  const LightQuiet& quiet() const { return quiet_; }

 private:
  RpcOutcome GetProfile() const;
  RpcOutcome SetProfile(const Json& params);
  RpcOutcome Preview(const Json& params, double now);
  RpcOutcome Reset();
  RpcOutcome SetQuiet(const Json& params);
  // Writes profile and quiet time to the file; "" or why not.
  std::string Store(const Profile& profile, const LightQuiet& quiet) const;
  RpcOutcome RefuseInHold() const;
  static constexpr double kAlarmMaxS = 3600;
  static constexpr double kPressDarkS = 0.15;
  // The effect of the code at now; nullopt without an entry.
  std::optional<Effect> CodeNow(double now) const;
  bool InEmergency() const { return emergency_ || driver_emergency_ || state_lost_; }

  LightConfig config_;
  Profile profile_;
  std::string state_ = "IDLE";
  std::string sub_state_;
  LightQuiet quiet_;
  mowbite_time::QuietClock quiet_clock_;
  bool emergency_ = false;
  bool driver_emergency_ = false;
  bool state_lost_ = false;
  int64_t hold_until_ = 0;
  bool charging_ = false;
  // 0..1 as robot_state gives it.
  double battery_ = 1.0;
  // Until when the announcement of a start shows, and the state it began in.
  std::optional<double> announce_until_;
  std::string announce_state_;
  // The event that cancels it.
  std::string announce_end_;
  // From away: the default effect, whatever the profile says.
  bool announce_fixed_ = false;
  // Until when the ready signal of STOP shows.
  std::optional<double> stop_ready_until_;
  std::optional<double> alarm_until_;
  std::string code_;
  int code_presses_ = 0;
  double code_dark_until_ = 0;
  std::optional<Effect> preview_;
  double preview_until_ = 0;
  unsigned previews_ = 0;
  // What is shown and since when, so that every effect starts at its beginning.
  std::string shown_;
  double shown_since_ = 0;
};

}  // namespace mowbite_light

#endif  // MOWBITE_LIGHT_LIGHT_SERVICE_H
