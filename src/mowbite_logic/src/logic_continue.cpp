// Going on with the open job after charging, rain or heat (ContinuePart, G99).
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "mowbite_logic/continue_part.h"
#include "mowbite_time/sun.h"

namespace mowbite_logic {

namespace {

// Since when a condition holds without a break.
void Track(std::optional<double>* since, bool holds, double now) {
  if (!holds) {
    since->reset();
  } else if (!*since) {
    *since = now;
  }
}

std::string AfterOf(HomeReason reason) {
  if (reason == HomeReason::kRain) return "rain";
  return reason == HomeReason::kBatteryHot || reason == HomeReason::kMotorHot ? "heat" : "charge";
}

bool Has(const std::vector<HomeReason>& due, HomeReason reason) {
  return std::find(due.begin(), due.end(), reason) != due.end();
}

constexpr const char* kNotReleased = "the setup has not released starts without anyone there";

}  // namespace

void ContinuePart::SetSettings(CoreAccess core, bool on, double rain_delay_s) {
  on_ = on;
  rain_delay_ = rain_delay_s;
  if (!on) Stop(core, "setting");
}

void ContinuePart::SetReleased(CoreAccess core, bool released) {
  released_ = released;
  if (released) return;
  const auto phase = core.ContinuePhase();
  const Reason why("NOT_ALLOWED", kNotReleased);
  if (phase == RunPhase::kAnnouncing) {
    core.WithdrawRun("schedule");
    Refused(core, why);
  } else if (phase == RunPhase::kChecking) {
    core.RefuseDockCheck(why);
  }
}

bool ContinuePart::Begin(CoreAccess core, const std::vector<HomeReason>& due, ScheduleRun request,
                         std::optional<double> end_due) {
  wait_.reset();
  short_runs_ = mowed_s_ < kContinueShortRun ? short_runs_ + 1 : 0;
  // Without a reason of HomeWatch the sunset or the end of the plan sends the mower home.
  if (due.empty() || Has(due, HomeReason::kBatteryCritical)) return false;
  const auto no = [&core](const std::string& why) {
    core.Notify("The job is not continued by itself: " + why);
    return false;
  };
  if (!on_) return no("auto_continue is off");
  if (!released_) return no(kNotReleased);
  if (Has(due, HomeReason::kRain) && core.config().rain_mode == 3) return no("rain_mode 3 stays home after rain");
  if (short_runs_ >= kContinueShort) return no("mowed only briefly twice in a row");
  if (!core.clock_safe()) return no("the clock is not safe (" + core.clock_reason() + ")");
  double end = now_ + kContinueLongest;
  if (end_due) end = std::min(end, *end_due);
  // Without an end of its own any run waits by day only and until sunset, also one that may mow in the dark.
  const bool by_day = !request.dark_allowed || !end_due;
  if (by_day || request.until_sunset) {
    if (!core.datum()) return no("no datum for the sun");
    if (by_day && mowbite_time::SunElevation(core.datum()->first, core.datum()->second, now_ + core.clock_offset()) <
                      mowbite_time::kSunsetElevation) {
      return no("the sun is down");
    }
    // The deadline of the run lies up to 5 minutes after the sunset, when the next sunset is already tomorrow's.
    const auto sunset = core.SunsetDue() ? core.SunsetDue() : NextSunset(core, now_);
    if (sunset) end = std::min(end, *sunset);
  }
  if (end - kContinueRest <= now_) return no("too little time left before the end");
  Wait wait;
  wait.request = std::move(request);
  wait.end_due = end_due;
  wait.after = AfterOf(due.front());
  wait.since = now_;
  wait.until = end - kContinueRest;
  wait.rained = Has(due, HomeReason::kRain);
  wait_ = std::move(wait);
  WatchBattery(core);
  WatchHeat(core);
  core.Notify("The job goes on by itself later: waiting for " + wait_->after);
  core.effects().SetDue<ActionsChanged>(true);
  return true;
}

bool ContinuePart::Announcing(CoreAccess core) {
  return core.ContinuePhase() == RunPhase::kAnnouncing;
}

void ContinuePart::Watch(CoreAccess core, double now_s) {
  const bool mows = core.state() == State::kMowing && core.MowingPause() == 0 && core.LegMows();
  if (mows) mowed_s_ += now_s - now_;
  now_ = now_s;
  if (!wait_) return;
  if (core.emergency()) return Stop(core, "emergency");
  if (core.Held()) return Stop(core, "hold");
  Track(&wait_->off_since, core.state() == State::kIdle && !core.DockContact(), now_);
  if (wait_->off_since && now_ - *wait_->off_since >= kContinueOff) return Stop(core, "undocked");
  if (now_ > wait_->until && !core.ScheduleRuns()) return Stop(core, "end");
  WatchBattery(core);
  WatchHeat(core);
  WatchWeather(core);
}

void ContinuePart::WatchWeather(CoreAccess core) {
  const HardwareSnapshot& hw = core.hw();
  const bool wet = hw.telemetry_ok && hw.rain && core.config().rain_mode != 0;
  Track(&wait_->wet_since, wet, now_);
  Track(&wait_->dry_since, hw.telemetry_ok && !wet, now_);
  if (wet && now_ - *wait_->wet_since >= core.config().rain_check_seconds) wait_->rained = true;
  if (wait_->rained && core.config().rain_mode == 3) Stop(core, "rain");
}

void ContinuePart::WatchBattery(CoreFacts core) {
  const HardwareSnapshot& hw = core.hw();
  const ChargeConfig& charge = core.config().charge;
  const double level = hw.battery_ok && core.DockContact() ? hw.battery_percentage : 0.0;
  Track(&wait_->no_current_since, level >= charge.expected_below && -hw.battery_current < charge.current, now_);
  Track(&wait_->high_since, level >= std::max(charge.expected_below, kContinueFull), now_);
  if (!hw.battery_ok || hw.battery_percentage < charge.expected_below - kContinueDrop) wait_->full_at.reset();
  if (wait_->full_at) return;
  const bool charged = wait_->no_current_since && now_ - *wait_->no_current_since >= charge.lost_time;
  const bool high = wait_->high_since && now_ - *wait_->high_since >= kContinueHigh;
  if (charged || high) wait_->full_at = now_;
}

void ContinuePart::WatchHeat(CoreFacts core) {
  const HardwareSnapshot& hw = core.hw();
  const LogicConfig& config = core.config();
  const bool motor = !hw.blade.ok || hw.blade.temperature < config.motor_cold_temperature;
  const bool battery = config.battery_hot_temperature <= 0 ||
                       (hw.battery_ok && hw.battery_temperature <= config.battery_hot_temperature - kContinueCool);
  Track(&wait_->cool_at, hw.telemetry_ok && motor && battery, now_);
}

std::optional<double> ContinuePart::ReadyAt() const {
  if (!wait_ || !wait_->full_at || !wait_->cool_at || (wait_->rained && !wait_->dry_since)) return std::nullopt;
  double at = std::max({*wait_->full_at, *wait_->cool_at, wait_->next_try});
  if (wait_->rained) at = std::max(at, *wait_->dry_since + rain_delay_);
  return at;
}

std::string ContinuePart::For() const {
  if (wait_->rained && (!wait_->dry_since || now_ < *wait_->dry_since + rain_delay_)) return "rain";
  if (!wait_->cool_at) return "heat";
  return wait_->full_at ? wait_->after : "charge";
}

bool ContinuePart::Due(CoreFacts core, double now_s) const {
  const auto ready = ReadyAt();
  return ready && now_s >= *ready && now_s <= wait_->until && core.state() == State::kIdle && core.DockContact() &&
         core.Busy().empty() && !core.ScheduleRuns();
}

void ContinuePart::TryAgain(CoreAccess core, const Reason& why, double after_s) {
  wait_->next_try = now_ + after_s;
  // Each reason once, not every minute.
  if (std::exchange(wait_->told, why.code) != why.code) core.Notify("The job does not go on yet: " + why.message);
}

void ContinuePart::Start(CoreAccess core, const Reason& node_problem, double now_s) {
  now_ = std::max(now_, now_s);
  if (!Due(core, now_)) return;
  if (!core.job().Unfinished()) return Stop(core, "job");
  ScheduleRun run = wait_->request;
  // An area no longer on the map stays out instead of ending the wait for the others.
  for (const std::string& id : run.area_ids) {
    const bool out = std::find(run.pass_over.begin(), run.pass_over.end(), id) != run.pass_over.end();
    if (!out && !core.job().HasArea(id)) run.pass_over.push_back(id);
  }
  if (wait_->end_due) run.end_in_s = std::max<int64_t>(1, static_cast<int64_t>(*wait_->end_due - now_));
  Reason why = released_ ? core.RunProblem(run, now_) : Reason("NOT_ALLOWED", kNotReleased);
  if (why.empty()) why = node_problem;
  if (!why.empty()) return TryAgain(core, why, kContinueRetry);
  wait_->told.clear();
  core.AnnounceContinued(run, now_);
  core.AddEvent("CONTINUE_START",
                {{"after", wait_->after},
                 {"seconds", static_cast<int>(kAnnounceS)},
                 {"until", static_cast<int64_t>(std::llround(now_ + core.clock_offset() + kAnnounceS))},
                 {"severity", "info"},
                 {"resume", "auto"}});
  core.Notify("The job goes on in " + std::to_string(static_cast<int>(kAnnounceS)) + " s, after " + wait_->after);
}

void ContinuePart::Refused(CoreAccess core, const Reason& why) {
  if (wait_) TryAgain(core, why, kContinueRefused);
}

void ContinuePart::WatchAnnouncement(CoreAccess core) {
  if (!Announcing(core)) return;
  if (core.emergency()) return Stop(core, "emergency");
  if (core.Held()) return Stop(core, "hold");
  if (core.DockContact()) return;
  core.WithdrawRun("undocked");
  Refused(core, Reason("NOT_DOCKED", "the contact with the station ended during the announcement"));
}

Reason ContinuePart::Drop(CoreAccess core, const std::vector<std::string>& area_ids) {
  if (!wait_) return Reason("NOT_ALLOWED", "The run is no longer announced");
  const auto ids = core.job().TaskIds(wait_->request.area_ids);
  auto& out = wait_->request.pass_over;
  for (const std::string& id : area_ids.empty() ? ids : area_ids) {
    if (std::find(out.begin(), out.end(), id) == out.end()) out.push_back(id);
  }
  const bool left = std::any_of(ids.begin(), ids.end(), [&out](const std::string& id) {
    return std::find(out.begin(), out.end(), id) == out.end();
  });
  if (!left) {
    Stop(core, "schedule");
  } else if (Announcing(core)) {
    core.PassOver(out);
  }
  return {};
}

void ContinuePart::MakeRoom(CoreAccess core) {
  if (!Announcing(core)) return;
  core.WithdrawRun("schedule");
  if (wait_) wait_->next_try = now_ + kContinueRetry;
}

void ContinuePart::Stop(CoreAccess core, const std::string& source, bool plan) {
  if (!wait_) return;
  wait_.reset();
  core.AddEvent("CONTINUE_CANCELED",
                {{"source", source}, {"severity", "info"}, {"resume", plan ? "auto" : "user"}});
  core.Notify("The job is no longer continued by itself (" + source + ")");
  core.effects().SetDue<ActionsChanged>(true);
  const auto phase = core.ContinuePhase();
  if (phase == RunPhase::kAnnouncing) {
    core.WithdrawRun(source);
  } else if (phase == RunPhase::kChecking) {
    core.RefuseDockCheck(Reason("STOPPED", "The wait to go on ended"));
  }
}

void ContinuePart::OnState(CoreAccess core, State to) {
  const bool own = core.ContinuePhase().has_value();
  if (to == State::kMowing) {
    mowed_s_ = 0;
    if (!own) short_runs_ = 0;
  }
  if (!wait_ || to == State::kIdle || to == State::kDocking) return;
  if (!own) return Stop(core, "rpc");
  // On its way: from here on it is a run like any other.
  wait_.reset();
  core.effects().SetDue<ActionsChanged>(true);
}

std::optional<WaitingData> ContinuePart::Data(CoreFacts core) const {
  if (!wait_) return std::nullopt;
  const auto wall = [&core](double at) { return static_cast<int64_t>(std::llround(at + core.clock_offset())); };
  WaitingData data;
  data.what = For();
  data.since = wall(wait_->since);
  if (const auto ready = ReadyAt()) data.from = wall(*ready);
  data.until = wall(wait_->until);
  data.run_id = wait_->request.run_id;
  return data;
}

}  // namespace mowbite_logic
