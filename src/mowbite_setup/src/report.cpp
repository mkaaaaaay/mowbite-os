// setup.export: what the setup found on this mower, as a file the owner can share.
#include "mowbite_setup/program.h"
#include "program_util.h"

namespace mowbite_setup {

using namespace util;

namespace {

// The fields of a result that name no port: its message stays out.
json ResultOf(const json& result) {
  if (!result.is_object()) return nullptr;
  json out = json::object();
  for (const char* key : {"ok", "reason", "part", "skip", "note", "t", "attempt", "firmware"}) {
    out[key] = result.value(key, json());
  }
  return out;
}

}  // namespace

json Program::Report(double wall) const {
  json choices = json::object();
  json steps = json::array();
  for (const Step& step : list_.steps) {
    if (!Shows(step)) continue;
    const Record& record = records_.at(step.id);
    const std::string answer = ChoiceOf(step);
    if (!answer.empty()) choices[step.id] = answer;
    json parts = json::array();
    for (size_t i = 0; i < step.parts.size(); ++i) {
      parts.push_back({{"id", step.parts[i].id}, {"state", RecordedPart(record.parts, i)}});
    }
    steps.push_back({{"id", step.id},
                     {"stage", step.stage},
                     {"check", step.check},
                     {"state", record.state},
                     {"attempt", record.attempt},
                     {"required", Required(step)},
                     {"result", ResultOf(record.result)},
                     {"values", record.values},
                     {"rounds", record.rounds},
                     {"parts", std::move(parts)}});
  }
  json firmware = json::array();
  for (const auto& [board, version] : capabilities_.firmware) {
    firmware.push_back({{"board", board}, {"version", version}});
  }
  json inputs = json::array();
  for (const Line& line : lines_) {
    if (!line.assigned) continue;
    inputs.push_back({{"line", line.name}, {"role", line.role}, {"active_high", line.active_high}});
  }
  json board;
  if (!capabilities_.board.empty()) {
    board = {{"type", capabilities_.board},
             {"variant", capabilities_.board_variant.empty() ? json() : json(capabilities_.board_variant)}};
  }
  json report = {{"schema", 1},
                 {"t", std::floor(wall)},
                 {"platform", platform_},
                 {"choices", std::move(choices)},
                 {"board", std::move(board)},
                 {"firmware", std::move(firmware)},
                 {"firmware_source", FirmwareSource()},
                 {"device_hash", capabilities_.device_hash},
                 {"os", software_},
                 {"api", mowbite_api::kApi},
                 {"catalog", list_.catalog},
                 {"complete", Complete()},
                 {"schedule_ready", ScheduleReady()},
                 {"safety", SafetyState()},
                 {"firmware_measure", MeasureCounts()},
                 {"inputs", std::move(inputs)},
                 {"steps", std::move(steps)}};
  return {{"name", "mowbite-setup-" + platform_ + "-" + UtcDate(wall) + ".json"}, {"report", std::move(report)}};
}

}  // namespace mowbite_setup
