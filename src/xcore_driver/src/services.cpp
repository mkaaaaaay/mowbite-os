#include "xcore_driver/services.h"

namespace xcore {

namespace {

Channel C(uint16_t id, const char* name, const char* type) {
  // The types are the literals of the tables below, each a known type.
  return Channel{id, name, *ParseValueType(type)};  // NOLINT(bugprone-unchecked-optional-access)
}

// A later version of a service in which the driver relies on the same channels.
ExpectedService SameChannels(ExpectedService s, uint32_t version) {
  s.version = version;
  return s;
}

}  // namespace

const ExpectedService& ExpectedEmergency() {
  static const ExpectedService s{"EmergencyService",
                                 2,
                                 {C(emergency::kInHighLevel, "high level emergency", "uint16_t[2]")},
                                 {C(emergency::kOutReason, "reason", "uint16_t")},
                                 {}};
  return s;
}

const ExpectedService& ExpectedDiffDrive(uint32_t version) {
  static const ExpectedService v1{
      "DiffDriveService",
      1,
      {C(diff_drive::kInTwist, "twist", "double[6]")},
      {C(diff_drive::kOutLeftStatus, "left esc status", "uint8_t"),
       C(diff_drive::kOutLeftTemperature, "left esc temperature", "float"),
       C(diff_drive::kOutLeftCurrent, "left esc current", "float"),
       C(diff_drive::kOutRightStatus, "right esc status", "uint8_t"),
       C(diff_drive::kOutRightTemperature, "right esc temperature", "float"),
       C(diff_drive::kOutRightCurrent, "right esc current", "float"), C(diff_drive::kOutTicks, "ticks", "uint32_t[2]")},
      {C(diff_drive::kRegTicksPerMeter, "ticks per meter", "double"),
       C(diff_drive::kRegWheelDistance, "wheel distance", "double")}};
  static const ExpectedService v2 = SameChannels(v1, 2);
  return version == 1 ? v1 : v2;
}

const ExpectedService& ExpectedMower(uint32_t version) {
  static const ExpectedService v2{"MowerService",
                                  2,
                                  {C(mower::kInSpeed, "speed", "float")},
                                  {C(mower::kOutStatus, "status", "uint8_t"), C(mower::kOutRain, "rain", "uint8_t"),
                                   C(mower::kOutRunning, "running", "uint8_t"),
                                   C(mower::kOutEscTemperature, "esc temperature", "float"),
                                   C(mower::kOutMotorTemperature, "motor temperature", "float"),
                                   C(mower::kOutCurrent, "current", "float"), C(mower::kOutRpm, "rpm", "float")},
                                  {}};
  static const ExpectedService v3 = SameChannels(v2, 3);
  return version == 2 ? v2 : v3;
}

const ExpectedService& ExpectedImu() {
  static const ExpectedService s{"ImuService",
                                 1,
                                 {},
                                 {C(imu::kOutAxes, "axes", "double[9]")},
                                 {C(imu::kRegAxisRemap, "axis remap", "int8_t[3]")}};
  return s;
}

const ExpectedService& ExpectedPower() {
  static const ExpectedService s{
      "PowerService",
      1,
      {C(power::kInChargingAllowed, "charging allowed", "uint8_t")},
      {C(power::kOutChargeVoltage, "charge voltage", "float"), C(power::kOutChargeCurrent, "charge current", "float"),
       C(power::kOutBatteryVoltage, "battery voltage", "float"),
       C(power::kOutChargingStatus, "charging status", "char[25]"),
       C(power::kOutChargerEnabled, "charger enabled", "uint8_t")},
      {C(power::kRegEmptyVoltage, "empty voltage", "float"), C(power::kRegFullVoltage, "full voltage", "float"),
       C(power::kRegCriticalLowVoltage, "critical low voltage", "float"),
       C(power::kRegCriticalHighVoltage, "critical high voltage", "float")}};
  return s;
}

const ExpectedService& ExpectedGps() {
  static const ExpectedService s{
      "GpsService",
      1,
      {C(gps::kInRtcm, "rtcm", "uint8_t[255]")},
      {C(gps::kOutPosition, "position", "double[3]"), C(gps::kOutHorizontalAccuracy, "horizontal accuracy", "double"),
       C(gps::kOutVerticalAccuracy, "vertical accuracy", "double"), C(gps::kOutFixType, "fix type", "char[10]"),
       C(gps::kOutMotionEnu, "motion enu", "double[3]")},
      {C(gps::kRegBaudrate, "baudrate", "uint32_t"), C(gps::kRegProtocol, "protocol", "uint8_t"),
       C(gps::kRegUart, "uart", "uint8_t")}};
  return s;
}

const ExpectedService& ExpectedInput() {
  static const ExpectedService s{"InputService",
                                 1,
                                 {},
                                 {C(input::kOutActive, "active", "uint64_t"), C(input::kOutEvent, "event", "uint8_t[2]")},
                                 {C(input::kRegConfigs, "configs", "blob")}};
  return s;
}

const ExpectedService& ExpectedMeta(uint32_t version) {
  static const ExpectedService v1{"MetaService", 1, {}, {}, {C(meta::kRegRobotFirmware, "robot firmware", "char[50]")}};
  static const ExpectedService v2 = SameChannels(v1, 2);
  return version == 1 ? v1 : v2;
}

const ExpectedService& ExpectedFile(uint32_t version) {
  static const ExpectedService v1{"FileService", 1, {}, {}, {}};
  static const ExpectedService v2{"FileService", 2, {}, {}, {}};
  return version == 1 ? v1 : v2;
}

const ExpectedService& ExpectedSound(uint32_t version) {
  static const ExpectedService v1{"SoundService",
                                  1,
                                  {C(sound::kInVolume, "volume", "uint8_t")},
                                  {},
                                  {C(sound::kRegDefinitions, "sound definitions", "blob")}};
  static const ExpectedService v2{"SoundService",
                                  2,
                                  {C(sound::kInVolume, "volume", "int8_t")},
                                  {},
                                  {C(sound::kRegDefinitions, "sound definitions", "blob")}};
  return version == 1 ? v1 : v2;
}

std::optional<SoundDialect> SoundDialectOf(uint32_t file_version) {
  if (file_version == 1) return SoundDialect{256, 128, false};
  if (file_version == 2) return SoundDialect{1024, 132, true};
  return std::nullopt;
}

std::string OwnSoundsJson() {
  return "{\"sounds\":{}}";
}

std::string QuietSoundsJson(uint32_t sound_version) {
  // The sounds with a default in the firmware, without BOOT_PING.
  static const char* const v1[] = {"BOOT_COMPLETE", "SUCCESS", "WARNING", "ERROR", "EMERGENCY", "LOW_BATTERY",
                                   "CHARGING_START", "CHARGING_DONE", "ROS_CONNECTED", "ROS_DISCONNECTED",
                                   "GPS_RTK_FIX", "GPS_RTK_LOST"};
  static const char* const v2[] = {"BOOT_COMPLETE", "SUCCESS", "WARNING", "ERROR", "EMERGENCY", "EMERGENCY_CLEARED",
                                   "ROS_CONNECTED", "ROS_DISCONNECTED", "GPS_RTK_FIX", "GPS_RTK_LOST",
                                   "AUTONOMOUS_NOTICE", "VOLUME_UP", "VOLUME_DOWN", "LOW_BATTERY", "CHARGING_START",
                                   "CHARGING_DONE"};
  const char* const* names = nullptr;
  size_t count = 0;
  if (sound_version == 1) {
    names = v1;
    count = sizeof(v1) / sizeof(v1[0]);
  } else if (sound_version == 2) {
    names = v2;
    count = sizeof(v2) / sizeof(v2[0]);
  } else {
    return "";
  }
  std::string json = "{\"sounds\":{";
  for (size_t i = 0; i < count; i++) {
    if (i) json += ",";
    json += std::string("\"") + names[i] +
            "\":{\"type\":\"TONE\",\"volume\":0,\"tone\":{\"freq\":1,\"duration_ms\":1}}";
  }
  return json + "}}";
}

const ExpectedService* ExpectedFor(uint16_t service_id, uint32_t announced_version) {
  switch (service_id) {
    case kEmergencyService:
      return &ExpectedEmergency();
    case kDiffDriveService:
      return &ExpectedDiffDrive(announced_version);
    case kMowerService:
      return &ExpectedMower(announced_version);
    case kImuService:
      return &ExpectedImu();
    case kPowerService:
      return &ExpectedPower();
    case kGpsService:
      return &ExpectedGps();
    case kInputService:
      return &ExpectedInput();
    case kMetaService:
      return &ExpectedMeta(announced_version);
    case kFileService:
      return &ExpectedFile(announced_version);
    case kSoundService:
      return &ExpectedSound(announced_version);
    default:
      return nullptr;
  }
}

const Channel* OptionalRegister(uint16_t service_id, uint16_t register_id) {
  static const Channel charge_voltage = C(power::kRegChargeVoltage, "charge voltage", "float");
  static const Channel termination_current = C(power::kRegTerminationCurrent, "termination current", "float");
  if (service_id != kPowerService) return nullptr;
  if (register_id == power::kRegChargeVoltage) return &charge_voltage;
  if (register_id == power::kRegTerminationCurrent) return &termination_current;
  return nullptr;
}

bool ForbiddenRegister(uint16_t service_id, uint16_t register_id) {
  return service_id == kPowerService && register_id == power::kRegOverrideChargeCurrentLimit;
}

}  // namespace xcore
