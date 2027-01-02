# State of the mower hardware, published by the platform driver on hw/status at 10 Hz.
builtin_interfaces/Time stamp

# Emergency reason bits, numbered like EmergencyReason of OpenMower; own bits start at 1 << 13.
uint32 REASON_LATCH = 1
uint32 REASON_TIMEOUT_INPUTS = 2
uint32 REASON_STOP = 4
uint32 REASON_LIFT = 8
uint32 REASON_COLLISION = 32
uint32 REASON_HIGH_LEVEL = 128
uint32 REASON_FIRMWARE_INCOMPATIBLE = 4096
# Latched by mowbite_safety over hw/emergency: the body tilted beyond the limit, an autonomous drive with base_link
# outside of the allowed areas. STUCK is kept for the check of the wheels against GNSS.
uint32 REASON_TILT = 8192
uint32 REASON_FENCE = 16384
uint32 REASON_STUCK = 32768
# No IMU sample to forward to the MCU, whose tilt detection depends on it.
uint32 REASON_IMU_TIMEOUT = 65536
# The blade still turns after it was switched off.
uint32 REASON_MOWER_NOT_STOPPED = 131072
# Latched by the driver itself: a wheel turned against the drive command (after the stop, faster than any command,
# against its direction), another host talks to the board, the driver's own I/O stalled.
uint32 REASON_WHEEL_RUNAWAY = 262144
uint32 REASON_FOREIGN_HOST = 524288
uint32 REASON_DRIVER_STALL = 1048576
# Latched by mowbite_safety while <data_dir>/restart-hold.json is there: the hold after an unexpected restart.
uint32 REASON_UNEXPECTED_RESTART = 2097152
# The driver started with inputs.learn: it watches the candidate lines of the platform and none of them stops
# anything, so that the setup program sees which sensor is on which line (hw/inputs). No release ends it, only a start
# without inputs.learn.
uint32 REASON_INPUTS_LEARNING = 4194304
# The driver opened its port and heard no valid frame of its board since, for longer than its telemetry timeout:
# it has sent nothing there and sends nothing until one comes (a mower chosen wrong talks to no other board). Not
# latched: the first valid frame ends it; a port opened again starts it anew.
uint32 REASON_BOARD_NOT_HEARD = 8388608
# Latched by mowbite_safety for a stop over mowbite/stop, which needs no login, while the mower was not at rest.
uint32 REASON_REMOTE_STOP = 16777216

# Motion and blade are blocked by the driver: latched, stale telemetry or incompatible firmware.
bool emergency
# Stays until released over hw/emergency.
bool emergency_latched
# Reason bits while emergency is set, 0 otherwise. A cause that latched stays in it until the release.
uint32 emergency_reason
# Goes up with every reason that latches and is never 0 once one did; 0 for a driver that does not count. A release
# over hw/emergency with it is refused with LATCH_CHANGED when another reason latched since.
uint32 latch_count
# Sensor data from the hardware within the timeout of the driver.
bool telemetry_ok
# An update holds the mower (<data_dir>/hold.json, also one the driver cannot read) or a board has not proven its
# firmware yet (firmware-hold.json beside it): motion and blade are blocked without an emergency, charging goes on.
bool hold

# Live sensor flags, false without telemetry.
bool lift
bool stop
bool bumper
bool bumper_left
bool bumper_right
bool rain
# Debounced contact with the charging station; false also while the driver cannot tell (the Tron: no battery report
# for 3 s), then it refuses the blade as on the station.
bool dock_contact
# The contact as the last report had it, not debounced: a mower driving onto the station stops at the first one.
bool dock_contact_raw

# Wheels commanded to move.
bool moving

uint8 BLADE_OFF_NONE = 0
uint8 BLADE_OFF_REQUEST = 1
uint8 BLADE_OFF_LEASE_EXPIRED = 2
uint8 BLADE_OFF_BLOCKED = 3
uint8 BLADE_OFF_DOCK = 4
uint8 BLADE_OFF_RECONNECT = 5
# The blade motor reported a fault (stall, overload, over-current, ...).
uint8 BLADE_OFF_MOTOR_FAULT = 6
# Blade commanded on, and why it went off the last time. Whether the blade may still turn: BladeMayTurn of
# mowbite_msgs/blade.hpp, for every gate that needs it still.
bool blade_on
uint8 blade_off_reason

# Proven at rest, for the stop without a login: true only when the driver knows from fresh reports that the wheels
# (no drive command for the platform's stop time, each wheel below its still speed) or the blade (not commanded for
# its stop time, a fresh speed report below its still speed) stand. False when unknown, stale or not implemented.
bool wheels_at_rest
bool blade_at_rest

# The blade went off and may still run down: no report since has shown it below its still speed and its stop time is
# not over, or it was due to stand and nothing shows it. So a motor without a report does not count as at rest.
bool blade_runs_down

uint8 BATTERY_SOURCE_NONE = 0
uint8 BATTERY_SOURCE_BMS = 1
uint8 BATTERY_SOURCE_ESTIMATE = 2
# NONE while the battery report is missing or stale; the battery fields are 0 then.
uint8 battery_source
float32 battery_voltage
# Positive while discharging.
float32 battery_current
# 0-100
uint8 battery_percentage
int8 battery_temperature
# Raw error bits of the BMS, 0 without one.
uint32 battery_error_bits

MotorState blade_motor
MotorState left_motor
MotorState right_motor

# Messages on the hardware link, and those dropped for checksum, length or framing errors.
uint64 link_messages_ok
uint64 link_errors
