# Adding a mower

MowBite OS talks to mower hardware exclusively through the `hw/*` interface contract. To add a new mower, you build:

1. a hardware driver (section 1),
2. a fake board for simulation and a driver contract test case (section 2),
3. a platform package with dimensions, configuration values, launch hooks, and setup steps (section 3),
4. a deployment method for the mower (section 4),
5. a safety measurement on the real machine (section 5).

Logic, path follower, safety filter, map, planner, bridge, app, and the core launch stack stay unchanged: no core code
branches on a platform name. Outside your own packages, you only add entries to shared lists: a new emergency bit in the
catalog (1.4), the fake board and contract case in `mowbite_sim` (2), and your platform in the tests that enumerate
platforms (3.6). `tron.launch.py` and `nx60i.launch.py` in `mowbite_bringup` are thin launch files pinned to a single
platform.

Existing drivers: `tron_mcu` (Airseekers Tron: serial MCU, with GNSS, IMU, and the top buttons as separate nodes) and
`xcore_driver` (YardForce NX60i: OpenMower v2 board over Ethernet, forwarding IMU and GNSS). `om_v1_board` (OpenMower v1
board) and `xesc_link` (VESC and xESC2040) contain protocol codecs without a ROS node yet. Start from whichever driver
is closest to your hardware.

Two rules apply throughout:

- Measure before you trust. Any value copied from another mower is an assumption and must be marked in your config (for
  example, the NX60i config marks borrowed values with `"Of the Tron"`). The safety measurement settles that list.
- Nothing grows without bounds. Every log, recording, and cache needs limits in both days and MB.

---

## 1. Driver

### 1.1 Build rules

- One package, its own process: a crash in another node must leave the driver's watchdog running.
- Keep protocol code ROS-free in its own library with GoogleTest unit tests; keep the ROS node itself thin. Build with
  zero compiler warnings and clean under the repo's `.clang-tidy`.
- Register the node with `mowbite_component_register` (not `rclcpp_components_register_node`) and pass
  `mowbite_component::StartupOnly(options)` to the `rclcpp::Node` constructor (as `tron_mcu` does). Parameters are read
  once at startup, with no runtime parameter services.
- Use `mowbite_serial` for serial ports: `SerialPort` (raw 8N1, exclusive access) and `ProcessesUsing` (check that no
  other process holds the port before opening it). `cobs.h` (COBS framing with CRC-16) and `bytes.h` (byte-order
  helpers) handle framing so your codec only deals with your board's payload fields.
- Watchdogs: call `mowbite_watch::Attach(*this, 2.0)` for the executor and attach a `Watch` with the same 2.0 s limit to
  the I/O thread, checking in on every loop iteration (use a read timeout so an idle port still checks in). A stalled
  thread ends the process with exit code 86, and the launch supervisor restarts the driver latched.

### 1.2 Interface

| Direction | Name | Type |
|---|---|---|
| publishes, latched | `hw/capabilities` | `mowbite_msgs/HardwareCapabilities` |
| publishes | `hw/status` | `mowbite_msgs/HardwareStatus` |
| publishes | `hw/wheel_odom` | `geometry_msgs/TwistStamped` |
| subscribes | `hw/cmd_vel` | `geometry_msgs/Twist` |
| service | `hw/emergency` | `mowbite_msgs/SetEmergency` |
| service | `hw/blade` | `mowbite_msgs/SetBlade` |
| service | `hw/charge` | `mowbite_msgs/SetCharge` |
| publishes | `imu/data` | `sensor_msgs/Imu` |
| publishes | `gps/absolute_pose` | `mowbite_msgs/GnssFix` |
| publishes | `gps/quality` | `mowbite_msgs/GnssQuality` |
| publishes, latched | `gps/datum` | `sensor_msgs/NavSatFix` |
| publishes, latched, optional | `gps/board_firmware` | `std_msgs/String` (version of a GNSS board with firmware of its own, as `0.9.50`; never sent while unknown) |
| subscribes, latched | `map/datum` | `sensor_msgs/NavSatFix` |
| publishes | `gnss/gga` | `std_msgs/String` (for the NTRIP caster) |
| subscribes | `gnss/rtcm` | `mowbite_msgs/Rtcm` |
| publishes, latched | `bridge/params` | `std_msgs/String` (GNSS node: datum for the app) |
| subscribes, optional | `imu/data` | `sensor_msgs/Imu` (for a board that needs the host IMU; Tron: `send_imu`) |
| publishes, optional | `hw/button` | `mowbite_msgs/ButtonEvent` (reliable, never latched) |
| publishes, latched, optional | `hw/inputs` | `mowbite_msgs/HardwareInputs` |
| service, optional | `hw/silence` | `mowbite_msgs/SilenceDriver` |
| service, optional | `hw/end` | `mowbite_msgs/EndDriver` |
| publishes, optional | `hw/link_stats` | `mowbite_msgs/LinkStats` |
| publishes, latched, optional | `bridge/sensor_info` | `mowbite_msgs/SensorSpec` |
| publishes, optional | `bridge/sensor_value` | `mowbite_msgs/SensorValue` |
| subscribes, optional | `setup/motion` | `mowbite_msgs/SetupMotion` (for `hw/silence`, `hw/end`) |
| subscribes, optional | `setup/firmware_measure` | `mowbite_msgs/FirmwareMeasure` |
| publishes, latched, optional | `hw/sound/state` | `mowbite_msgs/SoundState` |
| service, optional | `hw/sound/put`, `hw/sound/remove` | `mowbite_msgs/SoundFile` |
| subscribes, optional | `hw/sound/play` | `mowbite_msgs/SoundPlay` |
| subscribes, optional | `hw/sound/tone` | `mowbite_msgs/SoundTone` |
| subscribes, optional | `hw/sound/stop` | `std_msgs/Empty` |
| subscribes, latched, optional | `hw/sound/firmware_sounds` | `std_msgs/String` |

Field definitions are in the message files of `mowbite_msgs`. Topics for other platform processes (dock marker, cameras,
obstacle sensors) are listed in the table at the start of section 6. Battery, charging, blade, drive, and position
values reach the app from `hw/status` via the logic; a driver must not publish them again separately.

Rates and content: publish `hw/status` at about 10 Hz and `imu/data` without gaps; the safety filter stops all motion
after 1.0 s without `hw/status` or 0.5 s without an IMU sample. `imu/data` uses `base_link` axes; if orientation is not
provided, set `orientation_covariance[0]` below 0 so tilt is derived from gravity. Publish `linear_acceleration` raw and
with gravity: the sensors `accel` and `accel_peak` show shocks from it, a filter would hide them. Report `RTK_FIXED`
only with fresh corrections from the expected source, otherwise `RTK_FLOAT`.

### 1.3 Safety duties (every driver)

- **Port handling (listen first):** Open the port only when no other process holds it. After opening, send nothing (not
  even a heartbeat) until a valid frame arrives from the board. If none arrives before the telemetry timeout, report
  `BOARD_NOT_HEARD` (unlatched, cleared by the first valid frame). Reopening the port restarts this wait. Passive
  receivers, such as the Tron GNSS, wait for a valid line before transmitting.
- **Drive commands:** Forward `hw/cmd_vel` to the board as it arrives, clamped to `max_linear_speed` and
  `max_angular_speed` from `hw/capabilities`, at most one frame every 100 ms. If no `hw/cmd_vel` arrives within
  `cmd_vel_timeout` (0.5 s at most), send three zero-velocity frames 100 ms apart, then stop sending. Never rely on
  heartbeats or a board timeout to stop the mower (the Tron keeps a setpoint for about 3.6 s without the host).
- **Bumper:** Where the board reports a touched bumper only after a delay of its own, the driver holds the wheels itself
  at the first contact and for 0.3 s after it, without an emergency; setpoints that lead away from it pass, and the
  third touch within 5 s latches `COLLISION`, as short ones never reach the delay of the board (`xcore_driver`).
- **Initial speed limits:** Cap `max_linear_speed` at 0.3 m/s and `max_angular_speed` at 0.3 rad/s until driving tests
  on the mower confirm higher values.
- **Blade control:** Enable the blade only with an active lease (`lease_s` greater than 0 and at most
  `blade_lease_max_s`). When the lease expires, send the blade-off command at least three times. Refuse `speed_percent`
  above 100 and cutting heights outside the limits published in `hw/capabilities`. Never enable the blade while an
  emergency is latched; such a refusal carries the emergency bits of `hw/status` in `emergency_reason`, while any other
  refusal sets `emergency_reason` to 0.
- **Blade height control (optional):** When advertising `blade_height_control`, publish the height limits and the
  default cutting height used for `height_mm` 0 (`blade_height_default_mm`). The logic sends `mow_height_mm` on every
  blade start and immediately whenever the value changes, so the board must accept height changes while the blade is
  running. Without `blade_height_control`, the logic always sends 0.
- **Blade motor fault (stall, overload, over-current):** Shut the blade off with `BLADE_OFF_MOTOR_FAULT` and reject
  further blade requests, naming the fault, until a board report arrives without a fault. Do not raise an emergency for
  this. If the board faults on an enable shortly after a disable, accept the request but send the enable only with the
  first renewal after the run-down, so that a logic that died meanwhile starts nothing, and drop it when the request
  ends meanwhile (`tron_mcu`: `blade_restart`).
- **Charging (`hw/charge`):** `on: false` stops charging immediately and keeps it off until `on: true` arrives or
  contact is lost. `host_charge_control` indicates whether the host controls charging or the board charges on its own; a
  driver without `charge_stop` in `hw/capabilities` replies with `success: false`.
- **Stop frames:** At every startup and after every port reconnect, the board's state is unknown; once the board is
  heard, send stop and blade-off frames regardless of latch state. Send a stop frame both before and after every frame
  that clears a latched sensor on the board. On process shutdown, send stop and blade-off frames several times (send
  nothing if the board was never heard; while on the charging contacts, send stop frames only if the mower was driving).
  If the board reports wheel speeds or blade RPM, verify after every stop that they come to rest; if the wheels still
  turn after `wheel_stop_time` or the blade after `blade_stop_time`, latch `MOWER_NOT_STOPPED` and send stop or
  blade-off frames again. Missing reports are no proof of rest: while the rest of the board still talks, treat them as
  if it still turned, and switch a running blade off.
- **Current at rest:** If a drive board keeps holding current against a load at rest (a wheel pressed into the station),
  release it with a single stop and clear, limited in number and never as a keep-alive (`tron_mcu`: `drive_hold_*`).
  Only on the station: on a slope the same current may be what holds the mower.
- **Restart behavior:** A restarted driver must start latched (`start_latched`).
- **Hold (`hold_file`):** Read the hold file configured via the `hold_file` parameter (`mowbite_hold/hold.h`; an
  unreadable file also counts as held). While held, set `hold` in `hw/status` and refuse drive and blade requests
  without raising an emergency (the refusal text must include `"held"`, with `emergency_reason` 0); charging continues
  normally. `HoldWatch` also reads the firmware hold, `firmware-hold.json` in the same directory: it means that the
  firmware of a board is not finished, has no end in time, and holds in the same way for as long as the file exists.
  STOP and the other inputs must keep reporting meanwhile, because pressing and releasing STOP is part of its proof.
- **Startup window:** Until the first sample of a required sensor or the first board version report arrives, the driver
  may reject drive and blade requests without triggering an emergency, up to a fixed startup timeout (`tron_mcu`:
  `imu_start_timeout`, 3 s for the version). After that timeout, the driver must either accept requests or report an
  emergency; a mismatched version is reported immediately.
- **Board firmware checks:** The platform config lists the board firmware versions the driver was measured with
  (`tron_mcu`: `cutter_firmware`, `chassis_firmware`). Report each board's firmware in `firmware` of `hw/capabilities`
  (empty until known, then republished). Any other version latches `FIRMWARE_INCOMPATIBLE` and blocks drive and blade (a
  later matching report still requires a release); an empty list skips the check for that board. Set `firmware_source`
  in `hw/capabilities` to empty (not all boards have reported yet), `listed`, `older` (update required first),
  `measured`, or `none`. Older firmware owners may measure is named pair by pair (`tron_mcu`: `measurable_firmware`) and
  reports `none`; name a pair only after comparing its board programs with the measured ones. A driver that only checks
  the major version (`xcore_driver`) leaves `firmware_source` empty; the OS then only records a notice when firmware
  differs (section 5).
- **Safety measurement values:** Read the parameters `safety_measurement_date` and `failsafe_without_host` and publish
  them in `hw/capabilities` (`safety_measurement_date`, `failsafe_without_host_s`). The `summary` setup step writes them
  and verifies them after a restart (section 5); either both are set or neither is set (contract case `a`).
- **GNSS datum:** The GNSS node reads the datum from `datum_lat`, `datum_long`, and `datum_height` (`platform.py`
  appends `start.datum` after the parameter files, as both existing platforms do) and publishes it on `bridge/params`
  for the app. Updated datums arrive latched on `map/datum`: publish poses in the new datum, and republish `gps/datum`
  and `bridge/params`. Poses, headings, and velocities are in the UTM grid of the datum's zone, less the datum: convert
  with `mowbite_gnss::LocalFrame` (`ToMap`, `TrueToMap`, `convergence()` for a heading the receiver gives by true
  north). Grid north is up to about 3° off true north, so test away from the central meridian of the zone (the
  simulation runs at 6.1° E). Without a datum, publish no poses, but continue publishing `gps/quality` with every
  solution (fix type, accuracy, and coordinates).
- **Owner-measured firmware (optional):** The driver hashes a device ID (`device_hash`) and only accepts a
  `measured_firmware` pair matching that hash. While `setup/firmware_measure` is active (at most 0.5 s old, naming the
  exact reported firmware and the driver's own `device_hash`), a `none` firmware version is allowed to drive slowly
  (`tron_mcu`: 0.1 m/s per wheel) and run the blade. As soon as those conditions no longer hold, the driver stops the
  wheels, turns the blade off, and re-latches `FIRMWARE_INCOMPATIBLE`. While active and fresh, the board's stop latch is
  not cleared automatically, only once per increment of `clear_seq` after wheels and blade are stationary. Publish link
  statistics on `hw/link_stats` (required by the `firmware` setup step).

### 1.4 Emergency handling and release

- Emergency reason bits follow the `REASON_*` definitions in `HardwareStatus.msg` (OpenMower numbering, with MowBite's
  own bits starting at `1 << 13`). Stop button and lift remain latched until explicitly released. The host latches only
  its own bits (`kHostLatchReasons` in `mowbite_hold/restart.h`); reject any latch request carrying other bits with the
  exact text `kHostLatchRefusal` (contract case `j`).
- A release waits through a short confirmation window for the active flags to drop; if a new reason appears during that
  window, the release aborts without clearing the latch.
- `latch_count` in `hw/status` increments with every latching reason and is never 0 once any reason has latched. A
  release request carrying an outdated `latch_count` is rejected with `LATCH_CHANGED`. The app releases with the count
  of the `robot_state` the user saw (its `mark`). A release with `latch_count` 0 skips that check (Home Assistant, a
  client without `mark`); a driver that leaves `latch_count` at 0 receives no automated releases from setup.
- Register any new emergency bit in `EmergencyBits()` in `mowbite_api/src/catalog.cpp` as the next bit (its bit index is
  its position in the list, paired with a description), increment the expected count in `test_catalog.cpp`, and bump
  `kApi`, since emergency bits are part of the API schema. A bit that only indicates a component went silent or timed
  out goes into `symptoms` in `ClassifiedBits()`; all others count as `cause`, and the stop book explains stops using
  `cause` bits only. `test_catalog.cpp` checks every constant named `kReason<Name>` or `kEmergency<Name> = 1u << n`, as
  well as every `k<Name> = 1u << n` inside `namespace reason`, against the catalog; give board-internal protocol bits a
  different prefix outside such a namespace (for example `kBoardEmergencyStop`).
- `wheels_at_rest` and `blade_at_rest` in `hw/status` (optional) prove from fresh reports and platform stop times that
  the wheels and blade are stationary. A stop on `mowbite/stop` latches unless both flags are true (alongside a fresh
  `hw/status`, a blade that may not turn, idle logic, no active drive commands, and no moving setup step), so drivers
  that leave them false latch on every such stop, even while docked. After a reconnect, both remain false until fresh
  reports arrive (`tron_mcu`: `wheel_stop_time`, `wheel_still_speed`, `blade_stop_time`, `blade_still_rpm`).
- `blade_runs_down` in `hw/status` is true from the blade's off until a fresh report shows it below its still speed or
  its stop time is over, and while a blade that should stand counts as not stopped. Without it a motor that does not
  report right after an off counts as at rest, and reversing or a close approach may begin too early.
- `blade_allowed` in `hw/capabilities` is true when `hw/blade` will accept an enable request (`allow_blade`, false in
  `read_only` mode). While it is false or has not arrived yet, mowing with the blade is rejected with
  `BLADE_NOT_RELEASED`. The `blade` setup step writes `allow_blade`.

### 1.5 Optional driver features

- **Per-input reporting (`hw/inputs`):** Lists each safety input, latched and republished on every change: `name`,
  `role`, `reason` (stop, lift, or collision), `active`, `assigned`, `held` (true when the board keeps the input active
  until release), `active_high`, and `delay_ms`. Setup uses this to verify every individual contact so a dead switch in
  a redundant pair is caught. A driver that counts and holds an input must set `held`, otherwise setup waits forever for
  the input to clear. Report an input state together with or before the emergency it triggers. For dynamic input
  learning, see the next item and `inputs_assign` (section 3.6).
- **Input learning (drivers with configurable input tables, e.g. `xcore_driver`):** Accept the input table as parallel
  lists with one entry per line (`inputs.gpio_lines`, `inputs.gpio_active_high`, `inputs.gpio_reasons` with `stop`,
  `lift`, or `collision`, `inputs.gpio_delays_ms`, and `inputs.gpio_roles` using `none` for empty entries; names defined
  in `mowbite_api/setup.h`), plus `inputs.learn` and the driver's own `inputs.candidates` (lines a sensor can be wired
  to; learning fails if empty). When started with `inputs.learn`, the driver monitors the candidates instead of the
  table, none of them stops the mower, and it holds the `INPUTS_LEARNING` emergency, which no release clears (replied
  with `LEARNING`), ensuring nothing moves until restarted without learning mode. Any other reasons latched meanwhile
  (such as tilt while lifted) clear via normal checks. On `hw/inputs`, report candidates with `learning: true`,
  `assigned: false`, and `active` set to the raw line level, and report no lines while levels are unknown.
- **Silence and forced exit for setup (`hw/silence`, `hw/end`):** `hw/silence` (0.2 s to `silence_max_s`) stops the
  driver from sending anything to the board while continuing to publish incoming telemetry; releases are refused with
  `SILENT`, and blade requests with a refusal message. When the silence ends, or immediately on a host latch, stop
  button, lift, or latching bumper, the driver latches `HIGH_LEVEL` (`latch_count` + 1), turns the blade off, and sends
  three stop frames. `hw/end` replies and exits the process with exit code 3 without sending another byte to the board;
  the supervisor restarts the driver latched. Both services refuse requests with `READ_ONLY`, `CHARGING` (including
  while the contact state is unknown), `BLADE`, and `NO_SETUP` (no active `setup/motion` within the last second).
  `hw/silence` also refuses with `OUT_OF_RANGE` and `BUSY`. Bound `silence_max` in configuration validation (Tron: at
  most 5 s) and advertise support via `silence_max_s` and `driver_end` in `hw/capabilities`. For variants (`blade:
  true`, `last_setpoint` with `silence_last_setpoint_max_s`) and the `silent_from` reply field, see `SilenceDriver.srv`
  and `tron_mcu`.
- **On-mower emergency release (without the app):** A driver that sees every sample of its stop button may detect the
  release gesture (free for 2 s, then pressed for 0.1 to 2 s; see `tron_mcu/stop_release.h`) and report `HELD`, `LONG`,
  and `CANCELED` on `hw/button`. The driver never releases the emergency itself; the logic issues the release using the
  `latch_count` from `LONG`. Populate `stop_release_*` in `hw/capabilities` (0 means app-only release). If the board
  keeps its stop flag until a clear frame (Tron), the driver clears it periodically during the emergency
  (`stop_clear_period`) and leaves a marker file in `data_dir` until release, so a crash during that window never
  silently unlocks the mower. Measure how the board retains stop, bumper, and lift states first (Tron: `mowbite-measure
  --steps T8`).
- **Home, start, and power buttons:** Publish `SHORT` and `HELD` on `hw/button`, emitting `HELD` once at `button_hold_s`
  (shared with `hw/capabilities` from a single platform setting). Multiple nodes may publish to `hw/button`. The logic
  ignores buttons during `SETUP` and any emergency, and ignores all buttons except `START` held while charging; the code
  of the alarm (below) goes before that. Where
  releasing `POWER` after a long hold cuts hardware power (Tron: 3 s hold), `HELD` fires at `button_hold_s` before power
  is cut; persist any critical state at that point.
- **Onboard sound (`hw/sound/*`):** A board with its own speaker that plays stored audio files advertises `sound: files`
  and exposes `hw/sound/*`. `put` replies immediately; the driver transfers one file at a time, only while the mower is
  stationary with the blade off. Heartbeat, wheel, blade, and emergency frames always take priority over file transfer
  chunks (verified by `KeepsThePeriodDuringATransfer`). Driving off or starting the blade aborts the transfer with
  `MOVING`, and the host resends the file later. `files` in `hw/sound/state` lists completed files only. Audio failures
  must never stop the mower or latch an emergency. A board with its own firmware sounds subscribes to
  `hw/sound/firmware_sounds` (`quiet` once the owner confirms a speaker, `own` to restore firmware sounds), writes each
  state to flash only once and only while stationary with the blade off, and reports the active setting in
  `firmware_sounds` of `hw/sound/state`. Uploaded files are 16 kHz mono MP3 encoded by `lame` from the OS sounds, so the
  board must support that format. Nothing plays until the owner confirms a speaker via `sound.speaker`. If a mower
  leaves MowBite OS without the updater, its firmware sounds stay quiet unless you first tell the app there is no
  speaker and wait until `board_sounds` reports `own`. Pair this with `mowbite_sound` `output: hw` (NX60i,
  `test_nx60i_sound.py`); a host sound card uses `output: alsa`. A mower without a rear sensor sets `os_sounds: false`;
  the tone before a start by itself (`SCHEDULE_START`) it has nevertheless.
- **Dock marker:** A dedicated process (Tron: `tron_rear`) that runs detection only while requested on
  `hw/dock_marker_request` and sends one image evaluation per message on `hw/dock_marker` (at least one message per
  `REPORT_PERIOD_S`, 1 s, in every state; each request holds for `REQUEST_HOLD_S`, 3 s), timestamped with capture time
  on the host clock, never returning stale or estimated poses. Fields and reasons: `DockMarker.msg`. Values: section
  3.4; topics: section 6.
- **Capabilities metadata:** `board` and `board_variant` (for example `xcore` and `YardForce`) appear in `system.info`.
  `platform` must match the name in `geometry.yaml`. Set `gnss_receiver_time` only when `receiver_time_ms` in
  `gps/absolute_pose` is true UTC time of day from the GNSS receiver (Tron, not xCore); `mowbite_clock` checks the
  system wall clock against it.
- **Platform-specific sensors for the app:** Publish extra diagnostics (such as temperatures or board states) via
  `bridge/sensor_info` (latched) and `bridge/sensor_value` using OS-native IDs (for example `stereo_state`).

---

## 2. Fake board and driver contract

Provide a fake board over a PTY or socket so the driver, logic, and app can run without the physical mower (see
`mowbite_sim/scripts/fake_tron` and `fake_xcore`). Add the following to `mowbite_sim`:

- the fake board script in `scripts/`, registered in `install(PROGRAMS ...)` of `CMakeLists.txt`,
- a `test_depend` on both your platform package and your driver package in `package.xml`,
- `test/contract_<platform>.py` with a `Case` class modeled on `contract_tron.py` (required and optional hooks are
  listed at the top of `test_driver_contract.py`; `board_quiet` pairs with `quiet_bytes()`, and `blade_fault` with
  `blade_fault_text`).

For every `contract_<platform>.py`, CMake registers `test_driver_contract_<platform>`, `test_setup_<platform>`, and
`test_setup_motion_<platform>` (3.6); any platform without a contract case fails `test_config_consistency.py`. The
contract test validates strictly through `hw/*`:

- `0`: nothing sent before the board is heard (using `board_quiet`)
- `a`: `hw/capabilities` latched and complete, with `platform` matching `geometry.yaml`, `firmware` republished once
  known, heights 0 without `blade_height_control`, `stop_release_*` either all 0, or `stop_release_free_s > 0` and `0 <
  stop_release_hold_s < stop_release_max_hold_s`, `button_hold_s` matching `/**`, and `failsafe_without_host_s > 0` set
  if and only if a date is set
- `b`: `hw/status` healthy (`telemetry_ok`, valid `battery_source`, `battery_voltage > 0`, `blade_motor.ok`,
  `link_messages_ok > 0`, no emergency or hold) and `hw/wheel_odom` present
- `c`: drive commands forwarded and clamped to `max_linear_speed`; after `cmd_vel_timeout`, three zero-velocity frames
  100 ms apart, then silence
- `d`: blade turned off when the lease expires, sent at least three times, with `blade_off_reason` set to
  `LEASE_EXPIRED`; `e`: blade stays on while the lease is renewed
- `f`: blade requests outside lease, height, or speed limits rejected
- `fa`: blade motor fault turns the blade off and rejects restarts until cleared (using `blade_fault`)
- `fb`: a single blade request right after a disable starts the blade at once or never
- `g`: host emergency blocks both blade and drive (blade refusal includes `"blocked"` and carries the emergency bits)
- `h` (stop) and `i` (lift): stay latched until released; `ia`: release with an outdated `latch_count` rejected
- `ib`: per-input reporting works (when `hw/inputs` is supported)
- `j`: host latches only its own reason bits
- `k`: a hold (`hold_file`, 1.3) blocks blade and drive without triggering an emergency; `kb`: so does the firmware
  hold beside it, also when it is unreadable
- `l`, `m`, `n`: `wheels_at_rest` and `blade_at_rest` remain false without proof and turn true only after the platform
  stop times

Board-specific behavior (protocol frames, configuration, restarts, firmware checks) belongs in a dedicated test file
such as `test_hw_contract.py` (Tron) or `test_xcore_contract.py`. `test_hw_start.py` tests the startup window of
`tron_mcu`; add an equivalent test if your driver has a startup window. Register board tests with
`add_journaled_launch_test` in `CMakeLists.txt`.

---

## 3. Platform package

### 3.1 Files

Create one package per mower named `platform_<name>` containing configuration and launch files only (no compiled code).
Copy `platform_nx60i` (driver provides IMU and GNSS) or `platform_tron` (separate sensor nodes and camera processes).

- `geometry.yaml`: dimensions (3.2).
- `platform.yaml`: overrides on top of `stack.yaml` (3.3, 3.4).
- `platform.py`: mower-specific launch assembly (3.5).
- `CMakeLists.txt`: installs the files and registers the platform in the ament index
  (`ament_index_register_resource(mowbite_platform PACKAGE_NAME <name> CONTENT ${PROJECT_NAME})`); install `setup/` and
  `profiles/` the same way when present (`install(DIRECTORY setup DESTINATION share/${PROJECT_NAME})`).
- `package.xml`: lists the driver and everything else the platform launches as `exec_depend`.
- Optional: `setup/setup.yaml` with `setup/images/` and `profiles/` (3.6).

Parameter ownership: keep driver parameters (ports, rates, limits) in a single file, either the driver's own config
(NX60i: `xcore_driver/config/nx60i.yaml`) or its section in `platform.yaml` (Tron), and keep mower-specific measured
values in `<data_dir>/<platform>.yaml` on that mower. Never duplicate a parameter across two files.

### 3.2 Dimensions (`geometry.yaml`)

Lengths are in meters (`imu_roll` and `imu_pitch` in radians, `ticks_per_m` per meter), with `base_link` centered on the
drive axle, `+x` forward and `+y` left. Required keys: `platform`, `robot_width`, `robot_front`, `robot_rear`,
`mower_width`, `blade_ahead`, `blade_offset`, `antenna_x`, `antenna_y`, `track`, `wheel_radius`, `wheel_width`,
`dock_contact_x`, `ticks_per_m`, `imu_roll`, `imu_pitch`. `mowbite_logic` refuses to start if a required key is missing,
a value falls outside its bounds in `x-geometry` (`api.schema.json`), body dimensions are under 0.1 m or over 1.5 m, the
footprint does not cover the drive wheels from above (`WHEELS_OUTSIDE`), or the blade or antenna lies outside the body
(`OUTSIDE_BODY`).

Optional keys:

- `robot_outline`: top-down polygon contour (flat list `x0, y0, x1, ...`, at least 3 vertices), used instead of the
  bounding box. It has to cover the whole body. A `robot_width`, `robot_front` or `robot_rear` the user changes beats
  it: that mower drives with the rectangle, unless the user enters an outline too.
- `calibration_fixed`: calibration keys that the calibration drive leaves untouched because they are mechanically fixed
  (Tron: `antenna_y`). Any key the calibration drive does not measure aborts startup. Only lock values confirmed on the
  mower; once fixed, calibration will not measure them again.
- `settable`: of `wheel_radius`, `wheel_width` and `dock_contact_x` those the user may set in the app
  (`settable_by_platform` in `x-geometry`). For a board that goes into several mowers (NX60i: all three); leave it out
  where the mower is fixed (Tron). The side of the contacts changes only while the map has no docking station
  (`STATION_RECORDED`).
- `blade_sizes`: cutting widths of the discs the mower is sold with, by size (`small`, `large`), where there is more
  than one (Tron: 0.22 and 0.281). The app offers them as a switch for `mower_width` and setup asks for it in a
  `geometry` step of its own (Tron: `disc`). Switching is refused while a mowing job is open (`JOB_OPEN`).
- `wheel_sets`: the sets of wheels the mower is sold with (`old`, `new`), where they differ (Tron). The user picks one
  in the app or in a skippable `done_when: wheel_set` step (Tron: `wheel_set`). It changes no dimension.
- `robot_shape`: visual shape for the app (parts with `kind` from `x-setup.shape_kinds` in
  `src/mowbite_api/api.schema.json`, `points`, `closed`; at most 32 parts, 200 points each, 1000 points total, within
  1.5 m). Display only; every part must fit inside the bounding box or `robot_outline` (`test_config_consistency.py`).
  Another mower with the board of the platform has neither this shape nor `robot_outline`: `platform_body: false` of
  `mowbite_logic`, which the choice of the mower can write (`value_params` of `own` on the NX60i).
- `dock_footprint`: top-down footprint of the upright part of the station in `base_link` of the docked mower, evaluated
  as its convex hull. No planned path enters it (plus 0.10 m margin). Default: a box 0.6 m deep and 0.35 m to each side.
  Measure it carefully; an undersized footprint allows turns to clip the station.

`dock_contact_x`: negative for rear contacts (mower backs onto the station), positive for front contacts, 0 for no
docking.

In `geometry.yaml` under `mowbite_localization`: `antenna_height` (meters, 0 to 1). On slopes, localization tilts the
antenna lever arm using roll and pitch from `imu/data`; 0 keeps it level until measured (the Tron uses the owner's
estimate of 0.30).

### 3.3 Platform parameters (`platform.yaml`)

`stack.yaml` in `mowbite_bringup` documents every parameter and its meaning. Parameters that every platform must set are
marked `<platform>` there:

- under `/**`: journal and incident limits, `dock_overshoot` (meters past the station where the contact stretch ends),
  `contact_timeout`, and `dock_max_position_accuracy`;
- in `mowbite_localization`: gyro, noise, `min_speed`, and accuracy growth, also on slopes
  (`accuracy_slope_growth_per_m`);
- in `mowbite_logic`: battery and charge checks, undocking, docking speeds and gate, `dock_reference_limit`, and
  `blade_running_rpm`;
- in `mowbite_calibration`: `spin_rate` and `line_min_speed`;
- in `mowbite_follower`: speeds, turns, acceleration, and `slope_speed` (0 for no cap on slopes);
- in `mowbite_safety`: tilt and ramps;
- in `mowbite_planner`: `turn_radius`;
- in `mowbite_light` and `mowbite_sound`: device parameters whenever the platform launches those nodes.

Define each in the matching section of `platform.yaml`; any missing entry halts startup with `PLATFORM_CONFIG`.
`test_layers.py` validates every platform: no missing entries or leftover placeholders, sections only for nodes the
platform launches, no unknown keys in sections defined by `stack.yaml`, and lists stay lists (an empty list is written
`[""]`). `test_config_consistency.py` rejects mixed-type lists (such as `0` next to `0.5`). At startup, nodes enforce `0
< battery_critical_voltage < battery_empty_voltage < battery_full_voltage` and `tilt_release < tilt_limit < 90`.

Features disabled by default in `stack.yaml` (dock marker, `dock_guide`, `turn_hold_gain`, `crash_record`,
`charge_slow_current`) should only be enabled on mowers that support them. Battery voltage thresholds live only here; if
a driver pushes them to its board, read them in `platform.py` via `start.parameters("mowbite_logic")` (see
`platform_nx60i`).

Values to measure before trusting or raising them:

- **Driving (`mowbite_follower` and `mowbite_safety`):** `acceleration`, `deceleration`, `spot_max_angular`,
  `turn_deceleration`, `wheel_min_speed`, plus `ramp_linear` and `ramp_angular` (placeholders without defaults: start
  conservatively). Measure wheel response first. For slipping wheels, tune `turn_feedback`, `turn_hold_gain`, and
  `max_turn_slide`.
- **Slopes:** `slope_speed` caps the follower above `slope_angle` (8 degrees of tilt); `accuracy_slope_growth_per_m`
  is how much faster the position gets inaccurate without RTK there (the Tron's 0.10 is an assumption from replays of
  Tron drives). Measure both with drives without RTK on the steepest lawn the mower should mow.
- **Hard edges:** `hard_edge_tolerance` (0.10 m) is how far the body outline from `robot.geometry` may go past a hard
  edge of the map (`drawn_edge`) before the follower stops. If the outline is too small, the body touches the edge
  first; if it is too large, the mower stops where nothing is wrong. Measure the outline first.
- **Wheel distance:** Report the real `wheel_distance` in `hw/capabilities`; localization relies on it.
- **What localization learns:** While driving, RTK fixed teaches it what the sensors get wrong: up to 20 % of the way of
  the wheels, 0.005 rad/s of gyro offset, and fixes up to 0.15 s later than `gnss_latency` says (or that much earlier,
  but never less than 0 s old). Larger errors need the ticks per meter from the calibration and a measured
  `gnss_latency`. The log names what it learned every 10 min.
- **Wheel odometry:** Report actual measured wheel speeds on `hw/wheel_odom` even while stationary, signed (negative in
  reverse), at least every 0.5 s. Stuck detection, getting free, and area recording rely on it. Never report unmeasured
  speeds. A stuck path gets free `stuck_back_distance` straight back or on an arc ahead (radius 0.5 m) at
  `stuck_back_speed`, the blade off, only where the body outline stays clear of the map edges: check that speed and
  that slip ends the leg.
- **GNSS accuracy:** Report the accuracy measured by the receiver rather than a fixed nominal figure for the fix type;
  jumping accuracy values cause the mower to skip lawn segments. Keep it no better than what you measured while
  driving, and count an RTK fixed solution the receiver itself doubts as float (Tron: GST above 0.10 m, the accuracy
  mowing needs anyway). Set `rtk_float_counts` true only if the driver gives float the receiver's error estimate of
  that very epoch and a figure above 0.10 m without one, or on corrections it would not count RTK fixed on (old, of
  unknown age, not from the expected source): float of 0.10 m or better then counts for the position, never for the
  heading. It only bridges an estimate that RTK fixed set and that it agrees with: for a minute at most until RTK
  fixed counts again, moving it by 0.20 m at most (what the wheels slip counts too, so measure it on your steepest
  lawn first), not after an RTK fixed that contradicts it, at `speed_slow`, not closer than `float_edge_distance` to a
  hard edge of the map, and never for a recording, the docking station or a start after a wait for the position. The
  first RTK fixed after it is checked against that estimate, taken as no surer than the last float fix said of itself;
  a docking try waits once for RTK fixed at the gate, a second float there counts as a miss.
- **Docking contacts:** Measure `contact_speed`, `dock_overshoot` (in meters, based on how late the board reports
  contact), `undock_contact_end_time` (above the measured drop time of the contact after leaving; Tron: 8 s), and
  `dock_wheel_current` (well above peak wheel current on the ramp; keep at 0 until measured). Keep `dock_learn_along`,
  `dock_learn_across`, and `dock_learn_heading` (how far docking learning may shift the dock line) within the platform's
  docking gate.
- **Station under a roof (optional):** Where RTK fixed never comes at the station, `undock_wheel_noise` (under `/**`, 0:
  off) lets the mower leave by its wheels and gyro. Measure it outdoors with RTK fixed: ten straight ways of
  `undock_distance` off the contacts and back, compared with RTK. Take the sideways spread at the end divided by the
  square root of the way (0.015 m after 1.2 m: 0.014), at least 0.0125. Values above 0.015 stop the localization from
  starting: such a mower is not fit for it. It needs `dock_max_position_accuracy` of 0.03, `dock_accuracy_per_m` of
  0.09, and room for a way out of 0.8 m; it takes up to 1 m of `undock_distance`. The last docking at that station must
  have worked, so there must be a way back in without RTK fixed at the station: by the marker, or with RTK fixed up to
  the gate. Outside it waits 120 s for RTK fixed, compares it with the station, and otherwise drives back along the
  line of the station onto the contacts; more than half of `marker_cross_track` beside that line or 10 degrees askew
  (within `dock_gate_distance` of the station the limits of the gate) it stays outside and tells. Test both ends with
  the blade off.
- **Full battery:** After going home for the battery, rain or heat the mower goes on with its job by itself
  (`auto_continue`) once the battery is full: `charge_expected_below` percent reached and the charge current below
  `charge_confirm_current` for `charge_lost_time`, or 95 percent for 10 min. Compare both with a whole charge: neither
  may come true long before the charger is done. It never does before the schedule is released: `allowed` below, or the
  setup with its dock test.
- **Going home unattended:** A mower that stands on the lawn for a fault that leaves the drive alone goes home once by
  itself after `unattended_wait` seconds without anyone at it (15 min), or as soon as the battery gets low meanwhile (2
  min after someone was at it). Where the start was refused right after it left the station, or docking ended for want of
  a good position, it goes after 1 min, at most twice in a row for such a docking. Set it to 0 until docking works
  reliably on this mower and the announcement (light, and the tone every 10 s) can be noticed from a few meters away.
- **Slow initial charging:** Set `charge_slow_current` to roughly half the slow charging current seen on a deeply
  discharged battery (Tron: 0.20 A measured, 0.1 set).
- **Calibration drive:** Set `spin_rate` and `line_min_speed` in `mowbite_calibration` above the wheels' dead band.
- **Recorded perimeter loop:** Enable `recorded_loop` in `mowbite_planner` only after measuring how far the follower
  deviates from a recorded loop.
- **Hardware RTC:** Enable `rtc` in `mowbite_clock` only after verifying that the kernel writes time back to the RTC and
  measuring its drift over 3 days without network access (30 days times daily drift must stay under 5 min). Leave off on
  boards without an RTC.
- **Scheduled mowing:** Enable `allowed` in `mowbite_schedule` only after returning home, push notifications, incident
  log, stop book, and the safety measurement all work on this mower.

### 3.4 Docking by marker (optional)

Set under `/**` in `platform.yaml`: `dock_marker` `[x, y, yaw]` (marker pose in `base_link` while docked),
`marker_blind_distance`, `marker_range` (0 disables marker docking), `marker_max_age` (measured; images older than this
on arrival are dropped), and `dock_accuracy_per_m` (from the marker's bearing error; Tron: 0.09). The camera must face
the charging contacts.

`dock_guide` in `mowbite_logic` supports `none` (RTK only), `prefer` (marker first, falling back to RTK with
`DOCKING_WITHOUT_MARKER`), or `require`. Bring-up order on a new mower: reference measurement of `dock_marker`, then
`marker_blind_distance`, then supervised `docking.test` (marker alone, no map or RTK), then `require`. Use `prefer` only
after RTK docking has also been measured. In simulation, `fake_dock_marker` simulates the marker.

### 3.5 Launch configuration (`platform.py`)

| Symbol | Purpose |
|---|---|
| `NODES` | additional nodes started by this platform; startup validates their parameters alongside `DRIVER` |
| `DRIVER` | the node that controls the motors |
| `DRIVER_RESTARTS` | maximum restarts after the driver exits, each starting latched (3 on both existing mowers) |
| `DATA_DIR` | optional default `data_dir` when none is passed at launch (`MOWBITE_DATA_DIR` takes precedence) |
| `OPENMOWER_IMPORT` | optional flag to import OpenMower map and settings on first start (section 4) |
| `ABOUT` | `name`, `text`, and `board` (what the driver expects on which port) in `de` and `en` |
| `arguments()` | returns platform launch arguments as `DeclareLaunchArgument` objects |
| `parts(start)` | returns `start.Parts(driver=, before=, after=, processes=)` |

`parts(start)` receives `start` containing the launch arguments, parameter files, `data_dir`, `hold_file`, and helpers
such as `parameters(node)`, `own_process(...)`, and `camera_service(...)`. `driver(restart)` constructs the driver for
its restart index; every start after the first must come up latched. Read all launch arguments before constructing
`driver`. `test_layers.py` verifies that `DRIVER` is not listed in `NODES`, `DRIVER_RESTARTS` is at least 0, and every
node built by `parts()` (including separate processes and namespaced nodes such as `right/tron_vision`) appears in
`DRIVER` or `NODES`.

Launch: `ros2 launch mowbite_bringup mowbite.launch.py platform:=<name>`, defaulting to `MOWBITE_PLATFORM` (Compose sets
it from `.env`); a native mower may instead launch a thin file pinned to its platform (Tron: `tron.launch.py` from
`run-os`). Parameter files are layered in order, last wins: `geometry.yaml` (for logic and localization), `stack.yaml`,
`platform.yaml`, `extra_config` (simulation and tests), `<data_dir>/<name>.setup.yaml` (written by setup), and
`<data_dir>/<name>.yaml` (manual overrides). The driver runs in its own process (every exit is logged in
`driver_exit.json`), while the other core nodes share one component container, with the planner running in a separate
process alongside it. Without a platform name, startup offers platform selection in the app (`setup.platforms`, `ABOUT`,
`setup/images/mower.svg`) and writes `<data_dir>/platform.json`.

Rules for custom nodes running in the shared container:

- Each node runs on its own thread. Never block inside a callback on the driving chain (no `fsync`, no network I/O);
  persist files through a dedicated writer thread such as `mowbite_hold::FileWriter`.
- Call `mowbite_watch::Attach(*this)` at the end of the constructor (checked by `test_stack.py`). If a node stays silent
  for 10 s, the container exits like a crash.
- Name serial port parameters `port` with a `/dev/...` path so `setup.ports.listen` ignores them.
- Start lights and cameras only when hardware drivers run (`hardware:=true`).

**Hardware switch (native platforms with launch argument `hardware` / `MOWBITE_HARDWARE`):** After a fresh installation,
the OS starts with `hardware` false so no driver opens a port. The `hardware` setup step (with `restart: host`) asks
`mowbite-host` to write `MOWBITE_HARDWARE=true` into `/etc/mowbite/os.conf` and restart the OS; afterward the drivers
must be running, otherwise setup reports `NOT_APPLIED`.

### 3.6 Setup workflow (`setup/setup.yaml`)

Defines the guided steps the app walks the user through (node `mowbite_setup`, methods `setup.*`). Without this file,
guided setup is not offered. Allowed values (`x-setup.stages`, `x-setup.checks`, `x-setup.points`, and the bounds of
every check) live in `src/mowbite_api/api.schema.json`. Top-level keys: `catalog` (increment on every change), `restart`
(`self` or `host`; required for `inputs_assign`, `blade`, `summary`, `firmware`, and any step with `value_params`; use
`host` with `hardware`), and `steps` in app display order, with stages ordered as in `x-setup.stages`. Steps that move
the wheels or blade must come after `input` steps for stop, lift, and bumper; there may be at most one `summary` step,
and it must come after a `silence` step not marked `firmware`.

Step fields:

| Field | Purpose |
|---|---|
| `id`, `stage`, `check` | step ID, stage from `x-setup.stages`, check type from `x-setup.checks` |
| `params` | check parameters within schema bounds |
| `parts` | sub-items depending on the check (`input`, `inputs_assign`, `imu`, `stop_moving`; required for `latch`) |
| `value_texts`, `value_params`, `value_required` | for `choice`: labels, parameters written per answer, and steps that may not be skipped |
| `from` | set to `profiles` to offer profiles from `profiles/` first |
| `confirm` | items the user must tick first (`x-setup.points` or custom entries with texts), valid only on steps started via `setup.start`; wheel steps confirm `raised` and `hand_at_stop`, `ground` confirms `area_clear`, and `blade` confirms `blade_removed` and `hand_at_stop` |
| `needs`, `skippable`, `skip_reasons` | prerequisite steps; `skippable: false` for mandatory steps; `input`, `imu` and the firmware steps are always mandatory; `skip_reasons` allowed only when `skippable` is true |
| `texts`, `note` | `de`/`en` strings (`name`, `help`, `fix`) where the check has no built-in text; `note` is a `de`/`en` text appended to `help`, e.g. on `dock_test` of a mower without `hw/obstacles`: it stops for people only once the bumper hits |
| `image`, `accent`, `symbol`, `mark` | `image`: single-color SVG (max 64 KiB; no text, scripts, `on...` attributes, styles, `href`, `<image>`, `<use>`, or `url(`); `accent` only alongside `image`; `symbol` from `x-setup.symbols`; `mark`: part IDs from `robot_shape` |
| `open` | target app screen to open |

Step categories:

- **Stationary steps:** `platform` (valid only as the first step), `hardware` (by convention right after `platform` when
  launch accepts `hardware`), `link`, `latch`, `choice`, `number`, `confirm`, `board`, `input` (manual test of STOP,
  lift, and bumper within `within`, sized from board behavior, e.g. NX60i stops 2.5 s after one lift sensor so `within`
  is 3.5 s; a part with `mode: short` must not stop when switched for less than `short_max`, one with
  `mode: short_stops` must: measure on the mower which holds, on the NX60i a lifted front switches both sensors at
  once),
  `imu`, `position`, `geometry`, `driving_values`, `done_when`, and `summary` (section 5). Setup automatically
  releases an emergency it triggered itself only if nothing else latched in between.
- **`geometry`:** The user confirms or enters the dimensions of `keys`. With `at_platform: done` the step passes by
  itself for a mower the choice knows while all its `keys` have the values of `geometry.yaml`; "another mower" or a
  changed value still has to be confirmed. Leave out keys that differ from mower to mower, such as an antenna the user
  mounts, and give them a step of their own (NX60i: `antenna`).
- **`done_when: updates`:** Passes once `mowbite-host` has nothing left to install (`updates_open`). The app installs
  everything with `update.start_all`. For a mower that gets its base system or kernel over the app, after `board`; keep
  it `skippable`.
- **`driving_values`:** Lets the owner set tilt limit, ramps, and braking between `min` and `max` of
  `x-setup.driving_values`. Above `platform.yaml` it takes STOP pressed on the mower within 5 min before
  (`STOP_NEEDED`). The largest tilt limit, 34 degrees, suits a driver that latches its own at 40: with a lower one do
  not offer `tilt_limit` (`test_config_consistency.py`). Offer the step on a board that goes into several mowers, ahead
  of every safety step: a change restarts the OS (the list needs `restart`), reopens those steps, and locks autonomous
  driving. Leave out `deceleration` where `slope_speed` is below `max_linear`: there a smaller value brakes later onto
  the slope cap. The file kept by hand has the last word. The start drops a value from `<platform>.setup.yaml` that is incomplete, or looser than the platform without
  `loosened` in `setup.json` (`layers.driving`): a value given as the stricter one never becomes a looser one with an
  update.
- **`inputs_assign`:** For drivers whose input table is configurable (`inputs.learn`, `inputs.gpio_*`; names in
  `mowbite_api/setup.h`). Restarts the OS into learning mode, records one confirmed line per sensor, writes the table,
  and restarts again. With `restart: self`, the node shuts the container down cleanly so whatever runs the launch starts
  it again (Compose on the NX60i); with `restart: host`, it calls `host.restart_os`. Runs only while stationary in
  `IDLE` and never clears an emergency. Fixed wiring tables that need no learning (`xcore_driver`) use `inputs.named`
  (`yf_cover_ui`, `sabo`, `worx`). Tests: `test_nx60i_inputs.py`, `test_xcore_named_inputs.py`.
- **`wheels` stage (mower propped up):** `wheels`, `stop_moving`, `no_command`, `silence` (`stop_max` measured from the
  board: Tron stops 0.15 to 0.28 s after the last setpoint, xCore 1.0 s, so 1.5 s), and `driver_end` (offered only while
  at least two driver restarts remain under `DRIVER_RESTARTS`). Unlocks only after stop, lift, and bumper `input` steps
  pass. Commands are capped at 0.1 m/s and 0.4 rad/s; the app that started the step calls `setup.keep` at least every
  second, from any other client it is refused (`NOT_STARTER`). If lifting the mower onto blocks triggers its lift
  sensor, explain in `note` how to support it.
- **`blade`:** Run with the blade disc removed: on/off, lease expiry, silence with blade running, stop, lift, and
  bumper. Where pressing the bumper takes both hands (NX60i), leave it out of `parts` here and of `stop_moving`: nobody
  is at the stop button then, and `bumper` standing and `ground` check it. The mower can stay propped up from the
  `wheels` stage. The first run writes `allow_blade` and restarts the OS. Take time bounds from measurements (Tron: all
  within 1.0 s).
- **`ground`:** Straight drive, turn, stop, and bumper test on the lawn (`bumper_direction` is the side the bumper
  is measured to switch from). Comes last: requires an RTK fix and, while the lock is closed, every other safety step
  passed, `blade` included; capped at 0.3 m/s and 0.4 rad/s.
- **`firmware` stage (optional, owner-measured firmware, 1.3):** Steps marked `firmware`, placed after a `link` step,
  with exactly one `firmware` step as the final step among them.

**Profiles:** Another mower sharing the same board needs no new driver, only `profiles/<name>.yaml` (`texts`,
`parameters`, `measured`, and optional `required` steps) offered via a `choice` step with `from: profiles`. Profiles may
only override values that vary between mower models (`geometry.*`, battery and charge thresholds, `antenna_height`),
never motion, blade, or safety limits. A profile remains an assumption until its safety measurement passes.

Startup validates the step list and its images (`mowbite_setup_check`) and halts with `PLATFORM_CONFIG` on the first
error. Do not ask the user to confirm values copied from another mower: the steps check them (tilt limit in `imu`,
wheel radius, track and braking in `ground`), docking and the follower after the summary in `dock_test` and `mow`. The
`dimensions` stage comes ahead of `wheels`, which is judged with the track; the summary waits for it.

`test_setup.py` (`test_setup_<name>`) runs the step list against the setup node, excluding `inputs_assign`, `summary`,
`platform`, `hardware`, steps that move wheels or blade, and steps marked `firmware`. Those are covered by
`test_setup_motion.py` (`test_setup_motion_<name>`: moving steps and `summary`), `test_nx60i_inputs.py`,
`test_platform_choice.py`, and `test_setup_firmware.py`. Some tests list platforms explicitly: extend the `COUNTER` and
`DRIVER` tables in `test_setup_motion.py` (which also expects step IDs `stop`, `lift`, `bumper`, `imu`, `ground`, and
`blade`) and the platform lists in `test_config_consistency.py`.

---

## 4. Deploying to the mower

### 4.1 Deployment methods

- Docker Compose stack like the NX60i (`docker/mower/nx60i.compose.yaml`), or a native bundle on the mower's own rootfs
  like the Tron (`platform/tron/`).
- **Migration from OpenMower (`OPENMOWER_IMPORT`, `import_dir`):** On startup with an empty `data_dir` (or after an
  interrupted import), `migrate.py` imports map, datum, antenna offset, track, and wheel ticks (the last three marked
  unconfirmed so setup prompts for them), plus NTRIP credentials. Everything else is left behind (no safety measurement
  date, no `allow_blade`). `migrate.json` records what was imported. Export back while stationary: `docker exec
  <container> mowbite-migrate export /export`; it is refused while a part of the map waits for `map.frame.confirm`.
- **MowBite Updater support:** Add a line to `docker/mower/models/models.txt` (`<key> platform=<name> confirm=owner
  <field>=<value>...`: `<key>` matches `[a-z0-9-]`, max 32 characters; `src/platform_<name>` must exist; fields are keys
  from OpenMower's `.env` or paths in `mower_params.yaml`), localized `texts` in `models.json` (at least `en` with
  `name`), and a square icon `<key>.svg` or `.png` (max 256 KiB each, 1 MiB combined across all icons) in fixed colors
  legible on both light and dark backgrounds. `docker/os.Dockerfile` copies the Compose files into
  `/usr/share/mowbite-os/mower` (currently `nx60i.compose.yaml`, `mosquitto.conf`, `env.example`; add your compose file
  there). The compose file reads `.env` (seeded from `env.example`; the updater writes `MOWBITE_PLATFORM` and
  `MOWBITE_MODEL`, while the compose file requires `MOWBITE_OS_TAG` and `MOWBITE_DATA_DIR`), mounts OpenMower folders
  read-only, includes `./export` for exporting back, and stops the OS with `stop_signal: SIGINT` and `stop_grace_period:
  20s`. `publish.py --image` adds the image digest and model platforms to the release index and attaches the models
  folder to the release. Test: `platform/tron/bundle/test_update.py`.

### 4.2 Storage and system service

- Store maps and settings in `data_dir` and the journal in `journal_dir`. Both must be bind mounts, never container
  volumes. `data_dir` must stay writable, otherwise nothing starts from `IDLE` (`STORAGE_NOT_WRITABLE`).
- Configure retention limits in `platform.yaml`: `journal_max_mb`, `journal_max_days`, `incidents_max_mb`,
  `incidents_max_days`, and `incidents_max_days_safety`.
- Configure the OS service to stop with `SIGINT` and a grace period so launch shuts down nodes cleanly and the driver
  switches the blade off (Tron: `KillSignal=SIGINT`, `KillMode=mixed`, `TimeoutStopSec=20`), to restart after every exit
  (including exit 0), and to start only once the data partition is mounted (Tron: `Restart=always`,
  `RequiresMountsFor=/userdata`), ordered after any hardware init unit (Tron: `mowbite-tron-hwinit.service`). Restarts
  requested by setup must not count toward systemd's start limit (Tron: `ExecStopPost` resets the unit while
  `setup_restart.json` exists).
- **Clock:** Date, weekday, and sunset are trusted only while `time/clock` is valid (recently synced by a time service,
  or synced earlier without jumping since; with `rtc`, also time restored by the kernel from the RTC within 30 days of
  the last sync; a clock more than 60 s off the GNSS time of day is invalid).
- **Datum:** Stored in `<data_dir>/datum.json`; if absent, startup falls back to `MOWBITE_DATUM_*`, then the driver's
  file, then `map_datum.json`.

### 4.3 `mowbite-host`

Runs beside the OS as root (outside the OS bundle): installs signed bundles, restarts the OS, and publishes
`mowbite/host/status`. Dependencies: the broker running as `mosquitto.service` (configured by `mowbite-host` with an
internal listener on `127.0.0.1:1884`), `python3-paho-mqtt`, `ssh-keygen`, NetworkManager (`nmcli`), `setpriv`,
`dpkg-query`, `aplay`, and systemd. Its paths are fixed: the OS runs as `mowbite-os.service`, `data_dir` is
`/userdata/mowbite`, updates stage under `/userdata/mowbite-update/`, components live under `/opt/mowbite*`, and OS
environment variables come from `/usr/lib/mowbite/os.defaults` and `/etc/mowbite/os.conf`. A Docker Compose stack needs
its own host integration (not built yet). Required rootfs files:

- initial seed under `/usr/lib/mowbite-host` (written by `make-image.sh` from the checked-out commit), `mowbite_boot`
  under `/usr/lib/mowbite-boot` (never shipped in a bundle), entry points `mowbite-host` and `mowbite-update`, and the
  enabled systemd unit (`Type=notify`, `WatchdogSec=120`, `Restart=always`, `RequiresMountsFor=/userdata`),
- `/usr/lib/mowbite/base` (bump whenever bundles require new rootfs dependencies); `build-base.sh` writes
  `base-packages.txt`, and `make-bundle.sh` rejects any bundle requiring runtime packages absent from it,
- `/etc/mowbite/allowed_signers` with a primary and a reserve key for `mowbite-os`, `mowbite-app`, `mowbite-planner`,
  `mowbite-host`, and `mowbite-index`,
- `ca-certificates` for fetching the release index every 6 h (`MOWBITE_UPDATE_NET=off` keeps a mower offline).

Managed components: OS (`/opt/mowbite`), app, and host itself, each with `current`, `previous`, and `pending` slots; the
first two also keep a third installation, `before_previous`, while 1 GB of the disk is free beside it. An OS bundle
declares its `platforms` (`make-bundle.sh` reads `PLATFORMS`, defaulting to `tron`; set yours); the host rejects
mismatches with `PLATFORM_MISMATCH`, while a bundle omitting `platforms` matches any platform. App and OS compatibility
is matched via `api_break` and `api` (`compat.py`): increment `kApi` in `mowbite_api/catalog.h` on every change, and
`kApiBreak` only for breaking changes. Whatever serves the app reads the `active` symlink in its directory first,
falling back to `<os>/app`, without making its own version decisions (Tron: `mowbite-web`). The planner comes with the
OS alone (`<os>/planner`); a new mower needs no `/opt/mowbite-planner`. On the Tron `os-setup` still takes the planner a
host from before put there, until the next update of the OS removes it. `mowbite-update-recover.service` runs at boot
whenever OS or app has a `pending` slot; the host itself rolls back via `mowbite_boot`. End-to-end test:
`host/test/test_e2e.py`.

Any tool that stops the OS directly (such as `mowbite-measure` on the Tron) must stop `mowbite-host`, acquire
`/run/mowbite-host.lock` (`flock`), and proceed only when `mowbite-update unfinished` returns 0.

### 4.4 App serving and update bundles

- The app is served by `mowbite-web` (`web/mowbite_web.py`): port 80, dedicated unprivileged user (no root), `GET` and
  `HEAD` only, `/cgi-bin/*` always returns 404, and `Access-Control-Allow-Origin: *` only on `/app.json`,
  `/version.json`, and `/cgi-bin/*`. Hashed assets under `/_next/static/` are also served from previous installations so
  an already open page keeps working across an update. The broker WebSocket listens on port 9001
  (`docker/mower/mosquitto.conf`). A Compose stack may use any static server that enforces these rules.
- Bundles (`platform/tron/bundle/`): built with `make-bundle.sh` (OS), `make-app-bundle.sh`, `make-host-bundle.sh`, and
  `make-planner-bundle.sh` (only for hosts and installers from before), signed with `sign-bundle.sh`, then dropped into
  the inbox or published with `publish.py` (`preview` channel by default; promoted to `stable` only explicitly). An OS
  needs `--notes`, a JSON file with what it brings for its users in German and English; the app shows it before the
  update. The index keeps the ten newest versions per component and channel, so newer previews never drop a `stable`
  version, nor the planner and app its OS brings.

### 4.5 Rootfs pitfalls

- Vendor kernels may crash when reading specific `/proc` entries (Tron: `/proc/bluetooth/sleep/btwrite`, locked down by
  `mowbite-bluesleep-lock.service`). Read only individual known `/proc` paths and never walk `/proc` recursively;
  `check-image.sh` rejects files that do.

### 4.6 Custom kernel (optional)

When the vendor kernel lacks required features or has bugs (Tron: `platform/tron/kernel`):

1. Identify the vendor's kernel source and config diffs (Tron: Rockchip rkr8 via `/proc/kallsyms` and
   `test/compare-syms.py`).
2. Build on the newest branch maintained by the SoC vendor. Where it lags behind the stable releases of kernel.org,
   merge them at build time (Tron: `stable.py`, one rule per conflict, the result pinned by its tree id), and check the
   files both sides changed: a merge without a conflict can still put a change into the wrong function. Keep vendor
   overrides in `vendor.config` and your own changes in `tron.config` with rationale. Preserve dependencies selected by
   removed options and compare against the vendor's `/proc/config.gz`.
3. Maintain the device tree as source on the new branch; verify property names against updated drivers and check for pin
   conflicts (`pinclash.py`). A device that needs seconds to come up starts beside the boot, never by a wait in a
   probe: the root mount waits for every probe (Tron: `metoak-power.c`). A bound driver still means a device that is
   up, other chips behind it wait for a supply that appears last (a `regulator-fixed` child node), and media drivers
   that drop missing cameras at the end of the boot have to keep its place.
4. Use a kernel release suffix ending in `-mowbite` (which `mowbite-host` recognizes as a MowBite kernel) so vendor
   modules never load. Test in QEMU (`-M virt,virtualization=on`), then boot once on the mower from a spare partition as
   a diagnostic build (panic on fault, logs in `ramoops`). Run the hardware watchdog from the probe of its driver on,
   fed by the kernel until user space opens it, and limit `rootwait`. Break crash loops by powering off
   (Tron: `mowbite-crash`). Verify both clean power-off and reboot.
5. Define `checks.json` for the installer's trial boot: include only paths present when a driver is bound and
   subsystems powered at boot across all hardware variants, naming devices at their driver paths. Currently `pack.sh`
   reads `checks.json`, `features.json` and `update.json` only from `platform/tron/kernel/`; another platform needs its
   own path wired up there first. `features.json` names every feature one of the two kernels lacks, for the app to leave
   out (Tron: the vendor kernel has neither `nf_tables` nor `TUN`, so no repeater, modem or remote access).
   The installer puts the modules of that kernel and a note naming it
   (`/etc/mowbite/kernel-trial.json`) into the pack of the base image, which takes those two and no other kernel
   (`unpack`). The line `kernel` after the empty mark of the reserved pack file says that a base image does so; without
   it the installer offers no kernel. Both sides test against the same sample, `platform/tron/rootfs/pack-with-kernel`:
   write it anew with the installer (`PACK_SAMPLE=<file> cargo test the_pack_with_a_kernel`) when the pack changes.
6. Kernel updates from the app (optional; Tron: `/usr/lib/mowbite/kernel-write`): measure first what the bootloader does
   with a broken kernel (the Tron's U-Boot hangs on a FIT with a wrong hash and never tries another partition). Keep a
   fixed kernel, the vendor's or the one the installer wrote (Tron: boot), and put the app's kernel on a second
   partition (Tron: recovery). One root helper is the only writer of it: it copies the signed package itself, reads
   nothing of it before the signature holds, checks that signature again before the write and writes only the image of
   that package; it checks the board and selects the kernel with one start only after the read back. Keep its state in a
   folder of root beside the data of the OS (Tron: `/userdata/mowbite-kernel`), never inside it, where the user of the
   OS could swap the folder, and let every step refuse a state that anyone but root may change; the starter then stays
   on the fixed kernel. Early in each start the starter (`mowbite-kernel-start`) counts one start down and restarts into
   it; any doubt stays on the fixed kernel. A selection counts under the vendor kernel only while the modules the helper
   put on this very rootfs are there: an install puts the vendor kernel back and writes the rootfs anew, and the
   selection of the system before it may name the very kernel the installer brings on trial. With a second base system
   (4.8) the restart into the selected kernel hands back the start `base_init.sh` counted. The restart into the selected
   kernel empties `/run`: order the starter after the crash record of step 4 and let it take the record along, or nobody
   notices a crash of the kernel from the app. The record counts once, in the start that goes on. The host confirms a
   healthy kernel (three starts). A timer (`mowbite-kernel-deadline`, 15 min) sends an unconfirmed kernel back when the
   host never confirms, never while the fixed kernel runs. Print each decision before asking for the restart, and let
   both units take SIGTERM as success: the restart ends them.
   `update.json` beside `checks.json` gives the host the battery minimum for a kernel update and the times the app
   shows around the restarts (`expected_s`, `guide_after_s`, `battery_after_s`, `check_s`), measured on the mower.
7. The host offers kernels as `kernel` of `update.status` (`host/mowbite_host/kernel_update.py`), also under the kernel
   of the vendor, once the helper is executable at `/usr/lib/mowbite/kernel-write` and `allowed_signers` names a key for
   the namespace `mowbite-kernel`. It talks to the helper only (`kernel.Writer`: one JSON line per step with `running`,
   `boot`, `vendor_exit`, `state`, `selection`, `start`) and never writes a partition. From the switch to the result it
   keeps the update in `/var/lib/mowbite-host/kernel.json`; `mowbite-update-recover` has to run before the OS while
   that file exists, so the OS starts held on every restart in between. A kernel that runs unconfirmed from the second
   partition with no update waiting for it (selected by hand, or left by a switch that failed) is taken up the same
   way: the starter marks that start (`/run/mowbite/kernel-trial`), so `mowbite-update-recover` runs before the OS then
   too, and the host goes by that mark (`{"release"}`) where the helper's `status` fails at boot. Mark every kernel
   that is neither the fixed one nor confirmed, also when the selection is damaged; confirming takes the mark away. The
   host keeps the OS held as long as that kernel runs unconfirmed, selected or not, or the helper does not tell, so a
   restart by the deadline of the platform never meets a running job; it gives the result of the update once and from
   then on only tries to restart to the fixed kernel. The trial boot of the installer has a mark of its own
   (`/run/mowbite/kernel-probe`), whatever a selection says: its note names the running kernel and the fixed kernel is
   another; once it is the fixed one the starter removes the note. The host neither judges nor ends that boot, it only
   keeps the OS held until the mower restarts, whether the installer is still there or not, and writes `hold.json`
   itself where the OS gives no hold. That takes an OS of api 117 or newer, which renews a hold at any time and lets
   only its `owner` give it back; under an older one no kernel is offered. `kernel_trial_hold` of `update.status` tells
   that hold, also while `phase` is `idle` or `kernel` is null. The helper's `status` has to answer within 30 s. The
   host knows the Tron only (`kernel.is_tron`): name another platform there. Publish the kernel
   package of the installer with `publish.py` (component `kernel`, its build number is the serial).
   `host/test/test_kernel_update.py` runs the host against the platform's helper on files; add your helper there.

### 4.7 Optional host features

- **Wi-Fi setup gesture:** A button gesture (5 short presses within 5 s) opens the setup access point for 30 min once
  the trial period of a newly written rootfs is over (Tron: `/etc/mowbite/probezeit`), while the mower is at rest and
  has no Wi-Fi connection (at rest means a running OS is in `IDLE` without an emergency; with no OS running, the mower
  always counts as at rest). Configured in `/usr/lib/mowbite/wifi-gesture` (`device`, `code`, `tone_device`, `unit`,
  `profile`; optional `button`). Choose a button whose long press triggers nothing and a key code a long press never
  emits (Tron: On/OK emits code 25; held for 3 s it emits 38, and releasing then cuts power). The platform unit keeps
  the access point up until the deadline in `/run/mowbite/setup-ap.until` and removes the file on exit. No traffic is
  routed through it: the unit disables IPv4 and IPv6 forwarding, keeps both off while active, and tears down the access
  point if that fails (Tron: `mowbite-setup-ap.service`).
- **Restart from the app:** `host.reboot` restarts the whole computer through the gate of an update, without the charging
  contacts. Nothing to do for the platform, but its boards may stay powered meanwhile: measure that the wheels and the
  blade stay still from the last command of the driver to its first one after the start.
- **Power off from the app:** `host.power_off` is only offered where the base contains the executable
  `/usr/lib/systemd/system-shutdown/mowbite-power-off`. systemd runs it with the argument `poweroff` after all services
  have ended and the filesystems are safe; it must cut the power of the boards and motors, not only of the computer.
  The host refuses the call on the charging contacts, but the mower can still be pushed onto them: the program must
  read the contacts itself and leave the power on there, and also when it cannot read them. Measure that the wheels
  and the blade stay still during the cut and that the button starts the mower normally again. With `leave_station` the
  mower first drives 20 cm off the contacts (`undocking.start`, after the checks of a start on the station) and is held
  there. Measure that the contacts have parted there, that the wheels stand on the ground in front of the plate, that
  the mower does not roll back without power, and that `undock_contact_end_time` is longer than its board still reports
  the contact after so short a way.
- **Alarm of a mower carried off (`alarm.settings`):** The logic decides alone, from what the driver reports while the
  mower stands in `IDLE`: the charging contacts, the lift bits of `emergency_reason` (`1 << 3`, `1 << 4`) and `rpm` of
  both drive wheels. In the garden it only counts as carried off once it was lifted or its wheels turned for 2 s at
  5 rpm or more. Measure that the board tells all three while its motors are off, also when someone pushes the mower. A
  mower without lift sensors is then only noticed by its wheels.
- **Siren of the alarm:** `mowbite_sound` repeats the sound of the situation `SIREN` (an upload, or the tone of
  `sound.siren_tone`) at full volume while `logic/alarm` asks for it, with either `output`. Where the board keeps the
  sounds (`os_sounds: false`) there is no tone to choose. Measure how loud it is a few metres away and that the speaker
  and its amplifier stand 600 s of it.
- **Lights of the alarm:** `mowbite_light` flashes all its lights red and white while `logic/alarm` asks for it, also
  over the red of an emergency, as lifting the mower raises one. Nothing to do for a mower with `mowbite_light`; without
  it the alarm has no light. Measure what the lights draw for 600 s.
- **Photos of the alarm:** `mowbite_camera` keeps one of every camera on `hw/cameras` each `photos_seconds` while
  `logic/alarm` asks for it: from `camera/<id>/jpeg` where the camera has `mjpeg`, else from `hw/camera_shot` of its
  `position` (`front` or `rear`), whose `source` must be its id. Nothing to do for a mower with cameras, but they must
  also give pictures at rest and off the contacts. Measure the time to the first photo from rest and the load of all
  cameras at once. With reports on, the newest of them go side by side to `camera/alarm_report`.
- **Position in an alarm:** `gps/absolute_pose` must also carry the solutions without RTK (`SINGLE`, `DGPS`,
  `RTK_FLOAT`) with an honest `accuracy`. The localization drives by RTK only; the alarm follows a stolen mower by any.
- **Modem in an alarm:** While an alarm stands `mowbite_net` asks the host on `mowbite/host/modem` for the modem, 90 s
  at a time, so that the mower is online before it leaves the WLAN. Nothing to do for a mower whose modem the host runs;
  mode `off` stays off.
- **Code of the alarm at the buttons:** Offered where `button_hold_s` is above 0. The buttons node must publish `SHORT`
  of `HOME`, `START`, and `POWER` also in an emergency, or nobody can enter the code on a mower that was lifted. `POWER`
  begins the entry; the code holds it at most three times, so that it never becomes the five presses of the Wi-Fi setup
  gesture.
- **Wi-Fi repeater:** A second Wi-Fi interface repeats the home network, configured in `/usr/lib/mowbite/hotspot.conf`
  (`unit`, `iface`, `uplink_wifi`; optional `hot_c`, 40 to 100 °C, default 70; requires a thermal zone). The host
  configures the firewall (`nftables.py`), and the platform unit enforces:
  - **Supported uplinks:** Repeat only `wpa-psk` networks with keys of 8 to 63 printable characters or 64 hex digits;
    report open, WPA3-only, and Enterprise networks as `KEY_UNSUPPORTED`.
  - **Lease and credentials:** Keep the access point up only while the host's lease is valid
    (`/run/mowbite/hotspot.lease`: `<end> <uplink_wifi>`, with `end` in `CLOCK_BOOTTIME` seconds) and the home Wi-Fi is
    connected. Copy SSID and key of the home profile into the access point profile only (mode 0600, owner root;
    rewritten each time the access point opens and removed when it closes).
  - **Kernel settings and helper:** Set and read back kernel switches (while up: IPv4 forwarding, proxy ARP, and
    `proxy_arp_pvlan` on `iface`; always: IPv6 forwarding off and proxy ARP off on `all` and `uplink_wifi`) and run
    `host/mowbite_host/programs/repeater.py`.
  - **Status reporting:** Write `/run/mowbite/hotspot.state` on every poll with `at` (in `CLOCK_BOOTTIME` seconds; older
    than 15 s counts as a dead unit), `state` (`up`, `held`, or `down`), a `reason` when `held` (`SETUP_AP`,
    `RADAR_CHANNEL`, `NO_UPLINK`, `AP_FAILED`, `HELPER_FAILED`, or `KEY_UNSUPPORTED`), and the connected client count
    with no other client details.
  - **Driver:** With the `bcmdhd` driver (AP6256 and similar), load it with `disable_proptx=1` (Tron:
    `/etc/modprobe.d/mowbite-wlan.conf`). Otherwise opening the access point turns on a transmit flow control that can
    block all sending on the home Wi-Fi until the access point closes.
  - **Router check:** Nothing to do for the platform: while the access point is up, `mowbite-host` pings the router over
    `uplink_wifi` (`host/mowbite_host/router.py`). A silent router closes the access point, and the home Wi-Fi is
    connected again through NetworkManager while the mower is at rest.
  - **Reference and test:** Tron uses `mowbite-hotspot.service` and `mowbite-repeater.service` (dedicated user with only
    `CAP_NET_RAW` and `CAP_NET_ADMIN`). Test: `host/test/test_hotspot.py`.
- **Access from away:** A tunnel into the owner's Tailscale network (`host.remote_*`, `host/mowbite_host/remote.py`),
  off until the owner switches it on and signs the mower in. Offered where `mowbite-host` keeps the broker of the mower.
  - **Kernel:** `TUN` (`/dev/net/tun`), `NF_TABLES`, and `NF_TABLES_INET`; without them the app shows `NO_TUN` or
    `NO_FIREWALL`.
  - **Bundle:** `<os>/tailscale` with `tailscaled` and its link `tailscale`, built by
    `platform/tron/tailscale/compile.sh`. Do not use the ready-made package: it accepts files from other devices past
    the firewall and updates itself.
  - **Ports:** From the tunnel a device reaches only the ports in `TCP` and `UDP` of `remote.py`. A new service with a
    port of its own stays closed there; a method that must not run without someone at the mower belongs in `HomeOnly()`
    of the catalog.
  - **Test:** `host/test/test_remote.py`.
- **Encrypted connection:** A door on port 8443 (`host/mowbite_host/door.py`, program `host/door`) takes TLS connections
  at home and passes them on by path: `/mqtt` to the broker, `/camera/webrtc/` and `/camera/mjpeg/` to the pictures,
  everything else to the app. Offered where `mowbite-host` keeps the broker of the mower.
  - **Bundle:** `<os>/door/mowbite-door`, built by `host/door/compile.sh`. The host keeps a copy in
    `/userdata/mowbite-door`, so an older OS does not take the door away. Never put it into the bundle of the host:
    hosts refuse one with machine code. A new program first shows on 127.0.0.1:9004 that it opens with the key of the
    mower and reaches the broker; if it does not, or is silent on 8443 for a minute after that, the one before stays.
  - **Key:** `/userdata/mowbite-login/tls.key`, made once. Losing it means a new sign-in for every device, so keep that
    folder over updates and leave it out of images that go to more than one mower.
  - **Platform:** Needs systemd with `DynamicUser` and `LoadCredential`, and nothing else on ports 8443, 9003 and 9004. A new
    service of the mower must not trust a caller because it comes from 127.0.0.1: that may be the door.
  - **Not from away:** 8443 stays closed towards the tunnel and the modem.
  - **Test:** `host/test/test_door.py` and `go test` in `host/door`.
- **Login from the start:** An open mower turns its login on once by itself (`host/mowbite_host/login_default.py`): at
  rest, without an open job, once the first start and every update are confirmed. The owner then presses a key at the
  mower and sets the password; turned off later it stays off.
  - **Key:** Needs the key of `/usr/lib/mowbite/wifi-gesture` (one short press). A mower without one stays open.
  - **Installer:** Calls to `rpc/request` go without a login only until a minute after its last `host.confirm_start` or
    `update.set_channel`.
  - **Test:** `host/test/test_login_default.py`.
- **Owner SSH access:** Controlled via `host.ssh`, active only when `/etc/ssh/sshd_config.d/mowbite.conf` and
  `ssh.socket` are present. It needs a login with a password; when the login comes on or is turned off, SSH goes off and
  `passwd -l root` locks the password.

### 4.8 Base system updates (optional)

The base system (Ubuntu, units, configuration) comes with the installer. A new one can come through the app as a second
system beside it (Tron), so that no mower needs a cable for it:

- **Layout:** `/systems/<id>` on the rootfs partition holds a whole system. `base_init.sh` in the place of `/sbin/init`
  of the partition starts the first one of `/systems/select` that has a start left, by `pivot_root`, else the system of
  the partition. No partition is written, the first system keeps all but the owner's settings (`carry` below), and the
  kernel finds systemd at `/etc/init` should that script ever fail to run.
- **Writer:** `host/mowbite_host/programs/base_write.py` is part of the host bundle, so that it reaches mowers whose base
  does not know it yet. It takes the package of `make-image.sh --update` (signed for `mowbite-base`), and checks every
  file when it is unpacked and again before the system is chosen.
- **What the mower keeps:** `SHARED` folders exist once and both systems mount them, `OWN` files are copied and compared,
  and the users of the OS keep their numbers. Whatever a mower writes outside `/userdata` has to be in one of these
  lists, or it is gone after the update.
- **What the owner changes later:** SSH, the password of root and `SETTINGS` (the broker's files among them) go into
  every system that may still start, by `carry` after each change, so that going back never opens what the owner closed.
  `back` of `status` names the system the mower goes back to and whether it has them.
- **Versions:** `base.json` of the package names `serial` (the commit time, as in every bundle) and `host`, the oldest
  serial of `mowbite-host` that may install it. The installed system says its serial in `/usr/lib/mowbite-host/bundle.json`.
- **Trial:** One start. The host confirms a healthy system within 20 min of the start; without that `base_init.sh`
  restarts the mower, also when systemd never came up, and the system before runs again.
- **Host:** `base` of `update.status` (`host/mowbite_host/base_update.py`) is there where a key of `allowed_signers`
  holds for `mowbite-host`. An update starts only with `confirm`, never by the automatic, through the
  gate of a kernel update and never beside one. `mowbite-update-recover` holds the OS until its result: its unit runs
  while `/var/lib/mowbite-host/base.json` or `/etc/mowbite/base-trial` (a system on trial) exists. `publish.py`
  takes the package as component `base`; for the installer `publish.py --base` takes the release with the `base.json`
  that was built here. A bundle or kernel that needs a newer base says so with `BASE_TOO_OLD`: raise
  that number only once every mower with an older base can get the new one without a cable.
- **Test:** `host/test/test_base_write.py` (writer), `host/test/test_base_update.py` (host, also against the writer).
  Before the first package is published for a platform, measure on a mower: a panic, a hang under the watchdog and a
  system without systemd each end in the system before.
- **Never in a package:** The trial mark of the first installation (Tron: `/etc/mowbite/probezeit`). It would send a
  mower without a cable into its loader.

---

### 4.9 Firmware of the boards (optional)

A mower whose boards take their firmware over the port of the driver can bring it along. `programs/mcu_flash.py` of the
host does it for the Tron:

- **List:** `IMAGES` binds each firmware by its sha256 to one board, its port and its address. The bootloader takes any
  file, so nothing else may name a target. Offer only a version the driver knows (`cutter_firmware`, `chassis_firmware` of
  `platform.yaml`), else the mower stays locked after the update; the test compares the two. The files themselves are the
  vendor's and never go into the repo.
- **One program per port:** the OS is stopped for a flash, and the program refuses a port that another one has open.
- **Half written:** the state on the disk names the board before the first byte. Until the same flash went through and the
  board told the new version, `intact` of `status` is false, no other board is written and the mower must not drive.
- **Doubt:** a state that cannot be read may hide a half written board, so `intact` is false and `unsure` true. `settle`
  ends that without a flash once every board tells its version, else it names a silent one. Raise `FORMAT` when `half`
  changes its meaning; other keys may come and go.
- **Not to be ended:** it runs in a unit of its own, ignores signals from the first byte on and ends by itself in less
  than 300 s. `status` is the only word about it, also after a loss of power.
- **Test:** `host/test/test_mcu_flash.py`, a loss of power at each write among it. Measure on the mower: what the wheels,
  the blade motor and STOP do while each board is in its bootloader, a loss of power in between, and first of all the way
  back for a board that no longer starts. Also whether another board goes on telling the version of one that is in its
  bootloader: `settle` and the end of a flash rely on its falling silent.

## 5. Safety measurement

Complete this before the mower ever drives autonomously. Place the mower on blocks with the wheels free, the blade disc
removed, and someone standing at the stop button. Run the driver standalone: keep `mowbite-host` stopped throughout
(section 4.3) and restart the OS afterward (along with `mowbite-host` if it was running). On the Tron,
`platform/tron/rootfs/files/usr/sbin/mowbite-measure` handles this and runs `tools/yf/measure.py` from the installed
bundle, which defines one test sequence per platform (`--platform`). Add your platform there, defining `STOP_BUTTONS`
(its stop buttons), `STANDSTILL_STEPS` (steps that move nothing), and `STOP_LATCHES` (whether the board holds stop until
release). Any such tool must stop the OS only from `IDLE` (rechecked right before stopping), only run read-only checks
without stopping any service when started without a terminal (`mowbite-measure` then runs just T0), and ignore `SIGPIPE`
during cleanup so services always restart.

1. On every run, before any motor turns: press and release each stop button, verifying it registers in `hw/status` and
   then clears. If any button fails to show, sticks, or re-triggers, abort before running any motor step.
2. Measure how long the board holds the last setpoint without the host (`failsafe_without_host`), and check frame order
   (Tron holds for ~3.6 s, stopping ~0.23 s after a standalone heartbeat, hence `speed_heartbeat: later`).
3. Verify stop button, lift, and left/right bumpers with the wheels turning: the wheels must stop with the expected
   reason bits and remain latched until release. Lift each side and the whole mower by hand, noting the tilt angle at
   which lift triggers (or confirming that it does not).
4. Test driving on blocks: forward, reverse, and turning left and right in the expected directions.
5. Test the blade last, with the blade disc still removed: briefly, on blocks, with heights within limits. While the
   blade spins, stop button, lift, and bumpers must stop it just as in step 3.

Afterward, either set `safety_measurement_date` in the driver parameters or let setup record it via the `summary` step
(after all safety steps and the `dimensions` stage pass with a valid clock). Without it, the mower accepts remote
control only (`NO_SAFETY_MEASUREMENT`).

If a safety step fails later for a reason marked to close the lock (`closes` in `x-reasons`), the safety lock engages
immediately (`<data_dir>/safety_lock.json`, read via `mowbite_hold::SafetyMeasured`) and opens only when that step
passes again. If firmware differs from what was measured, drivers with firmware lists block motion, while drivers
without lists (`xcore_driver`) record an `OTHER_FIRMWARE` notice. `setup.export` shares setup results without map,
location, network, or device IDs (only `device_hash`); keep any new checks free of private data as well.

First drive on the ground: supervised, blade disc removed, RTK fix active, capped at 0.3 m/s.

---

## 6. Optional hardware

Topics and services of platform processes besides the driver (each optional; message types are in `mowbite_msgs` unless
qualified):

| Process | Direction | Name | Type |
|---|---|---|---|
| dock marker | publishes, reliable, volatile, depth 10 | `hw/dock_marker` | `DockMarker` |
| dock marker | subscribes | `hw/dock_marker_request` | `std_msgs/Empty` |
| camera | publishes, latched, depth at least its number of cameras | `hw/cameras` | `Camera` |
| camera | publishes, best effort | `camera/<id>/jpeg`, `camera/<id>/jpeg_plain` | `sensor_msgs/CompressedImage` |
| camera | publishes | `vision/detections` | `Detections` |
| camera | service | `hw/camera_shot` | `CameraShot` |
| camera | service | `/camera/<id>/unlock` | `std_srvs/Trigger` |
| obstacle sensor | publishes, reliable | `hw/obstacles` | `Obstacles` |
| obstacle sensor | publishes, reliable | `hw/obstacle_images` | `ObstacleImage` |
| obstacle sensor | subscribes, latched | `hw/obstacle_sensitivity` | `std_msgs/String` |
| obstacle sensor | subscribes, latched | `obstacles/photos_wanted`, `obstacles/photos_people` | `std_msgs/Bool` |
| watch sensor | subscribes | `hw/rear_watch_request` | `std_msgs/Empty` |
| any of them | subscribes, reliable, volatile | `hw/standby_request` | `std_msgs/Bool` |
| one of them | publishes, latched | `hw/standby` | `std_msgs/Bool` |
| any of them | publishes, latched | `bridge/sensor_info` | `SensorSpec` |
| any of them | publishes | `bridge/sensor_value` | `SensorValue` |
| any of them | subscribes, best effort, depth 1 | `hw/status` | `HardwareStatus` |

None of these processes publishes or calls anything that drives the wheels or switches the blade.

### 6.0 Standby (optional)

A mower that only stands needs neither cameras nor full clocks. With `standby: true` in `hw/capabilities` the user gets
the setting `standby` (off from the factory). After 10 min in which nobody was at the mower or in the app, the logic
sends `true` on `hw/standby_request`, once a second and at once on every change; otherwise `false`.

- Rest only while the last message is at most 3 s old and says `true`. A message that stays away means awake, so a
  logic that stops leaves nothing switched off.
- Tell on `hw/standby` whether the platform rests, from one process only. Repeat `true` once a second while it rests:
  silent for 5 s the process is gone, and the platform counts as awake. Send `false` only once the clocks are back to
  normal, and as the first message after a restart. It tells the rest, not the health: send `false` at most 10 s after
  the request ended, also when a camera does not come back; that one then has no sight (`NO_SIGNAL`), and the mower goes
  on slowly.
- What a process switches has to come back without it as well: prefer governors that follow the load over fixed clocks.
- Moving wheels, a blade that may turn, or an `hw/status` older than 1 s end the rest at once, whatever is asked. Only a
  camera that shows pictures and stops nothing may wait for the end of the request.
- An obstacle sensor that rests keeps sending `hw/obstacles` with `sight: false` and `STANDBY`; that causes no message
  to the user. A camera that rests stays `available` on `hw/cameras`: opening its picture wakes it.
- Never rest what stops the mower: driver, emergency stop, bumpers, lift sensors, IMU, watchdogs, and the rates on the
  link to the motor board stay as they are.
- Before you offer it, measure the power, the time until the sight is back, and at least 50 stops and starts of the
  cameras.

Before it drives, the logic sends `false` and waits at most 15 s for `hw/standby` and for the sight ahead. Without the
sight it then drives slowly, as with sensors that fail; while the platform still rests it refuses to drive (`STANDBY`).

### 6.1 Lights

`mowbite_light` drives a WS2812 LED strip over `spidev` (`light.*`). Parameters under `mowbite_light`: `output` (keep
`none` until verified on the mower, then `spidev`), `device`, `leds`, `buffer_leds`, `strips`, `frame_rate`,
`max_brightness`, `max_current_ma`, `ma_per_channel`, `low_battery`, `file` (with `output: file`, for simulation), and
`data_dir` (where the light profile is stored). It runs inside the shared container (the Tron adds it to `after` in
`start.Parts`). Grant device permissions via a udev rule (`60-mowbite-spidev.rules`) or pass the device into Docker. On
the mower, enable `spidev` and verify with a single `light.preview`.

### 6.2 Cameras

The platform captures frames and `mowbite_camera` streams them to the app (`camera.list`, `camera.stream`,
`camera.unlock`; up to two viewers at a time). Examples: `tron_vision`, `tron_stereo`, `tron_side`, `tron_rear`.

A camera process must follow these rules:

- **Process isolation:** Run in its own process (`start.own_process`, launched only when hardware drivers are enabled
  and an `/etc/mowbite/os.conf` switch permits it; pass the same name, at most 32 characters from letters, digits, `_`,
  or `-`, to the node as `process`). Limit restarts to three in a row (a continuous 600 s run resets the counter to 0),
  set `oom_score_adj` to 1000, lower priority via `nice`, and keep CPU affinity separate from the driver. A second
  camera using the same node runs as a second process in its own namespace, with absolute topic names inside the node,
  shared parameters under `/**/<node>`, and camera-specific overrides under `/<namespace>/<node>`.
- **Topic discipline:** Use only the topics and services of its role from the table above (plus diagnostics outside
  `hw/*`, such as `tron_rear/marker_pixels`) and never anything that drives the wheels or switches the blade; a test per
  node checks its exact publisher and subscription lists (`tron_vision/test/test_*_node.cpp`).
- **Watchdogs:** Attach the executor via `mowbite_watch::Attach` and check in with a `Watch` from the capture thread
  (exits with code 86 if either stalls).
- **Streaming (`mjpeg`, `webrtc`, or both):** Republish the camera's `hw/cameras` entry whenever a field changes. For
  `mjpeg`, publish on `camera/<id>/jpeg` only while subscribed, with `format: "jpeg"` and at most 4 MB per frame. For
  `webrtc`, expose an RTSP server on loopback with `source` in `hw/cameras` set to `rtsp://127.0.0.1:<port>/<id>` (the
  only form the OS accepts), served over TCP since the OS pulls with `rtspTransport: tcp`; encode H.264 Constrained
  Baseline up to 1280x720 at Level 3.1 for browser compatibility; start capture on `PLAY`, stop when the connection
  closes, and return 503 to `DESCRIBE` whenever streaming is unavailable. A camera that draws overlays must also offer
  an unannotated feed (`detections` in `camera.stream`) on `camera/<id>/jpeg_plain` for MJPEG and `<source>_plain` for
  WebRTC; because the OS exposes it under `<id>_plain`, no camera ID may end in `_plain`.
- **Kernel crash protection:** Never stream while the blade may turn if the camera driver can crash the kernel
  (`BLADE_RUNNING`, checked via `BladeMayTurn` in `mowbite_msgs/blade.hpp`; `DRIVER_MISSING` while `hw/status` is absent
  or older than 1 s on arrival). Run a self-test once per boot while stationary with the blade off (`SELF_TEST`), and
  lock the camera after a kernel crash (`LOCKED_AFTER_CRASH`). `/camera/<id>/unlock` clears only that camera's lock and
  returns `success: true` with the lock reason, or `success: false` with `"not locked"`; the OS calls it only at rest.
  Set `stream_while_mowing: true` only after measuring how long the blade continues running without the host.
- **Vendor artifacts and limits:** Load vendor runtimes and models strictly from the mower's local storage (never from
  the repo, bundle, or image) and validate the model on load. Enforce resource limits in-process without relying on
  memory cgroups (memory cap, inferences per second, thermal pause, frame deadline).
- **Permissions and hardware access:** Grant device permissions via system groups and udev rules
  (`sysusers.d/mowbite.conf`, `60-mowbite-stereo.rules`), and assign USB cameras a fixed symlink by USB ID
  (`60-mowbite-rear.rules`). Apply hardware register settings only via a root helper at boot or through a single-line
  request file, never directly from the ROS node.
- **Measurement cameras (dock marker, watch):** Never hardcode calibration defaults (`NOT_SET_UP`), determine mount
  geometry from a reference run, and always prioritize measurement over live streaming.

**Emergency snapshots (optional, `camera_shots` in `hw/capabilities`):** `hw/camera_shot` replies immediately from
buffered frames with the latest frame at or before `before` (at most `MAX_AGE_S`, 1 s, older), encoded as JPEG up to 100
KB, setting `source` to the camera ID used on `hw/obstacles` (so the OS can tell whether the picture shows a person);
otherwise return `OFF`, `NO_FRAME`, `INVALID` (unknown direction), or `FAILED`.

**`mowbite_camera`:** Launch alongside the camera processes with `start.camera_service(...)`. The app must reach ports
8890 (MJPEG), 8889 (WHEP), and 8189/UDP (ICE); port 9997 and RTSP stay bound to loopback. Set `public_host` when the app
reaches the mower under another address. `webrtc` requires MediaMTX (bundled in `docker/os.Dockerfile`, elsewhere
configured via `media_server`), working files in `runtime_dir` (default `$RUNTIME_DIRECTORY`, else `/tmp`), and host
networking in Docker. `position` in `hw/cameras` indicates where the camera points.

**One-way talk from the app over the speaker (optional, `talk.start`):** Requires a host sound card (`output: alsa`), a
`webrtc` camera, `talk_path` under `mowbite_camera`, and `talk_max_gain` under `mowbite_sound` (0 to 1, measured on the
mower; 0 disables talk). No camera may use `talk_rtsp_port` (8554). Test: `test_talk.py`.

### 6.3 Obstacle sensors

The platform reports where objects are; `mowbite_obstacles` interprets them uniformly across all sensors. Bumper and
lift always remain the primary emergency stops. Even without vision sensors, a bumper hit while driving forward creates
a temporary avoidance circle (requires accurate `robot_width` and `robot_outline`; see `test_bump_circle.py`).

An obstacle sensor must:

- Be listed in `obstacle_sources` in `hw/capabilities` (using the camera ID if it is a camera). On-demand sensors go in
  `obstacle_watch_sources` (Tron: `rear` from `tron_rear`) and subscribe to `hw/rear_watch_request`.
- Publish `hw/obstacles` at a fixed rate of at least 4 Hz, even with no detections (a frame stamped more than 1 s behind
  the latest pose, or a 1 s gap without frames, counts as no sight): include the capture timestamp (host clock), `sight:
  false` with a reason when visibility is lost, and an honest visibility sector starting where the lowest ray meets the
  ground.
- Report each obstacle on the ground in `base_link` (center, radius, height or `NaN`, covariance) with `kind` set to
  `PERSON`, `ANIMAL`, `OBJECT`, or `UNKNOWN` (any unrecognized value is treated as a person) and `score` from 0 to 1 (1
  for `UNKNOWN`). Below `min_score_<kind>` (default 0.5) the OS drops objects; persons and animals still slow the
  mower and keep a stop that already holds, so publish them down to the lowest score you trust. Map detector classes in
  `platform.yaml`, default unknown classes to `OBJECT`, and filter out the charging station, drain covers, and leaves.
  Place any person or animal without a reliable ground position into `unplaced`, never with a fabricated position.
  This includes one placed beyond `view_range_max` whose bounding box is large enough to stand close
  (`mowbite_obstacles::MayStandNear`): slopes and feet hidden in grass push the computed position too far away. Between
  2 m (`mowbite_obstacles::kNear`) and `view_range_max` such a one, placed by its ground position alone, goes into both
  `obstacles` and `unplaced`. Set `person` in every message whose frame shows a person at any distance: the OS then
  keeps no photo of that moment unless photos of persons are switched on.
- **Two models on one picture:** Send one message per frame with the finds of both. Report a thing both see once, at the
  nearer of the two places and with the higher score. Wait for the slower model only as long as the rate above holds;
  where its result is missing for a frame, put the persons and animals it saw last into `unplaced`, so that a frame it
  has not looked at does not clear them (Tron: `stereo_model` `both` in `platform_tron`).
- **Things without a class:** Report what sticks out of the ground but has no class as `UNKNOWN`, never a second time
  what is already reported with one; a find counts wherever it lies. Set `shape_range_max` in every message to how far
  the sensor saw the ground in the way of the mower well enough to tell that nothing sticks out of it (0: it did not):
  only within it is an `UNKNOWN` no longer found taken for gone. The app lists them with a photo and without an event;
  those an object would have stopped the mower for while mowing carry `would_stop`. They stop nothing until
  `unknown_stops` is true under `mowbite_obstacles`: set it only once `would_stop` was counted on real lawns.
- **Validity checks:** The OS treats a frame as having no sight if the sector, position, score, radius, or covariance is
  non-finite (`height` may be `NaN`), the sector violates `0 <= view_range_min < view_range_max`, more than
  `UNPLACED_MAX` (16) entries are unplaced or the bearing of one lies outside the sector, or no pose lies within
  `pose_gap` (0.25 s) of the frame stamp (`NO_POSE`). A spot is considered clear only across consecutive frames with
  valid sight.
- **Watch sensors (on request):** Each request holds for `REQUEST_HOLD_S` (3 s, `DockMarker.msg`); publish only while
  active, at least 2 Hz, including `sight` and reason in every message. Report `NOT_SET_UP` only if the model, lens, or
  mount is missing, because the OS then reverses without waiting for the sensor; a model that is present but fails to
  open is `NO_SIGNAL`, and the platform retries it (Tron: three times, 10 s apart). The sector may cross `±pi` (sweeping
  counter-clockwise from `view_angle_right` to `view_angle_left`). When sharing a camera with the dock marker, the dock
  marker takes priority.
- Project bounding boxes using `mowbite_obstacles::ground` (measure camera mounting accurately: 1 degree of pitch error
  shifts a point 2 m ahead by 0.3 m).
- Publish photos on `hw/obstacle_images` only while `obstacles/photos_wanted` is true (at most one per second, JPEG
  under 100 KB), matching the `header.stamp` and `source` of the corresponding `hw/obstacles` frame whose obstacles
  carry bounding boxes (`box_x`, `box_y`, `box_w > 0`, `box_h`), and omit any photo containing a person (or within 1 s
  of one) while `obstacles/photos_people` is false.

**Modes and calibration:** Controlled by `obstacle_mode_max` in `hw/capabilities` (default `1`, show only). The user's
`obstacle_mode` is avoid unless changed, so every mower does at once what this maximum allows, and one that saved the
former default off goes to avoid once where the maximum is `3` (`new_defaults.h`). Raise to `2` (stop) only after
measuring detection range and latency per class on the mower and counting stops recorded in show-only mode. Raise to `3`
(avoid) only after observing real stops and measuring braking distance and clearance. From `2` on, sensors ahead that
report no sight for 10 s (dark, covered, no signal) cap the speed at the follower's `speed_slow` until they see again
for 3 s: report `sight` false honestly, and set `speed_slow` to a speed safe to drive blind. List calibrated levels in
`obstacle_sensitivities` (subset of `careful`, `normal`, `relaxed`, in that order; empty offers no choice) and follow
`hw/obstacle_sensitivity` (unknown values default to `normal`). Only `OBJECT` thresholds change across sensitivity
levels; persons and animals require the same score at every level. Expose a level only after measuring its misses and
false stops. Leave `mowbite_obstacles` zone and confirmation parameters at their defaults until the sensor is measured.
Before measuring lens calibration manually, check whether the camera module stores one (Tron: per-unit calibration in
the module's EEPROM).

**Narrow strips** (mown forward and exited in reverse): the blade is always off in reverse. A mower without a watch
sensor backs out blind; before running the first strip, measure what stops it in reverse and how far it travels. The
app tells by `rear_watch` of `robot_state` which of the two it is.

**Simulation:** Use `fake_obstacles` with a scene file; tests `test_obstacles.py`, `test_obstacle_stop.py`, and
`test_obstacle_avoid.py`.

### 6.4 Mobile modem

Managed by `mowbite-host`: add a `Hardware` entry under your platform name to `HARDWARE` in
`host/mowbite_host/modem.py`:

- `name`, `at_port`, `net` (RNDIS or ECM interface with a fixed name via `.link` file), `dial`, `hangup`, and optional
  `driver`,
- `hold`, `pulses`, `settle`, and `boot_wait` for power-on timing (measure the vendor's sequence first).

The AT commands for roaming, power-off, and signal strength (`AT+QCFG="roamservice"`, `AT+QPOWD`, `AT+QCSQ`) are
Quectel-specific and hardcoded in `host/mowbite_host/cellular.py`; supporting another modem vendor requires changes
there.

The rootfs requires `libnftables1` with JSON support and a kernel with `NF_TABLES` and `NF_TABLES_INET`. Disable IPv6 on
`net` (including via a file under `/etc/sysctl.d`); the cellular network must assign a private IP address (operator
NAT). Add `interface-name:<net>` and `driver:<driver>` to NetworkManager's `no-auto-default`. For eSIM support, build
`lpac` as a standalone binary (`platform/tron/lpac/compile.sh`, driver `at_csim`; verify that `AT+CSIM` handles long
exchanges). The host looks for `<os>/lpac` inside the bundle first and falls back to `/usr/lib/mowbite/lpac`, expecting
the binary at `bin/lpac` with its libraries resolved relative to it (verified with `ldd` during bundle checks). Test
with `host/test/test_cellular.py` using your modem's real responses.

---

## Checklist

- [ ] Driver: ROS-free protocol library with gtests, zero compiler warnings, `clang-tidy` clean,
  `mowbite_component_register` and `StartupOnly`, watchdog attached
- [ ] Driver duties (1.3): speed clamping, blade lease and limits, charging, hold, stop frames, firmware reporting,
  `hw/status` at about 10 Hz, GNSS datum on `bridge/params`
- [ ] New emergency bits registered in the catalog (`EmergencyBits()`, count in `test_catalog.cpp`, `kApi` bumped)
- [ ] Fake board added; `test_driver_contract.py` passes with your case; startup-window test like `test_hw_start.py`
  added if applicable
- [ ] Platform added to tests that enumerate platforms (`test_setup_motion.py`, `test_config_consistency.py`)
- [ ] Platform package: `geometry.yaml`, `platform.yaml` (all `<platform>` values set, borrowed values marked),
  `platform.py` with `ABOUT`, registered in the ament index; `test_layers.py` green
- [ ] `robot_shape` built from measured points, covered by the bounding box or `robot_outline`
- [ ] `dock_footprint` and docking values measured; with a dock marker, bring-up order from 3.4 followed
- [ ] `gnss_receiver_time` enabled only with true receiver UTC; `rtc` and `allowed` enabled only after their
  measurements
- [ ] `setup/setup.yaml` matches this mower's inputs, with `within` measured from the board; `test_setup_<name>` passes
- [ ] Setup step `hardware` included where the platform uses the hardware switch (`MOWBITE_HARDWARE`)
- [ ] Input learning (if used): `inputs_assign` with `restart`, tested against a real launch
- [ ] `hw/silence` and `hw/end` with bounded `silence_max`; `wheels` stage uses this board's `stop_max` and `emergency`;
  `test_setup_motion_<name>` passes
- [ ] `blade_allowed`, `hw/silence` with `blade`, and `blade` setup step using this board's measured bounds
- [ ] Owner firmware measurement (optional): `firmware_source`, `device_hash`, `measured_firmware`, speed limit,
  re-latch when the measurement ends, `hw/link_stats`, and failing fake-board variants tested
- [ ] `mowbite.launch.py platform:=<name>` starts cleanly; driver restarts latched; custom container nodes attached to
  the watchdog (`test_stack.py`)
- [ ] Simulation verified: mowing, returning home, docking, and `app_interface_check`
- [ ] Deployment path ready; log and journal limits configured; `data_dir` writable
- [ ] MowBite Updater (from OpenMower): line in `models.txt`, `texts` in `models.json`, icon added; `test_update.py`
  green
- [ ] `mowbite-host`: base version bumped if needed, two keys in `allowed_signers`; `test_e2e.py` green
- [ ] Planner and app started via the `active` symlink; `mowbite-update-recover.service` installed in rootfs
- [ ] Setup access point and repeater (if used): units keep forwarding off where required; `test_hotspot.py` green
- [ ] App served without root, `/cgi-bin/*` returns 404, CORS headers per 4.4, broker WebSocket open
- [ ] Every stop button verified in `hw/status` (triggered and cleared) before any motor turns
- [ ] Safety measurement completed and date set (or `summary` step passed)
- [ ] Without a watch sensor: reversing out of a narrow strip measured before the first run
- [ ] Optional hardware verified: lights (device permissions, `output` enabled after visual check), cameras (own
  process, limits measured, ports reachable, each protocol verified once, `stream_while_mowing` only after measurement,
  vendor files only on the mower, `talk_max_gain` measured), obstacle sensors (listed in `obstacle_sources` or
  `obstacle_watch_sources`, classes mapped, rate, sight, honest sector, mount measured, photos only on request and
  without people, mode and sensitivities raised only after measurements), modem (`Hardware` entry measured,
  `no-auto-default`, `test_cellular.py`)
- [ ] First drive on the ground supervised: blade disc removed, RTK fix active, at most 0.3 m/s
