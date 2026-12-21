# Stock Betaflight contract for the DE-Pilot adapter (spike MV-0068)

Status: draft for review. This document defines the UART, receiver, command
and telemetry contract of stock Betaflight release 2026.12.2 for the future
DE-Pilot Betaflight adapter. The target board is SPEEDYBEEF405V4.

## 0. Evidence labels

Each statement has one of these labels:

- **[source]**: read in the stock Betaflight 2026.12.2 source tree
  (tag `2026.12.2`, commit f2dcc029b) or in the board configuration tree
  (`configs/SPBE/SPEEDYBEEF405V4/config.h`). File names are given.
- **[SITL]**: observed on the simulator. No SITL runs were part of this spike.
  The SITL column is empty.
- **[bench]**: observed on hardware. No hardware ran in this spike.

All statements in this document are **[source]** unless marked otherwise.
The dependent tasks must confirm the behaviour on SITL and on the bench.

## 1. One supported stock configuration

### 1.1 Firmware and board

- Release: stock Betaflight 2026.12.2. **[source]**
- Board: SPEEDYBEEF405V4, STM32F405. **[source]** `config.h`
- Gyro: ICM42688P. Barometer: DPS310. No magnetometer on the board. **[source]**
- Target defines in the board configuration:
  - `SERIALRX_UART = SERIAL_PORT_USART2` — the receiver port. **[source]**
  - `MSP_UART = SERIAL_PORT_UART4` — the MSP port. **[source]**
  - `ESC_SENSOR_UART = SERIAL_PORT_UART5` — ESC telemetry. **[source]**

### 1.2 UART capabilities

- UART1, UART2, UART3, UART4 and UART6 have a TX pin and an RX pin. **[source]**
- UART5 has only an RX pin (PD2). It has no TX pin. It cannot carry telemetry
  or MSP. Do not plan to use UART5 for the adapter. **[source]**
- The USB VCP is not a UART. It carries MSP by default. **[source]**

### 1.3 Serial function model

Serial functions are bit flags in `io/serial.h`. **[source]**

| Function bit | Value | Meaning |
|---|---|---|
| FUNCTION_MSP | 1 | MSP configuration and control |
| FUNCTION_GPS | 2 | GPS receiver |
| FUNCTION_RX_SERIAL | 64 | serial receiver input |
| FUNCTION_BLACKBOX | 128 | blackbox logging |
| FUNCTION_TELEMETRY_MAVLINK | 512 | MAVLink telemetry output |

Modern configuration does not use the legacy `serial` command. The
configuration is per-feature settings **[source]** `io/serial_feature_map.c`:

- `msp_1_uart` … `msp_3_uart` and `msp_N_baud`: up to three MSP ports.
- `telemetry_1_protocol` … `telemetry_3_protocol`, `telemetry_N_uart`,
  `telemetry_N_baud`: up to three telemetry provider ports.
- `rx_uart`: the serial receiver port.
- `gps_uart`: the GPS port.

Default MSP baud rate: 115200. **[source]** `serialDefaultPortBaud`

The sharing rules are in a comment in `io/serial.c`. **[source]**

1. MSP can share one port with blackbox or with one telemetry provider. The
   telemetry output takes the port when the craft is armed or when
   BOXTELEMETRY is active. MSP is released then. MSP is allocated again when
   the craft is disarmed. **[source]** `fc/core.c`
2. The serial receiver can share one port with FrSky, LTM or MAVLink
   telemetry. The receiver uses the RX line. The telemetry uses the TX line.
   **[source]**
3. No other combination is valid. **[source]**

The configuration is valid only when a minimum of one MSP port exists.
The USB VCP holds MSP in the default configuration. **[source]**

### 1.4 The supported configuration for the adapter

The supported stock configuration is:

| Port | Function | Baud rate | Direction |
|---|---|---|---|
| USB VCP | MSP | n/a | configurator, bench use |
| UART2 | RX_SERIAL (SERIALRX_MAVLINK) + TELEMETRY_MAVLINK | 460800 | bidirectional MAVLink: RC override and commands in, telemetry out |
| UART4 | MSP (target default) | 115200 | MSP configuration access |
| UART5 | ESC sensor | — | RX only, not usable for the adapter |

This uses the target defaults. `SERIALRX_UART` is USART2 on this board.
**[source]**

One UART is sufficient. When the receiver protocol is MAVLink
(SERIALRX_MAVLINK, provider index 16) and the telemetry protocol on the same
port is MAVLINK, the one UART carries both directions
**[source]** `rx/mavlink.c`, function `mavlinkTelemetryOnRxPort()`:

- inbound: RC_CHANNELS_OVERRIDE, commands, RADIO_STATUS;
- outbound: the full MAVLink telemetry stream.

Two UARTs are necessary only in these cases:

1. The receiver is not MAVLink (for example CRSF/ELRS) and MAVLink telemetry
   is also necessary. Then the receiver stays on UART2 and MAVLink telemetry
   moves to a second UART, or shares the MSP port on UART4.
2. MSP access is necessary in flight on a port that MAVLink does not release.

The MAVLink default baud rate on the RX port is 460800. This is the ELRS
TX-module default. **[source]** `rx/mavlink.c`. When a MAVLink telemetry
provider is on the same port, its baud rate applies. The telemetry default
is 57600 when the baud is AUTO (the minimOSD default). **[source]**
`telemetry/mavlink.c`. The adapter must use one explicit baud rate on both
sides. Recommended: 460800 on UART2.

### 1.5 Channel map

- `rcmap` default: `AETR1234`. Channel 1 is roll (aileron), channel 2 is
  pitch (elevator), channel 3 is throttle, channel 4 is yaw (rudder).
  Channels 5 to 8 are auxiliary. **[source]** `RX_MAPPABLE_CHANNEL_COUNT` = 8.
- PWM range: 1000 to 2000 µs. Center: 1500 µs. Valid extended range:
  885 to 2115 µs. **[source]**
- `rx_min_check` default 1050 µs, `rx_max_check` default 1900 µs. **[source]**
- SERIALRX_MAVLINK supports 18 channels. **[source]** `rx/mavlink.c`
- In RC_CHANNELS_OVERRIDE, a channel value of 0 or UINT16_MAX means
  "do not change this channel". Values apply immediately. **[source]**

## 2. Modes, commands, arming, receiver ownership

### 2.1 Mode identifiers

`bfMavMode_e` in the MAVLink telemetry code defines the mode order.
**[source]** `telemetry/mavlink.c`

| ID | Name | Meaning |
|---|---|---|
| 0 | ACRO | rate mode, no self-level |
| 1 | ANGLE | self-level, angle limit |
| 2 | HORIZON | self-level with flip freedom |
| 3 | ALT_HOLD | altitude hold |
| 4 | POS_HOLD | position hold |
| 5 | AUTOPILOT | mission execution |
| 6 | RTL | return to launch |
| 7 | FAILSAFE | failsafe active |

The firmware advertises these modes in AVAILABLE_MODES. FAILSAFE is marked
NOT_USER_SELECTABLE. **[source]**

The HEARTBEAT `custom_mode` field reports the active mode with this priority:
FAILSAFE > RTL > AUTOPILOT > POS_HOLD > ALT_HOLD > HORIZON > ANGLE > ACRO.
Only the highest active mode is reported. `base_mode` sets the stabilize
enabled flag unless the mode is ACRO. `system_status` is CRITICAL when the
craft is armed and failsafe is active, ACTIVE when armed, STANDBY when
disarmed. **[source]**

A mode command (`applyMavCustomMode`) works as follows **[source]**:

- ACRO clears all override boxes.
- Each other mode first clears the override boxes, then sets exactly one box.
- The adapter must not assume that two modes can be active at one time.

### 2.2 Command support matrix

Inbound MAVLink commands compile in when
`ENABLE_TELEMETRY_MAVLINK_COMMANDS` is 1. This is the default when MAVLink
telemetry is compiled in. **[source]** `common_post.h`

| Command | Support | Notes |
|---|---|---|
| MAV_CMD_COMPONENT_ARM_DISARM | disarm: yes, arm: compile-gated | see 2.3 |
| MAV_CMD_DO_SET_MODE | yes | custom_mode selects one mode, see 2.1 |
| MAV_CMD_NAV_RETURN_TO_LAUNCH | yes | sets RTL |
| MAV_CMD_DO_SET_HOME | yes | sets home position |
| MAV_CMD_DO_REBOOT_SHUTDOWN | yes | reboot is deferred until the ACK is sent |
| MAV_CMD_SET_MESSAGE_INTERVAL | yes | overrides the stream rate of one message |

The mission protocol (MISSION_COUNT, MISSION_ITEM, MISSION_REQUEST,
MISSION_ACK and the download direction) compiles in when
`ENABLE_FLIGHT_PLAN` is on. It is on in the default build. **[source]**
`telemetry/mavlink_mission.c`:

- Maximum 30 waypoints. Fence items are held in RAM only.
- MISSION_CURRENT is sent at 1 Hz during a mission.
- Retransmission: 1500 ms timeout, 5 retries.

### 2.3 Arm checks

- `ENABLE_REMOTE_ARM` is a compile-time flag. Default: 0.
  **[source]** `common_post.h`. Stock cloud builds cannot arm through
  MAVLink. The disarm path is always compiled in when commands are enabled.
- When `ENABLE_REMOTE_ARM` is 1, an arm command routes through `tryArm()`.
  `tryArm()` runs the full `updateArmingStatus()` checks. There is no bypass.
  **[source]** `common_post.h` comment, `fc/core.c`
- Arming disable flags block arming: no RX signal, MSP override active in
  some configurations, throttle not low, angle too large, calibrating,
  and the other standard flags. **[source]** `runtime_config.h`
- `disarm()` always clears the external override state. **[source]**
  `fc/core.c`
- MSP_SET_ARMING_DISABLED (99) uses a bitmask per client. Each client must
  release its own bit. An active bit disarms the craft immediately when it
  is armed. **[source]** `msp/msp.c`

Consequence for the adapter: on stock firmware the adapter must arm through
an AUX channel value in the override set, or through MSP, not through the
MAVLink arm command.

### 2.4 Receiver ownership

Two receiver input paths exist:

1. **Serial RX provider.** When `rx_uart` has a serial receiver protocol
   (MAVLink, CRSF, SBUS), that provider owns the RC channels. RC input over
   MAVLink uses RC_CHANNELS_OVERRIDE inside the SERIALRX_MAVLINK protocol.
   **[source]** `rx/mavlink.c`
2. **MSP override.** `FEATURE_RX_MSP` (bit 14) enables RC input over
   MSP_SET_RAW_RC (200). Maximum 18 channels. A short frame fills the rest
   of the channels with zero. **[source]** `rx/msp.c`, `msp/msp.c`

The pilot-takeover mechanism is the MSP override mask **[source]**
`rx/rx.c`:

- `msp_override_channels_mask` selects the channels that MSP can override.
- BOXMSPOVERRIDE (permanent id 50) activates the override.
- A channel is overridden only when all three conditions are true:
  1. BOXMSPOVERRIDE is active,
  2. the channel bit is set in the mask,
  3. an MSP frame with that channel arrived in the last 300 ms
     (`RX_MSP_RC_FRAME_FRESH_MS` = 300 ms). **[source]**
- A channel that fails one condition uses the real receiver value. The pilot
  keeps control of that channel. This is the stock pilot-takeover path.
- When `msp_override_failsafe` is on, a complete MSP override frame also
  counts as receiver signal. **[source]** `rx/rx.c`

RADIO_STATUS input drives flow control on the MAVLink RX port: the firmware
compares the free TX buffer with `mavlink_min_txbuff` (default 35 percent)
before it sends. **[source]** `rx/mavlink.c`

### 2.5 Feedback deadlines and link loss

All values are stock defaults. **[source]** `rx/rx.c`, `flight/failsafe.c`

| Event | Time | Meaning |
|---|---|---|
| RX loss trigger | 150 ms | no valid packet for 150 ms declares the signal lost (`RXLOSS_TRIGGER_INTERVAL`); after that the check repeats each 50 ms |
| Channel hold | 300 ms | a bad channel holds its last value for 300 ms, then moves to the stage-1 failsafe value; a flight channel bad for more than 300 ms declares signal loss |
| MSP frame freshness | 300 ms | an MSP override frame is valid for 300 ms (`RX_MSP_RC_FRAME_FRESH_MS`) |
| Stage-1 period | 1.5 s | `failsafe_delay` = 15 (units of 0.1 s); during stage 1 the craft can recover control |
| Recovery delay | 0.5 s | `failsafe_recovery_delay` = 5 (units of 0.1 s); valid data must flow for this time before the link is up again and arming is permitted |
| Stage-2 default | — | `failsafe_procedure` default is DROP: the motors stop after the stage-1 period |

The suspend delay `DELAY_1500_MS` (1.5 s) applies when a failsafe AUX switch
forces the signal down. **[source]** `rx/rx.c`

Consequences for the adapter:

- The adapter must send RC channels at a minimum of 10 Hz. 20 Hz or more is
  recommended. A gap of 150 ms triggers the loss path.
- The adapter must treat 300 ms without an ACK or heartbeat as a degraded
  link, not as a dead link. The true loss decision happens in the flight
  controller.

## 3. Units, signs, validity

### 3.1 Telemetry output messages

The MAVLink telemetry output sends **[source]** `telemetry/mavlink.c`:

SYS_STATUS, RC_CHANNELS_RAW, GPS_RAW_INT, GLOBAL_POSITION_INT,
GPS_GLOBAL_ORIGIN, HOME_POSITION, ATTITUDE, HEARTBEAT, VFR_HUD,
BATTERY_STATUS. SYSTEM_TIME is sent once: `time_unix_usec` from the RTC when
the time is valid, else 0; `time_boot_ms` is `millis()`.

Default stream rates **[source]**:

| Stream | Rate |
|---|---|
| extended status | 2 Hz |
| RC channels | 1 Hz |
| position | 2 Hz |
| extra 1 | 2 Hz |
| extra 2 | 2 Hz |
| extra 3 | 1 Hz |

The minimum message interval is 20 ms. The maximum rate cap is 50 Hz.
MAV_CMD_SET_MESSAGE_INTERVAL can change the rate of one message. **[source]**

TASK_TELEMETRY runs at 250 Hz. MSP runs in TASK_SERIAL at 100 Hz. **[source]**

### 3.2 Attitude and body rates

| Quantity | Unit | Sign | Validity |
|---|---|---|---|
| roll, pitch in ATTITUDE | rad | the internal unit is decidegrees with pitch positive nose-down; the MAVLink output converts to radians and negates pitch (`-attitude.values.pitch`) to the aerospace convention | always sent when telemetry runs |
| yaw in ATTITUDE | rad | attitude-solution heading, 0 is north | quality depends on the heading source (magnetometer, GPS or inertial) |
| rollspeed, pitchspeed, yawspeed in ATTITUDE | rad/s | — | **always 0**. The fields are present in the message but carry no data. The adapter must read body rates through MSP or not at all. |

**[source]** `telemetry/mavlink.c` `mavlinkSendAttitude`

### 3.3 Position and speed

| Quantity | Unit | Sign | Validity |
|---|---|---|---|
| altitude in GPS_RAW_INT | mm above MSL | positive up | valid only with a GPS fix |
| altitude in GLOBAL_POSITION_INT `alt` | mm above MSL | positive up | as above |
| altitude in GLOBAL_POSITION_INT `relative_alt` | mm above home | positive up | valid only after home is set |
| barometric altitude inside the firmware | cm | positive up | the internal estimator unit |
| alt in VFR_HUD | m | positive up | estimated altitude (`getEstimatedAltitudeCm()` / 100): barometer or rangefinder preferred, GPS as fallback |
| climb in VFR_HUD | m/s | positive up | **stock always sends 0**. Do not use it. |
| airspeed in VFR_HUD | m/s | — | **stock always sends 0**. No airspeed fusion in the stock output. |
| groundspeed in VFR_HUD | m/s | positive | GPS ground speed (cm/s / 100); 0 when no GPS sensor |
| heading in VFR_HUD | degrees, 0 to 360, 0 is north | — | **trap**: when `mavlink_mah_as_heading_divisor` is larger than 0 and a current meter is configured, this field carries scaled mAh consumed, not heading. The default of the divisor is 0, so the field is heading in the stock default configuration. The adapter must check this setting before it uses the field. |
| throttle in VFR_HUD | percent 0 to 100 | — | scaled from the throttle RC channel |

**[source]** `telemetry/mavlink.c`

### 3.4 Optical flow and rangefinder

| Quantity | Unit | Sign | Validity |
|---|---|---|---|
| flow rates | rad/s | body frame | valid per axis in `flowRateValid[2]` |
| flow quality | 0 to 100 | — | meaningful only when `flowValid` is true |

Validity rules **[source]** `sensors/opticalflow.c`:

- An axis is invalid (`flowRateValid[axis]` false) when the body rotation
  on that axis is more than `ROTATION_GYRO_LIMIT` = 200 deg/s. The axis then
  holds its previous value. A consumer must skip that axis. A zero value
  means "not moving", not "no data".
- The hardware timeout is 100 ms (`OPTICALFLOW_HARDWARE_TIMEOUT_US`).
- The position estimator rejects flow when the quality is at or below
  `poshold_opticalflow_quality_min` (default 30). It sets the measurement
  noise to -1.
- `poshold_opticalflow_max_range` default is 400 cm.

Rangefinder **[source]** `sensors/rangefinder.c`:

- Altitude unit: cm.
- Sentinel values: -1 out of range, -2 hardware failure, -3 no new data.

Position estimator **[source]**:

- A position measurement is valid when the last measurement is younger than
  2 s (`MEASUREMENT_TIMEOUT_US`).
- Frame: ENU.

### 3.5 Timestamps

- The firmware clock is `micros()` since boot. MAVLink `time_boot_ms` fields
  use `millis()` since boot. **[source]**
- SYSTEM_TIME `time_unix_usec` is 0 until an RTC source sets the time.
  The adapter must not treat 0 as a valid Unix time. **[source]**
- Time comparisons in the firmware use `cmpTimeUs()` because the clock
  wraps. The adapter must use the same wrap-safe comparison for deadlines.
  **[source]** `common/time.h`

### 3.6 Exclusions

The adapter must not use these interfaces:

1. **Truth ports.** Simulator truth-data ports are a SITL debug interface.
   They are not part of the stock contract. Do not use them in production
   code.
2. **Private MSP sensor injection.** MSP2_SENSOR_OPTICALFLOW (0x300B),
   MSP2_SENSOR_GPS (0x1F03), MSP2_SENSOR_OPTICALFLOW_MT (0x1F02) and
   MSP2_SENSOR_RANGEFINDER_LIDARMT (0x1F01) inject sensor data directly.
   They bypass the receiver and telemetry contract. This spike does not
   include them in the contract. Note: earlier notes referenced "0x3013";
   the correct optical-flow injection id in this release is 0x300B, and
   0x3012 is MSP2_CLI_COMMAND. **[source]** `msp/msp_protocol.h`

### 3.7 Status reporting

- MSP_STATUS and MSP_STATUS_EX carry the sensor bits and the arming disable
  flags. The flight mode flags are a bitmask of active boxes in box order.
  **[source]** `msp/msp.c` `packFlightModeFlags`
- MSP API version in this release is 1.49. **[source]** `msp/msp_protocol.h`

## 4. What is not proven

1. No SITL run and no bench run confirmed these statements. The dependent
   tasks MV-0071, MV-0072, MV-0074 and MV-0076 must confirm them.
2. Pilot takeover with a real receiver on the bench is unproven. The source
   reading shows the mechanism. The radio-link timing on hardware can differ.
3. The mission-protocol details (section 2.2) are contract-complete for
   upload and download, but no transfer ran in this spike.
