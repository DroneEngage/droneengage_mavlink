# GNSS and RTCM injection: design (spike AN-0165)

Status: implemented and verified (AN-0171, 2026-11-14). Human decision
2026-11-11: the GPS injection, RTCM injection and NTRIP client live in
`de_mavlink` (option B). The same code runs on the phone and on a Pi.

## 1. Message types

Style follows `de_common/de_databus/messages.hpp`. All ids are free (see the
grep in section 6).

### 9103 TYPE_AndruavModule_GNSS_Fix

A GNSS fix from a source module (phone app, a GNSS module) to `de_mavlink`.
`de_mavlink` converts it to MAVLink GPS_INPUT (232) for the FC.

- @direction MODULE_TO_MODULE (source module -> broker -> de_mavlink). Not sent to the server (`intermodule_msg` true).
- @format JSON.
- @rate HIGH: 5 to 10 Hz. `de_mavlink` sends GPS_INPUT at 10 Hz and holds the last fix.
- @discard YES: the latest fix replaces older ones. `de_mavlink` treats a fix older than 2 s as "no fix".
- @permission none (module to module only). A frame from the server (no module key) is never forwarded to a module by de_comm.
- fields:
  - `la`, `ln` int REQUIRED: latitude, longitude (degE7).
  - `a` int REQUIRED: altitude above MSL (mm).
  - `fix` int REQUIRED: 0 none, 2 2D, 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed (GPS_FIX_TYPE).
  - `ns` int REQUIRED: satellites used.
  - `hd`, `vd` int OPTIONAL: HDOP, VDOP (x100). Missing sets the matching ignore flag.
  - `ha`, `va` int OPTIONAL: horizontal and vertical accuracy (mm).
  - `vn`, `ve`, `vdn` int OPTIONAL: velocity north, east, down (mm/s). `sa` int OPTIONAL: speed accuracy (mm/s).
  - `yw` int OPTIONAL: yaw (cdeg, 0 means "not set", 36000 = north).
  - `tw`, `tms` int OPTIONAL: GPS week and time of week (ms). If missing, `de_mavlink` computes them from UTC.
  - `src` string OPTIONAL: source tag ("phone", "serial"). Only one source is active at a time.
  - `gid` int OPTIONAL: GPS_INPUT gps_id. Default 0. Set the FC `GPS1_TYPE` to 14 (MAVLink).

### 6548 TYPE_AndruavMessage_RTCM_DATA

RTCM3 correction bytes to `de_mavlink`.

- @direction MODULE_TO_MODULE or GCS_TO_UNIT (module or GCS -> broker -> de_mavlink).
- @format BINARY: the JSON header, one 0x00 byte, then raw RTCM3 bytes (the same layout as 6502 MAVLINK). The payload is whole RTCM3 frames. One 6548 message holds up to 1029 bytes (the largest RTCM3 frame).
- @rate MEDIUM: 1 to 10 messages each second, from the caster.
- @discard YES: old corrections lose value in seconds. A full queue drops the oldest bytes.
- @permission as 6502: from a GCS (not system) the sender needs `PERMISSION_ALLOW_GCS_FULL_CONTROL`, and `is_gcs_blocked` is checked. A module sender needs none.
- header fields: `gid` int OPTIONAL (GPS target, default all), `seq` int OPTIONAL (sender counter, for loss counting).

### 6549 TYPE_AndruavMessage_GNSS_INJECT_STATUS

State of the injection chain from `de_mavlink`.

- @direction MODULE_TO_MODULE and MODULE_TO_WEB (de_mavlink -> modules and GCS).
- @format JSON.
- @rate LOW: 1 Hz while active. One message at each state change.
- @discard YES: only the latest state matters.
- @permission none (read only).
- fields:
  - `src` string REQUIRED: active fix source ("none", "bus", "serial").
  - `fix` int REQUIRED: last fix type sent. `ns` int OPTIONAL.
  - `fc_gps` int OPTIONAL: FC GPS type seen (GPS1_TYPE or GPS_RAW_INT state).
  - `inj` string REQUIRED: injection state ("idle", "active", "timeout", "error").
  - `ntrip` string OPTIONAL: "off", "connecting", "connected", "auth_error", "no_data", "error".
  - `rtcm_bps` int OPTIONAL: RTCM bytes each second out. `drop_big` int OPTIONAL: frames dropped for size.
  - `err` string OPTIONAL: short error text. It never holds a password.

### Why not reuse existing types

- 9102 Location_Info is the unit position (no fix type, satellites, DOP, velocity, time). `PositionSourceGate` sends it only when the phone owns the unit position (AN-0047).
- 6502 MAVLINK forwards raw MAVLink from a GCS. Each sender would pack MAVLink, pick gps_id, keep the 5 Hz GPS health rate and fragment RTCM. The 6504 note in `messages.hpp` asks for a semantic type.
- The webclient and `de_common` have no RTCM message (only the generated `mavlink.js` has GPS_RTCM_DATA).

## 2. de_comm forwarding (needs no de_comm change)

`droneengage_communication_pro/src/de_broker/de_modules_manager.cpp`, `parseIntermoduleMessage`, `default:` case (about line 1668 at HEAD; the same code is at line 1668 at the phone pin `a6651897`). Steps:

1. `is_binary = !(strlen(msg) == len-1)`, `actual_useful_size = len-1` (line 1319-1320 at the pin).
2. In `default:`, a message with the module key goes to `processIncommingServerMessage(...)`.
3. That function loops `m_module_messages[message_type]` and calls `forwardMessageToModule(message, datalength, module)` for each subscribed module, except the sender.
4. With `intermodule_msg` true and no routed `tg`, the message is not sent to the server.

So a binary intermodule message passes unchanged (only the trailing terminator byte is cut). The header must hold `i` (intermodule) and the module key. Conditions:

- `de_mavlink` must list 9103 and 6548 in the message ids it registers in its module ID message. de_comm builds `m_module_messages` from that list.
- A 6548 from a GCS or the phone UI has `intermodule_msg` false and reaches `de_mavlink` through a registered-subscription path only if de_comm routes it. The injector tasks (MV-0024) must test this: send 6548 from a module and from a GCS, check the bytes at `de_mavlink`.
- The only change since the pin in this file is in `updateStaticGeoProjection` (unrelated).
- Risk to test: a binary payload whose first RTCM byte is 0xD3 (never 0x00) is safe for the `strlen` test, because the 0x00 separator ends the header. No de_comm change is needed. If the test fails, add a de_comm task and a pin step to AN-0166.

## 3. NTRIP client: options

| | A: Java client on phone | B: C++ client in de_mavlink (chosen) | C: GCS sends RTCM |
|---|---|---|---|
| Work days | Phone 1 to 2 (client exists, 302 lines, no caller). Pi needs a second client in a new module and repo: 4 to 6 more. | 4 to 5 (socket, sourcetable/auth, GGA, reconnect, thread, tests) | 5 to 8 (server proxy plus UI) |
| Phone support | Yes | Yes (same de_mavlink build) | Yes, with a link |
| Pi support | No (second implementation) | Yes, same code | Yes, with a link |
| Flight-safety risk | Low (outside the flight module) | Medium: an internet socket and a thread in the flight module. Mitigate: own thread, bounded queue, no blocking in the main loop, off by default. | Low in unit, high in link (RTCM stops when the GCS link drops) |
| Credentials | In the app settings | In the de_mavlink config on the unit | In the server or GCS |

Recommendation: B (decided by the human). GGA for the caster comes from the FC GPS, which is the RTK receiver.

## 4. Open points: proposal

### Credential storage

- NTRIP host, port, mountpoint, user and password are keys in `de_mavlink.config.module.json` (block `ntrip`). The phone writes them with `CONFIG_ACTION_APPLY_CONFIG` (6525).
- `FETCH_CONFIG` is an empty case today (`de_common/de_databus/de_message_parser_base.cpp:114`). Do not build a read path. The password is write only: no module returns it in 6526, 6549, logs or telemetry.
- The config file is mode 0600. The password stays plain text on the unit; the unit disk is the trust boundary. TLS caster support is out of scope (port 2101 plain NTRIP v1/v2); record this as a limit.
- The phone app keeps its own copy in its settings; this is the user's choice.

### Where RTCM goes when the receiver is on the Pi (MV-0027)

Config key `rtcm_sink` in the `ntrip` block, with a clear default:

- `fc` (default): fragment to GPS_RTCM_DATA (233) for the FC. Used when the fix reaches the FC as GPS_INPUT or when the FC has the GPS.
- `receiver_serial`: write raw RTCM bytes to the Pi receiver serial port (the MV-0027 `gnss_source` port). Used when a Pi receiver does RTK itself and the FC gets the result as GPS_INPUT.
- Only one sink is active at a time. Sending RTCM to the FC for a receiver that is not on the FC does nothing useful.

## 5. RTCM fragmentation (GPS_RTCM_DATA, 233)

Source: ArduPilot `libraries/AP_GPS/AP_GPS.cpp`, `AP_GPS::handle_gps_rtcm_fragment` (line 1483 in `/mnt/8a619ce7-cd3f-4520-af65-7991f16410f7/out_gits/ardupilot_OBAL`; about 1508 in other trees).

- Payload `data[180]` (`MAVLINK_MSG_GPS_RTCM_DATA_FIELD_DATA_LEN` = 180), `len` 0 to 180.
- `flags`: bit 0 = fragmented; bits 1-2 = fragment index (0 to 3); bits 3-7 = 5-bit sequence (0 to 31). Raise the sequence for each new RTCM frame.
- A frame of 180 bytes or fewer: send one message with flags bit 0 clear (not fragmented).
- A longer frame: split in blocks of 180 bytes, 4 fragments at most (reassembly buffer = 4 x 180 = 720 bytes). All fragments carry the same sequence.
- The last fragment must be shorter than 180: the FC learns the total length from it. When the frame is an exact multiple of 180 (360, 540, 720), send an extra final fragment of length 0.
- A frame of 720 bytes: 4 full fragments; ArduPilot has a special case (`fragments_received == 0x0F`), so the zero-length end fragment is not needed for exactly 4 full fragments, but sending it would use index 4, which does not fit in 2 bits. Rule: for exactly 720 bytes send 4 full fragments and no end fragment.
- A frame longer than 720 bytes cannot be reassembled by ArduPilot. `de_mavlink` drops it and counts it in `drop_big` (6549). Advice in the user doc: use MSM4 mountpoints, not MSM7, if `drop_big` rises.
- Send fragments of one frame back to back. Keep GPS_RTCM_DATA to the FC target system, component 0.

## 6. Id grep (no hits = free)

Run on 2026-11-11 for `9103`, `6548`, `6549` over:

- `de_common/de_databus/messages.hpp` (highest used: 6547, 9102)
- `andruav_android_app/deDatabus/src/de/databus/Messages.java`
- `de_databus/python/messages.py`
- `droneengage_webclient_react/src/js/protocol/messages/js_andruavMessages.js`

All four returned no match. Each task that adds the ids must add them to all four files.

## 7. Decision record

Open for the human: the three ids, the `rtcm_sink` config key and the write-only credential rule. If they change, edit MV-0024, MV-0025, MV-0026 and MV-0027 before approval.

## 8. Serial GNSS source (MV-0027, as built)

`de_mavlink` reads the `gnss_source` block in `de_mavlink.config.module.json`:

```jsonc
"gnss_source": {
    "type": "none",          // none | bus | serial (default none)
    "port": "/dev/ttyUSB0",  // the receiver serial device
    "baud": 38400
}
```

- `none` (default): no injection at all. Existing units do not change.
- `bus`: fixes arrive as 9103 on the module bus (phone app, a GNSS
  module). This is the path MV-0024 built.
- `serial`: a receiver wired to the unit (USB UART, `/dev/ttyAMA*`).
  `src/gnss/fcb_gnss_serial.cpp` reads it on its own thread - the main
  loop never blocks - and `src/gnss/gnss_nmea.cpp` parses the NMEA
  stream: GGA (position, altitude, fix quality, satellites, HDOP), GSA
  (VDOP, fix dimension), RMC and VTG (ground velocity). Every GGA
  completes one fix epoch; the same GPS_INPUT sender feeds the FC, with
  the same rules (10 Hz, 2 s stale gate, ignore flags, sysid 255 /
  compid 190).

Only one source is ever active: `type` picks it and the other feeds are
ignored - a bus fix and a serial fix are never mixed.

A missing or busy port is not fatal. The reader retries the open every
2 s, logs the error, and the 6549 status carries it in `err`
(`src: "serial", inj: "error"`). `de_mavlink` keeps running. When the
port opens, the state clears on the next fix.

Example: a u-blox receiver on the Pi's USB port

```jsonc
"gnss_source": { "type": "serial", "port": "/dev/ttyUSB0", "baud": 38400 }
```

plus `GPS1_TYPE = 14` (MAV) on the FC, exactly as for a bus source.

Config reload is live: `applyRuntimeConfig` re-reads the block, so a
type change or a port change takes effect without a restart.
