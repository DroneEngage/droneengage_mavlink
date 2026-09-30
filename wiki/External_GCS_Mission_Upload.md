# External GCS Mission Upload (Mission Planner via UDP Proxy)

## Overview

This document describes what happens when an operator uploads a mission to the
flight controller from a third-party GCS (Mission Planner / QGC) through the
DroneEngage **UDP proxy**, bypassing the DE mission system entirely — i.e. the
plan is neither a v1 `de_plan` nor a Phase-2 v2 package.

**Summary:** the proxy is a transparent MAVLink pipe; the upload reaches the FC
unmodified. After the FC accepts it, de_mavlink detects the foreign write,
drops all DE mission ownership (v2 package and v1 plan), notifies the
supervisor in `de_comm`, and the vehicle flies the uploaded mission as a plain
ArduPilot mission — no manifest, no step tracking, no actions/emits, no gates,
no supervisor supervision.

## 1. Upload Path — Transparent Passthrough

```
MissionPlanner ──UDP──► de_comm server ──UDP──► CUDPProxy (de_mavlink)
      ──► CFCBMain::OnMessageReceived(udp_proxy, bytes)   [fcb_main.cpp]
      ──► mavlink_parse_char(MAVLINK_CHANNEL_TELEMETRY, ...)
      ──► CMavlinkCommand::sendNative(mavlink_message) ──► FC
```

- **No inspection.** MISSION_COUNT / MISSION_ITEM_INT frames are forwarded to
  the FC verbatim. There is no schema validation, manifest generation, package
  hashing, or translation — Phase 1's package format never comes into play.
- **Gating conditions** (`fcb_main.cpp`, `OnMessageReceived` early return):
  - `isUdpProxyMavlinkAvailable()` — proxy enabled and not paused
    (`m_udp_proxy.enabled && !m_udp_proxy.paused`; pause comes from the GCS
    `TELEMETRYCTRL` `CONST_TELEMETRY_REQUEST_PAUSE` command).
  - `getAndruavVehicleInfo().is_gcs_blocked` — when the unit is in
    `read_only_mode` or the RC blocking channel is active, inbound proxy
    traffic is dropped entirely and the MP upload simply times out.
- **Return path:** FC→GCS traffic is forwarded to the proxy subject to
  `m_mavlink_optimizer.shouldForwardThisMessage()` and the
  `UDP_PROXY_TIMEOUT` liveness window (telemetry stops streaming back if the
  GCS goes silent; heartbeats are always forwarded).

## 2. Detection — `onExternalMissionChange`

de_mavlink learns about the foreign mission through two independent
mechanisms; both funnel into
`CNavAdapter::onExternalMissionChange(source)` (`src/mission/nav_adapter.cpp`).

### 2.1 Unsolicited `MISSION_ACK` (source `"ack"`)

The FC broadcasts the accept-ACK on the telemetry link de_mavlink is attached
to. In `CMavlinkWayPointManager::handle_mission_ack`
(`mavlink_sdk/src/mavlink_waypoint_manager.cpp`):

```cpp
const bool ours = (m_state != WAYPOINT_STATE_IDLE) || m_expect_clear_ack;
```

- `ours == true` → `OnMissionSaveFinished` (normal DE-upload completion).
- `ours == false` → `OnMissionAckUnsolicited` →
  `CFCBMain::OnMissionAckUnsolicited` →
  `CNavAdapter::onExternalMissionChange("ack")`. Only `MAV_MISSION_TYPE_MISSION`
  + `MAV_MISSION_ACCEPTED` are treated as an external change.

### 2.2 `MISSION_CURRENT.total` watch (source `"count"`)

A GCS on a **separate telemetry radio** uploads over its own link; the FC
sends the ACK only to the uploading link, so de_mavlink may never see it. The
only broadcast trace is `MISSION_CURRENT.total`, which ArduPilot grows while
the upload is in progress. `navTotalWatchStep` (in
`src/mission/nav_adapter_logic.hpp`) requires the new count to remain **stable
for ≥ 2 s** before reporting a change — during an upload the count is moving,
so it is not mistaken for mid-transfer noise. `noteOwnMissionWrite()` opens a
3 s re-baseline window after every DE-initiated write/clear so our own uploads
never trip the watcher. The check runs in `CNavAdapter::onTick`.

## 3. Consequences of Detection

### 3.1 In de_mavlink (`CNavAdapter::onExternalMissionChange`)

| Effect | Detail |
|---|---|
| v2 ownership dropped | `m_v2_active = false`, `m_v2_count = 0` — the FC mission is no longer the package's. |
| Guided `on_end` cleared | an active guided behaviour keeps running, but its `{seq}` resume target is invalidated — on end it falls back to RTL instead of jumping into a deleted mission. |
| v1 DE plan dropped | `CMissionManager::dropDePlanOnExternalChange()` clears `m_de_plan_active`/`m_de_plan_pending` and all mission items/event latches. |
| Supervisor notified | `{e:"fc_mission_changed", src, v2, v1}` sent on `NAV_ADAPTER_STATUS` (6541). |
| GCS warned | "FC mission changed by another GCS - DE plan dropped, FC mission kept" (`NOTIFICATION_TYPE_WARNING`). |
| Map refresh | `m_refresh_wanted` schedules a mission read-back (one retry after a stalled read) so the GCS R-WP view shows what the FC actually holds. |

### 3.2 In de_comm (`CSupervisor::onFcMissionChanged`)

`src/de_mission_supervisor/sv_supervisor.cpp`:

- **Package RUNNING or PAUSED** → `m_core.onAdapterFault(...)`: the run is
  stopped. Per the P2-10 rule, a FAULT **never commands LOITER/HOLD** (no
  backstop exists in those modes) — the FC keeps flying the new mission, which
  is exactly what the foreign GCS intended.
- **Package loaded but not running** → `onPackageUnloaded`, package and
  run-state files deleted, journal entry recorded.
- **`v1` flag set** → `CMissionManagerBase::clearModuleMissionItems()` drops
  module-side mission items whose `ls` seq anchors are now stale.

## 4. Resulting Behaviour

The uploaded plan flies as a **plain ArduPilot mission**:

- The FC executes it natively. No manifest exists → no step tracking, no
  `start`/`reached`/`end` actions, no emits, no Phase-3 capability invokes.
- No DE gates: nothing releases or supervises the mission; the only
  timeouts/backstops are whatever the foreign GCS itself encoded in the items
  (plus the FC's own failsafes).
- The supervisor no longer interprets `MISSION_CURRENT`/`MISSION_ITEM_REACHED`
  seqs against the mission — `m_v2_active` is off, and the v1 gate logic was
  dropped with the plan.
- The mission still shows on the DE GCS map once the read-back refresh
  completes — as display data only.

To restore DE control, a package/plan must be uploaded again through the DE
path (`NAV_ADAPTER_ACTION` `load`, or the v1 `de_plan` upload).

## 5. Known Edge Cases and Gaps

1. **Stale-item injection during the foreign upload.**
   `handle_mission_item_request` answers *any* FC `MISSION_REQUEST(_INT)`
   whose seq is below `m_mavlink_mission.size()` — it does not check
   `target_system`. `m_mavlink_mission` is populated by `saveWayPoints()` and
   is never cleared after a successful DE upload, so after a DE upload earlier
   in the session, de_mavlink races Mission Planner's own items with stale
   cached ones. The FC stores whichever item arrives last for each seq → the
   stored mission can be a *mix*. (The post-upload ACK/total detection still
   fires, but cannot un-mix the mission.)
   *Mitigation until fixed:* the risk exists only when a prior DE upload left
   the cache populated.

2. **Legacy `MISSION_REQUEST` handler flips state.** The non-`_INT` overload
   sets `m_state = WAYPOINT_STATE_WRITING_ACK` after writing a stale item. If
   a foreign GCS uses the legacy request format, the upload's final ACK is
   then classified as `ours` and routed to `OnMissionSaveFinished` instead of
   `OnMissionAckUnsolicited` — detection via `"ack"` is missed and falls back
   to the `total` watcher (`"count"`).

3. **Same-count blind spot.** On a separate telemetry radio (no ACK crosses
   de_mavlink's link), a foreign upload with the **same item count** produces
   no `total` delta and is undetectable today.

4. **ACK consumed by an in-flight DE action.** If the foreign upload lands
   while a DE `load`/`upload_start` is mid-transfer, its ACK can be taken as
   the action's result; the action then typically fails the read-back compare
   ("readback mismatch at seq N") — the safe outcome, but with a confusing
   error.

5. **Proxy paused or GCS blocked.** If `TELEMETRYCTRL` paused the proxy or
   `is_gcs_blocked` is set, the foreign upload never reaches the FC at all —
   MP shows a mission-protocol timeout and the FC mission is untouched.

## Files Involved

| File | Role |
|---|---|
| `src/udp_proxy/udpProxy.cpp` | Raw UDP pipe to the comm server (keepalive, timeouts) |
| `src/fcb_main.cpp` | `OnMessageReceived(udp_proxy,…)` parse+`sendNative`; `OnMissionAckUnsolicited` |
| `mavlink_sdk/src/vehicle.cpp` | Routes FC mission-protocol messages to the waypoint manager |
| `mavlink_sdk/src/mavlink_waypoint_manager.cpp` | Upload/download state machine; `handle_mission_ack` ours/foreign split; `handle_mission_item_request` (stale-item responder) |
| `src/mission/nav_adapter.cpp` | `onExternalMissionChange`, `noteOwnMissionWrite`, `navTotalWatch` tick, refresh scheduling |
| `src/mission/nav_adapter_logic.hpp` | `navTotalWatchStep` (2 s stability rule) |
| `src/mission/mission_manager.cpp` | `dropDePlanOnExternalChange` (v1 plan drop) |
| `droneengage_communication/src/de_mission_supervisor/sv_supervisor.cpp` | `onNavStatus` → `onFcMissionChanged` (FAULT / unload, journal) |

---

*Detection hooks (`OnMissionAckUnsolicited`, `navTotalWatch`,
`onExternalMissionChange`, `fc_mission_changed`) were added in Phase 2
(TASK-P2-04/P2-10). This document reflects the code as of 2026-09-30.*
