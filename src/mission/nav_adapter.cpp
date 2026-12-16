/**
 * @file nav_adapter.cpp
 * @brief CNavAdapter - FC-side executor of NAV_ADAPTER_ACTION (TASK-P2-04).
 */

#include <iostream>
#include <cmath>
#include <chrono>
#include <cstring>

#include <plog/Log.h>

#include <mavlink_command.h>
#include <mavlink_parameter_manager.h>
#include <mavlink_waypoint_manager.h>
#include <vehicle.h>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/de_platform/de_clock.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_databus/de_module.hpp"

#include "../defines.hpp"
#include "../fcb_main.hpp"
#include "../fcb_modes.hpp"
#include "../fcb_facade.hpp"

#include "nav_adapter.hpp"
#include "mission_manager.hpp"
#include "../de_pilot/fcb_de_pilot_manager.hpp"
#include "../de_pilot/fcb_de_pilot_hold_logic.hpp"
#include "../de_pilot/fcb_de_pilot_hold_health.hpp"

using namespace de::fcb::mission;


// ---------------------------------------------------------------- outbound

void CNavAdapter::sendStatusField (const Json_de& fields)
{
    de::comm::CModule::getInstance().sendJMSG(std::string(), fields,
        TYPE_AndruavMessage_NAV_ADAPTER_STATUS, true);
}

void CNavAdapter::sendResult (const int id, const bool ok, const std::string& err,
                              const Json_de& extra)
{
    Json_de msg = {{"e", "result"}, {"id", id}, {"ok", ok}};
    if (err.empty() == false) msg["err"] = err;
    for (auto it = extra.begin(); it != extra.end(); ++it)
        msg[it.key()] = it.value();
    sendStatusField(msg);
}

/**
 * @brief P4A-10: the vehicle's default nav speed ("spd", m/s) - what an
 *  arrive_at gate's leg flies at when the compiler left leg_speed null.
 *  Copter family: WP_SPD (m/s; WPNAV_SPEED cm/s on old firmwares);
 *  plane/VTOL: AIRSPEED_CRUISE (TRIM_ARSPD_CM cm/s fallback); rover/boat:
 *  WP_SPEED (CRUISE_SPEED fallback, both m/s). null while the FC's
 *  parameter list is not in or the type has no nav speed - the
 *  supervisor then uses its accel_s fallback.
 */
static Json_de navDefaultSpeedJson ()
{
    const ANDRUAV_VEHICLE_INFO& vi =
        de::fcb::CFCBMain::getInstance().getAndruavVehicleInfo();
    mavlinksdk::CMavlinkParameterManager& pm =
        mavlinksdk::CMavlinkParameterManager::getInstance();
    if (!pm.isParametersListAvailable()) return Json_de(nullptr);
    double spd = 0.0;
    switch (vi.vehicle_type)
    {
        case VEHICLE_TYPE_PLANE:
        case VEHICLE_TYPE_VTOL:
            if (pm.isParameterExistsByName("AIRSPEED_CRUISE"))
                spd = (double) pm.getParameterByName("AIRSPEED_CRUISE").param_value;
            else if (pm.isParameterExistsByName("TRIM_ARSPD_CM"))
                spd = (double) pm.getParameterByName("TRIM_ARSPD_CM").param_value / 100.0;
            break;
        case VEHICLE_TYPE_ROVER:
        case VEHICLE_TYPE_BOAT:
            if (pm.isParameterExistsByName("WP_SPEED"))
                spd = (double) pm.getParameterByName("WP_SPEED").param_value;
            else if (pm.isParameterExistsByName("CRUISE_SPEED"))
                spd = (double) pm.getParameterByName("CRUISE_SPEED").param_value;
            break;
        case VEHICLE_TYPE_UNKNOWN:
        case VEHICLE_TYPE_GCS:
            break;
        default:
            // the copter family (quad/tri/heli + anything else rotary)
            if (pm.isParameterExistsByName("WP_SPD"))
                spd = (double) pm.getParameterByName("WP_SPD").param_value;
            else if (pm.isParameterExistsByName("WPNAV_SPEED"))
                spd = (double) pm.getParameterByName("WPNAV_SPEED").param_value / 100.0;
            break;
    }
    if (spd <= 0.0) return Json_de(nullptr);
    return Json_de(spd);
}


/**
 * @brief FC failsafe parameters (D4/MP-0431): the paged-upload window
 *  leaves the vehicle with no mission backstop; FS_GCS_ENABLE is the
 *  only protection. The object rides the hello and the preflight result
 *  as "fs" {gcs, thr, bl, bc}; a field is null when the FC lacks the
 *  param, the object itself is null while the param list is not in.
 */
static Json_de navFsParamsJson ()
{
    mavlinksdk::CMavlinkParameterManager& pm =
        mavlinksdk::CMavlinkParameterManager::getInstance();
    if (!pm.isParametersListAvailable()) return Json_de(nullptr);
    auto get = [&pm](const char* primary,
                     const char* alt) -> Json_de
    {
        if (pm.isParameterExistsByName(primary))
            return Json_de((int) pm.getParameterByName(primary).param_value);
        if (alt != nullptr && pm.isParameterExistsByName(alt))
            return Json_de((int) pm.getParameterByName(alt).param_value);
        return Json_de(nullptr);
    };
    return Json_de{
        {"gcs", get("FS_GCS_ENABLE", "FS_GCS_ENABL")},   // copter / plane
        {"thr", get("FS_THR_ENABLE", "THR_FAILSAFE")},   // copter / plane
        {"bl",  get("BATT_FS_LOW_ACT", nullptr)},
        {"bc",  get("BATT_FS_CRT_ACT", nullptr)}};
}


/// an "fs" field as int, -1 when absent/null (the doPreflight input +
/// the hello warn read it the same way)
static int navFsNum (const Json_de& fs, const char* key)
{
    return (fs.contains(key) && fs[key].is_number())
           ? (int) fs[key].get<double>() : -1;
}


void CNavAdapter::sendHello ()
{
    // MP-0212: "v2" tells de_comm whether this process still owns the
    // active package - a restarted module answers false and gets an
    // {a:"check"} that re-arms seq/reached/health reporting
    Json_de hello = {{"e", "hello"}, {"ver", 1},
                     {"spd", navDefaultSpeedJson()},
                     {"fs", navFsParamsJson()},
                     {"v2", m_v2_active}};
    // D4: the preflight warnings ride the report so a degraded but
    // launchable setup (no battery action, unverified gcs) is visible
    // before any preflight runs
    if (hello["fs"].is_object())
    {
        NavPreflightInput in;
        in.fs_gcs      = navFsNum(hello["fs"], "gcs");
        in.fs_thr      = navFsNum(hello["fs"], "thr");
        in.fs_batt_low = navFsNum(hello["fs"], "bl");
        in.fs_batt_crt = navFsNum(hello["fs"], "bc");
        const std::vector<std::string> warn = navPreflightWarns(in);
        if (!warn.empty()) hello["warn"] = warn;
    }
    m_hello_fs_sent = hello["fs"];   // DE-0193: the tick diffs this snapshot
    sendStatusField(hello);
}


// ---------------------------------------------------------------- api

void CNavAdapter::setV2Active (const bool active)
{
    if (m_v2_active == active) return;
    m_v2_active = active;
    PLOG(plog::info) << "NAV_ADAPTER: v2 " << (active ? "active" : "inactive");
    if (active == false)
    {
        // P4B-11: an owned hold dies with the package - release op 5 and
        // report it (the FC keeps flying GUIDED at its pinned target)
        endHold("cmd");
        m_v2_count = 0;
        // drop in-flight adapter state; the FC keeps its mission untouched
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active = NavPendingAction();
        m_queue.clear();
        m_busy = false;
        m_guided = NavGuidedState();   // P2-09: behaviour dies with v2
        m_hold   = NavHoldState();     // P4B-11: the hold dies with v2
    }
}


void CNavAdapter::handleActionMessage (const Json_de& cmd)
{
    // protocol probe / unknown actions: answer with "hello" so de_comm can
    // detect whether this de_mavlink supports the nav adapter (PROTOCOL.md)
    const std::string a = (cmd.is_object() && cmd.contains("a") && cmd["a"].is_string())
                          ? cmd["a"].get<std::string>() : std::string();
    if (!navActionKnown(a))
    {
        sendHello();
        // P2-11: a hello probe (de_comm's boot re-sync) also needs the
        // current mode/armed/flying snapshot - mode status is diff-sent
        // on tick, so without this a steady-state FC reports nothing
        sendModeStatus();
        if (cmd.contains("id") && cmd["id"].is_number_integer())
            sendResult(cmd["id"].get<int>(), false,
                       "unknown action '" + a + "'");
        return;
    }

    const std::string err = navActionValidate(cmd);
    if (err.empty() == false)
    {
        sendResult(cmd["id"].get<int>(), false, "bad action: " + err);
        return;
    }

    // P2-09: lease / guided_end drive the persistent guided behaviour -
    // they are not queued actions
    if (a == "lease")      { doLease(cmd);     return; }
    if (a == "guided_end") { doGuidedEnd(cmd); return; }

    // P2-10: an explicit mode command from the supervisor is an external
    // mode decision - it ends a running guided behaviour without on_end
    // (same as a pilot mode change) before being applied itself
    if (a == "mode")
    {
        bool guided_active;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            guided_active = m_guided.active;
        }
        if (guided_active) endGuided("mode");
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (a != "preflight" &&
            (m_guided.active || m_active.kind == NavActionKind::GUIDED))
        {
            // the guided behaviour owns the FC mission + mode; nothing
            // else may touch it until it ends. P4B-09: preflight is
            // read-only - it reports the blocked state instead of being
            // refused by it
            sendResult(cmd["id"].get<int>(), false,
                       "guided behaviour active");
            return;
        }
        if (m_busy)
        {
            if ((int) m_queue.size() >= NAV_QUEUE_MAX)
            {
                sendResult(cmd["id"].get<int>(), false, "busy");
                return;
            }
            m_queue.push_back(cmd);
            return;
        }
        m_busy = true;
    }

    executeAction(cmd);
}


void CNavAdapter::executeAction (const Json_de& cmd)
{
    const std::string a = cmd["a"].get<std::string>();

    // P4B-09: "upload" is the load-only write of the controlled launch -
    // same path as "load", without the upload_start AUTO step
    if (a == "load" || a == "upload") doLoad(cmd);
    else if (a == "check")  doCheck(cmd);
    else if (a == "goto")   doGoto(cmd);
    else if (a == "hold")   doHold(cmd);
    else if (a == "unload") doUnload(cmd);
    else if (a == "upload_start") doUploadStart(cmd);
    else if (a == "guided")       doGuided(cmd);
    else if (a == "mode")         doMode(cmd);
    else if (a == "preflight")    doPreflight(cmd);
    else if (a == "arm")          doArm(cmd);
}


void CNavAdapter::finishAction (const bool ok, const std::string& err,
                                const Json_de& extra)
{
    int id;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        id = m_active.id;
        m_active = NavPendingAction();
        m_busy = false;
    }
    sendResult(id, ok, err, extra);
    startQueued();
}

/// fail an action before its work started (precondition violated)
void CNavAdapter::rejectAction (const int id, const std::string& err)
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active = NavPendingAction();
        m_busy = false;
    }
    sendResult(id, false, err);
    startQueued();
}

void CNavAdapter::startQueued ()
{
    Json_de next;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_queue.empty()) return;
        next = m_queue.front();
        m_queue.pop_front();
        m_busy = true;
    }
    executeAction(next);
}


// ---------------------------------------------------------------- actions

void CNavAdapter::doLoad (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();

    // never swap the mission the FC is flying (AUTO) or while DE flies the
    // drone (DE-Pilot active, any mode); plain GUIDED is fine
    bool guided_behaviour_active;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        guided_behaviour_active = m_guided.active;
    }
    // P4B-11: a mission hold (op 5) is plain GUIDED as far as loading
    // goes - only an operator operation blocks the load
    de::fcb::depilot::CDEPilotManager& dp_load =
        de::fcb::depilot::CDEPilotManager::getInstance();
    const std::string block = navLoadBlockReason(
        vi.flying_mode == VEHICLE_MODE_AUTO,
        guided_behaviour_active,
        dp_load.getActive() &&
            dp_load.getCurrentOperation() != DEPILOT_OP_MISSION_HOLD);
    if (!block.empty())
    {
        rejectAction(id, block);
        return;
    }

    if (mavlinksdk::CMavlinkWayPointManager::getInstance().getState()
            != WAYPOINT_STATE_IDLE)
    {
        rejectAction(id, "mission transfer in progress");
        return;
    }

    std::map<int, mavlink_mission_item_int_t> mission_map =
        navMissionMapFromWire(cmd["items"]);

    // an empty wire list means "the FC holds no mission": navMissionMapFromWire
    // still inserts the synthesized seq-0 home, and a count=1 upload on an
    // empty FC has AP APPEND it at index 1 (seq 0 can only ever be home),
    // leaving a phantom item that fails the read-back compare. A zero-count
    // transfer instead clears the mission outright and ACKs immediately.
    if (mission_map.size() == 1)
    {
        mission_map.clear();
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.kind = NavActionKind::LOAD;
        m_active.id = id;
        m_active.phase = 0;
        m_active.expected = navNormsFromWire(cmd["items"]);
        m_active.readback.clear();
        m_active.deadline_us = get_time_usec_monotonic() +
                               (uint64_t) navActionDeadlineMs("load", cmd["items"].size()) * 1000ULL;
    }

    // the v2 package owns the FC mission now: drop the old read-back
    CMissionManager::getInstance().clearMissionItems();
    CMissionManager::getInstance().getAndruavMission().clear();
    m_v2_active = true;
    m_last_status_seq = -1;   // re-report current seq under v2
    m_last_status_mm = -1;

    mavlinksdk::CMavlinkWayPointManager::getInstance()
        .saveWayPoints(mission_map, MAV_MISSION_TYPE_MISSION);
}


void CNavAdapter::doCheck (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();

    if (mavlinksdk::CMavlinkWayPointManager::getInstance().getState()
            != WAYPOINT_STATE_IDLE)
    {
        rejectAction(id, "mission transfer in progress");
        return;
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.kind = NavActionKind::CHECK;
        m_active.id = id;
        m_active.phase = 1;          // straight to read-back
        m_active.expected = navNormsFromWire(cmd["items"]);
        m_active.readback.clear();
        m_active.deadline_us = get_time_usec_monotonic() +
                               (uint64_t) navActionDeadlineMs("check", cmd["items"].size()) * 1000ULL;
    }

    // read only - never writes
    mavlinksdk::CMavlinkWayPointManager::getInstance().reloadWayPoints();
}


void CNavAdapter::doGoto (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    const int seq = cmd["seq"].get<int>();
    const bool to_auto = (cmd.contains("auto") && cmd["auto"].is_boolean())
                         ? cmd["auto"].get<bool>() : false;
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();

    if (m_v2_active == false)
    {
        rejectAction(id, "no v2 package loaded");
        return;
    }

    if ((m_v2_count > 0) && (seq > m_v2_count))
    {
        rejectAction(id, "seq out of range");
        return;
    }

    const int cur_seq = mavlinksdk::CMavlinkWayPointManager::getInstance()
                            .getMissionCurrent().seq;

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.kind = NavActionKind::GOTO;
        m_active.id = id;
        m_active.goto_seq = seq;
        m_active.goto_resent = false;
        m_active.goto_need_auto = to_auto;
        m_active.goto_seq_seen = false;
        const uint64_t now = get_time_usec_monotonic();
        m_active.deadline_us = now + 3000000ULL;
        m_active.goto_resend_at = now + 1500000ULL;
    }

    // P4B-11: a goto is the adapter's own exit from a parked hold
    endHold("cmd");

    if (to_auto && (vi.flying_mode != VEHICLE_MODE_AUTO))
    {
        sendVehicleMode(VEHICLE_MODE_AUTO);
    }

    mavlinksdk::CMavlinkCommand::getInstance().setCurrentMission(seq);

    // already there (no MISSION_CURRENT change will fire)
    if (cur_seq == seq)
    {
        if (!to_auto || vi.flying_mode == VEHICLE_MODE_AUTO)
        {
            finishAction(true, "");
        }
        else
        {
            // seq is right; the tick completes it once AUTO is reported
            std::lock_guard<std::mutex> lock(m_mutex);
            m_active.goto_seq_seen = true;
        }
    }
}


void CNavAdapter::doHold (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();

    const int hold_mode = navHoldMode();

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.kind = NavActionKind::HOLD;
        m_active.id = id;
        m_active.expect_mode = hold_mode;
        m_active.deadline_us = get_time_usec_monotonic() + 3000000ULL;
    }

    if (vi.flying_mode == hold_mode)
    {
        // DE-0190: the bound gate can still refuse the owned hold -
        // a failed enterHold rejects, it does not reply ok
        const std::string reply =
            navHoldEntryReply(enterHold(hold_mode), true, m_hold_deny,
                              "no hold mode for this vehicle type");
        if (!reply.empty())
        {
            rejectAction(id, reply);
            return;
        }
        finishAction(true, "");
        return;
    }

    if (!enterHold(hold_mode))
        rejectAction(id, !m_hold_deny.empty()
                       ? m_hold_deny
                       : "no hold mode for this vehicle type");
}


/**
 * @brief P2-08 upload-on-activate: while the vehicle is flying in AUTO or
 *  GUIDED, first drop into the hold mode (copter GUIDED, plane LOITER, rover/boat
 *  HOLD), then upload only the target mission's segment, verify it and
 *  start it in AUTO. One 20 s deadline covers the whole action; on any
 *  failure the "fail" policy applies ("rtl" default, "hold" keeps the
 *  hold) and the result carries ok:false.
 */
void CNavAdapter::doUploadStart (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    const int start = cmd["start"].get<int>();
    const bool fail_rtl = !cmd.contains("fail") ||
                          cmd["fail"].get<std::string>() != "hold";
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();

    if (mavlinksdk::CMavlinkWayPointManager::getInstance().getState()
            != WAYPOINT_STATE_IDLE)
    {
        rejectAction(id, "mission transfer in progress");
        return;
    }

    const int hold_mode = navHoldMode();
    const uint64_t now = get_time_usec_monotonic();

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.kind = NavActionKind::UPLOAD_START;
        m_active.id = id;
        m_active.expected = navNormsFromWire(cmd["items"]);
        m_active.items = cmd["items"];
        m_active.readback.clear();
        m_active.goto_seq = start;
        m_active.fail_rtl = fail_rtl;
        m_active.expect_mode = hold_mode;
        m_active.deadline_us = now +
                               (uint64_t) navActionDeadlineMs("upload_start", cmd["items"].size()) * 1000ULL;
        m_active.t_hold_us = now;
    }

    const bool flying_nav =
        vi.is_flying &&
        (vi.flying_mode == VEHICLE_MODE_AUTO ||
         vi.flying_mode == VEHICLE_MODE_GUIDED ||
         vi.flying_mode == VEHICLE_MODE_GUIDED_NO_GPS);

    if (flying_nav)
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_active.phase = 0;
            m_active.sub_deadline_us = now + 3000000ULL;
        }
        if (!enterHold(hold_mode))
            rejectAction(id, !m_hold_deny.empty()
                           ? m_hold_deny
                           : "no hold mode for this vehicle type");
        return;
    }

    // not flying in a nav mode: the upload can start immediately
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.phase = 1;
        m_active.ms_hold = 0;
        m_active.t_upload_us = get_time_usec_monotonic();
    }
    startSegmentUpload(cmd["items"]);
}


void CNavAdapter::startSegmentUpload (const Json_de& items)
{
    // the v2 package owns the FC mission now: drop the old read-back
    CMissionManager::getInstance().clearMissionItems();
    CMissionManager::getInstance().getAndruavMission().clear();
    m_v2_active = true;
    m_last_status_seq = -1;
    m_last_status_mm = -1;

    mavlinksdk::CMavlinkWayPointManager::getInstance().saveWayPoints(
        navMissionMapFromWire(items), MAV_MISSION_TYPE_MISSION);
}


/**
 * @brief upload_start failure path: the fail policy is applied before the
 *  result is sent. "rtl" returns the vehicle home; "hold" leaves it in
 *  the hold mode the action entered (or commands it when the hold itself
 *  never confirmed).
 */
void CNavAdapter::applyUploadStartFail ()
{
    bool fail_rtl = true;
    int hold_mode = E_UNDEFINED_MODE;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_active.kind != NavActionKind::UPLOAD_START) return;
        fail_rtl = m_active.fail_rtl;
        hold_mode = m_active.expect_mode;
    }

    // P4B-11: "rtl" leaves the hold; "hold" keeps it parked
    if (fail_rtl) endHold("cmd");
    sendVehicleMode(fail_rtl ? VEHICLE_MODE_RTL : hold_mode);
    // return the waypoint manager to IDLE so a stale transfer cannot eat
    // the next action's replies
    mavlinksdk::CMavlinkWayPointManager::getInstance().cancel();
}


void CNavAdapter::completeUploadStart ()
{
    int id;
    Json_de extra;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const uint64_t now = get_time_usec_monotonic();
        m_active.ms_start = (int64_t) ((now - m_active.t_start_us) / 1000ULL);
        extra["hold_ms"]   = m_active.ms_hold;
        extra["upload_ms"] = m_active.ms_upload;
        extra["start_ms"]  = m_active.ms_start;
        id = m_active.id;
        m_active = NavPendingAction();
        m_busy = false;
    }
    sendResult(id, true, "", extra);
    startQueued();
}


/**
 * @brief report an upload_start failure: the fail policy is applied
 *  first, then the result (durations measured so far are included).
 */
void CNavAdapter::failUploadStart (const std::string& err)
{
    Json_de extra;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        extra["hold_ms"]   = m_active.ms_hold;
        extra["upload_ms"] = m_active.ms_upload;
        extra["start_ms"]  = m_active.ms_start;
    }
    applyUploadStartFail();
    finishAction(false, err, extra);
}


// ---------------------------------------------------------------- P2-09
// guided behaviours (goto | orbit) with a lease

void CNavAdapter::sendGuidedStatus (const int id, const char* state,
                                    const std::string& why,
                                    const std::string& note)
{
    Json_de msg = {{"e", "guided"}, {"id", id}, {"state", state}};
    if (!why.empty())  msg["why"]  = why;
    if (!note.empty()) msg["note"] = note;
    sendStatusField(msg);
}


/**
 * @brief {a:"guided", id, k:"goto"|"orbit", lat,lng,alt,r,max_s,lease_s,
 *  on_end}. Preconditions: flying, v2 active, orbit not on rover. The
 *  action completes with result ok once GUIDED mode is confirmed and the
 *  behaviour is running; the behaviour then lives in m_guided until the
 *  lease/max timers, guided_end, or a pilot mode change ends it.
 */
void CNavAdapter::doGuided (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();

    if (m_v2_active == false)
    {
        rejectAction(id, "no v2 package loaded");
        return;
    }
    if (!vi.is_flying)
    {
        rejectAction(id, "vehicle not flying");
        return;
    }
    // DE-Pilot is the owner of any DE-driven GUIDED flight: a plan behaviour
    // runs as DEPILOT_OP_MISSION_GUIDED, never next to an operator
    // operation. P4B-11: a mission hold (op 5) is accepted too - the
    // behaviour ends it and re-owns GUIDED
    {
        de::fcb::depilot::CDEPilotManager& dp =
            de::fcb::depilot::CDEPilotManager::getInstance();
        if (dp.getActive() &&
            !navDePilotPlanOwned(
                static_cast<int>(dp.getCurrentOperation())))
        {
            rejectAction(id, "DE-Pilot is running an operator operation - disable it first");
            return;
        }
    }
    const std::string k = cmd["k"].get<std::string>();
    if ((vi.vehicle_type == VEHICLE_TYPE_ROVER ||
         vi.vehicle_type == VEHICLE_TYPE_BOAT) && k == "orbit")
    {
        rejectAction(id, "orbit unsupported on rover");
        return;
    }

    // stash the parameters now; the behaviour starts on GUIDED confirm
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        NavGuidedState g;
        g.id       = id;
        g.kind     = k;
        g.lat      = cmd["lat"].get<double>();
        g.lng      = cmd["lng"].get<double>();
        g.alt      = cmd["alt"].get<double>();
        g.radius_m = (cmd.contains("r") && cmd["r"].is_number())
                   ? cmd["r"].get<double>() : 0.0;
        g.max_s    = (int) cmd["max_s"].get<double>();
        g.lease_s  = (cmd.contains("lease_s") && cmd["lease_s"].is_number())
                   ? cmd["lease_s"].get<double>() : 3.0;
        const Json_de& oe = cmd["on_end"];
        if (oe.is_object())                              g.on_end_seq = oe["seq"].get<int>();
        else if (oe.get<std::string>() == "hold")        g.on_end_hold = true;
        m_guided = g;

        m_active.kind = NavActionKind::GUIDED;
        m_active.id = id;
        m_active.expect_mode = VEHICLE_MODE_GUIDED;
        m_active.deadline_us = get_time_usec_monotonic() +
                               (uint64_t) navActionDeadlineMs("guided") * 1000ULL;
    }

    if (vi.flying_mode == VEHICLE_MODE_GUIDED)
    {
        startGuidedBehaviour();
        return;
    }
    if (!sendVehicleMode(VEHICLE_MODE_GUIDED))
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_guided = NavGuidedState();
        }
        rejectAction(id, "no guided mode for this vehicle type");
    }
}


/**
 * @brief the FC is in GUIDED: arm the lease/max timers and start the
 *  behaviour. goto / plane-orbit send one guided point; copter orbit
 *  streams circle targets at 2 Hz. result ok follows the start.
 */
void CNavAdapter::startGuidedBehaviour ()
{
    // DE-Pilot takes ownership first (DEPILOT_OP_MISSION_GUIDED): the GCS,
    // the load guard and RC override all see "DE flies the drone".
    // P4B-11: a mission hold (op 5) ends first - the behaviour re-owns
    {
        std::string reason;
        endHold("cmd");
        if (!de::fcb::depilot::CDEPilotManager::getInstance()
                 .beginMissionGuided(reason))
        {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_guided = NavGuidedState();
            }
            finishAction(false, "DE-Pilot refused: " + reason);
            return;
        }
    }

    NavGuidedState g;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const uint64_t now = get_time_usec_monotonic();
        m_guided.active = true;
        m_guided.mode_seen = true;
        m_guided.lease_deadline_us = now + (uint64_t) (m_guided.lease_s * 1e6);
        m_guided.max_deadline_us   = now + (uint64_t) (m_guided.max_s   * 1e6);
        m_guided.next_stream_us = 0;
        g = m_guided;
    }

    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();
    mavlinksdk::CVehicle& vehicle = mavlinksdk::CVehicle::getInstance();
    mavlinksdk::CMavlinkParameterManager& pm =
        mavlinksdk::CMavlinkParameterManager::getInstance();
    std::string note;

    const bool plane_orbit = (g.kind == "orbit") &&
        (vi.vehicle_type == VEHICLE_TYPE_PLANE ||
         vi.vehicle_type == VEHICLE_TYPE_VTOL);

    if (g.kind == "goto" || plane_orbit)
    {
        // one point: goto holds at it; a plane in GUIDED loiters around
        // it with WP_LOITER_RAD
        mavlinksdk::CMavlinkCommand::getInstance()
            .gotoGuidedPoint(g.lat, g.lng, g.alt);
        vehicle.setGuidedPoint(g.lat, g.lng, g.alt * 1000.0);
        if (plane_orbit && pm.isParametersListAvailable() &&
            pm.isParameterExistsByName("WP_LOITER_RAD"))
        {
            const double loiter_rad =
                std::fabs((double) pm.getParameterByName("WP_LOITER_RAD")
                              .param_value);
            if (std::fabs(g.radius_m - loiter_rad) > 0.5)
            {
                note = "orbit radius " + std::to_string((int) g.radius_m) +
                       " != WP_LOITER_RAD " + std::to_string((int) loiter_rad);
            }
        }
    }
    else
    {
        // copter orbit: stream targets on the circle. WPNAV_SPEED is in
        // cm/s - read once, fall back to 5 m/s
        double speed = 5.0;
        if (pm.isParametersListAvailable() &&
            pm.isParameterExistsByName("WPNAV_SPEED"))
        {
            speed = (double) pm.getParameterByName("WPNAV_SPEED")
                        .param_value / 100.0;
        }
        if (speed < 0.5) speed = 5.0;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_guided.speed_ms = speed;
        }
        streamOrbitTarget();   // first target now
    }

    sendGuidedStatus(g.id, "active", "", note);
    finishAction(true, "");
}


/// copter orbit: stream the next circle point (called at ~2 Hz by onTick)
void CNavAdapter::streamOrbitTarget ()
{
    NavGuidedState g;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_guided.active || m_guided.kind != "orbit") return;
        // BUG-P4B11: a streamed orbit target is a guided MISSION_ITEM_INT
        // too - skip while a mission transfer window is open (its ACK
        // would be consumed as the transfer's); the next tick resumes
        if (navMissionTransferBusy(m_active.kind, m_active.phase) ||
            mavlinksdk::CMavlinkWayPointManager::getInstance().getState()
                != WAYPOINT_STATE_IDLE)
            return;
        g = m_guided;
    }
    const mavlink_global_position_int_t& pos =
        mavlinksdk::CVehicle::getInstance().getMsgGlobalPositionInt();
    const double veh_lat = (double) pos.lat / 1e7;
    const double veh_lng = (double) pos.lon / 1e7;
    const double bearing =
        navOrbitTargetBearingDeg(g.lat, g.lng, g.radius_m,
                                 veh_lat, veh_lng, g.speed_ms, 2.0);
    double lat, lng;
    navOrbitPoint(g.lat, g.lng, g.radius_m, bearing, lat, lng);
    mavlinksdk::CMavlinkCommand::getInstance().gotoGuidedPoint(lat, lng, g.alt);
    mavlinksdk::CVehicle::getInstance().setGuidedPoint(lat, lng, g.alt * 1000.0);
}


/**
 * @brief end the guided behaviour. on_end applies: {seq} -> AUTO +
 *  setCurrentMission, "rtl" -> RTL, "hold" -> navHoldMode. why:"mode"
 *  applies NO on_end - the pilot is in control.
 */
void CNavAdapter::endGuided (const char* why)
{
    NavGuidedState g;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_guided.active) return;
        g = m_guided;
        m_guided = NavGuidedState();
    }

    // release DE-Pilot ownership - except when DE-Pilot itself was switched
    // to another operation / disabled (why:"depilot"): the new owner stays.
    // P4B-11: a copter on_end "hold" switches op 4 -> 5 in place instead
    // (beginMissionHold) - no disable in between
    const bool hand_to_hold =
        (strcmp(why, "mode") != 0) && (strcmp(why, "depilot") != 0) &&
        g.on_end_hold && (navHoldMode() == VEHICLE_MODE_GUIDED);
    if (strcmp(why, "depilot") != 0 && !hand_to_hold)
        de::fcb::depilot::CDEPilotManager::getInstance().endMissionGuided();

    // "mode" (pilot) and "depilot" (operator DE-Pilot change) hand control
    // over - no on_end
    if (strcmp(why, "mode") != 0 && strcmp(why, "depilot") != 0)
    {
        const ANDRUAV_VEHICLE_INFO& vi =
            CFCBMain::getInstance().getAndruavVehicleInfo();
        if (g.on_end_seq >= 1)
        {
            if (vi.flying_mode != VEHICLE_MODE_AUTO)
                sendVehicleMode(VEHICLE_MODE_AUTO);
            mavlinksdk::CMavlinkCommand::getInstance()
                .setCurrentMission(g.on_end_seq);
            // a jump to the seq the FC already had emits no
            // MISSION_CURRENT - report it anyway so the supervisor can
            // confirm the resume (its own dedup would drop a repeat)
            const mavlink_mission_current_t& cur =
                mavlinksdk::CMavlinkWayPointManager::getInstance()
                    .getMissionCurrent();
            if (cur.seq == g.on_end_seq)
                sendStatusField({{"e", "current"}, {"seq", cur.seq},
                                 {"mm", cur.mission_mode}});
        }
        else if (g.on_end_hold)
        {
            // MP-0432 (D5): a hold that cannot arm its bounded exit must
            // not stand - RTL is the bounded exit itself
            if (!enterHold(navHoldMode()))
                sendVehicleMode(VEHICLE_MODE_RTL);
        }
        else
        {
            sendVehicleMode(VEHICLE_MODE_RTL);
        }
    }
    sendGuidedStatus(g.id, "ended", why);
}


/// {a:"lease", id} - renews the lease of the active guided behaviour
void CNavAdapter::doLease (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    bool ok;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        ok = m_guided.active;
        if (ok)
        {
            m_guided.lease_deadline_us = get_time_usec_monotonic() +
                (uint64_t) (m_guided.lease_s * 1e6);
        }
        else
        {
            // a "guided" start action is still waiting for GUIDED mode;
            // its lease is armed at start - accept the renewal anyway
            ok = (m_active.kind == NavActionKind::GUIDED);
        }
    }
    // "a":"lease" tags the result so the supervisor does not confuse it
    // with the guided start result (same nav id)
    sendResult(id, ok, ok ? "" : "no guided behaviour",
               {{"a", "lease"}});
}


/// {a:"guided_end", id} - end the behaviour now, with on_end applied
void CNavAdapter::doGuidedEnd (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    bool pending = false, active = false;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        active  = m_guided.active;
        pending = (m_active.kind == NavActionKind::GUIDED);
    }
    if (active)
    {
        endGuided("cmd");
        sendResult(id, true, "", {{"a", "guided_end"}});
        return;
    }
    if (pending)
    {
        // never reached GUIDED: drop the stashed parameters and close
        // the pending action; the FC never left its mode
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_guided = NavGuidedState();
        }
        finishAction(true, "");
        sendResult(id, true, "", {{"a", "guided_end"}});
        return;
    }
    sendResult(id, false, "no guided behaviour", {{"a", "guided_end"}});
}


/**
 * @brief P2-10: {a:"mode", id, m:"rtl"|"land"|"loiter"} - an explicit FC
 *  mode change. The result is sent when the mode is REPORTED by the FC
 *  (onTick), not on the mode command ack - a set-mode that never took
 *  effect surfaces as a timeout instead of a false ok. "loiter" maps to
 *  the vehicle's hold mode (rover/boat HOLD).
 */
void CNavAdapter::doMode (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    const std::string m = cmd["m"].get<std::string>();
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();

    int target = E_UNDEFINED_MODE;
    if (m == "rtl")         target = VEHICLE_MODE_RTL;
    else if (m == "land")   target = VEHICLE_MODE_LAND;
    else                    target = navHoldMode();   // "loiter"

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.kind = NavActionKind::MODE;
        m_active.id = id;
        m_active.expect_mode = target;
        m_active.deadline_us = get_time_usec_monotonic() +
                               (uint64_t) navActionDeadlineMs("mode") * 1000ULL;
    }

    const bool is_hold = (m != "rtl" && m != "land");
    if (!is_hold) endHold("cmd");      // P4B-11: rtl/land leaves the hold
    if (vi.flying_mode == target)
    {
        if (is_hold)
        {
            // DE-0190: same refusal check as doHold - a refused owned
            // hold rejects instead of reporting ok
            const std::string reply =
                navHoldEntryReply(enterHold(target), true, m_hold_deny,
                                  "mode '" + m + "' unsupported on this vehicle");
            if (!reply.empty())
            {
                rejectAction(id, reply);
                return;
            }
        }
        finishAction(true, "");
        return;
    }
    if (!(is_hold ? enterHold(target) : sendVehicleMode(target)))
        // DE-0191: the recorded hold refusal belongs to a hold request -
        // a failed rtl/land reports its own text, not a stale denial
        rejectAction(id, navHoldEntryReply(false, is_hold, m_hold_deny,
                                           "mode '" + m + "' unsupported on this vehicle"));
}


/**
 * @brief P4B-09: {a:"preflight", id, min_bat?} - the launch preflight over
 *  the live vehicle snapshot (navPreflightReasons). Read-only and
 *  synchronous: the result carries ok + the reasons[] array (err is the
 *  joined reasons on failure). A guided behaviour does not refuse this
 *  query - it reports "a guided plan behaviour is running" instead.
 */
void CNavAdapter::doPreflight (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();
    mavlinksdk::CVehicle& vehicle = mavlinksdk::CVehicle::getInstance();
    const mavlink_gps_raw_int_t& gps = vehicle.getMSGGPSRaw();
    const mavlink_sys_status_t& ss = vehicle.getMsgSysStatus();
    const mavlink_home_position_t& home = vehicle.getMsgHomePosition();
    const mavlink_ekf_status_report_t& ekf = vehicle.getEkf_status_report();
    de::fcb::depilot::CDEPilotManager& dp =
        de::fcb::depilot::CDEPilotManager::getInstance();

    NavPreflightInput in;
    in.fcb_link     = vi.use_fcb;
    in.armed        = vi.is_armed;
    in.flying       = vi.is_flying;
    in.ready_to_arm = vi.is_ready_to_arm;
    in.gps_fix      = (int) gps.fix_type;
    in.ekf_flags    = ekf.flags;
    in.bat_pct      = (int) ss.battery_remaining;
    in.min_bat      = (cmd.contains("min_bat") && cmd["min_bat"].is_number())
                      ? (int) cmd["min_bat"].get<double>() : 60;
    in.home_set     = (home.latitude != 0 && home.longitude != 0);
    in.depilot_operator = dp.getActive() &&
        !navDePilotPlanOwned(static_cast<int>(dp.getCurrentOperation()));
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        in.guided_behaviour = m_guided.active;
    }
    if (dp.getActive() &&
        dp.getCurrentOperation() == DEPILOT_OP_MISSION_GUIDED)
        in.guided_behaviour = true;
    in.mission_transfer =
        mavlinksdk::CMavlinkWayPointManager::getInstance().getState()
            != WAYPOINT_STATE_IDLE;

    // D4: read the failsafe params for the verdict and the report
    const Json_de fs = navFsParamsJson();
    if (fs.is_object())
    {
        in.fs_gcs      = navFsNum(fs, "gcs");
        in.fs_thr      = navFsNum(fs, "thr");
        in.fs_batt_low = navFsNum(fs, "bl");
        in.fs_batt_crt = navFsNum(fs, "bc");
    }

    const std::vector<std::string> reasons = navPreflightReasons(in);
    const std::vector<std::string> warn = navPreflightWarns(in);
    std::string joined;
    for (const std::string& r : reasons)
    {
        if (!joined.empty()) joined += "; ";
        joined += r;
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_busy = false;
    }
    sendResult(id, reasons.empty(), joined, {{"reasons", reasons},
                                             {"fs", fs},
                                             {"warn", warn}});
    startQueued();
}


/**
 * @brief P4B-09: {a:"arm", id} - a plain non-forced arm (the FC keeps the
 *  final say). Already armed replies ok at once; otherwise the action
 *  waits for the armed report inside its deadline - a missing report
 *  means the FC refused.
 */
void CNavAdapter::doArm (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();

    if (!vi.use_fcb)
    {
        rejectAction(id, "fcb link down");
        return;
    }

    if (vi.is_armed)
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_busy = false;
        }
        sendResult(id, true, "");
        startQueued();
        return;
    }

    {
        de::fcb::depilot::CDEPilotManager& dp =
            de::fcb::depilot::CDEPilotManager::getInstance();
        // P4B-11: a mission hold (op 5) never gates arm - a flying hold
        // cannot reach arm anyway; op 4 keeps its own reason text
        if (dp.getActive() &&
            dp.getCurrentOperation() != DEPILOT_OP_MISSION_HOLD)
        {
            rejectAction(id,
                dp.getCurrentOperation() == DEPILOT_OP_MISSION_GUIDED
                    ? "a guided plan behaviour is running"
                    : "depilot active");
            return;
        }
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.kind = NavActionKind::ARM;
        m_active.id = id;
        m_active.deadline_us = get_time_usec_monotonic() +
                               (uint64_t) navActionDeadlineMs("arm") * 1000ULL;
    }

    // never force (P4B-09 condition 6)
    mavlinksdk::CMavlinkCommand::getInstance().doArmDisarm(true, false);
}


void CNavAdapter::doUnload (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();

    // does not touch the FC mission; the vehicle keeps its backstops
    setV2Active(false);

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_busy = false;
    }
    sendResult(id, true, "");
    startQueued();
}


// ---------------------------------------------------------------- readback

bool CNavAdapter::startReadback ()
{
    // called after the FC accepted a load: read the mission back for compare
    mavlinksdk::CMavlinkWayPointManager::getInstance().reloadWayPoints();
    return true;
}

int CNavAdapter::navHoldMode () const
{
    // copter: the MV-0063 health policy. GUIDED keeps the pinned-target
    // hold with absolute position; FLOWHOLD is the primary optical-flow
    // no-GPS hold; relative-position GUIDED is the non-flow fallback.
    // rover/boat: HOLD (VEHICLE_MODE_BRAKE maps ROVER_MODE_HOLD for
    // rovers); plane and anything else: LOITER.
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();
    switch (vi.vehicle_type)
    {
        case VEHICLE_TYPE_TRI:
        case VEHICLE_TYPE_QUAD:
        case VEHICLE_TYPE_HELI:
        {
            const int hold_mode = de::fcb::depilot::depilotCopterHoldMode(
                de::fcb::depilot::depilotReadHoldHealth());
            return hold_mode == de::fcb::depilot::DEPILOT_HOLD_MODE_NONE
                   ? E_UNDEFINED_MODE
                   : hold_mode;
        }
        case VEHICLE_TYPE_ROVER:
        case VEHICLE_TYPE_BOAT:
            return VEHICLE_MODE_BRAKE;
        default:
            return VEHICLE_MODE_LOITER;
    }
}

bool CNavAdapter::enterHold (const int hold_mode)
{
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();
    if ((vi.vehicle_type == VEHICLE_TYPE_TRI ||
         vi.vehicle_type == VEHICLE_TYPE_QUAD ||
         vi.vehicle_type == VEHICLE_TYPE_HELI) &&
        hold_mode == E_UNDEFINED_MODE)
    {
        m_hold_deny = "no healthy horizontal position or optical-flow hold";
        return false;
    }
    if (hold_mode == VEHICLE_MODE_GUIDED ||
        hold_mode == VEHICLE_MODE_FLOWHOLD)
    {
        // P4B-11: an owned copter hold. Record the request altitude NOW;
        // the pin lands at it once GUIDED is confirmed (confirmHold).
        // A re-request while already holding keeps the earlier req_alt_m.
        m_hold_deny.clear();
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_hold.active)
            {
                // MP-0432 (D5/B3 OD-2): an owned hold only starts while a
                // bounded exit is armed - the FC's telemetry failsafe
                // (FS_GCS_ENABLE) covers a silent de_mavlink or a dead
                // FC link, the comm-loss failsafe covers a dead
                // de_comm. No bound, no hold.
                const NavHoldBoundInput bound_in {
                    navFsNum(navFsParamsJson(), "gcs"),
                    CFCBMain::getInstance().getFailsafeOnCommLost(),
                };
                const std::vector<std::string> bound_reasons =
                    navHoldBoundReasons(bound_in);
                if (!bound_reasons.empty())
                {
                    m_hold_deny = bound_reasons[0];
                    sendStatusField({{"e", "hold"},
                                     {"state", "refused"},
                                     {"note", m_hold_deny}});
                    return false;
                }
                m_hold_warns = navHoldBoundWarns(bound_in);
            }
        }
        bool hold_active;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_hold.requested && !m_hold.active)
            {
                m_hold.req_alt_m =
                    (double) mavlinksdk::CVehicle::getInstance()
                        .getMsgGlobalPositionInt().relative_alt / 1000.0;
            }
            if (!m_hold.active)
            {
                m_hold.requested = true;
                m_hold.hold_mode = hold_mode;
            }
            hold_active = m_hold.active;
        }

        if (hold_active || vi.flying_mode == hold_mode)
        {
            // already holding: GUIDED re-pins at the request altitude;
            // FLOWHOLD holds inside the FC and has no target to pin.
            // Already in the mode but not yet owned: confirm now - a
            // mode set to the same mode is a no-op on the FC.
            if (hold_active)
            {
                if (vi.flying_mode == VEHICLE_MODE_GUIDED)
                {
                    double alt;
                    {
                        std::lock_guard<std::mutex> lock(m_mutex);
                        alt = m_hold.req_alt_m;
                    }
                    pinHoldTarget(alt);
                }
            }
            else
            {
                confirmHold();
            }
            return true;
        }
        if (!sendVehicleMode(hold_mode))
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_hold = NavHoldState();
            return false;
        }
        return true;
    }
    return sendVehicleMode(hold_mode);
}

/**
 * @brief P4B-11: the FC is in GUIDED with a hold request pending - engage
 *  DE-Pilot op 5 (ownership), pin the target at the request altitude on
 *  the current position, and report {e:"hold", state:"active"}. On a
 *  beginMissionHold refusal the hold stands but stays unowned (today's
 *  behaviour) and is journaled as "refused".
 */
void CNavAdapter::confirmHold ()
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_hold.requested || m_hold.active) return;
        m_hold.requested = false;   // claim the confirm (tick vs parser)
    }

    std::string reason;
    if (!de::fcb::depilot::CDEPilotManager::getInstance()
             .beginMissionHold(reason))
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_hold = NavHoldState();
        }
        sendStatusField({{"e", "hold"}, {"state", "refused"},
                         {"note", reason}});
        return;
    }

    double alt;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_hold.active    = true;
        m_hold.requested = false;
        m_hold.repinned  = false;
        m_hold.t_confirm_us = get_time_usec_monotonic();
        const mavlink_global_position_int_t& pos =
            mavlinksdk::CVehicle::getInstance().getMsgGlobalPositionInt();
        alt = navHoldTargetAlt(m_hold.req_alt_m,
                               (double) pos.relative_alt / 1000.0);
    }

    if (CFCBMain::getInstance().getAndruavVehicleInfo().flying_mode ==
            VEHICLE_MODE_GUIDED)
        pinHoldTarget(alt);
    Json_de status = {{"e", "hold"}, {"state", "active"}, {"alt", alt}};
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_hold_warns.empty()) status["warn"] = m_hold_warns;
    }
    sendStatusField(status);
}


/// P4B-11: pin the hold target - current position at the given altitude.
/// BUG-P4B11: while an FC mission transfer window is open (or imminent,
/// e.g. UPLOAD_START's hold wait) the pin is deferred - the FC answers a
/// guided MISSION_ITEM_INT with a MISSION_ACK the waypoint manager cannot
/// tell from the transfer's own ACK, so it would end the upload early and
/// starve it. The tick resends while m_hold.pin_pending is set.
void CNavAdapter::pinHoldTarget (const double alt_m)
{
    if (CFCBMain::getInstance().getAndruavVehicleInfo().flying_mode !=
            VEHICLE_MODE_GUIDED)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_hold.pin_pending = false;
        return;
    }
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (navMissionTransferBusy(m_active.kind, m_active.phase) ||
            mavlinksdk::CMavlinkWayPointManager::getInstance().getState()
                != WAYPOINT_STATE_IDLE)
        {
            m_hold.pin_pending = true;
            return;
        }
        m_hold.pin_pending = false;
    }
    const mavlink_global_position_int_t& pos =
        mavlinksdk::CVehicle::getInstance().getMsgGlobalPositionInt();
    const double lat = (double) pos.lat / 1e7;
    const double lng = (double) pos.lon / 1e7;
    mavlinksdk::CMavlinkCommand::getInstance().gotoGuidedPoint(lat, lng, alt_m);
    mavlinksdk::CVehicle::getInstance().setGuidedPoint(lat, lng, alt_m * 1000.0);
}


/**
 * @brief P4B-11: end the copter hold. why "mode"/"depilot"/"gcs" are
 *  takeovers (no FC action from us); "cmd" is the adapter's own exit
 *  (goto/AUTO, upload_start phase 3, a guided behaviour, mode rtl/land).
 *  A takeover during upload_start phases 0-2 aborts the action WITHOUT
 *  the fail policy - the operator or pilot owns the vehicle now.
 */
void CNavAdapter::endHold (const char* why)
{
    bool was_active;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_hold.requested && !m_hold.active) return;
        was_active = m_hold.active;
        m_hold = NavHoldState();
    }

    // release DE-Pilot - except on "depilot": the operator's new owner
    // stays (endMissionHold is a no-op then anyway)
    if (was_active && strcmp(why, "depilot") != 0)
        de::fcb::depilot::CDEPilotManager::getInstance().endMissionHold();
    if (was_active)
        sendStatusField({{"e", "hold"}, {"state", "ended"}, {"why", why}});

    bool abort_upstart = false;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        abort_upstart = was_active &&
            (m_active.kind == NavActionKind::UPLOAD_START) &&
            navUploadStartTakeover(m_active.phase, std::string(why));
    }
    if (abort_upstart)
        finishAction(false, std::string("hold taken over (") + why + ")");
}


/// P4B-11: a GCS redirect / joystick engage ends an active hold first
void CNavAdapter::onGcsTakeover ()
{
    bool active;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        active = m_hold.active;
    }
    if (active) endHold("gcs");
}

bool CNavAdapter::sendVehicleMode (const int andruav_mode)
{
    if (andruav_mode == E_UNDEFINED_MODE) return false;
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();
    uint32_t mode, custom_mode, custom_sub_mode;
    CFCBModes::getArduPilotMode(andruav_mode, vi.vehicle_type,
                                mode, custom_mode, custom_sub_mode);
    if (custom_mode == E_UNDEFINED_MODE) return false;
    mavlinksdk::CMavlinkCommand::getInstance()
        .doSetMode(mode, custom_mode, custom_sub_mode);
    return true;
}

std::map<int, mavlink_mission_item_int_t> CNavAdapter::navMissionMapFromWire (
    const Json_de& items) const
{
    // seq 0 = synthesized home, items[i] at i+1
    std::map<int, mavlink_mission_item_int_t> mission_map;
    mission_map.insert(std::make_pair(0, CMissionManager::makeHomeMissionItem()));

    int seq = 0;
    for (const Json_de& it : items)
    {
        ++seq;
        const Json_de& mv = it["mv"];
        mavlink_mission_item_int_t m = {};
        m.seq = seq;
        m.frame = it["ft"].get<int>();
        m.autocontinue = 1;
        m.current = (seq == 1) ? 1 : 0;
        m.command = it["c"].get<int>();
        m.param1 = mv[0].get<double>();
        m.param2 = mv[1].get<double>();
        m.param3 = mv[2].get<double>();
        m.param4 = mv[3].get<double>();
        m.x = (int) llround(mv[4].get<double>() * 1e7); // degE7, matches navNormFromWire
        m.y = (int) llround(mv[5].get<double>() * 1e7);
        m.z = mv[6].get<double>();
        m.mission_type = MAV_MISSION_TYPE_MISSION;
        mission_map.insert(std::make_pair(seq, m));
    }
    return mission_map;
}

NavItemNorm CNavAdapter::navNormFromMavlink (
    const mavlink_mission_item_int_t& item) const
{
    NavItemNorm n;
    n.c = item.command;
    n.ft = item.frame;
    n.p[0] = item.param1;
    n.p[1] = item.param2;
    n.p[2] = item.param3;
    n.p[3] = item.param4;
    n.x = item.x;
    n.y = item.y;
    n.z = item.z;
    return n;
}

std::vector<NavItemNorm> CNavAdapter::navNormsFromWire (
    const Json_de& items) const
{
    std::vector<NavItemNorm> out;
    for (const Json_de& it : items)
        out.push_back(navNormFromWire(it["c"].get<int>(), it["ft"].get<int>(),
                                      it["mv"]));
    return out;
}


// ---------------------------------------------------------------- FC hooks

bool CNavAdapter::onMissionSaveFinished (const int& result, const std::string& result_msg)
{
    noteOwnMissionWrite();   // our transfer changed the count - rebaseline
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const bool ours = (m_active.kind == NavActionKind::LOAD) ||
                          (m_active.kind == NavActionKind::UPLOAD_START &&
                           m_active.phase == 1);
        if (!ours) return false;
    }

    if (result != MAV_MISSION_RESULT::MAV_MISSION_ACCEPTED)
    {
        // the ACK result code goes in err ("ack:<n>") so de_comm can pick
        // paged mode on MAV_MISSION_NO_SPACE (P2-08)
        const std::string err = "ack:" + std::to_string(result) +
                                (result_msg.empty() ? "" : " " + result_msg);
        bool is_upstart;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            is_upstart = (m_active.kind == NavActionKind::UPLOAD_START);
        }
        if (is_upstart) failUploadStart(err);
        else            finishAction(false, err);
        return true;
    }

    // accepted: read back and compare
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.phase = (m_active.kind == NavActionKind::UPLOAD_START) ? 2 : 1;
        m_active.readback.clear();
    }
    startReadback();
    return true;
}

bool CNavAdapter::onWayPointReceived (const mavlink_mission_item_int_t& item)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    const bool reading =
        ((m_active.kind == NavActionKind::LOAD ||
          m_active.kind == NavActionKind::CHECK) && m_active.phase == 1) ||
        (m_active.kind == NavActionKind::UPLOAD_START && m_active.phase == 2);
    if (!reading) return false;
    if (item.mission_type != MAV_MISSION_TYPE_MISSION) return true;
    if (item.seq != 0)   // seq 0 is the synthesized home - never compared
        m_active.readback[item.seq] = navNormFromMavlink(item);
    return true;
}

bool CNavAdapter::onWayPointsLoadingCompleted ()
{
    std::vector<NavItemNorm> expected;
    std::map<int, NavItemNorm> readback;
    bool is_upstart;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const bool reading =
            ((m_active.kind == NavActionKind::LOAD ||
              m_active.kind == NavActionKind::CHECK) && m_active.phase == 1) ||
            (m_active.kind == NavActionKind::UPLOAD_START && m_active.phase == 2);
        if (!reading) return false;
        is_upstart = (m_active.kind == NavActionKind::UPLOAD_START);
        expected = m_active.expected;
        readback = m_active.readback;
    }

    const int bad_seq = navFindMismatch(expected, readback);
    if (bad_seq != 0)
    {
        const std::string err =
            (bad_seq == -1) ? "readback item count mismatch"
                            : "readback mismatch at seq " + std::to_string(bad_seq);
        if (is_upstart) failUploadStart(err);
        else            finishAction(false, err);
        return true;
    }

    m_v2_active = true;
    m_v2_count  = (int) expected.size();

    if (!is_upstart)
    {
        // P2-11: a successful check (de_comm's boot re-sync) re-publishes
        // the cached mission-current right after the result - the FC only
        // emits MISSION_CURRENT on a seq change, so waiting for a fresh
        // one could starve the re-sync's FC-state collection. Sent after
        // finishAction so it lands once the supervisor's stage 3 is armed
        finishAction(true, "");
        const mavlink_mission_current_t& cur =
            mavlinksdk::CMavlinkWayPointManager::getInstance()
                .getMissionCurrent();
        m_last_status_seq = cur.seq;
        m_last_status_mm  = cur.mission_mode;
        sendStatusField({{"e", "current"},
                         {"seq", (int) cur.seq},
                         {"mm",  (int) cur.mission_mode}});
        return true;
    }

    // upload_start phase 3: engage AUTO and jump to the start seq; the
    // action completes when the FC reports current == goto_seq
    int start_seq;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.phase = 3;
        m_active.ms_upload =
            (int64_t) ((get_time_usec_monotonic() - m_active.t_upload_us) / 1000ULL);
        m_active.t_start_us = get_time_usec_monotonic();
        m_active.goto_resend_at = m_active.t_start_us + 1500000ULL;
        m_active.goto_need_auto = true;
        m_active.goto_seq_seen = false;
        start_seq = m_active.goto_seq;
    }

    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();
    endHold("cmd");   // P4B-11: phase 3 AUTO engage ends the hold
    if (vi.flying_mode != VEHICLE_MODE_AUTO)
        sendVehicleMode(VEHICLE_MODE_AUTO);
    mavlinksdk::CMavlinkCommand::getInstance().setCurrentMission(start_seq);

    // already there (no MISSION_CURRENT change will fire)
    if (mavlinksdk::CMavlinkWayPointManager::getInstance()
            .getMissionCurrent().seq == start_seq)
    {
        if (vi.flying_mode == VEHICLE_MODE_AUTO)
        {
            completeUploadStart();
        }
        else
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_active.goto_seq_seen = true;   // tick completes on AUTO
        }
    }
    return true;
}

void CNavAdapter::onMissionCurrentChanged (const mavlink_mission_current_t& mission_current)
{
    bool done = false, upstart_done = false;
    {
        const bool in_auto =
            CFCBMain::getInstance().getAndruavVehicleInfo().flying_mode == VEHICLE_MODE_AUTO;
        std::lock_guard<std::mutex> lock(m_mutex);
        const bool at_target = (mission_current.seq == m_active.goto_seq);
        const bool goto_wait = (m_active.kind == NavActionKind::GOTO) ||
                               (m_active.kind == NavActionKind::UPLOAD_START &&
                                m_active.phase == 3);
        if (goto_wait && at_target)
        {
            if (!m_active.goto_need_auto || in_auto)
            {
                if (m_active.kind == NavActionKind::GOTO) done = true;
                else upstart_done = true;
            }
            else
            {
                // right seq, AUTO not reported yet - onTick finishes it
                m_active.goto_seq_seen = true;
            }
        }
    }
    if (done) finishAction(true, "");
    if (upstart_done) completeUploadStart();

    if (m_v2_active)
    {
        const int seq = mission_current.seq;
        const int mm = mission_current.mission_mode;
        if (seq != m_last_status_seq || mm != m_last_status_mm)
        {
            m_last_status_seq = seq;
            m_last_status_mm = mm;
            sendStatusField({{"e", "current"}, {"seq", seq}, {"mm", mm}});
        }
    }
}

void CNavAdapter::noteOwnMissionWrite ()
{
    std::lock_guard<std::mutex> lock(m_mutex);
    // MISSION_CURRENT streams at a few Hz - 3 s covers the first report
    // carrying the new count
    m_total_rebase_until_us = get_time_usec_monotonic() + 3000000ULL;
}


void CNavAdapter::onExternalMissionChange (const char* source)
{
    bool was_v2;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        was_v2 = m_v2_active;
        m_v2_active = false;
        m_v2_count = 0;
        if (m_guided.active)
        {
            // the resume seq points into a mission that is gone - a guided
            // end now falls back to RTL instead of jumping into it
            m_guided.on_end_seq = -1;
            m_guided.on_end_hold = false;
        }
        // re-learn the count from the next report
        m_total_rebase_until_us = get_time_usec_monotonic() + 3000000ULL;
    }

    std::cout << _INFO_CONSOLE_BOLD_TEXT << "NavAdapter: FC mission changed by another GCS ("
              << source << ")" << (was_v2 ? " - v2 package released" : "")
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    PLOG(plog::warning) << "NavAdapter: external FC mission change (" << source << ")";

    // de_comm decides for the supervisor (v2)
    sendStatusField({{"e", "fc_mission_changed"}, {"src", source},
                     {"v2", was_v2}});

    if (was_v2)
    {
        CFCBFacade::getInstance().sendErrorMessage(
            std::string(ANDRUAV_PROTOCOL_SENDER_ALL_GCS), 0, ERROR_3DR,
            NOTIFICATION_TYPE_WARNING,
            "FC mission changed by another GCS - DE plan dropped, FC mission kept");
    }

    // refresh every GCS map with what the FC now holds (the R-WP view) -
    // done from the tick once no transfer is running, with one retry
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_refresh_wanted = true;
        m_refresh_retries = 1;
    }
}


void CNavAdapter::onWaypointReached (const int& seq)
{
    if (m_v2_active == false) return;
    sendStatusField({{"e", "reached"}, {"seq", seq}});
}


/**
 * @brief current mode/arm/flying snapshot as a "mode" status. Sent on every
 *  registration ack (with "hello") and on every change detected by onTick -
 *  the first tick can race module registration and lose the status.
 */
void CNavAdapter::sendModeStatus ()
{
    // TASK-13: until the first real FC HEARTBEAT the vehicle info is
    // memset zeroes - reporting it tells a still-running de_comm the
    // vehicle disarmed while the FC is flying. Every send path (this
    // one, the registration ack, the hello probe) gates on it.
    const bool fc_seen = mavlinksdk::CVehicle::getInstance()
        .getMessageTime(MAVLINK_MSG_ID_HEARTBEAT) != 0;
    if (!navModeStatusReady(fc_seen)) return;
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();
    // "dp": DE-Pilot is flying the drone (higher-level owner above the AP
    // mode) - the supervisor refuses resume while it is set. P4B-11: a
    // mission hold (op 5) keeps dp false so an old de_comm reads it as
    // plain GUIDED; the new "do" field carries the real op
    de::fcb::depilot::CDEPilotManager& dp_mgr =
        de::fcb::depilot::CDEPilotManager::getInstance();
    const int dop = (int) dp_mgr.getCurrentOperation();
    const bool dp = navDpFlag(dp_mgr.getActive(), dop);
    navModeStatusSent(m_mode_gate, vi.flying_mode, vi.is_armed ? 1 : 0,
                      vi.is_flying ? 1 : 0, dp ? 1 : 0, dop);
    sendStatusField({{"e", "mode"},
                     {"mode", vi.flying_mode},
                     {"armed", vi.is_armed},
                     {"flying", vi.is_flying},
                     {"dp", dp},
                     {"do", dop}});
}

// ---------------------------------------------------------------- tick

void CNavAdapter::onTick ()
{
    const uint64_t now = get_time_usec_monotonic();

    // mode/arm/flying diff -> "mode" status (always sent, not only v2)
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();
    const int armed = vi.is_armed ? 1 : 0;
    const int flying = vi.is_flying ? 1 : 0;
    de::fcb::depilot::CDEPilotManager& dp_mgr =
        de::fcb::depilot::CDEPilotManager::getInstance();
    const int dop = (int) dp_mgr.getCurrentOperation();
    const int dp = navDpFlag(dp_mgr.getActive(), dop) ? 1 : 0;
    // TASK-13: held back until the first FC HEARTBEAT - the diff vs the
    // never-sent tuple then sends exactly one snapshot
    const bool fc_seen = mavlinksdk::CVehicle::getInstance()
        .getMessageTime(MAVLINK_MSG_ID_HEARTBEAT) != 0;
    if (navModeStatusDue(m_mode_gate, fc_seen, vi.flying_mode, armed, flying,
                         dp, dop))
    {
        sendModeStatus();
    }

    // D4/DE-0193: the hello's fs report rides the FC failsafe params -
    // resend it when the param list lands and whenever a failsafe param
    // changes (FS_GCS_ENABLE...) so READY never shows a stale fs.gcs
    if (mavlinksdk::CMavlinkParameterManager::
            getInstance().isParametersListAvailable()
        && navHelloFsDue(m_hello_fs_sent, navFsParamsJson()))
    {
        sendHello();
    }

    // P4A-07: on the v2 rising edge ask the FC for a 1 Hz SYSTEM_TIME
    // stream (the health event's tg/tb ride it; 0 when it never comes)
    if (m_v2_active && !m_sys_time_req)
    {
        m_sys_time_req = true;
        mavlinksdk::CMavlinkCommand::getInstance()
            .requestMessageEmit(MAVLINK_MSG_ID_SYSTEM_TIME);
    }
    else if (!m_v2_active) m_sys_time_req = false;

    // P2-10: {e:"health", bat, gps} at 1 Hz while a v2 package is loaded
    // P4A-07 (CLOCK.md T3): "tg"/"tb" are the FC's SYSTEM_TIME unix/boot
    // ms - journal comparison only, GPS is never a fleet clock source.
    // (0 until the FC streams SYSTEM_TIME.)
    if (m_v2_active && now >= m_health_next_us)
    {
        m_health_next_us = now + 1000000ULL;
        const mavlink_sys_status_t& ss =
            mavlinksdk::CVehicle::getInstance().getMsgSysStatus();
        const mavlink_gps_raw_int_t& gps =
            mavlinksdk::CVehicle::getInstance().getMSGGPSRaw();
        const mavlink_system_time_t& st =
            mavlinksdk::CVehicle::getInstance().getSystemTime();
        sendStatusField({{"e", "health"},
                         {"bat", (int) ss.battery_remaining},
                         {"gps", (int) gps.fix_type},
                         // P4A-10: the default nav speed for arrive_at
                         // gates (null while params are not in)
                         {"spd", navDefaultSpeedJson()},
                         {"tg", (int64_t) (st.time_unix_usec / 1000)},
                         {"tb", (int64_t) st.time_boot_ms}});
    }

    // ---- mission transfer watchdog + pending GCS map refresh. The SDK has
    //      no timeout of its own: a transfer that stops making progress
    //      (lost item, interleaved GCS) would block every later load/read.
    //      Adapter actions own their transfers (their deadlines cancel them).
    {
        mavlinksdk::CMavlinkWayPointManager& wm =
            mavlinksdk::CMavlinkWayPointManager::getInstance();
        bool adapter_owns, refresh_now = false, stalled = false,
             write_retry = false;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            adapter_owns = (m_active.kind != NavActionKind::NONE);
            // sim clock: same base as CMavlinkWayPointManager::getLastActivityMs
            const int64_t now_ms = (int64_t) (de::clock::simNowUsec() / 1000);
            if (adapter_owns)
            {
                // DE-0228: a live write that hears nothing from the FC for
                // 3 s is dead on the wire (count dropped, or the FC aborted
                // its half after unanswered item requests) - a fresh
                // MISSION_COUNT restarts the FC's upload inside the
                // action's own deadline
                write_retry = wm.isWriting() &&
                              now_ms - wm.getLastActivityMs() > 3000;
            }
            else if (wm.getState() != WAYPOINT_STATE_IDLE &&
                     now_ms - wm.getLastActivityMs() > 5000)
            {
                stalled = true;
                if (m_refresh_retries > 0)
                {
                    --m_refresh_retries;
                    m_refresh_wanted = true;
                }
            }
            else if (m_refresh_wanted &&
                     wm.getState() == WAYPOINT_STATE_IDLE)
            {
                m_refresh_wanted = false;
                refresh_now = true;
            }
        }
        if (write_retry)
        {
            wm.resendMissionCount();
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                      << "NavAdapter: mission upload stalled (no progress 3 s) - MISSION_COUNT re-sent"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            PLOG(plog::warning) << "NavAdapter: mission upload stalled - MISSION_COUNT re-sent";
        }
        if (stalled)
        {
            wm.cancel();
            std::cout << _ERROR_CONSOLE_BOLD_TEXT_
                      << "NavAdapter: mission transfer stalled (no progress 5 s) - cancelled"
                      << _NORMAL_CONSOLE_TEXT_ << std::endl;
            PLOG(plog::warning) << "NavAdapter: mission transfer stalled - cancelled";
        }
        if (refresh_now) CMissionManager::getInstance().reloadWayPoints();
    }

    // ---- external mission change: another GCS on its own telemetry link
    //      is invisible except for MISSION_CURRENT.total (ArduPilot sends
    //      the upload ACK / "Flight plan received" to the uploading link
    //      only). A count change we did not cause = foreign mission.
    {
        mavlinksdk::CVehicle& vehicle = mavlinksdk::CVehicle::getInstance();
        const bool fc_up = vehicle.isFCBConnected();
        // TASK-14: the memset-zero struct is fed until the first real
        // MISSION_CURRENT arrives - the watch must learn the real total,
        // never the zeroed one
        const bool mc_seen =
            vehicle.getMessageTime(MAVLINK_MSG_ID_MISSION_CURRENT) != 0;
        const mavlink_mission_current_t& cur =
            mavlinksdk::CMavlinkWayPointManager::getInstance().getMissionCurrent();
        const bool idle = mavlinksdk::CMavlinkWayPointManager::getInstance().getState()
                          == WAYPOINT_STATE_IDLE;
        bool external = false;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            // TASK-14: the FC link is back - whatever the mission did
            // while we were deaf re-learns as the new baseline, it is not
            // an "another GCS" change
            if (fc_up && !m_fcb_link_up)
                m_total_rebase_until_us = now + 3000000ULL;
            m_fcb_link_up = fc_up;
            external = navTotalWatchStep(
                m_total_watch, mc_seen, (int) cur.total,
                now < m_total_rebase_until_us || !idle, now);
        }
        if (external) onExternalMissionChange("count");
    }

    // ---- P2-09: the persistent guided behaviour (lease / max / pilot
    //      mode) plus the copter orbit streamer - runs whether or not an
    //      adapter action is in flight
    {
        const char* guided_why = nullptr;
        bool stream_now = false;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_guided.active)
            {
                const bool in_guided =
                    (vi.flying_mode == VEHICLE_MODE_GUIDED) ||
                    (vi.flying_mode == VEHICLE_MODE_GUIDED_NO_GPS);
                if (in_guided) m_guided.mode_seen = true;
                guided_why = navGuidedEndReason(
                    now, m_guided.lease_deadline_us, m_guided.max_deadline_us,
                    m_guided.mode_seen, in_guided);
                // DE-Pilot switched to another operation or was disabled
                // by the operator: the plan behaviour hands over
                if (guided_why == nullptr &&
                    de::fcb::depilot::CDEPilotManager::getInstance()
                        .getCurrentOperation() != DEPILOT_OP_MISSION_GUIDED)
                    guided_why = "depilot";
                if (guided_why == nullptr &&
                    m_guided.kind == "orbit" &&
                    vi.vehicle_type != VEHICLE_TYPE_PLANE &&
                    vi.vehicle_type != VEHICLE_TYPE_VTOL &&
                    now >= m_guided.next_stream_us)
                {
                    m_guided.next_stream_us = now + 500000ULL;  // 2 Hz
                    stream_now = true;
                }
            }
        }
        if (guided_why != nullptr) endGuided(guided_why);
        else if (stream_now)       streamOrbitTarget();
    }

    // ---- P4B-11: the owned copter hold - confirm on GUIDED, re-pin once
    //      when settled (or after 3 s), end on a takeover. A "gcs" end is
    //      raised synchronously by onGcsTakeover from the parser; only
    //      "mode" and "depilot" are detected here. Runs before the action
    //      block so a HOLD/UPLOAD_START completes AFTER the hold is owned
    {
        bool hold_confirm = false;
        bool hold_repin = false;
        const char* hold_why = nullptr;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            const bool in_owned_hold_mode =
                (vi.flying_mode == m_hold.hold_mode);
            if (m_hold.requested && !m_hold.active && in_owned_hold_mode)
            {
                hold_confirm = true;
            }
            else if (m_hold.active)
            {
                hold_why = navHoldEndReason(
                    in_owned_hold_mode,
                    dp_mgr.getCurrentOperation() == DEPILOT_OP_MISSION_HOLD,
                    false);
                if (hold_why == nullptr)
                {
                    if (m_hold.pin_pending)
                    {
                        // BUG-P4B11: a pin deferred while a mission
                        // transfer window was open - retry every tick;
                        // pinHoldTarget re-defers if still busy
                        hold_repin = true;
                    }
                    else
                    {
                        const mavlink_global_position_int_t& pos =
                            mavlinksdk::CVehicle::getInstance()
                                .getMsgGlobalPositionInt();
                        const double speed_ms =
                            std::sqrt((double) pos.vx * pos.vx +
                                      (double) pos.vy * pos.vy) / 100.0;
                        const int64_t since_confirm_ms =
                            (int64_t) ((now - m_hold.t_confirm_us) / 1000ULL);
                        if (navHoldRepinDue(speed_ms, since_confirm_ms,
                                            m_hold.repinned))
                        {
                            m_hold.repinned = true;
                            hold_repin = true;
                        }
                    }
                }
            }
        }
        if (hold_confirm) confirmHold();
        if (hold_repin)
        {
            double alt;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                alt = m_hold.req_alt_m;
            }
            pinHoldTarget(alt);
        }
        if (hold_why != nullptr) endHold(hold_why);
    }

    bool timed_out = false;
    bool arm_timeout = false;            // P4B-09: armed report never arrived
    bool arm_done = false;               // P4B-09: FC reported armed
    bool auto_missing = false;           // GOTO{auto}: seq reached, AUTO never reported
    bool hold_done = false;
    bool goto_done = false;              // GOTO{auto}: seq seen + AUTO now reported
    bool upstart_goto_done = false;      // UPLOAD_START phase 3, same rule
    bool goto_resend = false;
    bool goto_resend_auto = false;
    int goto_seq = -1;
    bool guided_confirm = false;         // GUIDED mode entered -> start
    bool upstart_hold_done = false;      // UPLOAD_START phase 0 -> begin upload
    bool upstart_hold_timeout = false;   // hold never confirmed in 3 s
    bool upstart_timeout = false;        // whole-action deadline in flight
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_active.kind == NavActionKind::NONE) return;

        const bool goto_wait = (m_active.kind == NavActionKind::GOTO) ||
                               (m_active.kind == NavActionKind::UPLOAD_START &&
                                m_active.phase == 3);
        if (now > m_active.deadline_us)
        {
            timed_out = true;
            upstart_timeout = (m_active.kind == NavActionKind::UPLOAD_START);
            arm_timeout = (m_active.kind == NavActionKind::ARM);
            auto_missing = goto_wait && m_active.goto_seq_seen;
        }
        else if (goto_wait && m_active.goto_seq_seen &&
                 vi.flying_mode == VEHICLE_MODE_AUTO)
        {
            if (m_active.kind == NavActionKind::GOTO) goto_done = true;
            else upstart_goto_done = true;
        }
        else if ((m_active.kind == NavActionKind::HOLD ||
                  m_active.kind == NavActionKind::MODE) &&
                 m_active.expect_mode != -1 &&
                 vi.flying_mode == m_active.expect_mode)
        {
            // P2-10: MODE completes on the same mode-report confirm HOLD uses
            hold_done = true;
        }
        else if (m_active.kind == NavActionKind::GUIDED &&
                 vi.flying_mode == VEHICLE_MODE_GUIDED)
        {
            // P2-09: the mode change confirmed - start the behaviour
            guided_confirm = true;
        }
        else if (m_active.kind == NavActionKind::ARM && vi.is_armed)
        {
            // P4B-09: the FC reported armed - the arm took effect
            arm_done = true;
        }
        else if (m_active.kind == NavActionKind::UPLOAD_START &&
                 m_active.phase == 0)
        {
            if (vi.flying_mode == m_active.expect_mode)
            {
                // hold confirmed - start the upload now
                m_active.ms_hold =
                    (int64_t) ((now - m_active.t_hold_us) / 1000ULL);
                m_active.phase = 1;
                m_active.t_upload_us = now;
                upstart_hold_done = true;
            }
            else if (now > m_active.sub_deadline_us)
            {
                upstart_hold_timeout = true;
            }
        }
        else if ((m_active.kind == NavActionKind::GOTO ||
                  (m_active.kind == NavActionKind::UPLOAD_START &&
                   m_active.phase == 3)) &&
                 (m_active.goto_resent == false) &&
                 (now > m_active.goto_resend_at))
        {
            m_active.goto_resent = true;
            goto_resend = true;
            goto_seq = m_active.goto_seq;
            goto_resend_auto = m_active.goto_need_auto &&
                               (vi.flying_mode != VEHICLE_MODE_AUTO);
        }
    }

    if (goto_done)
    {
        finishAction(true, "");
        return;
    }
    if (upstart_goto_done)
    {
        completeUploadStart();
        return;
    }

    if (upstart_hold_timeout)
    {
        failUploadStart("hold mode not confirmed");
        return;
    }

    if (upstart_hold_done)
    {
        // FC is holding - swap the mission now
        Json_de items;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            items = m_active.items;
        }
        startSegmentUpload(items);
        return;
    }

    if (goto_resend)
    {
        if (goto_resend_auto) sendVehicleMode(VEHICLE_MODE_AUTO);
        mavlinksdk::CMavlinkCommand::getInstance().setCurrentMission(goto_seq);
    }

    if (hold_done)
    {
        finishAction(true, "");
        return;
    }

    if (arm_done)
    {
        finishAction(true, "");
        return;
    }

    if (guided_confirm)
    {
        startGuidedBehaviour();
        return;
    }

    if (timed_out)
    {
        if (upstart_timeout)
        {
            failUploadStart(auto_missing ? "AUTO mode not confirmed" : "timeout");
            return;
        }
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_active.kind == NavActionKind::GUIDED)
                m_guided = NavGuidedState();   // GUIDED never confirmed
        }
        // return the waypoint manager to IDLE so a stale transfer cannot
        // eat the next action's replies
        mavlinksdk::CMavlinkWayPointManager::getInstance().cancel();
        finishAction(false,
                     auto_missing ? "AUTO mode not confirmed"
                     : arm_timeout ? "arm not confirmed (FC refused)"
                     : "timeout");
    }
}
