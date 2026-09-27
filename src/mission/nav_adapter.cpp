/**
 * @file nav_adapter.cpp
 * @brief CNavAdapter - FC-side executor of NAV_ADAPTER_ACTION (TASK-P2-04).
 */

#include <iostream>
#include <cmath>

#include <plog/Log.h>

#include <mavlink_command.h>
#include <mavlink_waypoint_manager.h>

#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/de_databus/messages.hpp"
#include "../de_common/de_databus/de_module.hpp"

#include "../defines.hpp"
#include "../fcb_main.hpp"
#include "../fcb_modes.hpp"

#include "nav_adapter.hpp"
#include "mission_manager.hpp"

using namespace de::fcb::mission;


// ---------------------------------------------------------------- outbound

void CNavAdapter::sendStatusField (const Json_de& fields)
{
    de::comm::CModule::getInstance().sendJMSG(std::string(), fields,
        TYPE_AndruavMessage_NAV_ADAPTER_STATUS, true);
}

void CNavAdapter::sendResult (const int id, const bool ok, const std::string& err)
{
    Json_de msg = {{"e", "result"}, {"id", id}, {"ok", ok}};
    if (err.empty() == false) msg["err"] = err;
    sendStatusField(msg);
}

void CNavAdapter::sendHello ()
{
    sendStatusField({{"e", "hello"}, {"ver", 1}});
}


// ---------------------------------------------------------------- api

void CNavAdapter::setV2Active (const bool active)
{
    if (m_v2_active == active) return;
    m_v2_active = active;
    PLOG(plog::info) << "NAV_ADAPTER: v2 " << (active ? "active" : "inactive");
    if (active == false)
    {
        m_v2_count = 0;
        // drop in-flight adapter state; the FC keeps its mission untouched
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active = NavPendingAction();
        m_queue.clear();
        m_busy = false;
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

    {
        std::lock_guard<std::mutex> lock(m_mutex);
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

    if (a == "load")        doLoad(cmd);
    else if (a == "check")  doCheck(cmd);
    else if (a == "goto")   doGoto(cmd);
    else if (a == "hold")   doHold(cmd);
    else if (a == "unload") doUnload(cmd);
}


void CNavAdapter::finishAction (const bool ok, const std::string& err)
{
    int id;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        id = m_active.id;
        m_active = NavPendingAction();
        m_busy = false;
    }
    sendResult(id, ok, err);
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

    // the FC mission may only be swapped outside AUTO/GUIDED
    if ((vi.flying_mode == VEHICLE_MODE_AUTO) ||
        (vi.flying_mode == VEHICLE_MODE_GUIDED) ||
        (vi.flying_mode == VEHICLE_MODE_GUIDED_NO_GPS))
    {
        rejectAction(id, "switch out of AUTO/GUIDED before loading");
        return;
    }

    if (mavlinksdk::CMavlinkWayPointManager::getInstance().getState()
            != WAYPOINT_STATE_IDLE)
    {
        rejectAction(id, "mission transfer in progress");
        return;
    }

    // build the FC map: seq 0 = synthesized home (shared with the v1 loader),
    // items[i] at seq i+1
    std::map<int, mavlink_mission_item_int_t> mission_map;
    mission_map.insert(std::make_pair(0, CMissionManager::makeHomeMissionItem()));

    const Json_de& items = cmd["items"];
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

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.kind = NavActionKind::LOAD;
        m_active.id = id;
        m_active.phase = 0;
        m_active.expected = navNormsFromWire(items);
        m_active.readback.clear();
        m_active.deadline_us = get_time_usec_monotonic() +
                               (uint64_t) navActionDeadlineMs("load") * 1000ULL;
    }

    // clear the v1 state; the v2 package owns the FC mission now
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
                               (uint64_t) navActionDeadlineMs("check") * 1000ULL;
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
        const uint64_t now = get_time_usec_monotonic();
        m_active.deadline_us = now + 3000000ULL;
        m_active.goto_resend_at = now + 1500000ULL;
    }

    if (to_auto && (vi.flying_mode != VEHICLE_MODE_AUTO))
    {
        uint32_t mode, custom_mode, custom_sub_mode;
        CFCBModes::getArduPilotMode(VEHICLE_MODE_AUTO, vi.vehicle_type,
                                    mode, custom_mode, custom_sub_mode);
        if (custom_mode != E_UNDEFINED_MODE)
            mavlinksdk::CMavlinkCommand::getInstance()
                .doSetMode(mode, custom_mode, custom_sub_mode);
    }

    mavlinksdk::CMavlinkCommand::getInstance().setCurrentMission(seq);

    // already there (no MISSION_CURRENT change will fire)
    if (cur_seq == seq)
    {
        finishAction(true, "");
    }
}


void CNavAdapter::doHold (const Json_de& cmd)
{
    const int id = cmd["id"].get<int>();
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();

    // copter & plane: LOITER; rover/boat: HOLD (VEHICLE_MODE_BRAKE maps
    // ROVER_MODE_HOLD for rovers)
    const int hold_mode =
        (vi.vehicle_type == VEHICLE_TYPE_ROVER || vi.vehicle_type == VEHICLE_TYPE_BOAT)
            ? VEHICLE_MODE_BRAKE
            : VEHICLE_MODE_LOITER;

    uint32_t mode, custom_mode, custom_sub_mode;
    CFCBModes::getArduPilotMode(hold_mode, vi.vehicle_type,
                                mode, custom_mode, custom_sub_mode);
    if (custom_mode == E_UNDEFINED_MODE)
    {
        rejectAction(id, "no hold mode for this vehicle type");
        return;
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.kind = NavActionKind::HOLD;
        m_active.id = id;
        m_active.expect_mode = hold_mode;
        m_active.deadline_us = get_time_usec_monotonic() + 3000000ULL;
    }

    if (vi.flying_mode == hold_mode)
    {
        finishAction(true, "");
        return;
    }

    mavlinksdk::CMavlinkCommand::getInstance()
        .doSetMode(mode, custom_mode, custom_sub_mode);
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
    NavPendingAction active;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_active.kind != NavActionKind::LOAD) return false;
        active = m_active;
    }

    if (result != MAV_MISSION_RESULT::MAV_MISSION_ACCEPTED)
    {
        finishAction(false, result_msg.empty() ? "fc rejected mission" : result_msg);
        return true;
    }

    // accepted: read back and compare
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_active.phase = 1;
        m_active.readback.clear();
    }
    startReadback();
    return true;
}

bool CNavAdapter::onWayPointReceived (const mavlink_mission_item_int_t& item)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if ((m_active.kind != NavActionKind::LOAD && m_active.kind != NavActionKind::CHECK)
        || m_active.phase != 1)
    {
        return false;
    }
    if (item.mission_type != MAV_MISSION_TYPE_MISSION) return true;
    if (item.seq != 0)   // seq 0 is the synthesized home - never compared
        m_active.readback[item.seq] = navNormFromMavlink(item);
    return true;
}

bool CNavAdapter::onWayPointsLoadingCompleted ()
{
    std::vector<NavItemNorm> expected;
    std::map<int, NavItemNorm> readback;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if ((m_active.kind != NavActionKind::LOAD && m_active.kind != NavActionKind::CHECK)
            || m_active.phase != 1)
        {
            return false;
        }
        expected = m_active.expected;
        readback = m_active.readback;
    }

    const int bad_seq = navFindMismatch(expected, readback);
    if (bad_seq == 0)
    {
        m_v2_active = true;
        m_v2_count  = (int) expected.size();
        finishAction(true, "");
    }
    else if (bad_seq == -1)
        finishAction(false, "readback item count mismatch");
    else
        finishAction(false, "readback mismatch at seq " + std::to_string(bad_seq));
    return true;
}

void CNavAdapter::onMissionCurrentChanged (const mavlink_mission_current_t& mission_current)
{
    bool done = false;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_active.kind == NavActionKind::GOTO &&
            mission_current.seq == m_active.goto_seq)
        {
            done = true;
        }
    }
    if (done) finishAction(true, "");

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
    const ANDRUAV_VEHICLE_INFO& vi =
        CFCBMain::getInstance().getAndruavVehicleInfo();
    m_last_mode   = vi.flying_mode;
    m_last_armed  = vi.is_armed ? 1 : 0;
    m_last_flying = vi.is_flying ? 1 : 0;
    sendStatusField({{"e", "mode"},
                     {"mode", vi.flying_mode},
                     {"armed", vi.is_armed},
                     {"flying", vi.is_flying}});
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
    if (vi.flying_mode != m_last_mode || armed != m_last_armed ||
        flying != m_last_flying)
    {
        sendModeStatus();
    }

    bool timed_out = false;
    bool hold_done = false;
    bool goto_resend = false;
    int goto_seq = -1;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_active.kind == NavActionKind::NONE) return;

        if (now > m_active.deadline_us)
        {
            timed_out = true;
        }
        else if (m_active.kind == NavActionKind::HOLD &&
                 m_active.expect_mode != -1 &&
                 vi.flying_mode == m_active.expect_mode)
        {
            hold_done = true;
        }
        else if (m_active.kind == NavActionKind::GOTO &&
                 (m_active.goto_resent == false) &&
                 (now > m_active.goto_resend_at))
        {
            m_active.goto_resent = true;
            goto_resend = true;
            goto_seq = m_active.goto_seq;
        }
    }

    if (goto_resend)
        mavlinksdk::CMavlinkCommand::getInstance().setCurrentMission(goto_seq);

    if (hold_done)
    {
        finishAction(true, "");
        return;
    }

    if (timed_out)
    {
        // return the waypoint manager to IDLE so a stale transfer cannot
        // eat the next action's replies
        mavlinksdk::CMavlinkWayPointManager::getInstance().cancel();
        finishAction(false, "timeout");
    }
}
