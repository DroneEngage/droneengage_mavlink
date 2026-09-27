#ifndef NAV_ADAPTER_H_
#define NAV_ADAPTER_H_

/**
 * @file nav_adapter.hpp
 * @brief CNavAdapter - the FC side of the Phase-2 Mission Supervisor
 *  (TASK-P2-04). Executes NAV_ADAPTER_ACTION (6540) intermodule commands
 *  from de_comm and reports NAV_ADAPTER_STATUS (6541).
 *
 *  One action is in flight at a time; further actions are queued (depth 1,
 *  then "busy"). Every action has a deadline; on timeout the waypoint
 *  manager is cancelled back to IDLE and a result ok:false is sent.
 *
 *  While m_v2_active the v1 servo-event gate logic in CMissionManager is
 *  switched off (early returns installed there).
 */

#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include <all/mavlink.h>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

#include "nav_adapter_logic.hpp"

namespace de
{
namespace fcb
{
namespace mission
{


enum class NavActionKind
{
    NONE,
    LOAD,
    CHECK,
    GOTO,
    HOLD
};

struct NavPendingAction
{
    NavActionKind kind = NavActionKind::NONE;
    int id = -1;
    uint64_t deadline_us = 0;          // monotonic µs
    int phase = 0;                     // LOAD: 0 writing, 1 reading back
    int goto_seq = -1;                 // GOTO target
    bool goto_resent = false;
    uint64_t goto_resend_at = 0;
    int expect_mode = -1;              // HOLD: andruav mode to observe
    std::vector<NavItemNorm> expected; // LOAD/CHECK compare set
    std::map<int, NavItemNorm> readback;
};

class CNavAdapter
{
    public:

        static CNavAdapter& getInstance()
        {
            static CNavAdapter instance;
            return instance;
        }

        CNavAdapter(CNavAdapter const&)            = delete;
        void operator=(CNavAdapter const&)         = delete;

    private:
        CNavAdapter() {}

    public:
        ~CNavAdapter() {}

    public:

        /// a v2 package owns the FC mission; v1 gate logic is off
        inline bool isV2Active () const { return m_v2_active; }
        void setV2Active (const bool active);

        /// number of FC items (seq 1..n) of the active v2 package, 0 = none
        inline int getV2ItemCount () const { return m_v2_count; }

        /// entry point for NAV_ADAPTER_ACTION (6540). Intermodule only.
        void handleActionMessage (const Json_de& cmd);

        /// scheduler hook: deadlines, goto resend, mode diff (each ~10ms)
        void onTick ();

        /// sent on module registration and in reply to unknown actions
        void sendHello ();

        /// mode/arm/flying snapshot - sent with hello on registration ack
        /// and on every change detected by onTick
        void sendModeStatus ();

        // ---- CFCBMain callback hooks. The bool hooks return true when the
        // event was consumed by an in-flight nav action (caller returns early).

        bool onMissionSaveFinished (const int& result, const std::string& result_msg);
        bool onWayPointReceived (const mavlink_mission_item_int_t& item);
        bool onWayPointsLoadingCompleted ();
        void onMissionCurrentChanged (const mavlink_mission_current_t& mission_current);
        void onWaypointReached (const int& seq);

    protected:

        void executeAction (const Json_de& cmd);
        void finishAction (const bool ok, const std::string& err);
        void rejectAction (const int id, const std::string& err);
        void startQueued ();

        void doLoad (const Json_de& cmd);
        void doCheck (const Json_de& cmd);
        void doGoto (const Json_de& cmd);
        void doHold (const Json_de& cmd);
        void doUnload (const Json_de& cmd);

        void sendStatusField (const Json_de& fields);
        void sendResult (const int id, const bool ok, const std::string& err);

        bool startReadback ();
        NavItemNorm navNormFromMavlink (const mavlink_mission_item_int_t& item) const;
        std::vector<NavItemNorm> navNormsFromWire (const Json_de& items) const;

    private:

        bool m_v2_active = false;
        int  m_v2_count  = 0;    // FC items of the active package (seq 1..n)

        std::mutex           m_mutex;
        NavPendingAction     m_active;
        std::deque<Json_de>  m_queue;          // at most NAV_QUEUE_MAX actions
        bool                 m_busy = false;   // a waypoint transfer is ours

        // last mode tuple sent on the status stream (diff detection)
        int  m_last_mode   = -1;
        int  m_last_armed  = -1;
        int  m_last_flying = -1;

        // last current/released seq sent on the status stream
        int  m_last_status_seq = -1;
        int  m_last_status_mm  = -1;
};

constexpr int NAV_QUEUE_MAX = 4;

}
}
}

#endif
