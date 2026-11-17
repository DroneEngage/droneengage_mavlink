#ifndef NAV_ADAPTER_H_
#define NAV_ADAPTER_H_

/**
 * @file nav_adapter.hpp
 * @brief CNavAdapter - the FC side of the Phase-2 Mission Supervisor
 *  (TASK-P2-04). Executes NAV_ADAPTER_ACTION (6540) intermodule commands
 *  from de_comm and reports NAV_ADAPTER_STATUS (6541).
 *
 *  One action is in flight at a time; further actions are queued (depth 4,
 *  NAV_QUEUE_MAX, then "busy"). Every action has a deadline; on timeout the waypoint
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


/**
 * @brief P2-09: the lease-guarded guided behaviour. Unlike a NavAction it
 *  is persistent (seconds to minutes), so it lives outside m_active -
 *  the "guided" action finishes with result ok the moment the behaviour
 *  starts; afterwards "lease" renews and "guided_end"/timers end it.
 */
struct NavGuidedState
{
    bool        active = false;
    int         id = -1;               // the "guided" action id
    std::string kind;                  // "goto" | "orbit"
    double      lat = 0, lng = 0;      // target / orbit centre, degrees
    double      alt = 0;               // metres
    double      radius_m = 0;          // orbit radius, metres
    int         max_s = 0;
    double      lease_s = 3.0;
    int         on_end_seq = -1;       // >= 1 -> AUTO + setCurrentMission
    bool        on_end_hold = false;   // neither seq nor hold -> RTL
    uint64_t    lease_deadline_us = 0; // last lease renewal + lease_s
    uint64_t    max_deadline_us = 0;   // start + max_s
    bool        mode_seen = false;     // GUIDED observed at least once -
                                       // only then does leaving it mean
                                       // "the pilot took over"
    // copter orbit streamer: next 2 Hz target + WPNAV_SPEED (m/s) read
    // once at start
    uint64_t    next_stream_us = 0;
    double      speed_ms = 5.0;
};

/**
 * @brief P4B-11: the owned copter hold. A plan hold on a copter stays
 *  GUIDED with a pinned target, owned by DE-Pilot op 5
 *  (DEPILOT_OP_MISSION_HOLD) once the FC reports GUIDED. Like
 *  NavGuidedState it lives outside m_active - the hold outlives the
 *  action that entered it until a mode change, a takeover or the
 *  adapter's own exit ends it.
 */
struct NavHoldState
{
    bool        requested = false;   // enterHold(GUIDED) seen, confirm pending
    bool        active = false;      // op 5 engaged and the target pinned
    double      req_alt_m = 0.0;     // relative_alt at REQUEST time
    uint64_t    t_confirm_us = 0;    // GUIDED-confirm stamp (re-pin base)
    bool        repinned = false;    // the one settle re-pin has fired
    bool        pin_pending = false; // pin deferred while a mission
                                     // transfer window was open
                                     // (BUG-P4B11) - the tick resends
                                     // it once the manager is IDLE
};

struct NavPendingAction
{
    NavActionKind kind = NavActionKind::NONE;
    int id = -1;
    uint64_t deadline_us = 0;          // monotonic µs
    // LOAD/CHECK: 0 writing, 1 reading back
    // UPLOAD_START: 0 waiting hold mode, 1 writing, 2 reading back,
    //               3 waiting current == goto_seq (AUTO engaged)
    int phase = 0;
    int goto_seq = -1;                 // GOTO target / UPLOAD_START start seq
    bool goto_resent = false;
    uint64_t goto_resend_at = 0;
    // GOTO{auto}/UPLOAD_START phase 3: ok needs current == goto_seq AND the
    // FC reporting AUTO (a refused mode change - e.g. "requires position" -
    // must fail the action, not leave the supervisor believing it runs)
    bool goto_need_auto = false;
    bool goto_seq_seen = false;
    int expect_mode = -1;              // HOLD/UPLOAD_START: andruav mode to observe
    std::vector<NavItemNorm> expected; // LOAD/CHECK/UPLOAD_START compare set
    std::map<int, NavItemNorm> readback;

    // UPLOAD_START (P2-08)
    Json_de  items;                    // wire items, kept for the deferred upload
    bool     fail_rtl = true;          // "fail":"hold" -> keep the hold
    uint64_t sub_deadline_us = 0;      // phase-0 hold-wait budget
    uint64_t t_hold_us = 0;            // phase start stamps for the
    uint64_t t_upload_us = 0;          // measured durations in the result
    uint64_t t_start_us = 0;
    int64_t  ms_hold = -1;
    int64_t  ms_upload = -1;
    int64_t  ms_start = -1;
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

        /// any mission write/clear de_mavlink itself performed: the next
        /// MISSION_CURRENT.total becomes the new baseline (not external)
        void noteOwnMissionWrite ();
        /**
         * @brief the FC mission was changed by another GCS (Mission Planner
         *  over telemetry): an unsolicited MISSION_ACK (proxy path) or a
         *  MISSION_CURRENT.total change (separate telemetry radio). Drops
         *  v2 ownership and the v1 DE plan, tells de_comm
         *  {e:"fc_mission_changed"} and refreshes the GCS map.
         */
        void onExternalMissionChange (const char* source);

        /// P4B-11: a GCS GuidedPoint or joystick engage from a
        ///  non-system sender with modes-control permission - ends an
        ///  active mission hold (why:"gcs") before the command applies
        void onGcsTakeover ();

    protected:

        void executeAction (const Json_de& cmd);
        void finishAction (const bool ok, const std::string& err,
                           const Json_de& extra = Json_de::object());
        void rejectAction (const int id, const std::string& err);
        void startQueued ();

        void doLoad (const Json_de& cmd);
        void doCheck (const Json_de& cmd);
        void doGoto (const Json_de& cmd);
        void doHold (const Json_de& cmd);
        void doUnload (const Json_de& cmd);
        void doUploadStart (const Json_de& cmd);   // P2-08
        void doGuided (const Json_de& cmd);        // P2-09
        void doLease (const Json_de& cmd);         // P2-09 (no queue)
        void doGuidedEnd (const Json_de& cmd);     // P2-09 (no queue)
        void doMode (const Json_de& cmd);          // P2-10
        void doPreflight (const Json_de& cmd);     // P4B-09 (read-only)
        void doArm (const Json_de& cmd);           // P4B-09 (never forced)

        /// P2-09: GUIDED confirmed - start the goto/orbit behaviour
        void startGuidedBehaviour ();
        /// P2-09: end the behaviour; on_end applies except for "mode"
        void endGuided (const char* why);
        /// P2-09: copter orbit - send the next 2 Hz circle target
        void streamOrbitTarget ();
        void sendGuidedStatus (const int id, const char* state,
                               const std::string& why = std::string(),
                               const std::string& note = std::string());

        void sendStatusField (const Json_de& fields);
        void sendResult (const int id, const bool ok, const std::string& err,
                         const Json_de& extra = Json_de::object());
        /// apply the upload_start fail policy (rtl | hold) before reporting
        void applyUploadStartFail ();
        /// phase 3 complete: report ok + the measured durations
        void completeUploadStart ();
        /// any upload_start failure: fail policy + result ok:false
        void failUploadStart (const std::string& err);

        bool startReadback ();
        /// wire items -> FC map (seq 0 = synthesized home, items[i] at i+1)
        std::map<int, mavlink_mission_item_int_t> navMissionMapFromWire (
            const Json_de& items) const;
        /// upload_start: clear v1 mission state + write the segment
        void startSegmentUpload (const Json_de& items);
        /// shared hold mode for this vehicle type (copter/plane: LOITER)
        int navHoldMode () const;
        /// enter the hold mode; a copter GUIDED hold is requested on
        ///  m_hold and confirmed (op 5 + pin) once the FC reports GUIDED
        bool enterHold (const int hold_mode);
        /// P4B-11: GUIDED confirmed - engage op 5 and pin at req_alt_m
        void confirmHold ();
        /// P4B-11: pin the hold target: current position at req_alt_m
        void pinHoldTarget (const double alt_m);
        /// P4B-11: end the hold - release op 5 (except "depilot") and
        ///  report {e:"hold", ended, why}; a takeover aborts an in-flight
        ///  upload_start without its fail policy
        void endHold (const char* why);
        /// send an andruav mode (VEHICLE_MODE_*) to the FC
        bool sendVehicleMode (const int andruav_mode);
        NavItemNorm navNormFromMavlink (const mavlink_mission_item_int_t& item) const;
        std::vector<NavItemNorm> navNormsFromWire (const Json_de& items) const;

    private:

        bool m_v2_active = false;
        int  m_v2_count  = 0;    // FC items of the active package (seq 1..n)
        Json_de m_hello_fs_sent = Json_de(nullptr); // DE-0193: the "fs" the
                                    // last hello carried - the tick resends
                                    // when the live params differ

        std::mutex           m_mutex;
        NavPendingAction     m_active;
        std::deque<Json_de>  m_queue;          // at most NAV_QUEUE_MAX actions
        bool                 m_busy = false;   // a waypoint transfer is ours

        NavGuidedState       m_guided;         // P2-09 persistent behaviour
        NavHoldState         m_hold;           // P4B-11 owned copter hold
        std::string          m_hold_deny;      // MP-0432: last enterHold
                                               // bound refusal (reject text)
        std::vector<std::string> m_hold_warns; // MP-0432: degraded-bound
                                               // warns for the active status

        // last mode tuple sent on the status stream (diff detection);
        // TASK-13: gated - nothing is sent before the first FC heartbeat
        NavModeGate m_mode_gate;
        // external mission-change watch (MISSION_CURRENT.total baseline)
        NavTotalWatch m_total_watch;           // MISSION_CURRENT.total baseline
        bool     m_fcb_link_up = false;        // TASK-14: reconnect edge -> relearn
        bool     m_refresh_wanted = false;     // read the FC mission for the GCS map
        int      m_refresh_retries = 0;        // one retry after a stalled read
        uint64_t m_total_rebase_until_us = 0;

        // last current/released seq sent on the status stream
        int  m_last_status_seq = -1;
        int  m_last_status_mm  = -1;

        // P2-10: e:"health" (bat pct + gps fix) at 1 Hz while v2 active
        uint64_t m_health_next_us = 0;
        bool     m_sys_time_req = false;  // P4A-07: SYSTEM_TIME requested this v2 session
};

constexpr int NAV_QUEUE_MAX = 4;

}
}
}

#endif
