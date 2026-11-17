#ifndef NAV_ADAPTER_LOGIC_H_
#define NAV_ADAPTER_LOGIC_H_

/**
 * @file nav_adapter_logic.hpp
 * @brief pure helpers for the NAV_ADAPTER (TASK-P2-04): wire item compare,
 *  action validation and deadline math. No MAVLink SDK, no module state -
 *  nav_adapter.cpp converts mavlink_mission_item_int_t <-> NavItemNorm at
 *  the boundary.
 *
 * Wire item form (PROTOCOL.md, 6540 NAV_ADAPTER_ACTION):
 *   {"c": <MAV_CMD>, "ft": <MAV_FRAME>, "mv": [p1,p2,p3,p4,lat,lng,alt]}
 *   lat/lng in degrees, alt in metres. Seq on the FC is (index + 1); seq 0
 *   is the synthesized home item and is NEVER compared.
 *
 * Compare tolerances (FC may normalize what it stores):
 *   - command: exact
 *   - frame: exact, except MAV_FRAME_MISSION(2) -> MAV_FRAME_GLOBAL(0),
 *     which AP_Mission applies to items whose location is unused (RTL,
 *     DO_*). SITL-verified.
 *   - params 1..4: |a-b| <= 1e-4, except the per-command params the FC
 *     provably rewrites (navParamRelaxed, SITL findings documented there)
 *   - x/y (lat/lng): within NAV_XY_TOLERANCE_E7 degE7 — AP_Mission stores
 *     coordinates through a float32, so degE7 ints above 2^24 (~1.7 deg)
 *     lose up to ~32 units of precision on the round trip
 *   - z (alt): |a-b| <= 0.01 m
 */

#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
using Json_de = nlohmann::json;

namespace de
{
namespace fcb
{
namespace mission
{

// normalized comparison form: lat/lng already in degE7 integers
struct NavItemNorm
{
    int      c = 0;             // MAV_CMD
    int      ft = 0;            // MAV_FRAME
    double   p[4] = {0,0,0,0};  // params 1..4
    int64_t  x = 0;             // lat, degE7
    int64_t  y = 0;             // lng, degE7
    double   z = 0;             // alt, metres
};

constexpr double  NAV_PARAM_TOLERANCE   = 1e-4;
constexpr double  NAV_ALT_TOLERANCE     = 0.01;
// degE7: float32 round-trip inside AP_Mission can lose ~32 units (2^24
// mantissa on a ~3.5e8 value); 64 covers two round trips with margin
constexpr int64_t NAV_XY_TOLERANCE_E7   = 64;

enum class NavActionKind
{
    NONE,
    LOAD,
    CHECK,
    GOTO,
    HOLD,
    UPLOAD_START,                      // P2-08: hold -> upload -> start
    GUIDED,                            // P2-09: waiting GUIDED mode confirm
    MODE,                              // P2-10: explicit mode change
    ARM                                // P4B-09: non-forced arm confirm
};

/**
 * @brief frame compare: AP_Mission normalizes MAV_FRAME_MISSION (2) to
 *  MAV_FRAME_GLOBAL (0) when storing an item whose location is unused
 *  (e.g. NAV_RTL, DO_*). SITL-verified on copter.
 */
inline bool navFrameEqual (const int expected, const int actual)
{
    return (expected == actual) || (expected == 2 && actual == 0);
}

/**
 * @brief wire params whose value the FC provably rewrites on storage —
 *  skip their equality check. Every entry MUST carry the SITL evidence.
 *
 *  MAV_CMD_NAV_WAYPOINT (16), param2 (acceptance radius):
 *      copter drops it - wire 5.0 reads back 0.0 (SITL quad, P2-04).
 *  MAV_CMD_NAV_LOITER_TIME (19), param3 (loiter radius):
 *      wire 0 reads back 1.0 - AP writes its default turn radius.
 *  MAV_CMD_NAV_LAND (21), param4 (yaw direction):
 *      wire 0 reads back 1.0 - mission_item_to_mavlink always emits
 *      loiter_ccw ? -1 : 1 (SITL copter, PL-09 readback mismatch seq 4).
 */
inline bool navParamRelaxed (const int command, const int param_index)
{
    switch (command)
    {
    case 16: // MAV_CMD_NAV_WAYPOINT
        return param_index == 1;
    case 19: // MAV_CMD_NAV_LOITER_TIME
        return param_index == 2;
    case 21: // MAV_CMD_NAV_LAND
        return param_index == 3;
    default:
        return false;
    }
}

/// wire item {"c","ft","mv[7]"} -> normalized (degE7 x/y)
inline NavItemNorm navNormFromWire (const int c, const int ft, const Json_de& mv)
{
    NavItemNorm n;
    n.c = c;
    n.ft = ft;
    for (int i = 0; i < 4; ++i) n.p[i] = mv[i].get<double>();
    n.x = (int64_t) llround(mv[4].get<double>() * 1e7);
    n.y = (int64_t) llround(mv[5].get<double>() * 1e7);
    n.z = mv[6].get<double>();
    return n;
}

inline bool navItemEqual (const NavItemNorm& expected, const NavItemNorm& actual)
{
    if (expected.c != actual.c) return false;
    if (!navFrameEqual(expected.ft, actual.ft)) return false;
    for (int i = 0; i < 4; ++i)
        if (!navParamRelaxed(expected.c, i) &&
            std::fabs(expected.p[i] - actual.p[i]) > NAV_PARAM_TOLERANCE) return false;
    if (std::llabs(expected.x - actual.x) > NAV_XY_TOLERANCE_E7) return false;
    if (std::llabs(expected.y - actual.y) > NAV_XY_TOLERANCE_E7) return false;
    if (std::fabs(expected.z - actual.z) > NAV_ALT_TOLERANCE) return false;
    return true;
}

/**
 * @brief compare read-back FC items against the expected wire items.
 * @param expected normalized wire items, index i has FC seq (i+1)
 * @param actual   read-back items keyed by FC seq (seq 0 = home, skipped)
 * @return 0 on match; the 1-based seq of the first mismatch; -1 when an
 *  expected seq is missing (or extra trailing items exist)
 */
inline int navFindMismatch (const std::vector<NavItemNorm>& expected,
                            const std::map<int, NavItemNorm>& actual)
{
    for (int i = 0; i < (int) expected.size(); ++i)
    {
        const int seq = i + 1;
        const auto it = actual.find(seq);
        if (it == actual.end()) return -1;
        if (!navItemEqual(expected[i], it->second)) return seq;
    }
    // extra items beyond the package are a mismatch too (stale tail)
    for (const auto& kv : actual)
        if (kv.first > (int) expected.size()) return -1;
    return 0;
}

// =============================================================== P2-09
// guided behaviours (goto | orbit) flown in GUIDED mode under a lease

/// end reason for e:"guided" {"state":"ended","why":...}; nullptr = keep
/// going. A pilot mode change wins over lease/max expiry - the pilot is
/// in control and no on_end policy is applied for "mode".
inline const char* navGuidedEndReason (const uint64_t now_us,
                                       const uint64_t lease_deadline_us,
                                       const uint64_t max_deadline_us,
                                       const bool mode_seen,
                                       const bool in_guided_mode)
{
    if (mode_seen && !in_guided_mode) return "mode";
    if (now_us > lease_deadline_us)   return "lease";
    if (now_us > max_deadline_us)     return "max";
    return nullptr;
}

constexpr double NAV_EARTH_RADIUS_M = 6371000.0;

/// haversine ground distance, metres
inline double navDistanceM (const double lat1_deg, const double lng1_deg,
                            const double lat2_deg, const double lng2_deg)
{
    const double r1 = lat1_deg * M_PI / 180.0, r2 = lat2_deg * M_PI / 180.0;
    const double dlat = r2 - r1;
    const double dlng = (lng2_deg - lng1_deg) * M_PI / 180.0;
    const double a = std::sin(dlat / 2) * std::sin(dlat / 2) +
                     std::cos(r1) * std::cos(r2) *
                     std::sin(dlng / 2) * std::sin(dlng / 2);
    return 2.0 * NAV_EARTH_RADIUS_M * std::asin(std::sqrt(a));
}

/// initial bearing from->to in degrees (0 = north, clockwise positive)
inline double navBearingDeg (const double from_lat, const double from_lng,
                             const double to_lat,   const double to_lng)
{
    const double r1 = from_lat * M_PI / 180.0, r2 = to_lat * M_PI / 180.0;
    const double dlng = (to_lng - from_lng) * M_PI / 180.0;
    const double y = std::sin(dlng) * std::cos(r2);
    const double x = std::cos(r1) * std::sin(r2) -
                     std::sin(r1) * std::cos(r2) * std::cos(dlng);
    double b = std::atan2(y, x) * 180.0 / M_PI;
    if (b < 0.0) b += 360.0;
    return b;
}

/// the point on a circle of radius_m around the centre at bearing_deg
/// (bearing 0 = due north of the centre, bearing grows clockwise)
inline void navOrbitPoint (const double center_lat, const double center_lng,
                           const double radius_m, const double bearing_deg,
                           double& lat_deg, double& lng_deg)
{
    const double d  = radius_m / NAV_EARTH_RADIUS_M;   // angular distance
    const double b  = bearing_deg * M_PI / 180.0;
    const double r1 = center_lat * M_PI / 180.0;
    const double g1 = center_lng * M_PI / 180.0;
    const double r2 = std::asin(std::sin(r1) * std::cos(d) +
                                std::cos(r1) * std::sin(d) * std::cos(b));
    const double g2 = g1 + std::atan2(std::sin(b) * std::sin(d) * std::cos(r1),
                                      std::cos(d) - std::sin(r1) * std::sin(r2));
    lat_deg = r2 * 180.0 / M_PI;
    lng_deg = g2 * 180.0 / M_PI;
}

/// lead angle in degrees: the arc a vehicle flying tangentially at
/// speed_ms on a circle of radius_m covers in lead_s seconds
inline double navOrbitLeadDeg (const double radius_m, const double speed_ms,
                               const double lead_s)
{
    if (radius_m <= 0.0) return 0.0;
    return (speed_ms * lead_s / radius_m) * (180.0 / M_PI);
}

/// the streamed orbit target bearing for a copter: the vehicle's own
/// bearing from the centre advanced by the lead angle - the vehicle
/// chases the point and keeps flying at ~speed_ms, clockwise
inline double navOrbitTargetBearingDeg (const double center_lat, const double center_lng,
                                        const double radius_m,
                                        const double veh_lat, const double veh_lng,
                                        const double speed_ms, const double lead_s)
{
    return std::fmod(navBearingDeg(center_lat, center_lng, veh_lat, veh_lng) +
                     navOrbitLeadDeg(radius_m, speed_ms, lead_s), 360.0);
}


// action names accepted on 6540 (a-field)
inline bool navActionKnown (const std::string& a)
{
    return (a == "load") || (a == "check") || (a == "goto")
        || (a == "hold") || (a == "unload") || (a == "upload_start")
        || (a == "guided") || (a == "lease") || (a == "guided_end")
        || (a == "mode")                         // P2-10
        || (a == "upload") || (a == "preflight") || (a == "arm");  // P4B-09
}

/// deadline budget per action, milliseconds
inline int navActionDeadlineMs (const std::string& a)
{
    if (a == "load" || a == "check" ||
        a == "upload")       return 30000;   // P4B-09: upload is load-only
    if (a == "upload_start") return 20000;   // P2-08: hold + upload + start
    if (a == "guided")       return 5000;    // P2-09: GUIDED mode entry
    if (a == "mode")         return 5000;    // P2-10: mode report confirm
    if (a == "arm")          return 8000;    // P4B-09: FC arm confirm window
    return 3000; // goto / hold and any short action
}

/// per-item transfer allowance on top of the base budget: the base
/// covers ~20 items; a longer mission gets this much more per item
/// (a 54-item survey re-upload took ~22 s on a loaded SITL host)
constexpr int NAV_ITEM_ALLOWANCE_MS = 500;
constexpr int NAV_ITEMS_IN_BASE     = 20;

/// deadline budget for a transfer action carrying n_items mission items
inline int navActionDeadlineMs (const std::string& a, const size_t n_items)
{
    const int base = navActionDeadlineMs(a);
    if (!(a == "load" || a == "check" || a == "upload" || a == "upload_start"))
        return base;
    const int extra = (int) n_items - NAV_ITEMS_IN_BASE;
    return base + (extra > 0 ? extra * NAV_ITEM_ALLOWANCE_MS : 0);
}

/**
 * @brief validate a NAV_ADAPTER_ACTION "ms" payload.
 * @return "" when valid; a short reason string otherwise.
 */
inline std::string navActionValidate (const Json_de& cmd)
{
    if (!cmd.is_object()) return "not an object";
    if (!cmd.contains("a") || !cmd["a"].is_string()) return "missing 'a'";
    const std::string a = cmd["a"].get<std::string>();
    if (!cmd.contains("id") || !cmd["id"].is_number_integer()) return "missing 'id'";

    if (a == "load" || a == "check" || a == "upload_start" || a == "upload")
    {
        if (!cmd.contains("items") || !cmd["items"].is_array()) return "missing 'items'";
        int i = 0;
        for (const Json_de& it : cmd["items"])
        {
            const std::string path = "items[" + std::to_string(i++) + "]";
            if (!it.is_object()) return path + " not an object";
            if (!it.contains("c") || !it["c"].is_number_integer()) return path + " bad 'c'";
            if (!it.contains("ft") || !it["ft"].is_number_integer()) return path + " bad 'ft'";
            if (!it.contains("mv") || !it["mv"].is_array() || it["mv"].size() != 7)
                return path + " 'mv' must be 7 numbers";
            for (int k = 0; k < 7; ++k)
                if (!it["mv"][k].is_number()) return path + " 'mv' must be 7 numbers";
        }
        // P4B-09: "upload" is load-only - same items, no start/fail fields
        if (a != "upload_start") return "";

        // P2-08: seq the new mission starts at (>=1), fail policy on
        // any error: "rtl" (default) sets RTL, "hold" keeps the hold.
        if (!cmd.contains("start") || !cmd["start"].is_number_integer())
            return "missing 'start'";
        if (cmd["start"].get<int>() < 1) return "'start' must be >= 1";
        if (cmd["start"].get<int>() > (int) cmd["items"].size())
            return "'start' beyond items";
        if (cmd.contains("fail"))
        {
            if (!cmd["fail"].is_string()) return "bad 'fail'";
            const std::string f = cmd["fail"].get<std::string>();
            if (f != "rtl" && f != "hold") return "'fail' must be rtl|hold";
        }
        return "";
    }

    if (a == "goto")
    {
        if (!cmd.contains("seq") || !cmd["seq"].is_number_integer()) return "missing 'seq'";
        if (cmd["seq"].get<int>() < 1) return "'seq' must be >= 1";
        return "";
    }

    // P2-10: explicit mode change {a:"mode", id, m:"rtl"|"land"|"loiter"}
    // ("loiter" maps to the vehicle's hold mode - rover/boat HOLD)
    if (a == "mode")
    {
        if (!cmd.contains("m") || !cmd["m"].is_string()) return "missing 'm'";
        const std::string m = cmd["m"].get<std::string>();
        if (m != "rtl" && m != "land" && m != "loiter")
            return "'m' must be rtl|land|loiter";
        return "";
    }

    // P2-09: guided goto/orbit. {k,lat,lng,alt,r,max_s,lease_s,on_end}
    if (a == "guided")
    {
        if (!cmd.contains("k") || !cmd["k"].is_string()) return "missing 'k'";
        const std::string k = cmd["k"].get<std::string>();
        if (k != "goto" && k != "orbit") return "'k' must be goto|orbit";
        if (!cmd.contains("lat") || !cmd["lat"].is_number()) return "missing 'lat'";
        if (!cmd.contains("lng") || !cmd["lng"].is_number()) return "missing 'lng'";
        if (!cmd.contains("alt") || !cmd["alt"].is_number()) return "missing 'alt'";
        if (k == "orbit" &&
            (!cmd.contains("r") || !cmd["r"].is_number() ||
             cmd["r"].get<double>() <= 0.0))
            return "'orbit' needs 'r' > 0";
        if (!cmd.contains("max_s") || !cmd["max_s"].is_number())
            return "missing 'max_s'";
        const double max_s = cmd["max_s"].get<double>();
        if (max_s < 1.0 || max_s > 3600.0) return "'max_s' must be 1..3600";
        if (cmd.contains("lease_s") &&
            (!cmd["lease_s"].is_number() ||
             cmd["lease_s"].get<double>() < 1.0 ||
             cmd["lease_s"].get<double>() > 60.0))
            return "'lease_s' must be 1..60";
        if (!cmd.contains("on_end")) return "missing 'on_end'";
        const Json_de& oe = cmd["on_end"];
        if (oe.is_object())
        {
            if (!oe.contains("seq") || !oe["seq"].is_number_integer() ||
                oe["seq"].get<int>() < 1)
                return "'on_end.seq' must be an integer >= 1";
        }
        else if (oe.is_string())
        {
            const std::string e = oe.get<std::string>();
            if (e == "hold")
            {
                // hold leaves the vehicle without a mission backstop -
                // allowed only for short behaviours
                if (max_s > 60.0) return "on_end 'hold' requires max_s <= 60";
            }
            else if (e != "rtl") return "'on_end' must be {seq}|rtl|hold";
        }
        else return "bad 'on_end'";
        return "";
    }

    // P4B-09: launch preflight query {a:"preflight", id, min_bat?}
    if (a == "preflight")
    {
        if (cmd.contains("min_bat") &&
            (!cmd["min_bat"].is_number() ||
             cmd["min_bat"].get<double>() < 0.0 ||
             cmd["min_bat"].get<double>() > 100.0))
            return "'min_bat' must be 0..100";
        return "";
    }

    // P4B-09: arm-only, never forced, never disarms via this action
    if (a == "arm")
    {
        if (cmd.contains("arm") &&
            (!cmd["arm"].is_boolean() || !cmd["arm"].get<bool>()))
            return "this action can only arm";
        if (cmd.contains("disarm") &&
            (!cmd["disarm"].is_boolean() || cmd["disarm"].get<bool>()))
            return "this action can only arm";
        if (cmd.contains("force") &&
            (!cmd["force"].is_boolean() || cmd["force"].get<bool>()))
            return "arm is never forced";
        return "";
    }

    if (a == "hold" || a == "unload" ||
        a == "lease" || a == "guided_end") return "";

    return "unknown action '" + a + "'";
}

/**
 * @brief may "load" swap the FC mission in this state? "" = allowed,
 *  otherwise the rejection text.
 *
 *  - AUTO: the FC is flying its mission table -> never swap it.
 *  - DE-Pilot active (any FC mode): DE is flying the drone - DE-Pilot is
 *    the higher-level mode above the AP mode (a plan's guided behaviour
 *    runs as DEPILOT_OP_MISSION_GUIDED, operator operations likewise).
 *  - a guided behaviour still starting (GUIDED requested, DE-Pilot not yet
 *    engaged) counts as executing too.
 *  - anything else, including plain GUIDED with no plan: allowed.
 */
inline std::string navLoadBlockReason (const bool in_auto,
                                       const bool guided_behaviour_active,
                                       const bool depilot_active)
{
    if (in_auto) return "switch out of AUTO before loading";
    if (depilot_active)
        return "DE-Pilot is flying the drone - disable it before loading";
    if (guided_behaviour_active)
        return "a guided plan behaviour is running - end it before loading";
    return "";
}

// =============================================================== P4B-09
// controlled launch: load-only upload, preflight query, non-forced arm

constexpr int NAV_GPS_FIX_3D = 3;    // GPS_RAW_INT.fix_type >= 3 = 3D fix

// EKF_STATUS_REPORT.flags bits (MAV_ESTIMATOR_*, kept literal - this
// header stays MAVLink-free)
constexpr uint32_t NAV_EKF_VELOCITY  = (1u << 1) | (1u << 2);  // VEL_HORIZ|VEL_VERT
constexpr uint32_t NAV_EKF_POS_HORIZ = (1u << 3) | (1u << 4);  // POS_HORIZ_REL|ABS
constexpr uint32_t NAV_EKF_POS_VERT  = (1u << 5) | (1u << 6);  // POS_VERT_ABS|AGL

/**
 * @brief inputs for the launch preflight decision (navPreflightReasons).
 *  The adapter fills it from the live vehicle snapshot; the function is
 *  pure and returns every failed check's reason, in check order.
 */
struct NavPreflightInput
{
    bool     fcb_link = false;        // use_fcb - the FC heartbeat link is up
    bool     armed = false;
    bool     flying = false;
    bool     ready_to_arm = false;    // the FC's own prearm checks passed
    int      gps_fix = 0;             // GPS_RAW_INT.fix_type
    uint32_t ekf_flags = 0;           // EKF_STATUS_REPORT.flags; 0 = no
                                      // report yet - not a defect by itself
    int      bat_pct = -1;            // SYS_STATUS.battery_remaining, -1 unknown
    int      min_bat = 60;            // op launch_min_bat, percent
    bool     home_set = false;
    bool     depilot_operator = false;   // DE-Pilot runs an operator operation
    bool     guided_behaviour = false;   // a plan guided behaviour owns the FC
    bool     mission_transfer = false;
    int      fs_gcs = -1;                // FS_GCS_ENABLE / FS_GCS_ENABL;
                                         // -1 = the param is not read yet
    int      fs_thr = -1;                // FS_THR_ENABLE / THR_FAILSAFE
    int      fs_batt_low = -1;           // BATT_FS_LOW_ACT
    int      fs_batt_crt = -1;           // BATT_FS_CRT_ACT
};

/**
 * @brief launch preflight (P4B-09 condition 5): every reason the vehicle
 *  may not launch now, in check order. Empty = cleared to arm.
 */
inline std::vector<std::string> navPreflightReasons (const NavPreflightInput& in)
{
    std::vector<std::string> reasons;
    if (!in.fcb_link)                 reasons.push_back("fcb link down");
    if (in.armed)                     reasons.push_back("vehicle already armed");
    if (in.flying)                    reasons.push_back("vehicle flying");
    if (!in.ready_to_arm)             reasons.push_back("prearm checks failing");
    if (in.gps_fix < NAV_GPS_FIX_3D)  reasons.push_back("gps fix < 3D");
    if (in.ekf_flags != 0)
    {
        // an EKF_STATUS_REPORT that never arrived is not a defect by
        // itself (the prearm check covers a dead estimator)
        if ((in.ekf_flags & NAV_EKF_VELOCITY) != NAV_EKF_VELOCITY)
            reasons.push_back("ekf velocity");
        if ((in.ekf_flags & NAV_EKF_POS_HORIZ) == 0)
            reasons.push_back("ekf pos horiz");
        if ((in.ekf_flags & NAV_EKF_POS_VERT) == 0)
            reasons.push_back("ekf pos vert");
    }
    // an unread battery level is a defect: an unknown level cannot be
    // proven above min_bat
    if (in.bat_pct < 0)               reasons.push_back("battery level unknown");
    else if (in.bat_pct < in.min_bat) reasons.push_back("battery below launch_min_bat");
    if (!in.home_set)                 reasons.push_back("home not set");
    if (in.depilot_operator)          reasons.push_back("depilot active");
    if (in.guided_behaviour)          reasons.push_back("a guided plan behaviour is running");
    if (in.mission_transfer)          reasons.push_back("mission transfer in progress");
    // D4: the paged-upload window leaves the vehicle with no mission
    // backstop - ArduPilot's FS_GCS_ENABLE is the only protection, so a
    // disabled GCS failsafe refuses the launch
    if (in.fs_gcs == 0)               reasons.push_back("gcs failsafe disabled");
    return reasons;
}

/**
 * @brief launch preflight warnings (D4): degraded but not refusing.
 *  An unverified GCS failsafe, a disabled RC failsafe, or no battery
 *  failsafe action at all. Reported next to the reasons.
 */
inline std::vector<std::string> navPreflightWarns (const NavPreflightInput& in)
{
    std::vector<std::string> warn;
    if (in.fs_gcs < 0)
        warn.push_back("gcs failsafe not verified");
    if (in.fs_thr == 0)
        warn.push_back("rc failsafe disabled");
    if (in.fs_batt_low == 0 && in.fs_batt_crt == 0)
        warn.push_back("battery failsafe disabled");
    return warn;
}

// =============================================================== TASK-13
// the "mode" status gate: a freshly started process reports the
// memset-zero ANDRUAV_VEHICLE_INFO (mode 0, disarmed, not flying) until
// the first real FC HEARTBEAT fills it. de_comm kept running across our
// restart, so that zeroed snapshot counts as a genuine disarm - no
// "mode" status may leave before the first heartbeat. The gate starts
// "never sent" so the first post-heartbeat report is exactly one
// snapshot.

/// last reported {mode,armed,flying,dp,do} tuple; all -1 = never sent
struct NavModeGate
{
    int mode   = -1;
    int armed  = -1;
    int flying = -1;
    int dp     = -1;
    int dop    = -1;
};

/// any "mode" snapshot allowed? only once this process received an FC
///  HEARTBEAT (CVehicle::getMessageTime(MAVLINK_MSG_ID_HEARTBEAT) != 0)
inline bool navModeStatusReady (const bool fc_heartbeat_seen)
{
    return fc_heartbeat_seen;
}

/// record a tuple about to be reported (sendModeStatus) so the tick's
///  diff does not send it again
inline void navModeStatusSent (NavModeGate& g, const int mode, const int armed,
                               const int flying, const int dp, const int dop)
{
    g.mode = mode; g.armed = armed; g.flying = flying;
    g.dp = dp;     g.dop = dop;
}

/// tick decision: heartbeat seen AND the tuple differs from the last
///  report (a never-sent tuple always differs -> exactly one snapshot
///  after the first heartbeat); records the tuple when due
inline bool navModeStatusDue (NavModeGate& g, const bool fc_heartbeat_seen,
                              const int mode, const int armed, const int flying,
                              const int dp, const int dop)
{
    if (!navModeStatusReady(fc_heartbeat_seen)) return false;
    if (mode == g.mode && armed == g.armed && flying == g.flying &&
        dp == g.dp && dop == g.dop) return false;
    navModeStatusSent(g, mode, armed, flying, dp, dop);
    return true;
}

/**
 * @brief MISSION_CURRENT.total watcher - detects a mission another GCS wrote
 *  over its own telemetry link (the only broadcast trace ArduPilot leaves).
 *  msg_seen: a real MISSION_CURRENT has reached this process
 *  (CVehicle::getMessageTime(MAVLINK_MSG_ID_MISSION_CURRENT) != 0) - until
 *  then `total` is the memset-zero struct and must never be learned
 *  (TASK-14). relearn: a transfer of ours is running / just ended, first
 *  sight, or the FC link just came back.
 *  A new count must hold still for stable_us (ArduPilot grows the count
 *  WHILE the other GCS uploads) before it counts as an external change.
 *  Returns true when an external change is confirmed.
 */
struct NavTotalWatch
{
    int      known = -1;
    int      pending = -1;
    uint64_t pending_since_us = 0;
};

inline bool navTotalWatchStep (NavTotalWatch& w, const bool msg_seen,
                               const int total, const bool relearn,
                               const uint64_t now_us,
                               const uint64_t stable_us = 2000000ULL)
{
    if (!msg_seen) return false;   // TASK-14: never learn the zeroed struct
    if (w.known < 0 || relearn)
    {
        w.known = total;
        w.pending = -1;
        return false;
    }
    if (total == w.known)
    {
        w.pending = -1;
        return false;
    }
    if (total != w.pending)
    {
        w.pending = total;
        w.pending_since_us = now_us;
        return false;
    }
    if (now_us - w.pending_since_us >= stable_us)
    {
        w.known = total;
        w.pending = -1;
        return true;
    }
    return false;
}

// =============================================================== P4B-11
// the owned copter hold: GUIDED with a pinned target, owned by DE-Pilot
// op 5 (DEPILOT_OP_MISSION_HOLD). The op ids are kept literal here -
// this header stays free of defines.hpp (which pulls in mavlink.h)

/// plan-owned DE-Pilot operations: 4 = mission guided behaviour,
/// 5 = mission hold
inline bool navDePilotPlanOwned (const int depilot_op)
{
    return (depilot_op == 4 /* DEPILOT_OP_MISSION_GUIDED */) ||
           (depilot_op == 5 /* DEPILOT_OP_MISSION_HOLD */);
}

/**
 * @brief 6541 "dp" flag: DE-Pilot flies the drone. A mission hold (op 5)
 *  reads plain GUIDED to an old de_comm - dp stays false for it so
 *  resume, GEN and allocation keep working; the new "do" field carries
 *  the real op.
 */
inline bool navDpFlag (const bool depilot_active, const int depilot_op)
{
    return depilot_active &&
           (depilot_op != 5 /* DEPILOT_OP_MISSION_HOLD */);
}

/**
 * @brief why an active copter hold ends; nullptr = keep holding.
 *  Precedence is mode > depilot > gcs:
 *  - "mode":    the FC left GUIDED without the adapter commanding it
 *               (pilot RC switch, GCS mode button, FC failsafe)
 *  - "depilot": DE-Pilot is no longer in op 5 (operator op, or disabled)
 *  - "gcs":     a GCS guided point or a joystick engage arrived (the
 *               parser sets gcs_input before applying the command)
 *  The adapter's own exits (goto/AUTO, upload_start phase 3, a guided
 *  behaviour, mode rtl/land) report "cmd" directly - they never reach
 *  this function.
 */
inline const char* navHoldEndReason (const bool in_guided,
                                     const bool op_is_hold,
                                     const bool gcs_input)
{
    if (!in_guided)  return "mode";
    if (!op_is_hold) return "depilot";
    if (gcs_input)   return "gcs";
    return nullptr;
}

/**
 * @brief the altitude a confirmed hold pins at: the altitude where the
 *  hold was REQUESTED, not where the FC happens to be when GUIDED is
 *  confirmed. (P4B-10 regression: an upload_start hold requested at
 *  82 m while the copter still descended pinned 75 m on the old code.)
 */
inline double navHoldTargetAlt (const double req_alt_m,
                                const double /*cur_alt_m*/)
{
    return req_alt_m;
}

/**
 * @brief re-pin due? The first pin happens at confirm; one re-pin fires
 *  when the vehicle has come to rest (ground speed < 0.5 m/s) or 3 s
 *  after confirm, whichever comes first. Bounds the pull-back after an
 *  AUTO cruise-in without depending on the FC's GUIDED-entry submode.
 */
inline bool navHoldRepinDue (const double speed_ms,
                             const int64_t since_confirm_ms,
                             const bool repinned)
{
    if (repinned) return false;
    return (speed_ms < 0.5) || (since_confirm_ms >= 3000);
}

/**
 * @brief does a hold takeover (why "mode"|"depilot"|"gcs") abort an
 *  in-flight upload_start? Only phases 0-2: the operator/pilot owns the
 *  vehicle, so the action fails WITHOUT its "fail" policy and phase 3
 *  (AUTO engage) is never entered. "cmd" is the adapter's own exit and
 *  never aborts.
 */
inline bool navUploadStartTakeover (const int phase, const std::string& why)
{
    if (phase < 0 || phase > 2) return false;
    return (why == "mode") || (why == "depilot") || (why == "gcs");
}

/**
 * @brief does the action kind+phase hold an FC mission-transfer window
 *  open, or sit immediately before one? While busy a guided
 *  MISSION_ITEM_INT must not be sent: the FC answers it with a
 *  MISSION_ACK addressed to DE that the waypoint manager cannot tell
 *  from the transfer's own ACK - it ends the upload early and the real
 *  transfer starves (BUG-P4B11, 2026-10-08 acceptance finding).
 *  LOAD/CHECK hold a window in every phase (0 write + 1 read-back).
 *  UPLOAD_START counts from phase 0: the segment write follows the hold
 *  confirm immediately, so a pin sent in the hold-wait can still land
 *  its ACK inside the write window. Phase 3 (AUTO engage) is free.
 */
inline bool navMissionTransferBusy (const NavActionKind kind,
                                    const int phase)
{
    switch (kind)
    {
        case NavActionKind::LOAD:
        case NavActionKind::CHECK:
            return true;
        case NavActionKind::UPLOAD_START:
            return phase <= 2;
        default:
            return false;
    }
}

// =============================================================== MP-0432
// D5 / B3 OD-2: the owned copter hold must always carry a bounded exit.
// Once de_mavlink is silent no later command can reach the FC, so the
// bound must already be armed when the hold starts:
//  - FS_GCS_ENABLE drives the FC's own telemetry-loss exit - a dead
//    de_mavlink or a dead FC link ends the hold inside the FC
//    (B3 cases 2-3, handled by ArduPilot param settings alone);
//  - the de_mavlink comm-loss failsafe (failsafe_on_comm_lost config)
//    covers the remaining hop - a dead de_comm with de_mavlink alive
//    (B3 case 1, de_mavlink drives the mode itself).

struct NavHoldBoundInput
{
    int  fs_gcs = -1;             // FS_GCS_ENABLE / FS_GCS_ENABL;
                                  // -1 = the param is not read yet
    bool comm_failsafe = false;   // failsafe_on_comm_lost armed
};

/// ArduPilot FS_GCS_ENABLE values whose action reaches RTL without
/// companion input: 1 RTL, 2/3 SmartRTL->RTL, 6 DO_LAND_START->RTL.
/// 4/5/7 still end the flight (land/brake) - bounded, but not "RTL".
inline bool navFsGcsRtl (const int fs_gcs)
{
    return (fs_gcs == 1) || (fs_gcs == 2) || (fs_gcs == 3) ||
           (fs_gcs == 6);
}

/**
 * @brief may an owned hold start? "" = a bounded exit is armed,
 *  otherwise the refusal text. A disabled FC failsafe refuses: nothing
 *  on the FC would end the hold once the companion goes silent.
 */
inline std::vector<std::string> navHoldBoundReasons (
    const NavHoldBoundInput& in)
{
    std::vector<std::string> reasons;
    if (in.fs_gcs == 0)
        reasons.push_back("gcs failsafe disabled - no bounded exit");
    return reasons;
}

/// bounded but degraded: reported next to the active status
inline std::vector<std::string> navHoldBoundWarns (
    const NavHoldBoundInput& in)
{
    std::vector<std::string> warn;
    if (in.fs_gcs < 0)
        warn.push_back("gcs failsafe not verified");
    else if ((in.fs_gcs > 0) && !navFsGcsRtl(in.fs_gcs))
        warn.push_back("gcs failsafe exit is not rtl");
    if (!in.comm_failsafe)
        warn.push_back("comm-loss failsafe off - a dead de_comm "
                       "leaves the hold unbounded");
    return warn;
}

/**
 * @brief DE-0190: the reply after a hold entry attempt. "" = the caller
 *  finishes ok; otherwise the rejection text - the bound-gate refusal
 *  (hold_deny) when this was a hold request, else the caller's
 *  fallback. DE-0191: hold_deny applies only while is_hold, so a stale
 *  refusal can never replace a mode error.
 */
inline std::string navHoldEntryReply (const bool hold_entered,
                                      const bool is_hold,
                                      const std::string& hold_deny,
                                      const std::string& fallback)
{
    if (hold_entered) return "";
    if (is_hold && !hold_deny.empty()) return hold_deny;
    return fallback;
}

/**
 * @brief DE-0193: is a fresh "hello" due for the fs report? The hello's
 *  "fs" object rides the FC failsafe params; once the param list is in,
 *  resend whenever the object differs from the last sent snapshot so a
 *  failsafe param edit (FS_GCS_ENABLE...) refreshes the READY surface.
 *  hello_fs_sent: the "fs" the last sendHello carried (null until one
 *  went out). fs_now: the current report - null while the param list is
 *  not in, and never due then.
 */
inline bool navHelloFsDue (const Json_de& hello_fs_sent, const Json_de& fs_now)
{
    return fs_now.is_object() && fs_now != hello_fs_sent;
}

}
}
}

#endif
