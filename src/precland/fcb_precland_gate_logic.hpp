#ifndef FCB_PRECLAND_GATE_LOGIC_H_
#define FCB_PRECLAND_GATE_LOGIC_H_

/**
 * @file fcb_precland_gate_logic.hpp
 * @brief pure decision for the LANDING_TARGET safety gate
 *  (CPreclandManager::fn_isGateOpen). Primitives only - no MAVLink SDK, no
 *  module state; fcb_precland_manager.cpp reads the vehicle/mission/tracker
 *  snapshot at the boundary and static_asserts the literals below (same
 *  pattern as mission_event_logic.hpp).
 */

#include <cstdint>
#include <vector>

namespace de
{
namespace fcb
{
namespace precland
{

// literals kept in sync with defines.hpp / the MAVLink enums by
// static_asserts in fcb_precland_manager.cpp and mission_manager.cpp
constexpr int PRECLAND_GATE_MODE_AUTO        = 5;   // VEHICLE_MODE_AUTO
constexpr int PRECLAND_GATE_MAV_CMD_NAV_LAND = 21;  // MAV_CMD_NAV_LAND

/**
 * @brief a known FC mission item qualifies the AUTO path only when it is a
 *  NAV_LAND; waypoint legs (and unknown/out-of-sync missions, which report
 *  no item) never do.
 */
inline bool preclandMissionItemIsLand (const int item_command)
{
    return item_command == PRECLAND_GATE_MAV_CMD_NAV_LAND;
}

/**
 * @brief the gate inputs, read once per PRECLAND_TARGET frame from the live
 *  module state. target_age_us / since_last_send_us are already differences
 *  against the same monotonic clock de_precland stamps captures with.
 */
struct PreclandGateInputs
{
    bool             enabled              = false;
    bool             armed                = false;
    int              flying_mode          = 0;
    std::vector<int> allowed_modes;
    bool             allow_auto_land      = true;
    bool             current_item_is_land = false;
    bool             tracker_controlling  = false;
    bool             position_valid       = false;
    int              n_tags               = 0;
    int              min_tags             = 1;
    int64_t          target_age_us        = 0;
    int64_t          max_target_age_us    = 300000;
    int64_t          since_last_send_us   = 0;
    int64_t          min_send_interval_us = 100000;
};

struct PreclandGateDecision
{
    bool        open            = false; // emit LANDING_TARGET
    const char* reason          = "";    // reject text ("" when open / throttled)
    bool        counted_reject  = false; // a real rejection: latches the reason
                                         // and counts; the send-rate throttle
                                         // is silent by design
    bool        auto_land       = false; // opened through the AUTO land-item path
};

/**
 * @brief the §C3 gate, same check order and reasons as the live manager.
 *  The allowed_modes check has one escape: allow_auto_land + AUTO + the
 *  FC's current mission item is a NAV_LAND -> open (v2 missions fly a
 *  `nav: land` step as an FC mission in AUTO). Any other mode failure stays
 *  "flight mode not allowed", so allow_auto_land:false reproduces the old
 *  gate exactly.
 */
inline PreclandGateDecision preclandGateDecision (const PreclandGateInputs& in)
{
    if (!in.enabled) return {false, "precland disabled", true, false};
    if (!in.armed)   return {false, "vehicle disarmed", true, false};

    bool mode_allowed = false;
    for (const int m : in.allowed_modes)
    {
        if (in.flying_mode == m)
        {
            mode_allowed = true;
            break;
        }
    }

    bool auto_land = false;
    if (!mode_allowed)
    {
        if (in.allow_auto_land && (in.flying_mode == PRECLAND_GATE_MODE_AUTO))
        {
            if (!in.current_item_is_land)
                return {false, "auto mode, current item not a land", true, false};
            auto_land = true;
        }
        else
        {
            return {false, "flight mode not allowed", true, false};
        }
    }

    // Mutual exclusion: two controllers must never drive the vehicle at once.
    if (in.tracker_controlling)  return {false, "tracker actively controlling", true, false};
    if (!in.position_valid)      return {false, "position_valid false", true, false};
    if (in.n_tags < in.min_tags) return {false, "insufficient tags fused", true, false};
    if (in.target_age_us > in.max_target_age_us)
                                 return {false, "stale target", true, false};

    // Rate limiting is a normal throttle, not a failure: de_precland already
    // publishes at its own send_hz and this is only a backstop. Counting it
    // would drown the reject counter and latch a misleading gate reason.
    if (in.since_last_send_us < in.min_send_interval_us)
                                 return {false, "", false, false};

    return {true, "", false, auto_land};
}

} // namespace precland
} // namespace fcb
} // namespace de

#endif
