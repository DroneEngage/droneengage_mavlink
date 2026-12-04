#ifndef FCB_DE_PILOT_TRACKING_LOGIC_H_
#define FCB_DE_PILOT_TRACKING_LOGIC_H_

/**
 * @file fcb_de_pilot_tracking_logic.hpp
 * @brief pure decisions for the DE-Pilot tracking safety rules (GL-0404
 *  A2-A4). Primitives only - no MAVLink SDK, no module state;
 *  fcb_de_pilot_tracking.cpp and fcb_de_pilot_manager.cpp read the
 *  vehicle/manager snapshot at the boundary and static_assert the literal
 *  below (same pattern as precland/fcb_precland_gate_logic.hpp).
 */

#include <cstdint>

namespace de
{
namespace fcb
{
namespace depilot
{

// literal kept in sync with DRONEENGAGE_PILOT_OPERATION in defines.hpp by
// a static_assert in fcb_de_pilot_manager.cpp
constexpr int TRACKING_STOP_OP_STABILIZATION = 2;   // DEPILOT_OP_STABILIZATION

/**
 * @brief may a tracking operation start at all? the vehicle must be armed
 *  and in the air; nothing in the tracking path may arm the motors, so a
 *  start request on a disarmed or landed vehicle is refused.
 */
inline bool trackingMayStart (const bool is_armed, const bool is_flying)
{
    return is_armed && is_flying;
}

/**
 * @brief may a camera detection auto-engage tracking? only when the
 *  operator enabled auto_enable_on_detection AND tracking may start at
 *  all - a detection on a disarmed or landed drone does nothing.
 */
inline bool trackingDetectionMayAutoStart (const bool auto_enable_on_detection,
                                           const bool is_armed,
                                           const bool is_flying)
{
    return auto_enable_on_detection && trackingMayStart (is_armed, is_flying);
}

/**
 * @brief did the tracking stream time out? now_us and
 *  last_tracking_update_us share the same monotonic clock in
 *  microseconds; timeout_us is in microseconds (GL-0404 A4: the old code
 *  compared milliseconds with the microsecond timeout, which made the
 *  real timeout 5000 seconds instead of 5).
 */
inline bool trackingTimedOut (const int64_t now_us,
                              const int64_t last_tracking_update_us,
                              const int64_t timeout_us)
{
    if (last_tracking_update_us <= 0) return false;
    return (now_us - last_tracking_update_us) > timeout_us;
}

struct TrackingStopDecision
{
    int  next_operation;    // DEPILOT_OP_* the manager falls back to
    bool allow_rc_control;  // RC override state after the fallback
};

/**
 * @brief what the manager does when tracking stops (timeout, target lost,
 *  stopped): fall back to STABILIZATION and give RC control back to the
 *  operator (GL-0404 A3).
 */
inline TrackingStopDecision trackingStoppedFallback ()
{
    return {TRACKING_STOP_OP_STABILIZATION, true};
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_TRACKING_LOGIC_H_
