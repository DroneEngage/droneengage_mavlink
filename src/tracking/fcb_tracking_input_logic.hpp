#ifndef FCB_TRACKING_INPUT_LOGIC_H_
#define FCB_TRACKING_INPUT_LOGIC_H_

/**
 * @file fcb_tracking_input_logic.hpp
 * @brief pure decisions for the tracking input path (MV-0031): which
 *  1043/1044 fields are safe to consume, whether a status may overwrite
 *  the stored camera direction, and which tracker logic a vehicle type
 *  selects. Primitives only - no MAVLink SDK, no module state; the
 *  parser, the tracking manager and the tracker logics call these at
 *  the boundary and the unit test static_asserts the literals (same
 *  pattern as de_pilot/fcb_de_pilot_vehicle_logic.hpp).
 */

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_pilot/fcb_de_pilot_vehicle_logic.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace fcb
{
namespace tracking
{

// literals kept in sync with TrackingTarget_STATUS_* and
// TRACKING_CAMERA_DIRECTION_* in de_common/de_databus/messages.hpp by
// static_asserts in the test
constexpr int TRACKING_INPUT_STATUS_STOPPED = 3;    // TrackingTarget_STATUS_TRACKING_STOPPED
constexpr int TRACKING_INPUT_DIRECTION_DOWN = 3;    // TRACKING_CAMERA_DIRECTION_DOWN

/**
 * @brief the tracker logic a vehicle type drives. The DE-Pilot vehicle
 *  family supplies the mapping (MV-0039): every multirotor (copter
 *  family - TRI, QUAD incl. hexa/octo frames, HELI) uses the quad
 *  logic, the plane family uses the plane logic, and a family with no
 *  tracker behaviour (rover, boat, unsupported) selects no logic at
 *  all instead of falling onto the plane logic.
 */
enum TRACKING_LOGIC_SELECT
{
    TRACKING_LOGIC_QUAD = 0,
    TRACKING_LOGIC_PLANE,
    TRACKING_LOGIC_NONE
};

inline TRACKING_LOGIC_SELECT trackerLogicForVehicle (const int vehicle_type)
{
    switch (depilot::depilotVehicleFamily (vehicle_type))
    {
        case depilot::DEPILOT_FAMILY_COPTER:
            return TRACKING_LOGIC_QUAD;

        case depilot::DEPILOT_FAMILY_PLANE:
            return TRACKING_LOGIC_PLANE;

        default:
            return TRACKING_LOGIC_NONE;
    }
}

/**
 * @brief does the LOST debounce (TRACKING_LOST_HOLD_US in the tracking
 *  manager) apply to this session? Only the down camera on a copter
 *  holds a loss back: an attitude excursion there can push the mount's
 *  FOV past the target for a frame, and that flicker must not end the
 *  session. Every other mount and every other vehicle publishes LOST
 *  at once - e.g. a front-camera or plane session must not let the
 *  precision-landing gate read DETECTED for up to a second after a
 *  real loss. (MV-0035 review)
 */
inline bool trackingLostDebounceApplies (const int vehicle_type,
                                         const uint8_t tracking_camera_direction)
{
    return (trackerLogicForVehicle (vehicle_type) == TRACKING_LOGIC_QUAD) &&
           (tracking_camera_direction == TRACKING_INPUT_DIRECTION_DOWN);
}

/**
 * @brief may a 1044 status overwrite the stored camera direction? a
 *  STOPPED never does: CDEPilotTracking::stopTracking() reports the
 *  transition with a placeholder direction, and the mount the next
 *  track resolves must be the one in use before the stop.
 */
inline bool trackingStatusStoresCameraDirection (const int status)
{
    return status != TRACKING_INPUT_STATUS_STOPPED;
}

/**
 * @brief 1044 (TrackingTarget_STATUS): a int, b number, c bool - all
 *  REQUIRED on the wire. false -> ignore the message; a missing or
 *  mistyped field causes no state change instead of a json exception.
 */
inline bool trackingStatusMessageValid (const Json_de &cmd)
{
    return cmd.contains ("a") && cmd["a"].is_number_integer () &&
           cmd.contains ("b") && cmd["b"].is_number () &&
           cmd.contains ("c") && cmd["c"].is_boolean ();
}

/**
 * @brief 1043 (TrackingTargetLocation): x_ratio/yz_ratio of the first
 *  t[] item that carries numeric x and y. false -> send nothing: an
 *  empty array or items without y must not reach the tracker logic as
 *  fabricated zero deltas.
 */
inline bool trackingLocationFromMessage (const Json_de &cmd,
                                         double &x_ratio,
                                         double &yz_ratio)
{
    if (!cmd.contains ("t") || !cmd["t"].is_array ())
    {
        return false;
    }

    for (const auto &target_item : cmd["t"])
    {
        if (!target_item.is_object ()) continue;
        if (!target_item.contains ("x") || !target_item["x"].is_number ()) continue;
        if (!target_item.contains ("y") || !target_item["y"].is_number ()) continue;

        x_ratio = target_item["x"].get<double> ();
        yz_ratio = target_item["y"].get<double> ();
        return true;
    }

    return false;
}

} // namespace tracking
} // namespace fcb
} // namespace de

#endif // FCB_TRACKING_INPUT_LOGIC_H_
