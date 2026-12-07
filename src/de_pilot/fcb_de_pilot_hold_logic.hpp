#ifndef FCB_DE_PILOT_HOLD_LOGIC_H_
#define FCB_DE_PILOT_HOLD_LOGIC_H_

/**
 * @file fcb_de_pilot_hold_logic.hpp
 * @brief pure copter position-hold policy (MV-0063): which FC-native hold
 *  mode the position and optical-flow health allows. Primitives only - no
 *  MAVLink SDK, no module state; nav_adapter.cpp and
 *  fcb_de_pilot_manager.cpp fill DepilotHoldHealth at the boundary.
 */

namespace de
{
namespace fcb
{
namespace depilot
{

// literals kept in sync with ANDRUAV_UNIT_MODE in defines.hpp by
// static_asserts in fcb_de_pilot_manager.cpp and the unit test
constexpr int DEPILOT_HOLD_MODE_GUIDED         = 9;     // VEHICLE_MODE_GUIDED
constexpr int DEPILOT_HOLD_MODE_LOITER         = 10;    // VEHICLE_MODE_LOITER
constexpr int DEPILOT_HOLD_MODE_FLOWHOLD       = 29;    // VEHICLE_MODE_FLOWHOLD
constexpr int DEPILOT_HOLD_MODE_GUIDED_NO_GPS  = 1000;  // VEHICLE_MODE_GUIDED_NO_GPS
constexpr int DEPILOT_HOLD_MODE_NONE           = -1;

struct DepilotHoldHealth
{
    bool position_absolute = false;  // fresh ESTIMATOR_POS_HORIZ_ABS
    bool position_relative = false;  // fresh ESTIMATOR_POS_HORIZ_REL
    bool flow_sensor = false;        // healthy optical-flow input
};

struct DepilotFlowSensorEvidence
{
    bool sys_status_fresh = false;
    bool sys_status_present = false;
    bool sys_status_enabled = false;
    bool sys_status_healthy = false;
    bool flow_stream_fresh = false;
    bool horizontal_velocity = false;
    bool position_relative = false;
    bool position_absolute = false;
};

/**
 * @brief optical-flow health from the SYS_STATUS bit when the FC publishes
 *  it. A present but unhealthy bit is decisive: the stream/EKF fallback is
 *  only for a FC that does not advertise the optical-flow bit at all.
 */
inline bool depilotFlowSensorHealthy (const DepilotFlowSensorEvidence& evidence)
{
    const bool status_healthy = evidence.sys_status_fresh &&
                                evidence.sys_status_present &&
                                evidence.sys_status_enabled &&
                                evidence.sys_status_healthy;
    const bool status_advertised = evidence.sys_status_fresh &&
        (evidence.sys_status_present || evidence.sys_status_enabled ||
         evidence.sys_status_healthy);

    return status_healthy ||
        (!status_advertised && evidence.flow_stream_fresh &&
         evidence.horizontal_velocity && evidence.position_relative &&
         !evidence.position_absolute);
}

inline bool depilotHorizontalPositionHealthy (const DepilotHoldHealth& health)
{
    return health.position_absolute || health.position_relative;
}

/**
 * @brief is an FC mode allowed as a position hold under this health?
 *  FLOWHOLD is the optical-flow mode. LOITER and normal GUIDED need an
 *  absolute or relative horizontal position. GUIDED_NOGPS is attitude-only
 *  and is never a position-hold replacement.
 */
inline bool depilotHoldModeAllowed (const int flying_mode,
                                    const DepilotHoldHealth& health)
{
    switch (flying_mode)
    {
        case DEPILOT_HOLD_MODE_FLOWHOLD:
            return health.flow_sensor;

        case DEPILOT_HOLD_MODE_LOITER:
        case DEPILOT_HOLD_MODE_GUIDED:
            return depilotHorizontalPositionHealthy(health);

        case DEPILOT_HOLD_MODE_GUIDED_NO_GPS:
        default:
            return false;
    }
}

/**
 * @brief the copter mission-hold mode. With absolute position the existing
 *  GUIDED pinned-target hold stays in use. Without it, a healthy optical-
 *  flow sensor makes FLOWHOLD the primary no-GPS hold. GUIDED remains the
 *  fallback for a relative-position system without optical flow.
 */
inline int depilotCopterHoldMode (const DepilotHoldHealth& health)
{
    if (health.position_absolute) return DEPILOT_HOLD_MODE_GUIDED;
    if (health.flow_sensor)       return DEPILOT_HOLD_MODE_FLOWHOLD;
    if (health.position_relative) return DEPILOT_HOLD_MODE_GUIDED;
    return DEPILOT_HOLD_MODE_NONE;
}

/**
 * @brief health-aware DE-Pilot mode compatibility. ALT_HOLD, LAND and BRAKE
 *  do not promise a horizontal position hold, so they do not consume the
 *  horizontal-position gate. Modes outside the copter DE-Pilot set are
 *  refused here even when their sensors are healthy.
 */
inline bool depilotModeCompatibleWithHealth (const int flying_mode,
                                             const DepilotHoldHealth& health)
{
    switch (flying_mode)
    {
        case 7:   // VEHICLE_MODE_ALT_HOLD
        case 12:  // VEHICLE_MODE_LAND
        case 17:  // VEHICLE_MODE_BRAKE
            return true;

        case DEPILOT_HOLD_MODE_FLOWHOLD:
        case DEPILOT_HOLD_MODE_LOITER:
        case DEPILOT_HOLD_MODE_GUIDED:
            return depilotHoldModeAllowed(flying_mode, health);

        default:
            return false;
    }
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_HOLD_LOGIC_H_
