#ifndef FCB_DE_PILOT_YAW_LOGIC_H_
#define FCB_DE_PILOT_YAW_LOGIC_H_

/**
 * @file fcb_de_pilot_yaw_logic.hpp
 * @brief pure decisions for the DE-Pilot yaw-command faults (GL-0404
 *  B7). Primitives only - no MAVLink SDK, no module state;
 *  fcb_de_pilot_yaw_control.cpp reads the vehicle snapshot at the
 *  boundary (same pattern as fcb_de_pilot_tracking_logic.hpp).
 */

#include <cstdint>
#include <cmath>

namespace de
{
namespace fcb
{
namespace depilot
{

// wrap an angle in degrees into [0, 360)
inline double wrapAngleDeg (double deg)
{
    while (deg < 0.0) deg += 360.0;
    while (deg >= 360.0) deg -= 360.0;
    return deg;
}

// wrap an angle in radians into [0, 2*PI)
inline double wrapAngleRad (double rad)
{
    while (rad < 0.0) rad += 2.0 * M_PI;
    while (rad >= 2.0 * M_PI) rad -= 2.0 * M_PI;
    return rad;
}

// wrap a signed angle difference in radians into (-PI, PI]
inline double angleErrorRad (double error_rad)
{
    while (error_rad > M_PI) error_rad -= 2.0 * M_PI;
    while (error_rad < -M_PI) error_rad += 2.0 * M_PI;
    return error_rad;
}

/**
 * @brief resolve a yaw request to the absolute target heading in
 *  degrees. A relative request resolves once - at request time - to
 *  "heading at request + angle" (GL-0404 B7): the GUIDED command and
 *  the RC loop then steer one fixed heading and the angle is never
 *  added again. is_clockwise picks the sign of a relative turn; an
 *  absolute request keeps its angle.
 */
inline double resolveYawTargetDeg (const double angle_deg,
                                   const double heading_at_request_deg,
                                   const bool is_clockwise,
                                   const bool is_relative)
{
    if (!is_relative)
    {
        return wrapAngleDeg(angle_deg);
    }
    const double signed_angle = is_clockwise ? angle_deg : -angle_deg;
    return wrapAngleDeg(heading_at_request_deg + signed_angle);
}

/**
 * @brief the yaw rate the request asks for is the limit; a missing or
 *  non-positive rate falls back to the configured default (GL-0404 B7).
 */
inline double effectiveYawRateDeg (const double requested_rate_deg_s,
                                   const double default_rate_deg_s)
{
    return (requested_rate_deg_s > 0.0) ? requested_rate_deg_s
                                        : default_rate_deg_s;
}

/**
 * @brief a CONDITION_YAW command goes out once per accepted target, not
 *  on every 100 ms update cycle - each repeat would re-add a relative
 *  angle and spin the drone (GL-0404 B7).
 */
inline bool yawCommandDue (const bool already_sent)
{
    return !already_sent;
}

/**
 * @brief the yaw target is reached when the wrapped heading error is
 *  inside the configured deadband. Reaching it completes the yaw task;
 *  the task must not stay pending and block later queued operations
 *  (GL-0404 B6).
 */
inline bool yawTargetReached (const double angle_error_rad,
                              const double deadband_rad)
{
    return std::abs(angle_error_rad) < deadband_rad;
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_YAW_LOGIC_H_
