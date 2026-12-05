#ifndef FCB_DE_PILOT_STICK_PARAMS_H_
#define FCB_DE_PILOT_STICK_PARAMS_H_

/**
 * @file fcb_de_pilot_stick_params.hpp
 * @brief boundary layer for fcb_de_pilot_stick_mapping.hpp: fills
 *  AltHoldStickParams from the live FC parameters with the
 *  de_pilot.stick_mapping.* config keys as documented fallbacks and
 *  the compiled ArduPilot defaults underneath (GL-0404 C16 / MV-0042).
 */

#include "fcb_de_pilot_stick_mapping.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"

namespace de
{
namespace fcb
{
namespace depilot
{

/**
 * @brief the stick parameters as the connected FC reports them plus
 *  the DE-side trim bounds: FC parameter -> config fallback ->
 *  compiled default, in that order. Cheap to call once per update
 *  cycle.
 */
struct AltHoldStickConfig
{
    AltHoldStickParams stick_params; // FC-side mapping inputs
    double throttle_trim_max;        // bound on the throttle PID trim term, PWM
    double yaw_trim_max;             // bound on the yaw PID trim term, PWM
};

/**
 * @brief resolves the lean-angle limit from the FC parameters
 *  (MV-0054). ArduPilot 4.8 moved the limit under AC_AttitudeControl
 *  as ATC_ANGLE_MAX in degrees; the legacy top-level ANGLE_MAX on
 *  older firmware is centidegrees. A parameter the FC does not
 *  publish passes has=false and its value is ignored.
 *
 *  The FC constrains the parameter to 10..80 deg before it uses it
 *  (AC_AttitudeControl::lean_angle_max_cd / lean_angle_max_rad ->
 *  constrain_float(_angle_max_deg, AC_ATTITUDE_CONTROL_ANGLE_LIMIT_MIN,
 *  AC_ATTITUDE_CONTROL_ANGLE_LIMIT_MAX) = 10..80 on copter), so the
 *  resolved value is clamped the same way: the stick mapping must
 *  work against the limit the FC actually applies, not the raw
 *  parameter (MV-0055).
 */
inline double angleMaxDegFromFcParams (const bool has_atc_angle_max_deg,
                                       const double atc_angle_max_deg,
                                       const bool has_angle_max_cdeg,
                                       const double angle_max_cdeg,
                                       const double fallback_deg)
{
    double resolved_deg = fallback_deg;
    if (has_atc_angle_max_deg) resolved_deg = atc_angle_max_deg;
    else if (has_angle_max_cdeg) resolved_deg = angle_max_cdeg / 100.0;
    return std::clamp(resolved_deg, 10.0, 80.0);
}

inline bool readAngleMaxDegFromStickMappingConfig (const nlohmann::json &stick_mapping,
                                                   double &angle_max_deg)
{
    const auto angle_max_it = stick_mapping.find("angle_max_deg");
    if (angle_max_it == stick_mapping.end()) return false;
    angle_max_deg = angleMaxDegFromFcParams(
        false, 0.0, false, 0.0,
        angle_max_it->get<double>());
    return true;
}

AltHoldStickConfig altHoldStickConfig ();

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_STICK_PARAMS_H_
