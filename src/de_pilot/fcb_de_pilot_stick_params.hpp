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

AltHoldStickConfig altHoldStickConfig ();

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_STICK_PARAMS_H_
