#ifndef FCB_DE_PILOT_AP_ADAPTER_H_
#define FCB_DE_PILOT_AP_ADAPTER_H_

/**
 * @file fcb_de_pilot_ap_adapter.hpp
 * @brief ArduPilot implementation of the DE-Pilot flight-controller
 *  adapter (MV-0070). The common de_pilot source glob feeds both
 *  controller executables; this implementation compiles only under
 *  DE_ARDUPILOT.
 */

#include "fcb_de_pilot_fc_adapter.hpp"

namespace de
{
namespace fcb
{
namespace depilot
{

#ifdef DE_ARDUPILOT
IFCPilotAdapter &ardupilotPilotAdapter ();
#endif

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_AP_ADAPTER_H_
