#ifndef FCB_DE_PILOT_BF_ADAPTER_H_
#define FCB_DE_PILOT_BF_ADAPTER_H_

/**
 * @file fcb_de_pilot_bf_adapter.hpp
 * @brief Betaflight implementation of the DE-Pilot flight-controller
 *  adapter feedback and control path (MV-0074, MV-0075). The common
 *  de_pilot source glob feeds both controller executables; this
 *  implementation compiles only under DE_BETAFLIGHT.
 */

#include "fcb_de_pilot_fc_adapter.hpp"

namespace de
{
namespace fcb
{
namespace depilot
{

#ifdef DE_BETAFLIGHT
IFCPilotAdapter &betaflightPilotAdapter ();
#endif

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_BF_ADAPTER_H_
