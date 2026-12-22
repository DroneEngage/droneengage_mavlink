#ifndef FCB_DE_PILOT_BF_ADAPTER_H_
#define FCB_DE_PILOT_BF_ADAPTER_H_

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
