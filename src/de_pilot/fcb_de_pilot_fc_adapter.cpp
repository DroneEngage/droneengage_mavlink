#include "fcb_de_pilot_fc_adapter.hpp"

namespace de
{
namespace fcb
{
namespace depilot
{

namespace
{

class CNullFCPilotAdapter final : public IFCPilotAdapter
{
public:
    FCAdapterFeedback readFeedback () override
    {
        return FCAdapterFeedback();
    }

    DepilotHoldHealth readHoldHealth () override
    {
        return DepilotHoldHealth();
    }

    bool sendAttitudeDemand (const FCAttitudeDemand &demand) override
    {
        (void)demand;
        return false;
    }

    void releaseAttitudeControl () override {}

    bool setArmed (const bool armed) override
    {
        (void)armed;
        return false;
    }

    bool setMode (const int andruav_mode, const int vehicle_type) override
    {
        (void)andruav_mode;
        (void)vehicle_type;
        return false;
    }

    bool sendGuidedAltitudeTarget (const double altitude_m,
                                   const bool takeoff) override
    {
        (void)altitude_m;
        (void)takeoff;
        return false;
    }

    bool sendGuidedYawTarget (const double heading_deg,
                              const double rate_degs,
                              const bool clockwise) override
    {
        (void)heading_deg;
        (void)rate_degs;
        (void)clockwise;
        return false;
    }

    void resetVerticalLoop () override {}
    void resetYawLoop () override {}
};

CNullFCPilotAdapter g_null_fc_pilot_adapter;
IFCPilotAdapter *g_fc_pilot_adapter = nullptr;

} // namespace

void setFCPilotAdapter (IFCPilotAdapter *adapter)
{
    g_fc_pilot_adapter = adapter;
}

void resetFCPilotAdapter ()
{
    g_fc_pilot_adapter = nullptr;
}

IFCPilotAdapter &fcPilotAdapter ()
{
    if (g_fc_pilot_adapter != nullptr) return *g_fc_pilot_adapter;
    return g_null_fc_pilot_adapter;
}

} // namespace depilot
} // namespace fcb
} // namespace de
