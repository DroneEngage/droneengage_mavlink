#ifndef FCB_DE_PILOT_FC_ADAPTER_H_
#define FCB_DE_PILOT_FC_ADAPTER_H_

/**
 * @file fcb_de_pilot_fc_adapter.hpp
 * @brief controller-independent DE-Pilot flight-controller adapter
 *  boundary (MV-0070). The common DE-Pilot operations speak in
 *  physical demands and explicit feedback units here. A controller
 *  family adapter owns the conversion to its wire protocol.
 *
 *  Demand sign conventions:
 *   - roll_angle_deg  > 0 rolls right, in degrees.
 *   - pitch_angle_deg > 0 pitches forward (nose down), in degrees.
 *   - climb_rate_ms   > 0 climbs, in metres/second.
 *   - yaw_rate_degs   > 0 turns clockwise, in degrees/second.
 *
 *  Feedback sign conventions:
 *   - altitude_m is home-relative height, positive up, in metres.
 *   - vertical_speed_ms is positive up, in metres/second.
 *   - yaw_rad is the heading in radians, positive clockwise from north.
 *   - yaw_rate_rads is positive clockwise, in radians/second.
 *   - flow_x_rads and flow_y_rads are optical-flow angular rates in
 *     radians/second in the controller body frame. A controller that
 *     has no usable flow input reports them invalid.
 *
 *  Every feedback scalar carries its own validity and receive/sample
 *  stamp. valid=false means the common logic must not use value.
 */

#include <cstdint>

#include "fcb_de_pilot_hold_logic.hpp"

namespace de
{
namespace fcb
{
namespace depilot
{

struct FCAdapterScalarFeedback
{
    double value = 0.0;
    bool valid = false;
    uint64_t sample_time_us = 0;
};

struct FCAdapterFeedback
{
    FCAdapterScalarFeedback altitude_m;
    FCAdapterScalarFeedback vertical_speed_ms;
    FCAdapterScalarFeedback yaw_rad;
    FCAdapterScalarFeedback yaw_rate_rads;
    FCAdapterScalarFeedback flow_x_rads;
    FCAdapterScalarFeedback flow_y_rads;
};

struct FCAttitudeDemand
{
    double roll_angle_deg = 0.0;
    double pitch_angle_deg = 0.0;
    double climb_rate_ms = 0.0;
    double yaw_rate_degs = 0.0;

    // The adapter may close a small controller-specific trim loop on
    // these rate errors. The demand itself stays in the physical units
    // above; the trim implementation is private to the adapter.
    bool close_vertical_loop = false;
    bool close_yaw_loop = false;
};

inline FCAttitudeDemand neutralFCAttitudeDemand ()
{
    return FCAttitudeDemand();
}

class IFCPilotAdapter
{
public:
    virtual ~IFCPilotAdapter() = default;

    virtual FCAdapterFeedback readFeedback () = 0;

    // Position-hold health is controller evidence, not a common-operation
    // decision. A controller without the evidence reports every flag false.
    virtual DepilotHoldHealth readHoldHealth () = 0;

    virtual bool sendAttitudeDemand (const FCAttitudeDemand &demand) = 0;
    virtual void releaseAttitudeControl () = 0;

    virtual bool setArmed (const bool armed) = 0;
    virtual bool setMode (const int andruav_mode, const int vehicle_type) = 0;

    // Family-specific navigation commands are optional capabilities.
    // An adapter without them returns false and the common operation
    // must not treat the command as sent.
    virtual bool sendGuidedAltitudeTarget (const double altitude_m,
                                           const bool takeoff) = 0;
    virtual bool sendGuidedYawTarget (const double heading_deg,
                                      const double rate_degs,
                                      const bool clockwise) = 0;

    virtual void resetVerticalLoop () = 0;
    virtual void resetYawLoop () = 0;
};

// The active adapter is installed by the module init path. Tests can
// install a test double with the same function. The default is a null
// adapter: all feedback invalid and every command refused.
void setFCPilotAdapter (IFCPilotAdapter *adapter);
void resetFCPilotAdapter ();
IFCPilotAdapter &fcPilotAdapter ();

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_FC_ADAPTER_H_
