#ifndef FCB_DE_PILOT_HOLD_HEALTH_H_
#define FCB_DE_PILOT_HOLD_HEALTH_H_

/**
 * @file fcb_de_pilot_hold_health.hpp
 * @brief MAVLink boundary for DepilotHoldHealth: fresh EKF horizontal-
 *  position flags plus optical-flow health. The ArduPilot DE-Pilot adapter
 *  and the mission nav adapter read the same truth through this boundary.
 */

#include <cstdint>

#include <all/mavlink.h>
#include <vehicle.h>

#include "../de_common/helpers/helpers.hpp"
#include "fcb_de_pilot_hold_logic.hpp"

namespace de
{
namespace fcb
{
namespace depilot
{

constexpr uint64_t DEPILOT_HOLD_EKF_FRESH_US        = 2000000ULL;
constexpr uint64_t DEPILOT_HOLD_SYS_STATUS_FRESH_US = 2000000ULL;
constexpr uint64_t DEPILOT_HOLD_FLOW_FRESH_US       = 1000000ULL;

inline bool depilotFreshMessage (const mavlinksdk::CVehicle& vehicle,
                                 const uint16_t message_id,
                                 const uint64_t now_us,
                                 const uint64_t max_age_us)
{
    const uint64_t stamp = vehicle.getMessageTime(message_id);
    return stamp != 0 && now_us >= stamp &&
           (now_us - stamp) <= max_age_us;
}

inline DepilotHoldHealth depilotReadHoldHealth ()
{
    mavlinksdk::CVehicle& vehicle = mavlinksdk::CVehicle::getInstance();
    const uint64_t now_us = get_time_usec_monotonic();

    DepilotHoldHealth health;
    bool horizontal_velocity = false;
    if (depilotFreshMessage(vehicle, MAVLINK_MSG_ID_EKF_STATUS_REPORT,
                            now_us, DEPILOT_HOLD_EKF_FRESH_US))
    {
        const mavlink_ekf_status_report_t& ekf = vehicle.getEkf_status_report();
        horizontal_velocity =
            (ekf.flags & ESTIMATOR_VELOCITY_HORIZ) != 0;
        health.position_relative =
            (ekf.flags & ESTIMATOR_POS_HORIZ_REL) != 0;
        health.position_absolute =
            (ekf.flags & ESTIMATOR_POS_HORIZ_ABS) != 0;
    }

    const mavlink_sys_status_t& sys_status = vehicle.getMsgSysStatus();
    const uint32_t flow_bit = MAV_SYS_STATUS_SENSOR_OPTICAL_FLOW;

    DepilotFlowSensorEvidence flow_evidence;
    flow_evidence.sys_status_fresh =
        depilotFreshMessage(vehicle, MAVLINK_MSG_ID_SYS_STATUS,
                            now_us, DEPILOT_HOLD_SYS_STATUS_FRESH_US);
    flow_evidence.sys_status_present =
        (sys_status.onboard_control_sensors_present & flow_bit) != 0;
    flow_evidence.sys_status_enabled =
        (sys_status.onboard_control_sensors_enabled & flow_bit) != 0;
    flow_evidence.sys_status_healthy =
        (sys_status.onboard_control_sensors_health & flow_bit) != 0;
    flow_evidence.flow_stream_fresh =
        depilotFreshMessage(vehicle, MAVLINK_MSG_ID_OPTICAL_FLOW,
                            now_us, DEPILOT_HOLD_FLOW_FRESH_US) ||
        depilotFreshMessage(vehicle, MAVLINK_MSG_ID_OPTICAL_FLOW_RAD,
                            now_us, DEPILOT_HOLD_FLOW_FRESH_US);
    flow_evidence.horizontal_velocity = horizontal_velocity;
    flow_evidence.position_relative = health.position_relative;
    flow_evidence.position_absolute = health.position_absolute;

    // Some ArduPilot/SITL builds do not publish the optical-flow bit in
    // SYS_STATUS; only there a fresh flow stream plus the no-GPS relative-
    // position EKF state is the boundary evidence that the flow input is
    // healthy.
    health.flow_sensor = depilotFlowSensorHealthy(flow_evidence);

    return health;
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_HOLD_HEALTH_H_
