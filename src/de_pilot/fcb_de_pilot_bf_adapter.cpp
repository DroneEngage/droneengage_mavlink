#include "fcb_de_pilot_bf_adapter.hpp"

#ifdef DE_BETAFLIGHT

#include <cmath>
#include <cstdint>

#include <mavlink_sdk.h>
#include <vehicle.h>

#include "../betaflight/betaflight_capabilities.hpp"
#include "../betaflight/fcb_betaflight_control.hpp"
#include "../betaflight/fcb_betaflight_msp_link.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "fcb_de_pilot_altitude_logic.hpp"
#include "fcb_de_pilot_fc_adapter_logic.hpp"

namespace de
{
namespace fcb
{
namespace depilot
{

namespace
{

class CDEPilotBetaflightAdapter final : public IFCPilotAdapter
{
public:
    FCAdapterFeedback readFeedback () override
    {
        FCAdapterFeedback feedback;
        mavlinksdk::CVehicle &vehicle = mavlinksdk::CVehicle::getInstance();
        const uint64_t now_us = get_time_usec_monotonic();

        const mavlink_global_position_int_t &position =
            vehicle.getMsgGlobalPositionInt();
        const uint64_t position_time_us =
            vehicle.getMessageTime(MAVLINK_MSG_ID_GLOBAL_POSITION_INT);

        GlobalPositionAltitudeFields altitude_fields;
        altitude_fields.lat_degE7 = position.lat;
        altitude_fields.lon_degE7 = position.lon;
        altitude_fields.alt_msl_mm = position.alt;
        altitude_fields.relative_alt_mm = position.relative_alt;
        const HomeRelativeAltitudeReading altitude_reading =
            evaluateHomeRelativeAltitude(altitude_fields,
                                         position_time_us,
                                         now_us);
        feedback.altitude_m.value = altitude_reading.altitude_m;
        feedback.altitude_m.valid = altitude_reading.valid;
        feedback.altitude_m.sample_time_us = position_time_us;

        // Stock Betaflight does not provide a validated vertical-speed or
        // body-rate feedback on this path yet. MV-0074 owns that evidence;
        // zero fields in current MAVLink messages are not measurements.
        feedback.vertical_speed_ms = FCAdapterScalarFeedback();
        feedback.yaw_rate_rads = FCAdapterScalarFeedback();

        const mavlink_attitude_t &attitude = vehicle.getMsgAttitude();
        const uint64_t attitude_time_us =
            vehicle.getMessageTime(MAVLINK_MSG_ID_ATTITUDE);
        feedback.yaw_rad = fcAdapterScalarFeedback(
            attitude.yaw,
            attitude_time_us,
            now_us,
            std::isfinite(attitude.yaw));

        feedback.flow_x_rads = FCAdapterScalarFeedback();
        feedback.flow_y_rads = FCAdapterScalarFeedback();
        return feedback;
    }

    DepilotHoldHealth readHoldHealth () override
    {
        // Betaflight ANGLE control is not a horizontal position hold. The
        // manager admits VEHICLE_MODE_STABILIZE separately in the Betaflight
        // binary; these position-health flags stay honestly empty.
        return DepilotHoldHealth();
    }

    bool sendAttitudeDemand (const FCAttitudeDemand &demand) override
    {
        const betaflight::BetaflightControlConfig config = controlConfig();
        if (!controlConfigUsable(config))
        {
            m_control_session.releaseAttitudeControl();
            return false;
        }

        return m_control_session.sendAttitudeDemand(
            config, demand, readControlReadback(), frameWriter());
    }

    void releaseAttitudeControl () override
    {
        m_control_session.releaseAttitudeControl();
    }

    bool setArmed (const bool armed) override
    {
        const betaflight::BetaflightControlConfig config = controlConfig();
        if (!controlConfigUsable(config)) return false;

        return m_control_session.setArmed(
            armed, config, readControlReadback(), frameWriter());
    }

    bool setMode (const int andruav_mode, const int vehicle_type) override
    {
        (void)vehicle_type;
        if (andruav_mode != VEHICLE_MODE_STABILIZE)
        {
            return false;
        }

        const betaflight::BetaflightControlConfig config = controlConfig();
        if (!controlConfigUsable(config)) return false;

        return m_control_session.setAngleMode(
            true, config, readControlReadback(), frameWriter());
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

    void resetVerticalLoop () override
    {
    }

    void resetYawLoop () override
    {
    }

private:
    static betaflight::BetaflightControlConfig controlConfig ()
    {
        de::CConfigFile &config_file = de::CConfigFile::getInstance();
        return betaflight::betaflightControlConfigFromJson(
            config_file.GetConfigJSON());
    }

    static bool controlConfigUsable (
        const betaflight::BetaflightControlConfig &config)
    {
        return config.enabled && config.valid;
    }

    static betaflight::CBetaflightControlSession::FrameWriter frameWriter ()
    {
        return [](const std::vector<uint16_t> &channels_us) {
            return betaflight::CBetaflightMspLink::getInstance()
                .sendRcOverride(channels_us);
        };
    }

    static betaflight::BetaflightControlReadback readControlReadback ()
    {
        betaflight::BetaflightControlReadback readback;
        betaflight::CBetaflightMspLink &msp_link =
            betaflight::CBetaflightMspLink::getInstance();
        readback.link_connected = msp_link.isConnected();

        betaflight::MspStatus status;
        if (msp_link.readStatus(status) && status.arming_disable_valid)
        {
            readback.arming_disable_valid = true;
            readback.arming_disable_flags = status.arming_disable_flags;
        }

        mavlinksdk::CVehicle &vehicle = mavlinksdk::CVehicle::getInstance();
        const uint64_t now_us = get_time_usec_monotonic();
        const uint64_t heartbeat_time_us =
            vehicle.getMessageTime(MAVLINK_MSG_ID_HEARTBEAT);
        if (!fcAdapterSampleFresh(now_us, heartbeat_time_us))
        {
            return readback;
        }

        const mavlink_heartbeat_t &heartbeat = vehicle.getMsgHeartBeat();
        readback.armed =
            (heartbeat.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
        readback.angle_mode =
            heartbeat.custom_mode == betaflight::BETAFLIGHT_MODE_ANGLE;
        return readback;
    }

private:
    betaflight::CBetaflightControlSession m_control_session;
};

CDEPilotBetaflightAdapter g_betaflight_pilot_adapter;

} // namespace

IFCPilotAdapter &betaflightPilotAdapter ()
{
    return g_betaflight_pilot_adapter;
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // DE_BETAFLIGHT
