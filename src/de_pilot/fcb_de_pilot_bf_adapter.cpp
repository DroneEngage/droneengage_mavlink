#include "fcb_de_pilot_bf_adapter.hpp"

#ifdef DE_BETAFLIGHT

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <mavlink_sdk.h>
#include <vehicle.h>

#include "../betaflight/betaflight_capabilities.hpp"
#include "../betaflight/fcb_betaflight_altitude.hpp"
#include "../betaflight/fcb_betaflight_control.hpp"
#include "../betaflight/fcb_betaflight_msp_link.hpp"
#include "../betaflight/fcb_betaflight_telemetry.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/de_platform/de_clock.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "fcb_de_pilot_bf_height_hold.hpp"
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
        betaflight::CBetaflightMspLink &msp_link =
            betaflight::CBetaflightMspLink::getInstance();
        const uint64_t now_us = de::clock::simNowUsec();

        betaflight::MspStatus status;
        const bool status_valid = msp_link.readStatus(status);
        const uint16_t sensor_mask = status_valid ? status.sensor_mask : 0;
        const bool gyro_present =
            (sensor_mask & betaflight::MSP_SENSOR_MASK_GYRO) != 0;
        const bool acc_present =
            (sensor_mask & betaflight::MSP_SENSOR_MASK_ACC) != 0;
        const bool baro_present =
            (sensor_mask & betaflight::MSP_SENSOR_MASK_BARO) != 0;
        const bool gps_present =
            (sensor_mask & betaflight::MSP_SENSOR_MASK_GPS) != 0;
        const bool rangefinder_present =
            (sensor_mask & betaflight::MSP_SENSOR_MASK_RANGEFINDER) != 0;

        betaflight::MspRawImuSample raw_imu_sample;
        const bool raw_imu_received =
            betaflight::readBetaflightRawImu(raw_imu_sample);
        betaflight::MspRawGpsSample raw_gps_sample;
        const bool raw_gps_received =
            betaflight::readBetaflightRawGps(raw_gps_sample);
        betaflight::MspAttitudeSample attitude_sample;
        const bool attitude_received =
            betaflight::readBetaflightAttitude(attitude_sample);
        betaflight::MspAltitudeSample altitude_sample;
        const bool altitude_received =
            betaflight::readBetaflightAltitude(altitude_sample);

        const bool gps_fix_fresh = raw_gps_received &&
            fcAdapterSampleFresh(now_us, raw_gps_sample.rx_time_us);
        const bool gps_altitude_usable = gps_present && gps_fix_fresh &&
            raw_gps_sample.values.fix;
        const bool altitude_source_present =
            baro_present || gps_altitude_usable || rangefinder_present;
        if (altitude_received)
        {
            feedback.altitude_m = fcAdapterScalarFeedback(
                altitude_sample.values.altitude_cm / 100.0,
                altitude_sample.rx_time_us,
                now_us,
                status_valid && altitude_source_present);

            // Betaflight compiles VARIO when BARO or GPS is compiled. A
            // rangefinder-only craft has height but no stock variometer.
            feedback.vertical_speed_ms = fcAdapterScalarFeedback(
                altitude_sample.values.vario_cms / 100.0,
                altitude_sample.rx_time_us,
                now_us,
                status_valid && (baro_present || gps_altitude_usable));
        }

        const bool attitude_sensors_present = gyro_present && acc_present;
        if (attitude_received)
        {
            feedback.yaw_rad = fcAdapterScalarFeedback(
                attitude_sample.values.yaw_deg * M_PI / 180.0,
                attitude_sample.rx_time_us,
                now_us,
                status_valid && attitude_sensors_present);
        }

        if (raw_imu_received && attitude_received)
        {
            const double roll_deg =
                attitude_sample.values.roll_decideg / 10.0;
            const double pitch_deg =
                attitude_sample.values.pitch_decideg / 10.0;
            const double gyro_x_dps = betaflight::betaflightGyroCountToDps(
                raw_imu_sample.values.gyro[0]);
            const double gyro_y_dps = betaflight::betaflightGyroCountToDps(
                raw_imu_sample.values.gyro[1]);
            const double gyro_z_dps = betaflight::betaflightGyroCountToDps(
                raw_imu_sample.values.gyro[2]);

            double heading_rate_dps = 0.0;
            const bool conversion_valid = betaflight::betaflightHeadingRateDps(
                roll_deg, pitch_deg,
                gyro_x_dps, gyro_y_dps, gyro_z_dps,
                heading_rate_dps);
            const uint64_t combined_sample_time_us = std::min(
                raw_imu_sample.rx_time_us, attitude_sample.rx_time_us);
            feedback.yaw_rate_rads = fcAdapterScalarFeedback(
                heading_rate_dps * M_PI / 180.0,
                combined_sample_time_us,
                now_us,
                status_valid && attitude_sensors_present && conversion_valid);
        }

        // Stock MSP has no optical-flow rate payload. Missing flow stays
        // explicitly invalid; zero motion is never invented here.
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
            resetAltitudeControl();
            return false;
        }

        betaflight::BetaflightControlReadback readback = readControlReadback();
        // The loop integrates only while its output can reach the FC.
        // Integrating through a link or status outage would wind the
        // integral up against an actuator the demand never reaches.
        if (readback.armed && readback.angle_mode &&
            readback.link_connected && readback.arming_disable_valid)
        {
            // Stock Betaflight throttle has no climb-rate semantics. Every
            // physical climb demand therefore uses this loop, including a
            // neutral zero-climb demand. The ArduPilot close-vertical-loop
            // flag stays an ArduPilot trim decision and does not change this
            // controller-family conversion.
            betaflight::BetaflightAltitudeFeedback altitude_feedback;
            const FCAdapterFeedback feedback = readFeedback();
            altitude_feedback.altitude_m = feedback.altitude_m;
            altitude_feedback.vertical_speed_ms = feedback.vertical_speed_ms;

            de::CConfigFile &config_file = de::CConfigFile::getInstance();
            m_altitude_loop.update(
                betaflight::betaflightAltitudeLoopConfigFromJson(
                    config_file.GetConfigJSON()),
                config.throttle,
                m_height_hold.climbRateMs(demand.climb_rate_ms,
                                          altitude_feedback.altitude_m),
                altitude_feedback,
                de::clock::simNowUsec());
        }
        else
        {
            resetAltitudeControl();
        }

        const bool sent = m_control_session.sendAttitudeDemand(
            config, demand, readback,
            frameWriter(config, readback, m_altitude_loop.throttleUs()));
        if (!sent && m_control_session.controlBlocked())
        {
            // Link loss, receiver loss, arm loss and ANGLE loss are pilot-
            // takeover paths. A later explicit demand starts a fresh loop.
            resetAltitudeControl();
        }
        return sent;
    }

    void releaseAttitudeControl () override
    {
        m_control_session.releaseAttitudeControl();
        resetAltitudeControl();
    }

    bool setArmed (const bool armed) override
    {
        const betaflight::BetaflightControlConfig config = controlConfig();
        if (!controlConfigUsable(config)) return false;

        const betaflight::BetaflightControlReadback readback =
            readControlReadback();
        const bool sent = m_control_session.setArmed(
            armed, config, readback, frameWriter(config, readback, 0));
        if (!armed)
        {
            resetAltitudeControl();
        }
        return sent;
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

        const betaflight::BetaflightControlReadback readback =
            readControlReadback();
        return m_control_session.setAngleMode(
            true, config, readback, frameWriter(config, readback, 0));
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
        // A new vertical operation keeps the learned hover integral. The
        // hard reset stays for disarm, mode exit and pilot takeover.
        m_altitude_loop.softReset();
        m_height_hold.reset();
    }

    void resetYawLoop () override
    {
    }

private:
    void resetAltitudeControl ()
    {
        m_altitude_loop.reset();
        m_height_hold.reset();
    }

    static betaflight::BetaflightControlConfig controlConfig ()
    {
        de::CConfigFile &config_file = de::CConfigFile::getInstance();
        return betaflight::betaflightControlConfigFromJson(
            config_file.GetConfigJSON());
    }

    static bool controlConfigUsable (
        const betaflight::BetaflightControlConfig &config)
    {
        if (!config.enabled || !config.valid) return false;

        de::CConfigFile &config_file = de::CConfigFile::getInstance();
        return betaflight::betaflightAltitudeLoopConfigFromJson(
            config_file.GetConfigJSON()).valid;
    }

    static betaflight::CBetaflightControlSession::FrameWriter frameWriter (
        const betaflight::BetaflightControlConfig &config,
        const betaflight::BetaflightControlReadback &readback,
        const uint16_t altitude_throttle_us)
    {
        return [config, readback, altitude_throttle_us](
                   const std::vector<uint16_t> &channels_us) {
            std::vector<uint16_t> output_channels = channels_us;
            if (readback.armed && readback.angle_mode &&
                (altitude_throttle_us != 0) &&
                !betaflight::betaflightSetFrameThrottle(
                    config, altitude_throttle_us, output_channels))
            {
                return false;
            }
            return betaflight::CBetaflightMspLink::getInstance()
                .sendRcOverride(output_channels);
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
    betaflight::CBetaflightAltitudeLoop m_altitude_loop;
    CBetaflightHeightHold m_height_hold;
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
