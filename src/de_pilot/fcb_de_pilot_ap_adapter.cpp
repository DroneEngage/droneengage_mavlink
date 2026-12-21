#include "fcb_de_pilot_ap_adapter.hpp"

#ifdef DE_ARDUPILOT

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <mavlink_command.h>
#include <mavlink_sdk.h>
#include <vehicle.h>

#include "../fcb_main.hpp"
#include "../fcb_modes.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"
#include "advanced_pid_controller.hpp"
#include "fcb_de_pilot_altitude_logic.hpp"
#include "fcb_de_pilot_fc_adapter_logic.hpp"
#include "fcb_de_pilot_hold_health.hpp"
#include "fcb_de_pilot_stick_params.hpp"

using Json_de = nlohmann::json;

namespace de
{
namespace fcb
{
namespace depilot
{

namespace
{

class CDEPilotArduPilotAdapter final : public IFCPilotAdapter
{
public:
    CDEPilotArduPilotAdapter ()
        : m_throttle_pid_controller(0.5, 0.0, 0.0, 0.01, 400.0, 500.0, 150.0, true, 0.2),
          m_yaw_pid_controller(0.5, 0.2, 0.0, 0.01, 500.0, 600.0, 120.0, true, 0.2)
    {
    }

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

        feedback.vertical_speed_ms = fcAdapterScalarFeedback(
            -position.vz / 100.0,
            position_time_us,
            now_us,
            std::isfinite(position.vz));

        const mavlink_attitude_t &attitude = vehicle.getMsgAttitude();
        const uint64_t attitude_time_us =
            vehicle.getMessageTime(MAVLINK_MSG_ID_ATTITUDE);
        feedback.yaw_rad = fcAdapterScalarFeedback(
            attitude.yaw,
            attitude_time_us,
            now_us,
            std::isfinite(attitude.yaw));
        feedback.yaw_rate_rads = fcAdapterScalarFeedback(
            attitude.yawspeed,
            attitude_time_us,
            now_us,
            std::isfinite(attitude.yawspeed));

        // The MAVLink SDK stores no OPTICAL_FLOW payload today. Report
        // flow explicitly invalid instead of inventing zero motion.
        feedback.flow_x_rads = FCAdapterScalarFeedback();
        feedback.flow_y_rads = FCAdapterScalarFeedback();

        return feedback;
    }

    DepilotHoldHealth readHoldHealth () override
    {
        return depilotReadHoldHealth();
    }

    bool sendAttitudeDemand (const FCAttitudeDemand &demand) override
    {
        readControllerGains();

        const uint64_t now_us = get_time_usec_monotonic();
        const FCAdapterFeedback feedback = readFeedback();

        double throttle_trim_pwm = 0.0;
        if (demand.close_vertical_loop && feedback.vertical_speed_ms.valid)
        {
            m_throttle_pid_controller.setDeltaTime(
                measuredPidDt(now_us, m_throttle_pid_last_update_us));
            m_throttle_pid_last_update_us = now_us;
            const double rate_error =
                demand.climb_rate_ms - feedback.vertical_speed_ms.value;
            throttle_trim_pwm = m_throttle_pid_controller.calculate(rate_error, 0.0);
        }
        else if (!demand.close_vertical_loop)
        {
            resetVerticalLoop();
        }

        double yaw_trim_pwm = 0.0;
        if (demand.close_yaw_loop && feedback.yaw_rate_rads.valid)
        {
            m_yaw_pid_controller.setDeltaTime(
                measuredPidDt(now_us, m_yaw_pid_last_update_us));
            m_yaw_pid_last_update_us = now_us;
            const double current_yaw_rate_degs =
                feedback.yaw_rate_rads.value * 180.0 / M_PI;
            const double rate_error_degs =
                demand.yaw_rate_degs - current_yaw_rate_degs;
            yaw_trim_pwm = m_yaw_pid_controller.calculate(rate_error_degs, 0.0);
        }
        else if (!demand.close_yaw_loop)
        {
            resetYawLoop();
        }

        const AltHoldStickConfig stick = altHoldStickConfig();
        const RCMAP_CHANNELS_MAP_INFO_STRUCT rc_map =
            CFCBMain::getInstance().getRCChannelsMapInfo();
        if (!rc_map.is_valid) return false;

        uint16_t rc_channels[RC_CHANNELS_MAX];
        ardupilotAttitudeDemandPwm(stick.stick_params,
                                   rc_map,
                                   demand,
                                   throttle_trim_pwm,
                                   yaw_trim_pwm,
                                   stick.throttle_trim_max,
                                   stick.yaw_trim_max,
                                   rc_channels);

        mavlinksdk::CMavlinkCommand::getInstance().sendRCChannels2(
            rc_channels, RC_CHANNELS_MAX, UINT16_MAX);
        return true;
    }

    void releaseAttitudeControl () override
    {
        mavlinksdk::CMavlinkCommand::getInstance().releaseRCChannels();
    }

    bool setArmed (const bool armed) override
    {
        // Never force the arm: the FC pre-arm checks decide.
        mavlinksdk::CMavlinkCommand::getInstance().doArmDisarm(armed, false);
        return true;
    }

    bool setMode (const int andruav_mode, const int vehicle_type) override
    {
        uint32_t mode, custom_mode, custom_sub_mode;
        CFCBModes::getArduPilotMode(andruav_mode, vehicle_type,
                                    mode, custom_mode, custom_sub_mode);
        if (mode == E_UNDEFINED_MODE) return false;

        mavlinksdk::CMavlinkCommand::getInstance().doSetMode(
            mode, custom_mode, custom_sub_mode);
        return true;
    }

    bool sendGuidedAltitudeTarget (const double altitude_m,
                                   const bool takeoff) override
    {
        if (takeoff)
        {
            mavlinksdk::CMavlinkCommand::getInstance().takeOff(altitude_m);
        }
        else
        {
            mavlinksdk::CMavlinkCommand::getInstance().changeAltitude(altitude_m);
        }
        return true;
    }

    bool sendGuidedYawTarget (const double heading_deg,
                              const double rate_degs,
                              const bool clockwise) override
    {
        mavlinksdk::CMavlinkCommand::getInstance().setYawCondition(
            heading_deg, rate_degs, clockwise, false);
        return true;
    }

    void resetVerticalLoop () override
    {
        m_throttle_pid_controller.reset();
        m_throttle_pid_last_update_us = 0;
    }

    void resetYawLoop () override
    {
        m_yaw_pid_controller.reset();
        m_yaw_pid_last_update_us = 0;
    }

private:
    void readControllerGains ()
    {
        de::CConfigFile &cConfigFile = de::CConfigFile::getInstance();
        const Json_de &jsonConfig = cConfigFile.GetConfigJSON();
        if (!jsonConfig.contains("de_pilot")) return;

        const Json_de &de_pilot_root = jsonConfig["de_pilot"];

        double throttle_p = 0.5;
        double throttle_i = 0.0;
        double throttle_d = 0.0;
        if (de_pilot_root.contains("change_altitude"))
        {
            const Json_de &change_altitude_config = de_pilot_root["change_altitude"];
            if (change_altitude_config.contains("pid_p"))
                throttle_p = change_altitude_config["pid_p"].get<double>();
            if (change_altitude_config.contains("pid_i"))
                throttle_i = change_altitude_config["pid_i"].get<double>();
            if (change_altitude_config.contains("pid_d"))
                throttle_d = change_altitude_config["pid_d"].get<double>();
        }
        m_throttle_pid_controller.setPID(throttle_p, throttle_i, throttle_d);

        double yaw_p = 0.5;
        double yaw_i = 0.2;
        double yaw_d = 0.0;
        if (de_pilot_root.contains("stabilization"))
        {
            const Json_de &stabilization_config = de_pilot_root["stabilization"];
            if (stabilization_config.contains("yaw_trim_p"))
                yaw_p = stabilization_config["yaw_trim_p"].get<double>();
            if (stabilization_config.contains("yaw_trim_i"))
                yaw_i = stabilization_config["yaw_trim_i"].get<double>();
            if (stabilization_config.contains("yaw_trim_d"))
                yaw_d = stabilization_config["yaw_trim_d"].get<double>();
        }
        m_yaw_pid_controller.setPID(yaw_p, yaw_i, yaw_d);
    }

private:
    CAdvancedPIDController m_throttle_pid_controller;
    CAdvancedPIDController m_yaw_pid_controller;
    uint64_t m_throttle_pid_last_update_us = 0;
    uint64_t m_yaw_pid_last_update_us = 0;
};

CDEPilotArduPilotAdapter g_ardupilot_pilot_adapter;

} // namespace

IFCPilotAdapter &ardupilotPilotAdapter ()
{
    return g_ardupilot_pilot_adapter;
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // DE_ARDUPILOT
