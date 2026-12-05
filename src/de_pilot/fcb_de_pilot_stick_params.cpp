/**
 * @file fcb_de_pilot_stick_params.cpp
 * @brief fills AltHoldStickConfig for the bus-free stick-mapping unit
 *  (GL-0404 C16 / MV-0042). Order per value: live FC parameter ->
 *  de_pilot.stick_mapping.* config fallback -> compiled ArduPilot
 *  default in ALT_HOLD_STICK_DEFAULTS. The unit itself stays pure;
 *  this file is the boundary that reads the parameter manager and the
 *  config file.
 */

#include "fcb_de_pilot_stick_params.hpp"
#include "../fcb_main.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/helpers/json_nlohmann.hpp"
#include <mavlink_parameter_manager.h>

using Json_de = nlohmann::json;

using namespace de::fcb::depilot;

namespace
{

// config fallback values from de_pilot.stick_mapping.* - each key is a
// documented default for when the FC parameter read fails
void readConfigFallbacks (AltHoldStickConfig &config)
{
    de::CConfigFile &cConfigFile = de::CConfigFile::getInstance();
    const Json_de &jsonConfig = cConfigFile.GetConfigJSON();

    if (!jsonConfig.contains("de_pilot")) return;
    const Json_de &de_pilot_root = jsonConfig["de_pilot"];
    if (!de_pilot_root.contains("stick_mapping")) return;
    const Json_de &stick = de_pilot_root["stick_mapping"];

    if (stick.contains("pilot_speed_up_ms"))
        config.stick_params.pilot_speed_up_ms = stick["pilot_speed_up_ms"].get<double>();
    if (stick.contains("pilot_speed_dn_ms"))
        config.stick_params.pilot_speed_dn_ms = stick["pilot_speed_dn_ms"].get<double>();
    if (stick.contains("throttle_dz"))
        config.stick_params.throttle_deadzone = stick["throttle_dz"].get<double>();
    if (stick.contains("pilot_yaw_rate_degs"))
        config.stick_params.pilot_yaw_rate_degs = stick["pilot_yaw_rate_degs"].get<double>();
    if (stick.contains("angle_max_deg"))
        config.stick_params.angle_max_deg = stick["angle_max_deg"].get<double>();
    if (stick.contains("throttle_trim_max"))
        config.throttle_trim_max = stick["throttle_trim_max"].get<double>();
    if (stick.contains("yaw_trim_max"))
        config.yaw_trim_max = stick["yaw_trim_max"].get<double>();

    if (stick.contains("rc_min_pwm")) {
        const uint16_t v = stick["rc_min_pwm"].get<uint16_t>();
        config.stick_params.throttle_min_pwm = v;
        config.stick_params.roll_min_pwm = v;
        config.stick_params.pitch_min_pwm = v;
        config.stick_params.yaw_min_pwm = v;
    }
    if (stick.contains("rc_trim_pwm")) {
        const uint16_t v = stick["rc_trim_pwm"].get<uint16_t>();
        config.stick_params.roll_trim_pwm = v;
        config.stick_params.pitch_trim_pwm = v;
        config.stick_params.yaw_trim_pwm = v;
    }
    if (stick.contains("rc_max_pwm")) {
        const uint16_t v = stick["rc_max_pwm"].get<uint16_t>();
        config.stick_params.throttle_max_pwm = v;
        config.stick_params.roll_max_pwm = v;
        config.stick_params.pitch_max_pwm = v;
        config.stick_params.yaw_max_pwm = v;
    }
}

// RCn_MIN/TRIM/MAX of the channel a stick function sits on (1-based
// RCMAP index + 1)
void readChannelRange (const mavlinksdk::CMavlinkParameterManager &pm,
                       const uint16_t channel,
                       uint16_t &min_pwm, uint16_t &trim_pwm, uint16_t &max_pwm)
{
    char name[16];
    std::snprintf(name, sizeof(name), "RC%u_MIN", channel);
    if (pm.isParameterExistsByName(name))
        min_pwm = static_cast<uint16_t>(pm.getParameterByName(name).param_value);
    std::snprintf(name, sizeof(name), "RC%u_TRIM", channel);
    if (pm.isParameterExistsByName(name))
        trim_pwm = static_cast<uint16_t>(pm.getParameterByName(name).param_value);
    std::snprintf(name, sizeof(name), "RC%u_MAX", channel);
    if (pm.isParameterExistsByName(name))
        max_pwm = static_cast<uint16_t>(pm.getParameterByName(name).param_value);
}

// live FC parameters win over the config fallbacks and the compiled
// defaults; anything the FC does not publish keeps its fallback
void overlayFcParameters (AltHoldStickConfig &config)
{
    mavlinksdk::CMavlinkParameterManager &pm =
        mavlinksdk::CMavlinkParameterManager::getInstance();
    if (!pm.isParametersListAvailable()) return;

    AltHoldStickParams &p = config.stick_params;

    // climb-rate scale, cm/s on the wire -> m/s inside
    if (pm.isParameterExistsByName("PILOT_SPEED_UP"))
        p.pilot_speed_up_ms = pm.getParameterByName("PILOT_SPEED_UP").param_value / 100.0;
    // PILOT_SPEED_DN = 0 means "same as up" in ArduPilot
    if (pm.isParameterExistsByName("PILOT_SPEED_DN")) {
        const double dn = pm.getParameterByName("PILOT_SPEED_DN").param_value / 100.0;
        p.pilot_speed_dn_ms = (dn > 0.0) ? dn : p.pilot_speed_up_ms;
    } else {
        p.pilot_speed_dn_ms = p.pilot_speed_up_ms;
    }
    // throttle dead zone, already in the 0..1000 control space
    if (pm.isParameterExistsByName("THR_DZ"))
        p.throttle_deadzone = pm.getParameterByName("THR_DZ").param_value;
    if (pm.isParameterExistsByName("PILOT_Y_RATE"))
        p.pilot_yaw_rate_degs = pm.getParameterByName("PILOT_Y_RATE").param_value;
    // ANGLE_MAX is centidegrees on the FC
    if (pm.isParameterExistsByName("ANGLE_MAX"))
        p.angle_max_deg = pm.getParameterByName("ANGLE_MAX").param_value / 100.0;

    // per-channel RC ranges through the RCMAP function->channel map
    const RCMAP_CHANNELS_MAP_INFO_STRUCT rc_map =
        de::fcb::CFCBMain::getInstance().getRCChannelsMapInfo();
    if (!rc_map.is_valid) return;

    uint16_t trim_unused;
    readChannelRange(pm, static_cast<uint16_t>(rc_map.rcmap_throttle + 1),
                     p.throttle_min_pwm, trim_unused, p.throttle_max_pwm);
    readChannelRange(pm, static_cast<uint16_t>(rc_map.rcmap_roll + 1),
                     p.roll_min_pwm, p.roll_trim_pwm, p.roll_max_pwm);
    readChannelRange(pm, static_cast<uint16_t>(rc_map.rcmap_pitch + 1),
                     p.pitch_min_pwm, p.pitch_trim_pwm, p.pitch_max_pwm);
    readChannelRange(pm, static_cast<uint16_t>(rc_map.rcmap_yaw + 1),
                     p.yaw_min_pwm, p.yaw_trim_pwm, p.yaw_max_pwm);
}

} // namespace

AltHoldStickConfig de::fcb::depilot::altHoldStickConfig ()
{
    AltHoldStickConfig config;
    config.stick_params = ALT_HOLD_STICK_DEFAULTS;
    config.throttle_trim_max = 100.0;
    config.yaw_trim_max = 100.0;

    readConfigFallbacks(config);
    overlayFcParameters(config);

    // PILOT_SPEED_DN resolves to the up speed whenever it is unset
    // (FC param 0 or only a fallback of 0)
    if (config.stick_params.pilot_speed_dn_ms <= 0.0)
    {
        config.stick_params.pilot_speed_dn_ms = config.stick_params.pilot_speed_up_ms;
    }

    return config;
}
