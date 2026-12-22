#include "fcb_betaflight_control.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace de
{
namespace fcb
{
namespace betaflight
{

namespace
{

constexpr size_t AXIS_ROLL = 0;
constexpr size_t AXIS_PITCH = 1;
constexpr size_t AXIS_YAW = 2;
constexpr double RATE_INPUT_EPSILON = 1e-9;

double power3(const double value)
{
    return value * value * value;
}

double power5(const double value)
{
    return value * value * value * value * value;
}

double clampDouble(const double value, const double minimum, const double maximum)
{
    return std::min(maximum, std::max(minimum, value));
}

std::string lowerCopy(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
                   [](const unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

bool jsonNumber(const nlohmann::json &object,
                const char *name,
                double &value)
{
    if (!object.contains(name) || !object[name].is_number()) return false;
    value = object[name].get<double>();
    return true;
}

bool jsonInteger(const nlohmann::json &value, uint64_t &number)
{
    if (value.is_number_unsigned())
    {
        number = value.get<uint64_t>();
        return true;
    }
    if (value.is_number_integer())
    {
        const int64_t signed_number = value.get<int64_t>();
        if (signed_number < 0) return false;
        number = static_cast<uint64_t>(signed_number);
        return true;
    }
    return false;
}

bool jsonUint8(const nlohmann::json &object,
               const char *name,
               uint8_t &value)
{
    if (!object.contains(name)) return false;
    uint64_t number = 0;
    if (!jsonInteger(object[name], number) || (number > 255)) return false;
    value = static_cast<uint8_t>(number);
    return true;
}

bool jsonUint16(const nlohmann::json &object,
                const char *name,
                uint16_t &value)
{
    if (!object.contains(name)) return false;
    uint64_t number = 0;
    if (!jsonInteger(object[name], number) || (number > 65535)) return false;
    value = static_cast<uint16_t>(number);
    return true;
}

bool fieldTypeValid(const nlohmann::json &object,
                    const char *name,
                    const std::function<bool(const nlohmann::json &)> &type_check)
{
    return !object.contains(name) || type_check(object[name]);
}

bool numericField(const nlohmann::json &object, const char *name)
{
    return fieldTypeValid(object, name,
                          [](const nlohmann::json &value) { return value.is_number(); });
}

bool integerField(const nlohmann::json &object, const char *name)
{
    return fieldTypeValid(object, name,
                          [](const nlohmann::json &value) {
                              return value.is_number_integer() || value.is_number_unsigned();
                          });
}

bool booleanField(const nlohmann::json &object, const char *name)
{
    return fieldTypeValid(object, name,
                          [](const nlohmann::json &value) { return value.is_boolean(); });
}

bool objectField(const nlohmann::json &object, const char *name)
{
    return fieldTypeValid(object, name,
                          [](const nlohmann::json &value) { return value.is_object(); });
}

bool channelScaleTypesValid(const nlohmann::json &section,
                            const char *name)
{
    if (!objectField(section, name)) return false;
    if (!section.contains(name)) return true;
    const nlohmann::json &channel = section[name];
    return integerField(channel, "min_us") &&
           integerField(channel, "trim_us") &&
           integerField(channel, "max_us") &&
           integerField(channel, "deadband_us") &&
           booleanField(channel, "reversed");
}

bool auxChannelTypesValid(const nlohmann::json &section,
                          const char *name)
{
    if (!objectField(section, name)) return false;
    if (!section.contains(name)) return true;
    const nlohmann::json &aux = section[name];
    return integerField(aux, "channel") &&
           integerField(aux, "low_us") &&
           integerField(aux, "high_us") &&
           booleanField(aux, "enabled");
}

bool axisRatesTypesValid(const nlohmann::json &section,
                         const char *name)
{
    if (!objectField(section, name)) return false;
    if (!section.contains(name)) return true;
    const nlohmann::json &axis = section[name];
    return numericField(axis, "rc_rate") &&
           numericField(axis, "expo") &&
           numericField(axis, "rate") &&
           numericField(axis, "rate_limit_degs");
}

bool controlConfigTypesValid(const nlohmann::json &section)
{
    if (!booleanField(section, "enabled") ||
        !integerField(section, "channel_count") ||
        !integerField(section, "unused_channel_us") ||
        !integerField(section, "disarmed_throttle_us") ||
        !numericField(section, "angle_limit_deg") ||
        !booleanField(section, "shared_receiver"))
    {
        return false;
    }

    if (!objectField(section, "input_map")) return false;
    if (section.contains("input_map"))
    {
        const nlohmann::json &input_map = section["input_map"];
        if (!integerField(input_map, "roll") ||
            !integerField(input_map, "pitch") ||
            !integerField(input_map, "throttle") ||
            !integerField(input_map, "yaw"))
        {
            return false;
        }
    }

    if (!objectField(section, "channels")) return false;
    if (section.contains("channels"))
    {
        const nlohmann::json &channels = section["channels"];
        if (!channelScaleTypesValid(channels, "roll") ||
            !channelScaleTypesValid(channels, "pitch") ||
            !channelScaleTypesValid(channels, "throttle") ||
            !channelScaleTypesValid(channels, "yaw"))
        {
            return false;
        }
    }

    if (!objectField(section, "aux")) return false;
    if (section.contains("aux"))
    {
        const nlohmann::json &aux = section["aux"];
        if (!auxChannelTypesValid(aux, "arm") ||
            !auxChannelTypesValid(aux, "angle"))
        {
            return false;
        }
    }

    if (!objectField(section, "rates")) return false;
    if (section.contains("rates"))
    {
        const nlohmann::json &rates = section["rates"];
        if (!fieldTypeValid(rates, "type",
                            [](const nlohmann::json &value) { return value.is_string(); }) ||
            !booleanField(rates, "quick_rates_rc_expo") ||
            !booleanField(rates, "yaw_control_reversed") ||
            !axisRatesTypesValid(rates, "roll") ||
            !axisRatesTypesValid(rates, "pitch") ||
            !axisRatesTypesValid(rates, "yaw"))
        {
            return false;
        }
    }

    return true;
}

void parseChannelScale(const nlohmann::json &section,
                       const char *name,
                       BetaflightChannelScale &scale)
{
    if (!section.contains(name) || !section[name].is_object()) return;
    const nlohmann::json &channel = section[name];
    jsonUint16(channel, "min_us", scale.min_us);
    jsonUint16(channel, "trim_us", scale.trim_us);
    jsonUint16(channel, "max_us", scale.max_us);
    jsonUint16(channel, "deadband_us", scale.deadband_us);
    if (channel.contains("reversed") && channel["reversed"].is_boolean())
        scale.reversed = channel["reversed"].get<bool>();
}

void parseAuxChannel(const nlohmann::json &section,
                     const char *name,
                     BetaflightAuxChannel &aux)
{
    if (!section.contains(name) || !section[name].is_object()) return;
    const nlohmann::json &aux_json = section[name];
    jsonUint8(aux_json, "channel", aux.channel);
    jsonUint16(aux_json, "low_us", aux.low_us);
    jsonUint16(aux_json, "high_us", aux.high_us);
    if (aux_json.contains("enabled") && aux_json["enabled"].is_boolean())
        aux.enabled = aux_json["enabled"].get<bool>();
}

void parseAxisRates(const nlohmann::json &section,
                    const char *name,
                    BetaflightAxisRates &axis)
{
    if (!section.contains(name) || !section[name].is_object()) return;
    const nlohmann::json &axis_json = section[name];
    jsonNumber(axis_json, "rc_rate", axis.rc_rate);
    jsonNumber(axis_json, "expo", axis.expo);
    jsonNumber(axis_json, "rate", axis.rate);
    jsonNumber(axis_json, "rate_limit_degs", axis.rate_limit_degs);
}

bool channelIndexValid(const uint8_t channel, const uint8_t channel_count)
{
    return (channel >= 1) && (channel <= channel_count);
}

bool uniqueChannelIndexes(const BetaflightControlConfig &config)
{
    std::vector<uint8_t> indexes {
        config.roll_channel,
        config.pitch_channel,
        config.throttle_channel,
        config.yaw_channel
    };
    if (config.arm_aux.enabled) indexes.push_back(config.arm_aux.channel);
    if (config.angle_aux.enabled) indexes.push_back(config.angle_aux.channel);

    std::sort(indexes.begin(), indexes.end());
    return std::adjacent_find(indexes.begin(), indexes.end()) == indexes.end();
}

bool channelScaleValid(const BetaflightChannelScale &scale)
{
    return (scale.min_us < scale.trim_us) &&
           (scale.trim_us < scale.max_us) &&
           (scale.min_us >= 800) &&
           (scale.max_us <= 2200) &&
           (scale.deadband_us < 500);
}

bool auxChannelValid(const BetaflightAuxChannel &aux,
                     const uint8_t channel_count)
{
    return !aux.enabled ||
           (channelIndexValid(aux.channel, channel_count) &&
            (aux.low_us < aux.high_us) &&
            (aux.low_us >= 800) &&
            (aux.high_us <= 2200));
}

bool wholeNumber(const double value)
{
    return std::isfinite(value) && (std::floor(value) == value);
}

bool axisRatesValid(const BetaflightAxisRates &axis)
{
    return wholeNumber(axis.rc_rate) &&
           (axis.rc_rate >= 1.0) && (axis.rc_rate <= 255.0) &&
           wholeNumber(axis.expo) && (axis.expo >= 0.0) && (axis.expo <= 100.0) &&
           wholeNumber(axis.rate) && (axis.rate >= 0.0) && (axis.rate <= 255.0) &&
           wholeNumber(axis.rate_limit_degs) &&
           (axis.rate_limit_degs >= 200.0) && (axis.rate_limit_degs <= 1998.0);
}

double applyBetaflightRates(const BetaflightAxisRates &axis,
                            const double rc_command_input)
{
    double rc_command = clampDouble(rc_command_input, -1.0, 1.0);
    const double rc_command_abs = std::fabs(rc_command);

    if (axis.expo != 0.0)
    {
        const double expo = axis.expo / 100.0;
        rc_command = rc_command * power3(rc_command_abs) * expo +
                     rc_command * (1.0 - expo);
    }

    double rc_rate = axis.rc_rate / 100.0;
    if (rc_rate > 2.0)
    {
        rc_rate += 14.54 * (rc_rate - 2.0);
    }

    double angle_rate = 200.0 * rc_rate * rc_command;
    if (axis.rate != 0.0)
    {
        const double super_factor =
            1.0 / clampDouble(1.0 - rc_command_abs * axis.rate / 100.0,
                              0.01, 1.0);
        angle_rate *= super_factor;
    }
    return angle_rate;
}

double applyRaceflightRates(const BetaflightAxisRates &axis,
                            const double rc_command_input)
{
    double rc_command = clampDouble(rc_command_input, -1.0, 1.0);
    const double rc_command_abs = std::fabs(rc_command);
    rc_command = (1.0 + 0.01 * axis.expo *
                  (rc_command * rc_command - 1.0)) * rc_command;

    double angle_rate = 10.0 * axis.rc_rate * rc_command;
    angle_rate *= 1.0 + rc_command_abs * axis.rate * 0.01;
    return angle_rate;
}

double applyKissRates(const BetaflightAxisRates &axis,
                      const double rc_command_input)
{
    const double rc_command = clampDouble(rc_command_input, -1.0, 1.0);
    const double rc_command_abs = std::fabs(rc_command);
    const double curve = axis.expo / 100.0;
    const double super_factor =
        1.0 / clampDouble(1.0 - rc_command_abs * axis.rate / 100.0,
                          0.01, 1.0);
    const double command = (power3(rc_command) * curve +
                            rc_command * (1.0 - curve)) *
                           (axis.rc_rate / 1000.0);
    return clampDouble(2000.0 * super_factor * command, -1998.0, 1998.0);
}

double applyActualRates(const BetaflightAxisRates &axis,
                        const double rc_command_input)
{
    const double rc_command = clampDouble(rc_command_input, -1.0, 1.0);
    const double rc_command_abs = std::fabs(rc_command);
    const double expo = axis.expo / 100.0;
    const double curved = rc_command_abs *
        (power5(rc_command) * expo + rc_command * (1.0 - expo));
    const double center_sensitivity = axis.rc_rate * 10.0;
    const double stick_movement =
        std::max(0.0, axis.rate * 10.0 - center_sensitivity);
    return rc_command * center_sensitivity + stick_movement * curved;
}

double applyQuickRates(const BetaflightRatesConfig &rates,
                       const BetaflightAxisRates &axis,
                       const double rc_command_input)
{
    const double rc_command = clampDouble(rc_command_input, -1.0, 1.0);
    const double rc_command_abs = std::fabs(rc_command);
    const double rc_rate = axis.rc_rate * 2.0;
    const double max_dps = std::max(axis.rate * 10.0, rc_rate);
    const double expo = axis.expo / 100.0;
    const double super_factor_config =
        ((max_dps / rc_rate) - 1.0) / (max_dps / rc_rate);

    double curve = 0.0;
    double super_factor = 1.0;
    if (rates.quick_rates_rc_expo)
    {
        curve = power3(rc_command) * expo + rc_command * (1.0 - expo);
        super_factor = 1.0 / clampDouble(
            1.0 - rc_command_abs * super_factor_config, 0.01, 1.0);
        return clampDouble(curve * rc_rate * super_factor, -1998.0, 1998.0);
    }

    curve = power3(rc_command_abs) * expo + rc_command_abs * (1.0 - expo);
    super_factor = 1.0 / clampDouble(
        1.0 - curve * super_factor_config, 0.01, 1.0);
    return clampDouble(rc_command * rc_rate * super_factor, -1998.0, 1998.0);
}

} // namespace

BetaflightControlConfig betaflightControlConfigFromJson(
    const nlohmann::json &jsonConfig)
{
    BetaflightControlConfig config;
    config.arm_aux.channel = 5;
    config.arm_aux.enabled = true;
    config.angle_aux.channel = 6;
    config.angle_aux.enabled = true;

    if (!jsonConfig.is_object() || !jsonConfig.contains("betaflight_control") ||
        !jsonConfig["betaflight_control"].is_object())
    {
        return config;
    }

    const nlohmann::json &section = jsonConfig["betaflight_control"];
    if (section.contains("enabled") && section["enabled"].is_boolean())
        config.enabled = section["enabled"].get<bool>();
    jsonUint8(section, "channel_count", config.channel_count);
    jsonUint16(section, "unused_channel_us", config.unused_channel_us);
    jsonUint16(section, "disarmed_throttle_us", config.disarmed_throttle_us);
    jsonNumber(section, "angle_limit_deg", config.angle_limit_deg);
    if (section.contains("shared_receiver") && section["shared_receiver"].is_boolean())
        config.shared_receiver = section["shared_receiver"].get<bool>();

    if (section.contains("input_map") && section["input_map"].is_object())
    {
        const nlohmann::json &input_map = section["input_map"];
        jsonUint8(input_map, "roll", config.roll_channel);
        jsonUint8(input_map, "pitch", config.pitch_channel);
        jsonUint8(input_map, "throttle", config.throttle_channel);
        jsonUint8(input_map, "yaw", config.yaw_channel);
    }

    if (section.contains("channels") && section["channels"].is_object())
    {
        const nlohmann::json &channels = section["channels"];
        parseChannelScale(channels, "roll", config.roll);
        parseChannelScale(channels, "pitch", config.pitch);
        parseChannelScale(channels, "throttle", config.throttle);
        parseChannelScale(channels, "yaw", config.yaw);
    }

    if (section.contains("aux") && section["aux"].is_object())
    {
        const nlohmann::json &aux = section["aux"];
        parseAuxChannel(aux, "arm", config.arm_aux);
        parseAuxChannel(aux, "angle", config.angle_aux);
    }

    bool rates_type_error = false;
    if (section.contains("rates") && section["rates"].is_object())
    {
        const nlohmann::json &rates = section["rates"];
        if (rates.contains("type"))
        {
            if (!rates["type"].is_string())
            {
                rates_type_error = true;
            }
            else
            {
                const std::string type = lowerCopy(rates["type"].get<std::string>());
                if (type == "betaflight") config.rates.type = BetaflightRatesType::BETAFLIGHT;
                else if (type == "raceflight") config.rates.type = BetaflightRatesType::RACEFLIGHT;
                else if (type == "kiss") config.rates.type = BetaflightRatesType::KISS;
                else if (type == "actual") config.rates.type = BetaflightRatesType::ACTUAL;
                else if (type == "quick") config.rates.type = BetaflightRatesType::QUICK;
                else rates_type_error = true;
            }
        }
        if (rates.contains("quick_rates_rc_expo") &&
            rates["quick_rates_rc_expo"].is_boolean())
        {
            config.rates.quick_rates_rc_expo =
                rates["quick_rates_rc_expo"].get<bool>();
        }
        if (rates.contains("yaw_control_reversed") &&
            rates["yaw_control_reversed"].is_boolean())
        {
            config.rates.yaw_control_reversed =
                rates["yaw_control_reversed"].get<bool>();
        }
        parseAxisRates(rates, "roll", config.rates.axis[AXIS_ROLL]);
        parseAxisRates(rates, "pitch", config.rates.axis[AXIS_PITCH]);
        parseAxisRates(rates, "yaw", config.rates.axis[AXIS_YAW]);
    }

    config.valid = validateBetaflightControlConfig(config, &config.invalid_reason);
    if (!controlConfigTypesValid(section))
    {
        config.valid = false;
        config.invalid_reason = "betaflight_control field has the wrong JSON type";
    }
    else if (rates_type_error)
    {
        config.valid = false;
        config.invalid_reason = "rates type is unknown or not a string";
    }
    return config;
}

bool validateBetaflightControlConfig(
    const BetaflightControlConfig &config,
    std::string *reason)
{
    const auto fail = [reason](const char *text) {
        if (reason != nullptr) *reason = text;
        return false;
    };

    if ((config.channel_count < 4) || (config.channel_count > 18))
        return fail("channel_count must be 4..18");
    if (!channelIndexValid(config.roll_channel, config.channel_count) ||
        !channelIndexValid(config.pitch_channel, config.channel_count) ||
        !channelIndexValid(config.throttle_channel, config.channel_count) ||
        !channelIndexValid(config.yaw_channel, config.channel_count))
        return fail("input_map channel outside channel_count");
    if (!uniqueChannelIndexes(config))
        return fail("control and AUX channel indexes must be unique");
    if (!channelScaleValid(config.roll) ||
        !channelScaleValid(config.pitch) ||
        !channelScaleValid(config.throttle) ||
        !channelScaleValid(config.yaw))
        return fail("channel min/trim/max or deadband is invalid");
    if (!auxChannelValid(config.arm_aux, config.channel_count) ||
        !auxChannelValid(config.angle_aux, config.channel_count))
        return fail("AUX channel assignment is invalid");
    if (config.enabled && (!config.arm_aux.enabled || !config.angle_aux.enabled))
        return fail("arm and ANGLE AUX assignments are required");
    if ((config.unused_channel_us < 800) || (config.unused_channel_us > 2200) ||
        (config.disarmed_throttle_us < 800) || (config.disarmed_throttle_us > 2200))
        return fail("safe channel microseconds are outside 800..2200");
    if (!wholeNumber(config.angle_limit_deg) || (config.angle_limit_deg < 10.0) ||
        (config.angle_limit_deg > 80.0))
        return fail("angle_limit_deg must be the stock 10..80 degree range");
    for (const BetaflightAxisRates &axis : config.rates.axis)
    {
        if (!axisRatesValid(axis))
            return fail("control-rate settings are invalid");
    }
    return true;
}

double betaflightApplyRates(
    const BetaflightRatesConfig &rates,
    const size_t axis,
    const double rc_command)
{
    if (axis >= rates.axis.size()) return 0.0;
    const BetaflightAxisRates &axis_rates = rates.axis[axis];
    switch (rates.type)
    {
    case BetaflightRatesType::BETAFLIGHT:
        return applyBetaflightRates(axis_rates, rc_command);
    case BetaflightRatesType::RACEFLIGHT:
        return applyRaceflightRates(axis_rates, rc_command);
    case BetaflightRatesType::KISS:
        return applyKissRates(axis_rates, rc_command);
    case BetaflightRatesType::ACTUAL:
        return applyActualRates(axis_rates, rc_command);
    case BetaflightRatesType::QUICK:
        return applyQuickRates(rates, axis_rates, rc_command);
    }
    return 0.0;
}

double betaflightMaxRate(
    const BetaflightRatesConfig &rates,
    const size_t axis)
{
    if (axis >= rates.axis.size()) return 0.0;
    return betaflightApplyRates(rates, axis, 1.0);
}

double betaflightRatesInputForRate(
    const BetaflightRatesConfig &rates,
    const size_t axis,
    const double rate_degs)
{
    if (axis >= rates.axis.size()) return 0.0;
    const double maximum_rate = std::min(
        betaflightMaxRate(rates, axis), rates.axis[axis].rate_limit_degs);
    if (!std::isfinite(maximum_rate) || maximum_rate <= 0.0) return 0.0;

    const double limited_rate = clampDouble(rate_degs, -maximum_rate, maximum_rate);
    const double sign = limited_rate < 0.0 ? -1.0 : 1.0;
    const double target = std::fabs(limited_rate);
    if (target <= RATE_INPUT_EPSILON) return 0.0;

    double low = 0.0;
    double high = 1.0;
    for (int iteration = 0; iteration < 60; ++iteration)
    {
        const double middle = (low + high) * 0.5;
        const double rate = betaflightApplyRates(rates, axis, middle);
        if (rate < target) low = middle;
        else high = middle;
    }
    return sign * (low + high) * 0.5;
}

double betaflightAngleInput(
    const BetaflightRatesConfig &rates,
    const size_t axis,
    const double angle_deg,
    const double angle_limit_deg)
{
    if (!std::isfinite(angle_deg) || !std::isfinite(angle_limit_deg) ||
        angle_limit_deg <= 0.0)
    {
        return 0.0;
    }

    // pidLevel divides the rate-curve setpoint by the unclamped maximum
    // rate. The separate rate limit only bounds the input that the FC can
    // reach; it must not change the angle-to-rate scale.
    const double maximum_curve_rate = betaflightMaxRate(rates, axis);
    const double limited_angle =
        clampDouble(angle_deg, -angle_limit_deg, angle_limit_deg);
    const double required_rate =
        maximum_curve_rate * limited_angle / angle_limit_deg;
    return betaflightRatesInputForRate(rates, axis, required_rate);
}

double betaflightYawPwmDeflection(
    const BetaflightRatesConfig &rates,
    const double yaw_rate_clockwise_degs)
{
    if (!std::isfinite(yaw_rate_clockwise_degs)) return 0.0;

    // Stock Betaflight yaw rate is counter-clockwise positive. With the
    // stock yaw_control_reversed=false setting, rc.c also negates the PWM
    // side before the rate curve. Both signs are explicit here.
    const double betaflight_rate = -yaw_rate_clockwise_degs;
    const double rc_input =
        betaflightRatesInputForRate(rates, AXIS_YAW, betaflight_rate);
    return rates.yaw_control_reversed ? rc_input : -rc_input;
}

uint16_t betaflightChannelUs(
    const BetaflightChannelScale &scale,
    const double signed_deflection)
{
    double deflection = clampDouble(signed_deflection, -1.0, 1.0);
    if (scale.reversed) deflection = -deflection;

    // updateRcCommands first subtracts the deadband and then divides by
    // (1 - deadband). Invert that transform here. A non-zero rate input
    // therefore starts just outside the configured deadband instead of
    // being rounded back to zero.
    const double deadband = static_cast<double>(scale.deadband_us) / 500.0;
    if (deflection != 0.0 && deadband > 0.0 && deadband < 1.0)
    {
        const double magnitude =
            std::fabs(deflection) * (1.0 - deadband) + deadband;
        deflection = std::copysign(magnitude, deflection);
    }

    // Betaflight first maps the configured rxrange endpoints onto the
    // fixed 1000..2000 us receiver scale. One unit of normalised stick
    // input is therefore half the configured endpoint span in either
    // direction; it is not the possibly asymmetric distance from trim to
    // each endpoint.
    const double trim = static_cast<double>(scale.trim_us);
    const double half_span =
        (static_cast<double>(scale.max_us) - static_cast<double>(scale.min_us)) * 0.5;
    const double offset = deflection * half_span;

    const double value = trim + offset;
    return static_cast<uint16_t>(std::lround(clampDouble(
        value, scale.min_us, scale.max_us)));
}

bool buildBetaflightControlFrame(
    const BetaflightControlConfig &config,
    const depilot::FCAttitudeDemand &demand,
    const bool arm_requested,
    const bool angle_requested,
    const BetaflightControlReadback &readback,
    std::vector<uint16_t> &channels_us)
{
    if (!config.valid || config.channel_count == 0) return false;

    channels_us.assign(config.channel_count, config.unused_channel_us);

    // Do not send an attitude deflection before the FC readback proves both
    // armed state and ANGLE mode. A deflection in ACRO would be a rate demand,
    // not an angle demand. The AUX values below still request the transition.
    const bool attitude_output_active = readback.armed && readback.angle_mode;
    const double roll_input = attitude_output_active
        ? betaflightAngleInput(config.rates, AXIS_ROLL,
                               demand.roll_angle_deg, config.angle_limit_deg)
        : 0.0;
    const double pitch_input = attitude_output_active
        ? betaflightAngleInput(config.rates, AXIS_PITCH,
                               demand.pitch_angle_deg, config.angle_limit_deg)
        : 0.0;
    const double yaw_input = attitude_output_active
        ? betaflightYawPwmDeflection(config.rates, demand.yaw_rate_degs)
        : 0.0;

    channels_us[config.roll_channel - 1] =
        betaflightChannelUs(config.roll, roll_input);
    channels_us[config.pitch_channel - 1] =
        betaflightChannelUs(config.pitch, pitch_input);
    channels_us[config.yaw_channel - 1] =
        betaflightChannelUs(config.yaw, yaw_input);

    // Throttle stays low while disarmed so the normal THROTTLE arm check can
    // pass. MV-0076 owns the climb-rate-to-throttle loop; this task passes
    // only the configured center throttle after the armed readback.
    const uint16_t throttle_us = attitude_output_active
        ? config.throttle.trim_us
        : config.disarmed_throttle_us;
    channels_us[config.throttle_channel - 1] = static_cast<uint16_t>(clampDouble(
        throttle_us, config.throttle.min_us, config.throttle.max_us));

    if (config.arm_aux.enabled)
    {
        channels_us[config.arm_aux.channel - 1] =
            arm_requested ? config.arm_aux.high_us : config.arm_aux.low_us;
    }
    if (config.angle_aux.enabled)
    {
        channels_us[config.angle_aux.channel - 1] =
            angle_requested ? config.angle_aux.high_us : config.angle_aux.low_us;
    }

    return true;
}

void CBetaflightControlSession::updateSafety(
    const BetaflightControlConfig &config,
    const BetaflightControlReadback &readback)
{
    if (!readback.link_connected)
    {
        if (m_link_was_connected && m_session_active) m_blocked = true;
        m_link_was_connected = false;
        m_receiver_ready_for_arm = false;
        return;
    }
    m_link_was_connected = true;

    if (readback.arming_disable_valid)
    {
        const bool receiver_failsafe =
            (readback.arming_disable_flags &
             BETAFLIGHT_ARMING_DISABLED_RX_FAILSAFE) != 0;
        const bool failsafe =
            (readback.arming_disable_flags &
             BETAFLIGHT_ARMING_DISABLED_FAILSAFE) != 0;

        if (!receiver_failsafe && !failsafe)
        {
            m_receiver_healthy_seen = true;
        }
        else
        {
            m_receiver_ready_for_arm = false;
        }
        if ((receiver_failsafe &&
             (config.shared_receiver || m_receiver_healthy_seen)) ||
            failsafe)
        {
            m_blocked = true;
        }
    }
    else
    {
        m_receiver_ready_for_arm = false;
    }

    if (readback.angle_mode)
    {
        m_angle_confirmed = true;
    }
    else if (m_session_active && m_angle_confirmed && m_angle_requested)
    {
        m_blocked = true;
    }

    if (readback.armed)
    {
        m_armed_confirmed = true;
    }
    else if (m_session_active && m_armed_confirmed && m_arm_requested)
    {
        m_blocked = true;
    }
}

bool CBetaflightControlSession::writeControlFrame(
    const BetaflightControlConfig &config,
    const depilot::FCAttitudeDemand &demand,
    const BetaflightControlReadback &readback,
    const FrameWriter &writer)
{
    updateSafety(config, readback);
    if (!config.enabled || m_blocked || !readback.link_connected ||
        !readback.arming_disable_valid || !writer)
    {
        return false;
    }

    // Do not raise the arm AUX before ANGLE is confirmed and the receiver
    // stream has written one healthy low-arm frame. Otherwise a wrong or
    // missing ANGLE range can arm the aircraft in ACRO while the adapter
    // still believes it is preparing ANGLE control. When the FC is already
    // armed after that proof, keep the normal arm path high so the frame
    // itself does not disarm it during the mode transition.
    const bool receiver_stream_healthy =
        (readback.arming_disable_flags &
         (BETAFLIGHT_ARMING_DISABLED_RX_FAILSAFE |
          BETAFLIGHT_ARMING_DISABLED_FAILSAFE)) == 0;
    const bool frame_arm_requested =
        m_arm_requested && (readback.armed || readback.angle_mode) &&
        m_receiver_ready_for_arm && receiver_stream_healthy;

    std::vector<uint16_t> channels_us;
    if (!buildBetaflightControlFrame(config, demand,
                                     frame_arm_requested, m_angle_requested,
                                     readback, channels_us))
    {
        return false;
    }

    if (!writer(channels_us)) return false;
    if (!frame_arm_requested && receiver_stream_healthy)
    {
        m_receiver_ready_for_arm = true;
    }
    m_session_active = true;
    return true;
}

bool CBetaflightControlSession::sendAttitudeDemand(
    const BetaflightControlConfig &config,
    const depilot::FCAttitudeDemand &demand,
    const BetaflightControlReadback &readback,
    const FrameWriter &writer)
{
    // DE-Pilot attitude control is valid only in ANGLE. The first explicit
    // demand is the operator permission; construction or reconnect alone
    // never emits a frame.
    m_angle_requested = true;
    return writeControlFrame(config, demand, readback, writer);
}

bool CBetaflightControlSession::setArmed(
    const bool armed,
    const BetaflightControlConfig &config,
    const BetaflightControlReadback &readback,
    const FrameWriter &writer)
{
    updateSafety(config, readback);
    if (m_blocked || !readback.link_connected) return false;

    const bool previous_arm_requested = m_arm_requested;
    const bool previous_angle_requested = m_angle_requested;
    m_arm_requested = armed;
    if (armed)
    {
        // This adapter has no safe armed attitude-control mode other than
        // ANGLE. An arm request must never arm in ACRO first and switch
        // later.
        m_angle_requested = true;
    }
    if (writeControlFrame(config, depilot::neutralFCAttitudeDemand(),
                          readback, writer))
    {
        return true;
    }

    if (armed)
    {
        // Do not retain an arm request that never reached the FC. A later
        // link recovery must not turn it into an automatic arm.
        m_arm_requested = previous_arm_requested;
        m_angle_requested = previous_angle_requested;
    }
    // A failed disarm request stays low. Repeating disarm after a transient
    // write failure is safe; restoring the old arm request is not.
    return false;
}

bool CBetaflightControlSession::setAngleMode(
    const bool angle_mode,
    const BetaflightControlConfig &config,
    const BetaflightControlReadback &readback,
    const FrameWriter &writer)
{
    updateSafety(config, readback);
    if (m_blocked || !readback.link_connected) return false;

    const bool previous_angle_requested = m_angle_requested;
    m_angle_requested = angle_mode;
    if (writeControlFrame(config, depilot::neutralFCAttitudeDemand(),
                          readback, writer))
    {
        return true;
    }

    m_angle_requested = previous_angle_requested;
    return false;
}

void CBetaflightControlSession::releaseAttitudeControl()
{
    // There is no MSP release frame. Stopping fresh frames is the release:
    // the stock override becomes stale and receiver ownership returns, or a
    // pure RX_MSP receiver runs its configured failsafe. No stale demand is
    // replayed after this point.
    m_session_active = false;
    m_blocked = false;
    m_link_was_connected = false;
    m_angle_confirmed = false;
    m_armed_confirmed = false;
    m_receiver_healthy_seen = false;
    m_receiver_ready_for_arm = false;
    m_arm_requested = false;
    m_angle_requested = false;
}

} // namespace betaflight
} // namespace fcb
} // namespace de
