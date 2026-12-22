#include "fcb_betaflight_altitude.hpp"

#include <algorithm>
#include <cmath>

namespace de
{
namespace fcb
{
namespace betaflight
{

namespace
{

constexpr double DERIVATIVE_FILTER_ALPHA = 0.2;

double clampDouble(const double value, const double minimum, const double maximum)
{
    return std::min(maximum, std::max(minimum, value));
}

bool jsonNumber(const nlohmann::json &object,
                const char *name,
                double &value)
{
    if (!object.contains(name) || !object[name].is_number()) return false;
    value = object[name].get<double>();
    return true;
}

bool numericField(const nlohmann::json &object, const char *name)
{
    return !object.contains(name) || object[name].is_number();
}

bool altitudeLoopTypesValid(const nlohmann::json &section)
{
    return numericField(section, "pid_p") &&
           numericField(section, "pid_i") &&
           numericField(section, "pid_d") &&
           numericField(section, "integral_limit_us") &&
           numericField(section, "correction_limit_us") &&
           numericField(section, "nominal_dt_s") &&
           numericField(section, "max_dt_s") &&
           numericField(section, "max_derived_vertical_speed_ms");
}

bool finiteNumber(const double value)
{
    return std::isfinite(value);
}

bool scalarValid(const depilot::FCAdapterScalarFeedback &scalar)
{
    return scalar.valid && finiteNumber(scalar.value) &&
           (scalar.sample_time_us != 0);
}

double measuredLoopDt(const uint64_t now_us,
                      const uint64_t last_update_us,
                      const double nominal_s,
                      const double max_s)
{
    if ((last_update_us == 0) || (now_us <= last_update_us))
    {
        return nominal_s;
    }
    const double dt = static_cast<double>(now_us - last_update_us) / 1000000.0;
    return std::min(dt, max_s);
}

uint16_t clampThrottleLogical(const BetaflightChannelScale &scale,
                              const double throttle_us)
{
    return static_cast<uint16_t>(std::lround(clampDouble(
        throttle_us, scale.min_us, scale.max_us)));
}

} // namespace

BetaflightAltitudeLoopConfig betaflightAltitudeLoopConfigFromJson(
    const nlohmann::json &jsonConfig)
{
    BetaflightAltitudeLoopConfig config;
    if (!jsonConfig.is_object() || !jsonConfig.contains("betaflight_control") ||
        !jsonConfig["betaflight_control"].is_object() ||
        !jsonConfig["betaflight_control"].contains("altitude_loop"))
    {
        return config;
    }

    const nlohmann::json &section = jsonConfig["betaflight_control"]["altitude_loop"];
    if (!section.is_object())
    {
        config.valid = false;
        config.invalid_reason = "altitude_loop must be an object";
        return config;
    }

    jsonNumber(section, "pid_p", config.pid_p);
    jsonNumber(section, "pid_i", config.pid_i);
    jsonNumber(section, "pid_d", config.pid_d);
    jsonNumber(section, "integral_limit_us", config.integral_limit_us);
    jsonNumber(section, "correction_limit_us", config.correction_limit_us);
    jsonNumber(section, "nominal_dt_s", config.nominal_dt_s);
    jsonNumber(section, "max_dt_s", config.max_dt_s);
    jsonNumber(section, "max_derived_vertical_speed_ms",
               config.max_derived_vertical_speed_ms);

    config.valid = validateBetaflightAltitudeLoopConfig(
        config, &config.invalid_reason);
    if (!altitudeLoopTypesValid(section))
    {
        config.valid = false;
        config.invalid_reason = "altitude_loop field has the wrong JSON type";
    }
    return config;
}

bool validateBetaflightAltitudeLoopConfig(
    const BetaflightAltitudeLoopConfig &config,
    std::string *reason)
{
    const auto fail = [reason](const char *text) {
        if (reason != nullptr) *reason = text;
        return false;
    };

    if (!finiteNumber(config.pid_p) || (config.pid_p <= 0.0) ||
        (config.pid_p > 500.0))
        return fail("altitude pid_p must be in the 0..500 us/(m/s) range");
    if (!finiteNumber(config.pid_i) || (config.pid_i <= 0.0) ||
        (config.pid_i > 500.0))
        return fail("altitude pid_i must be in the 0..500 us/(m/s s) range");
    if (!finiteNumber(config.pid_d) || (config.pid_d < 0.0) ||
        (config.pid_d > 200.0))
        return fail("altitude pid_d must be in the 0..200 range");
    if (!finiteNumber(config.integral_limit_us) ||
        (config.integral_limit_us <= 0.0) ||
        (config.integral_limit_us > 500.0))
        return fail("altitude integral limit must be in the 0..500 us range");
    if (!finiteNumber(config.correction_limit_us) ||
        (config.correction_limit_us <= 0.0) ||
        (config.correction_limit_us > 500.0))
        return fail("altitude correction limit must be in the 0..500 us range");
    if (!finiteNumber(config.nominal_dt_s) ||
        (config.nominal_dt_s < 0.02) || (config.nominal_dt_s > 0.5))
        return fail("altitude nominal dt must be in the 0.02..0.5 s range");
    if (!finiteNumber(config.max_dt_s) ||
        (config.max_dt_s < config.nominal_dt_s) ||
        (config.max_dt_s > 2.0))
        return fail("altitude max dt must be nominal..2.0 s");
    if (!finiteNumber(config.max_derived_vertical_speed_ms) ||
        (config.max_derived_vertical_speed_ms < 1.0) ||
        (config.max_derived_vertical_speed_ms > 30.0))
        return fail("derived vertical-speed limit must be in the 1..30 m/s range");
    return true;
}

uint16_t betaflightThrottleOutputUs(
    const BetaflightChannelScale &scale,
    const double logical_throttle_us)
{
    const uint16_t logical_us = clampThrottleLogical(scale, logical_throttle_us);
    if (!scale.reversed) return logical_us;

    const double reversed = static_cast<double>(scale.max_us) -
        (static_cast<double>(logical_us) - static_cast<double>(scale.min_us));
    return clampThrottleLogical(scale, reversed);
}

bool betaflightSetFrameThrottle(
    const BetaflightControlConfig &config,
    const uint16_t throttle_us,
    std::vector<uint16_t> &channels_us)
{
    if ((config.throttle_channel == 0) ||
        (config.throttle_channel > channels_us.size()))
    {
        return false;
    }
    channels_us[config.throttle_channel - 1] = throttle_us;
    return true;
}

void CBetaflightAltitudeLoop::reset()
{
    m_integral_us = 0.0;
    m_previous_error = 0.0;
    m_filtered_derivative = 0.0;
    m_last_dt_s = 0.0;
    m_last_update_us = 0;
    m_throttle_us = 0;
    m_output_valid = false;
    m_have_error = false;
    m_feedback_valid = false;
    m_altitude_history_valid = false;
    m_last_altitude_m = 0.0;
    m_last_altitude_sample_time_us = 0;
}

void CBetaflightAltitudeLoop::softReset()
{
    m_previous_error = 0.0;
    m_filtered_derivative = 0.0;
    m_last_dt_s = 0.0;
    m_last_update_us = 0;
    m_have_error = false;
}

uint16_t CBetaflightAltitudeLoop::update(
    const BetaflightAltitudeLoopConfig &config,
    const BetaflightChannelScale &throttle_scale,
    const double desired_climb_rate_ms,
    const BetaflightAltitudeFeedback &feedback,
    const uint64_t now_us)
{
    if (!m_output_valid)
    {
        // Stock MSP gives no throttle readback. The receiver trim is only
        // the initial seed for the first frame; the loop state below owns
        // the output afterwards. It is not treated as a hover value.
        m_throttle_us = betaflightThrottleOutputUs(
            throttle_scale, throttle_scale.trim_us);
        m_output_valid = true;
    }

    const bool height_valid = scalarValid(feedback.altitude_m);
    const bool vario_valid = scalarValid(feedback.vertical_speed_ms);

    double measured_vertical_speed_ms = 0.0;
    bool measurement_valid = false;
    if (height_valid)
    {
        if (vario_valid)
        {
            measured_vertical_speed_ms = feedback.vertical_speed_ms.value;
            measurement_valid = true;
        }
        else if (m_altitude_history_valid &&
                 (feedback.altitude_m.sample_time_us >
                  m_last_altitude_sample_time_us))
        {
            const double altitude_dt_s =
                static_cast<double>(feedback.altitude_m.sample_time_us -
                                    m_last_altitude_sample_time_us) / 1000000.0;
            if ((altitude_dt_s > 0.0) && (altitude_dt_s <= config.max_dt_s))
            {
                const double derived_speed =
                    (feedback.altitude_m.value - m_last_altitude_m) / altitude_dt_s;
                if (finiteNumber(derived_speed) &&
                    (std::fabs(derived_speed) <= config.max_derived_vertical_speed_ms))
                {
                    measured_vertical_speed_ms = derived_speed;
                    measurement_valid = true;
                }
            }
        }

        if (!m_altitude_history_valid ||
            (feedback.altitude_m.sample_time_us >= m_last_altitude_sample_time_us))
        {
            m_last_altitude_m = feedback.altitude_m.value;
            m_last_altitude_sample_time_us = feedback.altitude_m.sample_time_us;
            m_altitude_history_valid = true;
        }
    }

    if (!measurement_valid || !finiteNumber(desired_climb_rate_ms))
    {
        // The specified sensor-loss response is a frozen throttle. The
        // integral does not consume unobserved time, and the derivative
        // does not jump when feedback returns.
        m_feedback_valid = false;
        m_have_error = false;
        m_filtered_derivative = 0.0;
        m_last_update_us = 0;
        m_last_dt_s = 0.0;
        return m_throttle_us;
    }

    const double dt_s = measuredLoopDt(now_us, m_last_update_us,
                                       config.nominal_dt_s,
                                       config.max_dt_s);
    m_last_update_us = now_us;
    m_last_dt_s = dt_s;

    const double error_ms = desired_climb_rate_ms - measured_vertical_speed_ms;
    const double proportional_us = config.pid_p * error_ms;

    double derivative_us = 0.0;
    if ((config.pid_d != 0.0) && m_have_error && (dt_s > 0.0))
    {
        const double raw_derivative = (error_ms - m_previous_error) / dt_s;
        m_filtered_derivative =
            DERIVATIVE_FILTER_ALPHA * raw_derivative +
            (1.0 - DERIVATIVE_FILTER_ALPHA) * m_filtered_derivative;
        derivative_us = config.pid_d * m_filtered_derivative;
    }
    else if (!m_have_error)
    {
        m_filtered_derivative = 0.0;
    }

    const double candidate_integral_us = clampDouble(
        m_integral_us + config.pid_i * error_ms * dt_s,
        -config.integral_limit_us,
        config.integral_limit_us);
    const double candidate_correction_us =
        proportional_us + derivative_us + candidate_integral_us;
    const double logical_candidate_us =
        static_cast<double>(throttle_scale.trim_us) + candidate_correction_us;

    const bool positive_saturation =
        ((candidate_correction_us >= config.correction_limit_us) ||
         (logical_candidate_us >= throttle_scale.max_us)) &&
        (error_ms > 0.0);
    const bool negative_saturation =
        ((candidate_correction_us <= -config.correction_limit_us) ||
         (logical_candidate_us <= throttle_scale.min_us)) &&
        (error_ms < 0.0);

    if (!positive_saturation && !negative_saturation)
    {
        m_integral_us = candidate_integral_us;
    }

    const double correction_us = clampDouble(
        proportional_us + derivative_us + m_integral_us,
        -config.correction_limit_us,
        config.correction_limit_us);
    const double logical_output_us = clampDouble(
        static_cast<double>(throttle_scale.trim_us) + correction_us,
        throttle_scale.min_us,
        throttle_scale.max_us);

    m_throttle_us = betaflightThrottleOutputUs(
        throttle_scale, logical_output_us);
    m_previous_error = error_ms;
    m_have_error = true;
    m_feedback_valid = true;
    return m_throttle_us;
}

} // namespace betaflight
} // namespace fcb
} // namespace de
