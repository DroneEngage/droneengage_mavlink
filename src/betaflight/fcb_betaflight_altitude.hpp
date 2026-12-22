#ifndef FCB_BETAFLIGHT_ALTITUDE_H_
#define FCB_BETAFLIGHT_ALTITUDE_H_

/**
 * @file fcb_betaflight_altitude.hpp
 * @brief climb-rate-to-throttle conversion for the stock-Betaflight
 *  DE-Pilot adapter (MV-0076). Stock Betaflight ANGLE controls attitude
 *  only. The throttle channel is a direct receiver input, so DE-Pilot
 *  closes the vertical loop here from validated relative height,
 *  vertical speed and measured update time.
 *
 *  The first output uses the configured receiver trim only as a neutral
 *  seed. It is not a fixed hover PWM assumption: the measured climb-rate
 *  error and the integral state own the output after that seed. When
 *  vertical feedback becomes invalid, the safe response is to freeze the
 *  last throttle output and stop integrating. Feedback recovery starts
 *  with the nominal dt; the unknown outage is not integrated.
 */

#include <cstdint>
#include <string>
#include <vector>

#include "../de_common/helpers/json_nlohmann.hpp"
#include "../de_pilot/fcb_de_pilot_fc_adapter.hpp"
#include "fcb_betaflight_control.hpp"

namespace de
{
namespace fcb
{
namespace betaflight
{

struct BetaflightAltitudeLoopConfig
{
    bool valid = true;
    std::string invalid_reason;

    // Gains convert a climb-rate error in m/s to a throttle correction
    // in microseconds. The integral term is required because a receiver
    // trim value is not a hover throttle value.
    double pid_p = 100.0;
    double pid_i = 60.0;
    double pid_d = 0.0;
    double integral_limit_us = 200.0;
    double correction_limit_us = 400.0;
    double nominal_dt_s = 0.1;
    double max_dt_s = 1.0;
    double max_derived_vertical_speed_ms = 10.0;
};

struct BetaflightAltitudeFeedback
{
    depilot::FCAdapterScalarFeedback altitude_m;
    depilot::FCAdapterScalarFeedback vertical_speed_ms;
};

BetaflightAltitudeLoopConfig betaflightAltitudeLoopConfigFromJson(
    const nlohmann::json &jsonConfig);
bool validateBetaflightAltitudeLoopConfig(
    const BetaflightAltitudeLoopConfig &config,
    std::string *reason = nullptr);

/** @brief map a logical throttle pulse onto a possibly reversed channel. */
uint16_t betaflightThrottleOutputUs(
    const BetaflightChannelScale &scale,
    const double logical_throttle_us);

/** @brief replace the throttle position in one already built control frame. */
bool betaflightSetFrameThrottle(
    const BetaflightControlConfig &config,
    const uint16_t throttle_us,
    std::vector<uint16_t> &channels_us);

class CBetaflightAltitudeLoop
{
public:
    void reset();

    /**
     * @brief clear the transient error state but keep the learned hover
     *  integral and the output. A new vertical operation uses this reset:
     *  the integral is the measured hover correction, so a hard reset
     *  mid-flight would snap the throttle back to the neutral seed. The
     *  hard reset() stays for disarm, mode exit and pilot takeover, where
     *  the loop ownership ends.
     */
    void softReset();

    uint16_t update(
        const BetaflightAltitudeLoopConfig &config,
        const BetaflightChannelScale &throttle_scale,
        const double desired_climb_rate_ms,
        const BetaflightAltitudeFeedback &feedback,
        const uint64_t now_us);

    bool feedbackValid() const { return m_feedback_valid; }
    double integralUs() const { return m_integral_us; }
    double lastDtSeconds() const { return m_last_dt_s; }
    double lastErrorMs() const { return m_previous_error; }
    uint16_t throttleUs() const { return m_throttle_us; }

private:
    double m_integral_us = 0.0;
    double m_previous_error = 0.0;
    double m_filtered_derivative = 0.0;
    double m_last_dt_s = 0.0;
    uint64_t m_last_update_us = 0;
    uint16_t m_throttle_us = 0;
    bool m_output_valid = false;
    bool m_have_error = false;
    bool m_feedback_valid = false;
    bool m_altitude_history_valid = false;
    double m_last_altitude_m = 0.0;
    uint64_t m_last_altitude_sample_time_us = 0;
};

} // namespace betaflight
} // namespace fcb
} // namespace de

#endif // FCB_BETAFLIGHT_ALTITUDE_H_
