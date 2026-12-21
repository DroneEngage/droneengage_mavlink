#ifndef FCB_DE_PILOT_FC_ADAPTER_LOGIC_H_
#define FCB_DE_PILOT_FC_ADAPTER_LOGIC_H_

/**
 * @file fcb_de_pilot_fc_adapter_logic.hpp
 * @brief bus-free helpers of the DE-Pilot flight-controller adapter
 *  boundary (MV-0070). The conversion helper does not duplicate the
 *  MV-0042 stick mapping; it calls the same functions the mapping
 *  tests exercise, then applies the adapter-private trim terms.
 */

#include <algorithm>
#include <cstdint>

#include "../global.hpp"
#include "../defines.hpp"
#include "fcb_de_pilot_fc_adapter.hpp"
#include "fcb_de_pilot_stick_mapping.hpp"

namespace de
{
namespace fcb
{
namespace depilot
{

constexpr uint64_t FC_ADAPTER_FEEDBACK_MAX_AGE_US = 1000000ULL;

inline bool fcAdapterSampleFresh (const uint64_t now_us,
                                  const uint64_t sample_time_us,
                                  const uint64_t max_age_us = FC_ADAPTER_FEEDBACK_MAX_AGE_US)
{
    return (sample_time_us != 0) && (now_us >= sample_time_us) &&
           ((now_us - sample_time_us) <= max_age_us);
}

inline FCAdapterScalarFeedback fcAdapterScalarFeedback (
    const double value,
    const uint64_t sample_time_us,
    const uint64_t now_us,
    const bool value_sane = true,
    const uint64_t max_age_us = FC_ADAPTER_FEEDBACK_MAX_AGE_US)
{
    FCAdapterScalarFeedback scalar;
    scalar.value = value;
    scalar.sample_time_us = sample_time_us;
    scalar.valid = value_sane &&
                   fcAdapterSampleFresh(now_us, sample_time_us, max_age_us);
    return scalar;
}

/**
 * @brief convert one physical attitude demand to the RC override PWM
 *  of the ArduPilot-style ALT_HOLD input. roll/pitch use the exact
 *  combined inverse from MV-0053; throttle and yaw use the MV-0042
 *  inverse. The trim inputs are adapter-private PWM corrections, not
 *  common-operation demands.
 */
inline void ardupilotAttitudeDemandPwm (
    const AltHoldStickParams &stick_params,
    const RCMAP_CHANNELS_MAP_INFO_STRUCT &rc_map,
    const FCAttitudeDemand &demand,
    const double throttle_trim_pwm,
    const double yaw_trim_pwm,
    const double throttle_trim_max_pwm,
    const double yaw_trim_max_pwm,
    uint16_t rc_channels[RC_CHANNELS_MAX])
{
    std::fill_n(rc_channels, RC_CHANNELS_MAX, UINT16_MAX);

    uint16_t roll_pwm, pitch_pwm;
    rollPitchPwmForLeanAngles(stick_params,
                              demand.roll_angle_deg,
                              demand.pitch_angle_deg,
                              roll_pwm, pitch_pwm);

    const uint16_t throttle_base_pwm =
        throttlePwmForClimbRate(stick_params, demand.climb_rate_ms);
    const uint16_t yaw_base_pwm =
        yawPwmForYawRate(stick_params, demand.yaw_rate_degs);

    rc_channels[rc_map.rcmap_roll] = roll_pwm;
    rc_channels[rc_map.rcmap_pitch] = pitch_pwm;
    rc_channels[rc_map.rcmap_throttle] = stickPwmWithTrim(
        throttle_base_pwm, throttle_trim_pwm, throttle_trim_max_pwm,
        stick_params.throttle_min_pwm, stick_params.throttle_max_pwm);
    rc_channels[rc_map.rcmap_yaw] = stickPwmWithTrim(
        yaw_base_pwm, yaw_trim_pwm, yaw_trim_max_pwm,
        stick_params.yaw_min_pwm, stick_params.yaw_max_pwm);
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_FC_ADAPTER_LOGIC_H_
