#ifndef FCB_DE_PILOT_STICK_MAPPING_H_
#define FCB_DE_PILOT_STICK_MAPPING_H_

/**
 * @file fcb_de_pilot_stick_mapping.hpp
 * @brief bus-free ALT_HOLD stick mapping for DE-Pilot (GL-0404 C16 /
 *  MV-0042). In ALT_HOLD the ArduPilot throttle stick commands a climb
 *  rate (PILOT_SPD_UP / PILOT_SPD_DN - PILOT_SPEED_UP / PILOT_SPEED_DN
 *  on older firmware - around the THR_DZ dead zone), the yaw stick a
 *  yaw rate (PILOT_Y_RATE) and the roll and pitch sticks a lean angle
 *  (ANGLE_MAX). This unit is the inverse of that mapping: it takes a
 *  desired climb rate, yaw rate, roll angle and pitch angle and returns
 *  the RC PWM per channel that ArduPilot maps back to exactly that
 *  demand, so the DE-Pilot rate controller and the ArduPilot rate
 *  controller do not fight.
 *
 *  The trimmed channels (roll, pitch, yaw) mirror
 *  RC_Channel::norm_input_dz: the RCn_DZ dead zone sits around the
 *  trim, the usable span starts at trim +- dz, and RCn_REVERSED flips
 *  the sign of the demand a PWM produces. The throttle channel mirrors
 *  pwm_to_range_dz: its RCn_DZ eats into the bottom of the range and
 *  RCn_REVERSED mirrors the stick around the channel span.
 *
 *  Primitives only - no MAVLink SDK, no bus, no module state. The
 *  caller fills AltHoldStickParams at the boundary from the FC
 *  parameters (see fcb_de_pilot_stick_params.cpp); a test fills it
 *  directly. This header is the only place in src/de_pilot that
 *  computes ALT_HOLD stick PWM.
 *
 *  Demand sign conventions (the ArduPilot side, MV-0048 adapter):
 *   - climb_rate_ms  > 0 climbs (m/s)
 *   - yaw_rate_degs  > 0 yaws clockwise (deg/s)
 *   - roll_angle_deg > 0 rolls right (deg)
 *   - pitch_angle_deg> 0 pitches forward (nose down); the ArduPilot
 *     pitch channel maps high PWM to nose-up, so a forward lean
 *     lands BELOW the trim PWM.
 *
 *  Compiled-in defaults match a stock ArduPilot copter; the boundary
 *  layer replaces them with the live FC parameters
 *  (de_pilot.stick_mapping.* config keys are the documented fallbacks
 *  when a parameter read fails).
 */

#include <cstdint>
#include <algorithm>
#include <cmath>

namespace de
{
namespace fcb
{
namespace depilot
{

/**
 * @brief the FC-side inputs of the stick mapping, already converted to
 *  working units: speeds in m/s, rates in deg/s, angles in deg,
 *  throttle_deadzone in the 0..1000 throttle-control space ArduPilot
 *  uses (THR_DZ is documented in PWM microseconds and applies 1:1 in
 *  that space on a standard 1000 us channel span). The channel
 *  min/trim/max values come from the RCn_MIN/TRIM/MAX parameters of
 *  the channel each RCMAP function sits on.
 */
struct AltHoldStickParams
{
    double pilot_speed_up_ms;      // PILOT_SPD_UP (param m/s; legacy PILOT_SPEED_UP cm/s) -> m/s
    double pilot_speed_dn_ms;      // PILOT_SPD_DN (param m/s; legacy PILOT_SPEED_DN cm/s) -> m/s, resolved (0 = same as up)
    double throttle_deadzone;      // THR_DZ in throttle-control units 0..1000
    double pilot_yaw_rate_degs;    // PILOT_Y_RATE, deg/s
    double angle_max_deg;          // ANGLE_MAX (param cdeg) -> deg

    uint16_t throttle_min_pwm;
    uint16_t throttle_max_pwm;     // neutral is the midpoint, ArduPilot get_throttle_mid() = 500
    uint16_t throttle_dz_pwm;      // RCn_DZ of the throttle channel - dead zone at the bottom of the range
    bool     throttle_reversed;    // RCn_REVERSED of the throttle channel
    uint16_t roll_min_pwm;
    uint16_t roll_trim_pwm;
    uint16_t roll_max_pwm;
    uint16_t roll_dz_pwm;          // RCn_DZ of the roll channel - dead zone around the trim
    bool     roll_reversed;        // RCn_REVERSED of the roll channel
    uint16_t pitch_min_pwm;
    uint16_t pitch_trim_pwm;
    uint16_t pitch_max_pwm;
    uint16_t pitch_dz_pwm;         // RCn_DZ of the pitch channel
    bool     pitch_reversed;       // RCn_REVERSED of the pitch channel
    uint16_t yaw_min_pwm;
    uint16_t yaw_trim_pwm;
    uint16_t yaw_max_pwm;
    uint16_t yaw_dz_pwm;           // RCn_DZ of the yaw channel
    bool     yaw_reversed;         // RCn_REVERSED of the yaw channel
};

// stock ArduPilot copter values used when neither the FC parameter nor
// a config fallback supplies a value
constexpr AltHoldStickParams ALT_HOLD_STICK_DEFAULTS = {
    2.5,     // PILOT_SPD_UP default 2.5 m/s
    2.5,     // PILOT_SPD_DN resolved (0 falls back to up)
    100.0,   // THR_DZ default 100 (+-10 % dead zone)
    202.5,   // PILOT_Y_RATE default 202.5 deg/s
    30.0,    // ANGLE_MAX default 3000 cdeg
    1000, 2000,
    30,      // RCn_DZ stock 30 us on the throttle channel
    false,
    1000, 1500, 2000,
    20,      // RCn_DZ stock 20 us on roll
    false,
    1000, 1500, 2000,
    20,      // RCn_DZ stock 20 us on pitch
    false,
    1000, 1500, 2000,
    20,      // RCn_DZ stock 20 us on yaw
    false,
};

inline uint16_t clampPwmToRange (const double pwm,
                                 const uint16_t pwm_min,
                                 const uint16_t pwm_max)
{
    return static_cast<uint16_t>(
        std::clamp(static_cast<int>(std::lround(pwm)),
                   static_cast<int>(pwm_min), static_cast<int>(pwm_max)));
}

// throttle PWM <-> ArduPilot throttle-control units [0, 1000] - the
// same scale RC_Channel::pwm_to_range_dz produces: the RCn_DZ of the
// throttle channel is a dead zone at the bottom of the range, and
// RCn_REVERSED mirrors the stick around the channel span
inline double throttleControlFromPwm (const AltHoldStickParams &params,
                                      const uint16_t pwm)
{
    const double span = static_cast<double>(params.throttle_max_pwm) -
                        static_cast<double>(params.throttle_min_pwm);
    const double dz = std::clamp(static_cast<double>(params.throttle_dz_pwm),
                                 0.0, std::max(span, 0.0));
    const double usable = span - dz;
    if (usable <= 0.0) return 500.0;
    const double r_in = params.throttle_reversed
        ? static_cast<double>(params.throttle_max_pwm) -
          (static_cast<double>(pwm) - params.throttle_min_pwm)
        : static_cast<double>(pwm);
    const double bottom = static_cast<double>(params.throttle_min_pwm) + dz;
    if (r_in <= bottom) return 0.0;
    return std::min((r_in - bottom) * 1000.0 / usable, 1000.0);
}

inline uint16_t throttlePwmFromControl (const AltHoldStickParams &params,
                                        const double control)
{
    const double clamped = std::clamp(control, 0.0, 1000.0);
    const double span = static_cast<double>(params.throttle_max_pwm) -
                        static_cast<double>(params.throttle_min_pwm);
    const double dz = std::clamp(static_cast<double>(params.throttle_dz_pwm),
                                 0.0, std::max(span, 0.0));
    const double r_in = params.throttle_min_pwm + dz +
                        clamped / 1000.0 * (span - dz);
    const double pwm = params.throttle_reversed
        ? static_cast<double>(params.throttle_max_pwm) -
          (r_in - params.throttle_min_pwm)
        : r_in;
    return clampPwmToRange(pwm, params.throttle_min_pwm, params.throttle_max_pwm);
}

// the mid-stick position in throttle-control units -
// RC_Channel::get_control_mid: the control value of
// (RCn_MIN + RCn_MAX) / 2 after the channel dead zone, not a fixed 500
// when RCn_DZ is not zero
inline double throttleControlMid (const AltHoldStickParams &params)
{
    const double span = static_cast<double>(params.throttle_max_pwm) -
                        static_cast<double>(params.throttle_min_pwm);
    const double dz = std::clamp(static_cast<double>(params.throttle_dz_pwm),
                                 0.0, std::max(span, 0.0));
    const double usable = span - dz;
    if (usable <= 0.0) return 500.0;
    const int32_t mid_pwm = (static_cast<int32_t>(params.throttle_min_pwm) +
                             static_cast<int32_t>(params.throttle_max_pwm)) / 2;
    return (mid_pwm - (params.throttle_min_pwm + dz)) * 1000.0 / usable;
}

/**
 * @brief inverse of ArduPilot get_pilot_desired_climb_rate_ms: inside
 *  the THR_DZ dead zone around the mid stick the demand is 0; above it
 *  the deflection scales to PILOT_SPD_UP, below it to
 *  PILOT_SPD_DN. A demand at the speed limit lands at the channel
 *  end point.
 */
inline uint16_t throttlePwmForClimbRate (const AltHoldStickParams &params,
                                         const double climb_rate_ms)
{
    const double mid_stick = throttleControlMid(params);
    const double deadzone = std::clamp(params.throttle_deadzone, 0.0, 400.0);
    const double deadband_top = mid_stick + deadzone;
    const double deadband_bottom = mid_stick - deadzone;

    double control;
    if (climb_rate_ms > 0.0) {
        const double span = 1000.0 - deadband_top;
        control = deadband_top + (climb_rate_ms / params.pilot_speed_up_ms) * span;
    } else if (climb_rate_ms < 0.0) {
        const double span = deadband_bottom;
        control = deadband_bottom + (climb_rate_ms / params.pilot_speed_dn_ms) * span;
    } else {
        control = mid_stick;
    }
    return throttlePwmFromControl(params, control);
}

// the forward map, kept for tests and for callers that verify a stick
// position: PWM -> climb rate in m/s
inline double climbRateFromThrottlePwm (const AltHoldStickParams &params,
                                        const uint16_t pwm)
{
    const double control = throttleControlFromPwm(params, pwm);
    const double mid_stick = throttleControlMid(params);
    const double deadzone = std::clamp(params.throttle_deadzone, 0.0, 400.0);
    const double deadband_top = mid_stick + deadzone;
    const double deadband_bottom = mid_stick - deadzone;

    if (control > deadband_top) {
        return params.pilot_speed_up_ms * (control - deadband_top) / (1000.0 - deadband_top);
    }
    if (control < deadband_bottom) {
        return params.pilot_speed_dn_ms * (control - deadband_bottom) / deadband_bottom;
    }
    return 0.0;
}

/**
 * @brief a [-1, 1] stick fraction onto a trimmed channel, the inverse
 *  of RC_Channel::norm_input_dz: the RCn_DZ dead zone sits around the
 *  trim so the usable span starts at trim +- dz and zero demand lands
 *  at the trim itself; on an RCn_REVERSED channel the demand is
 *  mirrored, so a positive fraction lands BELOW the trim.
 */
inline uint16_t stickPwmFromFraction (const uint16_t pwm_min,
                                      const uint16_t pwm_trim,
                                      const uint16_t pwm_max,
                                      const uint16_t pwm_dz,
                                      const bool reversed,
                                      const double fraction)
{
    const double f = std::clamp(fraction, -1.0, 1.0);
    const double raw = reversed ? -f : f;
    const double dz_min = static_cast<double>(pwm_trim) - pwm_dz;
    const double dz_max = static_cast<double>(pwm_trim) + pwm_dz;

    double pwm;
    if (raw > 0.0) {
        const double span = static_cast<double>(pwm_max) - dz_max;
        pwm = (span > 0.0) ? dz_max + raw * span
                           : static_cast<double>(pwm_trim);
    } else if (raw < 0.0) {
        const double span = dz_min - static_cast<double>(pwm_min);
        pwm = (span > 0.0) ? dz_min + raw * span
                           : static_cast<double>(pwm_trim);
    } else {
        pwm = pwm_trim;
    }
    return clampPwmToRange(pwm, pwm_min, pwm_max);
}

// the forward map - RC_Channel::norm_input_dz on a PWM input, kept for
// tests and for callers that verify a stick position
inline double fractionFromStickPwm (const uint16_t pwm_min,
                                    const uint16_t pwm_trim,
                                    const uint16_t pwm_max,
                                    const uint16_t pwm_dz,
                                    const bool reversed,
                                    const uint16_t pwm)
{
    const double dz_min = static_cast<double>(pwm_trim) - pwm_dz;
    const double dz_max = static_cast<double>(pwm_trim) + pwm_dz;
    const double reverse_mul = reversed ? -1.0 : 1.0;
    if (static_cast<double>(pwm) < dz_min && dz_min > pwm_min) {
        return std::clamp(
            reverse_mul * (static_cast<double>(pwm) - dz_min) /
                (dz_min - static_cast<double>(pwm_min)),
            -1.0, 1.0);
    }
    if (static_cast<double>(pwm) > dz_max && pwm_max > dz_max) {
        return std::clamp(
            reverse_mul * (static_cast<double>(pwm) - dz_max) /
                (static_cast<double>(pwm_max) - dz_max),
            -1.0, 1.0);
    }
    return 0.0;
}

/**
 * @brief inverse of the ArduPilot yaw-stick mapping: the stick is a
 *  [-1, 1] fraction scaled by PILOT_Y_RATE, so a desired yaw rate of
 *  rate/max_rate lands at the matching deflection. Positive rate is a
 *  clockwise (right) yaw and lands above the trim PWM.
 */
inline uint16_t yawPwmForYawRate (const AltHoldStickParams &params,
                                  const double yaw_rate_degs)
{
    const double fraction = (params.pilot_yaw_rate_degs > 0.0)
        ? yaw_rate_degs / params.pilot_yaw_rate_degs : 0.0;
    return stickPwmFromFraction(params.yaw_min_pwm, params.yaw_trim_pwm,
                                params.yaw_max_pwm, params.yaw_dz_pwm,
                                params.yaw_reversed, fraction);
}

/**
 * @brief inverse of the ArduPilot lean-angle mapping on the roll
 *  channel: stick fraction * ANGLE_MAX. Positive roll is a right roll
 *  and lands above the trim PWM.
 */
inline uint16_t rollPwmForRollAngle (const AltHoldStickParams &params,
                                     const double roll_angle_deg)
{
    const double fraction = (params.angle_max_deg > 0.0)
        ? roll_angle_deg / params.angle_max_deg : 0.0;
    return stickPwmFromFraction(params.roll_min_pwm, params.roll_trim_pwm,
                                params.roll_max_pwm, params.roll_dz_pwm,
                                params.roll_reversed, fraction);
}

/**
 * @brief inverse of the ArduPilot lean-angle mapping on the pitch
 *  channel. The pitch channel maps high PWM to nose-up, so a positive
 *  (forward, nose-down) demand lands BELOW the trim PWM - the negative
 *  fraction is intentional.
 */
inline uint16_t pitchPwmForPitchAngle (const AltHoldStickParams &params,
                                       const double pitch_angle_deg)
{
    const double fraction = (params.angle_max_deg > 0.0)
        ? -pitch_angle_deg / params.angle_max_deg : 0.0;
    return stickPwmFromFraction(params.pitch_min_pwm, params.pitch_trim_pwm,
                                params.pitch_max_pwm, params.pitch_dz_pwm,
                                params.pitch_reversed, fraction);
}

/**
 * @brief the PID trim term on top of the mapped stick position (the
 *  "small trim term only" of GL-0404 C16): the stick mapping carries
 *  the demand, the PID only nudges it inside +-trim_max.
 */
inline uint16_t stickPwmWithTrim (const uint16_t base_pwm,
                                  const double trim_pwm,
                                  const double trim_max_pwm,
                                  const uint16_t pwm_min,
                                  const uint16_t pwm_max)
{
    const double bounded_trim =
        std::clamp(trim_pwm, -std::abs(trim_max_pwm), std::abs(trim_max_pwm));
    return clampPwmToRange(static_cast<double>(base_pwm) + bounded_trim,
                           pwm_min, pwm_max);
}

/**
 * @brief measured update interval for the DE-Pilot PIDs (GL-0404 C15):
 *  the controllers integrate and differentiate against the real
 *  elapsed time of the 10 Hz updateOperations() cycle, not a fixed
 *  10 ms. The caller keeps the timestamp of the previous update; the
 *  first call after a (re)start (last_update_us == 0) reports the
 *  nominal period and a stalled loop caps dt at max_s so the integral
 *  does not kick after a pause.
 */
inline double measuredPidDt (const uint64_t now_us,
                             const uint64_t last_update_us,
                             const double nominal_s = 0.1,
                             const double max_s = 1.0)
{
    if (last_update_us == 0 || now_us <= last_update_us)
    {
        return nominal_s;
    }
    const double dt = static_cast<double>(now_us - last_update_us) / 1000000.0;
    return std::min(dt, max_s);
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_STICK_MAPPING_H_
