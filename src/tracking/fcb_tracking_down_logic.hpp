#ifndef FCB_TRACKING_DOWN_LOGIC_H_
#define FCB_TRACKING_DOWN_LOGIC_H_

/**
 * @file fcb_tracking_down_logic.hpp
 * @brief bus-free behaviour for the down camera (MV-0035): keeps the
 *  drone above the target in ALT_HOLD.
 *
 *  Input is the level-frame bearing (fcb_tracking_geometry.hpp) - for
 *  a down mount the elevation sits near -90 deg and the azimuth plus
 *  the depression angle describe where the target is on the ground.
 *  The range of this mount is the altitude: the horizontal ground
 *  offset of the target is range * tan(depression) along the azimuth.
 *
 *  The loop outputs body velocity demands (m/s, forward/right), so a
 *  GUIDED velocity mapping can replace the stick mapping later: the
 *  position error drives a proportional speed, and the measured
 *  bearing rate feeds forward as the relative ground speed of the
 *  target. One mapping then changes the velocity demand into a lean
 *  angle (a linear drag model, deg per m/s, limited by config) and
 *  the caller runs the ALT_HOLD stick mapping on that angle.
 *
 *  The same unit owns the inverse of CFCBMain::calculateChannels
 *  stage 3 - the tracking channel value [0,1000] that emits a wanted
 *  wire PWM - so the stick PWM the ArduPilot mapping computes is the
 *  PWM the FC receives.
 *
 *  Pure header: <cmath> + fcb_tracking_geometry.hpp only.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "fcb_tracking_geometry.hpp"

namespace de
{
namespace fcb
{
namespace tracking
{

constexpr double DOWN_TRACK_DEG_TO_RAD = 0.017453292519943295;

// literal kept in sync with TRACKING_CAMERA_DIRECTION_DOWN in
// de_common/de_databus/messages.hpp by a static_assert in the test
constexpr uint8_t DOWN_TRACK_DIRECTION_DOWN = 3;

/// config of the down-camera behaviour (de_pilot.tracking.quad.down)
struct DownTrackParams
{
    double pos_gain_per_s   = 1.0;   // position error -> speed gain (1/s)
    double max_speed_mps    = 3.0;   // cap on the velocity demand
    double rate_ff_gain     = 1.5;   // feedforward scale on the bearing rate
    double rate_tau_s       = 0.3;   // low-pass time constant of the rate estimate
    double err_tau_s        = 0.7;   // low-pass time constant of the error -
                                     // the mount's bearing jitters with the
                                     // drone's own attitude, and the
                                     // proportional term must not chase it
    double lean_deg_per_mps = 4.0;   // velocity demand -> lean angle model
    double max_lean_deg     = 10.0;  // config limit on the lean-angle demand -
                                     // a hard bank tilts the mount's FOV past
                                     // the target
    double deadband_m       = 0.3;   // position-error dead band
    double range_min_m      = 1.0;   // altitude clamp, low
    double range_max_m      = 150.0; // altitude clamp, high
};

/// controller memory - one per behaviour; a camera or status change
/// drops it (a stale rate estimate must not carry across a reset)
struct DownTrackState
{
    bool   initialized    = false;
    double err_fwd_meas_m = 0.0;   // filtered measured error
    double err_right_meas_m = 0.0;
    double err_fwd_m      = 0.0;   // previous deadbanded error
    double err_right_m    = 0.0;
    double rate_fwd_mps   = 0.0;   // filtered error rate (target speed - drone speed)
    double rate_right_mps = 0.0;
};

/// one update of the behaviour: body velocity demands plus the lean
/// angles the ALT_HOLD stick mapping consumes
struct DownTrackDemand
{
    double vel_fwd_mps   = 0.0;   // desired body velocity, + forward (m/s)
    double vel_right_mps = 0.0;   // desired body velocity, + right (m/s)
    double pitch_deg     = 0.0;   // lean demand, + = pitch forward (nose down)
    double roll_deg      = 0.0;   // lean demand, + = roll right
};

/**
 * @brief horizontal ground offset of the target in the level frame (m).
 *  The depression angle from straight down is elevation_deg + 90
 *  (clamped to 0..85 - a bearing at or above the horizon cannot come
 *  from a down mount, and the tan singularity stays out); the offset
 *  is range * tan(depression) resolved along the azimuth into forward
 *  and right components.
 */
inline bool downGroundError (const TrackingBearing &bearing,
                             const double range_m,
                             double &err_fwd_m, double &err_right_m)
{
    if (!bearing.ok) return false;
    const double depression_deg =
        std::clamp(bearing.elevation_deg + 90.0, 0.0, 85.0);
    const double horizontal_m =
        range_m * std::tan(depression_deg * DOWN_TRACK_DEG_TO_RAD);
    const double azimuth_rad = bearing.azimuth_deg * DOWN_TRACK_DEG_TO_RAD;
    err_fwd_m   = horizontal_m * std::cos(azimuth_rad);
    err_right_m = horizontal_m * std::sin(azimuth_rad);
    return true;
}

inline void downTrackReset (DownTrackState &state)
{
    state = DownTrackState();
}

/**
 * @brief may a LOST report emit the neutral-stick pulse (MV-0035
 *  review)? Only while DE-Pilot tracking owns the vehicle AND this
 *  down session really drove the sticks - a tracker that reports LOST
 *  during manual flight or another operation must not emit an RC
 *  override at all, and a session that never produced a demand has no
 *  sticks to return to neutral. The state reset after the first pulse
 *  makes a repeated LOST a no-op, so an engaged session emits the
 *  pulse exactly once.
 *
 * @param tracking_camera_direction  the stored mount direction - the
 *                                   pulse exists only for the down
 *                                   behaviour
 * @param depilot_tracking_current   CDEPilotManager::getCurrentOperation()
 *                                   == DEPILOT_OP_TRACKING
 * @param down_session_tracked       the behaviour ran at least one
 *                                   valid update this session
 *                                   (DownTrackState.initialized before
 *                                   the reset)
 * @param smart_rc_valid             the tracking channel mapping is
 *                                   configured (isTrackingActive)
 */
inline bool downLostNeutralMaySend (
    const uint8_t tracking_camera_direction,
    const bool depilot_tracking_current,
    const bool down_session_tracked,
    const bool smart_rc_valid)
{
    return (tracking_camera_direction == DOWN_TRACK_DIRECTION_DOWN) &&
           depilot_tracking_current &&
           down_session_tracked &&
           smart_rc_valid;
}

/**
 * @brief one update of the down-camera behaviour.
 * @param bearing    level-frame target bearing (ok == false is the
 *                   lost case: the state resets and the demand is zero,
 *                   which lands on neutral sticks)
 * @param range_m    the mount's range source - the altitude above the
 *                   target/ground (clamped to range_min..range_max)
 * @param dt_s       the measured update interval in seconds
 * @param params     the behaviour config
 * @param state      controller memory, reset on loss/camera change
 */
inline DownTrackDemand downTrackUpdate (const TrackingBearing &bearing,
                                        const double range_m,
                                        const double dt_s,
                                        const DownTrackParams &params,
                                        DownTrackState &state)
{
    DownTrackDemand demand;
    if (dt_s <= 0.0)
    {
        return demand;
    }

    const double range_clamped_m =
        std::clamp(range_m, params.range_min_m, params.range_max_m);
    double err_fwd_m = 0.0, err_right_m = 0.0;
    if (!downGroundError(bearing, range_clamped_m, err_fwd_m, err_right_m))
    {
        downTrackReset(state);
        return demand;
    }

    // low-pass the measured error - the bearing jitters with the
    // drone's own attitude, and the proportional term must not chase
    // the noise
    const double err_alpha = std::clamp(
        dt_s / (params.err_tau_s + dt_s), 0.0, 1.0);
    if (state.initialized)
    {
        state.err_fwd_meas_m +=
            err_alpha * (err_fwd_m - state.err_fwd_meas_m);
        state.err_right_meas_m +=
            err_alpha * (err_right_m - state.err_right_meas_m);
    }
    else
    {
        state.err_fwd_meas_m = err_fwd_m;
        state.err_right_meas_m = err_right_m;
    }

    // dead band on the filtered error - do not chase sub-deadband noise
    const double err_fwd_db =
        (std::abs(state.err_fwd_meas_m) < params.deadband_m)
            ? 0.0 : state.err_fwd_meas_m;
    const double err_right_db =
        (std::abs(state.err_right_meas_m) < params.deadband_m)
            ? 0.0 : state.err_right_meas_m;

    // filtered bearing rate: the derivative of the ground error is the
    // relative ground speed of the target (target speed - drone speed)
    if (state.initialized)
    {
        const double inst_fwd = (err_fwd_db - state.err_fwd_m) / dt_s;
        const double inst_right = (err_right_db - state.err_right_m) / dt_s;
        const double alpha = std::clamp(
            dt_s / (params.rate_tau_s + dt_s), 0.0, 1.0);
        state.rate_fwd_mps   += alpha * (inst_fwd - state.rate_fwd_mps);
        state.rate_right_mps += alpha * (inst_right - state.rate_right_mps);
    }
    state.err_fwd_m = err_fwd_db;
    state.err_right_m = err_right_db;
    state.initialized = true;

    // velocity demand: proportional on the position error plus the
    // feedforward of the measured rate
    const double max_speed = std::abs(params.max_speed_mps);
    demand.vel_fwd_mps = std::clamp(
        params.pos_gain_per_s * err_fwd_db +
        params.rate_ff_gain * state.rate_fwd_mps,
        -max_speed, max_speed);
    demand.vel_right_mps = std::clamp(
        params.pos_gain_per_s * err_right_db +
        params.rate_ff_gain * state.rate_right_mps,
        -max_speed, max_speed);

    // velocity -> lean angle: linear drag model, config-limited - a
    // target ahead leans the nose down (pitch forward, +), a target to
    // the right rolls right (+)
    const double max_lean = std::abs(params.max_lean_deg);
    demand.pitch_deg = std::clamp(
        demand.vel_fwd_mps * params.lean_deg_per_mps, -max_lean, max_lean);
    demand.roll_deg = std::clamp(
        demand.vel_right_mps * params.lean_deg_per_mps, -max_lean, max_lean);

    return demand;
}

/**
 * @brief inverse of the stage-3 scale in CFCBMain::calculateChannels:
 *  the tracking-channel value [0,1000] that makes the update path emit
 *  exactly the wanted wire PWM on a channel with the given min/max and
 *  DE-side reverse flag. The stick mapping's PWM is computed for the
 *  wire, so this conversion must hand the wire value back unchanged:
 *  a forward pitch lands BELOW the trim and reads as a tracking value
 *  above 500 on a reversed channel.
 */
inline int16_t trackingChannelValueFromPwm (const double pwm,
                                            const uint16_t ch_min_pwm,
                                            const uint16_t ch_max_pwm,
                                            const bool ch_reversed)
{
    double scaled;
    if (pwm <= 1500.0)
    {
        const double span = std::max(1500.0 - ch_min_pwm, 1.0);
        scaled = (pwm - 1500.0) * 500.0 / span;
    }
    else
    {
        const double span = std::max(ch_max_pwm - 1500.0, 1.0);
        scaled = (pwm - 1500.0) * 500.0 / span;
    }
    const double value = ch_reversed ? 500.0 - scaled : 500.0 + scaled;
    return static_cast<int16_t>(std::clamp(std::lround(value), 0l, 1000l));
}

} // namespace tracking
} // namespace fcb
} // namespace de

#endif
