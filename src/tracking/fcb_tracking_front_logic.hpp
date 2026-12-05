#ifndef FCB_TRACKING_FRONT_LOGIC_H_
#define FCB_TRACKING_FRONT_LOGIC_H_

/**
 * @file fcb_tracking_front_logic.hpp
 * @brief bus-free behaviour for the front camera (MV-0036): a range
 *  loop plus an aim state machine replaces the old intercept-style
 *  forward logic.
 *
 *  Direction control: the level-frame bearing (fcb_tracking_geometry.hpp)
 *  points at the target - a yaw-rate demand puts the azimuth at 0 and a
 *  climb-rate demand puts the elevation at 0 (elevation_enabled can turn
 *  the climb part off). Roll stays neutral: a copter yaws onto the
 *  target, it does not translate sideways.
 *
 *  Range control: the measurement is the box-size ratio - the `box`
 *  field of 1043 gives the tracked box as a fraction of the frame
 *  (box_w * box_h). Because ratio ~ size^2 / distance^2 the loop works
 *  on the range proxy 1/sqrt(ratio), which is proportional to the
 *  distance: the forward velocity demand holds the proxy at a
 *  setpoint, the setpoint being the box ratio the aim wants.
 *
 *  Aims (the `am` field of DEPilot_Control 1081):
 *   KEEP      holds the setpoint ratio - the default, captured from the
 *             box size seen when tracking starts; the operator's `sd`
 *             steps move it (each step = setpoint_step_factor on the
 *             ratio, +n farther / -n closer).
 *   FLY_TO    drives the setpoint to the full frame and keeps closing
 *             until contact - no stop at a minimum distance (human
 *             decision). The forward demand is capped at
 *             closing_speed_mps from config.
 *   FLY_AWAY  drives the setpoint down to away_setpoint_ratio while the
 *             target stays in view - the drone backs off to the
 *             farthest hold the mount still sees.
 *  FLY_TO may engage only through an operator command
 *  (frontTrackApplyAim with operator_command true) - a detection or the
 *  auto_enable_on_detection path never carries an aim and a session
 *  always starts on KEEP.
 *
 *  The output is the same contract the down behaviour emits: a body
 *  velocity demand (forward only - yaw and climb handle the other
 *  axes) turned into a lean angle, so the caller runs the one
 *  ALT_HOLD stick mapping (MV-0042/53/54) on yaw rate, climb rate and
 *  pitch.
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

// literal kept in sync with TRACKING_CAMERA_DIRECTION_FRONT in
// de_common/de_databus/messages.hpp by a static_assert in the test
constexpr uint8_t FRONT_TRACK_DIRECTION_FRONT = 1;

/// aim values - literals kept in sync with DEPILOT_TRACKING_AIM_* in
/// de_common/de_databus/messages.hpp (the `am` field of 1081)
constexpr int FRONT_TRACK_AIM_KEEP     = 0;
constexpr int FRONT_TRACK_AIM_FLY_TO   = 1;
constexpr int FRONT_TRACK_AIM_FLY_AWAY = 2;

/// config of the front-camera behaviour (de_pilot.tracking.quad.front)
struct FrontTrackParams
{
    double yaw_gain_per_deg    = 2.0;     // azimuth deg -> yaw rate deg/s
    double max_yaw_rate_degs   = 45.0;    // cap on the yaw-rate demand
    double azimuth_deadband_deg = 1.0;    // |azimuth| inside -> no yaw
    bool   elevation_enabled   = true;    // false -> throttle neutral, no climb
    double climb_gain_per_deg  = 0.1;     // elevation deg -> climb rate m/s
    double max_climb_rate_ms   = 1.5;     // cap on the climb-rate demand
    double elevation_deadband_deg = 1.0;  // |elevation| inside -> no climb
    double range_gain          = 0.35;    // proxy error -> forward speed (m/s)
    double range_deadband_frac = 0.03;    // |ratio - sp|/sp inside -> no move
    double err_tau_s           = 0.4;     // low-pass on the measured ratio
    double rate_tau_s          = 0.3;     // low-pass on the proxy error rate
    double rate_ff_gain        = 0.5;     // feedforward scale on that rate
    double max_speed_mps       = 2.0;     // cap on the forward demand (both
                                          // directions; FLY_TO uses the
                                          // closing cap instead)
    double closing_speed_mps   = 1.0;     // FLY_TO forward cap - the
                                          // closing-speed limit
    double lean_deg_per_mps    = 4.0;     // velocity demand -> lean angle
    double max_lean_deg        = 12.0;    // config limit on the pitch lean
    double setpoint_step_factor = 1.5;    // ratio multiplier per `sd` step
    double away_setpoint_ratio = 0.0001;  // FLY_AWAY setpoint (frame fraction)
    double min_setpoint_ratio  = 0.00001; // lower clamp for stepped setpoints
    double full_frame_ratio    = 1.0;     // FLY_TO setpoint - contact
};

/// controller memory plus the session aim - a session start
/// (ENABLED/STOPPED) resets all of it, a LOST only the filters and a
/// camera change the filters plus the captured setpoint
struct FrontTrackState
{
    int    aim = FRONT_TRACK_AIM_KEEP;   // session aim, KEEP by default
    double setpoint_ratio = 0.0;         // KEEP setpoint (box fraction)
    bool   setpoint_captured = false;    // first box of the session seen
    bool   initialized = false;          // a valid update ran (drove sticks)
    bool   box_primed = false;           // the ratio filter holds a real
                                         // box (an update without a box
                                         // must not prime it to 0)
    double ratio_meas = 0.0;             // filtered measured box ratio
    double err_proxy_prev = 0.0;         // previous deadbanded proxy error
    double rate_est = 0.0;               // filtered proxy error rate
};

/// one update of the behaviour: yaw-rate and climb-rate demands plus
/// the forward velocity and the pitch lean the stick mapping consumes
struct FrontTrackDemand
{
    double yaw_rate_degs  = 0.0;   // + = yaw right (clockwise)
    double climb_rate_ms  = 0.0;   // + = climb (m/s)
    double vel_fwd_mps    = 0.0;   // + = fly forward (m/s)
    double pitch_deg      = 0.0;   // + = pitch forward (nose down)
};

/// the range proxy: proportional to distance - a smaller box reads
/// larger. ratio 0/invalid -> +inf handled by the caller
inline double frontRangeProxy (const double box_ratio)
{
    return 1.0 / std::sqrt(std::max(box_ratio, 1e-12));
}

/// full reset at a session boundary (ENABLED / STOPPED): aim back to
/// the KEEP default, the captured setpoint dropped, the filters cleared
inline void frontTrackSessionReset (FrontTrackState &state)
{
    state = FrontTrackState();
}

/// a LOST clears only the loop filters - the session aim and its
/// setpoint survive a flickering frame
inline void frontTrackLoopReset (FrontTrackState &state)
{
    state.initialized = false;
    state.box_primed = false;
    state.ratio_meas = 0.0;
    state.err_proxy_prev = 0.0;
    state.rate_est = 0.0;
}

/// a camera/mount change: the loop restarts and the KEEP setpoint
/// recaptures - a different FOV reads a different ratio for the same
/// distance; the aim itself survives
inline void frontTrackCameraReset (FrontTrackState &state)
{
    frontTrackLoopReset(state);
    state.setpoint_captured = false;
}

/// the `am` field value -> aim, or -1 on an unknown code
inline int frontTrackAimFromWire (const int am)
{
    switch (am)
    {
    case FRONT_TRACK_AIM_KEEP:
    case FRONT_TRACK_AIM_FLY_TO:
    case FRONT_TRACK_AIM_FLY_AWAY:
        return am;
    default:
        return -1;
    }
}

/**
 * @brief apply an aim change. FLY_TO requires an operator command
 *  (MV-0036: it starts only from the GCS, never from a detection or
 *  auto_enable_on_detection) - a non-operator source is refused and
 *  the session keeps its aim; every other aim change is accepted from
 *  either source.
 */
inline bool frontTrackApplyAim (FrontTrackState &state,
                                const int aim,
                                const bool operator_command)
{
    if (frontTrackAimFromWire(aim) < 0) return false;
    if ((aim == FRONT_TRACK_AIM_FLY_TO) && !operator_command) return false;
    state.aim = aim;
    return true;
}

/**
 * @brief move the KEEP setpoint by `steps`: the operator's increase
 *  (+n) moves the hold distance farther - the ratio setpoint divides
 *  by setpoint_step_factor per step; a decrease (-n) brings it closer
 *  - multiplies. The clamp keeps the setpoint inside the measurable
 *  range (below min_setpoint_ratio the box is invisible, above the
 *  full frame meaningless).
 */
inline void frontTrackApplySetpointSteps (FrontTrackState &state,
                                          const int steps,
                                          const FrontTrackParams &params)
{
    if ((steps == 0) || !state.setpoint_captured) return;
    const double factor = std::pow(
        std::max(params.setpoint_step_factor, 1.0), -steps);
    state.setpoint_ratio = std::clamp(
        state.setpoint_ratio * factor,
        params.min_setpoint_ratio, params.full_frame_ratio);
}

/**
 * @brief may a LOST report emit the neutral-stick pulse for the front
 *  mount? Same contract as the down gate (MV-0035 review): only while
 *  DE-Pilot tracking owns the vehicle AND this front session really
 *  drove the sticks - a tracker that reports LOST during manual flight
 *  or another operation must not emit an RC override at all, and a
 *  session that never produced a demand has no sticks to return to
 *  neutral. The state reset after the first pulse makes a repeated
 *  LOST a no-op, so an engaged session emits the pulse exactly once.
 */
inline bool frontLostNeutralMaySend (
    const uint8_t tracking_camera_direction,
    const bool depilot_tracking_current,
    const bool front_session_tracked,
    const bool smart_rc_valid)
{
    return (tracking_camera_direction == FRONT_TRACK_DIRECTION_FRONT) &&
           depilot_tracking_current &&
           front_session_tracked &&
           smart_rc_valid;
}

/**
 * @brief one update of the front-camera behaviour.
 * @param bearing   level-frame target bearing (ok == false is the
 *                  lost case: the loop resets and the demand is zero,
 *                  which lands on neutral sticks)
 * @param box_w,box_h  the tracked box as a fraction of the frame
 *                  (0..1 each); a zero side means no usable size - the
 *                  direction demands still run, the range term stays 0
 * @param dt_s      the measured update interval in seconds
 * @param params    the behaviour config
 * @param state     controller memory + session aim
 */
inline FrontTrackDemand frontTrackUpdate (const TrackingBearing &bearing,
                                          const double box_w,
                                          const double box_h,
                                          const double dt_s,
                                          const FrontTrackParams &params,
                                          FrontTrackState &state)
{
    FrontTrackDemand demand;
    if (dt_s <= 0.0)
    {
        return demand;
    }

    if (!bearing.ok)
    {
        frontTrackLoopReset(state);
        return demand;
    }

    // direction: yaw puts the azimuth at 0 - target right (+) yaws
    // right (clockwise, +); climb puts the elevation at 0 - target
    // above (+) climbs (+); elevation_enabled gates the climb part
    const double azimuth_db =
        (std::abs(bearing.azimuth_deg) < params.azimuth_deadband_deg)
            ? 0.0 : bearing.azimuth_deg;
    demand.yaw_rate_degs = std::clamp(
        params.yaw_gain_per_deg * azimuth_db,
        -std::abs(params.max_yaw_rate_degs),
        std::abs(params.max_yaw_rate_degs));
    if (params.elevation_enabled)
    {
        const double elevation_db =
            (std::abs(bearing.elevation_deg) < params.elevation_deadband_deg)
                ? 0.0 : bearing.elevation_deg;
        demand.climb_rate_ms = std::clamp(
            params.climb_gain_per_deg * elevation_db,
            -std::abs(params.max_climb_rate_ms),
            std::abs(params.max_climb_rate_ms));
    }

    // range: the box ratio is the measurement. KEEP captures the first
    // box of the session as its setpoint (the default aim holds the
    // distance seen when tracking starts); FLY_TO drives to the full
    // frame - contact; FLY_AWAY drives to the far setpoint
    const double box_ratio = std::clamp(box_w, 0.0, 1.0) *
                             std::clamp(box_h, 0.0, 1.0);
    if (box_ratio > 0.0)
    {
        // low-pass the measured ratio - the box jitters with the drone's
        // own attitude and the proportional term must not chase it
        const bool had_measurement = state.box_primed;
        const double alpha = std::clamp(
            dt_s / (params.err_tau_s + dt_s), 0.0, 1.0);
        if (had_measurement)
        {
            state.ratio_meas += alpha * (box_ratio - state.ratio_meas);
        }
        else
        {
            state.ratio_meas = box_ratio;
            state.box_primed = true;
        }

        if ((state.aim == FRONT_TRACK_AIM_KEEP) &&
            !state.setpoint_captured)
        {
            state.setpoint_ratio = state.ratio_meas;
            state.setpoint_captured = true;
        }

        double setpoint_ratio;
        switch (state.aim)
        {
        case FRONT_TRACK_AIM_FLY_TO:
            setpoint_ratio = params.full_frame_ratio;
            break;
        case FRONT_TRACK_AIM_FLY_AWAY:
            setpoint_ratio = params.away_setpoint_ratio;
            break;
        case FRONT_TRACK_AIM_KEEP:
        default:
            setpoint_ratio = state.setpoint_captured
                ? state.setpoint_ratio : state.ratio_meas;
            break;
        }
        setpoint_ratio = std::clamp(setpoint_ratio,
                                    params.min_setpoint_ratio,
                                    params.full_frame_ratio);

        // deadband on the relative ratio error, then the proxy error:
        // measured box smaller than the setpoint -> proxy error + ->
        // fly forward
        double err_proxy = 0.0;
        if (std::abs(state.ratio_meas - setpoint_ratio) >=
            params.range_deadband_frac * setpoint_ratio)
        {
            err_proxy = frontRangeProxy(state.ratio_meas) -
                        frontRangeProxy(setpoint_ratio);
        }

        // filtered rate of the proxy error = the closing speed the
        // target adds; feedforward keeps the distance when the target
        // recedes or approaches. Only a measurement that follows another
        // measurement differentiates - a box returning after a gap would
        // read a false rate spike
        if (had_measurement)
        {
            const double inst_rate =
                (err_proxy - state.err_proxy_prev) / dt_s;
            const double rate_alpha = std::clamp(
                dt_s / (params.rate_tau_s + dt_s), 0.0, 1.0);
            state.rate_est += rate_alpha * (inst_rate - state.rate_est);
        }
        state.err_proxy_prev = err_proxy;

        const double forward_cap =
            (state.aim == FRONT_TRACK_AIM_FLY_TO)
                ? std::abs(params.closing_speed_mps)
                : std::abs(params.max_speed_mps);
        const double vel_raw = params.range_gain * err_proxy +
                               params.rate_ff_gain * state.rate_est;
        demand.vel_fwd_mps = std::clamp(
            vel_raw, -std::abs(params.max_speed_mps), forward_cap);

        // velocity -> lean: forward speed leans the nose down (+),
        // backing off pitches up (-)
        const double max_lean = std::abs(params.max_lean_deg);
        demand.pitch_deg = std::clamp(
            demand.vel_fwd_mps * params.lean_deg_per_mps,
            -max_lean, max_lean);
    }

    state.initialized = true;
    return demand;
}

} // namespace tracking
} // namespace fcb
} // namespace de

#endif
