#ifndef FCB_TRACKING_UP_LOGIC_H_
#define FCB_TRACKING_UP_LOGIC_H_

/**
 * @file fcb_tracking_up_logic.hpp
 * @brief bus-free behaviour for the up camera (MV-0037): keeps the
 *  drone below the target in ALT_HOLD and climbs only by the selected
 *  aim.
 *
 *  Horizontal control is literally the down behaviour's controller
 *  (downTrackUpdate): the up bearing's elevation is mirrored around the
 *  horizon, so the angle off zenith enters the same geometry as the
 *  down mount's angle off nadir. Azimuth signs do not change - the
 *  level-frame bearing already carries the mount correction, so a
 *  target ahead still needs pitch forward and a target right still
 *  needs roll right. The range input is the box-size range proxy of
 *  MV-0036: it is proportional to the vertical separation, which is
 *  enough for the proportional horizontal loop because the scale is
 *  constant while KEEP holds the same box size.
 *
 *  Vertical control uses the aim state introduced for the front camera:
 *   KEEP      captures the first box ratio of the session and holds it
 *             with a climb-rate demand;
 *   FLY_TO    drives the ratio to the full frame - contact - capped at
 *             closing_speed_mps;
 *   FLY_AWAY  descends toward min_altitude_m and never commands a
 *             climb while that aim is active.
 *  FLY_TO may engage only through an operator command.
 *
 *  Pure header: the down/front behaviour headers plus <cmath>.
 */

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "fcb_tracking_down_logic.hpp"
#include "fcb_tracking_front_logic.hpp"

namespace de
{
namespace fcb
{
namespace tracking
{

// literal kept in sync with TRACKING_CAMERA_DIRECTION_UP in
// de_common/de_databus/messages.hpp by a static_assert in the test
constexpr uint8_t UP_TRACK_DIRECTION_UP = 4;

/// config of the up-camera behaviour (de_pilot.tracking.quad.up)
struct UpTrackParams
{
    // horizontal controller - the same parameter meaning as the down
    // behaviour; the range it receives here is the box-size proxy, so
    // deadband/rates are in proxy units rather than true metres
    DownTrackParams horizontal;

    // vertical range loop on the box ratio (KEEP / FLY_TO)
    double vertical_range_gain        = 0.35;  // proxy error -> climb m/s
    double vertical_range_deadband_frac = 0.03; // |ratio-sp|/sp inside -> no move
    double vertical_err_tau_s         = 0.4;   // low-pass of the measured ratio
    double vertical_rate_tau_s        = 0.3;   // low-pass of the proxy error rate
    double vertical_rate_ff_gain      = 0.5;   // feedforward on that rate
    double max_climb_rate_ms          = 1.0;   // cap on the vertical demand
    double closing_speed_mps          = 0.8;   // FLY_TO climb cap

    // aim/setpoint state
    double setpoint_step_factor       = 1.5;   // ratio multiplier per `sd` step
    double min_setpoint_ratio         = 0.00001; // lower clamp for steps
    double full_frame_ratio           = 1.0;   // FLY_TO setpoint - contact

    // FLY_AWAY altitude floor
    double min_altitude_m             = 5.0;   // do not descend below this
    double away_descent_gain_per_s    = 0.5;   // altitude error -> descent rate
    double away_altitude_deadband_m   = 0.3;   // stop descending this far above floor

    // horizontal range scale: the first box of a session is anchored
    // at this many metres of slant range; later box ratios move the
    // estimate relatively. Before a box arrives the horizontal loop
    // uses default_range_proxy directly.
    double horizontal_reference_range_m = 10.0;
    double default_range_proxy        = 20.0;
};

/// controller memory plus the session aim - a session start resets all
/// of it, a LOST only the filters and a camera change the filters plus
/// the captured setpoint
struct UpTrackState
{
    int    aim = FRONT_TRACK_AIM_KEEP;  // same wire aim codes as MV-0036
    double setpoint_ratio = 0.0;        // KEEP setpoint (box fraction)
    bool   setpoint_captured = false;   // first box of the session seen
    bool   initialized = false;         // a valid update ran (drove sticks)
    bool   box_primed = false;          // ratio filter holds a real box
    bool   horizontal_reference_primed = false; // first box anchors the range scale
    double horizontal_reference_ratio = 0.0;   // first box ratio of the session/camera
    double ratio_meas = 0.0;            // filtered measured box ratio
    double err_proxy_prev = 0.0;        // previous deadbanded proxy error
    double rate_est = 0.0;              // filtered proxy error rate

    DownTrackState horizontal;          // state of the reused down loop
};

/// one update of the behaviour: horizontal velocity/lean demands plus
/// the vertical climb-rate demand the ALT_HOLD stick mapping consumes
struct UpTrackDemand
{
    double vel_fwd_mps    = 0.0;   // desired body velocity, + forward (m/s)
    double vel_right_mps  = 0.0;   // desired body velocity, + right (m/s)
    double pitch_deg      = 0.0;   // lean demand, + = pitch forward
    double roll_deg       = 0.0;   // lean demand, + = roll right
    double climb_rate_ms  = 0.0;   // + = climb (m/s)
};

/// full reset at a session boundary (ENABLED / STOPPED): aim back to
/// the KEEP default, the captured setpoint dropped, the filters cleared
inline void upTrackSessionReset (UpTrackState &state)
{
    state = UpTrackState();
}

/// a LOST clears only the loop filters - the session aim and its
/// setpoint survive a flickering frame
inline void upTrackLoopReset (UpTrackState &state)
{
    state.initialized = false;
    state.box_primed = false;
    state.ratio_meas = 0.0;
    state.err_proxy_prev = 0.0;
    state.rate_est = 0.0;
    downTrackReset(state.horizontal);
}

/// a camera/mount change: the loop restarts and the KEEP setpoint
/// recaptures - a different FOV reads a different ratio for the same
/// separation; the aim itself survives
inline void upTrackCameraReset (UpTrackState &state)
{
    upTrackLoopReset(state);
    state.setpoint_captured = false;
    state.horizontal_reference_primed = false;
    state.horizontal_reference_ratio = 0.0;
}

/// the `am` field value -> aim, or -1 on an unknown code (the up mount
/// deliberately uses the same wire codes as the front mount)
inline int upTrackAimFromWire (const int am)
{
    return frontTrackAimFromWire(am);
}

/// apply an aim change; FLY_TO requires an operator command, exactly
/// as on the front mount - a detection can never start the climb
inline bool upTrackApplyAim (UpTrackState &state,
                             const int aim,
                             const bool operator_command)
{
    if (upTrackAimFromWire(aim) < 0) return false;
    if ((aim == FRONT_TRACK_AIM_FLY_TO) && !operator_command) return false;
    state.aim = aim;
    return true;
}

/// move the KEEP setpoint by `steps`: +n farther (ratio smaller),
/// -n closer (ratio larger), clamped inside the measurable range
inline void upTrackApplySetpointSteps (UpTrackState &state,
                                       const int steps,
                                       const UpTrackParams &params)
{
    if ((steps == 0) || !state.setpoint_captured) return;
    const double factor = std::pow(
        std::max(params.setpoint_step_factor, 1.0), -steps);
    state.setpoint_ratio = std::clamp(
        state.setpoint_ratio * factor,
        params.min_setpoint_ratio, params.full_frame_ratio);
}

/// may a LOST report emit the neutral-stick pulse for the up mount?
/// Same contract as the down/front gates: DE-Pilot tracking must own
/// the vehicle and this up session must really have driven the sticks
inline bool upLostNeutralMaySend (
    const uint8_t tracking_camera_direction,
    const bool depilot_tracking_current,
    const bool up_session_tracked,
    const bool smart_rc_valid)
{
    return (tracking_camera_direction == UP_TRACK_DIRECTION_UP) &&
           depilot_tracking_current &&
           up_session_tracked &&
           smart_rc_valid;
}

/**
 * @brief one update of the up-camera behaviour.
 * @param bearing   level-frame target bearing; for this mount the
 *                  elevation sits near +90 deg. ok == false is the lost
 *                  case: the loop resets and every demand goes neutral
 * @param box_w,box_h  tracked box as a fraction of the frame (0..1)
 * @param altitude_m  vehicle altitude above home, for the FLY_AWAY floor
 * @param dt_s      measured update interval in seconds
 * @param params    behaviour config
 * @param state     controller memory + session aim
 */
inline UpTrackDemand upTrackUpdate (const TrackingBearing &bearing,
                                    const double box_w,
                                    const double box_h,
                                    const double altitude_m,
                                    const double dt_s,
                                    const UpTrackParams &params,
                                    UpTrackState &state)
{
    UpTrackDemand demand;
    if (dt_s <= 0.0)
    {
        return demand;
    }

    if (!bearing.ok)
    {
        upTrackLoopReset(state);
        return demand;
    }

    // box ratio -> the range proxy shared with the front behaviour.
    // The proxy scale is arbitrary (target size is unknown), but it is
    // proportional to distance and therefore gives the horizontal loop
    // a stable vertical-separation estimate.
    const double box_ratio = std::clamp(box_w, 0.0, 1.0) *
                             std::clamp(box_h, 0.0, 1.0);
    const bool had_measurement = state.box_primed;
    double range_proxy = params.default_range_proxy;
    if (box_ratio > 0.0)
    {
        const double alpha = std::clamp(
            dt_s / (params.vertical_err_tau_s + dt_s), 0.0, 1.0);
        if (had_measurement)
        {
            state.ratio_meas += alpha * (box_ratio - state.ratio_meas);
        }
        else
        {
            state.ratio_meas = box_ratio;
            state.box_primed = true;
            if (!state.horizontal_reference_primed)
            {
                state.horizontal_reference_ratio = box_ratio;
                state.horizontal_reference_primed = true;
            }
        }
    }

    // horizontal: mirror elevation around the horizon. For an up
    // bearing elevation +80 deg, the mirrored value -80 deg gives the
    // down geometry the same 10 deg off-vertical angle; azimuth signs
    // stay unchanged because the level-frame bearing is mount-free.
    // The box ratio carries only a relative slant range: anchor the
    // first box at the configured reference range, scale later ratios
    // relatively, and multiply by cos(off-zenith) because the down
    // geometry expects vertical separation rather than slant range.
    if (state.box_primed && state.horizontal_reference_primed &&
        (state.ratio_meas > 0.0) &&
        (state.horizontal_reference_ratio > 0.0))
    {
        const double slant_range =
            params.horizontal_reference_range_m *
            std::sqrt(state.horizontal_reference_ratio / state.ratio_meas);
        const double off_zenith_rad =
            (90.0 - std::clamp(bearing.elevation_deg, 5.0, 90.0)) *
            DOWN_TRACK_DEG_TO_RAD;
        range_proxy = slant_range * std::cos(off_zenith_rad);
    }
    TrackingBearing horizontal_bearing = bearing;
    horizontal_bearing.elevation_deg = -bearing.elevation_deg;
    const DownTrackDemand horizontal = downTrackUpdate(
        horizontal_bearing, range_proxy, dt_s, params.horizontal,
        state.horizontal);
    demand.vel_fwd_mps = horizontal.vel_fwd_mps;
    demand.vel_right_mps = horizontal.vel_right_mps;
    demand.pitch_deg = horizontal.pitch_deg;
    demand.roll_deg = horizontal.roll_deg;

    // vertical: KEEP/FLY_TO run the box-ratio range loop; FLY_AWAY
    // descends on the altitude floor instead
    if ((box_ratio > 0.0) && (state.aim != FRONT_TRACK_AIM_FLY_AWAY))
    {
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
        case FRONT_TRACK_AIM_KEEP:
        default:
            setpoint_ratio = state.setpoint_captured
                ? state.setpoint_ratio : state.ratio_meas;
            break;
        }
        setpoint_ratio = std::clamp(setpoint_ratio,
                                    params.min_setpoint_ratio,
                                    params.full_frame_ratio);

        // measured box smaller than the setpoint -> the target is
        // farther above -> positive proxy error -> climb
        double err_proxy = 0.0;
        if (std::abs(state.ratio_meas - setpoint_ratio) >=
            params.vertical_range_deadband_frac * setpoint_ratio)
        {
            err_proxy = frontRangeProxy(state.ratio_meas) -
                        frontRangeProxy(setpoint_ratio);
        }

        if (had_measurement)
        {
            const double inst_rate =
                (err_proxy - state.err_proxy_prev) / dt_s;
            const double rate_alpha = std::clamp(
                dt_s / (params.vertical_rate_tau_s + dt_s), 0.0, 1.0);
            state.rate_est += rate_alpha * (inst_rate - state.rate_est);
        }
        state.err_proxy_prev = err_proxy;

        const double climb_cap =
            (state.aim == FRONT_TRACK_AIM_FLY_TO)
                ? std::abs(params.closing_speed_mps)
                : std::abs(params.max_climb_rate_ms);
        const double vel_raw =
            params.vertical_range_gain * err_proxy +
            params.vertical_rate_ff_gain * state.rate_est;
        demand.climb_rate_ms = std::clamp(
            vel_raw, -std::abs(params.max_climb_rate_ms), climb_cap);
    }
    else if (state.aim == FRONT_TRACK_AIM_FLY_AWAY)
    {
        // away on an up mount means down: descend toward the configured
        // altitude floor. The proportional term slows the approach and
        // the deadband stops the demand before the floor, so the
        // behaviour never commands a crossing or a climb under this aim.
        state.err_proxy_prev = 0.0;
        state.rate_est = 0.0;
        const double altitude_error_m =
            altitude_m - params.min_altitude_m;
        if (altitude_error_m > params.away_altitude_deadband_m)
        {
            const double descent_rate = std::clamp(
                params.away_descent_gain_per_s * altitude_error_m,
                0.0, std::abs(params.max_climb_rate_ms));
            demand.climb_rate_ms = -descent_rate;
        }
    }

    state.initialized = true;
    return demand;
}

} // namespace tracking
} // namespace fcb
} // namespace de

#endif
