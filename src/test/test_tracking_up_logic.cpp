/**
 * @file test_tracking_up_logic.cpp
 * @brief tests for the bus-free up-camera tracking behaviour
 *  (tracking/fcb_tracking_up_logic.hpp, MV-0037): the mirrored level
 *  bearing feeds the down controller, so target ahead pitches forward
 *  and target right rolls right; the vertical motion is the aim state
 *  machine - KEEP holds the captured box ratio without climbing,
 *  FLY_TO climbs only on an operator command at the closing-speed
 *  limit, and FLY_AWAY descends toward the altitude floor without
 *  crossing it.
 *
 *  The unit is header-only - no bus, no MAVLink SDK, no module state;
 *  the stick signs go through the real ArduPilot mapping
 *  (de_pilot/fcb_de_pilot_stick_mapping.hpp).
 */
#include <cmath>
#include <cstdint>
#include <iostream>
#include "../tracking/fcb_tracking_up_logic.hpp"
#include "../de_pilot/fcb_de_pilot_stick_mapping.hpp"
#include "../de_common/de_databus/messages.hpp"   // TRACKING_CAMERA_DIRECTION_*, DEPILOT_TRACKING_AIM_*

using namespace de::fcb::tracking;
using namespace de::fcb::depilot;

// the literals must equal the real wire constants
static_assert(UP_TRACK_DIRECTION_UP == TRACKING_CAMERA_DIRECTION_UP);
static_assert(FRONT_TRACK_AIM_KEEP     == DEPILOT_TRACKING_AIM_KEEP);
static_assert(FRONT_TRACK_AIM_FLY_TO   == DEPILOT_TRACKING_AIM_FLY_TO);
static_assert(FRONT_TRACK_AIM_FLY_AWAY == DEPILOT_TRACKING_AIM_FLY_AWAY);

// Simple test framework macros (same style as the other tests in this dir)
#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))
#define ASSERT_NEAR(val1, val2, tol) ASSERT_TRUE(std::abs((val1) - (val2)) <= (tol))

// the bearing an up camera produces for a horizontal offset (fwd,
// right) of a target separation_m above the drone
static TrackingBearing bearingForUpOffset (const double err_fwd_m,
                                           const double err_right_m,
                                           const double separation_m)
{
    TrackingBearing b;
    b.ok = true;
    const double horizontal = std::hypot(err_fwd_m, err_right_m);
    b.elevation_deg =
        90.0 - std::atan2(horizontal, separation_m) * 180.0 / M_PI;
    b.azimuth_deg = std::atan2(err_right_m, err_fwd_m) * 180.0 / M_PI;
    return b;
}

// box w=h = sqrt(ratio): a square box of the given frame fraction
static double boxSideForRatio (const double ratio)
{
    return std::sqrt(ratio);
}


bool test_up_mount_roll_pitch_signs ()
{
    std::cout << "Testing: target ahead -> pitch forward, target right -> roll right on the up mount..." << std::endl;

    const AltHoldStickParams stick = ALT_HOLD_STICK_DEFAULTS;
    const UpTrackParams params;
    const double side = boxSideForRatio(0.01); // range proxy 10
    uint16_t roll_pwm, pitch_pwm;

    // target ahead: forward velocity demand -> positive pitch lean
    // (nose down) -> pitch stick BELOW the trim PWM. The raw up bearing
    // has positive elevation; the mirrored geometry must keep the same
    // body-frame sign as the down mount.
    UpTrackState state;
    UpTrackDemand d = upTrackUpdate(bearingForUpOffset(2.0, 0.0, 10.0),
                                    side, side, 20.0, 0.1, params, state);
    ASSERT_TRUE(d.vel_fwd_mps > 0.0);
    ASSERT_TRUE(d.pitch_deg > 0.0);
    rollPitchPwmForLeanAngles(stick, d.roll_deg, d.pitch_deg,
                            roll_pwm, pitch_pwm);
    ASSERT_TRUE(pitch_pwm < stick.pitch_trim_pwm);

    // target right: right velocity demand -> positive roll lean ->
    // roll stick ABOVE the trim PWM
    UpTrackState state2;
    d = upTrackUpdate(bearingForUpOffset(0.0, 2.0, 10.0),
                      side, side, 20.0, 0.1, params, state2);
    ASSERT_TRUE(d.vel_right_mps > 0.0);
    ASSERT_TRUE(d.roll_deg > 0.0);
    rollPitchPwmForLeanAngles(stick, d.roll_deg, d.pitch_deg,
                            roll_pwm, pitch_pwm);
    ASSERT_TRUE(roll_pwm > stick.roll_trim_pwm);

    // target behind: reverse pitch - stick ABOVE trim
    UpTrackState state3;
    d = upTrackUpdate(bearingForUpOffset(-2.0, 0.0, 10.0),
                      side, side, 20.0, 0.1, params, state3);
    ASSERT_TRUE(d.vel_fwd_mps < 0.0);
    ASSERT_TRUE(d.pitch_deg < 0.0);
    rollPitchPwmForLeanAngles(stick, d.roll_deg, d.pitch_deg,
                            roll_pwm, pitch_pwm);
    ASSERT_TRUE(pitch_pwm > stick.pitch_trim_pwm);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_keep_static_target_no_climb ()
{
    std::cout << "Testing: KEEP reaches 1 m horizontally in 20 s and never climbs..." << std::endl;

    const UpTrackParams params;
    UpTrackState state;

    // plant: a static target 5 m ahead, 10 m above. The box ratio is
    // (k/separation)^2 with k chosen so separation 10 reads 0.01; the
    // horizontal range proxy is the inverse square root of the ratio.
    const double k = 1.0;
    const double target_fwd = 5.0, target_right = 0.0;
    const double separation_m = 10.0;
    const double ratio = (k / separation_m) * (k / separation_m);
    const double side = boxSideForRatio(ratio);
    double drone_fwd = 0.0, drone_right = 0.0;
    double max_climb = -100.0;
    double first_inside_s = -1.0;
    bool stayed = true;

    for (int i = 0; i < 400; ++i) {
        const double t = i * 0.1;
        const double err_fwd = target_fwd - drone_fwd;
        const double err_right = target_right - drone_right;
        const UpTrackDemand d = upTrackUpdate(
            bearingForUpOffset(err_fwd, err_right, separation_m),
            side, side, 20.0, 0.1, params, state);
        drone_fwd   += d.vel_fwd_mps * 0.1;
        drone_right += d.vel_right_mps * 0.1;
        max_climb = std::max(max_climb, d.climb_rate_ms);
        const double err = std::hypot(target_fwd - drone_fwd,
                                      target_right - drone_right);
        if ((first_inside_s < 0.0) && (err <= 1.0)) first_inside_s = t;
        if ((first_inside_s >= 0.0) && (err > 1.0)) stayed = false;
    }

    ASSERT_TRUE(state.setpoint_captured);
    ASSERT_TRUE(first_inside_s >= 0.0);
    ASSERT_TRUE(first_inside_s <= 20.0);
    ASSERT_TRUE(stayed);
    ASSERT_NEAR(0.0, max_climb, 0.001); // measured box == captured sp

    std::cout << "passed (inside 1 m at " << first_inside_s << " s)"
              << std::endl;
    return true;
}


bool test_keep_holds_captured_ratio ()
{
    std::cout << "Testing: KEEP captures the first box and holds the vertical separation..." << std::endl;

    const UpTrackParams params;
    UpTrackState state;
    const double side = boxSideForRatio(0.01);

    const UpTrackDemand d1 = upTrackUpdate(
        bearingForUpOffset(0.0, 0.0, 10.0), side, side, 20.0, 0.1,
        params, state);
    ASSERT_TRUE(state.setpoint_captured);
    ASSERT_NEAR(0.01, state.setpoint_ratio, 1e-6);
    ASSERT_NEAR(0.0, d1.climb_rate_ms, 0.001);

    // box smaller than the setpoint (target farther above) -> climb;
    // box larger (target closer) -> descend. This is the range-hold
    // direction, not an unconditional climb.
    UpTrackDemand d;
    for (int i = 0; i < 60; ++i) {
        d = upTrackUpdate(bearingForUpOffset(0.0, 0.0, 10.0),
                          side / 2.0, side / 2.0, 20.0, 0.1,
                          params, state);
    }
    ASSERT_TRUE(d.climb_rate_ms > 0.0);

    for (int i = 0; i < 80; ++i) {
        d = upTrackUpdate(bearingForUpOffset(0.0, 0.0, 10.0),
                          side * 2.0, side * 2.0, 20.0, 0.1,
                          params, state);
    }
    ASSERT_TRUE(d.climb_rate_ms < 0.0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_aim_gating_and_steps ()
{
    std::cout << "Testing: FLY_TO needs the operator; sd steps move the KEEP setpoint..." << std::endl;

    const UpTrackParams params;
    UpTrackState state;
    const double side = boxSideForRatio(0.01);

    ASSERT_EQ(FRONT_TRACK_AIM_KEEP, state.aim);
    ASSERT_FALSE(upTrackApplyAim(state, FRONT_TRACK_AIM_FLY_TO,
                               /*operator_command*/ false));
    ASSERT_EQ(FRONT_TRACK_AIM_KEEP, state.aim);
    ASSERT_TRUE(upTrackApplyAim(state, FRONT_TRACK_AIM_FLY_TO,
                              /*operator_command*/ true));
    ASSERT_EQ(FRONT_TRACK_AIM_FLY_TO, state.aim);
    ASSERT_FALSE(upTrackApplyAim(state, 99, true));

    // steps act only after the first box captured the KEEP setpoint;
    // +1 makes the held ratio smaller (a farther separation)
    upTrackSessionReset(state);
    upTrackApplySetpointSteps(state, 1, params);
    ASSERT_FALSE(state.setpoint_captured);
    upTrackUpdate(bearingForUpOffset(0.0, 0.0, 10.0), side, side,
                  20.0, 0.1, params, state);
    upTrackApplySetpointSteps(state, 1, params);
    ASSERT_NEAR(0.01 / params.setpoint_step_factor,
                state.setpoint_ratio, 1e-7);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_fly_to_climbs_at_closing_limit ()
{
    std::cout << "Testing: FLY_TO climbs and obeys closing_speed_mps..." << std::endl;

    UpTrackParams params;
    params.max_climb_rate_ms = 1.5;
    params.closing_speed_mps = 0.8;
    UpTrackState state;
    const double side = boxSideForRatio(0.01);

    upTrackUpdate(bearingForUpOffset(0.0, 0.0, 10.0), side, side,
                  20.0, 0.1, params, state);
    ASSERT_TRUE(upTrackApplyAim(state, FRONT_TRACK_AIM_FLY_TO, true));

    // let the ratio/error filters settle on the same small box: the
    // proportional term dominates the transient derivative and the
    // demand lands on the FLY_TO closing cap, not the larger KEEP cap
    UpTrackDemand d;
    for (int i = 0; i < 120; ++i) {
        d = upTrackUpdate(bearingForUpOffset(0.0, 0.0, 10.0),
                          side, side, 20.0, 0.1, params, state);
    }
    ASSERT_TRUE(d.climb_rate_ms > 0.0);
    ASSERT_TRUE(d.climb_rate_ms <= params.closing_speed_mps + 1e-6);
    ASSERT_NEAR(params.closing_speed_mps, d.climb_rate_ms, 0.02);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_fly_away_respects_altitude_floor ()
{
    std::cout << "Testing: FLY_AWAY descends toward min_altitude_m and never crosses it..." << std::endl;

    UpTrackParams params;
    params.min_altitude_m = 5.0;
    params.away_altitude_deadband_m = 0.3;
    params.away_descent_gain_per_s = 1.0;
    params.max_climb_rate_ms = 1.0;
    UpTrackState state;
    const double side = boxSideForRatio(0.01);

    ASSERT_TRUE(upTrackApplyAim(state, FRONT_TRACK_AIM_FLY_AWAY, true));

    // well above the floor: a bounded descent, no dependence on the box
    UpTrackDemand d = upTrackUpdate(
        bearingForUpOffset(0.0, 0.0, 10.0), side, side, 8.0, 0.1,
        params, state);
    ASSERT_TRUE(d.climb_rate_ms < 0.0);
    ASSERT_NEAR(-1.0, d.climb_rate_ms, 0.001); // capped: error 3 * 1/s

    // near the floor: the deadband stops the descent before crossing
    d = upTrackUpdate(bearingForUpOffset(0.0, 0.0, 10.0), side, side,
                      params.min_altitude_m + 0.1, 0.1, params, state);
    ASSERT_NEAR(0.0, d.climb_rate_ms, 0.001);

    // below the floor after a disturbance: FLY_AWAY does not climb
    d = upTrackUpdate(bearingForUpOffset(0.0, 0.0, 10.0), side, side,
                      params.min_altitude_m - 1.0, 0.1, params, state);
    ASSERT_NEAR(0.0, d.climb_rate_ms, 0.001);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_lost_goes_neutral_and_gate ()
{
    std::cout << "Testing: LOST zeroes every demand; the neutral pulse is gated..." << std::endl;

    const AltHoldStickParams stick = ALT_HOLD_STICK_DEFAULTS;
    const UpTrackParams params;
    UpTrackState state;
    const double side = boxSideForRatio(0.01);

    for (int i = 0; i < 10; ++i) {
        upTrackUpdate(bearingForUpOffset(2.0, 1.0, 10.0), side, side,
                      20.0, 0.1, params, state);
    }
    ASSERT_TRUE(state.initialized);

    TrackingBearing lost;
    lost.ok = false;
    const UpTrackDemand d = upTrackUpdate(lost, 0.0, 0.0, 20.0, 0.1,
                                          params, state);
    ASSERT_EQ(0.0, d.vel_fwd_mps);
    ASSERT_EQ(0.0, d.vel_right_mps);
    ASSERT_EQ(0.0, d.pitch_deg);
    ASSERT_EQ(0.0, d.roll_deg);
    ASSERT_EQ(0.0, d.climb_rate_ms);

    uint16_t roll_pwm, pitch_pwm;
    rollPitchPwmForLeanAngles(stick, d.roll_deg, d.pitch_deg,
                            roll_pwm, pitch_pwm);
    ASSERT_EQ(stick.roll_trim_pwm, roll_pwm);
    ASSERT_EQ(stick.pitch_trim_pwm, pitch_pwm);
    ASSERT_EQ(1500, throttlePwmForClimbRate(stick, 0.0));
    ASSERT_EQ(1500, yawPwmForYawRate(stick, 0.0));

    // the aim + captured setpoint survive the flicker, but the loop
    // state and the horizontal controller reset
    ASSERT_FALSE(state.initialized);
    ASSERT_FALSE(state.box_primed);
    ASSERT_TRUE(state.setpoint_captured);
    ASSERT_FALSE(state.horizontal.initialized);

    // the one-shot pulse is only for this mount, only while tracking
    // owns the vehicle, only after a real session, only with smart RC
    ASSERT_TRUE(upLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_UP,
                                     true, true, true));
    ASSERT_FALSE(upLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_DOWN,
                                      true, true, true));
    ASSERT_FALSE(upLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_FRONT,
                                      true, true, true));
    ASSERT_FALSE(upLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_UP,
                                      false, true, true));
    ASSERT_FALSE(upLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_UP,
                                      true, false, true));
    ASSERT_FALSE(upLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_UP,
                                      true, true, false));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_no_box_and_resets ()
{
    std::cout << "Testing: no box keeps vertical neutral; camera/session resets follow the shared contract..." << std::endl;

    const UpTrackParams params;
    UpTrackState state;

    // a valid bearing without a box still drives the horizontal loop on
    // the default proxy, but the vertical aim has no measurement and
    // must not capture or move
    const UpTrackDemand d = upTrackUpdate(
        bearingForUpOffset(2.0, 0.0, 10.0), 0.0, 0.0, 20.0, 0.1,
        params, state);
    ASSERT_TRUE(d.vel_fwd_mps != 0.0);
    ASSERT_NEAR(0.0, d.climb_rate_ms, 0.001);
    ASSERT_FALSE(state.box_primed);
    ASSERT_FALSE(state.setpoint_captured);

    // a camera change recaptures the KEEP ratio but keeps the aim
    const double side = boxSideForRatio(0.01);
    upTrackUpdate(bearingForUpOffset(0.0, 0.0, 10.0), side, side,
                  20.0, 0.1, params, state);
    upTrackApplyAim(state, FRONT_TRACK_AIM_FLY_AWAY, true);
    upTrackCameraReset(state);
    ASSERT_EQ(FRONT_TRACK_AIM_FLY_AWAY, state.aim);
    ASSERT_FALSE(state.setpoint_captured);
    ASSERT_FALSE(state.box_primed);

    // a session boundary returns everything to the KEEP default
    upTrackSessionReset(state);
    ASSERT_EQ(FRONT_TRACK_AIM_KEEP, state.aim);
    ASSERT_FALSE(state.initialized);
    ASSERT_FALSE(state.setpoint_captured);

    std::cout << "passed" << std::endl;
    return true;
}



bool test_horizontal_range_is_scale_invariant ()
{
    std::cout << "Testing: the first box anchors the horizontal range independent of target size..." << std::endl;

    const UpTrackParams params;
    const TrackingBearing bearing = bearingForUpOffset(2.0, 0.0, 10.0);

    // The same physical geometry with two different box scales must
    // produce the same first horizontal demand: the first box anchors
    // the relative range at horizontal_reference_range_m, so an
    // unknown target size cannot multiply the horizontal gain.
    UpTrackState large_state;
    const double large_side = boxSideForRatio(0.01);
    const UpTrackDemand large = upTrackUpdate(
        bearing, large_side, large_side, 20.0, 0.1, params, large_state);

    UpTrackState small_state;
    const double small_side = boxSideForRatio(0.0001);
    const UpTrackDemand small = upTrackUpdate(
        bearing, small_side, small_side, 20.0, 0.1, params, small_state);

    ASSERT_NEAR(large.vel_fwd_mps, small.vel_fwd_mps, 1e-9);
    ASSERT_NEAR(large.vel_right_mps, small.vel_right_mps, 1e-9);
    ASSERT_TRUE(large.vel_fwd_mps > 0.0);

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    int passed = 0, failed = 0;

    auto run_test = [&](bool (*test_func)(), const char* name) {
        if (test_func()) {
            passed++;
        } else {
            failed++;
            std::cerr << "FAILED: " << name << std::endl;
        }
    };

    run_test(test_up_mount_roll_pitch_signs, "up mount roll/pitch signs");
    run_test(test_keep_static_target_no_climb, "KEEP static target no climb");
    run_test(test_horizontal_range_is_scale_invariant, "horizontal range scale invariant");
    run_test(test_keep_holds_captured_ratio, "KEEP holds captured ratio");
    run_test(test_aim_gating_and_steps, "aim gating and steps");
    run_test(test_fly_to_climbs_at_closing_limit, "FLY_TO closing limit");
    run_test(test_fly_away_respects_altitude_floor, "FLY_AWAY altitude floor");
    run_test(test_lost_goes_neutral_and_gate, "LOST neutral and gate");
    run_test(test_no_box_and_resets, "no box and resets");

    std::cout << "\nResults: " << passed << " passed, " << failed
              << " failed" << std::endl;
    return (failed == 0) ? 0 : 1;
}
