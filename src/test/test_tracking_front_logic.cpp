/**
 * @file test_tracking_front_logic.cpp
 * @brief tests for the bus-free front-camera tracking behaviour
 *  (tracking/fcb_tracking_front_logic.hpp, MV-0036): the level-frame
 *  bearing steers the yaw (azimuth to 0) and the climb (elevation to
 *  0); the tracked box's frame fraction is the range measurement the
 *  forward velocity holds at the aim's setpoint - KEEP captures the
 *  box size seen when tracking starts, FLY_TO closes to contact at the
 *  closing-speed limit, FLY_AWAY backs off to the far setpoint, and
 *  the operator's `sd` steps move the KEEP setpoint.
 *
 *  The unit is header-only - no bus, no MAVLink SDK, no module state;
 *  the test fills the params the way
 *  CTrackerQuadLogic::readConfigParameters does at the boundary, and
 *  the stick signs go through the real ArduPilot mapping
 *  (de_pilot/fcb_de_pilot_stick_mapping.hpp).
 */
#include <cmath>
#include <cstdint>
#include <iostream>
#include "../tracking/fcb_tracking_front_logic.hpp"
#include "../de_pilot/fcb_de_pilot_stick_mapping.hpp"
#include "../de_common/de_databus/messages.hpp"   // TRACKING_CAMERA_DIRECTION_*, DEPILOT_TRACKING_AIM_*

using namespace de::fcb::tracking;
using namespace de::fcb::depilot;

// the literals must equal the real wire constants
static_assert(FRONT_TRACK_DIRECTION_FRONT == TRACKING_CAMERA_DIRECTION_FRONT);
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

// a level bearing for a front camera: target straight ahead is
// azimuth 0, elevation 0; right is +azimuth, above is +elevation
static TrackingBearing frontBearing (const double azimuth_deg,
                                     const double elevation_deg)
{
    TrackingBearing b;
    b.ok = true;
    b.azimuth_deg = azimuth_deg;
    b.elevation_deg = elevation_deg;
    return b;
}

// box w=h = sqrt(ratio): a square box of the given frame fraction
static double boxSideForRatio (const double ratio)
{
    return std::sqrt(ratio);
}


bool test_direction_demands ()
{
    std::cout << "Testing: azimuth -> yaw rate, elevation -> climb rate..." << std::endl;

    const FrontTrackParams params;

    // target 10 deg to the right -> yaw right (positive rate)
    FrontTrackState state;
    FrontTrackDemand d = frontTrackUpdate(frontBearing(10.0, 0.0),
                                          0.1, 0.1, 0.1, params, state);
    ASSERT_TRUE(d.yaw_rate_degs > 0.0);
    ASSERT_NEAR(20.0, d.yaw_rate_degs, 0.001); // gain 2.0 * 10 deg

    // target to the left -> yaw left
    FrontTrackState state2;
    d = frontTrackUpdate(frontBearing(-10.0, 0.0), 0.1, 0.1, 0.1,
                         params, state2);
    ASSERT_TRUE(d.yaw_rate_degs < 0.0);

    // inside the deadband -> no yaw
    FrontTrackState state3;
    d = frontTrackUpdate(frontBearing(0.5, 0.0), 0.1, 0.1, 0.1,
                         params, state3);
    ASSERT_NEAR(0.0, d.yaw_rate_degs, 0.001);

    // a huge azimuth saturates at the configured rate cap
    FrontTrackState state4;
    d = frontTrackUpdate(frontBearing(170.0, 0.0), 0.1, 0.1, 0.1,
                         params, state4);
    ASSERT_NEAR(params.max_yaw_rate_degs, d.yaw_rate_degs, 0.001);

    // target 10 deg above -> climb (positive rate)
    FrontTrackState state5;
    d = frontTrackUpdate(frontBearing(0.0, 10.0), 0.1, 0.1, 0.1,
                         params, state5);
    ASSERT_TRUE(d.climb_rate_ms > 0.0);
    ASSERT_NEAR(1.0, d.climb_rate_ms, 0.001); // gain 0.1 * 10 deg

    // elevation_enabled = false -> throttle stays neutral
    FrontTrackParams params_no_elev = params;
    params_no_elev.elevation_enabled = false;
    FrontTrackState state6;
    d = frontTrackUpdate(frontBearing(0.0, 10.0), 0.1, 0.1, 0.1,
                         params_no_elev, state6);
    ASSERT_NEAR(0.0, d.climb_rate_ms, 0.001);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_stick_signs ()
{
    std::cout << "Testing: target right -> yaw stick right, target near -> pitch forward..." << std::endl;

    const AltHoldStickParams stick = ALT_HOLD_STICK_DEFAULTS;
    const FrontTrackParams params;

    // target right: positive yaw rate -> yaw stick ABOVE the trim PWM
    // (a clockwise yaw, ArduPilot convention)
    const uint16_t yaw_pwm = yawPwmForYawRate(stick, 20.0);
    ASSERT_TRUE(yaw_pwm > stick.yaw_trim_pwm);

    // climb: positive climb rate -> throttle stick ABOVE the midpoint
    // (the ALT_HOLD throttle neutral)
    const uint16_t throttle_pwm = throttlePwmForClimbRate(stick, 1.0);
    ASSERT_TRUE(throttle_pwm >
                (stick.throttle_min_pwm + stick.throttle_max_pwm) / 2);

    // target too far (box smaller than the KEEP setpoint): forward
    // velocity demand -> positive pitch lean (nose down) -> pitch
    // stick BELOW the trim PWM
    FrontTrackState state;
    frontTrackUpdate(frontBearing(0.0, 0.0), 0.1, 0.1, 0.1, params,
                     state);          // captures the KEEP setpoint
    const FrontTrackDemand d = frontTrackUpdate(
        frontBearing(0.0, 0.0), 0.05, 0.05, 0.1, params, state);
    ASSERT_TRUE(d.vel_fwd_mps > 0.0);
    ASSERT_TRUE(d.pitch_deg > 0.0);
    uint16_t roll_pwm, pitch_pwm;
    rollPitchPwmForLeanAngles(stick, 0.0, d.pitch_deg, roll_pwm,
                            pitch_pwm);
    ASSERT_TRUE(pitch_pwm < stick.pitch_trim_pwm);
    ASSERT_NEAR(stick.roll_trim_pwm, roll_pwm, 1); // roll stays neutral

    std::cout << "passed" << std::endl;
    return true;
}


bool test_keep_captures_setpoint ()
{
    std::cout << "Testing: KEEP captures the first box and holds it..." << std::endl;

    const FrontTrackParams params;
    FrontTrackState state;

    // first box: ratio 0.01 (a 10% x 10% box) -> the setpoint captures
    // and the demand is ~0 (measured == setpoint)
    const double side = boxSideForRatio(0.01);
    const FrontTrackDemand d1 = frontTrackUpdate(
        frontBearing(0.0, 0.0), side, side, 0.1, params, state);
    ASSERT_TRUE(state.setpoint_captured);
    ASSERT_NEAR(0.01, state.setpoint_ratio, 1e-6);
    ASSERT_NEAR(0.0, d1.vel_fwd_mps, 0.001);

    // same box again -> still no move
    const FrontTrackDemand d2 = frontTrackUpdate(
        frontBearing(0.0, 0.0), side, side, 0.1, params, state);
    ASSERT_NEAR(0.0, d2.vel_fwd_mps, 0.001);

    // a smaller box (target farther) -> fly forward
    const FrontTrackDemand d3 = frontTrackUpdate(
        frontBearing(0.0, 0.0), side / 2.0, side / 2.0, 0.1, params,
        state);
    ASSERT_TRUE(d3.vel_fwd_mps > 0.0);
    ASSERT_TRUE(d3.pitch_deg > 0.0);

    // let the filter settle on the smaller box, then grow the box back
    // above the setpoint (target closer) -> back off
    for (int i = 0; i < 60; ++i) {
        frontTrackUpdate(frontBearing(0.0, 0.0), side / 2.0, side / 2.0,
                         0.1, params, state);
    }
    const FrontTrackDemand d4 = frontTrackUpdate(
        frontBearing(0.0, 0.0), side * 2.0, side * 2.0, 0.1, params,
        state);
    ASSERT_TRUE(d4.vel_fwd_mps < 0.0);
    ASSERT_TRUE(d4.pitch_deg < 0.0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_setpoint_steps ()
{
    std::cout << "Testing: +sd moves the hold farther, -sd brings it closer..." << std::endl;

    const FrontTrackParams params;
    FrontTrackState state;
    const double side = boxSideForRatio(0.01);

    frontTrackUpdate(frontBearing(0.0, 0.0), side, side, 0.1, params,
                     state);          // captures ratio 0.01

    // +1 step: the held distance grows -> the ratio setpoint divides by
    // setpoint_step_factor
    frontTrackApplySetpointSteps(state, 1, params);
    ASSERT_NEAR(0.01 / params.setpoint_step_factor,
                state.setpoint_ratio, 1e-7);

    // measured box (still 0.01) is now bigger than the setpoint -> the
    // drone backs off to the farther hold
    const FrontTrackDemand d = frontTrackUpdate(
        frontBearing(0.0, 0.0), side, side, 0.1, params, state);
    ASSERT_TRUE(d.vel_fwd_mps < 0.0);

    // -2 steps: closer than the capture - the setpoint multiplies, then
    // clamps inside the measurable range
    frontTrackApplySetpointSteps(state, -2, params);
    ASSERT_TRUE(state.setpoint_ratio > 0.01);

    // no captured setpoint -> a step is a no-op (nothing to move)
    FrontTrackState state2;
    frontTrackApplySetpointSteps(state2, 3, params);
    ASSERT_FALSE(state2.setpoint_captured);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_aim_gating ()
{
    std::cout << "Testing: FLY_TO only from an operator command..." << std::endl;

    FrontTrackState state;

    // a non-operator source (a detection, auto_enable_on_detection)
    // cannot engage FLY_TO
    ASSERT_FALSE(frontTrackApplyAim(state, FRONT_TRACK_AIM_FLY_TO,
                                  /*operator_command*/ false));
    ASSERT_EQ(FRONT_TRACK_AIM_KEEP, state.aim);

    // the operator command engages it
    ASSERT_TRUE(frontTrackApplyAim(state, FRONT_TRACK_AIM_FLY_TO,
                                 /*operator_command*/ true));
    ASSERT_EQ(FRONT_TRACK_AIM_FLY_TO, state.aim);

    // KEEP and FLY_AWAY accept either source
    ASSERT_TRUE(frontTrackApplyAim(state, FRONT_TRACK_AIM_FLY_AWAY,
                                 false));
    ASSERT_EQ(FRONT_TRACK_AIM_FLY_AWAY, state.aim);
    ASSERT_TRUE(frontTrackApplyAim(state, FRONT_TRACK_AIM_KEEP, false));
    ASSERT_EQ(FRONT_TRACK_AIM_KEEP, state.aim);

    // an unknown aim code is refused
    ASSERT_FALSE(frontTrackApplyAim(state, 7, true));
    ASSERT_EQ(FRONT_TRACK_AIM_KEEP, state.aim);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_fly_to_capped_closing ()
{
    std::cout << "Testing: FLY_TO forward demand is capped at closing_speed_mps..." << std::endl;

    const FrontTrackParams params;
    FrontTrackState state;
    const double side = boxSideForRatio(0.01);

    frontTrackUpdate(frontBearing(0.0, 0.0), side, side, 0.1, params,
                     state);
    ASSERT_TRUE(frontTrackApplyAim(state, FRONT_TRACK_AIM_FLY_TO, true));

    // let the ratio filter settle - the setpoint jumps to the full
    // frame so the proxy error is huge, the demand must cap at the
    // closing speed, not at max_speed_mps
    FrontTrackDemand d;
    for (int i = 0; i < 60; ++i) {
        d = frontTrackUpdate(frontBearing(0.0, 0.0), side, side, 0.1,
                             params, state);
    }
    ASSERT_TRUE(d.vel_fwd_mps <= params.closing_speed_mps + 1e-9);
    ASSERT_NEAR(params.closing_speed_mps, d.vel_fwd_mps, 0.01);
    ASSERT_TRUE(params.closing_speed_mps < params.max_speed_mps);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_fly_away_backs_off ()
{
    std::cout << "Testing: FLY_AWAY drives the box to the far setpoint..." << std::endl;

    FrontTrackParams params;
    params.away_setpoint_ratio = 0.0025; // a far but reachable hold
    FrontTrackState state;
    const double side = boxSideForRatio(0.04); // box well above the sp

    frontTrackUpdate(frontBearing(0.0, 0.0), side, side, 0.1, params,
                     state);
    ASSERT_TRUE(frontTrackApplyAim(state, FRONT_TRACK_AIM_FLY_AWAY,
                                 true));

    // measured proxy far below the setpoint proxy -> reverse, capped at
    // -max_speed_mps (there is no closing cap on the way out)
    FrontTrackDemand d;
    for (int i = 0; i < 60; ++i) {
        d = frontTrackUpdate(frontBearing(0.0, 0.0), side, side, 0.1,
                             params, state);
    }
    ASSERT_TRUE(d.vel_fwd_mps < 0.0);
    ASSERT_NEAR(-params.max_speed_mps, d.vel_fwd_mps, 0.01);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_lost_goes_neutral ()
{
    std::cout << "Testing: a lost bearing zeroes every demand..." << std::endl;

    const FrontTrackParams params;
    FrontTrackState state;
    const double side = boxSideForRatio(0.01);

    // run a couple of real updates first - demands live
    frontTrackUpdate(frontBearing(10.0, 5.0), side, side, 0.1, params,
                     state);
    frontTrackUpdate(frontBearing(10.0, 5.0), side / 2.0, side / 2.0,
                     0.1, params, state);
    ASSERT_TRUE(state.initialized);

    TrackingBearing lost;
    lost.ok = false;
    const FrontTrackDemand d = frontTrackUpdate(lost, 0.0, 0.0, 0.1,
                                                params, state);
    ASSERT_NEAR(0.0, d.yaw_rate_degs, 0.001);
    ASSERT_NEAR(0.0, d.climb_rate_ms, 0.001);
    ASSERT_NEAR(0.0, d.vel_fwd_mps, 0.001);
    ASSERT_NEAR(0.0, d.pitch_deg, 0.001);

    // the loop filters cleared but the aim + setpoint survived - a
    // flickering frame must not drop the operator's command
    ASSERT_FALSE(state.box_primed);
    ASSERT_TRUE(state.setpoint_captured);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_lost_neutral_gate ()
{
    std::cout << "Testing: the LOST neutral pulse needs direction + DE-Pilot tracking + a live session + valid smart-RC..." << std::endl;

    // the full gate passes only on the front mount while DE-Pilot
    // tracking owns the vehicle and the session drove the sticks
    ASSERT_TRUE(frontLostNeutralMaySend(FRONT_TRACK_DIRECTION_FRONT,
                                        true, true, true));

    // a down camera is not this gate's mount
    ASSERT_FALSE(frontLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_DOWN,
                                         true, true, true));

    // a LOST during manual flight or another operation emits nothing
    ASSERT_FALSE(frontLostNeutralMaySend(FRONT_TRACK_DIRECTION_FRONT,
                                         false, true, true));

    // a session that never produced a demand has no sticks to return
    ASSERT_FALSE(frontLostNeutralMaySend(FRONT_TRACK_DIRECTION_FRONT,
                                         true, false, true));

    // no smart-RC mapping -> no override at all
    ASSERT_FALSE(frontLostNeutralMaySend(FRONT_TRACK_DIRECTION_FRONT,
                                         true, true, false));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_no_box_direction_only ()
{
    std::cout << "Testing: a cue without a box steers but does not move the range..." << std::endl;

    const FrontTrackParams params;
    FrontTrackState state;

    // no box (0,0): the yaw/climb demands run, the range term stays 0
    // and the filter is not primed at a phantom ratio-0
    const FrontTrackDemand d = frontTrackUpdate(
        frontBearing(10.0, 5.0), 0.0, 0.0, 0.1, params, state);
    ASSERT_TRUE(d.yaw_rate_degs > 0.0);
    ASSERT_TRUE(d.climb_rate_ms > 0.0);
    ASSERT_NEAR(0.0, d.vel_fwd_mps, 0.001);
    ASSERT_FALSE(state.box_primed);
    ASSERT_FALSE(state.setpoint_captured);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_session_reset ()
{
    std::cout << "Testing: a session reset drops the aim + setpoint, a camera reset keeps the aim..." << std::endl;

    const FrontTrackParams params;
    FrontTrackState state;
    const double side = boxSideForRatio(0.01);

    frontTrackUpdate(frontBearing(0.0, 0.0), side, side, 0.1, params,
                     state);
    frontTrackApplyAim(state, FRONT_TRACK_AIM_FLY_AWAY, true);

    // a camera change: the loop restarts and the KEEP setpoint
    // recaptures (a different FOV reads a different ratio) - the aim
    // itself survives
    frontTrackCameraReset(state);
    ASSERT_EQ(FRONT_TRACK_AIM_FLY_AWAY, state.aim);
    ASSERT_FALSE(state.setpoint_captured);
    ASSERT_FALSE(state.box_primed);

    // a session boundary (ENABLED/STOPPED): everything back to the
    // KEEP default
    frontTrackSessionReset(state);
    ASSERT_EQ(FRONT_TRACK_AIM_KEEP, state.aim);
    ASSERT_FALSE(state.initialized);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_keep_converges_after_displacement ()
{
    std::cout << "Testing: KEEP returns to the captured distance in 30 s after a displacement..." << std::endl;

    const FrontTrackParams params;
    FrontTrackState state;

    // plant: a target of fixed angular size - the measured ratio is
    // (k/dist)^2 with k = 3, so dist 30 m reads ratio 0.01
    const double k = 3.0;
    double dist = 30.0;
    auto ratioForDist = [&k](const double d) {
        return (k / d) * (k / d);
    };

    // capture the KEEP setpoint at 30 m
    double r = ratioForDist(dist);
    frontTrackUpdate(frontBearing(0.0, 0.0), std::sqrt(r), std::sqrt(r),
                     0.1, params, state);
    ASSERT_TRUE(state.setpoint_captured);

    // displace the drone 10 m back - the loop must fly forward and
    // settle near 30 m again
    dist = 40.0;
    double first_inside_s = -1.0;
    bool stayed = true;
    for (int i = 0; i < 300; ++i) {
        const double t = i * 0.1;
        r = ratioForDist(dist);
        const FrontTrackDemand d = frontTrackUpdate(
            frontBearing(0.0, 0.0), std::sqrt(r), std::sqrt(r), 0.1,
            params, state);
        dist -= d.vel_fwd_mps * 0.1; // the drone flies the demand
        const double err = std::abs(dist - 30.0);
        if ((first_inside_s < 0.0) && (err <= 1.0)) first_inside_s = t;
        if ((first_inside_s >= 0.0) && (err > 2.0)) stayed = false;
    }
    ASSERT_TRUE(first_inside_s >= 0.0);
    ASSERT_TRUE(first_inside_s <= 30.0);
    ASSERT_TRUE(stayed);

    std::cout << "passed (inside 1 m at " << first_inside_s << " s)"
              << std::endl;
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

    run_test(test_direction_demands, "direction demands");
    run_test(test_stick_signs, "stick signs");
    run_test(test_keep_captures_setpoint, "KEEP captures setpoint");
    run_test(test_setpoint_steps, "setpoint steps");
    run_test(test_aim_gating, "aim gating");
    run_test(test_fly_to_capped_closing, "FLY_TO capped closing");
    run_test(test_fly_away_backs_off, "FLY_AWAY backs off");
    run_test(test_lost_goes_neutral, "lost goes neutral");
    run_test(test_lost_neutral_gate, "LOST neutral gate");
    run_test(test_no_box_direction_only, "no box direction only");
    run_test(test_session_reset, "session reset");
    run_test(test_keep_converges_after_displacement,
             "KEEP converges after displacement");

    std::cout << "\nResults: " << passed << " passed, " << failed
              << " failed" << std::endl;
    return (failed == 0) ? 0 : 1;
}
