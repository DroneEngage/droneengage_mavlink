/**
 * @file test_tracking_down_logic.cpp
 * @brief tests for the bus-free down-camera tracking behaviour
 *  (tracking/fcb_tracking_down_logic.hpp, MV-0035): the level-frame
 *  bearing plus the altitude become a horizontal ground error, the
 *  error becomes a body velocity demand with a bearing-rate
 *  feedforward, and the demand becomes a lean angle the ALT_HOLD
 *  stick mapping turns into sticks - target ahead pitches forward,
 *  target to the right rolls right, a lost target goes neutral.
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
#include "../tracking/fcb_tracking_down_logic.hpp"
#include "../de_pilot/fcb_de_pilot_stick_mapping.hpp"
#include "../de_common/de_databus/messages.hpp"   // TRACKING_CAMERA_DIRECTION_*

using namespace de::fcb::tracking;
using namespace de::fcb::depilot;

// the literal must equal the real wire constant
static_assert(DOWN_TRACK_DIRECTION_DOWN == TRACKING_CAMERA_DIRECTION_DOWN);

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

// the bearing a down camera produces for a ground offset (fwd, right)
// seen from a drone at range_m altitude
static TrackingBearing bearingForOffset (const double err_fwd_m,
                                         const double err_right_m,
                                         const double range_m)
{
    TrackingBearing b;
    b.ok = true;
    const double horizontal = std::hypot(err_fwd_m, err_right_m);
    b.elevation_deg =
        std::atan2(horizontal, range_m) * 180.0 / M_PI - 90.0;
    b.azimuth_deg = std::atan2(err_right_m, err_fwd_m) * 180.0 / M_PI;
    return b;
}


bool test_bearing_to_ground_error_geometry ()
{
    std::cout << "Testing: bearing + altitude -> horizontal ground error..." << std::endl;

    double err_fwd = 0.0, err_right = 0.0;

    // target 10 deg off nadir straight ahead at 15 m: 15*tan(10) ~ 2.645 m
    ASSERT_TRUE(downGroundError(bearingForOffset(2.645, 0.0, 15.0), 15.0,
                                err_fwd, err_right));
    ASSERT_NEAR(2.645, err_fwd, 0.001);
    ASSERT_NEAR(0.0, err_right, 0.001);

    // the same offset to the right: azimuth +90 -> right component
    ASSERT_TRUE(downGroundError(bearingForOffset(0.0, 2.645, 15.0), 15.0,
                                err_fwd, err_right));
    ASSERT_NEAR(0.0, err_fwd, 0.001);
    ASSERT_NEAR(2.645, err_right, 0.001);

    // straight below (elevation -90): no horizontal error
    ASSERT_TRUE(downGroundError(bearingForOffset(0.0, 0.0, 15.0), 15.0,
                                err_fwd, err_right));
    ASSERT_NEAR(0.0, err_fwd, 0.001);
    ASSERT_NEAR(0.0, err_right, 0.001);

    // a target 5 m forward and 3 m right
    ASSERT_TRUE(downGroundError(bearingForOffset(5.0, 3.0, 15.0), 15.0,
                                err_fwd, err_right));
    ASSERT_NEAR(5.0, err_fwd, 0.001);
    ASSERT_NEAR(3.0, err_right, 0.001);

    // a lost bearing reports no error
    TrackingBearing lost;
    lost.ok = false;
    ASSERT_FALSE(downGroundError(lost, 15.0, err_fwd, err_right));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_stick_signs_ahead_and_right ()
{
    std::cout << "Testing: target ahead -> pitch forward, target right -> roll right..." << std::endl;

    const AltHoldStickParams stick = ALT_HOLD_STICK_DEFAULTS;
    const DownTrackParams params;
    DownTrackState state;
    uint16_t roll_pwm, pitch_pwm;

    // target ahead (azimuth 0): forward velocity demand -> positive
    // pitch lean (nose down) -> pitch stick BELOW the trim PWM
    DownTrackDemand d = downTrackUpdate(bearingForOffset(2.0, 0.0, 15.0),
                                      15.0, 0.1, params, state);
    ASSERT_TRUE(d.vel_fwd_mps > 0.0);
    ASSERT_TRUE(d.pitch_deg > 0.0);
    rollPitchPwmForLeanAngles(stick, d.roll_deg, d.pitch_deg,
                            roll_pwm, pitch_pwm);
    ASSERT_TRUE(pitch_pwm < stick.pitch_trim_pwm);

    // target to the right (azimuth +90): right velocity demand ->
    // positive roll lean -> roll stick ABOVE the trim PWM
    DownTrackState state2;
    d = downTrackUpdate(bearingForOffset(0.0, 2.0, 15.0), 15.0, 0.1,
                        params, state2);
    ASSERT_TRUE(d.vel_right_mps > 0.0);
    ASSERT_TRUE(d.roll_deg > 0.0);
    rollPitchPwmForLeanAngles(stick, d.roll_deg, d.pitch_deg,
                            roll_pwm, pitch_pwm);
    ASSERT_TRUE(roll_pwm > stick.roll_trim_pwm);

    // target behind (azimuth 180): reverse pitch - stick ABOVE trim
    DownTrackState state3;
    d = downTrackUpdate(bearingForOffset(-2.0, 0.0, 15.0), 15.0, 0.1,
                        params, state3);
    ASSERT_TRUE(d.vel_fwd_mps < 0.0);
    ASSERT_TRUE(d.pitch_deg < 0.0);
    rollPitchPwmForLeanAngles(stick, d.roll_deg, d.pitch_deg,
                            roll_pwm, pitch_pwm);
    ASSERT_TRUE(pitch_pwm > stick.pitch_trim_pwm);

    // a big error saturates at the configured lean limit
    DownTrackState state4;
    d = downTrackUpdate(bearingForOffset(40.0, 0.0, 15.0), 15.0, 0.1,
                        params, state4);
    ASSERT_NEAR(params.max_lean_deg, d.pitch_deg, 0.001);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_static_target_converges ()
{
    std::cout << "Testing: a static target 5 m to the side is within 1 m in 20 s and stays..." << std::endl;

    const DownTrackParams params;
    DownTrackState state;
    const double range_m = 15.0;

    // plant: the drone flies exactly the demanded velocity each step -
    // the loop-side convergence evidence (the SITL scenario adds the
    // real attitude dynamics)
    double drone_fwd = 0.0, drone_right = 0.0;
    const double target_fwd = 5.0, target_right = 0.0;
    double first_inside_s = -1.0;
    bool stayed = true;
    for (int i = 0; i < 400; ++i) {
        const double t = i * 0.1;
        const double err_fwd = target_fwd - drone_fwd;
        const double err_right = target_right - drone_right;
        const DownTrackDemand d = downTrackUpdate(
            bearingForOffset(err_fwd, err_right, range_m), range_m, 0.1,
            params, state);
        drone_fwd   += d.vel_fwd_mps * 0.1;
        drone_right += d.vel_right_mps * 0.1;
        const double err = std::hypot(target_fwd - drone_fwd,
                                      target_right - drone_right);
        if (first_inside_s < 0.0 && err <= 1.0) first_inside_s = t;
        if (first_inside_s >= 0.0 && err > 1.0) stayed = false;
    }
    ASSERT_TRUE(first_inside_s >= 0.0);
    ASSERT_TRUE(first_inside_s <= 20.0);
    ASSERT_TRUE(stayed);

    std::cout << "passed (inside 1 m at " << first_inside_s << " s)"
              << std::endl;
    return true;
}


bool test_moving_target_error_bounded ()
{
    std::cout << "Testing: a 2 m/s target keeps the horizontal error under 3 m after 15 s..." << std::endl;

    const DownTrackParams params;
    DownTrackState state;
    const double range_m = 15.0;

    // target walks forward at 2 m/s, the drone starts on top of it
    double drone_fwd = 0.0;
    double max_err_late = 0.0;
    for (int i = 0; i < 300; ++i) {
        const double t = i * 0.1;
        const double target_fwd = 2.0 * t;
        const double err_fwd = target_fwd - drone_fwd;
        const DownTrackDemand d = downTrackUpdate(
            bearingForOffset(err_fwd, 0.0, range_m), range_m, 0.1,
            params, state);
        drone_fwd += d.vel_fwd_mps * 0.1;
        if (t >= 15.0) {
            max_err_late = std::max(max_err_late,
                                    std::abs(target_fwd - drone_fwd));
        }
    }
    ASSERT_TRUE(max_err_late < 3.0);

    std::cout << "passed (max late error " << max_err_late << " m)"
              << std::endl;
    return true;
}


bool test_target_lost_gives_neutral_in_one_cycle ()
{
    std::cout << "Testing: a lost target outputs neutral in one cycle..." << std::endl;

    const AltHoldStickParams stick = ALT_HOLD_STICK_DEFAULTS;
    const DownTrackParams params;
    DownTrackState state;

    // track for a while so the state carries demand and rate
    for (int i = 0; i < 10; ++i) {
        downTrackUpdate(bearingForOffset(2.0, 1.0, 15.0), 15.0, 0.1,
                        params, state);
    }

    // one lost update: every demand is zero and the PWMs land on the
    // neutral sticks - roll/pitch trim, yaw trim, throttle mid
    TrackingBearing lost;
    lost.ok = false;
    const DownTrackDemand d =
        downTrackUpdate(lost, 15.0, 0.1, params, state);
    ASSERT_EQ(0.0, d.vel_fwd_mps);
    ASSERT_EQ(0.0, d.vel_right_mps);
    ASSERT_EQ(0.0, d.pitch_deg);
    ASSERT_EQ(0.0, d.roll_deg);

    uint16_t roll_pwm, pitch_pwm;
    rollPitchPwmForLeanAngles(stick, d.roll_deg, d.pitch_deg,
                            roll_pwm, pitch_pwm);
    ASSERT_EQ(stick.roll_trim_pwm, roll_pwm);
    ASSERT_EQ(stick.pitch_trim_pwm, pitch_pwm);
    ASSERT_EQ(1500, throttlePwmForClimbRate(stick, 0.0));
    ASSERT_EQ(1500, yawPwmForYawRate(stick, 0.0));

    // the state reset too: the next valid bearing starts clean
    ASSERT_FALSE(state.initialized);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_lost_neutral_gate ()
{
    std::cout << "Testing: LOST emits the neutral pulse only while tracking owns the vehicle..." << std::endl;

    // engaged: down camera, DEPILOT_OP_TRACKING current, the session
    // drove the sticks, smart RC valid -> the pulse goes out
    ASSERT_TRUE(downLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_DOWN,
                                       true, true, true));

    // a LOST while DE-Pilot tracking does not control the drone -
    // manual flight or another operation - sends nothing at all
    ASSERT_FALSE(downLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_DOWN,
                                        false, true, true));

    // a session that never produced a demand has no sticks to return
    ASSERT_FALSE(downLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_DOWN,
                                        true, false, true));

    // no smart-RC channel mapping -> nothing may leave on the channels
    ASSERT_FALSE(downLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_DOWN,
                                        true, true, false));

    // only the down mount owns this pulse - a front/up LOST sends none
    ASSERT_FALSE(downLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_FRONT,
                                        true, true, true));
    ASSERT_FALSE(downLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_UP,
                                        true, true, true));

    // "once": the handler captures initialized, resets, then emits -
    // the same sequence over a DownTrackState shows the gate closes
    // for a repeated LOST report
    const DownTrackParams params;
    DownTrackState state;
    downTrackUpdate(bearingForOffset(2.0, 1.0, 15.0), 15.0, 0.1,
                    params, state);
    const bool session_drove_sticks = state.initialized;
    ASSERT_TRUE(session_drove_sticks);
    ASSERT_TRUE(downLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_DOWN,
                                       true, session_drove_sticks,
                                       true));
    downTrackReset(state);   // what the LOST handler runs after capture
    ASSERT_FALSE(downLostNeutralMaySend(TRACKING_CAMERA_DIRECTION_DOWN,
                                        true, state.initialized,
                                        true));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_lost_pulse_is_neutral ()
{
    std::cout << "Testing: the LOST pulse lands all four channels on neutral..." << std::endl;

    // the pulse is the zero DownTrackDemand through the real ALT_HOLD
    // stick mapping - the same call sendDownTrackSticks makes
    const AltHoldStickParams stick = ALT_HOLD_STICK_DEFAULTS;
    const DownTrackDemand pulse;
    uint16_t roll_pwm, pitch_pwm;
    rollPitchPwmForLeanAngles(stick, pulse.roll_deg, pulse.pitch_deg,
                            roll_pwm, pitch_pwm);
    ASSERT_EQ(stick.roll_trim_pwm, roll_pwm);
    ASSERT_EQ(stick.pitch_trim_pwm, pitch_pwm);
    ASSERT_EQ(1500, yawPwmForYawRate(stick, 0.0));
    ASSERT_EQ(1500, throttlePwmForClimbRate(stick, 0.0));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_tracking_value_inverts_wire_scale ()
{
    std::cout << "Testing: tracking channel value emits the wanted wire PWM..." << std::endl;

    // neutral lands on 500 on both polarities
    ASSERT_EQ(500, trackingChannelValueFromPwm(1500, 1000, 2000, false));
    ASSERT_EQ(500, trackingChannelValueFromPwm(1500, 1000, 2000, true));

    // 1750 is half-way up: 750 unreversed; a reversed channel puts the
    // same wire PWM below the midpoint so the DE reverse in
    // calculateChannels restores it
    ASSERT_EQ(750, trackingChannelValueFromPwm(1750, 1000, 2000, false));
    ASSERT_EQ(250, trackingChannelValueFromPwm(1750, 1000, 2000, true));
    ASSERT_EQ(400, trackingChannelValueFromPwm(1400, 1000, 2000, false));
    ASSERT_EQ(600, trackingChannelValueFromPwm(1400, 1000, 2000, true));

    // full-scale ends and an asymmetric min still round-trips:
    // pwm 1400 with min 900 -> scaled -83 -> v 417, and the forward map
    // emits 1500 + (1500-900)/500 * -83 = 1400 again
    ASSERT_EQ(1000, trackingChannelValueFromPwm(2000, 1000, 2000, false));
    ASSERT_EQ(0, trackingChannelValueFromPwm(1000, 1000, 2000, false));
    ASSERT_EQ(417, trackingChannelValueFromPwm(1400, 900, 2000, false));

    std::cout << "passed" << std::endl;
    return true;
}


int main ()
{
    int passed = 0;
    int total = 0;

    #define RUN_TEST(fn) \
        do { \
            ++total; \
            if (fn()) { ++passed; } \
            else { std::cerr << "FAILED: " << #fn << std::endl; } \
        } while(0)

    RUN_TEST(test_bearing_to_ground_error_geometry);
    RUN_TEST(test_stick_signs_ahead_and_right);
    RUN_TEST(test_static_target_converges);
    RUN_TEST(test_moving_target_error_bounded);
    RUN_TEST(test_target_lost_gives_neutral_in_one_cycle);
    RUN_TEST(test_lost_neutral_gate);
    RUN_TEST(test_lost_pulse_is_neutral);
    RUN_TEST(test_tracking_value_inverts_wire_scale);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
