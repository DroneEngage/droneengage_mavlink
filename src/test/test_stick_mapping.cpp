/**
 * @file test_stick_mapping.cpp
 * @brief tests for the bus-free ALT_HOLD stick-mapping unit
 *  (de_pilot/fcb_de_pilot_stick_mapping.hpp, GL-0404 C15-C17 /
 *  MV-0042): a desired climb rate, yaw rate, roll angle or pitch angle
 *  maps to the RC PWM ArduPilot reads back as exactly that demand, and
 *  the trim PIDs run on the measured update dt.
 *
 *  The unit is header-only - no bus, no MAVLink SDK, no module state;
 *  the test fills AltHoldStickParams directly the way
 *  fcb_de_pilot_stick_params.cpp does at the boundary.
 *
 *  MV-0053: a combined roll + pitch demand goes through
 *  rollPitchPwmForLeanAngles, the exact inverse of
 *  rc_input_to_roll_pitch_rad - the two axes couple in the FC, so the
 *  readback runs the real ArduPilot transform on the PWM pair, and a
 *  nonzero PILOT_Y_EXPO inverts input_expo on the yaw stick.
 *
 *  MV-0054: ArduPilot 4.8 renamed ANGLE_MAX (centidegrees) to
 *  ATC_ANGLE_MAX (degrees). The boundary resolver
 *  angleMaxDegFromFcParams is covered for both parameter names.
 *
 *  MV-0055: the FC constrains the lean-angle parameter to 10..80 deg
 *  before it uses it. The boundary resolver clamps the same way so
 *  the mapping works against the limit the FC actually applies.
 *
 *  MV-0056: before the FC parameter list exists the
 *  de_pilot.stick_mapping.angle_max_deg config fallback is the limit
 *  the mapping uses. The boundary resolves that key through the same
 *  resolver, so an out-of-range fallback lands on the 10..80 deg
 *  clamp too.
 */
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include "../de_pilot/fcb_de_pilot_stick_mapping.hpp"
#include "../de_pilot/fcb_de_pilot_stick_params.hpp"
#include "../de_pilot/advanced_pid_controller.hpp"

using namespace de::fcb::depilot;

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

// the documented stock values, spelled out for the expectations below:
// throttle 1000..2000 with RCn_DZ 30 at the bottom, roll/pitch/yaw
// 1000/1500/2000 with RCn_DZ 20 around the trim, PILOT_SPD_UP 2.5 m/s,
// PILOT_SPD_DN 2.5 m/s, THR_DZ 100, PILOT_Y_RATE 202.5 deg/s (the tests
// pass 90 explicitly where the acceptance asks for it), ANGLE_MAX 30 deg
static AltHoldStickParams stockParams ()
{
    return ALT_HOLD_STICK_DEFAULTS;
}


bool test_climb_rate_maps_to_ardupilot_throttle_pwm ()
{
    std::cout << "Testing: PILOT_SPD_UP=2.5 m/s + THR_DZ=100 maps a 1.25 m/s climb to the ArduPilot stick PWM..." << std::endl;

    const AltHoldStickParams p = stockParams();

    // ArduPilot forward check: the mid stick is get_control_mid() =
    // 1000 * (1500 - 1030) / (2000 - 1030) = 484.5, so the deadband top
    // is 584.5. A 1.25 m/s climb (half of 2.5) sits at control
    // 584.5 + 0.5 * 415.5 = 792.3 -> r_in 1030 + 0.7923 * 970 = 1798.5
    // -> 1799 (nearest microsecond)
    const uint16_t pwm = throttlePwmForClimbRate(p, 1.25);
    ASSERT_EQ(1799, pwm);

    // outside the dead zone: the PWM is above mid + dead zone
    const uint16_t deadband_top_pwm = throttlePwmFromControl(
        p, throttleControlMid(p) + p.throttle_deadzone);
    ASSERT_TRUE(pwm > deadband_top_pwm);

    // and ArduPilot maps that PWM back to 1.25 m/s within the
    // microsecond quantization
    ASSERT_NEAR(1.25, climbRateFromThrottlePwm(p, pwm), 0.01);

    // a zero demand gives the control mid point, which is the channel
    // midpoint 1500 - inside the THR_DZ dead zone
    ASSERT_EQ(1500, throttlePwmForClimbRate(p, 0.0));
    ASSERT_NEAR(0.0, climbRateFromThrottlePwm(p, 1500), 0.001);

    // full deflection reaches the speed limit, more saturates at the
    // channel end points
    ASSERT_EQ(2000, throttlePwmForClimbRate(p, 2.5));
    ASSERT_EQ(2000, throttlePwmForClimbRate(p, 9.0));
    // a full descend demand lands at the top of the channel dead zone
    ASSERT_EQ(1030, throttlePwmForClimbRate(p, -2.5));
    ASSERT_EQ(1030, throttlePwmForClimbRate(p, -9.0));
    // a descend demand maps through PILOT_SPD_DN
    ASSERT_NEAR(-1.25, climbRateFromThrottlePwm(p,
                    throttlePwmForClimbRate(p, -1.25)), 0.01);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_yaw_rate_maps_to_ardupilot_yaw_pwm ()
{
    std::cout << "Testing: PILOT_Y_RATE=90 deg/s maps a 45 deg/s yaw rate to the ArduPilot stick PWM..." << std::endl;

    AltHoldStickParams p = stockParams();
    p.pilot_yaw_rate_degs = 90.0; // explicit input - the stock default is 202.5

    // 45 deg/s is half of PILOT_Y_RATE -> half stick. The RCn_DZ=20
    // dead zone sits around the trim, so the usable high side is
    // 1520..2000 and half of it is 1760
    ASSERT_EQ(1760, yawPwmForYawRate(p, 45.0));
    // a left yaw (counter-clockwise) lands below the trim dead zone
    ASSERT_EQ(1240, yawPwmForYawRate(p, -45.0));
    // neutral is the channel trim
    ASSERT_EQ(1500, yawPwmForYawRate(p, 0.0));
    // at and past the rate limit the stick saturates at the end points
    ASSERT_EQ(2000, yawPwmForYawRate(p, 90.0));
    ASSERT_EQ(2000, yawPwmForYawRate(p, 180.0));
    ASSERT_EQ(1000, yawPwmForYawRate(p, -180.0));

    // ArduPilot reads that PWM back through norm_input_dz: 1760 is
    // (1760 - 1520) / (2000 - 1520) = 0.5 -> 0.5 * 90 = 45 deg/s
    ASSERT_NEAR(0.5, fractionFromStickPwm(p.yaw_min_pwm, p.yaw_trim_pwm,
                                          p.yaw_max_pwm, p.yaw_dz_pwm,
                                          p.yaw_reversed, 1760), 0.001);
    // anything inside the dead zone reads as zero demand
    ASSERT_NEAR(0.0, fractionFromStickPwm(p.yaw_min_pwm, p.yaw_trim_pwm,
                                          p.yaw_max_pwm, p.yaw_dz_pwm,
                                          p.yaw_reversed, 1510), 0.001);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_lean_angle_maps_to_ardupilot_roll_pitch_pwm ()
{
    std::cout << "Testing: ANGLE_MAX=3000 cdeg maps a 15 deg roll to the ArduPilot stick PWM with the right signs..." << std::endl;

    const AltHoldStickParams p = stockParams();

    // 15 deg is half of ANGLE_MAX (30 deg) -> half of the usable stick
    // span above the RCn_DZ=20 dead zone -> 1760
    ASSERT_EQ(1760, rollPwmForRollAngle(p, 15.0));
    // a right roll is a positive angle and lands above the trim;
    // a left roll lands below it
    ASSERT_TRUE(rollPwmForRollAngle(p, 15.0) > 1500);
    ASSERT_TRUE(rollPwmForRollAngle(p, -15.0) < 1500);
    ASSERT_EQ(1240, rollPwmForRollAngle(p, -15.0));

    // a forward pitch (nose down) maps BELOW the trim - the ArduPilot
    // pitch channel maps high PWM to nose-up
    ASSERT_TRUE(pitchPwmForPitchAngle(p, 15.0) < 1500);
    ASSERT_EQ(1240, pitchPwmForPitchAngle(p, 15.0));
    // a backward pitch lands above the trim
    ASSERT_TRUE(pitchPwmForPitchAngle(p, -15.0) > 1500);
    ASSERT_EQ(1760, pitchPwmForPitchAngle(p, -15.0));

    // neutral on a zero demand, saturation at ANGLE_MAX
    ASSERT_EQ(1500, rollPwmForRollAngle(p, 0.0));
    ASSERT_EQ(1500, pitchPwmForPitchAngle(p, 0.0));
    ASSERT_EQ(2000, rollPwmForRollAngle(p, 30.0));
    ASSERT_EQ(2000, rollPwmForRollAngle(p, 90.0));
    ASSERT_EQ(1000, pitchPwmForPitchAngle(p, 30.0));

    // and the FC reads 15 deg back from that PWM through norm_input_dz
    ASSERT_NEAR(0.5, fractionFromStickPwm(p.roll_min_pwm, p.roll_trim_pwm,
                                          p.roll_max_pwm, p.roll_dz_pwm,
                                          p.roll_reversed,
                                          rollPwmForRollAngle(p, 15.0)), 0.001);

    std::cout << "passed" << std::endl;
    return true;
}


// read a roll/pitch PWM pair back the way the FC does: norm_input_dz
// per channel, then rc_input_to_roll_pitch_rad. Returns the DE
// convention pitch (positive = forward).
static void readBackLeanAngles (const AltHoldStickParams &p,
                                const uint16_t roll_pwm,
                                const uint16_t pitch_pwm,
                                double &roll_deg,
                                double &pitch_deg)
{
    const double roll_in = fractionFromStickPwm(
        p.roll_min_pwm, p.roll_trim_pwm, p.roll_max_pwm,
        p.roll_dz_pwm, p.roll_reversed, roll_pwm);
    const double pitch_in = fractionFromStickPwm(
        p.pitch_min_pwm, p.pitch_trim_pwm, p.pitch_max_pwm,
        p.pitch_dz_pwm, p.pitch_reversed, pitch_pwm);
    rollPitchAnglesFromStickFractions(p.angle_max_deg, p.angle_max_deg,
                                      roll_in, pitch_in,
                                      roll_deg, pitch_deg);
    pitch_deg = -pitch_deg; // ArduPilot nose-up -> DE forward
}


bool test_combined_roll_pitch_demand_reads_back_correctly ()
{
    std::cout << "Testing: a combined 20 deg roll + 20 deg pitch demand reads back as 20/20 through the ArduPilot transform..." << std::endl;

    const AltHoldStickParams p = stockParams();

    // first reproduce the MV-0042 bug: independent single-axis
    // inverses under-command roll when pitch is nonzero - the FC
    // computes roll = atan(cos(pitch) * thrust.y)
    {
        const uint16_t roll_pwm = rollPwmForRollAngle(p, 20.0);
        const uint16_t pitch_pwm = pitchPwmForPitchAngle(p, 20.0);
        double rb_roll, rb_pitch;
        readBackLeanAngles(p, roll_pwm, pitch_pwm, rb_roll, rb_pitch);
        // pitch still reads back exactly, roll reads ~18.9 deg instead
        // of the demanded 20 - the wrong readback
        ASSERT_NEAR(20.0, rb_pitch, 0.2);
        ASSERT_NEAR(18.88, rb_roll, 0.2);
        ASSERT_TRUE(std::abs(rb_roll - 20.0) > 0.5);
    }

    // the combined inverse lands on the demand
    {
        uint16_t roll_pwm, pitch_pwm;
        rollPitchPwmForLeanAngles(p, 20.0, 20.0, roll_pwm, pitch_pwm);
        double rb_roll, rb_pitch;
        readBackLeanAngles(p, roll_pwm, pitch_pwm, rb_roll, rb_pitch);
        ASSERT_NEAR(20.0, rb_roll, 0.2);
        ASSERT_NEAR(20.0, rb_pitch, 0.2);
        // the fix is more roll stick than the single-axis 1840
        ASSERT_TRUE(roll_pwm > rollPwmForRollAngle(p, 20.0));
        ASSERT_EQ(1160, pitch_pwm);
    }

    // representative combined demands inside the angle limit, all
    // four quadrants
    const double cases[][2] = {
        {  5.0,  10.0}, { -5.0,  10.0}, {  5.0, -10.0}, { -5.0, -10.0},
        { 10.0,  20.0}, {-10.0,  20.0}, { 10.0, -20.0}, {-10.0, -20.0},
        { 15.0,  15.0}, {-15.0, -15.0}, {-15.0,  15.0}, { 15.0, -15.0},
        { 25.0,   5.0}, {-25.0,  -5.0}, {  0.0,  25.0}, { 25.0,   0.0},
    };
    for (const auto &c : cases) {
        uint16_t roll_pwm, pitch_pwm;
        rollPitchPwmForLeanAngles(p, c[0], c[1], roll_pwm, pitch_pwm);
        double rb_roll, rb_pitch;
        readBackLeanAngles(p, roll_pwm, pitch_pwm, rb_roll, rb_pitch);
        ASSERT_NEAR(c[0], rb_roll, 0.25);
        ASSERT_NEAR(c[1], rb_pitch, 0.25);
    }

    std::cout << "passed" << std::endl;
    return true;
}


bool test_combined_demand_saturates_at_the_angle_limit ()
{
    std::cout << "Testing: a combined demand beyond the angle cone saturates along the thrust direction..." << std::endl;

    const AltHoldStickParams p = stockParams();

    // 30 deg roll + 30 deg pitch at ANGLE_MAX=30 needs a thrust vector
    // longer than tan(30 deg) - ArduPilot limit_length() scales it
    // down, the inverse lands on the same limited lean
    uint16_t roll_pwm, pitch_pwm;
    rollPitchPwmForLeanAngles(p, 30.0, 30.0, roll_pwm, pitch_pwm);

    // both sticks stay inside the channel span
    ASSERT_TRUE(roll_pwm <= 2000 && roll_pwm >= 1000);
    ASSERT_TRUE(pitch_pwm <= 2000 && pitch_pwm >= 1000);

    // the readback is the thrust-limited lean (~22.2 roll / ~20.7
    // pitch in the DE convention), not the demanded 30/30
    double rb_roll, rb_pitch;
    readBackLeanAngles(p, roll_pwm, pitch_pwm, rb_roll, rb_pitch);
    ASSERT_NEAR(22.2, rb_roll, 0.3);
    ASSERT_NEAR(20.7, rb_pitch, 0.3);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_yaw_expo_inverts_the_fc_curve ()
{
    std::cout << "Testing: PILOT_Y_EXPO=0.4 moves the yaw stick so the rate still lands on the demand..." << std::endl;

    AltHoldStickParams p = stockParams();
    p.pilot_yaw_rate_degs = 90.0;
    p.pilot_yaw_expo = 0.4;

    // 45 deg/s of 90 -> rate fraction 0.5; inverse of
    // input_expo(0.4) -> stick fraction 0.5 / (0.6 + 0.4*0.5) = 0.625
    // -> 1520 + 0.625 * 480 = 1820, and the FC reads 45 deg/s back
    ASSERT_EQ(1820, yawPwmForYawRate(p, 45.0));
    ASSERT_EQ(1180, yawPwmForYawRate(p, -45.0));
    ASSERT_NEAR(45.0, yawRateFromYawPwm(p, yawPwmForYawRate(p, 45.0)), 0.01);
    ASSERT_NEAR(-45.0, yawRateFromYawPwm(p, yawPwmForYawRate(p, -45.0)), 0.01);
    // endpoints are unaffected by the expo
    ASSERT_EQ(2000, yawPwmForYawRate(p, 90.0));
    ASSERT_EQ(1000, yawPwmForYawRate(p, -90.0));

    // expo >= 0.95: ArduPilot skips the curve, the inverse is linear
    p.pilot_yaw_expo = 1.0;
    ASSERT_EQ(1760, yawPwmForYawRate(p, 45.0));

    // expo = 0 keeps the old linear behavior
    p.pilot_yaw_expo = 0.0;
    ASSERT_EQ(1760, yawPwmForYawRate(p, 45.0));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_rc_dead_zone_moves_the_usable_span ()
{
    std::cout << "Testing: a larger RCn_DZ moves the span start and a small demand still registers..." << std::endl;

    AltHoldStickParams p = stockParams();
    p.pilot_yaw_rate_degs = 90.0;
    p.yaw_dz_pwm = 40;

    // usable high side is now 1540..2000 - half stick is 1770
    ASSERT_EQ(1770, yawPwmForYawRate(p, 45.0));
    ASSERT_NEAR(45.0, 90.0 * fractionFromStickPwm(p.yaw_min_pwm, p.yaw_trim_pwm,
                                                 p.yaw_max_pwm, p.yaw_dz_pwm,
                                                 p.yaw_reversed, 1770), 0.01);
    // a small demand lands just outside the dead zone and still
    // registers: 4.5 deg/s -> 1540 + 0.05 * 460 = 1563 -> back to 4.5
    const uint16_t small = yawPwmForYawRate(p, 4.5);
    ASSERT_TRUE(small > 1540);
    ASSERT_NEAR(4.5, 90.0 * fractionFromStickPwm(p.yaw_min_pwm, p.yaw_trim_pwm,
                                                p.yaw_max_pwm, p.yaw_dz_pwm,
                                                p.yaw_reversed, small), 0.01);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_reversed_channels_mirror_the_demand ()
{
    std::cout << "Testing: RCn_REVERSED mirrors the stick demand like norm_input_dz / pwm_to_range_dz..." << std::endl;

    AltHoldStickParams p = stockParams();
    p.pilot_yaw_rate_degs = 90.0;
    p.yaw_reversed = true;

    // on a reversed yaw channel a 45 deg/s (clockwise) demand lands
    // below the trim dead zone: 1480 - 0.5 * 480 = 1240, and
    // norm_input_dz reads it back as +0.5 -> +45 deg/s
    ASSERT_EQ(1240, yawPwmForYawRate(p, 45.0));
    ASSERT_NEAR(0.5, fractionFromStickPwm(p.yaw_min_pwm, p.yaw_trim_pwm,
                                          p.yaw_max_pwm, p.yaw_dz_pwm,
                                          p.yaw_reversed, 1240), 0.001);

    // same on a reversed pitch channel: a forward pitch demand still
    // needs a nose-down fraction, which is +0.5 raw on the wire
    p.pitch_reversed = true;
    ASSERT_EQ(1760, pitchPwmForPitchAngle(p, 15.0));
    ASSERT_NEAR(-0.5, fractionFromStickPwm(p.pitch_min_pwm, p.pitch_trim_pwm,
                                           p.pitch_max_pwm, p.pitch_dz_pwm,
                                           p.pitch_reversed, 1760), 0.001);

    // a reversed throttle mirrors around the channel span: the 1.25 m/s
    // demand is control 792.3 -> r_in ~1798 -> pwm 2000 - 798 = 1202
    p.throttle_reversed = true;
    const uint16_t rev_pwm = throttlePwmForClimbRate(p, 1.25);
    ASSERT_TRUE(rev_pwm < 1500);
    ASSERT_NEAR(1.25, climbRateFromThrottlePwm(p, rev_pwm), 0.01);

    std::cout << "passed" << std::endl;
    return true;
}


// MV-0054: ArduPilot 4.8 moved the lean-angle limit to
// ATC_ANGLE_MAX in degrees (AC_AttitudeControl "ANGLE_MAX" group
// entry, _angle_max_deg); the legacy ANGLE_MAX top-level parameter on
// older firmware is centidegrees. The boundary must prefer the new
// name, keep the legacy name, and hold the fallback when neither
// exists.
bool test_angle_max_parameter_names_resolve ()
{
    std::cout << "Testing: ATC_ANGLE_MAX=45 deg wins on new firmware, ANGLE_MAX=4500 cdeg still works on old firmware..." << std::endl;

    // reproduce the bug first: the overlay used to ask only for the
    // legacy name, so on 4.8+ firmware (only ATC_ANGLE_MAX present)
    // no branch fired and the 30 deg fallback stood - every nonzero
    // lean demand was mapped against the wrong limit
    const auto buggy_overlay = [](const bool has_atc_angle_max_deg,
                                  const double atc_angle_max_deg,
                                  const bool has_angle_max_cdeg,
                                  const double angle_max_cdeg,
                                  const double fallback_deg) -> double {
        (void)has_atc_angle_max_deg;
        (void)atc_angle_max_deg; // never consulted - this is the bug
        if (has_angle_max_cdeg) return angle_max_cdeg / 100.0;
        return fallback_deg;
    };
    ASSERT_NEAR(30.0, buggy_overlay(true, 45.0, false, 0.0, 30.0), 1e-9);

    // only ATC_ANGLE_MAX=45 deg present (4.8+): the limit is 45 deg
    ASSERT_NEAR(45.0, angleMaxDegFromFcParams(true, 45.0, false, 0.0, 30.0), 1e-9);
    // only legacy ANGLE_MAX=4500 cdeg present: still resolves to 45 deg
    ASSERT_NEAR(45.0, angleMaxDegFromFcParams(false, 0.0, true, 4500.0, 30.0), 1e-9);
    // both names published: the new name wins
    ASSERT_NEAR(45.0, angleMaxDegFromFcParams(true, 45.0, true, 2000.0, 30.0), 1e-9);
    // neither name: the compiled fallback stands
    ASSERT_NEAR(30.0, angleMaxDegFromFcParams(false, 0.0, false, 0.0, 30.0), 1e-9);

    // and the resolved limit flows into the mapping: at ANGLE_MAX=45
    // a 22.5 deg roll demand is half stick, not the 30 deg-scale share
    AltHoldStickParams p = stockParams();
    p.angle_max_deg = angleMaxDegFromFcParams(true, 45.0, false, 0.0, 30.0);
    ASSERT_EQ(1760, rollPwmForRollAngle(p, 22.5));

    std::cout << "passed" << std::endl;
    return true;
}


// MV-0055: ArduPilot constrains the lean-angle parameter to
// 10..80 deg before it uses it
// (AC_AttitudeControl::lean_angle_max_cd / lean_angle_max_rad ->
// constrain_float(_angle_max_deg, AC_ATTITUDE_CONTROL_ANGLE_LIMIT_MIN,
// AC_ATTITUDE_CONTROL_ANGLE_LIMIT_MAX) = 10..80 on copter). The
// resolver used to return the raw FC value, so a parameter of 5 or
// 90 deg became the stick-mapping limit while the FC leaned against
// 10 or 80.
bool test_angle_max_fc_range_clamp ()
{
    std::cout << "Testing: ATC_ANGLE_MAX=5 or 90 deg resolves to the 10..80 deg limit the FC applies..." << std::endl;

    // reproduce the bug first: the resolver passed the raw FC value
    // through, so the mapping limit fell outside the 10..80 deg range
    // the FC can use
    const auto buggy_resolver = [](const bool has_atc_angle_max_deg,
                                   const double atc_angle_max_deg,
                                   const bool has_angle_max_cdeg,
                                   const double angle_max_cdeg,
                                   const double fallback_deg) -> double {
        if (has_atc_angle_max_deg) return atc_angle_max_deg;
        if (has_angle_max_cdeg) return angle_max_cdeg / 100.0;
        return fallback_deg;
    };
    AltHoldStickParams buggy = stockParams();
    buggy.angle_max_deg = buggy_resolver(true, 5.0, false, 0.0, 30.0);
    ASSERT_NEAR(5.0, buggy.angle_max_deg, 1e-9);
    // with a mapping limit of 5 deg a 5 deg roll demand already
    // saturates the stick - the FC reads it as a 10 deg lean
    ASSERT_EQ(2000, rollPwmForRollAngle(buggy, 5.0));

    // the clamp: out-of-range FC values land on the same bound the FC
    // applies, in-range values pass through untouched
    ASSERT_NEAR(10.0, angleMaxDegFromFcParams(true, 5.0, false, 0.0, 30.0), 1e-9);
    ASSERT_NEAR(80.0, angleMaxDegFromFcParams(true, 90.0, false, 0.0, 30.0), 1e-9);
    ASSERT_NEAR(45.0, angleMaxDegFromFcParams(true, 45.0, false, 0.0, 30.0), 1e-9);
    // the legacy centidegree name clamps the same way
    ASSERT_NEAR(10.0, angleMaxDegFromFcParams(false, 0.0, true, 500.0, 30.0), 1e-9);
    ASSERT_NEAR(80.0, angleMaxDegFromFcParams(false, 0.0, true, 9000.0, 30.0), 1e-9);

    // and the clamped limit flows into the mapping: at ATC_ANGLE_MAX=5
    // the FC leans to 10 deg, so a 5 deg roll demand is half stick,
    // not saturated
    AltHoldStickParams p = stockParams();
    p.angle_max_deg = angleMaxDegFromFcParams(true, 5.0, false, 0.0, 30.0);
    ASSERT_EQ(1760, rollPwmForRollAngle(p, 5.0));
    ASSERT_EQ(2000, rollPwmForRollAngle(p, 10.0));

    // at ATC_ANGLE_MAX=90 the FC leans to 80 deg: a 40 deg demand
    // reads back as 40 through the FC transform on the same clamped
    // limit
    p.angle_max_deg = angleMaxDegFromFcParams(true, 90.0, false, 0.0, 30.0);
    double rb_roll, rb_pitch;
    readBackLeanAngles(p, rollPwmForRollAngle(p, 40.0),
                       pitchPwmForPitchAngle(p, 0.0), rb_roll, rb_pitch);
    ASSERT_NEAR(40.0, rb_roll, 0.25);

    std::cout << "passed" << std::endl;
    return true;
}


// MV-0056: before the FC parameter list exists (no ATC_ANGLE_MAX, no
// ANGLE_MAX - or no list at all) the
// de_pilot.stick_mapping.angle_max_deg config fallback is the limit
// the mapping uses. The config read used to assign the raw key, so a
// fallback of 5 or 120 deg became the mapping limit while the FC can
// only lean 10..80 deg. The boundary now resolves the key through
// angleMaxDegFromFcParams with no FC parameter present, which lands
// on the same clamp the FC applies.
bool test_angle_max_config_fallback_clamps ()
{
    std::cout << "Testing: an out-of-range angle_max_deg config fallback resolves to the 10..80 deg limit before any FC parameter list exists..." << std::endl;

    // reproduce the bug first: the config read kept the raw key, so a
    // 120 deg fallback became the mapping limit (internally capped at
    // 85 deg). On that scale a 40 deg roll demand asks for ~0.47
    // stick, which the FC - clamped to its real 80 deg limit - reads
    // back as only ~37.7 deg: an under-command
    AltHoldStickParams buggy = stockParams();
    buggy.angle_max_deg = 120.0; // the raw config fallback, before the fix
    const uint16_t buggy_pwm = rollPwmForRollAngle(buggy, 40.0);
    ASSERT_TRUE(buggy_pwm < 1760);
    AltHoldStickParams fc_side = buggy;
    fc_side.angle_max_deg = 80.0; // what the FC actually applies
    double rb_roll, rb_pitch;
    readBackLeanAngles(fc_side, buggy_pwm,
                       pitchPwmForPitchAngle(buggy, 0.0), rb_roll, rb_pitch);
    ASSERT_TRUE(rb_roll < 39.0);

    // the clamp: the test feeds the same stick_mapping JSON object the
    // production config fallback read consumes. Out-of-range keys land
    // on the same bound the FC would apply.
    nlohmann::json stick_mapping;
    double config_angle_max_deg = 0.0;

    stick_mapping["angle_max_deg"] = 5.0;
    ASSERT_TRUE(readAngleMaxDegFromStickMappingConfig(stick_mapping, config_angle_max_deg));
    ASSERT_NEAR(10.0, config_angle_max_deg, 1e-9);

    stick_mapping["angle_max_deg"] = 120.0;
    ASSERT_TRUE(readAngleMaxDegFromStickMappingConfig(stick_mapping, config_angle_max_deg));
    ASSERT_NEAR(80.0, config_angle_max_deg, 1e-9);

    stick_mapping["angle_max_deg"] = 30.0;
    ASSERT_TRUE(readAngleMaxDegFromStickMappingConfig(stick_mapping, config_angle_max_deg));
    ASSERT_NEAR(30.0, config_angle_max_deg, 1e-9);

    // and the clamped fallback flows into the mapping: at a 5 deg
    // fallback the resolved limit is the 10 deg floor, so a 5 deg
    // roll demand is half stick, not saturated
    AltHoldStickParams p = stockParams();
    p.angle_max_deg = angleMaxDegFromFcParams(false, 0.0, false, 0.0, 5.0);
    ASSERT_EQ(1760, rollPwmForRollAngle(p, 5.0));
    ASSERT_EQ(2000, rollPwmForRollAngle(p, 10.0));

    // at a 120 deg fallback the resolved limit is the 80 deg cap: a
    // 40 deg demand is half stick and reads back as 40 on the FC side
    p.angle_max_deg = angleMaxDegFromFcParams(false, 0.0, false, 0.0, 120.0);
    ASSERT_EQ(1760, rollPwmForRollAngle(p, 40.0));
    readBackLeanAngles(p, rollPwmForRollAngle(p, 40.0),
                       pitchPwmForPitchAngle(p, 0.0), rb_roll, rb_pitch);
    ASSERT_NEAR(40.0, rb_roll, 0.25);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_pid_integral_uses_measured_dt ()
{
    std::cout << "Testing: the PID integral after 1 s at 10 Hz equals Ki * error * 1 s..." << std::endl;

    // the same drive the module gives the controller: setDeltaTime is
    // fed the measured update interval each cycle
    CAdvancedPIDController pid(0.0 /*kp*/, 2.0 /*ki*/, 0.0 /*kd*/,
                               0.01 /*dt, replaced below*/,
                               1000.0 /*integral_max*/, 1000.0 /*output limit*/,
                               0.0 /*ff*/, false /*antiwindup*/, 0.2);

    const double error = 0.5;
    uint64_t last_update_us = 0;
    const uint64_t t0 = 1000000000ULL;
    for (int cycle = 0; cycle < 10; ++cycle) {
        const uint64_t now = t0 + static_cast<uint64_t>(cycle) * 100000ULL; // 10 Hz
        const double dt = measuredPidDt(now, last_update_us);
        last_update_us = now;
        pid.setDeltaTime(dt);
        pid.calculate(error);
    }

    // 10 cycles of 0.1 s -> the integral sums Ki * error * 1.0 s
    ASSERT_NEAR(2.0 * 0.5 * 1.0, pid.getIntegralSum(), 0.0001);

    // the measured dt is the real gap, not the old fixed 10 ms:
    // a 100 ms cycle reports 0.1 s
    ASSERT_NEAR(0.1, measuredPidDt(1000100000ULL, 1000000000ULL), 0.0001);
    // a stalled loop caps the dt instead of kicking the integral
    ASSERT_TRUE(measuredPidDt(1010000000ULL, 1000000000ULL) <= 1.0);
    // the first cycle reports the nominal 10 Hz period
    ASSERT_NEAR(0.1, measuredPidDt(1000000000ULL, 0), 0.0001);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_trim_stays_bounded ()
{
    std::cout << "Testing: the PID trim on the mapped stick stays inside its bound..." << std::endl;

    // a huge PID output only nudges the stick by the trim bound
    ASSERT_EQ(1800, stickPwmWithTrim(1750, 300.0,  50.0, 1000, 2000));
    ASSERT_EQ(1700, stickPwmWithTrim(1750, -300.0, 50.0, 1000, 2000));
    ASSERT_EQ(1800, stickPwmWithTrim(1750,  50.0,  50.0, 1000, 2000));
    // and the combination still respects the channel range
    ASSERT_EQ(2000, stickPwmWithTrim(1990, 100.0, 50.0, 1000, 2000));
    ASSERT_EQ(1000, stickPwmWithTrim(1010, -100.0, 50.0, 1000, 2000));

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

    RUN_TEST(test_climb_rate_maps_to_ardupilot_throttle_pwm);
    RUN_TEST(test_yaw_rate_maps_to_ardupilot_yaw_pwm);
    RUN_TEST(test_lean_angle_maps_to_ardupilot_roll_pitch_pwm);
    RUN_TEST(test_combined_roll_pitch_demand_reads_back_correctly);
    RUN_TEST(test_combined_demand_saturates_at_the_angle_limit);
    RUN_TEST(test_yaw_expo_inverts_the_fc_curve);
    RUN_TEST(test_rc_dead_zone_moves_the_usable_span);
    RUN_TEST(test_reversed_channels_mirror_the_demand);
    RUN_TEST(test_angle_max_parameter_names_resolve);
    RUN_TEST(test_angle_max_fc_range_clamp);
    RUN_TEST(test_angle_max_config_fallback_clamps);
    RUN_TEST(test_pid_integral_uses_measured_dt);
    RUN_TEST(test_trim_stays_bounded);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
