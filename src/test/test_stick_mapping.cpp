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
 */
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include "../de_pilot/fcb_de_pilot_stick_mapping.hpp"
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
    RUN_TEST(test_rc_dead_zone_moves_the_usable_span);
    RUN_TEST(test_reversed_channels_mirror_the_demand);
    RUN_TEST(test_pid_integral_uses_measured_dt);
    RUN_TEST(test_trim_stays_bounded);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
