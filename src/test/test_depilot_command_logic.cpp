/**
 * @file test_depilot_command_logic.cpp
 * @brief tests for the pure DE-Pilot altitude/yaw command decisions
 *  (de_pilot/fcb_de_pilot_altitude_logic.hpp and
 *  de_pilot/fcb_de_pilot_yaw_logic.hpp, GL-0404 B7/B10-B13 / MV-0041):
 *  an airborne climb in GUIDED sends changeAltitude and never
 *  takeOff, a guided command goes out once per target, a relative yaw
 *  resolves once to an absolute heading and sends CONDITION_YAW one
 *  time, the yaw RC channel follows the correction instead of a fixed
 *  1500, and a descend timeout ends ABORTED. MV-0044 adds the operator
 *  text-message budget: one altitude operation sends one start notice and
 *  at most one terminal completion/failure notice, never a stream of
 *  activation, phase or progress messages.
 *
 *  Same style as the other tests in this dir: primitives only, no
 *  MAVLink SDK, no module state.
 */
#include <cmath>
#include <iostream>
#include <string>
#include "../de_pilot/fcb_de_pilot_altitude_logic.hpp"
#include "../de_pilot/fcb_de_pilot_yaw_logic.hpp"
#include "../de_pilot/fcb_de_pilot_stick_mapping.hpp"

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

// AltitudeControlPhase literals (fcb_de_pilot_change_altitude.hpp enum
// order, kept local like the constants under test):
// IDLE=0 ARM_CHECK=1 ARMED=2 ASCENDING=3 DESCENDING=4 COMPLETE=5 ABORTED=6
static const int PHASE_COMPLETE_LOCAL = 5;
static const int PHASE_ABORTED_LOCAL  = 6;

static const double YAW_DEADBAND_RAD = 0.05; // fcb_de_pilot_yaw_control.hpp


bool test_airborne_climb_sends_change_altitude_not_takeoff ()
{
    std::cout << "Testing: an airborne climb in GUIDED sends changeAltitude, not takeOff..." << std::endl;

    // in the air: changeAltitude (NAV_TAKEOFF would be refused)
    ASSERT_EQ(GUIDED_ALTITUDE_CMD_CHANGE_ALTITUDE, guidedAltitudeCommand(true));
    // on the ground: takeOff
    ASSERT_EQ(GUIDED_ALTITUDE_CMD_TAKEOFF, guidedAltitudeCommand(false));

    // the command goes out once per target, not every 100 ms cycle:
    // first cycle sends, the next cycles on the same target do not
    ASSERT_TRUE (guidedAltitudeCommandDue(50.0, 0.0,  false)); // never sent -> due
    ASSERT_FALSE(guidedAltitudeCommandDue(50.0, 50.0, true));  // sent for this target
    ASSERT_FALSE(guidedAltitudeCommandDue(50.0, 50.0, true));  // still not due next cycle
    // a new target makes the command due again - once
    ASSERT_TRUE (guidedAltitudeCommandDue(80.0, 50.0, true));
    ASSERT_FALSE(guidedAltitudeCommandDue(80.0, 80.0, true));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_relative_yaw_sends_condition_yaw_once ()
{
    std::cout << "Testing: a relative yaw of 90 deg in GUIDED sends CONDITION_YAW one time..." << std::endl;

    // model the send flag the way the module drives it: setYawTarget
    // resets it, the first apply sends, later cycles see it sent
    bool command_sent = false;                 // setYawTarget() reset
    int sends = 0;
    for (int cycle = 0; cycle < 10; ++cycle) { // ten 100 ms cycles
        if (yawCommandDue(command_sent)) {
            ++sends;
            command_sent = true;               // apply marks it sent
        }
    }
    ASSERT_EQ(1, sends);

    // a new target resets the flag and sends once more
    command_sent = false;
    ASSERT_TRUE(yawCommandDue(command_sent));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_relative_yaw_rc_target_is_heading_plus_angle ()
{
    std::cout << "Testing: a relative yaw of 90 deg in ALT_HOLD targets start heading + 90 deg..." << std::endl;

    const double start_heading_deg = 40.0;

    // clockwise relative: target = heading at request + angle
    ASSERT_EQ(130.0, resolveYawTargetDeg(90.0, start_heading_deg, true,  true));
    // counter-clockwise relative: heading - angle, wrapped into [0, 360)
    ASSERT_EQ(310.0, resolveYawTargetDeg(90.0, start_heading_deg, false, true));
    // wrap past 360
    ASSERT_EQ(30.0,  resolveYawTargetDeg(90.0, 300.0,           true,  true));
    // absolute request keeps its angle and ignores the heading
    ASSERT_EQ(90.0,  resolveYawTargetDeg(90.0, start_heading_deg, true,  false));

    // the requested rate is the limit; 0 or negative falls back to the
    // configured default
    ASSERT_EQ(60.0, effectiveYawRateDeg(60.0, 30.0));
    ASSERT_EQ(30.0, effectiveYawRateDeg(0.0,  30.0));
    ASSERT_EQ(30.0, effectiveYawRateDeg(-5.0, 30.0));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_yaw_channel_follows_correction_not_fixed_1500 ()
{
    std::cout << "Testing: during a change altitude with a yaw target the yaw channel is not fixed at 1500..." << std::endl;

    // a relative 90 deg turn resolves to an error far outside the
    // deadband, so the RC loop must drive the channel
    const double target_rad = resolveYawTargetDeg(90.0, 40.0, true, true) * M_PI / 180.0;
    const double heading_rad = 40.0 * M_PI / 180.0;
    const double error_rad = angleErrorRad(target_rad - heading_rad);
    ASSERT_TRUE(std::abs(error_rad) > YAW_DEADBAND_RAD);

    // a PID trim on top of the neutral stick maps to a channel offset
    // from 1500, clamped to the yaw stick range - never pinned at 1500
    // while correcting. The mapping lives in the stick-mapping unit
    // (MV-0042): stickPwmWithTrim(base, trim, trim_max, min, max)
    ASSERT_TRUE(stickPwmWithTrim(1500,  150.0, 1000.0, 1200, 1800) != 1500);
    ASSERT_EQ (1650, stickPwmWithTrim(1500,  150.0, 1000.0, 1200, 1800));
    ASSERT_EQ (1350, stickPwmWithTrim(1500, -150.0, 1000.0, 1200, 1800));
    ASSERT_EQ (1800, stickPwmWithTrim(1500, 1000.0, 1000.0, 1200, 1800));  // clamp high
    ASSERT_EQ (1200, stickPwmWithTrim(1500, -1000.0, 1000.0, 1200, 1800)); // clamp low
    // inside the deadband the loop asks for 0 and the channel is neutral
    ASSERT_EQ (1500, stickPwmWithTrim(1500, 0.0, 1000.0, 1200, 1800));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_descend_timeout_reports_aborted ()
{
    std::cout << "Testing: a descend timeout ends in phase ABORTED..." << std::endl;

    ASSERT_EQ(PHASE_ABORTED_LOCAL, altitudePhaseAfterTimeout());
    ASSERT_EQ(ALTITUDE_PHASE_ABORTED, altitudePhaseAfterTimeout());
    ASSERT_TRUE(altitudePhaseAfterTimeout() != PHASE_COMPLETE_LOCAL);

    // B12: the arm-wait warning period is 10 s in microseconds
    ASSERT_EQ(10000000ULL, ARM_WAIT_WARN_US);
    const uint64_t t0 = 1000000000ULL; // arbitrary monotonic instant, us
    ASSERT_FALSE(armWaitWarnDue(t0 +  9000000, t0));        // inside 10 s
    ASSERT_TRUE (armWaitWarnDue(t0 + 10000001, t0));        // just past 10 s
    ASSERT_FALSE(armWaitWarnDue(t0 + 99999999, 0));         // timer reset

    // D20: the console line prints at most one time every 5 s
    ASSERT_EQ(5000000ULL, ARM_WAIT_CONSOLE_LOG_US);
    ASSERT_TRUE (armWaitConsoleLogDue(t0, 0));              // first line
    ASSERT_FALSE(armWaitConsoleLogDue(t0 + 4999999, t0));   // inside 5 s
    ASSERT_TRUE (armWaitConsoleLogDue(t0 + 5000000, t0));   // 5 s boundary

    std::cout << "passed" << std::endl;
    return true;
}


bool test_change_altitude_operator_notice_budget ()
{
    std::cout << "Testing: one change altitude sends no more than 3 GCS text messages..." << std::endl;

    // Model the production sequence in fcb_de_pilot_change_altitude.cpp:
    // startAltitudeChange consumes the begin marker and sends the start
    // notice; a completion consumes the one terminal notice; uninit() then
    // aborts the same object but cannot send a second terminal notice.
    AltitudeOperatorNoticeState notice_state;
    int send_error_message_calls = 0;

    altitudeOperatorNoticeBegin(notice_state);
    ++send_error_message_calls;                     // operation start notice

    if (altitudeOperatorTerminalNoticeDue(notice_state)) {
        ++send_error_message_calls;                 // completion notice
    }
    if (altitudeOperatorTerminalNoticeDue(notice_state)) {
        ++send_error_message_calls;                 // shutdown after completion: suppressed
    }

    ASSERT_EQ(2, send_error_message_calls);
    ASSERT_TRUE(send_error_message_calls <= 3);

    // The failure path has the same budget: one start and one failure,
    // even when the abort path runs again during shutdown.
    notice_state = AltitudeOperatorNoticeState();
    send_error_message_calls = 0;
    altitudeOperatorNoticeBegin(notice_state);
    ++send_error_message_calls;
    if (altitudeOperatorTerminalNoticeDue(notice_state)) {
        ++send_error_message_calls;                 // timeout failure notice
    }
    if (altitudeOperatorTerminalNoticeDue(notice_state)) {
        ++send_error_message_calls;                 // repeated abort: suppressed
    }

    ASSERT_EQ(2, send_error_message_calls);
    ASSERT_TRUE(send_error_message_calls <= 3);

    // A shutdown before any start sends no terminal notice at all.
    notice_state = AltitudeOperatorNoticeState();
    ASSERT_FALSE(altitudeOperatorTerminalNoticeDue(notice_state));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_zero_global_fields_still_accept_relative_altitude ()
{
    std::cout << "Testing: zero global lat/lon/alt still accept a valid relative_alt..." << std::endl;

    GlobalPositionAltitudeFields fields;
    fields.lat_degE7 = 0;
    fields.lon_degE7 = 0;
    fields.alt_msl_mm = 0;
    fields.relative_alt_mm = 9802; // 9.802 m above home

    const uint64_t message_time_us = 1000000;
    const HomeRelativeAltitudeReading reading =
        evaluateHomeRelativeAltitude(fields, message_time_us,
                                     message_time_us + 100000);
    ASSERT_TRUE(reading.message_fresh);
    ASSERT_TRUE(reading.altitude_sane);
    ASSERT_TRUE(reading.valid);
    ASSERT_NEAR(9.802, reading.altitude_m, 0.0001);
    ASSERT_EQ(100000ULL, reading.age_us);

    // The freshness boundary is inclusive; one microsecond later is stale.
    const HomeRelativeAltitudeReading boundary =
        evaluateHomeRelativeAltitude(fields, message_time_us,
                                     message_time_us + HOME_ALTITUDE_MAX_AGE_US);
    ASSERT_TRUE(boundary.valid);
    const HomeRelativeAltitudeReading stale =
        evaluateHomeRelativeAltitude(fields, message_time_us,
                                     message_time_us + HOME_ALTITUDE_MAX_AGE_US + 1);
    ASSERT_FALSE(stale.message_fresh);
    ASSERT_FALSE(stale.valid);

    // No receive stamp and a future stamp are both invalid.
    ASSERT_FALSE(evaluateHomeRelativeAltitude(fields, 0, message_time_us).valid);
    ASSERT_FALSE(evaluateHomeRelativeAltitude(fields, message_time_us + 1,
                                              message_time_us).valid);

    // The sanity bound is wide, but a corrupt relative_alt outside it is
    // rejected even when the message is fresh.
    GlobalPositionAltitudeFields corrupt = fields;
    corrupt.relative_alt_mm = HOME_RELATIVE_ALTITUDE_LIMIT_MM + 1;
    ASSERT_FALSE(evaluateHomeRelativeAltitude(corrupt, message_time_us,
                                              message_time_us).valid);
    corrupt.relative_alt_mm = -HOME_RELATIVE_ALTITUDE_LIMIT_MM - 1;
    ASSERT_FALSE(evaluateHomeRelativeAltitude(corrupt, message_time_us,
                                              message_time_us).valid);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_downward_rangefinder_orientation_and_range_gate ()
{
    std::cout << "Testing: only an in-range downward rangefinder is valid..." << std::endl;

    DownwardDistanceSensorFields sensor;
    sensor.orientation = DOWNWARD_DISTANCE_SENSOR_ORIENTATION;
    sensor.min_distance_cm = 20;
    sensor.max_distance_cm = 4000;
    sensor.current_distance_cm = 979;
    ASSERT_TRUE(downwardDistanceSensorValid(sensor));
    ASSERT_NEAR(9.79, downwardDistanceSensorRangeM(sensor), 0.0001);

    // The advertised min/max limits are strict saturation boundaries.
    sensor.current_distance_cm = sensor.min_distance_cm;
    ASSERT_FALSE(downwardDistanceSensorValid(sensor));
    sensor.current_distance_cm = sensor.max_distance_cm;
    ASSERT_FALSE(downwardDistanceSensorValid(sensor));

    // Below range, above range, zero, a wrong orientation, and an
    // inverted sensor range are all rejected.
    sensor.current_distance_cm = sensor.min_distance_cm - 1;
    ASSERT_FALSE(downwardDistanceSensorValid(sensor));
    sensor.current_distance_cm = sensor.max_distance_cm + 1;
    ASSERT_FALSE(downwardDistanceSensorValid(sensor));
    sensor.current_distance_cm = 0;
    ASSERT_FALSE(downwardDistanceSensorValid(sensor));

    sensor.current_distance_cm = 979;
    sensor.orientation = 0; // forward-facing distance sensor, not downward
    ASSERT_FALSE(downwardDistanceSensorValid(sensor));

    sensor.orientation = DOWNWARD_DISTANCE_SENSOR_ORIENTATION;
    sensor.min_distance_cm = 4000;
    sensor.max_distance_cm = 20;
    ASSERT_FALSE(downwardDistanceSensorValid(sensor));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_surface_range_rangefinder_then_flat_ground_fallback ()
{
    std::cout << "Testing: rangefinder is preferred and relative_alt is only the fallback..." << std::endl;

    HomeRelativeAltitudeReading altitude;
    altitude.valid = true;
    altitude.message_fresh = true;
    altitude.altitude_sane = true;
    altitude.altitude_m = 9.802;

    DownwardDistanceSensorFields sensor;
    sensor.orientation = DOWNWARD_DISTANCE_SENSOR_ORIENTATION;
    sensor.min_distance_cm = 20;
    sensor.max_distance_cm = 4000;
    sensor.current_distance_cm = 550;

    DownCameraSurfaceRange selection =
        selectDownCameraSurfaceRange(sensor, altitude);
    ASSERT_TRUE(selection.valid);
    ASSERT_TRUE(selection.rangefinder_used);
    ASSERT_FALSE(selection.flat_ground_fallback_used);
    ASSERT_NEAR(5.5, selection.range_m, 0.0001);

    // An out-of-range downward measurement falls back to the valid
    // home-relative altitude. This fallback is documented as flat-ground
    // only, not terrain clearance.
    sensor.current_distance_cm = 5000;
    selection = selectDownCameraSurfaceRange(sensor, altitude);
    ASSERT_TRUE(selection.valid);
    ASSERT_FALSE(selection.rangefinder_used);
    ASSERT_TRUE(selection.flat_ground_fallback_used);
    ASSERT_NEAR(9.802, selection.range_m, 0.0001);

    // A forward-facing sensor never supplies the down-camera range.
    sensor.orientation = 0;
    sensor.current_distance_cm = 550;
    selection = selectDownCameraSurfaceRange(sensor, altitude);
    ASSERT_TRUE(selection.valid);
    ASSERT_FALSE(selection.rangefinder_used);
    ASSERT_TRUE(selection.flat_ground_fallback_used);

    // With no valid rangefinder and no valid home-relative altitude there
    // is no safe surface range.
    altitude.valid = false;
    selection = selectDownCameraSurfaceRange(sensor, altitude);
    ASSERT_FALSE(selection.valid);
    ASSERT_FALSE(selection.rangefinder_used);
    ASSERT_FALSE(selection.flat_ground_fallback_used);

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

    RUN_TEST(test_airborne_climb_sends_change_altitude_not_takeoff);
    RUN_TEST(test_relative_yaw_sends_condition_yaw_once);
    RUN_TEST(test_relative_yaw_rc_target_is_heading_plus_angle);
    RUN_TEST(test_yaw_channel_follows_correction_not_fixed_1500);
    RUN_TEST(test_descend_timeout_reports_aborted);
    RUN_TEST(test_change_altitude_operator_notice_budget);
    RUN_TEST(test_zero_global_fields_still_accept_relative_altitude);
    RUN_TEST(test_downward_rangefinder_orientation_and_range_gate);
    RUN_TEST(test_surface_range_rangefinder_then_flat_ground_fallback);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
