/**
 * @file test_depilot_fc_adapter.cpp
 * @brief tests for the MV-0070 flight-controller adapter boundary:
 *  the physical demand contract, the ArduPilot-style PWM conversion,
 *  feedback freshness/validity metadata, adapter injection with a test
 *  double, and the source rule that common DE-Pilot operations do not
 *  call the MAVLink SDK directly.
 */
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "../de_pilot/fcb_de_pilot_fc_adapter.hpp"
#include "../de_pilot/fcb_de_pilot_fc_adapter_logic.hpp"

using namespace de::fcb::depilot;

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

static RCMAP_CHANNELS_MAP_INFO_STRUCT stockRcMap ()
{
    RCMAP_CHANNELS_MAP_INFO_STRUCT rc_map;
    rc_map.rcmap_roll = 0;
    rc_map.rcmap_pitch = 1;
    rc_map.rcmap_throttle = 2;
    rc_map.rcmap_yaw = 3;
    rc_map.is_valid = true;
    rc_map.use_smart_rc = true;
    return rc_map;
}

static void expectDemandPwm (const AltHoldStickParams &params,
                             const FCAttitudeDemand &demand,
                             uint16_t rc_channels[RC_CHANNELS_MAX])
{
    ardupilotAttitudeDemandPwm(params, stockRcMap(), demand,
                               0.0, 0.0, 100.0, 100.0, rc_channels);
}

bool test_neutral_demand_matches_mv0042_pwm ()
{
    std::cout << "Testing: neutral adapter demand matches the MV-0042 stick PWM..." << std::endl;

    const AltHoldStickParams params = ALT_HOLD_STICK_DEFAULTS;
    const FCAttitudeDemand demand = neutralFCAttitudeDemand();
    uint16_t channels[RC_CHANNELS_MAX];
    expectDemandPwm(params, demand, channels);

    ASSERT_EQ(1500, channels[0]);
    ASSERT_EQ(1500, channels[1]);
    ASSERT_EQ(1500, channels[2]);
    ASSERT_EQ(1500, channels[3]);
    ASSERT_EQ((uint16_t)UINT16_MAX, channels[4]);

    ASSERT_EQ(rollPwmForRollAngle(params, 0.0), channels[0]);
    ASSERT_EQ(pitchPwmForPitchAngle(params, 0.0), channels[1]);
    ASSERT_EQ(throttlePwmForClimbRate(params, 0.0), channels[2]);
    ASSERT_EQ(yawPwmForYawRate(params, 0.0), channels[3]);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_combined_lean_matches_mv0042_pwm ()
{
    std::cout << "Testing: combined roll/pitch adapter demand uses the exact MV-0042 inverse..." << std::endl;

    const AltHoldStickParams params = ALT_HOLD_STICK_DEFAULTS;
    FCAttitudeDemand demand;
    demand.roll_angle_deg = 20.0;
    demand.pitch_angle_deg = 20.0;
    demand.climb_rate_ms = 1.25;
    demand.yaw_rate_degs = 45.0;

    uint16_t channels[RC_CHANNELS_MAX];
    expectDemandPwm(params, demand, channels);

    uint16_t expected_roll, expected_pitch;
    rollPitchPwmForLeanAngles(params, 20.0, 20.0,
                              expected_roll, expected_pitch);
    ASSERT_EQ(expected_roll, channels[0]);
    ASSERT_EQ(expected_pitch, channels[1]);
    ASSERT_EQ(throttlePwmForClimbRate(params, 1.25), channels[2]);
    ASSERT_EQ(yawPwmForYawRate(params, 45.0), channels[3]);

    // Known MV-0042 regression shape: the coupled roll inverse needs
    // more stick than the independent single-axis inverse, and a forward
    // pitch stays below the trim.
    ASSERT_TRUE(channels[0] > rollPwmForRollAngle(params, 20.0));
    ASSERT_TRUE(channels[1] < 1500);
    ASSERT_EQ(1799, channels[2]);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_saturation_and_reversal_match_mv0042_pwm ()
{
    std::cout << "Testing: adapter conversion keeps saturation and channel reversal semantics..." << std::endl;

    AltHoldStickParams params = ALT_HOLD_STICK_DEFAULTS;
    params.roll_reversed = true;
    params.yaw_reversed = true;

    FCAttitudeDemand demand;
    demand.roll_angle_deg = 90.0;
    demand.pitch_angle_deg = -90.0;
    demand.climb_rate_ms = 9.0;
    demand.yaw_rate_degs = 45.0;

    uint16_t channels[RC_CHANNELS_MAX];
    expectDemandPwm(params, demand, channels);

    uint16_t expected_roll, expected_pitch;
    rollPitchPwmForLeanAngles(params, 90.0, -90.0,
                              expected_roll, expected_pitch);
    ASSERT_EQ(expected_roll, channels[0]);
    ASSERT_EQ(expected_pitch, channels[1]);
    ASSERT_EQ(throttlePwmForClimbRate(params, 9.0), channels[2]);
    ASSERT_EQ(yawPwmForYawRate(params, 45.0), channels[3]);
    ASSERT_EQ(2000, channels[2]);
    ASSERT_TRUE(channels[0] < 1500); // positive right roll on reversed roll channel
    ASSERT_TRUE(channels[3] < 1500); // positive clockwise yaw on reversed yaw channel

    std::cout << "passed" << std::endl;
    return true;
}

bool test_feedback_validity_and_sample_time ()
{
    std::cout << "Testing: feedback scalar validity and sample time are explicit..." << std::endl;

    const uint64_t now_us = 2000000;
    const FCAdapterScalarFeedback fresh = fcAdapterScalarFeedback(
        12.5, 1500000, now_us);
    ASSERT_TRUE(fresh.valid);
    ASSERT_NEAR(12.5, fresh.value, 0.001);
    ASSERT_EQ((uint64_t)1500000, fresh.sample_time_us);

    const FCAdapterScalarFeedback stale = fcAdapterScalarFeedback(
        12.5, 900000, now_us);
    ASSERT_FALSE(stale.valid);
    ASSERT_EQ((uint64_t)900000, stale.sample_time_us);

    const FCAdapterScalarFeedback never_received = fcAdapterScalarFeedback(
        12.5, 0, now_us);
    ASSERT_FALSE(never_received.valid);

    const FCAdapterScalarFeedback insane = fcAdapterScalarFeedback(
        12.5, 1500000, now_us, false);
    ASSERT_FALSE(insane.valid);

    std::cout << "passed" << std::endl;
    return true;
}

class CTestPilotAdapter final : public IFCPilotAdapter
{
public:
    FCAdapterFeedback readFeedback () override
    {
        FCAdapterFeedback feedback;
        feedback.altitude_m.valid = true;
        feedback.altitude_m.value = 3.0;
        feedback.altitude_m.sample_time_us = 100;
        feedback.vertical_speed_ms.valid = true;
        feedback.vertical_speed_ms.value = 0.5;
        feedback.vertical_speed_ms.sample_time_us = 100;
        feedback.yaw_rad.valid = true;
        feedback.yaw_rad.value = 1.0;
        feedback.yaw_rad.sample_time_us = 100;
        feedback.yaw_rate_rads.valid = true;
        feedback.yaw_rate_rads.value = 0.1;
        feedback.yaw_rate_rads.sample_time_us = 100;
        return feedback;
    }

    DepilotHoldHealth readHoldHealth () override
    {
        ++hold_health_calls;
        last_hold_health.position_absolute = true;
        return last_hold_health;
    }

    bool sendAttitudeDemand (const FCAttitudeDemand &demand) override
    {
        ++attitude_calls;
        last_demand = demand;
        return true;
    }

    void releaseAttitudeControl () override { ++release_calls; }

    bool setArmed (const bool armed) override
    {
        ++arm_calls;
        last_armed = armed;
        return true;
    }

    bool setMode (const int andruav_mode, const int vehicle_type) override
    {
        ++mode_calls;
        last_mode = andruav_mode;
        last_vehicle_type = vehicle_type;
        return true;
    }

    bool sendGuidedAltitudeTarget (const double altitude_m,
                                   const bool takeoff) override
    {
        ++guided_altitude_calls;
        last_guided_altitude_m = altitude_m;
        last_takeoff = takeoff;
        return true;
    }

    bool sendGuidedYawTarget (const double heading_deg,
                              const double rate_degs,
                              const bool clockwise) override
    {
        ++guided_yaw_calls;
        last_heading_deg = heading_deg;
        last_rate_degs = rate_degs;
        last_clockwise = clockwise;
        return true;
    }

    void resetVerticalLoop () override { ++vertical_reset_calls; }
    void resetYawLoop () override { ++yaw_reset_calls; }

    int attitude_calls = 0;
    int hold_health_calls = 0;
    int release_calls = 0;
    int arm_calls = 0;
    int mode_calls = 0;
    int guided_altitude_calls = 0;
    int guided_yaw_calls = 0;
    int vertical_reset_calls = 0;
    int yaw_reset_calls = 0;
    bool last_armed = false;
    int last_mode = 0;
    int last_vehicle_type = 0;
    double last_guided_altitude_m = 0.0;
    bool last_takeoff = false;
    double last_heading_deg = 0.0;
    double last_rate_degs = 0.0;
    bool last_clockwise = false;
    FCAttitudeDemand last_demand;
    DepilotHoldHealth last_hold_health;
};

bool test_adapter_injection_with_test_adapter ()
{
    std::cout << "Testing: common adapter entry point uses the installed test adapter..." << std::endl;

    CTestPilotAdapter test_adapter;
    setFCPilotAdapter(&test_adapter);

    FCAttitudeDemand demand;
    demand.roll_angle_deg = 4.0;
    demand.pitch_angle_deg = 5.0;
    demand.climb_rate_ms = 0.75;
    demand.yaw_rate_degs = 20.0;
    demand.close_vertical_loop = true;
    demand.close_yaw_loop = true;

    ASSERT_TRUE(fcPilotAdapter().sendAttitudeDemand(demand));
    ASSERT_EQ(1, test_adapter.attitude_calls);
    ASSERT_NEAR(4.0, test_adapter.last_demand.roll_angle_deg, 0.001);
    ASSERT_NEAR(5.0, test_adapter.last_demand.pitch_angle_deg, 0.001);
    ASSERT_NEAR(0.75, test_adapter.last_demand.climb_rate_ms, 0.001);
    ASSERT_NEAR(20.0, test_adapter.last_demand.yaw_rate_degs, 0.001);
    ASSERT_TRUE(test_adapter.last_demand.close_vertical_loop);
    ASSERT_TRUE(test_adapter.last_demand.close_yaw_loop);

    ASSERT_TRUE(fcPilotAdapter().setArmed(true));
    ASSERT_EQ(1, test_adapter.arm_calls);
    ASSERT_TRUE(test_adapter.last_armed);

    ASSERT_TRUE(fcPilotAdapter().setMode(7, 2));
    ASSERT_EQ(1, test_adapter.mode_calls);
    ASSERT_EQ(7, test_adapter.last_mode);
    ASSERT_EQ(2, test_adapter.last_vehicle_type);

    ASSERT_TRUE(fcPilotAdapter().sendGuidedAltitudeTarget(8.0, true));
    ASSERT_EQ(1, test_adapter.guided_altitude_calls);
    ASSERT_NEAR(8.0, test_adapter.last_guided_altitude_m, 0.001);
    ASSERT_TRUE(test_adapter.last_takeoff);

    ASSERT_TRUE(fcPilotAdapter().sendGuidedYawTarget(90.0, 30.0, true));
    ASSERT_EQ(1, test_adapter.guided_yaw_calls);

    fcPilotAdapter().releaseAttitudeControl();
    fcPilotAdapter().resetVerticalLoop();
    fcPilotAdapter().resetYawLoop();
    ASSERT_EQ(1, test_adapter.release_calls);
    ASSERT_EQ(1, test_adapter.vertical_reset_calls);
    ASSERT_EQ(1, test_adapter.yaw_reset_calls);

    const DepilotHoldHealth hold_health = fcPilotAdapter().readHoldHealth();
    ASSERT_EQ(1, test_adapter.hold_health_calls);
    ASSERT_TRUE(hold_health.position_absolute);

    const FCAdapterFeedback feedback = fcPilotAdapter().readFeedback();
    ASSERT_TRUE(feedback.altitude_m.valid);
    ASSERT_TRUE(feedback.vertical_speed_ms.valid);
    ASSERT_TRUE(feedback.yaw_rad.valid);
    ASSERT_TRUE(feedback.yaw_rate_rads.valid);

    resetFCPilotAdapter();
    ASSERT_FALSE(fcPilotAdapter().setArmed(true));
    ASSERT_FALSE(fcPilotAdapter().readFeedback().altitude_m.valid);
    ASSERT_FALSE(fcPilotAdapter().readHoldHealth().position_absolute);

    std::cout << "passed" << std::endl;
    return true;
}

static std::string sourceRoot ()
{
#ifdef DE_TEST_SOURCE_ROOT
    return DE_TEST_SOURCE_ROOT;
#else
    const std::string file_path = __FILE__;
    const std::string marker = "/src/test/";
    const size_t pos = file_path.find(marker);
    if (pos == std::string::npos) return std::string();
    return file_path.substr(0, pos);
#endif
}

static bool readTextFile (const std::string &path, std::string &contents)
{
    std::ifstream input(path);
    if (!input) return false;
    std::ostringstream stream;
    stream << input.rdbuf();
    contents = stream.str();
    return true;
}

bool test_common_operations_have_no_direct_ardupilot_calls ()
{
    std::cout << "Testing: common DE-Pilot operation sources use the adapter, not direct MAVLink calls..." << std::endl;

    const std::string root = sourceRoot();
    ASSERT_FALSE(root.empty());

    const std::vector<std::string> files = {
        "/src/de_pilot/fcb_de_pilot_change_altitude.cpp",
        "/src/de_pilot/fcb_de_pilot_stabilization.cpp",
        "/src/de_pilot/fcb_de_pilot_yaw_control.cpp",
        "/src/de_pilot/fcb_de_pilot_manager.cpp",
        "/src/de_pilot/fcb_de_pilot_tracking.cpp",
        "/src/de_pilot/fcb_de_pilot_change_altitude.hpp",
        "/src/de_pilot/fcb_de_pilot_stabilization.hpp",
        "/src/de_pilot/fcb_de_pilot_yaw_control.hpp",
        "/src/de_pilot/fcb_de_pilot_manager.hpp",
        "/src/de_pilot/fcb_de_pilot_tracking.hpp"
    };
    const std::vector<std::string> demand_files = {
        "/src/de_pilot/fcb_de_pilot_change_altitude.cpp",
        "/src/de_pilot/fcb_de_pilot_stabilization.cpp",
        "/src/de_pilot/fcb_de_pilot_yaw_control.cpp",
        "/src/de_pilot/fcb_de_pilot_manager.cpp"
    };
    const std::vector<std::string> forbidden = {
        "mavlinksdk::CMavlinkCommand",
        "mavlinksdk::CVehicle",
        "#include <mavlink_command.h>",
        "#include <mavlink_sdk.h>",
        "#include <vehicle.h>",
        "altHoldStickConfig",
        "sendRCChannels",
        "releaseRCChannels",
        "doArmDisarm",
        "doSetMode",
        "setYawCondition",
        "getMsgAttitude",
        "getMsgGlobalPositionInt",
        "depilotReadHoldHealth",
        "fcb_de_pilot_hold_health.hpp",
        "fcb_de_pilot_altitude_source.hpp"
    };

    for (const std::string &relative_path : files)
    {
        std::string contents;
        ASSERT_TRUE(readTextFile(root + relative_path, contents));
        for (const std::string &token : forbidden)
        {
            if (contents.find(token) != std::string::npos)
            {
                std::cerr << "forbidden token " << token
                          << " in " << relative_path << std::endl;
                return false;
            }
        }
    }

    // Tracking owns no direct flight-controller demand at this boundary;
    // the operations that send demands must do it through the adapter.
    for (const std::string &relative_path : demand_files)
    {
        std::string contents;
        ASSERT_TRUE(readTextFile(root + relative_path, contents));
        ASSERT_TRUE(contents.find("fcPilotAdapter()") != std::string::npos);
    }

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    bool all_passed = true;
    all_passed &= test_neutral_demand_matches_mv0042_pwm();
    all_passed &= test_combined_lean_matches_mv0042_pwm();
    all_passed &= test_saturation_and_reversal_match_mv0042_pwm();
    all_passed &= test_feedback_validity_and_sample_time();
    all_passed &= test_adapter_injection_with_test_adapter();
    all_passed &= test_common_operations_have_no_direct_ardupilot_calls();

    if (all_passed)
    {
        std::cout << "All DE-Pilot flight-controller adapter tests passed!" << std::endl;
        return 0;
    }

    std::cout << "Some DE-Pilot flight-controller adapter tests failed!" << std::endl;
    return 1;
}
