/**
 * @file test_betaflight_altitude.cpp
 * @brief Betaflight climb-rate-to-throttle loop tests (MV-0076): climb,
 *  hold, descent, measured irregular dt, throttle limits, integral
 *  recovery, invalid-feedback freeze, reset wiring and the separation
 *  from the ArduPilot ALT_HOLD conversion.
 */

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "../betaflight/fcb_betaflight_altitude.hpp"

using de::fcb::betaflight::BetaflightAltitudeFeedback;
using de::fcb::betaflight::BetaflightAltitudeLoopConfig;
using de::fcb::betaflight::BetaflightControlConfig;
using de::fcb::betaflight::CBetaflightAltitudeLoop;
using de::fcb::depilot::FCAdapterScalarFeedback;

#ifndef DE_TEST_SOURCE_ROOT
#define DE_TEST_SOURCE_ROOT "../.."
#endif

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond, msg)                                            \
    do                                                              \
    {                                                               \
        ++g_checks;                                                 \
        if (!(cond))                                                \
        {                                                           \
            ++g_failures;                                           \
            std::cout << "FAIL: " << msg << "  [" #cond "]"         \
                      << std::endl;                                 \
        }                                                           \
        else                                                        \
        {                                                           \
            std::cout << "ok:   " << msg << std::endl;              \
        }                                                           \
    } while (0)

static bool nearValue(const double actual, const double expected, const double tolerance)
{
    return std::fabs(actual - expected) <= tolerance;
}

static FCAdapterScalarFeedback scalarFeedback(const double value,
                                               const uint64_t sample_time_us,
                                               const bool valid = true)
{
    FCAdapterScalarFeedback scalar;
    scalar.value = value;
    scalar.valid = valid;
    scalar.sample_time_us = sample_time_us;
    return scalar;
}

static BetaflightAltitudeFeedback verticalFeedback(
    const double altitude_m,
    const double vertical_speed_ms,
    const uint64_t sample_time_us,
    const bool valid = true)
{
    BetaflightAltitudeFeedback feedback;
    feedback.altitude_m = scalarFeedback(altitude_m, sample_time_us, valid);
    feedback.vertical_speed_ms = scalarFeedback(vertical_speed_ms, sample_time_us, valid);
    return feedback;
}

static de::fcb::betaflight::BetaflightChannelScale throttleScale()
{
    de::fcb::betaflight::BetaflightChannelScale scale;
    scale.min_us = 1000;
    scale.trim_us = 1500;
    scale.max_us = 2000;
    scale.deadband_us = 0;
    scale.reversed = false;
    return scale;
}

static BetaflightAltitudeLoopConfig loopConfig()
{
    return BetaflightAltitudeLoopConfig();
}

static void testClimbHoldDescentAndNoFixedHover()
{
    const BetaflightAltitudeLoopConfig config = loopConfig();
    const de::fcb::betaflight::BetaflightChannelScale scale = throttleScale();

    CBetaflightAltitudeLoop climb_loop;
    uint16_t output = climb_loop.update(config, scale, 1.0,
        verticalFeedback(10.0, 0.0, 1000000), 1000000);
    CHECK(output > 1500, "a positive climb demand raises throttle above the neutral seed");
    CHECK(climb_loop.feedbackValid(), "valid vertical feedback activates the climb loop");

    CBetaflightAltitudeLoop descent_loop;
    output = descent_loop.update(config, scale, -1.0,
        verticalFeedback(10.0, 0.0, 1000000), 1000000);
    CHECK(output < 1500, "a descent demand lowers throttle below the neutral seed");

    CBetaflightAltitudeLoop hold_loop;
    output = hold_loop.update(config, scale, 0.0,
        verticalFeedback(10.0, 0.5, 1000000), 1000000);
    CHECK(output < 1500, "a positive measured climb during hold lowers throttle");

    CBetaflightAltitudeLoop adapting_loop;
    output = adapting_loop.update(config, scale, 0.0,
        verticalFeedback(10.0, -0.5, 1000000), 1000000);
    CHECK(output > 1500, "a measured descent during hold raises throttle");
    const uint16_t adapted_output = adapting_loop.update(config, scale, 0.0,
        verticalFeedback(10.0, 0.0, 1100000), 1100000);
    CHECK(adapted_output > 1500,
          "the learned integral keeps throttle away from the seed after the descent stops");
    CHECK(adapted_output != 1500,
          "the loop does not treat 1500 us as a fixed hover PWM");
}

static void testIrregularMeasuredPeriods()
{
    BetaflightAltitudeLoopConfig config = loopConfig();
    const de::fcb::betaflight::BetaflightChannelScale scale = throttleScale();
    CBetaflightAltitudeLoop loop;
    const BetaflightAltitudeFeedback feedback =
        verticalFeedback(10.0, 0.0, 1000000);

    loop.update(config, scale, 1.0, feedback, 1000000);
    CHECK(nearValue(loop.lastDtSeconds(), 0.1, 0.0001),
          "the first valid update uses the nominal measured period");
    CHECK(nearValue(loop.integralUs(), 6.0, 0.001),
          "the nominal period integrates the initial climb error");

    loop.update(config, scale, 1.0, feedback, 1050000);
    CHECK(nearValue(loop.lastDtSeconds(), 0.05, 0.0001),
          "a short irregular update period is measured");
    CHECK(nearValue(loop.integralUs(), 9.0, 0.001),
          "the short period integrates half the nominal error time");

    loop.update(config, scale, 1.0, feedback, 1250000);
    CHECK(nearValue(loop.lastDtSeconds(), 0.2, 0.0001),
          "a long irregular update period is measured");
    CHECK(nearValue(loop.integralUs(), 21.0, 0.001),
          "the long period integrates proportionally more error time");

    loop.update(config, scale, 1.0, feedback, 3250000);
    CHECK(nearValue(loop.lastDtSeconds(), 1.0, 0.0001),
          "a stalled update period is capped at the configured maximum");
    CHECK(nearValue(loop.integralUs(), 81.0, 0.001),
          "the capped period prevents a larger integral kick");
}

static void testThrottleLimitsAndReversedChannel()
{
    BetaflightAltitudeLoopConfig config = loopConfig();
    config.correction_limit_us = 120.0;
    de::fcb::betaflight::BetaflightChannelScale scale = throttleScale();

    CBetaflightAltitudeLoop climb_loop;
    uint16_t output = climb_loop.update(config, scale, 10.0,
        verticalFeedback(10.0, 0.0, 1000000), 1000000);
    CHECK(output == 1620, "a large climb demand is limited by the positive correction limit");

    CBetaflightAltitudeLoop descent_loop;
    output = descent_loop.update(config, scale, -10.0,
        verticalFeedback(10.0, 0.0, 1000000), 1000000);
    CHECK(output == 1380, "a large descent demand is limited by the negative correction limit");

    scale.trim_us = 1900;
    config.correction_limit_us = 400.0;
    CBetaflightAltitudeLoop channel_limit_loop;
    output = channel_limit_loop.update(config, scale, 10.0,
        verticalFeedback(10.0, 0.0, 1000000), 1000000);
    CHECK(output == 2000, "the absolute throttle output is clamped at the channel maximum");

    scale = throttleScale();
    scale.reversed = true;
    CHECK(de::fcb::betaflight::betaflightThrottleOutputUs(scale, 1000.0) == 2000,
          "logical low throttle maps to high input on a reversed channel");
    CHECK(de::fcb::betaflight::betaflightThrottleOutputUs(scale, 2000.0) == 1000,
          "logical high throttle maps to low input on a reversed channel");
    CHECK(de::fcb::betaflight::betaflightThrottleOutputUs(scale, 1500.0) == 1500,
          "the center of a symmetric reversed channel stays centered");
}

static void testIntegralRecovery()
{
    BetaflightAltitudeLoopConfig config = loopConfig();
    config.correction_limit_us = 120.0;
    const de::fcb::betaflight::BetaflightChannelScale scale = throttleScale();
    CBetaflightAltitudeLoop loop;
    BetaflightAltitudeFeedback feedback =
        verticalFeedback(10.0, 0.0, 1000000);

    uint64_t now_us = 1000000;
    uint16_t output = 0;
    for (int index = 0; index < 30; ++index)
    {
        output = loop.update(config, scale, 0.5, feedback, now_us);
        feedback.altitude_m.sample_time_us = now_us;
        feedback.vertical_speed_ms.sample_time_us = now_us;
        now_us += 100000;
    }
    CHECK(output > 1610 && output <= 1620,
          "a sustained climb error reaches the positive throttle limit region");
    CHECK(loop.integralUs() > 0.0, "the integral grows before the saturated direction is blocked");

    const double integral_before_recovery = loop.integralUs();
    feedback.vertical_speed_ms.value = 1.0;
    const uint16_t recovered_output =
        loop.update(config, scale, 0.5, feedback, now_us);
    CHECK(recovered_output < output,
          "an opposite climb-rate error moves throttle away from the limit");
    CHECK(loop.integralUs() < integral_before_recovery,
          "the integral unwinds after saturation instead of staying latched");
}

static void testInvalidFeedbackFreezeAndRecovery()
{
    const BetaflightAltitudeLoopConfig config = loopConfig();
    const de::fcb::betaflight::BetaflightChannelScale scale = throttleScale();

    CBetaflightAltitudeLoop initial_loop;
    uint16_t output = initial_loop.update(config, scale, 1.0,
        verticalFeedback(0.0, 0.0, 0, false), 1000000);
    CHECK(output == 1500, "initial invalid feedback emits only the neutral receiver seed");
    CHECK(!initial_loop.feedbackValid(), "initial invalid feedback does not activate the loop");

    CBetaflightAltitudeLoop loop;
    const uint16_t active_output = loop.update(config, scale, 1.0,
        verticalFeedback(10.0, 0.0, 1000000), 1000000);
    CHECK(active_output > 1500, "valid feedback establishes an active throttle output");
    const double active_integral = loop.integralUs();

    output = loop.update(config, scale, 1.0,
        verticalFeedback(0.0, 0.0, 0, false), 1100000);
    CHECK(output == active_output, "invalid vertical feedback freezes the last throttle output");
    CHECK(!loop.feedbackValid(), "invalid vertical feedback is reported invalid");
    CHECK(nearValue(loop.integralUs(), active_integral, 0.0001),
          "invalid vertical feedback does not change the integral");

    output = loop.update(config, scale, 1.0,
        verticalFeedback(0.0, 0.0, 0, false), 6100000);
    CHECK(output == active_output, "a long invalid-feedback outage keeps the same frozen throttle");

    loop.update(config, scale, 1.0,
        verticalFeedback(10.0, 0.0, 6200000), 6200000);
    CHECK(nearValue(loop.lastDtSeconds(), 0.1, 0.0001),
          "feedback recovery uses the nominal period rather than integrating the outage");
}

static void testAltitudeDerivativeFallback()
{
    const BetaflightAltitudeLoopConfig config = loopConfig();
    const de::fcb::betaflight::BetaflightChannelScale scale = throttleScale();
    CBetaflightAltitudeLoop loop;

    BetaflightAltitudeFeedback feedback;
    feedback.altitude_m = scalarFeedback(10.0, 1000000, true);
    feedback.vertical_speed_ms = scalarFeedback(0.0, 0, false);
    uint16_t output = loop.update(config, scale, 2.0, feedback, 1000000);
    CHECK(output == 1500, "one height sample alone cannot start the vertical loop");

    feedback.altitude_m = scalarFeedback(10.5, 1200000, true);
    output = loop.update(config, scale, 2.0, feedback, 1200000);
    CHECK(loop.feedbackValid(), "two validated height samples supply a fallback vertical speed");
    CHECK(output < 1500, "a derived climb faster than the demand lowers throttle");
}

static void testLoopReset()
{
    const BetaflightAltitudeLoopConfig config = loopConfig();
    const de::fcb::betaflight::BetaflightChannelScale scale = throttleScale();
    CBetaflightAltitudeLoop loop;

    const uint16_t active_output = loop.update(config, scale, 1.0,
        verticalFeedback(10.0, 0.0, 1000000), 1000000);
    CHECK(active_output > 1500, "reset check starts with active loop state");
    loop.reset();
    CHECK(loop.integralUs() == 0.0, "reset clears the integral");
    CHECK(loop.throttleUs() == 0, "reset clears the last throttle state");
    CHECK(!loop.feedbackValid(), "reset clears the feedback state");

    const uint16_t restarted_output = loop.update(config, scale, 1.0,
        verticalFeedback(10.0, 0.0, 1200000), 1200000);
    CHECK(restarted_output == active_output,
          "a reset loop restarts from the neutral seed without stale integral");
}


static void testSoftResetKeepsHoverIntegral()
{
    const BetaflightAltitudeLoopConfig config = loopConfig();
    const de::fcb::betaflight::BetaflightChannelScale scale = throttleScale();
    CBetaflightAltitudeLoop loop;

    uint64_t now_us = 1000000;
    for (int step = 0; step < 20; ++step)
    {
        loop.update(config, scale, 0.5,
            verticalFeedback(10.0, 0.0, now_us), now_us);
        now_us += 100000;
    }
    const double learned_integral = loop.integralUs();
    const uint16_t active_output = loop.throttleUs();
    CHECK(learned_integral > 10.0, "soft-reset check starts with a learned hover integral");

    loop.softReset();
    CHECK(loop.integralUs() == learned_integral,
          "soft reset keeps the learned hover integral");
    CHECK(loop.throttleUs() == active_output,
          "soft reset does not snap the throttle back to the neutral seed");

    const uint16_t continued_output = loop.update(config, scale, 0.0,
        verticalFeedback(10.0, 0.0, now_us), now_us);
    CHECK(continued_output > 1500,
          "the next demand after a soft reset still carries the hover integral");
    CHECK(continued_output < active_output,
          "a zero-climb demand after a soft reset lowers the climb output");

    loop.reset();
    CHECK(loop.integralUs() == 0.0, "hard reset still clears the hover integral");
}

static void testConfigParser()
{
    nlohmann::json root;
    root["betaflight_control"] = {
        {"altitude_loop", {
            {"pid_p", 120.0},
            {"pid_i", 70.0},
            {"pid_d", 2.0},
            {"integral_limit_us", 150.0},
            {"correction_limit_us", 300.0},
            {"nominal_dt_s", 0.05},
            {"max_dt_s", 0.8},
            {"max_derived_vertical_speed_ms", 8.0}
        }}
    };

    BetaflightAltitudeLoopConfig parsed =
        de::fcb::betaflight::betaflightAltitudeLoopConfigFromJson(root);
    CHECK(parsed.valid, "altitude loop config parser accepts a valid block");
    CHECK(nearValue(parsed.pid_p, 120.0, 0.001), "altitude pid_p parses");
    CHECK(nearValue(parsed.nominal_dt_s, 0.05, 0.001), "altitude nominal dt parses");

    root["betaflight_control"]["altitude_loop"]["pid_p"] = "100";
    parsed = de::fcb::betaflight::betaflightAltitudeLoopConfigFromJson(root);
    CHECK(!parsed.valid, "altitude loop config rejects a string gain");

    root["betaflight_control"]["altitude_loop"]["pid_p"] = 100.0;
    root["betaflight_control"]["altitude_loop"]["pid_i"] = 0.0;
    parsed = de::fcb::betaflight::betaflightAltitudeLoopConfigFromJson(root);
    CHECK(!parsed.valid, "altitude loop config rejects a zero integral gain");

    root["betaflight_control"]["altitude_loop"]["pid_i"] = 60.0;
    root["betaflight_control"]["altitude_loop"]["max_dt_s"] = 0.01;
    parsed = de::fcb::betaflight::betaflightAltitudeLoopConfigFromJson(root);
    CHECK(!parsed.valid, "altitude loop config rejects max dt below nominal dt");

    const nlohmann::json empty_root;
    parsed = de::fcb::betaflight::betaflightAltitudeLoopConfigFromJson(empty_root);
    CHECK(parsed.valid, "a missing altitude loop block keeps the validated defaults");
}

static BetaflightControlConfig controlConfig()
{
    BetaflightControlConfig config;
    config.enabled = true;
    config.arm_aux.channel = 5;
    config.arm_aux.enabled = true;
    config.angle_aux.channel = 6;
    config.angle_aux.enabled = true;
    config.valid = de::fcb::betaflight::validateBetaflightControlConfig(
        config, &config.invalid_reason);
    return config;
}

static void testFrameThrottleReplacement()
{
    const BetaflightControlConfig config = controlConfig();
    de::fcb::betaflight::BetaflightControlReadback readback;
    readback.link_connected = true;
    readback.angle_mode = true;
    readback.armed = true;
    readback.arming_disable_valid = true;
    readback.arming_disable_flags = 0;

    std::vector<uint16_t> channels;
    CHECK(de::fcb::betaflight::buildBetaflightControlFrame(
              config, de::fcb::depilot::neutralFCAttitudeDemand(),
              true, true, readback, channels),
          "a base control frame builds for throttle replacement");
    CHECK(channels.size() >= 3 && channels[2] == 1500,
          "the base frame keeps the neutral throttle seed");
    CHECK(de::fcb::betaflight::betaflightSetFrameThrottle(config, 1620, channels),
          "the altitude throttle replacement applies to the configured channel");
    CHECK(channels[2] == 1620, "the control frame carries the altitude-loop throttle output");
    CHECK(channels[0] == 1500 && channels[1] == 1500,
          "throttle replacement does not change roll or pitch");

    const std::vector<uint16_t> original_channels = channels;
    BetaflightControlConfig bad_config = config;
    bad_config.throttle_channel = 18;
    CHECK(!de::fcb::betaflight::betaflightSetFrameThrottle(
              bad_config, 1620, channels),
          "throttle replacement rejects a channel outside the frame");
    CHECK(channels == original_channels,
          "a rejected throttle replacement leaves the frame unchanged");
}

static std::string readTextFile(const std::string &relative_path)
{
    const std::string path = std::string(DE_TEST_SOURCE_ROOT) + "/" + relative_path;
    std::ifstream input(path);
    std::ostringstream contents;
    contents << input.rdbuf();
    return contents.str();
}

static void testProductionWiringAndFamilySeparation()
{
    const std::string adapter =
        readTextFile("src/de_pilot/fcb_de_pilot_bf_adapter.cpp");
    const std::string altitude =
        readTextFile("src/betaflight/fcb_betaflight_altitude.cpp") +
        readTextFile("src/betaflight/fcb_betaflight_altitude.hpp");
    const std::string ardupilot_adapter =
        readTextFile("src/de_pilot/fcb_de_pilot_ap_adapter.cpp");

    CHECK(!adapter.empty() && !altitude.empty() && !ardupilot_adapter.empty(),
          "production adapter sources are readable");
    CHECK(adapter.find("m_altitude_loop.update") != std::string::npos,
          "the Betaflight adapter updates the altitude loop for attitude demands");
    CHECK(adapter.find("betaflightSetFrameThrottle") != std::string::npos,
          "the Betaflight adapter writes the loop throttle into the MSP frame");
    CHECK(adapter.find("if (!armed)") != std::string::npos &&
          adapter.find("releaseAttitudeControl") != std::string::npos &&
          adapter.find("controlBlocked()") != std::string::npos &&
          adapter.find("resetVerticalLoop") != std::string::npos,
          "the adapter resets loop state on disarm, release, pilot takeover and explicit reset");
    CHECK(adapter.find("m_altitude_loop.softReset()") != std::string::npos &&
          adapter.find("m_altitude_loop.reset()") != std::string::npos,
          "a new operation keeps the hover integral while safety paths hard-reset");

    CHECK(ardupilot_adapter.find("fcb_betaflight_altitude") == std::string::npos &&
          ardupilot_adapter.find("CBetaflightAltitudeLoop") == std::string::npos,
          "the ArduPilot ALT_HOLD adapter does not use the Betaflight throttle loop");
    CHECK(ardupilot_adapter.find("ardupilotAttitudeDemandPwm") != std::string::npos,
          "the ArduPilot adapter keeps its separate ALT_HOLD conversion");

    const char *forbidden[] = {
        "ALT_HOLD",
        "GLOBAL_POSITION_INT",
        "GPS",
        "0x3013",
        "truth",
        "de_sim"
    };
    for (const char *token : forbidden)
    {
        CHECK(altitude.find(token) == std::string::npos,
              std::string("Betaflight altitude loop has no forbidden dependency token ") + token);
    }
}

int main()
{
    testClimbHoldDescentAndNoFixedHover();
    testIrregularMeasuredPeriods();
    testThrottleLimitsAndReversedChannel();
    testIntegralRecovery();
    testInvalidFeedbackFreezeAndRecovery();
    testAltitudeDerivativeFallback();
    testLoopReset();
    testSoftResetKeepsHoverIntegral();
    testConfigParser();
    testFrameThrottleReplacement();
    testProductionWiringAndFamilySeparation();

    std::cout << "checks: " << g_checks << ", failures: " << g_failures << std::endl;
    return g_failures == 0 ? 0 : 1;
}
