/**
 * @file test_betaflight_control.cpp
 * @brief stock MSP ANGLE control conversion, readback and safety-session
 *  tests for the Betaflight DE-Pilot adapter (MV-0075).
 */

#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "../betaflight/fcb_betaflight_control.hpp"

using de::fcb::betaflight::BetaflightControlConfig;
using de::fcb::betaflight::BetaflightControlReadback;
using de::fcb::betaflight::CBetaflightControlSession;
using de::fcb::depilot::FCAttitudeDemand;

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

static double clampUnit(const double value)
{
    return std::min(1.0, std::max(-1.0, value));
}

static double stockNormalizedInput(
    const uint16_t raw_us,
    const de::fcb::betaflight::BetaflightChannelScale &scale)
{
    // Model the stock path in rx.c and rc.c: rxrange first maps the raw
    // input onto 1000..2000 us, rc.c subtracts midrc and then applies the
    // deadband rescale. The test assumes midrc matches the scaled trim,
    // which is the configuration contract documented for this adapter.
    const double span = static_cast<double>(scale.max_us) - scale.min_us;
    const double scaled_raw = 1000.0 +
        (static_cast<double>(raw_us) - scale.min_us) * 1000.0 / span;
    const double scaled_trim = 1000.0 +
        (static_cast<double>(scale.trim_us) - scale.min_us) * 1000.0 / span;
    const double rc_data = (scaled_raw - 1500.0) / 500.0;
    const double midrc = (scaled_trim - 1500.0) / 500.0;
    const double rc = clampUnit(rc_data - midrc);
    const double deadband = static_cast<double>(scale.deadband_us) / 500.0;
    if (std::fabs(rc) < deadband) return 0.0;
    const double magnitude = (std::fabs(rc) - deadband) / (1.0 - deadband);
    return std::copysign(magnitude, rc);
}

static BetaflightControlConfig testConfig()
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

static BetaflightControlReadback activeReadback()
{
    BetaflightControlReadback readback;
    readback.link_connected = true;
    readback.angle_mode = true;
    readback.armed = true;
    readback.arming_disable_valid = true;
    readback.arming_disable_flags = 0;
    return readback;
}

static bool buildFrame(const BetaflightControlConfig &config,
                       const FCAttitudeDemand &demand,
                       const BetaflightControlReadback &readback,
                       std::vector<uint16_t> &channels)
{
    return de::fcb::betaflight::buildBetaflightControlFrame(
        config, demand, true, true, readback, channels);
}

static void testDefaultConversion()
{
    const BetaflightControlConfig config = testConfig();
    CHECK(config.valid, "default control configuration is valid");

    FCAttitudeDemand demand;
    demand.roll_angle_deg = 30.0;
    demand.pitch_angle_deg = -15.0;
    demand.yaw_rate_degs = 67.0;

    std::vector<uint16_t> channels;
    CHECK(buildFrame(config, demand, activeReadback(), channels),
          "default control frame builds");
    CHECK(channels.size() == 16, "default frame has 16 channels");
    if (channels.size() >= 6)
    {
        CHECK(channels[0] == 1846, "roll +30 deg inverts the nonlinear default ACTUAL rates");
        CHECK(channels[1] == 1263, "pitch -15 deg inverts the nonlinear default ACTUAL rates");
        CHECK(channels[2] == 1500, "armed throttle passes the configured center value");
        CHECK(channels[3] == 1640, "clockwise yaw inverts rates and maps to the stock positive-PWM direction");
        CHECK(channels[4] == 2000, "arm AUX is high in input-frame position 5");
        CHECK(channels[5] == 2000, "ANGLE AUX is high in input-frame position 6");
    }
}

static void testDisarmedAndRefusedArmFrame()
{
    const BetaflightControlConfig config = testConfig();
    FCAttitudeDemand demand;
    demand.roll_angle_deg = 30.0;
    demand.pitch_angle_deg = 20.0;
    demand.yaw_rate_degs = 90.0;
    demand.climb_rate_ms = 1.0;

    BetaflightControlReadback readback;
    readback.link_connected = true;
    readback.angle_mode = true;
    readback.armed = false;
    readback.arming_disable_valid = true;
    readback.arming_disable_flags = 1U << 7; // stock THROTTLE arm refusal

    std::vector<uint16_t> channels;
    CHECK(buildFrame(config, demand, readback, channels),
          "refused-arm frame builds");
    if (channels.size() >= 6)
    {
        CHECK(channels[0] == 1500, "roll stays neutral before armed readback");
        CHECK(channels[1] == 1500, "pitch stays neutral before armed readback");
        CHECK(channels[2] == 1000, "throttle stays low while disarmed");
        CHECK(channels[3] == 1500, "yaw stays neutral before armed readback");
        CHECK(channels[4] == 2000, "the arm AUX request is still the normal stock arm path");
    }

    readback.armed = true;
    readback.angle_mode = false;
    CHECK(buildFrame(config, demand, readback, channels),
          "armed ACRO readback frame builds");
    CHECK(channels[2] == 1000, "throttle stays low before ANGLE readback even when armed");
}

static void testMapTrimDirectionLimitsAndAux()
{
    BetaflightControlConfig config = testConfig();
    config.roll_channel = 4;
    config.pitch_channel = 1;
    config.throttle_channel = 3;
    config.yaw_channel = 2;
    config.arm_aux.channel = 8;
    config.arm_aux.low_us = 1100;
    config.arm_aux.high_us = 1900;
    config.angle_aux.channel = 7;
    config.angle_aux.low_us = 1050;
    config.angle_aux.high_us = 1950;

    config.roll.min_us = 1100;
    config.roll.trim_us = 1520;
    config.roll.max_us = 1900;
    config.roll.reversed = true;
    config.pitch.min_us = 1200;
    config.pitch.trim_us = 1480;
    config.pitch.max_us = 1980;
    config.throttle.trim_us = 1600;
    config.valid = de::fcb::betaflight::validateBetaflightControlConfig(
        config, &config.invalid_reason);
    CHECK(config.valid, "custom map and AUX configuration is valid");

    FCAttitudeDemand demand;
    demand.roll_angle_deg = 60.0;
    demand.pitch_angle_deg = 30.0;
    demand.yaw_rate_degs = -67.0;

    std::vector<uint16_t> channels;
    CHECK(buildFrame(config, demand, activeReadback(), channels),
          "custom control frame builds");
    if (channels.size() >= 8)
    {
        CHECK(channels[3] == 1120, "reversed full roll uses the stock rxrange span");
        CHECK(channels[0] == 1750, "pitch uses the rate inverse, configured trim and rxrange span");
        CHECK(channels[2] == 1600, "throttle uses the configured trim while armed");
        CHECK(channels[1] == 1360, "counter-clockwise yaw uses the opposite rate-inverse deflection");
        CHECK(channels[7] == 1900, "custom arm AUX position and high value are used");
        CHECK(channels[6] == 1950, "custom ANGLE AUX position and high value are used");

        const double roll_input = de::fcb::betaflight::betaflightAngleInput(
            config.rates, 0, demand.roll_angle_deg, config.angle_limit_deg);
        const double pitch_input = de::fcb::betaflight::betaflightAngleInput(
            config.rates, 1, demand.pitch_angle_deg, config.angle_limit_deg);
        CHECK(nearValue(stockNormalizedInput(channels[3], config.roll),
                        -roll_input, 0.01),
              "roll pulse round-trips through the stock rxrange normalization");
        CHECK(nearValue(stockNormalizedInput(channels[0], config.pitch),
                        pitch_input, 0.01),
              "pitch pulse round-trips through the stock rxrange normalization");
    }

    BetaflightControlConfig limited = config;
    limited.roll.reversed = false;
    limited.roll.max_us = 1700;
    limited.valid = de::fcb::betaflight::validateBetaflightControlConfig(
        limited, &limited.invalid_reason);
    CHECK(buildFrame(limited, demand, activeReadback(), channels),
          "limited control frame builds");
    if (channels.size() >= 4)
    {
        CHECK(channels[3] == 1700, "roll output is clamped at the configured limit");
    }
}

static void testDeadbandInverse()
{
    de::fcb::betaflight::BetaflightChannelScale scale;
    scale.deadband_us = 10;

    CHECK(de::fcb::betaflight::betaflightChannelUs(scale, 0.0) == 1500,
          "zero control input stays at trim with a deadband");
    CHECK(de::fcb::betaflight::betaflightChannelUs(scale, 0.01) == 1515,
          "a small non-zero input inverts the stock deadband rescale");
    CHECK(de::fcb::betaflight::betaflightChannelUs(scale, -0.01) == 1485,
          "the deadband inverse is symmetric");
    const uint16_t pulse = de::fcb::betaflight::betaflightChannelUs(scale, 0.01);
    CHECK(nearValue(stockNormalizedInput(pulse, scale), 0.01, 0.005),
          "the deadband pulse round-trips through the stock normalization");
}

static void testRateCurveInverse()
{
    BetaflightControlConfig config = testConfig();
    config.rates.axis[0].expo = 50.0;

    const double input = de::fcb::betaflight::betaflightAngleInput(
        config.rates, 0, 30.0, config.angle_limit_deg);
    CHECK(input > 0.5, "positive expo needs more than half stick for half angle");

    const double rate = de::fcb::betaflight::betaflightApplyRates(
        config.rates, 0, input);
    const double maximum_rate = de::fcb::betaflight::betaflightMaxRate(
        config.rates, 0);
    const double reconstructed_angle = config.angle_limit_deg * rate / maximum_rate;
    CHECK(nearValue(reconstructed_angle, 30.0, 0.01),
          "rate inverse reconstructs the requested ANGLE demand");

    const double unlimited_yaw_input =
        de::fcb::betaflight::betaflightYawPwmDeflection(config.rates, 500.0);
    config.rates.axis[2].rate_limit_degs = 100.0;
    const double yaw_input = de::fcb::betaflight::betaflightYawPwmDeflection(
        config.rates, 500.0);
    CHECK(nearValue(yaw_input, 0.354061, 0.0001),
          "the configured yaw rate limit gives the bounded rate-inverse input");
    CHECK(yaw_input < unlimited_yaw_input,
          "the configured yaw rate limit reduces the stick demand");
}

static void testConfigParser()
{
    nlohmann::json root;
    root["betaflight_control"] = {
        {"enabled", true},
        {"channel_count", 16},
        {"input_map", {{"roll", 1}, {"pitch", 2}, {"throttle", 3}, {"yaw", 4}}},
        {"aux", {
            {"arm", {{"channel", 5}, {"low_us", 1000}, {"high_us", 2000}, {"enabled", true}}},
            {"angle", {{"channel", 6}, {"low_us", 1000}, {"high_us", 2000}, {"enabled", true}}}
        }},
        {"rates", {{"type", "ACTUAL"}}}
    };
    BetaflightControlConfig parsed =
        de::fcb::betaflight::betaflightControlConfigFromJson(root);
    CHECK(parsed.enabled && parsed.valid,
          "config parser accepts an enabled stock-shaped control block");
    CHECK(parsed.rates.type == de::fcb::betaflight::BetaflightRatesType::ACTUAL,
          "rates type case is converted and accepted");

    root["betaflight_control"]["input_map"]["pitch"] = 1;
    parsed = de::fcb::betaflight::betaflightControlConfigFromJson(root);
    CHECK(!parsed.valid, "config parser rejects duplicate control channel indexes");

    root["betaflight_control"]["input_map"]["pitch"] = 2;
    root["betaflight_control"]["rates"]["type"] = "not-a-rate-type";
    parsed = de::fcb::betaflight::betaflightControlConfigFromJson(root);
    CHECK(!parsed.valid, "config parser rejects an unknown rates type");

    root["betaflight_control"]["rates"]["type"] = "actual";
    root["betaflight_control"]["input_map"]["pitch"] = "2";
    parsed = de::fcb::betaflight::betaflightControlConfigFromJson(root);
    CHECK(!parsed.valid, "config parser rejects a numeric field with the wrong JSON type");

    root["betaflight_control"]["input_map"]["pitch"] = 2.5;
    parsed = de::fcb::betaflight::betaflightControlConfigFromJson(root);
    CHECK(!parsed.valid, "config parser rejects a fractional channel index");

    root["betaflight_control"]["input_map"]["pitch"] = 2;
    root["betaflight_control"]["rates"]["roll"]["rate"] = 0;
    parsed = de::fcb::betaflight::betaflightControlConfigFromJson(root);
    CHECK(parsed.valid, "config parser accepts the stock zero super-rate");

    root["betaflight_control"]["rates"]["roll"]["rate_limit_degs"] = 1999;
    parsed = de::fcb::betaflight::betaflightControlConfigFromJson(root);
    CHECK(!parsed.valid, "config parser rejects a rate limit outside the stock range");

    root["betaflight_control"]["rates"]["roll"]["rate_limit_degs"] = 1998;
    root["betaflight_control"]["rates"]["roll"]["rate"] = 67.5;
    parsed = de::fcb::betaflight::betaflightControlConfigFromJson(root);
    CHECK(!parsed.valid, "config parser rejects a fractional stock rate setting");

    root["betaflight_control"]["rates"]["roll"]["rate"] = 67;
    root["betaflight_control"]["angle_limit_deg"] = 85;
    parsed = de::fcb::betaflight::betaflightControlConfigFromJson(root);
    CHECK(!parsed.valid, "config parser rejects an angle limit outside the stock range");
}

struct WriteCapture
{
    std::vector<std::vector<uint16_t>> frames;
    bool fail_writes = false;

    CBetaflightControlSession::FrameWriter writer()
    {
        return [this](const std::vector<uint16_t> &channels) {
            if (fail_writes) return false;
            frames.push_back(channels);
            return true;
        };
    }
};

static FCAttitudeDemand smallDemand()
{
    FCAttitudeDemand demand;
    demand.roll_angle_deg = 12.0;
    return demand;
}

static void testDisarmedNeutralReceiverStream()
{
    BetaflightControlConfig config = testConfig();
    config.shared_receiver = false;
    CBetaflightControlSession session;
    WriteCapture capture;

    BetaflightControlReadback readback;
    readback.link_connected = true;
    readback.armed = false;
    readback.angle_mode = false;
    readback.arming_disable_valid = true;
    readback.arming_disable_flags =
        de::fcb::betaflight::BETAFLIGHT_ARMING_DISABLED_RX_FAILSAFE;

    for (int index = 0; index < 3; ++index)
    {
        CHECK(session.sendAttitudeDemand(
                  config, de::fcb::depilot::neutralFCAttitudeDemand(),
                  readback, capture.writer()),
              "the pure receiver stream writes while the first receiver status is unhealthy");
    }
    readback.arming_disable_flags = 0;
    for (int index = 0; index < 3; ++index)
    {
        CHECK(session.sendAttitudeDemand(
                  config, de::fcb::depilot::neutralFCAttitudeDemand(),
                  readback, capture.writer()),
              "the disarmed receiver stream continues after health recovers");
    }

    CHECK(capture.frames.size() == 6,
          "every disarmed scheduler demand writes a fresh receiver frame");
    bool all_neutral = capture.frames.size() == 6;
    for (const std::vector<uint16_t> &frame : capture.frames)
    {
        all_neutral = all_neutral && frame.size() >= 6 &&
            frame[0] == 1500 && frame[1] == 1500 &&
            frame[2] == 1000 && frame[3] == 1500 &&
            frame[4] == 1000;
    }
    CHECK(all_neutral,
          "every disarmed receiver frame has neutral sticks, safe throttle and ARM low");
    CHECK(session.controlActive(),
          "the repeated neutral frames keep the control session active");
}

static void testArmWaitsForHealthyLowFrame()
{
    BetaflightControlConfig config = testConfig();
    config.shared_receiver = false;
    CBetaflightControlSession session;
    WriteCapture capture;

    BetaflightControlReadback readback;
    readback.link_connected = true;
    readback.armed = false;
    readback.angle_mode = true;
    readback.arming_disable_valid = true;
    readback.arming_disable_flags =
        de::fcb::betaflight::BETAFLIGHT_ARMING_DISABLED_RX_FAILSAFE;

    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "the arm request may establish the initial pure receiver stream");
    readback.arming_disable_flags = 0;
    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "the first healthy receiver frame is written");
    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "the later arm transition frame is written");

    CHECK(capture.frames.size() == 3,
          "the receiver recovery and arm transition are separate frames");
    if (capture.frames.size() >= 3)
    {
        CHECK(capture.frames[0][4] == 1000,
              "the first receiver-stream frame never carries ARM high");
        CHECK(capture.frames[1][4] == 1000,
              "the first healthy receiver frame still keeps ARM low");
        CHECK(capture.frames[2][4] == 2000,
              "ARM rises only after the healthy low-arm stream frame");
        CHECK(capture.frames[0][2] == 1000 && capture.frames[1][2] == 1000,
              "the pre-arm stream keeps the safe disarmed throttle");
    }
}

static void testReceiverReappearanceStartsArmLow()
{
    const BetaflightControlConfig config = testConfig();
    CBetaflightControlSession session;
    WriteCapture capture;
    BetaflightControlReadback readback = activeReadback();

    CHECK(session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "control session starts before receiver loss");
    readback.link_connected = false;
    CHECK(!session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "link loss stops the old control session");
    session.releaseAttitudeControl();

    const size_t frames_before_recovery = capture.frames.size();
    readback.link_connected = true;
    readback.armed = false;
    readback.angle_mode = true;
    readback.arming_disable_valid = true;
    readback.arming_disable_flags = 0;
    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "receiver reappearance writes a fresh stream frame");
    CHECK(capture.frames.size() == frames_before_recovery + 1,
          "receiver reappearance writes exactly one fresh frame");
    CHECK(capture.frames.back()[4] == 1000,
          "the reappearing receiver never carries ARM high in its first frame");
    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "the separate later arm transition is written");
    CHECK(capture.frames.back()[4] == 2000,
          "ARM rises only after the reappearance low-arm frame");
}

static void testSessionArmAndAttitudeSequence()
{
    CBetaflightControlSession session;
    WriteCapture capture;
    const BetaflightControlConfig config = testConfig();

    BetaflightControlReadback readback;
    readback.link_connected = false;
    CHECK(!session.setArmed(true, config, readback, capture.writer()),
          "a disconnected arm request is refused");
    CHECK(capture.frames.empty(), "a disconnected arm request writes no frame");
    CHECK(!session.armRequested(), "a failed arm request is not retained for reconnect replay");

    readback.link_connected = true;
    readback.angle_mode = false;
    readback.armed = false;
    CHECK(!session.setArmed(true, config, readback, capture.writer()),
          "control output is refused while MSP status readback is missing");
    CHECK(capture.frames.empty(), "missing MSP status writes no frame");
    readback.arming_disable_valid = true;
    readback.arming_disable_flags = 0;
    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "the first explicit arm request writes one neutral frame");
    CHECK(capture.frames.size() == 1, "exactly one arm frame was written");
    if (!capture.frames.empty())
    {
        CHECK(capture.frames[0][0] == 1500, "arm frame roll is neutral");
        CHECK(capture.frames[0][2] == 1000, "arm frame throttle is low");
        CHECK(capture.frames[0][4] == 1000, "arm AUX stays low before ANGLE readback");
        CHECK(capture.frames[0][5] == 2000, "arm frame ANGLE AUX is high before arming");
    }

    readback.angle_mode = true;
    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "the arm AUX rises after ANGLE readback");
    CHECK(capture.frames.size() == 2, "the ANGLE-confirmed arm request writes one frame");
    CHECK(capture.frames.back()[4] == 2000, "arm frame arm AUX is high after ANGLE readback");

    readback = activeReadback();
    CHECK(session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "a fresh attitude demand writes after ANGLE/arm readback");
    CHECK(capture.frames.size() == 3, "the demand is written once, not replayed");
    if (capture.frames.size() >= 3)
    {
        CHECK(capture.frames[2][0] > 1500,
              "attitude output starts only after ANGLE and arm readback");
    }
}

static void testSessionReleaseAndPilotCancellation()
{
    CBetaflightControlSession session;
    WriteCapture capture;
    const BetaflightControlConfig config = testConfig();
    BetaflightControlReadback readback = activeReadback();

    CHECK(session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "control session starts");
    const size_t frames_before_release = capture.frames.size();
    session.releaseAttitudeControl();
    CHECK(capture.frames.size() == frames_before_release,
          "release writes no final stale command");

    CHECK(session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "a new explicit demand after release is fresh operator permission");

    readback.angle_mode = false;
    const size_t frames_before_takeover = capture.frames.size();
    CHECK(!session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "losing confirmed ANGLE readback blocks the control session");
    CHECK(capture.frames.size() == frames_before_takeover,
          "pilot cancellation writes no further control frame");
    CHECK(session.controlBlocked(), "the cancellation latch stays active");
}

static void testArmLossLatchesControl()
{
    const BetaflightControlConfig config = testConfig();
    CBetaflightControlSession session;
    WriteCapture capture;
    BetaflightControlReadback readback;
    readback.link_connected = true;
    readback.arming_disable_valid = true;
    readback.arming_disable_flags = 0;

    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "arm request starts the arm-loss check");
    readback = activeReadback();
    CHECK(session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "armed readback starts attitude output for the arm-loss check");

    readback.armed = false;
    const size_t frames_before_disarm = capture.frames.size();
    CHECK(!session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "losing the armed readback blocks control after adapter-requested arming");
    CHECK(capture.frames.size() == frames_before_disarm,
          "armed-state loss writes no further control frame");
    CHECK(session.controlBlocked(), "armed-state loss latch stays active");
}

static void testSessionLinkAndReceiverLoss()
{
    CBetaflightControlSession session;
    WriteCapture capture;
    const BetaflightControlConfig config = testConfig();
    BetaflightControlReadback readback = activeReadback();

    CHECK(session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "control session starts before link loss");
    readback.link_connected = false;
    const size_t frames_before_loss = capture.frames.size();
    CHECK(!session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "MSP link loss stops control output");
    CHECK(capture.frames.size() == frames_before_loss,
          "link loss writes no frame");

    readback.link_connected = true;
    CHECK(!session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "MSP reconnect does not replay the last demand");
    CHECK(capture.frames.size() == frames_before_loss,
          "MSP reconnect writes no automatic frame");
    CHECK(session.controlBlocked(), "link-loss latch remains until release");

    session.releaseAttitudeControl();
    CHECK(session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "control can restart only through a new explicit demand after release");

    readback.arming_disable_flags =
        de::fcb::betaflight::BETAFLIGHT_ARMING_DISABLED_RX_FAILSAFE;
    const size_t frames_before_rx_loss = capture.frames.size();
    CHECK(!session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "receiver failsafe readback blocks automatic re-arm/control");
    CHECK(capture.frames.size() == frames_before_rx_loss,
          "receiver loss writes no further frame");

    readback.arming_disable_flags = 0;
    CHECK(!session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "receiver reconnect does not clear the safety latch");
}

static void testFailedDisarmDoesNotRestoreArm()
{
    const BetaflightControlConfig config = testConfig();
    CBetaflightControlSession session;
    WriteCapture capture;
    BetaflightControlReadback readback = activeReadback();

    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "initial arm request succeeds for failed-disarm check");
    CHECK(session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "armed session is active for failed-disarm check");
    capture.fail_writes = true;
    const size_t frames_before_failure = capture.frames.size();
    CHECK(!session.setArmed(false, config, readback, capture.writer()),
          "failed disarm write reports failure");
    CHECK(capture.frames.size() == frames_before_failure,
          "failed disarm write adds no frame");
    capture.fail_writes = false;
    CHECK(session.sendAttitudeDemand(config, smallDemand(), readback, capture.writer()),
          "the next frame after a failed disarm is written");
    CHECK(!capture.frames.empty(), "post-disarm frame exists");
    CHECK(capture.frames.back()[4] == 1000,
          "a failed disarm does not restore the arm AUX request");
}

static void testReceiverOwnershipLossPolicy()
{
    const BetaflightControlConfig shared_config = testConfig();
    CBetaflightControlSession shared_session;
    WriteCapture shared_capture;
    BetaflightControlReadback readback = activeReadback();
    readback.arming_disable_flags =
        de::fcb::betaflight::BETAFLIGHT_ARMING_DISABLED_RX_FAILSAFE;

    CHECK(!shared_session.sendAttitudeDemand(
              shared_config, smallDemand(), readback, shared_capture.writer()),
          "shared-receiver control does not start during receiver loss");
    CHECK(shared_capture.frames.empty(),
          "shared-receiver receiver loss writes no initial frame");

    BetaflightControlConfig pure_config = testConfig();
    pure_config.shared_receiver = false;
    CBetaflightControlSession pure_session;
    WriteCapture pure_capture;
    CHECK(pure_session.sendAttitudeDemand(
              pure_config, smallDemand(), readback, pure_capture.writer()),
          "pure RX_MSP control may establish the initial receiver stream");
    CHECK(pure_capture.frames.size() == 1,
          "pure RX_MSP initial stream writes one fresh frame");

    readback.arming_disable_flags = 0;
    CHECK(pure_session.sendAttitudeDemand(
              pure_config, smallDemand(), readback, pure_capture.writer()),
          "pure RX_MSP receiver becomes healthy after recovery");
    readback.arming_disable_flags =
        de::fcb::betaflight::BETAFLIGHT_ARMING_DISABLED_RX_FAILSAFE;
    const size_t frames_before_loss = pure_capture.frames.size();
    CHECK(!pure_session.sendAttitudeDemand(
              pure_config, smallDemand(), readback, pure_capture.writer()),
          "pure RX_MSP loss after a healthy link blocks control");
    CHECK(pure_capture.frames.size() == frames_before_loss,
          "pure RX_MSP loss writes no further frame");
}

static void testSessionRefusedArmDoesNotBecomeArmed()
{
    CBetaflightControlSession session;
    WriteCapture capture;
    const BetaflightControlConfig config = testConfig();

    BetaflightControlReadback readback;
    readback.link_connected = true;
    readback.angle_mode = true;
    readback.armed = false;
    readback.arming_disable_valid = true;
    readback.arming_disable_flags = 1U << 7;

    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "arm request uses the normal AUX path even when the FC refuses it");
    CHECK(session.setArmed(true, config, readback, capture.writer()),
          "the arm AUX can rise only in a later frame after stream health");
    CHECK(capture.frames.size() == 2, "two arm-path frames exist for refused-arm check");
    if (capture.frames.size() >= 2)
    {
        CHECK(capture.frames[0][4] == 1000, "the first refused-arm stream frame keeps ARM low");
        CHECK(capture.frames[1][4] == 2000, "the later refused-arm frame raises only the configured arm AUX");
        CHECK(capture.frames[0][2] == 1000, "refused arm keeps throttle low");
        CHECK(capture.frames[0][0] == 1500, "refused arm does not treat the request as armed readback");
    }
}

static std::string readTextFile(const std::string &relative_path)
{
    const std::string path = std::string(DE_TEST_SOURCE_ROOT) + "/" + relative_path;
    std::ifstream input(path);
    std::ostringstream contents;
    contents << input.rdbuf();
    return contents.str();
}

static void testProductionSourceBoundaries()
{
    const std::string adapter =
        readTextFile("src/de_pilot/fcb_de_pilot_bf_adapter.cpp");
    const std::string control =
        readTextFile("src/betaflight/fcb_betaflight_control.cpp");
    const std::string combined = adapter + "\n" + control;
    CHECK(!adapter.empty() && !control.empty(), "Betaflight control production sources are readable");

    const char *forbidden[] = {
        "sendRCChannels",
        "releaseRCChannels",
        "doArmDisarm",
        "doSetMode",
        "takeOff(",
        "changeAltitude(",
        "setYawCondition",
        "0x3013",
        "RX_UDP"
    };
    for (const char *token : forbidden)
    {
        CHECK(combined.find(token) == std::string::npos,
              std::string("Betaflight control path has no forbidden token ") + token);
    }

    const std::string manager =
        readTextFile("src/de_pilot/fcb_de_pilot_manager.cpp");
    CHECK(manager.find("Betaflight ANGLE maps to VEHICLE_MODE_STABILIZE") != std::string::npos,
          "DE-Pilot manager admits Betaflight ANGLE only in the Betaflight binary");
    const std::string stabilization =
        readTextFile("src/de_pilot/fcb_de_pilot_stabilization.cpp");
    const size_t disarmed_branch =
        stabilization.find("if (!vehicle_info.is_armed)");
    const size_t betaflight_neutral_send =
        stabilization.find("fcPilotAdapter().sendAttitudeDemand(neutralFCAttitudeDemand());",
                           disarmed_branch);
    const size_t armed_reset =
        stabilization.find("// Armed again", disarmed_branch);
    CHECK(disarmed_branch != std::string::npos &&
          betaflight_neutral_send != std::string::npos &&
          betaflight_neutral_send < armed_reset,
          "Betaflight stabilization sends the neutral receiver stream before the disarmed return");
    const std::string fcb_main = readTextFile("src/fcb_main.cpp");
    CHECK(fcb_main.find("betaflightPilotAdapter") != std::string::npos,
          "fcb_main installs the Betaflight pilot adapter in the Betaflight binary");
    CHECK(fcb_main.find("m_counter % 5 == 0") != std::string::npos,
          "the Betaflight scheduler updates DE-Pilot demands at 20 Hz");
}

int main()
{
    testDefaultConversion();
    testDisarmedAndRefusedArmFrame();
    testMapTrimDirectionLimitsAndAux();
    testDeadbandInverse();
    testRateCurveInverse();
    testConfigParser();
    testDisarmedNeutralReceiverStream();
    testArmWaitsForHealthyLowFrame();
    testReceiverReappearanceStartsArmLow();
    testSessionArmAndAttitudeSequence();
    testSessionReleaseAndPilotCancellation();
    testArmLossLatchesControl();
    testSessionLinkAndReceiverLoss();
    testFailedDisarmDoesNotRestoreArm();
    testReceiverOwnershipLossPolicy();
    testSessionRefusedArmDoesNotBecomeArmed();
    testProductionSourceBoundaries();

    std::cout << "checks: " << g_checks << ", failures: " << g_failures << std::endl;
    return g_failures == 0 ? 0 : 1;
}
