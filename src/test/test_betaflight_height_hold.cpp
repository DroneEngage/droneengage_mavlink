// MV-0079: a zero climb demand on stock Betaflight must hold the height that
// the craft reached. The altitude loop controls climb speed only and the
// stock vario reads below 0.1 m/s as zero.

#include <cmath>
#include <cstdint>
#include <cstdio>

#include "../betaflight/fcb_betaflight_altitude.hpp"
#include "../de_pilot/fcb_de_pilot_bf_height_hold.hpp"

using de::fcb::depilot::CBetaflightHeightHold;
using de::fcb::depilot::FCAdapterScalarFeedback;

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond, msg)                                            \
    do                                                              \
    {                                                               \
        ++g_checks;                                                 \
        if (!(cond))                                                \
        {                                                           \
            ++g_failures;                                           \
            std::printf("FAIL: %s (line %d)\n", (msg), __LINE__);   \
        }                                                           \
    } while (0)

static FCAdapterScalarFeedback scalar(const double value,
                                      const uint64_t sample_time_us = 1)
{
    FCAdapterScalarFeedback feedback;
    feedback.value = value;
    feedback.sample_time_us = sample_time_us;
    feedback.valid = true;
    return feedback;
}

static void testTargetIsTheReachedHeight()
{
    CBetaflightHeightHold hold;
    CHECK(hold.climbRateMs(0.8, scalar(3.0)) == 0.8,
          "a climb demand passes through unchanged");
    CHECK(!hold.holding(), "a climb demand holds no height");

    CHECK(hold.climbRateMs(0.0, scalar(8.0)) == 0.0,
          "the first zero demand asks for no motion");
    CHECK(hold.holding() && hold.targetM() == 8.0,
          "the reached height is the target");
    CHECK(std::fabs(hold.climbRateMs(0.0, scalar(7.6)) - 0.1) < 1e-9,
          "a craft below the target gets a climb demand");
    CHECK(std::fabs(hold.climbRateMs(0.0, scalar(8.4)) + 0.1) < 1e-9,
          "a craft above the target gets a descent demand");
    CHECK(hold.climbRateMs(0.0, scalar(2.0)) ==
              CBetaflightHeightHold::MAX_CLIMB_RATE_MS,
          "a large error is limited");
    CHECK(hold.targetM() == 8.0, "the target does not follow the craft");
}

static void testReleaseAndGuards()
{
    CBetaflightHeightHold hold;
    hold.climbRateMs(0.0, scalar(8.0));
    CHECK(hold.climbRateMs(-0.5, scalar(8.0)) == -0.5,
          "a descent demand passes through");
    CHECK(!hold.holding(), "a new vertical demand releases the target");
    hold.climbRateMs(0.0, scalar(5.0));
    CHECK(hold.targetM() == 5.0, "the next hold takes the new height");

    FCAdapterScalarFeedback lost = scalar(1.0);
    lost.valid = false;
    CHECK(hold.climbRateMs(0.0, lost) == 0.0,
          "no height gives no motion demand");
    CHECK(hold.holding() && hold.targetM() == 5.0,
          "a height outage keeps the target");

    hold.reset();
    CHECK(!hold.holding(), "reset releases the target");
    CHECK(hold.climbRateMs(0.0, scalar(0.4)) == 0.0 && !hold.holding(),
          "a craft near the ground holds no height");
    CHECK(hold.climbRateMs(0.0, scalar(0.1)) == 0.0,
          "a ground drift gives no climb demand");
}

/**
 * A small vertical plant: the hover throttle is above the receiver trim, the
 * vario has the stock 0.1 m/s deadband, so slow motion stays unseen. The loop climbs from 2 m to 8 m, then gets 120 s of zero demand.
 */
struct HeightRange
{
    double lowest_m = 0.0;
    double highest_m = 0.0;
};

static HeightRange heightsAfterClimb(const bool use_hold)
{
    const de::fcb::betaflight::BetaflightAltitudeLoopConfig config;
    const de::fcb::betaflight::BetaflightChannelScale throttle_scale;
    de::fcb::betaflight::CBetaflightAltitudeLoop loop;
    CBetaflightHeightHold hold;

    const double dt_s = 0.1;
    const double hover_us = throttle_scale.trim_us + 20.0;
    double height_m = 2.0;
    double speed_ms = 0.0;
    bool climbing = true;
    int hold_steps = 0;
    HeightRange range{100.0, -100.0};

    for (int step = 1; hold_steps < 1200 && step < 3000; ++step)
    {
        const uint64_t now_us = static_cast<uint64_t>(step) * 100000u;
        de::fcb::betaflight::BetaflightAltitudeFeedback feedback;
        feedback.altitude_m = scalar(height_m, now_us);
        const double vario_ms = std::fabs(speed_ms) < 0.1 ? 0.0 : speed_ms;
        feedback.vertical_speed_ms = scalar(vario_ms, now_us);

        climbing = climbing && height_m < 8.0;
        const double demand_ms = climbing ? 1.0 : 0.0;
        const double rate_ms = use_hold
            ? hold.climbRateMs(demand_ms, feedback.altitude_m)
            : demand_ms;
        const uint16_t throttle_us = loop.update(
            config, throttle_scale, rate_ms, feedback, now_us);

        const double thrust_ms2 = 0.02 * (throttle_us - hover_us);
        speed_ms += (thrust_ms2 - 0.5 * (speed_ms + 0.05)) * dt_s;
        height_m += speed_ms * dt_s;

        if (!climbing)
        {
            ++hold_steps;
            range.lowest_m = std::min(range.lowest_m, height_m);
            range.highest_m = std::max(range.highest_m, height_m);
        }
    }
    return range;
}

static void testClosedLoopKeepsTheReachedHeight()
{
    const HeightRange without_hold = heightsAfterClimb(false);
    const HeightRange with_hold = heightsAfterClimb(true);
    std::printf("120 s after the climb: %.2f..%.2f m without hold, "
                "%.2f..%.2f m with hold\n",
                without_hold.lowest_m, without_hold.highest_m,
                with_hold.lowest_m, with_hold.highest_m);
    CHECK(with_hold.lowest_m > 7.5 && with_hold.highest_m < 8.5,
          "the closed loop stays within 0.5 m of the reached height");
    CHECK(without_hold.lowest_m < 7.5 || without_hold.highest_m > 8.5,
          "the climb-speed loop alone drifts away from the reached height");
}

int main()
{
    testTargetIsTheReachedHeight();
    testReleaseAndGuards();
    testClosedLoopKeepsTheReachedHeight();

    std::printf("test_betaflight_height_hold: %d checks, %d failures\n",
                g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
