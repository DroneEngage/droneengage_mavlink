/**
 * @file test_tracking_safety_logic.cpp
 * @brief tests for the pure DE-Pilot tracking safety decisions
 *  (de_pilot/fcb_de_pilot_tracking_logic.hpp, GL-0404 A2-A4 / MV-0030):
 *  a detection never starts or arms the motors on a disarmed or landed
 *  vehicle, the stream timeout is 5 s in microseconds (not 5000 s), and
 *  a stopped tracking falls back to STABILIZATION with RC control back.
 *
 *  Same style as the other tests in this dir: primitives only, no MAVLink
 *  SDK, no module state.
 */
#include <iostream>
#include <string>
#include "../de_pilot/fcb_de_pilot_tracking_logic.hpp"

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

// DEPILOT_OP_* codes (defines.hpp literals, kept local like the constants
// under test): STABILIZATION=2 is asserted equal to the logic literal below
static const int OP_STABILIZATION = 2;

// configured default: 5 s in microseconds (de_pilot.tracking.tracking_timeout_us)
static const int64_t TRACKING_TIMEOUT_US = 5000000;


bool test_detection_never_starts_or_arms_a_disarmed_drone ()
{
    std::cout << "Testing: a tracking message on a disarmed drone does nothing..." << std::endl;

    // tracking may only start armed AND flying
    ASSERT_FALSE(trackingMayStart(false, false));
    ASSERT_FALSE(trackingMayStart(false, true));    // not armed
    ASSERT_FALSE(trackingMayStart(true, false));    // armed but on the ground
    ASSERT_TRUE (trackingMayStart(true, true));

    // a detection may auto-engage only when the operator enabled it AND
    // the vehicle is armed and in the air - even with auto-enable ON a
    // detection on a disarmed drone never starts tracking, so it can
    // never reach an arm path
    ASSERT_FALSE(trackingDetectionMayAutoStart(true,  false, false));
    ASSERT_FALSE(trackingDetectionMayAutoStart(true,  true,  false));
    ASSERT_TRUE (trackingDetectionMayAutoStart(true,  true,  true));

    // the safe default: auto-enable OFF never engages from a detection
    ASSERT_FALSE(trackingDetectionMayAutoStart(false, true,  true));
    ASSERT_FALSE(trackingDetectionMayAutoStart(false, false, false));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_timeout_is_five_seconds ()
{
    std::cout << "Testing: 5 s with no tracking message stops tracking..." << std::endl;

    const int64_t t0 = 1000000000; // arbitrary monotonic instant, us

    // no update received yet -> never times out
    ASSERT_FALSE(trackingTimedOut(t0 + 999999999, 0, TRACKING_TIMEOUT_US));

    // inside the window -> still tracking
    ASSERT_FALSE(trackingTimedOut(t0 + 4999999,          t0, TRACKING_TIMEOUT_US));
    ASSERT_FALSE(trackingTimedOut(t0 + TRACKING_TIMEOUT_US, t0, TRACKING_TIMEOUT_US)); // boundary

    // just past 5 s -> timed out
    ASSERT_TRUE(trackingTimedOut(t0 + TRACKING_TIMEOUT_US + 1, t0, TRACKING_TIMEOUT_US));

    // A4 regression: the timeout is 5 s, not 5000 s - a 6 s old update
    // already stops tracking, and a 4999 s old update is long past
    ASSERT_TRUE(trackingTimedOut(t0 + 6000000,           t0, TRACKING_TIMEOUT_US));
    ASSERT_TRUE(trackingTimedOut(t0 + 4999000000LL,      t0, TRACKING_TIMEOUT_US));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_stop_falls_back_to_stabilization_with_rc ()
{
    std::cout << "Testing: after tracking stops the operation is STABILIZATION and RC is allowed..." << std::endl;

    ASSERT_EQ(OP_STABILIZATION, TRACKING_STOP_OP_STABILIZATION);

    const TrackingStopDecision d = trackingStoppedFallback();
    ASSERT_EQ(d.next_operation, OP_STABILIZATION);
    ASSERT_TRUE(d.allow_rc_control);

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

    RUN_TEST(test_detection_never_starts_or_arms_a_disarmed_drone);
    RUN_TEST(test_timeout_is_five_seconds);
    RUN_TEST(test_stop_falls_back_to_stabilization_with_rc);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
