/**
 * @file test_precland_gate_logic.cpp
 * @brief tests for the pure LANDING_TARGET gate decision
 *  (precland/fcb_precland_gate_logic.hpp, TASK-PL-06): the unchanged check
 *  order and reasons, the AUTO land-item escape, allow_auto_land:false
 *  restoring the old gate, and a mission de_mavlink does not know.
 *
 *  Same style as the other tests in this dir: primitives only, no MAVLink
 *  SDK, no module state.
 */
#include <iostream>
#include <string>
#include "../precland/fcb_precland_gate_logic.hpp"

using namespace de::fcb::precland;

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
#define ASSERT_STR_EQ(val1, val2) ASSERT_TRUE(std::string(val1) == std::string(val2))

// VEHICLE_MODE_* codes (defines.hpp literals, kept local like the constants
// under test): AUTO=5 is asserted equal to the gate literal below
static const int MODE_RTL       = 2;
static const int MODE_AUTO      = 5;
static const int MODE_STABILIZE = 6;
static const int MODE_GUIDED    = 9;
static const int MODE_LAND      = 12;

static const int MAV_CMD_NAV_WAYPOINT = 16;

// a fully-open snapshot; individual tests flip exactly one input
static PreclandGateInputs openInputs ()
{
    PreclandGateInputs in;
    in.enabled              = true;
    in.armed                = true;
    in.flying_mode          = MODE_LAND;
    in.allowed_modes        = {MODE_LAND, MODE_RTL};
    in.allow_auto_land      = true;
    in.current_item_is_land = false;
    in.tracker_controlling  = false;
    in.position_valid       = true;
    in.n_tags               = 2;
    in.min_tags             = 1;
    in.target_age_us        = 50000;
    in.max_target_age_us    = 300000;
    in.since_last_send_us   = 200000;
    in.min_send_interval_us = 100000;
    return in;
}


bool test_allowed_modes_still_open ()
{
    std::cout << "Testing: allowed modes still open the gate (LAND/RTL)..." << std::endl;

    ASSERT_EQ(MODE_AUTO, PRECLAND_GATE_MODE_AUTO);

    PreclandGateInputs in = openInputs();

    in.flying_mode = MODE_LAND;
    PreclandGateDecision d = preclandGateDecision(in);
    ASSERT_TRUE(d.open);
    ASSERT_FALSE(d.auto_land);
    ASSERT_FALSE(d.counted_reject);

    in.flying_mode = MODE_RTL;
    d = preclandGateDecision(in);
    ASSERT_TRUE(d.open);
    ASSERT_FALSE(d.auto_land);

    // allowed modes ignore the auto-land inputs entirely
    in.flying_mode = MODE_LAND;
    in.allow_auto_land = false;
    in.current_item_is_land = true;
    d = preclandGateDecision(in);
    ASSERT_TRUE(d.open);
    ASSERT_FALSE(d.auto_land);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_auto_land_item_opens ()
{
    std::cout << "Testing: AUTO + current item NAV_LAND opens..." << std::endl;

    PreclandGateInputs in = openInputs();
    in.flying_mode          = MODE_AUTO;   // not in allowed_modes
    in.current_item_is_land = true;

    const PreclandGateDecision d = preclandGateDecision(in);
    ASSERT_TRUE(d.open);
    ASSERT_TRUE(d.auto_land);
    ASSERT_STR_EQ(d.reason, "");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_auto_non_land_rejects ()
{
    std::cout << "Testing: AUTO + non-land/unknown item rejects with the new reason..." << std::endl;

    PreclandGateInputs in = openInputs();
    in.flying_mode = MODE_AUTO;

    // waypoint leg: the current item is not a land
    in.current_item_is_land = false;
    PreclandGateDecision d = preclandGateDecision(in);
    ASSERT_FALSE(d.open);
    ASSERT_TRUE(d.counted_reject);
    ASSERT_STR_EQ(d.reason, "auto mode, current item not a land");

    // mission unknown/out of sync: the manager reports no land item, same input
    ASSERT_STR_EQ(preclandGateDecision(in).reason,
                  "auto mode, current item not a land");

    // the command the mission manager feeds in is checked against NAV_LAND
    ASSERT_TRUE (preclandMissionItemIsLand(PRECLAND_GATE_MAV_CMD_NAV_LAND));
    ASSERT_FALSE(preclandMissionItemIsLand(MAV_CMD_NAV_WAYPOINT));
    ASSERT_FALSE(preclandMissionItemIsLand(0));   // unknown item
    ASSERT_FALSE(preclandMissionItemIsLand(-1));  // seq not in the known mission

    std::cout << "passed" << std::endl;
    return true;
}


bool test_allow_auto_land_false_restores_old_gate ()
{
    std::cout << "Testing: allow_auto_land:false restores the old behaviour..." << std::endl;

    PreclandGateInputs in = openInputs();
    in.allow_auto_land      = false;
    in.flying_mode          = MODE_AUTO;
    in.current_item_is_land = true;   // even a land item must not help

    const PreclandGateDecision d = preclandGateDecision(in);
    ASSERT_FALSE(d.open);
    ASSERT_TRUE(d.counted_reject);
    ASSERT_STR_EQ(d.reason, "flight mode not allowed");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_other_modes_keep_old_reason ()
{
    std::cout << "Testing: non-AUTO non-allowed modes keep the old reason..." << std::endl;

    PreclandGateInputs in = openInputs();
    in.flying_mode          = MODE_GUIDED;
    in.current_item_is_land = true;   // irrelevant outside AUTO

    ASSERT_STR_EQ(preclandGateDecision(in).reason, "flight mode not allowed");

    in.flying_mode = MODE_STABILIZE;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "flight mode not allowed");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_reject_order_unchanged ()
{
    std::cout << "Testing: reject order and reasons unchanged..." << std::endl;

    PreclandGateInputs in;

    // 1. disabled beats everything
    in = openInputs(); in.enabled = false;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "precland disabled");

    // 2. disarmed beats mode
    in = openInputs(); in.armed = false; in.flying_mode = MODE_STABILIZE;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "vehicle disarmed");

    // 3. mode beats tracker
    in = openInputs(); in.flying_mode = MODE_STABILIZE;
    in.tracker_controlling = true;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "flight mode not allowed");

    // 4. tracker beats valid
    in = openInputs(); in.tracker_controlling = true; in.position_valid = false;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "tracker actively controlling");

    // 5. valid beats tags
    in = openInputs(); in.position_valid = false; in.n_tags = 0;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "position_valid false");

    // 6. tags beat age
    in = openInputs(); in.n_tags = 0; in.target_age_us = in.max_target_age_us + 1;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "insufficient tags fused");

    // 7. stale target
    in = openInputs(); in.target_age_us = in.max_target_age_us + 1;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "stale target");
    in.target_age_us = in.max_target_age_us;   // boundary: exactly max is fresh
    ASSERT_TRUE(preclandGateDecision(in).open);

    // 8. rate backstop: silent - not open, not a counted rejection
    in = openInputs(); in.since_last_send_us = in.min_send_interval_us - 1;
    const PreclandGateDecision d = preclandGateDecision(in);
    ASSERT_FALSE(d.open);
    ASSERT_FALSE(d.counted_reject);
    ASSERT_STR_EQ(d.reason, "");
    in.since_last_send_us = in.min_send_interval_us;   // boundary passes
    ASSERT_TRUE(preclandGateDecision(in).open);

    // every rejection above is counted
    in = openInputs(); in.enabled = false;
    ASSERT_TRUE(preclandGateDecision(in).counted_reject);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_auto_land_still_gated_by_later_checks ()
{
    std::cout << "Testing: the AUTO land path still passes the rest of the gate..." << std::endl;

    PreclandGateInputs in = openInputs();
    in.flying_mode          = MODE_AUTO;
    in.current_item_is_land = true;

    in.tracker_controlling = true;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "tracker actively controlling");
    in.tracker_controlling = false;

    in.position_valid = false;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "position_valid false");
    in.position_valid = true;

    in.n_tags = 0;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "insufficient tags fused");
    in.n_tags = 2;

    in.target_age_us = in.max_target_age_us + 1;
    ASSERT_STR_EQ(preclandGateDecision(in).reason, "stale target");
    in.target_age_us = 0;

    in.since_last_send_us = 0;
    const PreclandGateDecision d = preclandGateDecision(in);
    ASSERT_FALSE(d.open);
    ASSERT_FALSE(d.counted_reject);   // silent throttle on the auto path too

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

    RUN_TEST(test_allowed_modes_still_open);
    RUN_TEST(test_auto_land_item_opens);
    RUN_TEST(test_auto_non_land_rejects);
    RUN_TEST(test_allow_auto_land_false_restores_old_gate);
    RUN_TEST(test_other_modes_keep_old_reason);
    RUN_TEST(test_reject_order_unchanged);
    RUN_TEST(test_auto_land_still_gated_by_later_checks);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
