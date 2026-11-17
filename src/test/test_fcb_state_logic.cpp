/**
 * @file test_fcb_state_logic.cpp
 * @brief tests for the pure vehicle-state replay helpers
 *  (fcb_state_logic.hpp, DE-0200): event-name mapping for all four
 *  armed/flying combinations and the 5 s replay cadence. No MAVLink SDK
 *  needed.
 */
#include <cstring>
#include <iostream>
#include "../fcb_state_logic.hpp"

using namespace de::fcb;

// Simple test framework macros (same style as the other tests in this dir)
#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(a, b) ASSERT_TRUE((a) == (b))


bool test_event_names_in_flight ()
{
    std::cout << "Testing: vehicleStateEventNames armed+flying..." << std::endl;

    const auto names = vehicleStateEventNames(true, true);
    ASSERT_EQ(std::strcmp(names.first, DRONE_ARMED), 0);
    ASSERT_EQ(std::strcmp(names.second, DRONE_FLYING), 0);
    return true;
}

bool test_event_names_disarmed ()
{
    std::cout << "Testing: vehicleStateEventNames disarmed+landed..." << std::endl;

    // on the ground the replay must send the negative events so a
    // rejoining listener's gate stays closed
    const auto names = vehicleStateEventNames(false, false);
    ASSERT_EQ(std::strcmp(names.first, DRONE_DISARMED), 0);
    ASSERT_EQ(std::strcmp(names.second, DRONE_LANDED), 0);
    return true;
}

bool test_event_names_mixed ()
{
    std::cout << "Testing: vehicleStateEventNames mixed states..." << std::endl;

    const auto landed_armed = vehicleStateEventNames(true, false);
    ASSERT_EQ(std::strcmp(landed_armed.first, DRONE_ARMED), 0);
    ASSERT_EQ(std::strcmp(landed_armed.second, DRONE_LANDED), 0);

    const auto flying_disarmed = vehicleStateEventNames(false, true);
    ASSERT_EQ(std::strcmp(flying_disarmed.first, DRONE_DISARMED), 0);
    ASSERT_EQ(std::strcmp(flying_disarmed.second, DRONE_FLYING), 0);
    return true;
}

bool test_replay_due ()
{
    std::cout << "Testing: vehicleStateReplayDue 5 s cadence..." << std::endl;

    ASSERT_TRUE(vehicleStateReplayDue(0));
    ASSERT_TRUE(vehicleStateReplayDue(DE_VEHICLE_STATE_REPLAY_TICKS));
    ASSERT_TRUE(vehicleStateReplayDue(2 * DE_VEHICLE_STATE_REPLAY_TICKS));
    ASSERT_FALSE(vehicleStateReplayDue(1));
    ASSERT_FALSE(vehicleStateReplayDue(DE_VEHICLE_STATE_REPLAY_TICKS - 1));
    ASSERT_FALSE(vehicleStateReplayDue(DE_VEHICLE_STATE_REPLAY_TICKS + 1));
    return true;
}


int main ()
{
    int passed = 0, total = 0;

    #define RUN_TEST(fn) \
        do { \
            ++total; \
            if (fn()) { ++passed; } \
            else { std::cerr << "FAILED: " << #fn << std::endl; } \
        } while(0)

    // DE-0200: in-flight replay sends the positive events
    RUN_TEST(test_event_names_in_flight);
    // DE-0200: on the ground the replay sends the negative events so a
    // rejoining listener's gate stays closed
    RUN_TEST(test_event_names_disarmed);
    RUN_TEST(test_event_names_mixed);
    RUN_TEST(test_replay_due);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
