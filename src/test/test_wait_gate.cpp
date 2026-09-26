/**
 * @file test_wait_gate.cpp
 * @brief tests for the wait-gate release decision (mission_event_logic.hpp).
 *
 * Gate encoding: DO_SET_SERVO(wait_channel, event) at seq S followed by
 * NAV_DELAY at seq S+1. The gate may release a latched event only while
 * MISSION_CURRENT is the NAV_DELAY (cur_seq == S+1).
 */
#include <iostream>
#include "../mission/mission_event_logic.hpp"

using namespace de::fcb::mission;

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

// reference mission: ... WP seq 3, SERVO15(5) seq 4, NAV_DELAY seq 5, WP seq 6 ...
static const int MAV_CMD_NAV_WAYPOINT = 16;
static const int WAIT_CHANNEL = 15;
static const int EVENT = 5;
static const int GATE_SERVO_SEQ = 4;   // S
static const int GATE_DELAY_SEQ = 5;   // S+1


bool test_holding_at_delay_releases()
{
    std::cout << "Testing: vehicle holding in the gate NAV_DELAY releases the event..." << std::endl;

    // cur_seq = S+1, item at cur is NAV_DELAY, item at S is SERVO(15, 5)
    ASSERT_TRUE(isGateReleasable(GATE_DELAY_SEQ,
                                 DE_GATE_MAV_CMD_NAV_DELAY,
                                 DE_GATE_MAV_CMD_DO_SET_SERVO,
                                 WAIT_CHANNEL, EVENT,
                                 WAIT_CHANNEL, EVENT));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_early_event_does_not_release()
{
    std::cout << "Testing: event latched while flying toward the waypoint before the gate..." << std::endl;

    // cur_seq = S-1 = 3 (still flying the leg); current item is a waypoint
    ASSERT_FALSE(isGateReleasable(GATE_SERVO_SEQ - 1,
                                  MAV_CMD_NAV_WAYPOINT,
                                  MAV_CMD_NAV_WAYPOINT,
                                  -1, -1,
                                  WAIT_CHANNEL, EVENT));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_wrong_channel_does_not_release()
{
    std::cout << "Testing: servo on a different channel does not release..." << std::endl;

    ASSERT_FALSE(isGateReleasable(GATE_DELAY_SEQ,
                                  DE_GATE_MAV_CMD_NAV_DELAY,
                                  DE_GATE_MAV_CMD_DO_SET_SERVO,
                                  16, EVENT,              // servo wrote channel 16
                                  WAIT_CHANNEL, EVENT));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_wrong_event_does_not_release()
{
    std::cout << "Testing: servo carrying a different event does not release..." << std::endl;

    ASSERT_FALSE(isGateReleasable(GATE_DELAY_SEQ,
                                  DE_GATE_MAV_CMD_NAV_DELAY,
                                  DE_GATE_MAV_CMD_DO_SET_SERVO,
                                  WAIT_CHANNEL, 6,        // servo carries event 6
                                  WAIT_CHANNEL, EVENT));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_missing_items_do_not_release()
{
    std::cout << "Testing: missing mission items do not release..." << std::endl;

    // no item at cur_seq
    ASSERT_FALSE(isGateReleasable(GATE_DELAY_SEQ,
                                  -1,
                                  DE_GATE_MAV_CMD_DO_SET_SERVO,
                                  WAIT_CHANNEL, EVENT,
                                  WAIT_CHANNEL, EVENT));

    // no item at cur_seq-1
    ASSERT_FALSE(isGateReleasable(GATE_DELAY_SEQ,
                                  DE_GATE_MAV_CMD_NAV_DELAY,
                                  -1,
                                  -1, -1,
                                  WAIT_CHANNEL, EVENT));

    // both missing
    ASSERT_FALSE(isGateReleasable(GATE_DELAY_SEQ, -1, -1, -1, -1, WAIT_CHANNEL, EVENT));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_no_mission_running_does_not_release()
{
    std::cout << "Testing: MISSION_CURRENT seq 0 (no mission) does not release..." << std::endl;

    ASSERT_FALSE(isGateReleasable(0, -1, -1, -1, -1, WAIT_CHANNEL, EVENT));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_prev_not_servo_does_not_release()
{
    std::cout << "Testing: a delay whose previous item is not the gate servo does not release..." << std::endl;

    ASSERT_FALSE(isGateReleasable(GATE_DELAY_SEQ,
                                  DE_GATE_MAV_CMD_NAV_DELAY,
                                  MAV_CMD_NAV_WAYPOINT,    // e.g. an unrelated delay
                                  -1, -1,
                                  WAIT_CHANNEL, EVENT));

    std::cout << "passed" << std::endl;
    return true;
}


int main()
{
    int passed = 0;
    int total = 0;

    #define RUN_TEST(fn) \
        do { \
            ++total; \
            if (fn()) { ++passed; } \
            else { std::cerr << "FAILED: " << #fn << std::endl; } \
        } while(0)

    RUN_TEST(test_holding_at_delay_releases);
    RUN_TEST(test_early_event_does_not_release);
    RUN_TEST(test_wrong_channel_does_not_release);
    RUN_TEST(test_wrong_event_does_not_release);
    RUN_TEST(test_missing_items_do_not_release);
    RUN_TEST(test_no_mission_running_does_not_release);
    RUN_TEST(test_prev_not_servo_does_not_release);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
