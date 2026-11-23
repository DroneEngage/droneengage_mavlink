/**
 * @file test_fire_channel.cpp
 * @brief tests for the fire-channel edge decision + the leg-start
 * broadcast decision (mission_event_logic.hpp).
 *
 * DE-0301: the servo edge is the primary broadcast. A leg start only
 * broadcasts when the channel already holds the leg's fire value (a
 * repeat produces no edge). Broadcasts never write tracker state, so a
 * leg-start broadcast cannot desync the tracked level from the real
 * servo level.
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


bool test_first_sample_primes()
{
    std::cout << "Testing: the first sample only seeds the tracker..." << std::endl;

    int last = -1;
    bool primed = false;

    ASSERT_EQ(fireChannelEdge(last, primed, 5), DE_FIRE_SAMPLE_NONE);
    ASSERT_EQ(last, 5);
    ASSERT_TRUE(primed);

    // same value again: still no edge
    ASSERT_EQ(fireChannelEdge(last, primed, 5), DE_FIRE_SAMPLE_NONE);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_zero_is_no_event()
{
    std::cout << "Testing: the 0 level tracks but never fires..." << std::endl;

    int last = 5;
    bool primed = true;

    ASSERT_EQ(fireChannelEdge(last, primed, 0), DE_FIRE_SAMPLE_NONE);
    ASSERT_EQ(last, 0);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_new_edge_fires()
{
    std::cout << "Testing: an edge to a new value fires..." << std::endl;

    int last = 0;
    bool primed = true;

    ASSERT_EQ(fireChannelEdge(last, primed, 5), DE_FIRE_SAMPLE_FIRE);
    ASSERT_EQ(last, 5);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_same_value_refires_after_moveaway()
{
    std::cout << "Testing: the same value re-fires after the channel moved away..." << std::endl;

    int last = 5;
    bool primed = true;

    // channel already holds 5: no edge - an operator cannot re-fire it
    ASSERT_EQ(fireChannelEdge(last, primed, 5), DE_FIRE_SAMPLE_NONE);

    // move away (through 0 = "no event") then back: a real re-fire of 5
    ASSERT_EQ(fireChannelEdge(last, primed, 0), DE_FIRE_SAMPLE_NONE);
    ASSERT_EQ(fireChannelEdge(last, primed, 5), DE_FIRE_SAMPLE_FIRE);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_leg_start_broadcast_only_on_repeat()
{
    std::cout << "Testing: leg start broadcasts only when the channel already holds the value..." << std::endl;

    // fresh value, channel differs: the edge will cover it - no leg-start broadcast
    ASSERT_FALSE(legStartFires(/*last*/5, /*fired_leg*/-1, /*leg*/7, /*fire_v*/6));

    // repeated value, channel already holds it: no edge can come - leg start announces it
    ASSERT_TRUE(legStartFires(/*last*/6, /*fired_leg*/-1, /*leg*/9, /*fire_v*/6));

    // a leg whose fire was already broadcast never broadcasts again
    ASSERT_FALSE(legStartFires(/*last*/6, /*fired_leg*/7, /*leg*/7, /*fire_v*/6));

    // no fire item (-1) and the disabled sentinel (0) never broadcast
    ASSERT_FALSE(legStartFires(6, -1, 7, -1));
    ASSERT_FALSE(legStartFires(6, -1, 7, 0));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_edge_first_race_no_double()
{
    std::cout << "Testing: an edge that lands before MISSION_CURRENT claims the leg..." << std::endl;

    int last = 5;
    bool primed = true;
    int fire_leg_seq = -1;

    // the FC's write lands before MISSION_CURRENT reports the leg:
    // the edge fires and claims leg 7
    ASSERT_EQ(fireChannelEdge(last, primed, 6), DE_FIRE_SAMPLE_FIRE);
    fire_leg_seq = 7;

    // the leg start arrives after: already claimed - never twice
    ASSERT_FALSE(legStartFires(last, fire_leg_seq, 7, 6));

    // the NEXT leg firing the same value 6 (repeat): channel holds it -
    // the leg start announces it once
    ASSERT_TRUE(legStartFires(last, fire_leg_seq, 11, 6));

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

    RUN_TEST(test_first_sample_primes);
    RUN_TEST(test_zero_is_no_event);
    RUN_TEST(test_new_edge_fires);
    RUN_TEST(test_same_value_refires_after_moveaway);
    RUN_TEST(test_leg_start_broadcast_only_on_repeat);
    RUN_TEST(test_edge_first_race_no_double);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
