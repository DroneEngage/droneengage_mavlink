/**
 * @file test_saved_mission_guard.cpp
 * @brief tests for the saved-task mission upload guard
 *  (saved_mission_guard.hpp, TASK-P1F-03, extended by TASK-P2-04).
 *
 * A mission delivered by a saved cloud task has the comm server as its
 * sender (is_system) and bypasses the permission check, so it is applied
 * only when the vehicle is disarmed, not flying, and no DE plan or v2
 * package is active in the FC.
 */
#include <iostream>
#include "../mission/saved_mission_guard.hpp"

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


bool test_gcs_upload_always_applies()
{
    std::cout << "Testing: a GCS-sent upload (is_system=false) is never blocked by this guard..." << std::endl;

    ASSERT_TRUE(shouldApplySavedMission(false, false, false, false, false));
    ASSERT_TRUE(shouldApplySavedMission(false, true,  false, false, false));
    ASSERT_TRUE(shouldApplySavedMission(false, true,  true,  false, false));
    ASSERT_TRUE(shouldApplySavedMission(false, false, false, true,  false));
    ASSERT_TRUE(shouldApplySavedMission(false, false, false, false, true));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_disarmed_no_plan_applies()
{
    std::cout << "Testing: saved mission applies when disarmed and no DE plan is active..." << std::endl;

    ASSERT_TRUE(shouldApplySavedMission(true, false, false, false, false));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_armed_or_flying_blocks()
{
    std::cout << "Testing: saved mission blocked while armed or flying..." << std::endl;

    ASSERT_FALSE(shouldApplySavedMission(true, true,  false, false, false));
    ASSERT_FALSE(shouldApplySavedMission(true, false, true,  false, false));
    ASSERT_FALSE(shouldApplySavedMission(true, true,  true,  false, false));
    ASSERT_FALSE(shouldApplySavedMission(true, true,  true,  true,  true));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_active_de_plan_blocks()
{
    std::cout << "Testing: saved mission blocked while a DE plan is active even disarmed..." << std::endl;

    ASSERT_FALSE(shouldApplySavedMission(true, false, false, true, false));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_active_v2_package_blocks()
{
    std::cout << "Testing: saved mission blocked while a v2 package owns the FC mission..." << std::endl;

    ASSERT_FALSE(shouldApplySavedMission(true, false, false, false, true));
    ASSERT_FALSE(shouldApplySavedMission(true, false, false, true,  true));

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

    RUN_TEST(test_gcs_upload_always_applies);
    RUN_TEST(test_disarmed_no_plan_applies);
    RUN_TEST(test_armed_or_flying_blocks);
    RUN_TEST(test_active_de_plan_blocks);
    RUN_TEST(test_active_v2_package_blocks);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
