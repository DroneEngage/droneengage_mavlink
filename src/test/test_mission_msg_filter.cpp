/**
 * @file test_mission_msg_filter.cpp
 * @brief tests isMissionMsgForDE (mavlink_waypoint_manager.h): FC mission
 *  replies addressed to a GCS behind the UDP proxy (Mission Planner /
 *  QGC, 255/190) must never be taken for DE's own transfer.
 */
#include <iostream>
#include "mavlink_waypoint_manager.h"

using namespace mavlinksdk;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)
#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))

static bool test_de_identity_differs_from_gcs ()
{
    // Mission Planner and QGC default identity
    ASSERT_FALSE(DE_MISSION_SRC_SYSID == 255 && DE_MISSION_SRC_COMPID == 190);
    return true;
}

static bool test_addressed_to_de ()
{
    ASSERT_TRUE(isMissionMsgForDE(DE_MISSION_SRC_SYSID, DE_MISSION_SRC_COMPID));
    ASSERT_TRUE(isMissionMsgForDE(DE_MISSION_SRC_SYSID, 0));   // any component
    ASSERT_TRUE(isMissionMsgForDE(0, 0));                      // broadcast
    return true;
}

static bool test_addressed_to_other_gcs ()
{
    ASSERT_FALSE(isMissionMsgForDE(255, 190));   // Mission Planner via proxy
    ASSERT_FALSE(isMissionMsgForDE(254, 0));     // another GCS system
    ASSERT_FALSE(isMissionMsgForDE(1, 1));       // FC-to-FC / other vehicle
    return true;
}

int main ()
{
    int failed = 0;
    struct { const char* name; bool (*fn)(); } tests[] = {
        {"de_identity_differs_from_gcs", test_de_identity_differs_from_gcs},
        {"addressed_to_de", test_addressed_to_de},
        {"addressed_to_other_gcs", test_addressed_to_other_gcs},
    };
    for (const auto& t : tests)
    {
        const bool ok = t.fn();
        std::cout << (ok ? "PASS " : "FAIL ") << t.name << std::endl;
        if (!ok) ++failed;
    }
    std::cout << (failed == 0 ? "ALL TESTS PASSED" : "SOME TESTS FAILED") << std::endl;
    return failed == 0 ? 0 : 1;
}
