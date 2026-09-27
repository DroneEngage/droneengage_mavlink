/**
 * @file test_nav_adapter_logic.cpp
 * @brief tests for the pure nav-adapter helpers (nav_adapter_logic.hpp,
 *  TASK-P2-04): wire item normalize/compare, read-back mismatch search,
 *  action validation and deadline budgets. No MAVLink SDK needed.
 */
#include <iostream>
#include "../mission/nav_adapter_logic.hpp"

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
#define ASSERT_EQ(a, b) ASSERT_TRUE((a) == (b))


static Json_de makeItem (const int c, const int ft, const std::vector<double>& mv)
{
    return Json_de{{"c", c}, {"ft", ft}, {"mv", mv}};
}


bool test_norm_from_wire ()
{
    std::cout << "Testing: wire item -> NavItemNorm (degE7 x/y)..." << std::endl;

    const NavItemNorm n = navNormFromWire(16, 3,
        Json_de::array({0.5, 1.25, 0.0, 90.0, 30.1234567, 31.7654321, 55.5}));

    ASSERT_EQ(n.c, 16);
    ASSERT_EQ(n.ft, 3);
    ASSERT_TRUE(std::fabs(n.p[0] - 0.5) < 1e-9);
    ASSERT_TRUE(std::fabs(n.p[3] - 90.0) < 1e-9);
    ASSERT_EQ(n.x, 301234567LL);
    ASSERT_EQ(n.y, 317654321LL);
    ASSERT_TRUE(std::fabs(n.z - 55.5) < 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_item_equal_tolerances ()
{
    std::cout << "Testing: navItemEqual tolerances..." << std::endl;

    NavItemNorm a = navNormFromWire(16, 3, Json_de::array({0, 0, 0, 0, 30.0, 31.0, 50.0}));
    NavItemNorm b = a;

    b.p[0] = a.p[0] + 5e-5;  // within 1e-4
    b.z    = a.z + 0.005;    // within 0.01 m
    ASSERT_TRUE(navItemEqual(a, b));

    b = a; b.p[0] += 2e-4;
    ASSERT_FALSE(navItemEqual(a, b));

    b = a; b.z += 0.02;
    ASSERT_FALSE(navItemEqual(a, b));

    // degE7 x/y: float32 round-trip inside AP_Mission may shift up to ~64
    b = a; b.x += NAV_XY_TOLERANCE_E7;
    ASSERT_TRUE(navItemEqual(a, b));
    b = a; b.x += NAV_XY_TOLERANCE_E7 + 1;
    ASSERT_FALSE(navItemEqual(a, b));

    b = a; b.c += 1;
    ASSERT_FALSE(navItemEqual(a, b));

    // frame: MAV_FRAME_MISSION(2) stored as GLOBAL(0) is accepted
    a = navNormFromWire(20, 2, Json_de::array({0,0,0,0, 0.0, 0.0, 0.0}));
    b = a; b.ft = 0;
    ASSERT_TRUE(navItemEqual(a, b));
    b.ft = 3;
    ASSERT_FALSE(navItemEqual(a, b));

    // relaxed params (SITL-verified rewrites):
    //   NAV_WAYPOINT param2 acceptance radius is dropped by copter
    a = navNormFromWire(16, 3, Json_de::array({0, 5, 0, 0, 30.0, 31.0, 50.0}));
    b = a; b.p[1] = 0.0;
    ASSERT_TRUE(navItemEqual(a, b));
    //   ...but a non-relaxed param on the same item still compares
    b = a; b.p[2] = 1.0;
    ASSERT_FALSE(navItemEqual(a, b));
    //   LOITER_TIME param3 radius: wire 0 reads back the FC default
    a = navNormFromWire(19, 3, Json_de::array({25, 0, 0, 0, 30.0, 31.0, 60.0}));
    b = a; b.p[2] = 1.0;
    ASSERT_TRUE(navItemEqual(a, b));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_find_mismatch ()
{
    std::cout << "Testing: navFindMismatch (match / wrong seq / missing / extra)..." << std::endl;

    std::vector<NavItemNorm> expected;
    expected.push_back(navNormFromWire(16, 3, Json_de::array({0,0,0,0, 30.0, 31.0, 50.0})));
    expected.push_back(navNormFromWire(22, 3, Json_de::array({1,0,0,0, 30.1, 31.1, 60.0})));
    expected.push_back(navNormFromWire(16, 3, Json_de::array({0,0,0,0, 30.2, 31.2, 50.0})));

    std::map<int, NavItemNorm> actual;
    actual[0] = navNormFromWire(16, 3, Json_de::array({0,0,0,0, 99.0, 99.0, 0.0})); // home: never compared
    for (int i = 0; i < 3; ++i) actual[i + 1] = expected[i];
    ASSERT_EQ(navFindMismatch(expected, actual), 0);

    // value mismatch reports the 1-based seq
    actual[2].c = expected[1].c + 1;
    ASSERT_EQ(navFindMismatch(expected, actual), 2);

    // missing seq -> -1
    actual.erase(2);
    ASSERT_EQ(navFindMismatch(expected, actual), -1);

    // stale tail item beyond the package -> -1
    std::map<int, NavItemNorm> tail;
    for (int i = 0; i < 3; ++i) tail[i + 1] = expected[i];
    tail[4] = expected[0];
    ASSERT_EQ(navFindMismatch(expected, tail), -1);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_action_known_and_deadline ()
{
    std::cout << "Testing: navActionKnown / navActionDeadlineMs..." << std::endl;

    ASSERT_TRUE (navActionKnown("load"));
    ASSERT_TRUE (navActionKnown("check"));
    ASSERT_TRUE (navActionKnown("goto"));
    ASSERT_TRUE (navActionKnown("hold"));
    ASSERT_TRUE (navActionKnown("unload"));
    ASSERT_TRUE (navActionKnown("upload_start")); // P2-08
    ASSERT_FALSE(navActionKnown("guided"));       // P2-09 - not this task
    ASSERT_FALSE(navActionKnown(""));
    ASSERT_FALSE(navActionKnown("bogus"));

    ASSERT_EQ(navActionDeadlineMs("load"),  30000);
    ASSERT_EQ(navActionDeadlineMs("check"), 30000);
    ASSERT_EQ(navActionDeadlineMs("goto"),  3000);
    ASSERT_EQ(navActionDeadlineMs("hold"),  3000);
    ASSERT_EQ(navActionDeadlineMs("upload_start"), 20000);   // P2-08

    std::cout << "passed" << std::endl;
    return true;
}


bool test_action_validate ()
{
    std::cout << "Testing: navActionValidate..." << std::endl;

    // not an object / missing fields
    ASSERT_FALSE(navActionValidate(Json_de::array()).empty());
    ASSERT_FALSE(navActionValidate(Json_de::object()).empty());
    ASSERT_FALSE(navActionValidate(Json_de{{"a", "load"}}).empty());           // no id
    ASSERT_FALSE(navActionValidate(Json_de{{"id", 1}}).empty());               // no a
    ASSERT_FALSE(navActionValidate(Json_de{{"a", "load"}, {"id", 1}}).empty());// no items

    // a valid load
    Json_de load = Json_de{{"a", "load"}, {"id", 17},
        {"items", Json_de::array({
            makeItem(16, 3, {0,0,0,0, 30.0, 31.0, 50.0}),
            makeItem(183, 3, {11, 42, 0, 0, 0.0, 0.0, 0.0})})}};
    ASSERT_TRUE(navActionValidate(load).empty());

    // malformed items entries
    Json_de bad1 = load; bad1["items"][0]["mv"] = Json_de::array({1,2,3});
    ASSERT_FALSE(navActionValidate(bad1).empty());
    Json_de bad2 = load; bad2["items"][0].erase("c");
    ASSERT_FALSE(navActionValidate(bad2).empty());
    Json_de bad3 = load; bad3["items"][0]["mv"][4] = "x";
    ASSERT_FALSE(navActionValidate(bad3).empty());

    // goto
    ASSERT_TRUE (navActionValidate(Json_de{{"a","goto"},{"id",1},{"seq",3}}).empty());
    ASSERT_FALSE(navActionValidate(Json_de{{"a","goto"},{"id",1}}).empty());
    ASSERT_FALSE(navActionValidate(Json_de{{"a","goto"},{"id",1},{"seq",0}}).empty());

    // hold / unload need no extra fields
    ASSERT_TRUE(navActionValidate(Json_de{{"a","hold"},{"id",2}}).empty());
    ASSERT_TRUE(navActionValidate(Json_de{{"a","unload"},{"id",3}}).empty());

    // unknown action name
    ASSERT_FALSE(navActionValidate(Json_de{{"a","warp"},{"id",4}}).empty());

    // upload_start (P2-08): items + start seq + optional fail policy
    Json_de up = Json_de{{"a", "upload_start"}, {"id", 20},
        {"items", Json_de::array({
            makeItem(16, 3, {0,0,0,0, 30.0, 31.0, 50.0}),
            makeItem(19, 3, {30,0,0,0, 30.1, 31.1, 50.0})})},
        {"start", 1}};
    ASSERT_TRUE(navActionValidate(up).empty());
    up["fail"] = "hold";
    ASSERT_TRUE(navActionValidate(up).empty());
    up["fail"] = "warp";
    ASSERT_FALSE(navActionValidate(up).empty());     // bad policy
    up["fail"] = 3;
    ASSERT_FALSE(navActionValidate(up).empty());     // non-string policy
    up.erase("fail");

    Json_de up_nostart = up; up_nostart.erase("start");
    ASSERT_FALSE(navActionValidate(up_nostart).empty());          // no start
    Json_de up_start0 = up; up_start0["start"] = 0;
    ASSERT_FALSE(navActionValidate(up_start0).empty());           // start < 1
    Json_de up_over = up; up_over["start"] = 3;                   // 2 items only
    ASSERT_FALSE(navActionValidate(up_over).empty());             // start > items
    up["start"] = 2;
    ASSERT_TRUE(navActionValidate(up).empty());

    Json_de up_noitems = Json_de{{"a","upload_start"},{"id",21},{"start",1}};
    ASSERT_FALSE(navActionValidate(up_noitems).empty());          // no items
    Json_de up_baditems = up;
    up_baditems["items"][0]["mv"] = Json_de::array({1,2});
    ASSERT_FALSE(navActionValidate(up_baditems).empty());         // bad item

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

    RUN_TEST(test_norm_from_wire);
    RUN_TEST(test_item_equal_tolerances);
    RUN_TEST(test_find_mismatch);
    RUN_TEST(test_action_known_and_deadline);
    RUN_TEST(test_action_validate);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
