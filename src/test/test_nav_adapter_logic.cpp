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
    ASSERT_TRUE (navActionKnown("guided"));       // P2-09
    ASSERT_TRUE (navActionKnown("lease"));        // P2-09
    ASSERT_TRUE (navActionKnown("guided_end"));   // P2-09
    ASSERT_TRUE (navActionKnown("upload"));       // P4B-09
    ASSERT_TRUE (navActionKnown("preflight"));    // P4B-09
    ASSERT_TRUE (navActionKnown("arm"));          // P4B-09
    ASSERT_FALSE(navActionKnown(""));
    ASSERT_FALSE(navActionKnown("bogus"));

    ASSERT_EQ(navActionDeadlineMs("load"),  30000);
    ASSERT_EQ(navActionDeadlineMs("check"), 30000);
    ASSERT_EQ(navActionDeadlineMs("goto"),  3000);
    ASSERT_EQ(navActionDeadlineMs("hold"),  3000);
    ASSERT_EQ(navActionDeadlineMs("upload_start"), 20000);   // P2-08
    ASSERT_EQ(navActionDeadlineMs("guided"),       5000);    // P2-09
    ASSERT_EQ(navActionDeadlineMs("mode"),         5000);    // P2-10
    ASSERT_EQ(navActionDeadlineMs("upload"),      30000);    // P4B-09
    // P4B-10: transfers scale with the item count past the base 20
    ASSERT_EQ(navActionDeadlineMs("upload_start", 10), 20000);
    ASSERT_EQ(navActionDeadlineMs("upload_start", 54), 37000);
    ASSERT_EQ(navActionDeadlineMs("load", 21),         30500);
    ASSERT_EQ(navActionDeadlineMs("goto", 100),         3000);
    ASSERT_EQ(navActionDeadlineMs("arm"),          8000);    // P4B-09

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

    // ---- P2-09 guided ----
    // lease / guided_end need only a + id
    ASSERT_TRUE(navActionValidate(Json_de{{"a","lease"},{"id",7}}).empty());
    ASSERT_TRUE(navActionValidate(Json_de{{"a","guided_end"},{"id",7}}).empty());
    ASSERT_FALSE(navActionValidate(Json_de{{"a","lease"}}).empty());   // no id

    Json_de gu = Json_de{{"a","guided"},{"id",30},{"k","orbit"},
        {"lat",30.0},{"lng",31.0},{"alt",50.0},{"r",30.0},
        {"max_s",60},{"lease_s",3},{"on_end",Json_de{{"seq",5}}}};
    ASSERT_TRUE(navActionValidate(gu).empty());

    Json_de g2 = gu; g2["k"] = "goto"; g2.erase("r");
    ASSERT_TRUE(navActionValidate(g2).empty());           // goto needs no r
    g2 = gu; g2.erase("r");
    ASSERT_FALSE(navActionValidate(g2).empty());          // orbit needs r > 0
    g2 = gu; g2["r"] = 0.0;
    ASSERT_FALSE(navActionValidate(g2).empty());
    g2 = gu; g2["k"] = "fly";
    ASSERT_FALSE(navActionValidate(g2).empty());          // bad k
    g2 = gu; g2.erase("lat");
    ASSERT_FALSE(navActionValidate(g2).empty());          // no lat
    g2 = gu; g2.erase("max_s");
    ASSERT_FALSE(navActionValidate(g2).empty());          // no max_s
    g2 = gu; g2["max_s"] = 0;
    ASSERT_FALSE(navActionValidate(g2).empty());          // max_s < 1
    g2 = gu; g2["max_s"] = 3601;
    ASSERT_FALSE(navActionValidate(g2).empty());          // max_s > 3600
    g2 = gu; g2["max_s"] = 3600;
    ASSERT_TRUE(navActionValidate(g2).empty());           // boundary ok
    g2 = gu; g2["lease_s"] = 0.5;
    ASSERT_FALSE(navActionValidate(g2).empty());          // lease_s < 1
    g2 = gu; g2.erase("lease_s");
    ASSERT_TRUE(navActionValidate(g2).empty());           // lease_s optional
    g2 = gu; g2.erase("on_end");
    ASSERT_FALSE(navActionValidate(g2).empty());          // no on_end
    g2 = gu; g2["on_end"] = "rtl";
    ASSERT_TRUE(navActionValidate(g2).empty());
    g2 = gu; g2["on_end"] = "hold";
    ASSERT_TRUE(navActionValidate(g2).empty());           // hold, max_s = 60
    g2 = gu; g2["on_end"] = "hold"; g2["max_s"] = 61;
    ASSERT_FALSE(navActionValidate(g2).empty());          // hold needs max<=60
    g2 = gu; g2["on_end"] = "land";
    ASSERT_FALSE(navActionValidate(g2).empty());          // bad on_end
    g2 = gu; g2["on_end"] = Json_de{{"seq", 0}};
    ASSERT_FALSE(navActionValidate(g2).empty());          // seq < 1
    g2 = gu; g2["on_end"] = 5;
    ASSERT_FALSE(navActionValidate(g2).empty());          // not obj|string

    // ---- P2-10 explicit mode ----
    ASSERT_TRUE(navActionValidate(Json_de{{"a","mode"},{"id",9},{"m","rtl"}}).empty());
    ASSERT_TRUE(navActionValidate(Json_de{{"a","mode"},{"id",9},{"m","land"}}).empty());
    ASSERT_TRUE(navActionValidate(Json_de{{"a","mode"},{"id",9},{"m","loiter"}}).empty());
    ASSERT_FALSE(navActionValidate(Json_de{{"a","mode"},{"id",9}}).empty());        // no m
    ASSERT_FALSE(navActionValidate(Json_de{{"a","mode"},{"id",9},{"m","auto"}}).empty());
    ASSERT_FALSE(navActionValidate(Json_de{{"a","mode"},{"id",9},{"m",2}}).empty());

    // ---- P4B-09 upload (load-only) ----
    Json_de upl = Json_de{{"a", "upload"}, {"id", 25},
        {"items", Json_de::array({
            makeItem(16, 3, {0,0,0,0, 30.0, 31.0, 50.0}),
            makeItem(22, 3, {0,0,0,0, 0.0, 0.0, 20.0})})}};
    ASSERT_TRUE(navActionValidate(upl).empty());
    Json_de upl_noitems = upl; upl_noitems.erase("items");
    ASSERT_FALSE(navActionValidate(upl_noitems).empty());         // no items
    Json_de upl_bad = upl; upl_bad["items"][0]["mv"] = Json_de::array({1,2});
    ASSERT_FALSE(navActionValidate(upl_bad).empty());             // bad item

    // ---- P4B-09 preflight ----
    ASSERT_TRUE(navActionValidate(Json_de{{"a","preflight"},{"id",26}}).empty());
    ASSERT_TRUE(navActionValidate(Json_de{{"a","preflight"},{"id",26},
                                          {"min_bat",75}}).empty());
    ASSERT_TRUE(navActionValidate(Json_de{{"a","preflight"},{"id",26},
                                          {"min_bat",0}}).empty());   // boundary
    ASSERT_FALSE(navActionValidate(Json_de{{"a","preflight"},{"id",26},
                                           {"min_bat",101}}).empty());
    ASSERT_FALSE(navActionValidate(Json_de{{"a","preflight"},{"id",26},
                                           {"min_bat",-5}}).empty());
    ASSERT_FALSE(navActionValidate(Json_de{{"a","preflight"},{"id",26},
                                           {"min_bat","x"}}).empty());

    // ---- P4B-09 arm (arm-only, never forced) ----
    ASSERT_TRUE(navActionValidate(Json_de{{"a","arm"},{"id",27}}).empty());
    ASSERT_TRUE(navActionValidate(Json_de{{"a","arm"},{"id",27},
                                          {"arm",true}}).empty());
    ASSERT_TRUE(navActionValidate(Json_de{{"a","arm"},{"id",27},
                                          {"force",false}}).empty()); // tolerated
    ASSERT_FALSE(navActionValidate(Json_de{{"a","arm"},{"id",27},
                                           {"force",true}}).empty()); // never force
    ASSERT_FALSE(navActionValidate(Json_de{{"a","arm"},{"id",27},
                                           {"arm",false}}).empty());  // no disarm
    ASSERT_FALSE(navActionValidate(Json_de{{"a","arm"},{"id",27},
                                           {"disarm",true}}).empty());
    ASSERT_FALSE(navActionValidate(Json_de{{"a","arm"},{"id",27},
                                           {"force","yes"}}).empty());// bad type

    std::cout << "passed" << std::endl;
    return true;
}


// ---- P2-09: the copter orbit generator -------------------------------

bool test_orbit_points_on_radius ()
{
    std::cout << "Testing: navOrbitPoint - every bearing on the radius..." << std::endl;

    const double clat = 30.0, clng = 31.0, r = 50.0;
    double lat, lng;
    for (double b = 0.0; b < 360.0; b += 15.0)
    {
        navOrbitPoint(clat, clng, r, b, lat, lng);
        // each point sits exactly radius metres from the centre
        const double d = navDistanceM(clat, clng, lat, lng);
        ASSERT_TRUE(std::fabs(d - r) < 0.05);
        // and bears `b` from the centre
        const double bb = navBearingDeg(clat, clng, lat, lng);
        double diff = std::fabs(bb - b);
        if (diff > 180.0) diff = 360.0 - diff;
        ASSERT_TRUE(diff < 0.01);
    }
    // bearing 0 = due north, 90 = due east (clockwise)
    navOrbitPoint(clat, clng, r, 0.0, lat, lng);
    ASSERT_TRUE(lat > clat);
    ASSERT_TRUE(std::fabs(lng - clng) < 1e-5);
    navOrbitPoint(clat, clng, r, 90.0, lat, lng);
    ASSERT_TRUE(lng > clng);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_orbit_target_lead_and_direction ()
{
    std::cout << "Testing: orbit target bearing - lead + clockwise..." << std::endl;

    // lead angle: speed*lead_s/r in radians, in degrees
    // 5 m/s * 2 s on r=50 -> 0.2 rad = 11.459 deg
    ASSERT_TRUE(std::fabs(navOrbitLeadDeg(50.0, 5.0, 2.0) - 11.4592) < 0.01);
    // doubles with speed, halves with radius
    ASSERT_TRUE(std::fabs(navOrbitLeadDeg(50.0, 10.0, 2.0) - 22.9183) < 0.01);
    ASSERT_TRUE(std::fabs(navOrbitLeadDeg(100.0, 5.0, 2.0) - 5.7296) < 0.01);
    ASSERT_EQ(navOrbitLeadDeg(0.0, 5.0, 2.0), 0.0);        // degenerate radius

    // vehicle due north of the centre (bearing 0): the streamed target
    // bears ~11.5 deg - ahead, i.e. clockwise
    double veh_lat, veh_lng;
    navOrbitPoint(30.0, 31.0, 50.0, 0.0, veh_lat, veh_lng);
    double tb = navOrbitTargetBearingDeg(30.0, 31.0, 50.0,
                                         veh_lat, veh_lng, 5.0, 2.0);
    ASSERT_TRUE(std::fabs(tb - 11.4592) < 0.05);

    // vehicle due east (bearing 90): target bears ~101.5 - still ahead
    navOrbitPoint(30.0, 31.0, 50.0, 90.0, veh_lat, veh_lng);
    tb = navOrbitTargetBearingDeg(30.0, 31.0, 50.0,
                                  veh_lat, veh_lng, 5.0, 2.0);
    ASSERT_TRUE(std::fabs(tb - 101.4592) < 0.05);

    // consecutive streamed targets advance clockwise: simulate 4 ticks
    double bearing = 0.0;
    double prev_lat, prev_lng, lat, lng;
    for (int i = 0; i < 4; ++i)
    {
        const double tb2 = navOrbitTargetBearingDeg(30.0, 31.0, 50.0,
                                                    veh_lat, veh_lng, 5.0, 2.0);
        navOrbitPoint(30.0, 31.0, 50.0, tb2, lat, lng);
        if (i > 0)
        {
            // the bearing of the new target exceeds the previous one
            const double db = navBearingDeg(30.0, 31.0, lat, lng) -
                              navBearingDeg(30.0, 31.0, prev_lat, prev_lng);
            ASSERT_TRUE(db > 0.0);
        }
        prev_lat = lat; prev_lng = lng;
        // the vehicle follows: next tick it sits on the old target
        veh_lat = lat; veh_lng = lng;
        bearing = tb2;
    }

    std::cout << "passed" << std::endl;
    return true;
}


// the lease/max/mode decision (drives the "why" field of e:"guided" ended)
bool test_guided_end_reason ()
{
    std::cout << "Testing: navGuidedEndReason - mode/lease/max..." << std::endl;

    // before GUIDED is ever seen, a non-guided mode is NOT an end
    ASSERT_TRUE(navGuidedEndReason(1000, 4000, 60000, false, false) == nullptr);
    // alive: inside both deadlines and still in GUIDED
    ASSERT_TRUE(navGuidedEndReason(3000, 4000, 60000, true, true) == nullptr);
    // lease expiry
    const char* w = navGuidedEndReason(4001, 4000, 60000, true, true);
    ASSERT_TRUE(w != nullptr && std::string(w) == "lease");
    // max expiry
    w = navGuidedEndReason(60001, 80000, 60000, true, true);
    ASSERT_TRUE(w != nullptr && std::string(w) == "max");
    // pilot mode change wins over lease/max expiry
    w = navGuidedEndReason(70000, 4000, 60000, true, false);
    ASSERT_TRUE(w != nullptr && std::string(w) == "mode");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_load_block_reason ()
{
    std::cout << "Testing: load allowed per mode / DE-Pilot ownership..." << std::endl;
    // AUTO: the FC flies the mission table - always refused
    ASSERT_TRUE(!navLoadBlockReason(true, false, false).empty());
    // plain GUIDED / any other mode, nothing executing: allowed
    ASSERT_TRUE(navLoadBlockReason(false, false, false).empty());
    // DE-Pilot active - DE flies the drone, whatever the AP mode: refused
    ASSERT_TRUE(!navLoadBlockReason(false, false, true).empty());
    // a guided plan behaviour still starting: refused
    ASSERT_TRUE(!navLoadBlockReason(false, true, false).empty());
    std::cout << "passed" << std::endl;
    return true;
}


// ---- P4B-09: the launch preflight decision ---------------------------

static NavPreflightInput goodPreflight ()
{
    NavPreflightInput in;
    in.fcb_link     = true;
    in.ready_to_arm = true;
    in.gps_fix      = 5;             // 3D + dgps
    in.ekf_flags    = NAV_EKF_VELOCITY | NAV_EKF_POS_HORIZ | NAV_EKF_POS_VERT;
    in.bat_pct      = 80;
    in.min_bat      = 60;
    in.home_set     = true;
    return in;
}

static bool hasReason (const std::vector<std::string>& reasons,
                       const std::string& r)
{
    for (const std::string& s : reasons)
        if (s == r) return true;
    return false;
}

bool test_preflight_reasons ()
{
    std::cout << "Testing: navPreflightReasons (all pass / each reason)..." << std::endl;

    // all pass -> cleared to arm
    ASSERT_TRUE(navPreflightReasons(goodPreflight()).empty());

    // each single failure -> exactly its reason
    NavPreflightInput in;
    in = goodPreflight(); in.fcb_link = false;
    ASSERT_EQ(navPreflightReasons(in).size(), (size_t) 1);
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "fcb link down"));

    in = goodPreflight(); in.armed = true;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "vehicle already armed"));
    in = goodPreflight(); in.flying = true;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "vehicle flying"));
    in = goodPreflight(); in.ready_to_arm = false;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "prearm checks failing"));
    in = goodPreflight(); in.gps_fix = 2;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "gps fix < 3D"));

    // EKF: each group reports its own reason
    in = goodPreflight(); in.ekf_flags &= ~NAV_EKF_VELOCITY;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "ekf velocity"));
    in = goodPreflight(); in.ekf_flags &= ~NAV_EKF_POS_HORIZ;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "ekf pos horiz"));
    in = goodPreflight(); in.ekf_flags &= ~NAV_EKF_POS_VERT;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "ekf pos vert"));
    // a report that never arrived (flags still 0) is not a defect
    in = goodPreflight(); in.ekf_flags = 0;
    ASSERT_TRUE(navPreflightReasons(in).empty());
    // a report with only attitude set fails all three groups
    in = goodPreflight(); in.ekf_flags = 1u;   // MAV_ESTIMATOR_ATTITUDE
    const std::vector<std::string> ekf_r = navPreflightReasons(in);
    ASSERT_TRUE(hasReason(ekf_r, "ekf velocity"));
    ASSERT_TRUE(hasReason(ekf_r, "ekf pos horiz"));
    ASSERT_TRUE(hasReason(ekf_r, "ekf pos vert"));

    in = goodPreflight(); in.bat_pct = -1;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "battery level unknown"));
    in = goodPreflight(); in.bat_pct = 59;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "battery below launch_min_bat"));
    in = goodPreflight(); in.bat_pct = 60;   // boundary: bat == min_bat passes
    ASSERT_TRUE(navPreflightReasons(in).empty());
    in = goodPreflight(); in.min_bat = 90;   // the op raised the threshold
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "battery below launch_min_bat"));

    in = goodPreflight(); in.home_set = false;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "home not set"));
    in = goodPreflight(); in.depilot_operator = true;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "depilot active"));
    in = goodPreflight(); in.guided_behaviour = true;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "a guided plan behaviour is running"));
    in = goodPreflight(); in.mission_transfer = true;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "mission transfer in progress"));

    // multiple failures: all reasons, in check order
    const std::vector<std::string> all = navPreflightReasons(NavPreflightInput());
    ASSERT_EQ(all.size(), (size_t) 5);
    ASSERT_EQ(all[0], "fcb link down");
    ASSERT_EQ(all[1], "prearm checks failing");
    ASSERT_EQ(all[2], "gps fix < 3D");
    ASSERT_EQ(all[3], "battery level unknown");
    ASSERT_EQ(all[4], "home not set");
    // armed/flying are the only defaults that pass
    in = NavPreflightInput(); in.armed = true; in.flying = true;
    in.depilot_operator = true; in.guided_behaviour = true;
    in.mission_transfer = true;
    const std::vector<std::string> multi = navPreflightReasons(in);
    ASSERT_TRUE(hasReason(multi, "vehicle already armed"));
    ASSERT_TRUE(hasReason(multi, "vehicle flying"));
    ASSERT_TRUE(hasReason(multi, "depilot active"));
    ASSERT_TRUE(hasReason(multi, "a guided plan behaviour is running"));
    ASSERT_TRUE(hasReason(multi, "mission transfer in progress"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_preflight_failsafe ()
{
    std::cout << "Testing: failsafe params (D4 refuse / warn)..." << std::endl;

    // FS_GCS_ENABLE=0 refuses the launch - no mission backstop
    NavPreflightInput in = goodPreflight();
    in.fs_gcs = 0;
    ASSERT_TRUE(hasReason(navPreflightReasons(in), "gcs failsafe disabled"));

    // enabled -> no reason, no warn
    in = goodPreflight(); in.fs_gcs = 1;
    in.fs_thr = 1; in.fs_batt_low = 2; in.fs_batt_crt = 5;
    ASSERT_TRUE(navPreflightReasons(in).empty());
    ASSERT_TRUE(navPreflightWarns(in).empty());

    // the param never arrived -> warn, do not refuse
    in = goodPreflight(); in.fs_gcs = -1;
    ASSERT_TRUE(navPreflightReasons(in).empty());
    ASSERT_TRUE(hasReason(navPreflightWarns(in), "gcs failsafe not verified"));

    // rc failsafe off -> warn
    in = goodPreflight(); in.fs_gcs = 1; in.fs_thr = 0;
    ASSERT_TRUE(hasReason(navPreflightWarns(in), "rc failsafe disabled"));

    // no battery failsafe action at all -> warn
    in = goodPreflight(); in.fs_gcs = 1;
    in.fs_batt_low = 0; in.fs_batt_crt = 0;
    ASSERT_TRUE(hasReason(navPreflightWarns(in), "battery failsafe disabled"));

    // one battery action still configured -> no warn
    in = goodPreflight(); in.fs_gcs = 1;
    in.fs_batt_low = 2; in.fs_batt_crt = 0;
    ASSERT_TRUE(navPreflightWarns(in).empty());
    in.fs_batt_low = 0; in.fs_batt_crt = 4;
    ASSERT_TRUE(navPreflightWarns(in).empty());

    std::cout << "passed" << std::endl;
    return true;
}


bool test_total_watch ()
{
    std::cout << "Testing: MISSION_CURRENT.total watcher..." << std::endl;
    NavTotalWatch w;
    const uint64_t S = 1000000ULL;
    ASSERT_TRUE(!navTotalWatchStep(w, true, 23, false, 0));   // first sight learns
    ASSERT_TRUE(!navTotalWatchStep(w, true, 23, false, 1 * S));
    // our own write: relearn, never external
    ASSERT_TRUE(!navTotalWatchStep(w, true, 8, true, 2 * S));
    ASSERT_TRUE(!navTotalWatchStep(w, true, 8, false, 3 * S));
    // another GCS uploads: the count grows during the upload...
    ASSERT_TRUE(!navTotalWatchStep(w, true, 3, false, 10 * S));
    ASSERT_TRUE(!navTotalWatchStep(w, true, 5, false, 10 * S + S / 2));
    ASSERT_TRUE(!navTotalWatchStep(w, true, 7, false, 11 * S));
    ASSERT_TRUE(!navTotalWatchStep(w, true, 7, false, 12 * S)); // stable 1 s: not yet
    ASSERT_TRUE(navTotalWatchStep(w, true, 7, false, 13 * S));  // stable 2 s: external
    ASSERT_TRUE(!navTotalWatchStep(w, true, 7, false, 14 * S)); // reported once
    // a blip back to the known count cancels a pending change
    ASSERT_TRUE(!navTotalWatchStep(w, true, 9, false, 20 * S));
    ASSERT_TRUE(!navTotalWatchStep(w, true, 7, false, 21 * S));
    ASSERT_TRUE(!navTotalWatchStep(w, true, 7, false, 30 * S));
    std::cout << "passed" << std::endl;
    return true;
}


bool test_total_watch_unseen ()
{
    std::cout << "Testing: TASK-14 total watcher - the zeroed struct..." << std::endl;
    const uint64_t S = 1000000ULL;
    NavTotalWatch w;
    // a fresh process feeds the memset-zero struct until the first real
    // MISSION_CURRENT: nothing is learned, nothing can fire
    for (int i = 0; i < 10; ++i)
        ASSERT_TRUE(!navTotalWatchStep(w, false, 0, false, i * S));
    // the first real report (total N on a loaded FC) is what gets learned
    ASSERT_TRUE(!navTotalWatchStep(w, true, 7, false, 11 * S));
    // N holding past stable_us is not an external change
    ASSERT_TRUE(!navTotalWatchStep(w, true, 7, false, 14 * S));
    ASSERT_TRUE(!navTotalWatchStep(w, true, 7, false, 30 * S));
    // a later genuine count change still fires
    ASSERT_TRUE(!navTotalWatchStep(w, true, 9, false, 40 * S));
    ASSERT_TRUE(!navTotalWatchStep(w, true, 9, false, 41 * S));
    ASSERT_TRUE(navTotalWatchStep(w, true, 9, false, 43 * S));
    std::cout << "passed" << std::endl;
    return true;
}


bool test_mode_status_gate ()
{
    std::cout << "Testing: TASK-13 mode status gate..." << std::endl;
    NavModeGate g;
    // no FC heartbeat yet: nothing may leave, whatever the tuple holds
    ASSERT_FALSE(navModeStatusReady(false));
    ASSERT_TRUE (navModeStatusReady(true));
    ASSERT_FALSE(navModeStatusDue(g, false, 0, 0, 0, 0, 0));
    ASSERT_FALSE(navModeStatusDue(g, false, 10, 1, 1, 0, 0));
    // the first post-heartbeat tick sends exactly one snapshot...
    ASSERT_TRUE (navModeStatusDue(g, true, 10, 1, 1, 0, 0));
    ASSERT_FALSE(navModeStatusDue(g, true, 10, 1, 1, 0, 0));  // same tuple: quiet
    // ...and real changes still report
    ASSERT_TRUE (navModeStatusDue(g, true, 10, 0, 0, 0, 0));
    // an off-tick report (registration ack, hello probe) is recorded so
    // the tick does not send it again
    navModeStatusSent(g, 4, 1, 1, 1, 5);
    ASSERT_FALSE(navModeStatusDue(g, true, 4, 1, 1, 1, 5));
    std::cout << "passed" << std::endl;
    return true;
}


// ---- P4B-11: the owned copter hold (DE-Pilot op 5) -------------------

bool test_depilot_plan_owned_and_dp_flag ()
{
    std::cout << "Testing: navDePilotPlanOwned / navDpFlag (op 5)..." << std::endl;

    // plan-owned: 4 guided behaviour, 5 mission hold
    ASSERT_TRUE (navDePilotPlanOwned(4));
    ASSERT_TRUE (navDePilotPlanOwned(5));
    ASSERT_FALSE(navDePilotPlanOwned(0));   // disabled
    ASSERT_FALSE(navDePilotPlanOwned(1));   // operator change altitude
    ASSERT_FALSE(navDePilotPlanOwned(2));   // operator stabilization
    ASSERT_FALSE(navDePilotPlanOwned(3));   // operator tracking
    ASSERT_FALSE(navDePilotPlanOwned(999)); // idle

    // dp excludes only op 5 - an old de_comm reads a hold as plain GUIDED
    ASSERT_TRUE (navDpFlag(true, 1));
    ASSERT_TRUE (navDpFlag(true, 4));
    ASSERT_FALSE(navDpFlag(true, 5));
    ASSERT_FALSE(navDpFlag(false, 4));      // inactive -> false regardless

    std::cout << "passed" << std::endl;
    return true;
}


bool test_hold_end_reason ()
{
    std::cout << "Testing: navHoldEndReason - mode > depilot > gcs..." << std::endl;

    // holding, nothing happened: keep holding
    ASSERT_TRUE(navHoldEndReason(true, true, false) == nullptr);

    // a GCS redirect while still in GUIDED under op 5
    const char* w = navHoldEndReason(true, true, true);
    ASSERT_TRUE(w != nullptr && std::string(w) == "gcs");

    // the operator took DE-Pilot to another op / disabled it
    w = navHoldEndReason(true, false, false);
    ASSERT_TRUE(w != nullptr && std::string(w) == "depilot");
    // depilot wins over a gcs input seen on the same tick
    w = navHoldEndReason(true, false, true);
    ASSERT_TRUE(w != nullptr && std::string(w) == "depilot");

    // the FC left GUIDED (pilot switch, GCS mode button, failsafe):
    // mode wins over everything - never re-command after it
    w = navHoldEndReason(false, true, true);
    ASSERT_TRUE(w != nullptr && std::string(w) == "mode");
    w = navHoldEndReason(false, false, false);
    ASSERT_TRUE(w != nullptr && std::string(w) == "mode");

    std::cout << "passed" << std::endl;
    return true;
}


bool test_hold_target_alt ()
{
    std::cout << "Testing: navHoldTargetAlt - pin at the REQUESTED alt..." << std::endl;

    // P4B-10 regression (82 -> 75 m): the hold was requested at 82 m but
    // GUIDED confirmed only once the copter had sunk to 75 m. The pin
    // must be 82 - today's enterHold pins relative_alt at call time
    ASSERT_TRUE(std::fabs(navHoldTargetAlt(82.0, 75.0) - 82.0) < 1e-9);
    // same altitude: no-op change
    ASSERT_TRUE(std::fabs(navHoldTargetAlt(30.0, 30.0) - 30.0) < 1e-9);
    // climbing into the confirm still pins the request
    ASSERT_TRUE(std::fabs(navHoldTargetAlt(50.0, 55.0) - 50.0) < 1e-9);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_hold_repin_due ()
{
    std::cout << "Testing: navHoldRepinDue - settled or 3 s..." << std::endl;

    // vehicle still moving fast, young confirm: no re-pin
    ASSERT_FALSE(navHoldRepinDue(5.0,  500, false));
    // at rest: re-pin now (whatever the age)
    ASSERT_TRUE (navHoldRepinDue(0.49, 500, false));
    ASSERT_TRUE (navHoldRepinDue(0.0,    10, false));
    // 3 s elapsed while still drifting: re-pin anyway
    ASSERT_TRUE (navHoldRepinDue(5.0, 3000, false));
    ASSERT_TRUE (navHoldRepinDue(5.0, 4000, false));
    // only once: a second re-pin never fires
    ASSERT_FALSE(navHoldRepinDue(0.0, 5000, true));
    ASSERT_FALSE(navHoldRepinDue(5.0, 5000, true));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_upload_start_takeover ()
{
    std::cout << "Testing: navUploadStartTakeover - phases 0-2 abort..." << std::endl;

    // phases 0 (hold), 1 (writing), 2 (readback): a takeover aborts the
    // action WITHOUT the fail policy and phase 3 is never entered
    for (int phase = 0; phase <= 2; ++phase)
    {
        ASSERT_TRUE (navUploadStartTakeover(phase, "mode"));
        ASSERT_TRUE (navUploadStartTakeover(phase, "depilot"));
        ASSERT_TRUE (navUploadStartTakeover(phase, "gcs"));
        ASSERT_FALSE(navUploadStartTakeover(phase, "cmd"));     // own exit
        ASSERT_FALSE(navUploadStartTakeover(phase, "timeout")); // unrelated
    }
    // phase 3 (AUTO engage) and beyond: the action is past the hold -
    // a hold end there is handled elsewhere
    ASSERT_FALSE(navUploadStartTakeover(3, "gcs"));
    ASSERT_FALSE(navUploadStartTakeover(-1, "gcs"));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_mission_transfer_busy ()
{
    std::cout << "Testing: navMissionTransferBusy - transfer windows..." << std::endl;

    // BUG-P4B11: a guided MISSION_ITEM_INT sent while a window is open
    // gets a MISSION_ACK the waypoint manager mistakes for the
    // transfer's own ACK - the upload starves
    ASSERT_TRUE (navMissionTransferBusy(NavActionKind::LOAD,  0));
    ASSERT_TRUE (navMissionTransferBusy(NavActionKind::LOAD,  1));
    ASSERT_TRUE (navMissionTransferBusy(NavActionKind::CHECK, 0));
    ASSERT_TRUE (navMissionTransferBusy(NavActionKind::CHECK, 1));
    // UPLOAD_START: the hold wait (0) precedes the write immediately, so
    // a pin sent there can still land its ACK inside the write window
    ASSERT_TRUE (navMissionTransferBusy(NavActionKind::UPLOAD_START, 0));
    ASSERT_TRUE (navMissionTransferBusy(NavActionKind::UPLOAD_START, 1));
    ASSERT_TRUE (navMissionTransferBusy(NavActionKind::UPLOAD_START, 2));
    // phase 3 (AUTO engage): the transfer is over - pins are free again
    ASSERT_FALSE(navMissionTransferBusy(NavActionKind::UPLOAD_START, 3));
    // no transfer carried by these actions
    ASSERT_FALSE(navMissionTransferBusy(NavActionKind::HOLD,   0));
    ASSERT_FALSE(navMissionTransferBusy(NavActionKind::GOTO,   0));
    ASSERT_FALSE(navMissionTransferBusy(NavActionKind::GUIDED, 0));
    ASSERT_FALSE(navMissionTransferBusy(NavActionKind::MODE,   0));
    ASSERT_FALSE(navMissionTransferBusy(NavActionKind::ARM,    0));
    ASSERT_FALSE(navMissionTransferBusy(NavActionKind::NONE,   0));

    std::cout << "passed" << std::endl;
    return true;
}


// ---- MP-0432 (D5/B3 OD-2): the owned hold's bounded exit -------------

bool test_hold_bound ()
{
    std::cout << "Testing: navHoldBoundReasons/Warns - D5 bounded exit..."
              << std::endl;

    // fully armed: FC failsafe to RTL + comm-loss failsafe -> allowed,
    // no warn
    NavHoldBoundInput in {1, true};
    ASSERT_TRUE(navHoldBoundReasons(in).empty());
    ASSERT_TRUE(navHoldBoundWarns(in).empty());

    // every RTL-capable FS_GCS_ENABLE action counts as an RTL exit
    for (const int v : {1, 2, 3, 6})
    {
        in = {v, true};
        ASSERT_TRUE(navHoldBoundReasons(in).empty());
        ASSERT_TRUE(navHoldBoundWarns(in).empty());
    }
    // land/brake exits are bounded but not rtl -> allowed with a warn
    for (const int v : {4, 5, 7})
    {
        in = {v, true};
        ASSERT_TRUE(navHoldBoundReasons(in).empty());
        ASSERT_TRUE(hasReason(navHoldBoundWarns(in),
                              "gcs failsafe exit is not rtl"));
    }
    // a disabled FC failsafe refuses the hold outright - nothing on the
    // FC would end it once de_mavlink goes silent
    in = {0, true};
    ASSERT_TRUE(hasReason(navHoldBoundReasons(in),
                          "gcs failsafe disabled - no bounded exit"));
    in = {0, false};
    ASSERT_TRUE(hasReason(navHoldBoundReasons(in),
                          "gcs failsafe disabled - no bounded exit"));
    // params not read yet -> warn, do not refuse (preflight precedent)
    in = {-1, true};
    ASSERT_TRUE(navHoldBoundReasons(in).empty());
    ASSERT_TRUE(hasReason(navHoldBoundWarns(in),
                          "gcs failsafe not verified"));
    // the case-1 bound: no comm-loss failsafe -> warn, the hold still
    // carries its FC-side exit
    in = {1, false};
    ASSERT_TRUE(navHoldBoundReasons(in).empty());
    ASSERT_TRUE(hasReason(navHoldBoundWarns(in),
                          "comm-loss failsafe off - a dead de_comm "
                          "leaves the hold unbounded"));

    std::cout << "passed" << std::endl;
    return true;
}


// ---- DE-0190: a refused owned hold is a rejection, not an ok ---------

bool test_hold_entry_reply ()
{
    std::cout << "Testing: navHoldEntryReply - DE-0190 refused hold..."
              << std::endl;

    // copter already in GUIDED, bound gate refuses (FS_GCS_ENABLE=0):
    // the reply carries the refusal text, not an ok
    ASSERT_EQ(navHoldEntryReply(false, true,
                                "gcs failsafe disabled - no bounded exit",
                                "no hold mode for this vehicle type"),
              "gcs failsafe disabled - no bounded exit");
    // doMode hold path, same refusal: the denial text wins over the
    // mode-shaped fallback
    ASSERT_EQ(navHoldEntryReply(false, true,
                                "gcs failsafe disabled - no bounded exit",
                                "mode 'loiter' unsupported on this vehicle"),
              "gcs failsafe disabled - no bounded exit");
    // refused without a recorded reason: the caller's fallback text
    ASSERT_EQ(navHoldEntryReply(false, true, "",
                                "no hold mode for this vehicle type"),
              "no hold mode for this vehicle type");
    // hold entered: empty reply - the caller finishes ok
    ASSERT_TRUE(navHoldEntryReply(true, true, "", "x").empty());
    ASSERT_TRUE(navHoldEntryReply(true, true, "stale", "x").empty());

    // DE-0191: a hold was refused earlier, now a non-hold mode (rtl/land)
    // fails - the reply is the mode text, not the stale hold refusal
    ASSERT_EQ(navHoldEntryReply(false, false,
                                "gcs failsafe disabled - no bounded exit",
                                "mode 'rtl' unsupported on this vehicle"),
              "mode 'rtl' unsupported on this vehicle");
    ASSERT_EQ(navHoldEntryReply(false, false,
                                "gcs failsafe disabled - no bounded exit",
                                "mode 'land' unsupported on this vehicle"),
              "mode 'land' unsupported on this vehicle");
    // a hold failure still reports its own recorded refusal
    ASSERT_EQ(navHoldEntryReply(false, true,
                                "gcs failsafe disabled - no bounded exit",
                                "mode 'loiter' unsupported on this vehicle"),
              "gcs failsafe disabled - no bounded exit");

    std::cout << "passed" << std::endl;
    return true;
}

// DE-0193: the hello's "fs" snapshot decides whether a fresh hello is
// due - the param list landing, or an operator editing FS_GCS_ENABLE
bool test_hello_fs_due ()
{
    std::cout << "Testing: navHelloFsDue - DE-0193 hello refresh..."
              << std::endl;

    // params still not in: fs_now is null, never due
    ASSERT_FALSE(navHelloFsDue(Json_de(nullptr), Json_de(nullptr)));

    // the param list lands: null -> object, a hello is due
    ASSERT_TRUE(navHelloFsDue(Json_de(nullptr),
                              Json_de({{"gcs", 1}, {"thr", 1}})));

    // the same snapshot went out: no resend
    ASSERT_FALSE(navHelloFsDue(Json_de({{"gcs", 1}, {"thr", 1}}),
                               Json_de({{"gcs", 1}, {"thr", 1}})));

    // FS_GCS_ENABLE flips after connect: a new hello is due
    ASSERT_TRUE(navHelloFsDue(Json_de({{"gcs", 1}, {"thr", 1}}),
                              Json_de({{"gcs", 0}, {"thr", 1}})));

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
    RUN_TEST(test_orbit_points_on_radius);
    RUN_TEST(test_orbit_target_lead_and_direction);
    RUN_TEST(test_guided_end_reason);
    RUN_TEST(test_load_block_reason);
    RUN_TEST(test_preflight_reasons);
    RUN_TEST(test_preflight_failsafe);
    RUN_TEST(test_total_watch);
    // TASK-14: the memset-zero MISSION_CURRENT is never learned
    RUN_TEST(test_total_watch_unseen);
    // TASK-13: no "mode" status before the first FC heartbeat
    RUN_TEST(test_mode_status_gate);
    // P4B-11: the owned copter hold
    RUN_TEST(test_depilot_plan_owned_and_dp_flag);
    RUN_TEST(test_hold_end_reason);
    RUN_TEST(test_hold_target_alt);
    RUN_TEST(test_hold_repin_due);
    RUN_TEST(test_upload_start_takeover);
    // BUG-P4B11: hold pins are deferred while a mission transfer is open
    RUN_TEST(test_mission_transfer_busy);
    // MP-0432 (D5): an owned hold only starts with a bounded exit armed
    RUN_TEST(test_hold_bound);
    // DE-0190: a refused owned hold rejects, it does not reply ok
    RUN_TEST(test_hold_entry_reply);
    // DE-0193: a failsafe param change sends a fresh hello
    RUN_TEST(test_hello_fs_due);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
