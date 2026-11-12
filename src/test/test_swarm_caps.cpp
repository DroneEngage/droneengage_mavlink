/**
 * @file test_swarm_caps.cpp
 * @brief MV-0028: the "swarm" surface - the de.cap/1 advert validates,
 *        make/follow param checks reject bad formations and follow modes,
 *        and swarmInvokeToMs folds invoke params into the wire "ms" the
 *        legacy 1054/1056 handlers consume (defaults, conditionals).
 */

#include <iostream>

#include "../swarm/swarm_caps.hpp"
#include "../de_common/de_databus/cap_schema.hpp"

using namespace de::fcb::swarm;

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::cerr << "FAIL: " << msg << std::endl; ++failures; } } while(0)

static Json_de advertJson ()
{
    return swarmBuildAdvert("7.5.11");
}

static std::vector<std::string> checkParams (const char* act, const Json_de& with, Json_de& filled)
{
    const Json_de advert = advertJson();
    const Json_de params_schema = advert["actions"][act]["params"];
    return de::comm::capCheckParams(params_schema, with, filled);
}

static void testAdvert ()
{
    const Json_de advert = advertJson();

    std::string err;
    CHECK(de::comm::capValidateAdvert(advert, err),
          "advert validates (" + err + ")");
    CHECK(advert.value("schema", "") == "de.cap/1", "schema de.cap/1");
    CHECK(advert.value("ns", "") == SWARM_CAP_NS, "ns swarm");
    CHECK(advert.value("module", "") == "droneengage_mavlink",
          "module droneengage_mavlink");

    CHECK(advert["actions"].contains(SWARM_CAP_ACTION_MAKE), "action make");
    CHECK(advert["actions"].contains(SWARM_CAP_ACTION_FOLLOW), "action follow");

    CHECK(advert["state"].contains(SWARM_CAP_STATE_LEADER_FORMATION)
       && advert["state"].contains(SWARM_CAP_STATE_FOLLOWER_FORMATION)
       && advert["state"].contains(SWARM_CAP_STATE_LEADER)
       && advert["state"].contains(SWARM_CAP_STATE_FOLLOWER_INDEX)
       && advert["state"].contains(SWARM_CAP_STATE_FOLLOWER_COUNT),
          "state keys present");
}

static void testMakeParams ()
{
    Json_de filled;

    CHECK(checkParams("make", {{"a", 2}}, filled).empty(), "make {a:2} ok");

    CHECK(!checkParams("make", Json_de::object(), filled).empty(),
          "make {} refused (a required)");
    CHECK(!checkParams("make", {{"a", 5}}, filled).empty(),
          "make {a:5} refused (formation > 4)");
    CHECK(!checkParams("make", {{"a", -1}}, filled).empty(),
          "make {a:-1} refused (formation < 0)");
    CHECK(!checkParams("make", {{"a", "x"}}, filled).empty(),
          "make {a:string} refused");
    CHECK(!checkParams("make", {{"a", 2}, {"b", 123}}, filled).empty(),
          "make {b:int} refused");
    CHECK(!checkParams("make", {{"a", 2}, {"junk", 1}}, filled).empty(),
          "make unknown param refused");

    CHECK(checkParams("make", {{"a", 2}, {"b", "P2"}, {"h", 50}, {"v", 30}},
                      filled).empty(),
          "make {a,b,h,v} ok");
    CHECK(filled.value("h", 0) == 50 && filled.value("v", 0) == 30,
          "make h/v kept");
}

static void testFollowParams ()
{
    Json_de filled;

    CHECK(checkParams("follow", {{"f", 1}}, filled).empty(), "follow {f:1} ok");
    CHECK(checkParams("follow", {{"f", 2}}, filled).empty(), "follow {f:2} ok");
    CHECK(checkParams("follow", {{"f", 3}}, filled).empty(), "follow {f:3} ok");

    CHECK(!checkParams("follow", Json_de::object(), filled).empty(),
          "follow {} refused (f required)");
    CHECK(!checkParams("follow", {{"f", 0}}, filled).empty(),
          "follow {f:0} refused (mode < 1)");
    CHECK(!checkParams("follow", {{"f", 4}}, filled).empty(),
          "follow {f:4} refused (mode > 3)");
    CHECK(!checkParams("follow", {{"f", "x"}}, filled).empty(),
          "follow {f:string} refused");

    CHECK(checkParams("follow", {{"f", 1}, {"a", -1}}, filled).empty(),
          "follow {f:1,a:-1} ok");
    CHECK(!checkParams("follow", {{"f", 1}, {"a", -2}}, filled).empty(),
          "follow {a:-2} refused (slot < -1)");
    CHECK(!checkParams("follow", {{"f", 3}, {"d", 5}}, filled).empty(),
          "follow {d:5} refused (formation > 4)");
    CHECK(checkParams("follow",
                      {{"f", 1}, {"a", -1}, {"b", "L1"}, {"c", "P9"},
                       {"d", 2}, {"h", 40}, {"v", 20}}, filled).empty(),
          "follow full params ok");
}

static void testInvokeToMsMake ()
{
    Json_de ms;
    std::string err;

    CHECK(swarmInvokeToMs(SWARM_CAP_ACTION_MAKE, {{"a", 2}}, "P1", ms, err),
          "make maps");
    CHECK(ms.value("a", -9) == 2 && ms.value("b", "") == "P1",
          "make b defaults to own party id");
    CHECK(!ms.contains("h") && !ms.contains("v"), "make h/v absent");

    CHECK(swarmInvokeToMs(SWARM_CAP_ACTION_MAKE,
                          {{"a", 0}, {"b", "P2"}, {"h", 50}, {"v", 30}},
                          "P1", ms, err),
          "make with b/h/v maps");
    CHECK(ms.value("b", "") == "P2" && ms.value("h", 0) == 50
          && ms.value("v", 0) == 30, "make keeps b/h/v");

    CHECK(!swarmInvokeToMs(SWARM_CAP_ACTION_MAKE, Json_de::object(), "P1",
                         ms, err),
          "make without a refused: " + err);
}

static void testInvokeToMsFollow ()
{
    Json_de ms;
    std::string err;

    CHECK(swarmInvokeToMs(SWARM_CAP_ACTION_FOLLOW,
                          {{"f", 1}, {"a", -1}, {"b", "L1"}}, "P1", ms, err),
          "follow f=1 maps");
    CHECK(ms.value("f", 0) == 1 && ms.value("a", 9) == -1
          && ms.value("b", "") == "L1" && ms.value("c", "") == "P1",
          "follow c defaults to own party id");

    CHECK(swarmInvokeToMs(SWARM_CAP_ACTION_FOLLOW,
                          {{"f", 1}, {"a", 3}, {"b", "L1"}, {"c", "P9"},
                           {"d", 2}, {"h", 40}, {"v", 20}}, "P1", ms, err),
          "follow full maps");
    CHECK(ms.value("c", "") == "P9" && ms.value("d", 0) == 2
          && ms.value("h", 0) == 40 && ms.value("v", 0) == 20,
          "follow keeps c/d/h/v");

    CHECK(!swarmInvokeToMs(SWARM_CAP_ACTION_FOLLOW, {{"f", 1}, {"a", -1}},
                         "P1", ms, err),
          "follow f=1 without b refused: " + err);
    CHECK(!swarmInvokeToMs(SWARM_CAP_ACTION_FOLLOW, {{"f", 1}, {"b", "L1"}},
                         "P1", ms, err),
          "follow f=1 without a refused: " + err);
    CHECK(!swarmInvokeToMs(SWARM_CAP_ACTION_FOLLOW,
                          {{"f", 1}, {"a", -1}, {"b", ""}}, "P1", ms, err),
          "follow f=1 empty b refused: " + err);

    CHECK(swarmInvokeToMs(SWARM_CAP_ACTION_FOLLOW, {{"f", 2}}, "P1", ms, err),
          "unfollow maps without a/b");
    CHECK(ms.value("f", 0) == 2 && ms.value("c", "") == "P1"
          && !ms.contains("a") && !ms.contains("b"),
          "unfollow ms carries f/c only");

    CHECK(swarmInvokeToMs(SWARM_CAP_ACTION_FOLLOW,
                          {{"f", 2}, {"b", "L1"}}, "P1", ms, err),
          "unfollow keeps an explicit b");
    CHECK(ms.value("b", "") == "L1", "unfollow b kept");

    CHECK(swarmInvokeToMs(SWARM_CAP_ACTION_FOLLOW,
                          {{"f", 3}, {"d", 2}}, "P1", ms, err),
          "change formation maps");
    CHECK(ms.value("f", 0) == 3 && ms.value("d", 0) == 2
          && ms.value("c", "") == "P1", "change formation ms");

    CHECK(!swarmInvokeToMs("bogus", Json_de::object(), "P1", ms, err),
          "unknown action refused: " + err);
}

static void testStateJson ()
{
    const Json_de s = swarmStateJson(2, 3, "L1", 0, 4);
    CHECK(s.value(SWARM_CAP_STATE_LEADER_FORMATION, -1) == 2
       && s.value(SWARM_CAP_STATE_FOLLOWER_FORMATION, -1) == 3
       && s.value(SWARM_CAP_STATE_LEADER, "") == "L1"
       && s.value(SWARM_CAP_STATE_FOLLOWER_INDEX, -1) == 0
       && s.value(SWARM_CAP_STATE_FOLLOWER_COUNT, -1) == 4,
          "state json carries the five keys");
}

int main ()
{
    testAdvert();
    testMakeParams();
    testFollowParams();
    testInvokeToMsMake();
    testInvokeToMsFollow();
    testStateJson();

    if (failures == 0)
    {
        std::cout << "test_swarm_caps: all checks passed" << std::endl;
        return 0;
    }
    std::cerr << "test_swarm_caps: " << failures << " failure(s)" << std::endl;
    return 1;
}
