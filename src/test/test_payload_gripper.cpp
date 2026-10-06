/**
 * @file test_payload_gripper.cpp
 * @brief TASK-P3-05 FC gripper provider: COMMAND_ACK waiter (accepted,
 *        rejected, other command ignored, IN_PROGRESS not final, timeout,
 *        ack before wait) and the ns "payload" advert against de.cap/1.
 *        TASK-EV-PAY Part B: "payload_bays" parsing, the per-bay advert
 *        shape (frozen fields byte-equal) and bay resolution errors.
 */

#include <chrono>
#include <iostream>
#include <thread>

#include "../payload/ack_waiter.hpp"
#include "../payload/gripper_advert.hpp"
#include "../de_common/de_databus/cap_schema.hpp"

using namespace de::fcb::payload;
using namespace std::chrono;

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::cerr << "FAIL: " << msg << std::endl; ++failures; } } while(0)

static constexpr int DO_GRIPPER = 211;
static constexpr int ACCEPTED = 0, DENIED = 2, IN_PROGRESS = 5;

static void testAckWaiter ()
{
    // accepted from another thread
    {
        CAckWaiter w;
        w.arm(DO_GRIPPER);
        std::thread fc([&w]() { std::this_thread::sleep_for(milliseconds(50)); w.onAck(DO_GRIPPER, ACCEPTED); });
        const auto t0 = steady_clock::now();
        const int r = w.wait(milliseconds(3000));
        const auto dt = duration_cast<milliseconds>(steady_clock::now() - t0).count();
        fc.join();
        CHECK(r == ACCEPTED, "accepted ack returned");
        CHECK(dt < 1000, "returns on the ack, not the timeout");
    }

    // rejected
    {
        CAckWaiter w;
        w.arm(DO_GRIPPER);
        std::thread fc([&w]() { w.onAck(DO_GRIPPER, DENIED); });
        CHECK(w.wait(milliseconds(1000)) == DENIED, "denied ack returned");
        fc.join();
    }

    // an ack for another command does not complete the wait
    {
        CAckWaiter w;
        w.arm(DO_GRIPPER);
        CHECK(!w.onAck(183, ACCEPTED), "other command ignored");
        CHECK(w.wait(milliseconds(100)) == CAckWaiter::ACK_TIMEOUT, "times out without our ack");
    }

    // IN_PROGRESS is not final
    {
        CAckWaiter w;
        w.arm(DO_GRIPPER);
        CHECK(!w.onAck(DO_GRIPPER, IN_PROGRESS), "in-progress not final");
        std::thread fc([&w]() { std::this_thread::sleep_for(milliseconds(30)); w.onAck(DO_GRIPPER, ACCEPTED); });
        CHECK(w.wait(milliseconds(1000)) == ACCEPTED, "final ack after in-progress");
        fc.join();
    }

    // ack that lands before wait() is kept
    {
        CAckWaiter w;
        w.arm(DO_GRIPPER);
        CHECK(w.onAck(DO_GRIPPER, ACCEPTED), "early ack consumed");
        CHECK(w.wait(milliseconds(10)) == ACCEPTED, "early ack returned");
    }

    // not armed: stray acks are ignored, and a late ack after a timeout
    // does not leak into the next release
    {
        CAckWaiter w;
        CHECK(!w.onAck(DO_GRIPPER, ACCEPTED), "unarmed ack ignored");
        w.arm(DO_GRIPPER);
        CHECK(w.wait(milliseconds(20)) == CAckWaiter::ACK_TIMEOUT, "timeout");
        CHECK(!w.onAck(DO_GRIPPER, ACCEPTED), "late ack after timeout ignored");
        w.arm(DO_GRIPPER);
        CHECK(w.wait(milliseconds(20)) == CAckWaiter::ACK_TIMEOUT, "re-armed wait is clean");
    }
}

static void testAdvert ()
{
    // one bay "main" - the frozen Phase-3 fields stay byte-identical and
    // the advert gains only payload.main plus the optional bay plumbing
    const std::vector<PAYLOAD_BAY> main_bay = {{"main", 1}};
    const Json_de advert = gripperBuildAdvert("2.0.0", main_bay);
    std::string err;
    CHECK(de::comm::capValidateAdvert(advert, err), "payload advert must validate: " + err);
    CHECK(advert["ns"] == "payload", "ns payload");
    CHECK(advert["actions"].contains("release") && advert["actions"]["release"]["timeout_s"] == 5, "release, timeout_s 5");
    CHECK(advert["events"].contains("released"), "released event");
    // frozen: released.payload.t and state.armed_pin unchanged
    CHECK(advert["events"]["released"]["payload"]["t"]
          == Json_de({{"type", "number"}, {"desc", "unix time, seconds"}}),
          "released.payload.t byte-identical");
    CHECK(advert["state"]["armed_pin"]["type"] == "string", "armed_pin state");
    // additive: payload.main action, release.bay param, released.bay field
    CHECK(advert["actions"].contains("main")
          && advert["actions"]["main"]["timeout_s"] == 5, "payload.main action");
    const Json_de& bay_param = advert["actions"]["release"]["params"]["bay"];
    CHECK(bay_param["type"] == "enum" && bay_param["values"] == Json_de::array({"main"})
          && bay_param["default"] == "main" && bay_param.value("optional", false),
          "release gains an optional bay enum defaulting to the first bay");
    CHECK(advert["events"]["released"]["payload"]["bay"]["optional"] == true,
          "released gains optional bay");
    CHECK(advert["desc"].get<std::string>().find("payload.<bay>.released")
          != std::string::npos, "desc names the per-bay fact");
    CHECK(advert["desc"].get<std::string>().find("no command events")
          != std::string::npos, "desc states the no-command-events rule");

    Json_de filled;
    CHECK(de::comm::capCheckParams(Json_de::object(), Json_de::object(), filled).empty(),
          "no params schema is clean");
    const Json_de& params = advert["actions"]["release"]["params"];
    filled.clear();
    CHECK(de::comm::capCheckParams(params, Json_de::object(), filled).empty()
          && filled["bay"] == "main", "omitted bay fills the default");
    filled.clear();
    CHECK(de::comm::capCheckParams(params, {{"bay", "main"}}, filled).empty(),
          "bay 'main' accepted");
    CHECK(!de::comm::capCheckParams(params, {{"bay", "nope"}}, filled).empty(),
          "unknown bay rejected by the enum");
}

static void testAdvertBays ()
{
    // no bays - the degenerate advert still offers the frozen release,
    // just without the bay plumbing
    const Json_de none = gripperBuildAdvert("2.0.0", {});
    std::string err;
    CHECK(de::comm::capValidateAdvert(none, err), "zero-bay advert validates: " + err);
    CHECK(none["actions"].contains("release")
          && !none["actions"]["release"].contains("params"), "zero bays: release keeps no bay param");
    CHECK(none["actions"].size() == 1, "zero bays: no per-bay actions");

    // two bays
    const std::vector<PAYLOAD_BAY> two = {{"left", 1}, {"right", 2}};
    const Json_de advert = gripperBuildAdvert("2.0.0", two);
    CHECK(de::comm::capValidateAdvert(advert, err), "two-bay advert validates: " + err);
    CHECK(advert["actions"].contains("left") && advert["actions"].contains("right"),
          "per-bay actions payload.left / payload.right");
    CHECK(advert["actions"]["release"]["params"]["bay"]["values"]
          == Json_de::array({"left", "right"}), "bay enum lists both keys");
    CHECK(advert["actions"]["release"]["params"]["bay"]["default"] == "left",
          "bay default is the first bay");

    // a per-bay action takes no params; release {bay:right} validates
    Json_de filled;
    CHECK(de::comm::capCheckParams(
            advert["actions"]["left"].value("params", Json_de::object()),
            Json_de::object(), filled).empty(), "payload.left takes {}");
    CHECK(de::comm::capCheckParams(advert["actions"]["release"]["params"],
            {{"bay", "right"}}, filled).empty(), "release bay=right ok");
    CHECK(!de::comm::capCheckParams(advert["actions"]["release"]["params"],
            {{"bay", "middle"}}, filled).empty(), "unknown bay errors");
}

static void testParseBays ()
{
    std::vector<std::string> warnings;
    std::vector<PAYLOAD_BAY> bays;

    // absent block -> one bay {main, gripper_instance}
    bays = gripperParseBays(Json_de::object(), 3, warnings);
    CHECK(bays.size() == 1 && bays[0].key == "main" && bays[0].instance == 3,
          "absent payload_bays -> {main, gripper_instance}");

    // non-array block -> same default
    bays = gripperParseBays({{"payload_bays", {{"key", "x"}}}}, 2, warnings);
    CHECK(bays.size() == 1 && bays[0].key == "main", "non-array payload_bays -> default main");

    // two bays, an omitted instance inherits the default
    bays = gripperParseBays({{"payload_bays", Json_de::array({
        {{"key", "left"}, {"instance", 1}},
        {{"key", "right"}},
    })}}, 4, warnings);
    CHECK(bays.size() == 2 && bays[0].key == "left" && bays[0].instance == 1
          && bays[1].key == "right" && bays[1].instance == 4,
          "two bays; omitted instance inherits gripper_instance");

    // reserved name, bad name, duplicate and bad instance are skipped
    bays = gripperParseBays({{"payload_bays", Json_de::array({
        {{"key", "release"}},
        {{"key", "Left"}},
        {{"key", "left"}, {"instance", 1}},
        {{"key", "left"}, {"instance", 2}},
        {{"key", "right"}, {"instance", 0}},
        {{"key", "right"}, {"instance", 2}},
        Json_de::array({1}),
    })}}, 1, warnings);
    CHECK(bays.size() == 2 && bays[0].key == "left" && bays[1].key == "right"
          && bays[1].instance == 2, "bad/reserved/duplicate bays skipped");

    // nothing usable -> fall back to the default single bay
    warnings.clear();
    bays = gripperParseBays({{"payload_bays", Json_de::array({
        {{"key", "release"}},
    })}}, 1, warnings);
    CHECK(bays.size() == 1 && bays[0].key == "main",
          "all bays invalid -> fallback main");
    CHECK(!warnings.empty(), "fallback is logged");
}

static void testBayIndex ()
{
    const std::vector<PAYLOAD_BAY> bays = {{"left", 1}, {"right", 2}};
    CHECK(gripperBayIndex(bays, "left") == 0 && gripperBayIndex(bays, "right") == 1,
          "bay lookup by key");
    CHECK(gripperBayIndex(bays, "release") == -1 && gripperBayIndex(bays, "nope") == -1,
          "unknown key / reserved name -> -1 (invoke errors 'unknown bay'/'unknown action')");
}

int main ()
{
    testAckWaiter();
    testAdvert();
    testAdvertBays();
    testParseBays();
    testBayIndex();
    if (failures == 0) std::cout << "test_payload_gripper: all passed" << std::endl;
    return failures == 0 ? 0 : 1;
}
