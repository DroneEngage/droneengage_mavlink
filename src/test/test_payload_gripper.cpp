/**
 * @file test_payload_gripper.cpp
 * @brief TASK-P3-05 FC gripper provider: COMMAND_ACK waiter (accepted,
 *        rejected, other command ignored, IN_PROGRESS not final, timeout,
 *        ack before wait) and the ns "payload" advert against de.cap/1.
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
    const Json_de advert = gripperBuildAdvert("2.0.0");
    std::string err;
    CHECK(de::comm::capValidateAdvert(advert, err), "payload advert must validate: " + err);
    CHECK(advert["ns"] == "payload", "ns payload");
    CHECK(advert["actions"].contains("release") && advert["actions"]["release"]["timeout_s"] == 5, "release, timeout_s 5");
    CHECK(advert["events"].contains("released"), "released event");
    Json_de filled;
    CHECK(de::comm::capCheckParams(Json_de::object(), Json_de::object(), filled).empty(), "release takes no params");
}

int main ()
{
    testAckWaiter();
    testAdvert();
    if (failures == 0) std::cout << "test_payload_gripper: all passed" << std::endl;
    return failures == 0 ? 0 : 1;
}
