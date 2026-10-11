/**
 * @file test_command_ack.cpp
 * @brief TASK-11 (MV-0012): COMMAND_ACK routing. MAV_RESULT_IN_PROGRESS is
 *  not a terminal ACK - the pending command stays awaited through progress
 *  updates and only a terminal result completes it. progress 255 = unknown.
 */
#include <chrono>
#include <iostream>
#include <thread>

#include "mavlink_command_ack_route.h"
#include "../payload/ack_waiter.hpp"

using namespace mavlinksdk;
using de::fcb::payload::CAckWaiter;
using namespace std::chrono;

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { std::cerr << "FAIL: " << msg << std::endl; ++failures; } } while(0)

static mavlink_command_ack_t makeAck (const int command, const int result, const int progress)
{
    mavlink_command_ack_t ack = {};
    ack.command = command;
    ack.result = result;
    ack.progress = progress;
    return ack;
}

static void testRoute ()
{
    CHECK(routeCommandAck(makeAck(42424 /*MAV_CMD_DO_START_MAG_CAL*/, MAV_RESULT_IN_PROGRESS, 40)).is_final == false,
        "IN_PROGRESS is not a final ACK");

    // every other MAV_RESULT is terminal
    const int terminal_results[] = {
        MAV_RESULT_ACCEPTED, MAV_RESULT_TEMPORARILY_REJECTED, MAV_RESULT_DENIED,
        MAV_RESULT_UNSUPPORTED, MAV_RESULT_FAILED,
        MAV_RESULT_COMMAND_LONG_ONLY, MAV_RESULT_COMMAND_INT_ONLY
    };
    for (const int result : terminal_results)
    {
        CHECK(routeCommandAck(makeAck(400, result, 255)).is_final,
            "result " + std::to_string(result) + " is terminal");
    }
}

static void testProgressFlag ()
{
    CHECK(routeCommandAck(makeAck(42424, MAV_RESULT_IN_PROGRESS, 255)).has_progress == false,
        "255 = progress unknown");
    CHECK(routeCommandAck(makeAck(42424, MAV_RESULT_IN_PROGRESS, 0)).has_progress,
        "0% is valid progress");
    CHECK(routeCommandAck(makeAck(42424, MAV_RESULT_IN_PROGRESS, 99)).has_progress,
        "99% is valid progress");
}

static void testPendingCommand ()
{
    // mirrors CVehicle::handle_cmd_ack: an IN_PROGRESS ack is routed to the
    // progress callback and never reaches the pending-command waiter - the
    // wait survives the progress updates and only a terminal ACK completes it
    const int DO_GRIPPER = 211;
    CAckWaiter waiter;
    waiter.arm(DO_GRIPPER);

    std::thread fc([&waiter]() {
        const COMMAND_ACK_ROUTE r40 = routeCommandAck(makeAck(DO_GRIPPER, MAV_RESULT_IN_PROGRESS, 40));
        if (r40.is_final) waiter.onAck(DO_GRIPPER, MAV_RESULT_IN_PROGRESS);
        std::this_thread::sleep_for(milliseconds(30));
        const COMMAND_ACK_ROUTE r90 = routeCommandAck(makeAck(DO_GRIPPER, MAV_RESULT_IN_PROGRESS, 90));
        if (r90.is_final) waiter.onAck(DO_GRIPPER, MAV_RESULT_IN_PROGRESS);
        std::this_thread::sleep_for(milliseconds(30));
        const COMMAND_ACK_ROUTE r_done = routeCommandAck(makeAck(DO_GRIPPER, MAV_RESULT_ACCEPTED, 255));
        if (r_done.is_final) waiter.onAck(DO_GRIPPER, MAV_RESULT_ACCEPTED);
    });

    CHECK(waiter.wait(milliseconds(2000)) == MAV_RESULT_ACCEPTED,
        "pending command completes on the terminal ACK after progress updates");
    fc.join();

    // a terminal ack for another command does not complete the wait
    CAckWaiter waiter2;
    waiter2.arm(DO_GRIPPER);
    const COMMAND_ACK_ROUTE r_other = routeCommandAck(makeAck(400, MAV_RESULT_ACCEPTED, 255));
    if (r_other.is_final) waiter2.onAck(400, MAV_RESULT_ACCEPTED);
    CHECK(waiter2.wait(milliseconds(50)) == CAckWaiter::ACK_TIMEOUT,
        "other command's terminal ack ignored");
}

int main ()
{
    testRoute();
    testProgressFlag();
    testPendingCommand();
    if (failures == 0) std::cout << "test_command_ack: all passed" << std::endl;
    return failures == 0 ? 0 : 1;
}
