/**
 * @file test_depilot_manager_logic.cpp
 * @brief tests for the pure DE-Pilot manager state, shutdown, queue and
 *  yaw-completion decisions (GL-0404 B5/B6/B8/B9, MV-0040).
 *
 *  Same style as the other tests in this dir: primitives only, no
 *  MAVLink SDK, no module state.
 */
#include <cmath>
#include <iostream>
#include <string>
#include <vector>
#include "../de_pilot/fcb_de_pilot_manager_logic.hpp"
#include "../de_pilot/fcb_de_pilot_yaw_logic.hpp"

using namespace de::fcb::depilot;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

class FakeOperation {
public:
    explicit FakeOperation(bool yaw_supported) : m_yaw_supported(yaw_supported) {}

    void init() {
        events.push_back("init");
        ++init_count;
    }

    void uninit() {
        events.push_back("uninit");
        ++uninit_count;
    }

    void setActive(bool active) {
        events.push_back(active ? "activate" : "deactivate");
        m_active = active;
    }

    bool getActive() const { return m_active; }
    bool isYawSupported() const { return m_yaw_supported; }

    void startWithParameter(double parameter) {
        events.push_back("start_parameter");
        ++start_count;
        started_parameter = parameter;
    }

    std::vector<std::string> events;
    int init_count = 0;
    int uninit_count = 0;
    int start_count = 0;
    double started_parameter = 0.0;

private:
    bool m_active = false;
    bool m_yaw_supported = false;
};

bool test_incompatible_request_shutdown_lets_mission_guided_begin()
{
    std::cout << "Testing: after an incompatible request shutdown, mission guided may begin..." << std::endl;

    int operation = DEPILOT_MANAGER_OP_CHANGE_ALTITUDE;
    ASSERT_TRUE(depilotManagerActive(operation));
    ASSERT_FALSE(depilotMissionGuidedMayBegin(operation));

    // Model the production sequence: do_ChangeAltitude sees an incompatible
    // mode, the shutdown path runs, setActive(false) keeps the same disabled
    // truth, and beginMissionGuided then passes its ownership gate.
    // The incompatible-mode path must end through the same shutdown state
    // transition as setActive(false): the operation enum is the only
    // enabled/disabled truth.
    depilotManagerMarkShutdown(operation);
    ASSERT_FALSE(depilotManagerActive(operation));
    ASSERT_TRUE(depilotMissionGuidedMayBegin(operation));

    operation = DEPILOT_MANAGER_OP_MISSION_GUIDED;
    ASSERT_TRUE(depilotManagerActive(operation));
    ASSERT_TRUE(depilotMissionGuidedMayBegin(operation));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_shutdown_uninitializes_current_operation()
{
    std::cout << "Testing: shutdown uninitializes the current operation and leaves it inactive..." << std::endl;

    FakeOperation operation(true);
    operation.setActive(true);
    operation.events.clear();

    depilotShutdownOperation(&operation);

    ASSERT_EQ(1, operation.uninit_count);
    ASSERT_FALSE(operation.getActive());
    ASSERT_EQ(2u, operation.events.size());
    ASSERT_EQ(std::string("uninit"), operation.events[0]);
    ASSERT_EQ(std::string("deactivate"), operation.events[1]);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_queued_timed_stabilization_starts_on_the_new_instance()
{
    std::cout << "Testing: a queued 3000 ms stabilization starts on the stabilization instance..." << std::endl;

    FakeOperation change_altitude(false);
    FakeOperation stabilization(true);
    depilotActivateOperation(&change_altitude);
    change_altitude.events.clear();

    // Model the production order: close the old operation, activate the
    // new one, then pass the queued parameter to the active instance.
    depilotShutdownOperation(&change_altitude);
    depilotActivateOperation(&stabilization);

    DepilotQueuedOperation queued;
    queued.operation = DEPILOT_MANAGER_OP_STABILIZATION;
    queued.parameter = 3000.0;
    queued.has_parameter = true;
    depilotStartQueuedOperation(&stabilization, queued);

    ASSERT_EQ(0, change_altitude.start_count);
    ASSERT_EQ(1, stabilization.start_count);
    ASSERT_EQ(3000.0, stabilization.started_parameter);
    ASSERT_TRUE(stabilization.getActive());
    ASSERT_EQ(3u, stabilization.events.size());
    ASSERT_EQ(std::string("init"), stabilization.events[0]);
    ASSERT_EQ(std::string("activate"), stabilization.events[1]);
    ASSERT_EQ(std::string("start_parameter"), stabilization.events[2]);

    // A parameterless queued operation starts nothing extra.
    DepilotQueuedOperation untimed;
    untimed.operation = DEPILOT_MANAGER_OP_STABILIZATION;
    untimed.parameter = 0.0;
    untimed.has_parameter = false;
    depilotStartQueuedOperation(&stabilization, untimed);
    ASSERT_EQ(1, stabilization.start_count);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_reached_yaw_does_not_block_a_queued_land()
{
    std::cout << "Testing: a reached yaw clears the pending gate and a queued Land may run..." << std::endl;

    const double deadband_rad = 0.05;
    ASSERT_FALSE(yawTargetReached(0.06, deadband_rad));
    ASSERT_TRUE(yawTargetReached(0.049, deadband_rad));
    ASSERT_TRUE(yawTargetReached(-0.049, deadband_rad));

    bool yaw_target_pending = true;
    if (yawTargetReached(0.049, deadband_rad)) {
        // updateYawControl clears the pending flag on arrival in production.
        yaw_target_pending = false;
    }

    FakeOperation land(false); // IDLE/Land does not consume a yaw target
    ASSERT_FALSE(depilotMayAdvanceToQueuedOperation(true, &land));
    ASSERT_FALSE(yaw_target_pending);
    ASSERT_TRUE(depilotMayAdvanceToQueuedOperation(yaw_target_pending, &land));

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

    RUN_TEST(test_incompatible_request_shutdown_lets_mission_guided_begin);
    RUN_TEST(test_shutdown_uninitializes_current_operation);
    RUN_TEST(test_queued_timed_stabilization_starts_on_the_new_instance);
    RUN_TEST(test_reached_yaw_does_not_block_a_queued_land);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
