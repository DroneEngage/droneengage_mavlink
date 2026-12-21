#include <iostream>

#include <ardupilotmega/mavlink.h>

#include "../betaflight/betaflight_capabilities.hpp"

using namespace de::fcb;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

bool test_identity_authorization_matrix()
{
    std::cout << "Testing: autopilot identity authorization matrix..." << std::endl;

    ASSERT_EQ(betaflight::ControlAuthorization::BETAFLIGHT_ALLOWED,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::BETAFLIGHT,
                  betaflight::AUTOPILOT_BETAFLIGHT_ID,
                  true));
    ASSERT_EQ(betaflight::ControlAuthorization::AMBIGUOUS_IDENTITY,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::BETAFLIGHT,
                  MAV_AUTOPILOT_GENERIC,
                  true));
    ASSERT_EQ(betaflight::ControlAuthorization::AMBIGUOUS_IDENTITY,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::BETAFLIGHT,
                  200,
                  true));
    ASSERT_EQ(betaflight::ControlAuthorization::AMBIGUOUS_IDENTITY,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::BETAFLIGHT,
                  betaflight::AUTOPILOT_BETAFLIGHT_ID,
                  false));
    ASSERT_EQ(betaflight::ControlAuthorization::INCOMPATIBLE_CONTROLLER,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::BETAFLIGHT,
                  MAV_AUTOPILOT_ARDUPILOTMEGA,
                  true));
    ASSERT_EQ(betaflight::ControlAuthorization::INCOMPATIBLE_CONTROLLER,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::BETAFLIGHT,
                  MAV_AUTOPILOT_PX4,
                  true));

    ASSERT_EQ(betaflight::ControlAuthorization::LEGACY_ALLOWED,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
                  MAV_AUTOPILOT_GENERIC,
                  true));
    ASSERT_EQ(betaflight::ControlAuthorization::LEGACY_ALLOWED,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
                  MAV_AUTOPILOT_ARDUPILOTMEGA,
                  true));
    ASSERT_EQ(betaflight::ControlAuthorization::LEGACY_ALLOWED,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
                  MAV_AUTOPILOT_PX4,
                  true));
    ASSERT_EQ(betaflight::ControlAuthorization::INCOMPATIBLE_CONTROLLER,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
                  betaflight::AUTOPILOT_BETAFLIGHT_ID,
                  true));
    ASSERT_EQ(betaflight::ControlAuthorization::AMBIGUOUS_IDENTITY,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
                  200,
                  true));
    ASSERT_EQ(betaflight::ControlAuthorization::AMBIGUOUS_IDENTITY,
              betaflight::authorizeControl(
                  betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
                  MAV_AUTOPILOT_GENERIC,
                  false));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_command_capability_matrix()
{
    std::cout << "Testing: Betaflight command capability matrix..." << std::endl;

    const betaflight::CommandCapability supported[] = {
        betaflight::CommandCapability::DISARM,
        betaflight::CommandCapability::SET_MODE,
        betaflight::CommandCapability::RETURN_TO_LAUNCH,
        betaflight::CommandCapability::SET_HOME,
        betaflight::CommandCapability::REBOOT,
        betaflight::CommandCapability::SET_MESSAGE_INTERVAL,
        betaflight::CommandCapability::REMOTE_CONTROL
    };
    for (const betaflight::CommandCapability capability : supported)
    {
        ASSERT_TRUE(betaflight::betaflightCommandSupported(capability));
    }

    const betaflight::CommandCapability unsupported[] = {
        betaflight::CommandCapability::ARM,
        betaflight::CommandCapability::MISSION_TRANSFER,
        betaflight::CommandCapability::GUIDED_POINT,
        betaflight::CommandCapability::ALTITUDE_CHANGE,
        betaflight::CommandCapability::YAW,
        betaflight::CommandCapability::NAVIGATION_SPEED,
        betaflight::CommandCapability::SERVO,
        betaflight::CommandCapability::DE_PILOT,
        betaflight::CommandCapability::SWARM_CONTROL,
        betaflight::CommandCapability::TRACKING_CONTROL,
        betaflight::CommandCapability::PRECISION_LANDING,
        betaflight::CommandCapability::GEOFENCE_CONTROL
    };
    for (const betaflight::CommandCapability capability : unsupported)
    {
        ASSERT_FALSE(betaflight::betaflightCommandSupported(capability));
    }

    ASSERT_FALSE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_COMPONENT_ARM_DISARM, 1.0f, 0.0f));
    ASSERT_TRUE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_COMPONENT_ARM_DISARM, 0.0f, 0.0f));
    ASSERT_TRUE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_DO_SET_MODE,
        static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
        betaflight::BETAFLIGHT_MODE_POS_HOLD));
    ASSERT_TRUE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_DO_SET_MODE,
        static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
        betaflight::BETAFLIGHT_MODE_HORIZON));
    ASSERT_FALSE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_DO_SET_MODE,
        0.0f,
        betaflight::BETAFLIGHT_MODE_POS_HOLD));
    ASSERT_FALSE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_DO_SET_MODE,
        static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
        betaflight::BETAFLIGHT_MODE_FAILSAFE));
    ASSERT_TRUE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_NAV_RETURN_TO_LAUNCH, 0.0f, 0.0f));
    ASSERT_TRUE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_DO_SET_HOME, 0.0f, 0.0f));
    ASSERT_TRUE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_DO_SET_HOME, 1.0f, 0.0f));
    ASSERT_FALSE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_DO_SET_HOME, 2.0f, 0.0f));
    ASSERT_TRUE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1.0f, 0.0f));
    ASSERT_FALSE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 2.0f, 0.0f));
    ASSERT_TRUE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_SET_MESSAGE_INTERVAL, 0.0f, 0.0f));
    ASSERT_FALSE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_NAV_WAYPOINT, 0.0f, 0.0f));
    ASSERT_FALSE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_CONDITION_YAW, 0.0f, 0.0f));
    ASSERT_FALSE(betaflight::betaflightMavlinkCommandSupported(
        MAV_CMD_DO_CHANGE_SPEED, 0.0f, 0.0f));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_mission_restriction()
{
    std::cout << "Testing: mission restriction..." << std::endl;

    ASSERT_TRUE(betaflight::missionControlAllowed(
        betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
        MAV_AUTOPILOT_GENERIC,
        true));
    ASSERT_TRUE(betaflight::missionControlAllowed(
        betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
        MAV_AUTOPILOT_ARDUPILOTMEGA,
        true));
    ASSERT_FALSE(betaflight::missionControlAllowed(
        betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
        MAV_AUTOPILOT_PX4,
        true));
    ASSERT_FALSE(betaflight::missionControlAllowed(
        betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
        betaflight::AUTOPILOT_BETAFLIGHT_ID,
        true));
    ASSERT_FALSE(betaflight::missionControlAllowed(
        betaflight::ModuleFlightControllerFamily::BETAFLIGHT,
        betaflight::AUTOPILOT_BETAFLIGHT_ID,
        true));
    ASSERT_FALSE(betaflight::missionControlAllowed(
        betaflight::ModuleFlightControllerFamily::ARDUPILOT_PX4,
        MAV_AUTOPILOT_GENERIC,
        false));

    ASSERT_TRUE(betaflight::betaflightMavlinkMissionMessage(MAVLINK_MSG_ID_MISSION_CLEAR_ALL));
    ASSERT_TRUE(betaflight::betaflightMavlinkMissionMessage(MAVLINK_MSG_ID_MISSION_SET_CURRENT));
    ASSERT_FALSE(betaflight::betaflightMavlinkMissionMessage(MAVLINK_MSG_ID_COMMAND_LONG));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_mode_command_tracker()
{
    std::cout << "Testing: Betaflight mode command acknowledgement, timeout and readback..." << std::endl;

    constexpr uint64_t start_time_us = 1000000;
    constexpr uint64_t timeout_us = 2000;

    {
        betaflight::BetaflightModeCommandTracker tracker;
        const betaflight::ModeCommandStart start_result = tracker.start(
            betaflight::AUTOPILOT_BETAFLIGHT_ID,
            VEHICLE_MODE_POS_HOLD,
            start_time_us,
            timeout_us);
        ASSERT_EQ(betaflight::ModeCommandStatus::WAITING_ACK, start_result.status);
        ASSERT_EQ(betaflight::BETAFLIGHT_MODE_POS_HOLD, start_result.betaflight_mode);
        ASSERT_EQ(betaflight::ModeCommandStatus::WAITING_ACK,
                  tracker.onAck(MAV_CMD_DO_SET_MODE, MAV_RESULT_IN_PROGRESS, start_time_us + 100));
        ASSERT_EQ(betaflight::ModeCommandStatus::WAITING_READBACK,
                  tracker.onAck(MAV_CMD_DO_SET_MODE, MAV_RESULT_ACCEPTED, start_time_us + 200));
        ASSERT_EQ(betaflight::ModeCommandStatus::SUCCEEDED,
                  tracker.onModeReadback(betaflight::BETAFLIGHT_MODE_POS_HOLD));
    }

    {
        betaflight::BetaflightModeCommandTracker tracker;
        tracker.start(betaflight::AUTOPILOT_BETAFLIGHT_ID,
                      VEHICLE_MODE_POS_HOLD,
                      start_time_us,
                      timeout_us);
        ASSERT_EQ(betaflight::ModeCommandStatus::FAILED_NEGATIVE_ACK,
                  tracker.onAck(MAV_CMD_DO_SET_MODE, MAV_RESULT_DENIED, start_time_us + 100));
        ASSERT_EQ(betaflight::ModeCommandStatus::FAILED_NEGATIVE_ACK,
                  tracker.consumeTerminalStatus());
    }

    {
        betaflight::BetaflightModeCommandTracker tracker;
        tracker.start(betaflight::AUTOPILOT_BETAFLIGHT_ID,
                      VEHICLE_MODE_POS_HOLD,
                      start_time_us,
                      timeout_us);
        ASSERT_EQ(betaflight::ModeCommandStatus::FAILED_TIMEOUT,
                  tracker.tick(start_time_us + timeout_us));
    }

    {
        betaflight::BetaflightModeCommandTracker tracker;
        tracker.start(betaflight::AUTOPILOT_BETAFLIGHT_ID,
                      VEHICLE_MODE_POS_HOLD,
                      start_time_us,
                      timeout_us);
        tracker.onAck(MAV_CMD_DO_SET_MODE, MAV_RESULT_ACCEPTED, start_time_us + 100);
        ASSERT_EQ(betaflight::ModeCommandStatus::WAITING_READBACK,
                  tracker.onModeReadback(betaflight::BETAFLIGHT_MODE_ANGLE));
        ASSERT_EQ(betaflight::ModeCommandStatus::FAILED_READBACK,
                  tracker.tick(start_time_us + 100 + timeout_us));
    }

    {
        betaflight::BetaflightModeCommandTracker tracker;
        tracker.start(betaflight::AUTOPILOT_BETAFLIGHT_ID,
                      VEHICLE_MODE_POS_HOLD,
                      start_time_us,
                      timeout_us);
        tracker.onAck(MAV_CMD_DO_SET_MODE, MAV_RESULT_ACCEPTED, start_time_us + 100);
        ASSERT_EQ(betaflight::ModeCommandStatus::SUCCEEDED,
                  tracker.onModeReadback(betaflight::BETAFLIGHT_MODE_POS_HOLD));
    }

    {
        betaflight::BetaflightModeCommandTracker tracker;
        ASSERT_EQ(betaflight::ModeCommandStatus::REFUSED_UNSUPPORTED_MODE,
                  tracker.start(betaflight::AUTOPILOT_BETAFLIGHT_ID,
                                VEHICLE_MODE_GUIDED,
                                start_time_us,
                                timeout_us).status);
        ASSERT_EQ(betaflight::ModeCommandStatus::REFUSED_AMBIGUOUS_IDENTITY,
                  tracker.start(MAV_AUTOPILOT_GENERIC,
                                VEHICLE_MODE_POS_HOLD,
                                start_time_us,
                                timeout_us).status);
        ASSERT_EQ(betaflight::ModeCommandStatus::REFUSED_AMBIGUOUS_IDENTITY,
                  tracker.start(200,
                                VEHICLE_MODE_POS_HOLD,
                                start_time_us,
                                timeout_us).status);
        ASSERT_EQ(betaflight::ModeCommandStatus::REFUSED_INCOMPATIBLE_CONTROLLER,
                  tracker.start(MAV_AUTOPILOT_ARDUPILOTMEGA,
                                VEHICLE_MODE_POS_HOLD,
                                start_time_us,
                                timeout_us).status);
    }

    std::cout << "passed" << std::endl;
    return true;
}

int main()
{
    int passed = 0;
    int total = 0;

    ++total;
    if (test_identity_authorization_matrix()) ++passed;
    ++total;
    if (test_command_capability_matrix()) ++passed;
    ++total;
    if (test_mission_restriction()) ++passed;
    ++total;
    if (test_mode_command_tracker()) ++passed;

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
