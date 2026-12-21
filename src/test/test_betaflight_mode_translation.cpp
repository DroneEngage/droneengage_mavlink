#include <iostream>

#include <ardupilotmega/mavlink.h>

#include "../fcb_modes.hpp"
#include "../px4_modes.h"
#include "../betaflight/betaflight_capabilities.hpp"

using namespace de::fcb;

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

static MAV_AUTOPILOT betaflightAutopilot()
{
    return static_cast<MAV_AUTOPILOT>(betaflight::AUTOPILOT_BETAFLIGHT_ID);
}

bool test_betaflight_incoming_modes()
{
    std::cout << "Testing: Betaflight incoming mode translation..." << std::endl;

    ASSERT_EQ(VEHICLE_MODE_ACRO,
              CFCBModes::getAndruavMode(betaflight::BETAFLIGHT_MODE_ACRO,
                                        VEHICLE_TYPE_QUAD,
                                        betaflightAutopilot()));
    ASSERT_EQ(VEHICLE_MODE_STABILIZE,
              CFCBModes::getAndruavMode(betaflight::BETAFLIGHT_MODE_ANGLE,
                                        VEHICLE_TYPE_QUAD,
                                        betaflightAutopilot()));
    ASSERT_EQ(VEHICLE_MODE_ALT_HOLD,
              CFCBModes::getAndruavMode(betaflight::BETAFLIGHT_MODE_ALT_HOLD,
                                        VEHICLE_TYPE_QUAD,
                                        betaflightAutopilot()));
    ASSERT_EQ(VEHICLE_MODE_POS_HOLD,
              CFCBModes::getAndruavMode(betaflight::BETAFLIGHT_MODE_POS_HOLD,
                                        VEHICLE_TYPE_QUAD,
                                        betaflightAutopilot()));
    ASSERT_EQ(VEHICLE_MODE_AUTO,
              CFCBModes::getAndruavMode(betaflight::BETAFLIGHT_MODE_AUTOPILOT,
                                        VEHICLE_TYPE_QUAD,
                                        betaflightAutopilot()));
    ASSERT_EQ(VEHICLE_MODE_RTL,
              CFCBModes::getAndruavMode(betaflight::BETAFLIGHT_MODE_RTL,
                                        VEHICLE_TYPE_QUAD,
                                        betaflightAutopilot()));
    ASSERT_EQ(VEHICLE_MODE_UNKNOWN,
              CFCBModes::getAndruavMode(betaflight::BETAFLIGHT_MODE_HORIZON,
                                        VEHICLE_TYPE_QUAD,
                                        betaflightAutopilot()));
    ASSERT_EQ(VEHICLE_MODE_UNKNOWN,
              CFCBModes::getAndruavMode(betaflight::BETAFLIGHT_MODE_FAILSAFE,
                                        VEHICLE_TYPE_QUAD,
                                        betaflightAutopilot()));
    ASSERT_EQ(VEHICLE_MODE_UNKNOWN,
              CFCBModes::getAndruavMode(99,
                                        VEHICLE_TYPE_QUAD,
                                        betaflightAutopilot()));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_betaflight_outgoing_modes()
{
    std::cout << "Testing: Betaflight outgoing mode translation..." << std::endl;

    const struct {
        int andruav_mode;
        uint32_t betaflight_mode;
    } supported_modes[] = {
        {VEHICLE_MODE_ACRO, betaflight::BETAFLIGHT_MODE_ACRO},
        {VEHICLE_MODE_STABILIZE, betaflight::BETAFLIGHT_MODE_ANGLE},
        {VEHICLE_MODE_ALT_HOLD, betaflight::BETAFLIGHT_MODE_ALT_HOLD},
        {VEHICLE_MODE_POS_HOLD, betaflight::BETAFLIGHT_MODE_POS_HOLD},
        {VEHICLE_MODE_AUTO, betaflight::BETAFLIGHT_MODE_AUTOPILOT},
        {VEHICLE_MODE_RTL, betaflight::BETAFLIGHT_MODE_RTL},
    };

    for (const auto& row : supported_modes)
    {
        uint32_t mode = 0;
        uint32_t custom_mode = 0;
        uint32_t custom_sub_mode = 0;
        CFCBModes::getFlightControllerMode(row.andruav_mode,
                                           VEHICLE_TYPE_QUAD,
                                           betaflightAutopilot(),
                                           mode,
                                           custom_mode,
                                           custom_sub_mode);
        ASSERT_EQ(static_cast<uint32_t>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), mode);
        ASSERT_EQ(row.betaflight_mode, custom_mode);
        ASSERT_EQ(0U, custom_sub_mode);
    }

    const int unsupported_modes[] = {
        VEHICLE_MODE_GUIDED,
        VEHICLE_MODE_LAND,
        VEHICLE_MODE_LOITER,
        VEHICLE_MODE_BRAKE,
        VEHICLE_MODE_CIRCLE,
        VEHICLE_MODE_TAKEOFF
    };

    for (const int andruav_mode : unsupported_modes)
    {
        uint32_t mode = 0;
        uint32_t custom_mode = 0;
        uint32_t custom_sub_mode = 0;
        CFCBModes::getFlightControllerMode(andruav_mode,
                                           VEHICLE_TYPE_QUAD,
                                           betaflightAutopilot(),
                                           mode,
                                           custom_mode,
                                           custom_sub_mode);
        ASSERT_EQ(static_cast<uint32_t>(E_UNDEFINED_MODE), custom_mode);
    }

    std::cout << "passed" << std::endl;
    return true;
}

bool test_legacy_mode_translation_preserved()
{
    std::cout << "Testing: ArduPilot, generic, unknown and PX4 mode identities..." << std::endl;

    ASSERT_EQ(VEHICLE_MODE_GUIDED,
              CFCBModes::getAndruavMode(COPTER_MODE_GUIDED,
                                        VEHICLE_TYPE_QUAD,
                                        MAV_AUTOPILOT_GENERIC));
    ASSERT_EQ(VEHICLE_MODE_POS_HOLD,
              CFCBModes::getAndruavMode(COPTER_MODE_POSHOLD,
                                        VEHICLE_TYPE_QUAD,
                                        MAV_AUTOPILOT_ARDUPILOTMEGA));
    ASSERT_EQ(VEHICLE_MODE_UNKNOWN,
              CFCBModes::getAndruavMode(COPTER_MODE_GUIDED,
                                        VEHICLE_TYPE_QUAD,
                                        static_cast<MAV_AUTOPILOT>(200)));

    uint32_t mode = 0;
    uint32_t custom_mode = 0;
    uint32_t custom_sub_mode = 0;
    CFCBModes::getFlightControllerMode(VEHICLE_MODE_POS_HOLD,
                                       VEHICLE_TYPE_QUAD,
                                       MAV_AUTOPILOT_ARDUPILOTMEGA,
                                       mode,
                                       custom_mode,
                                       custom_sub_mode);
    ASSERT_EQ(static_cast<uint32_t>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), mode);
    ASSERT_EQ(static_cast<uint32_t>(COPTER_MODE_POSHOLD), custom_mode);

    CFCBModes::getFlightControllerMode(VEHICLE_MODE_PX4_POSCTL_POSCTL,
                                       VEHICLE_TYPE_QUAD,
                                       MAV_AUTOPILOT_PX4,
                                       mode,
                                       custom_mode,
                                       custom_sub_mode);
    ASSERT_EQ(static_cast<uint32_t>(PX4_CUSTOM_MAIN_MODE_POSCTL), custom_mode);
    ASSERT_EQ(static_cast<uint32_t>(PX4_CUSTOM_SUB_MODE_POSCTL_POSCTL), custom_sub_mode);

    CFCBModes::getFlightControllerMode(VEHICLE_MODE_POS_HOLD,
                                       VEHICLE_TYPE_QUAD,
                                       static_cast<MAV_AUTOPILOT>(200),
                                       mode,
                                       custom_mode,
                                       custom_sub_mode);
    ASSERT_EQ(static_cast<uint32_t>(E_UNDEFINED_MODE), custom_mode);

    px4_custom_mode px4_mode {};
    px4_mode.main_mode = PX4_CUSTOM_MAIN_MODE_POSCTL;
    px4_mode.sub_mode = PX4_CUSTOM_SUB_MODE_POSCTL_POSCTL;
    ASSERT_EQ(VEHICLE_MODE_PX4_POSCTL_POSCTL,
              CFCBModes::getAndruavMode(px4_mode.data,
                                        VEHICLE_TYPE_QUAD,
                                        MAV_AUTOPILOT_PX4));

    std::cout << "passed" << std::endl;
    return true;
}

int main()
{
    int passed = 0;
    int total = 0;

    ++total;
    if (test_betaflight_incoming_modes()) ++passed;
    ++total;
    if (test_betaflight_outgoing_modes()) ++passed;
    ++total;
    if (test_legacy_mode_translation_preserved()) ++passed;

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
