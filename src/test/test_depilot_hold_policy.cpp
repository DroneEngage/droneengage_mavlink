/**
 * @file test_depilot_hold_policy.cpp
 * @brief tests for the MV-0063 copter hold policy: the real FLOWHOLD mode
 *  mapping, the optical-flow / horizontal-position gate matrix, the
 *  FLOWHOLD-first no-GPS choice, and the GUIDED_NOGPS refusal.
 */
#include <iostream>
#include "../fcb_modes.hpp"
#include "../de_pilot/fcb_de_pilot_hold_logic.hpp"
#include <ardupilotmega/mavlink.h>

using namespace de::fcb;
using namespace de::fcb::depilot;

static_assert(DEPILOT_HOLD_MODE_GUIDED        == VEHICLE_MODE_GUIDED);
static_assert(DEPILOT_HOLD_MODE_LOITER        == VEHICLE_MODE_LOITER);
static_assert(DEPILOT_HOLD_MODE_FLOWHOLD      == VEHICLE_MODE_FLOWHOLD);
static_assert(DEPILOT_HOLD_MODE_GUIDED_NO_GPS == VEHICLE_MODE_GUIDED_NO_GPS);

#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

static DepilotHoldHealth health (const bool absolute,
                                 const bool relative,
                                 const bool flow)
{
    DepilotHoldHealth h;
    h.position_absolute = absolute;
    h.position_relative = relative;
    h.flow_sensor = flow;
    return h;
}

bool test_flowhold_mode_mapping ()
{
    std::cout << "Testing: ArduCopter FLOWHOLD mode mapping..." << std::endl;

    const int copter_types[] = {
        VEHICLE_TYPE_QUAD,
        VEHICLE_TYPE_TRI,
        VEHICLE_TYPE_HELI
    };
    for (const int vehicle_type : copter_types)
    {
        const ANDRUAV_UNIT_MODE internal_mode = CFCBModes::getAndruavMode(
            COPTER_MODE_FLOWHOLD, vehicle_type, MAV_AUTOPILOT_GENERIC);
        ASSERT_EQ(VEHICLE_MODE_FLOWHOLD, internal_mode);

        uint32_t mode = 0, custom_mode = 0, custom_sub_mode = 0;
        CFCBModes::getArduPilotMode(VEHICLE_MODE_FLOWHOLD, vehicle_type,
                                    mode, custom_mode, custom_sub_mode);
        ASSERT_EQ((uint32_t) MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode);
        ASSERT_EQ((uint32_t) COPTER_MODE_FLOWHOLD, custom_mode);
    }

    uint32_t mode = 0, custom_mode = 0, custom_sub_mode = 0;
    CFCBModes::getArduPilotMode(VEHICLE_MODE_FLOWHOLD, VEHICLE_TYPE_PLANE,
                                mode, custom_mode, custom_sub_mode);
    ASSERT_EQ((uint32_t) E_UNDEFINED_MODE, custom_mode);

    std::cout << "passed" << std::endl;
    return true;
}

bool test_position_health_gate_matrix ()
{
    std::cout << "Testing: position-health gate matrix..." << std::endl;

    // Absolute horizontal position: GUIDED and LOITER are valid even with
    // no optical-flow input. FLOWHOLD still needs its own sensor.
    DepilotHoldHealth h = health(true, false, false);
    ASSERT_TRUE (depilotHorizontalPositionHealthy(h));
    ASSERT_TRUE (depilotHoldModeAllowed(VEHICLE_MODE_GUIDED, h));
    ASSERT_TRUE (depilotHoldModeAllowed(VEHICLE_MODE_LOITER, h));
    ASSERT_FALSE(depilotHoldModeAllowed(VEHICLE_MODE_FLOWHOLD, h));

    // Relative horizontal position is enough for GUIDED and LOITER.
    h = health(false, true, false);
    ASSERT_TRUE (depilotHorizontalPositionHealthy(h));
    ASSERT_TRUE (depilotHoldModeAllowed(VEHICLE_MODE_GUIDED, h));
    ASSERT_TRUE (depilotHoldModeAllowed(VEHICLE_MODE_LOITER, h));
    ASSERT_FALSE(depilotHoldModeAllowed(VEHICLE_MODE_FLOWHOLD, h));

    // Optical flow alone carries FLOWHOLD, but never GUIDED or LOITER.
    h = health(false, false, true);
    ASSERT_FALSE(depilotHorizontalPositionHealthy(h));
    ASSERT_TRUE (depilotHoldModeAllowed(VEHICLE_MODE_FLOWHOLD, h));
    ASSERT_FALSE(depilotHoldModeAllowed(VEHICLE_MODE_GUIDED, h));
    ASSERT_FALSE(depilotHoldModeAllowed(VEHICLE_MODE_LOITER, h));

    // No horizontal position and no flow: no position-hold mode is valid.
    h = health(false, false, false);
    ASSERT_FALSE(depilotHoldModeAllowed(VEHICLE_MODE_FLOWHOLD, h));
    ASSERT_FALSE(depilotHoldModeAllowed(VEHICLE_MODE_GUIDED, h));
    ASSERT_FALSE(depilotHoldModeAllowed(VEHICLE_MODE_LOITER, h));

    // GUIDED_NOGPS is attitude-only and is rejected in every matrix row.
    for (const DepilotHoldHealth& row : {
            health(true,  true,  true),
            health(true,  false, false),
            health(false, true,  true),
            health(false, false, true),
            health(false, false, false)})
    {
        ASSERT_FALSE(depilotHoldModeAllowed(VEHICLE_MODE_GUIDED_NO_GPS, row));
        ASSERT_FALSE(depilotModeCompatibleWithHealth(VEHICLE_MODE_GUIDED_NO_GPS, row));
    }

    std::cout << "passed" << std::endl;
    return true;
}

bool test_copter_hold_choice ()
{
    std::cout << "Testing: copter hold choice priority..." << std::endl;

    // GPS/absolute-position operation keeps the established GUIDED
    // pinned-target mission hold.
    ASSERT_EQ(VEHICLE_MODE_GUIDED,
              depilotCopterHoldMode(health(true, false, false)));
    ASSERT_EQ(VEHICLE_MODE_GUIDED,
              depilotCopterHoldMode(health(true, true, true)));

    // No absolute position plus healthy optical flow: FLOWHOLD is the
    // primary no-GPS hold even when the flow EKF also has relative position.
    ASSERT_EQ(VEHICLE_MODE_FLOWHOLD,
              depilotCopterHoldMode(health(false, true, true)));
    ASSERT_EQ(VEHICLE_MODE_FLOWHOLD,
              depilotCopterHoldMode(health(false, false, true)));

    // A relative-position system without optical flow can still use GUIDED.
    ASSERT_EQ(VEHICLE_MODE_GUIDED,
              depilotCopterHoldMode(health(false, true, false)));

    // No usable horizontal hold input: no hold mode.
    ASSERT_EQ(DEPILOT_HOLD_MODE_NONE,
              depilotCopterHoldMode(health(false, false, false)));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_flow_sensor_evidence_gate ()
{
    std::cout << "Testing: optical-flow sensor evidence gate..." << std::endl;

    DepilotFlowSensorEvidence evidence;
    evidence.sys_status_fresh = true;
    evidence.sys_status_present = true;
    evidence.sys_status_enabled = true;
    evidence.sys_status_healthy = true;
    ASSERT_TRUE(depilotFlowSensorHealthy(evidence));

    // A FC that advertises the optical-flow bit but marks it unhealthy is
    // decisive. Fresh stream and no-GPS EKF evidence must not override it.
    evidence.sys_status_healthy = false;
    evidence.flow_stream_fresh = true;
    evidence.horizontal_velocity = true;
    evidence.position_relative = true;
    evidence.position_absolute = false;
    ASSERT_FALSE(depilotFlowSensorHealthy(evidence));

    // A FC with no optical-flow bit at all can use the fallback evidence:
    // fresh flow, horizontal velocity and relative position, no absolute
    // position.
    evidence.sys_status_fresh = false;
    evidence.sys_status_present = false;
    evidence.sys_status_enabled = false;
    evidence.sys_status_healthy = false;
    ASSERT_TRUE(depilotFlowSensorHealthy(evidence));

    // Absolute position can produce the same EKF flags without optical
    // flow, so it is not fallback evidence.
    evidence.position_absolute = true;
    ASSERT_FALSE(depilotFlowSensorHealthy(evidence));

    // No fresh flow stream, no fallback.
    evidence.position_absolute = false;
    evidence.flow_stream_fresh = false;
    ASSERT_FALSE(depilotFlowSensorHealthy(evidence));

    std::cout << "passed" << std::endl;
    return true;
}

bool test_mode_compatibility_health_gate ()
{
    std::cout << "Testing: DE-Pilot health-aware mode compatibility..." << std::endl;

    const DepilotHoldHealth absolute = health(true, false, false);
    const DepilotHoldHealth relative = health(false, true, false);
    const DepilotHoldHealth flow     = health(false, false, true);
    const DepilotHoldHealth none     = health(false, false, false);

    ASSERT_TRUE (depilotModeCompatibleWithHealth(VEHICLE_MODE_GUIDED, absolute));
    ASSERT_TRUE (depilotModeCompatibleWithHealth(VEHICLE_MODE_GUIDED, relative));
    ASSERT_FALSE(depilotModeCompatibleWithHealth(VEHICLE_MODE_GUIDED, flow));
    ASSERT_FALSE(depilotModeCompatibleWithHealth(VEHICLE_MODE_GUIDED, none));

    ASSERT_TRUE (depilotModeCompatibleWithHealth(VEHICLE_MODE_LOITER, absolute));
    ASSERT_TRUE (depilotModeCompatibleWithHealth(VEHICLE_MODE_LOITER, relative));
    ASSERT_FALSE(depilotModeCompatibleWithHealth(VEHICLE_MODE_LOITER, flow));
    ASSERT_FALSE(depilotModeCompatibleWithHealth(VEHICLE_MODE_LOITER, none));

    ASSERT_TRUE (depilotModeCompatibleWithHealth(VEHICLE_MODE_FLOWHOLD, flow));
    ASSERT_FALSE(depilotModeCompatibleWithHealth(VEHICLE_MODE_FLOWHOLD, absolute));
    ASSERT_FALSE(depilotModeCompatibleWithHealth(VEHICLE_MODE_FLOWHOLD, relative));
    ASSERT_FALSE(depilotModeCompatibleWithHealth(VEHICLE_MODE_FLOWHOLD, none));

    // Non-position modes keep their existing compatibility.
    for (const int mode : {VEHICLE_MODE_ALT_HOLD, VEHICLE_MODE_LAND, VEHICLE_MODE_BRAKE})
    {
        ASSERT_TRUE(depilotModeCompatibleWithHealth(mode, none));
    }
    ASSERT_FALSE(depilotModeCompatibleWithHealth(VEHICLE_MODE_STABILIZE, absolute));
    ASSERT_FALSE(depilotModeCompatibleWithHealth(VEHICLE_MODE_AUTO, absolute));

    std::cout << "passed" << std::endl;
    return true;
}

int main ()
{
    int passed = 0;
    int total = 0;

    #define RUN_TEST(fn) \
        do { \
            ++total; \
            if (fn()) { ++passed; } \
            else { std::cerr << "FAILED: " << #fn << std::endl; } \
        } while(0)

    RUN_TEST(test_flowhold_mode_mapping);
    RUN_TEST(test_position_health_gate_matrix);
    RUN_TEST(test_copter_hold_choice);
    RUN_TEST(test_flow_sensor_evidence_gate);
    RUN_TEST(test_mode_compatibility_health_gate);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
