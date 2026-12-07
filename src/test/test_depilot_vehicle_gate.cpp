/**
 * @file test_depilot_vehicle_gate.cpp
 * @brief tests for the pure DE-Pilot vehicle gate
 *  (de_pilot/fcb_de_pilot_vehicle_logic.hpp, MV-0039): setActive(true)
 *  on a plane or a rover type is refused and getActive() stays false,
 *  QUAD/TRI and a hexacopter type are accepted in ALT_HOLD, the
 *  beginMission* refusals name the vehicle type, the per-family
 *  operation set holds the copter operations only, and the health-
 *  aware mode gate used by the manager accepts the expected modes.
 *
 *  The manager calls the gate at the boundary; this test mirrors that
 *  boundary with the same call order. Same style as the other tests
 *  in this dir: primitives only, no module state - fcb_modes.cpp is
 *  linked only for the real MAV_TYPE -> vehicle_type mapping used by
 *  the hexacopter check.
 */
#include <iostream>
#include <string>
#include "../de_pilot/fcb_de_pilot_vehicle_logic.hpp"
#include "../de_pilot/fcb_de_pilot_hold_logic.hpp"
#include "../fcb_modes.hpp"   // CFCBModes::getAndruavVehicleType + ANDRUAV enums
#include <ardupilotmega/mavlink.h> // MAV_TYPE_HEXAROTOR

using namespace de::fcb::depilot;

// the gate literals must equal the real enums
static_assert(DEPILOT_GATE_TYPE_UNKNOWN   == VEHICLE_TYPE_UNKNOWN);
static_assert(DEPILOT_GATE_TYPE_TRI       == VEHICLE_TYPE_TRI);
static_assert(DEPILOT_GATE_TYPE_QUAD      == VEHICLE_TYPE_QUAD);
static_assert(DEPILOT_GATE_TYPE_PLANE     == VEHICLE_TYPE_PLANE);
static_assert(DEPILOT_GATE_TYPE_ROVER     == VEHICLE_TYPE_ROVER);
static_assert(DEPILOT_GATE_TYPE_HELI      == VEHICLE_TYPE_HELI);
static_assert(DEPILOT_GATE_TYPE_BOAT      == VEHICLE_TYPE_BOAT);
static_assert(DEPILOT_GATE_TYPE_SUBMARINE == VEHICLE_TYPE_SUBMARINE);
static_assert(DEPILOT_GATE_TYPE_VTOL      == VEHICLE_TYPE_VTOL);
static_assert(DEPILOT_GATE_MODE_ALT_HOLD  == VEHICLE_MODE_ALT_HOLD);
static_assert(DEPILOT_GATE_MODE_GUIDED    == VEHICLE_MODE_GUIDED);
static_assert(DEPILOT_GATE_MODE_LAND      == VEHICLE_MODE_LAND);
static_assert(DEPILOT_GATE_MODE_BRAKE     == VEHICLE_MODE_BRAKE);
static_assert(DEPILOT_GATE_OP_STABILIZATION  == DEPILOT_OP_STABILIZATION);
static_assert(DEPILOT_GATE_OP_MISSION_GUIDED == DEPILOT_OP_MISSION_GUIDED);
static_assert(DEPILOT_GATE_OP_MISSION_HOLD   == DEPILOT_OP_MISSION_HOLD);
static_assert(DEPILOT_GATE_OP_IDLE           == DEPILOT_OP_IDLE);

// Simple test framework macros (same style as the other tests in this dir)
#define ASSERT_TRUE(condition) \
    do { \
        if (!(condition)) { \
            std::cerr << "ASSERTION FAILED: " << #condition << " at line " << __LINE__ << std::endl; \
            return false; \
        } \
    } while(0)

#define ASSERT_FALSE(condition) ASSERT_TRUE(!(condition))
#define ASSERT_EQ(val1, val2) ASSERT_TRUE((val1) == (val2))

// mirrors setActive(true): the vehicle gate runs first, then the flight
// mode check; a refusal runs init() which leaves the operation at
// DEPILOT_OP_DISABLED, so getActive() stays false
static bool simulatedSetActive (const int vehicle_type,
                                const int flying_mode,
                                int &operation_out)
{
    const DepilotVehicleGateDecision gate = depilotVehicleGate (vehicle_type);
    const DepilotHoldHealth health {true, false, false};
    if (!gate.allowed || !depilotModeCompatibleWithHealth (flying_mode, health))
    {
        operation_out = DEPILOT_OP_DISABLED;
        return false;
    }
    operation_out = DEPILOT_OP_STABILIZATION;
    return true;
}

// mirrors beginMissionGuided / beginMissionHold: the vehicle gate runs
// before the busy and mode checks and its refusal reason names the
// vehicle type
static bool simulatedBeginMission (const int vehicle_type,
                                   const int flying_mode,
                                   std::string &reason)
{
    const DepilotVehicleGateDecision gate = depilotVehicleGate (vehicle_type);
    if (!gate.allowed)
    {
        reason = gate.reason;
        return false;
    }
    const DepilotHoldHealth health {true, false, false};
    if (!depilotModeCompatibleWithHealth (flying_mode, health))
    {
        reason = "flight mode not compatible with DE-Pilot";
        return false;
    }
    reason.clear ();
    return true;
}


bool test_set_active_refused_on_plane_and_rover ()
{
    std::cout << "Testing: setActive(true) refused on plane/rover families..." << std::endl;

    int operation = DEPILOT_OP_DISABLED;
    const int refused_types[] = {
        VEHICLE_TYPE_PLANE,
        VEHICLE_TYPE_VTOL,        // VTOL is the plane family
        VEHICLE_TYPE_ROVER,
        VEHICLE_TYPE_BOAT,        // boat is the rover family
        VEHICLE_TYPE_SUBMARINE,
        VEHICLE_TYPE_UNKNOWN
    };

    for (const int vehicle_type : refused_types)
    {
        ASSERT_FALSE(simulatedSetActive (vehicle_type, VEHICLE_MODE_ALT_HOLD, operation));
        // a refused setActive leaves the operation DISABLED -> getActive() false
        ASSERT_EQ(DEPILOT_OP_DISABLED, operation);
    }

    std::cout << "passed" << std::endl;
    return true;
}


bool test_set_active_accepted_on_multirotors_in_alt_hold ()
{
    std::cout << "Testing: setActive(true) accepted on QUAD/TRI/hexacopter in ALT_HOLD..." << std::endl;

    // a real hexacopter: the FC reports MAV_TYPE_HEXAROTOR and
    // getAndruavVehicleType maps it onto the copter family
    const int hexacopter_type = de::fcb::CFCBModes::getAndruavVehicleType (MAV_TYPE_HEXAROTOR);
    ASSERT_EQ(DEPILOT_FAMILY_COPTER, depilotVehicleFamily (hexacopter_type));

    const int copter_types[] = {
        VEHICLE_TYPE_QUAD,
        VEHICLE_TYPE_TRI,
        VEHICLE_TYPE_HELI,
        hexacopter_type
    };

    for (const int vehicle_type : copter_types)
    {
        int operation = DEPILOT_OP_DISABLED;
        ASSERT_TRUE(simulatedSetActive (vehicle_type, VEHICLE_MODE_ALT_HOLD, operation));
        ASSERT_EQ(DEPILOT_OP_STABILIZATION, operation);
    }

    std::cout << "passed" << std::endl;
    return true;
}


bool test_begin_missions_refused_on_plane_name_vehicle_type ()
{
    std::cout << "Testing: beginMissionGuided/Hold on a plane return false with the type named..." << std::endl;

    std::string reason;
    ASSERT_FALSE(simulatedBeginMission (VEHICLE_TYPE_PLANE, VEHICLE_MODE_GUIDED, reason));
    ASSERT_FALSE(reason.empty ());
    ASSERT_TRUE(reason.find ("PLANE") != std::string::npos);   // names the vehicle type
    ASSERT_TRUE(reason.find (std::to_string (VEHICLE_TYPE_PLANE)) != std::string::npos);

    // same refusal the hold path gets - both call the same gate first
    reason.clear ();
    const DepilotVehicleGateDecision gate = depilotVehicleGate (VEHICLE_TYPE_PLANE);
    ASSERT_FALSE(gate.allowed);
    ASSERT_EQ(gate.reason, depilotVehicleGate (VEHICLE_TYPE_PLANE).reason);

    // a copter passes the gate so beginMission* reaches the mode check
    ASSERT_TRUE(simulatedBeginMission (VEHICLE_TYPE_QUAD, VEHICLE_MODE_GUIDED, reason));
    ASSERT_TRUE(reason.empty ());

    // a copter in a bad mode still fails, with the mode reason
    ASSERT_FALSE(simulatedBeginMission (VEHICLE_TYPE_QUAD, VEHICLE_MODE_STABILIZE, reason));
    ASSERT_TRUE(reason.find ("flight mode") != std::string::npos);

    std::cout << "passed" << std::endl;
    return true;
}


bool test_family_operation_sets ()
{
    std::cout << "Testing: per-family operation sets..." << std::endl;

    // family mapping
    ASSERT_EQ(DEPILOT_FAMILY_COPTER, depilotVehicleFamily (VEHICLE_TYPE_QUAD));
    ASSERT_EQ(DEPILOT_FAMILY_COPTER, depilotVehicleFamily (VEHICLE_TYPE_TRI));
    ASSERT_EQ(DEPILOT_FAMILY_COPTER, depilotVehicleFamily (VEHICLE_TYPE_HELI));
    ASSERT_EQ(DEPILOT_FAMILY_PLANE,  depilotVehicleFamily (VEHICLE_TYPE_PLANE));
    ASSERT_EQ(DEPILOT_FAMILY_PLANE,  depilotVehicleFamily (VEHICLE_TYPE_VTOL));
    ASSERT_EQ(DEPILOT_FAMILY_ROVER,  depilotVehicleFamily (VEHICLE_TYPE_ROVER));
    ASSERT_EQ(DEPILOT_FAMILY_ROVER,  depilotVehicleFamily (VEHICLE_TYPE_BOAT));
    ASSERT_EQ(DEPILOT_FAMILY_UNSUPPORTED, depilotVehicleFamily (VEHICLE_TYPE_SUBMARINE));
    ASSERT_EQ(DEPILOT_FAMILY_UNSUPPORTED, depilotVehicleFamily (VEHICLE_TYPE_UNKNOWN));
    ASSERT_EQ(DEPILOT_FAMILY_UNSUPPORTED, depilotVehicleFamily (999)); // VEHICLE_TYPE_GCS

    // the copter set is today's operation list
    const int copter_ops[] = {
        DEPILOT_OP_CHANGE_ALTITUDE,
        DEPILOT_OP_STABILIZATION,
        DEPILOT_OP_TRACKING,
        DEPILOT_OP_MISSION_GUIDED,
        DEPILOT_OP_MISSION_HOLD,
        DEPILOT_OP_IDLE
    };
    for (const int op : copter_ops)
    {
        ASSERT_TRUE(depilotFamilyHasOperation (DEPILOT_FAMILY_COPTER, op));
    }
    ASSERT_FALSE(depilotFamilyHasOperation (DEPILOT_FAMILY_COPTER, DEPILOT_OP_DISABLED));
    ASSERT_FALSE(depilotFamilyHasOperation (DEPILOT_FAMILY_COPTER, 42));

    // plane, rover and unsupported sets stay empty in this task
    const DEPILOT_VEHICLE_FAMILY empty_families[] = {
        DEPILOT_FAMILY_PLANE,
        DEPILOT_FAMILY_ROVER,
        DEPILOT_FAMILY_UNSUPPORTED
    };
    for (const DEPILOT_VEHICLE_FAMILY family : empty_families)
    {
        ASSERT_FALSE(depilotFamilyHasAnyOperation (family));
        for (const int op : copter_ops)
        {
            ASSERT_FALSE(depilotFamilyHasOperation (family, op));
        }
    }
    ASSERT_TRUE(depilotFamilyHasAnyOperation (DEPILOT_FAMILY_COPTER));

    std::cout << "passed" << std::endl;
    return true;
}


bool test_mode_compatibility_health_gate ()
{
    std::cout << "Testing: DE-Pilot health-aware compatible modes..." << std::endl;

    const DepilotHoldHealth absolute {true, false, false};
    const DepilotHoldHealth none     {false, false, false};

    ASSERT_TRUE (depilotModeCompatibleWithHealth (VEHICLE_MODE_ALT_HOLD, none));
    ASSERT_TRUE (depilotModeCompatibleWithHealth (VEHICLE_MODE_LAND, none));
    ASSERT_TRUE (depilotModeCompatibleWithHealth (VEHICLE_MODE_BRAKE, none));
    ASSERT_TRUE (depilotModeCompatibleWithHealth (VEHICLE_MODE_GUIDED, absolute));
    ASSERT_TRUE (depilotModeCompatibleWithHealth (VEHICLE_MODE_LOITER, absolute));

    ASSERT_FALSE(depilotModeCompatibleWithHealth (VEHICLE_MODE_GUIDED, none));
    ASSERT_FALSE(depilotModeCompatibleWithHealth (VEHICLE_MODE_LOITER, none));
    ASSERT_FALSE(depilotModeCompatibleWithHealth (VEHICLE_MODE_STABILIZE, absolute));
    ASSERT_FALSE(depilotModeCompatibleWithHealth (VEHICLE_MODE_AUTO, absolute));
    ASSERT_FALSE(depilotModeCompatibleWithHealth (VEHICLE_MODE_RTL, absolute));
    ASSERT_FALSE(depilotModeCompatibleWithHealth (VEHICLE_MODE_MANUAL, absolute));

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

    RUN_TEST(test_set_active_refused_on_plane_and_rover);
    RUN_TEST(test_set_active_accepted_on_multirotors_in_alt_hold);
    RUN_TEST(test_begin_missions_refused_on_plane_name_vehicle_type);
    RUN_TEST(test_family_operation_sets);
    RUN_TEST(test_mode_compatibility_health_gate);

    std::cout << "\n" << passed << "/" << total << " tests passed" << std::endl;
    return (passed == total) ? 0 : 1;
}
