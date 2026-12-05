#ifndef FCB_DE_PILOT_VEHICLE_LOGIC_H_
#define FCB_DE_PILOT_VEHICLE_LOGIC_H_

/**
 * @file fcb_de_pilot_vehicle_logic.hpp
 * @brief pure decisions for the DE-Pilot vehicle gate (MV-0039): which
 *  vehicle family an ANDRUAV vehicle_type belongs to, whether DE-Pilot
 *  may activate on it at all, which flight modes count as DE-Pilot
 *  compatible, and the per-family operation set getOperationInstance
 *  reads. Primitives only - no MAVLink SDK, no module state;
 *  fcb_de_pilot_manager.cpp reads the vehicle snapshot at the boundary
 *  and static_asserts the literals below (same pattern as
 *  fcb_de_pilot_tracking_logic.hpp).
 */

#include <string>

namespace de
{
namespace fcb
{
namespace depilot
{

// literals kept in sync with ANDRUAV_UNIT_TYPE, ANDRUAV_UNIT_MODE and
// DRONEENGAGE_PILOT_OPERATION in defines.hpp by static_asserts in
// fcb_de_pilot_manager.cpp
constexpr int DEPILOT_GATE_TYPE_UNKNOWN   = 0;    // VEHICLE_TYPE_UNKNOWN
constexpr int DEPILOT_GATE_TYPE_TRI       = 1;    // VEHICLE_TYPE_TRI
constexpr int DEPILOT_GATE_TYPE_QUAD      = 2;    // VEHICLE_TYPE_QUAD
constexpr int DEPILOT_GATE_TYPE_PLANE     = 3;    // VEHICLE_TYPE_PLANE
constexpr int DEPILOT_GATE_TYPE_ROVER     = 4;    // VEHICLE_TYPE_ROVER
constexpr int DEPILOT_GATE_TYPE_HELI      = 5;    // VEHICLE_TYPE_HELI
constexpr int DEPILOT_GATE_TYPE_BOAT      = 6;    // VEHICLE_TYPE_BOAT
constexpr int DEPILOT_GATE_TYPE_SUBMARINE = 12;   // VEHICLE_TYPE_SUBMARINE
constexpr int DEPILOT_GATE_TYPE_VTOL      = 16;   // VEHICLE_TYPE_VTOL

constexpr int DEPILOT_GATE_MODE_ALT_HOLD = 7;     // VEHICLE_MODE_ALT_HOLD
constexpr int DEPILOT_GATE_MODE_GUIDED   = 9;     // VEHICLE_MODE_GUIDED
constexpr int DEPILOT_GATE_MODE_LAND     = 12;    // VEHICLE_MODE_LAND
constexpr int DEPILOT_GATE_MODE_BRAKE    = 17;    // VEHICLE_MODE_BRAKE

constexpr int DEPILOT_GATE_OP_CHANGE_ALTITUDE = 1;   // DEPILOT_OP_CHANGE_ALTITUDE
constexpr int DEPILOT_GATE_OP_STABILIZATION   = 2;   // DEPILOT_OP_STABILIZATION
constexpr int DEPILOT_GATE_OP_TRACKING        = 3;   // DEPILOT_OP_TRACKING
constexpr int DEPILOT_GATE_OP_MISSION_GUIDED  = 4;   // DEPILOT_OP_MISSION_GUIDED
constexpr int DEPILOT_GATE_OP_MISSION_HOLD    = 5;   // DEPILOT_OP_MISSION_HOLD
constexpr int DEPILOT_GATE_OP_IDLE            = 999; // DEPILOT_OP_IDLE

/**
 * @brief the vehicle families DE-Pilot knows. Each family owns its own
 *  operation set; only the copter set is filled today.
 */
enum DEPILOT_VEHICLE_FAMILY
{
    DEPILOT_FAMILY_COPTER = 0,
    DEPILOT_FAMILY_PLANE,
    DEPILOT_FAMILY_ROVER,
    DEPILOT_FAMILY_UNSUPPORTED
};

/**
 * @brief which family an ANDRUAV vehicle_type belongs to. TRI, QUAD,
 *  HELI and the other multirotor types are copter - hexa and octo
 *  frames arrive as QUAD (CFCBModes::getAndruavVehicleType maps every
 *  MAV_TYPE multirotor onto QUAD, TRI or HELI). VTOL flies the plane
 *  mode table, so it is the plane family; boat shares the rover mode
 *  table, so it is the rover family.
 */
inline DEPILOT_VEHICLE_FAMILY depilotVehicleFamily (const int vehicle_type)
{
    switch (vehicle_type)
    {
        case DEPILOT_GATE_TYPE_TRI:
        case DEPILOT_GATE_TYPE_QUAD:
        case DEPILOT_GATE_TYPE_HELI:
            return DEPILOT_FAMILY_COPTER;

        case DEPILOT_GATE_TYPE_PLANE:
        case DEPILOT_GATE_TYPE_VTOL:
            return DEPILOT_FAMILY_PLANE;

        case DEPILOT_GATE_TYPE_ROVER:
        case DEPILOT_GATE_TYPE_BOAT:
            return DEPILOT_FAMILY_ROVER;

        default:
            return DEPILOT_FAMILY_UNSUPPORTED;
    }
}

/**
 * @brief is an operation in the set of a family? the copter set is the
 *  current operation list; the plane and rover sets stay empty until a
 *  later task fills them (MV-0039), and an unsupported family has no
 *  set at all.
 */
inline bool depilotFamilyHasOperation (const DEPILOT_VEHICLE_FAMILY family,
                                       const int operation)
{
    if (family != DEPILOT_FAMILY_COPTER) return false;

    switch (operation)
    {
        case DEPILOT_GATE_OP_CHANGE_ALTITUDE:
        case DEPILOT_GATE_OP_STABILIZATION:
        case DEPILOT_GATE_OP_TRACKING:
        case DEPILOT_GATE_OP_MISSION_GUIDED:
        case DEPILOT_GATE_OP_MISSION_HOLD:
        case DEPILOT_GATE_OP_IDLE:
            return true;

        default:
            return false;
    }
}

/**
 * @brief does a family have an operation set at all? the gate refuses
 *  activation on a family with an empty (or missing) set.
 */
inline bool depilotFamilyHasAnyOperation (const DEPILOT_VEHICLE_FAMILY family)
{
    return family == DEPILOT_FAMILY_COPTER;
}

/**
 * @brief printable name of an ANDRUAV vehicle_type for refusal reasons.
 */
inline const char *depilotVehicleTypeName (const int vehicle_type)
{
    switch (vehicle_type)
    {
        case DEPILOT_GATE_TYPE_TRI:       return "TRI";
        case DEPILOT_GATE_TYPE_QUAD:      return "QUAD";
        case DEPILOT_GATE_TYPE_PLANE:     return "PLANE";
        case DEPILOT_GATE_TYPE_ROVER:     return "ROVER";
        case DEPILOT_GATE_TYPE_HELI:      return "HELI";
        case DEPILOT_GATE_TYPE_BOAT:      return "BOAT";
        case DEPILOT_GATE_TYPE_SUBMARINE: return "SUBMARINE";
        case DEPILOT_GATE_TYPE_VTOL:      return "VTOL";
        default:                          return "UNKNOWN";
    }
}

struct DepilotVehicleGateDecision
{
    bool allowed;                       // may DE-Pilot activate on this vehicle?
    DEPILOT_VEHICLE_FAMILY family;      // the resolved family
    std::string reason;                 // refusal text - empty when allowed
};

/**
 * @brief may DE-Pilot activate on this vehicle at all? only a family
 *  with an operation set may start - today that is the copter family.
 *  Copter throttle logic on a plane or a rover would drive the wrong
 *  surfaces, so the refusal reason names the vehicle type for the
 *  operator.
 */
inline DepilotVehicleGateDecision depilotVehicleGate (const int vehicle_type)
{
    const DEPILOT_VEHICLE_FAMILY family = depilotVehicleFamily (vehicle_type);
    if (depilotFamilyHasAnyOperation (family))
    {
        return {true, family, std::string()};
    }

    return {false, family,
            "DE-Pilot: vehicle type " +
            std::string(depilotVehicleTypeName (vehicle_type)) + " (" +
            std::to_string(vehicle_type) + ") has no DE-Pilot operation set"};
}

/**
 * @brief is a flight mode DE-Pilot compatible? the same mode list the
 *  manager enforced before MV-0039 - moved here so a unit test runs it.
 */
inline bool depilotModeCompatible (const int flying_mode)
{
    return flying_mode == DEPILOT_GATE_MODE_ALT_HOLD ||
           flying_mode == DEPILOT_GATE_MODE_LAND ||
           flying_mode == DEPILOT_GATE_MODE_BRAKE ||
           flying_mode == DEPILOT_GATE_MODE_GUIDED;
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_VEHICLE_LOGIC_H_
