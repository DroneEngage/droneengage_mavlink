#ifndef FCB_DE_PILOT_MANAGER_LOGIC_H_
#define FCB_DE_PILOT_MANAGER_LOGIC_H_

/**
 * @file fcb_de_pilot_manager_logic.hpp
 * @brief pure decisions for the DE-Pilot manager state and queue faults
 *  (GL-0404 B5/B6/B8/B9, MV-0040). Primitives and small templates only -
 *  no MAVLink SDK, no module state; fcb_de_pilot_manager.cpp reads the
 *  vehicle snapshot and the concrete operations at the boundary.
 */

namespace de
{
namespace fcb
{
namespace depilot
{

// literals kept in sync with DRONEENGAGE_PILOT_OPERATION in defines.hpp
// by static_asserts in fcb_de_pilot_manager.cpp
constexpr int DEPILOT_MANAGER_OP_DISABLED         = 0;
constexpr int DEPILOT_MANAGER_OP_CHANGE_ALTITUDE  = 1;
constexpr int DEPILOT_MANAGER_OP_STABILIZATION    = 2;
constexpr int DEPILOT_MANAGER_OP_TRACKING         = 3;
constexpr int DEPILOT_MANAGER_OP_MISSION_GUIDED   = 4;
constexpr int DEPILOT_MANAGER_OP_MISSION_HOLD     = 5;
constexpr int DEPILOT_MANAGER_OP_IDLE             = 999;

/**
 * @brief one queued operation. parameter carries the altitude in metres
 *  for CHANGE_ALTITUDE and the duration in milliseconds for timed
 *  STABILIZATION; has_parameter decides whether the new operation gets a
 *  start parameter after the operation switch.
 */
struct DepilotQueuedOperation
{
    int operation = DEPILOT_MANAGER_OP_DISABLED;
    double parameter = 0.0;
    bool has_parameter = false;
};

/**
 * @brief the operation enum is the one source of truth for whether
 *  DE-Pilot is active. There is deliberately no parallel enabled flag:
 *  a disabled operation means DE-Pilot is off, every other operation
 *  means DE-Pilot is on (B8).
 */
inline bool depilotManagerActive (const int operation)
{
    return operation != DEPILOT_MANAGER_OP_DISABLED;
}

/**
 * @brief the state transition every shutdown path shares. The caller
 *  still closes the concrete operation; this helper only owns the
 *  manager state truth.
 */
template<typename TOperation>
inline void depilotManagerMarkShutdown (TOperation &operation)
{
    operation = static_cast<TOperation>(DEPILOT_MANAGER_OP_DISABLED);
}

/**
 * @brief a plan guided behaviour may begin when DE-Pilot is off, or
 *  replace/re-enter the same plan guided ownership.
 */
inline bool depilotMissionGuidedMayBegin (const int operation)
{
    return operation == DEPILOT_MANAGER_OP_DISABLED ||
           operation == DEPILOT_MANAGER_OP_MISSION_GUIDED;
}

/**
 * @brief a plan hold may begin when DE-Pilot is off, replace a plan
 *  guided behaviour, or re-enter the same hold ownership.
 */
inline bool depilotMissionHoldMayBegin (const int operation)
{
    return operation == DEPILOT_MANAGER_OP_DISABLED ||
           operation == DEPILOT_MANAGER_OP_MISSION_GUIDED ||
           operation == DEPILOT_MANAGER_OP_MISSION_HOLD;
}

/**
 * @brief close the current operation. uninit() runs first so the
 *  operation can release the resource it owns (tracking session, RC
 *  control, timers); the explicit setActive(false) then leaves the
 *  singleton inactive even when its uninit() is a no-op (B9).
 */
template<typename TOperation>
inline void depilotShutdownOperation (TOperation *operation)
{
    if (operation == nullptr) return;

    operation->uninit();
    operation->setActive(false);
}

/**
 * @brief the activation order every operation switch shares.
 */
template<typename TOperation>
inline void depilotActivateOperation (TOperation *operation)
{
    if (operation == nullptr) return;

    operation->init();
    operation->setActive(true);
}

/**
 * @brief a pending yaw target may hand control only to an operation
 *  that knows how to continue it. Once the yaw service clears the
 *  target, even an operation without yaw support (IDLE/Land) may run.
 */
template<typename TOperation>
inline bool depilotMayAdvanceToQueuedOperation (
    const bool yaw_target_pending,
    const TOperation *next_operation)
{
    if (!yaw_target_pending) return true;
    return next_operation != nullptr && next_operation->isYawSupported();
}

/**
 * @brief start the parameter part of a queued operation on the instance
 *  that is active after the switch. The operation type is deliberately
 *  not cast: CDEPilotOperationBase::startWithParameter is virtual, so a
 *  timed STABILIZATION reaches the stabilization instance and a queued
 *  altitude reaches the altitude instance (B5).
 */
template<typename TOperation>
inline void depilotStartQueuedOperation (
    TOperation *operation_instance,
    const DepilotQueuedOperation &queued_operation)
{
    if (operation_instance == nullptr ||
        !operation_instance->getActive() ||
        !queued_operation.has_parameter) {
        return;
    }

    operation_instance->startWithParameter(queued_operation.parameter);
}

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_MANAGER_LOGIC_H_
