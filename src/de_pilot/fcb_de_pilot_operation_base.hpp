#ifndef FCB_de_pilot_operation_BASE_H_
#define FCB_de_pilot_operation_BASE_H_

#include <cstdint>
#include "fcb_de_pilot_lifecycle_base.hpp"
#include "../defines.hpp"

namespace de {
namespace fcb {
namespace depilot {

class CDEPilotOperationBase : public CDEPilotLifecycleBase {
public:
    virtual ~CDEPilotOperationBase() = default;

    // Operation-specific interface
    //
    // isCompleted() rule for each operation:
    // - CHANGE_ALTITUDE completes in its terminal COMPLETE or ABORTED phase.
    // - TRACKING completes when tracking has stopped and returned to IDLE.
    // - Timed STABILIZATION completes only after its duration. Infinite
    //   STABILIZATION is always complete so the fallback operation never
    //   blocks the queue.
    // - IDLE never completes; it is the terminal state after a Land request.
    // - MISSION_GUIDED and MISSION_HOLD never complete by themselves; the
    //   mission owner ends them through endMissionGuided/endMissionHold.
    virtual bool isCompleted() = 0;
    virtual DRONEENGAGE_PILOT_OPERATION getOperation() { return m_my_operation; }
    virtual bool isYawSupported() const { return false; }

    /**
     * @brief start the operation-specific part of an immediate or queued
     *  request after the operation switch. CHANGE_ALTITUDE reads an altitude
     *  in metres; timed STABILIZATION reads a duration in milliseconds.
     *  Operations without a start parameter ignore it.
     */
    virtual void startWithParameter(double parameter) { (void)parameter; }

    // Each operation class provides its own name (can be vehicle-specific)
    virtual std::string getName() const = 0;

protected:
    // Operation identifier
    DRONEENGAGE_PILOT_OPERATION m_my_operation;
};

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_m_de_pilot_operation_BASE_H_
