#ifndef FCB_DE_PILOT_MANAGER_H_
#define FCB_DE_PILOT_MANAGER_H_

#include "../defines.hpp"
#include "fcb_de_pilot_change_altitude.hpp"
#include "fcb_de_pilot_idle.hpp"
#include "fcb_de_pilot_operation_base.hpp"
#include "fcb_de_pilot_manager_logic.hpp"
#include "fcb_de_pilot_stabilization.hpp"
#include "fcb_de_pilot_tracking.hpp"
#include "fcb_de_pilot_yaw_control.hpp"
#include "../fcb_facade.hpp"
#include <cstdint>
#include <string>
#include <vector>
#include <queue>

namespace de {
namespace fcb {
namespace depilot {

class CDEPilotManager {
public:
  static CDEPilotManager &getInstance() {
    static CDEPilotManager instance;
    return instance;
  }

  CDEPilotManager(CDEPilotManager const &) = delete;
  void operator=(CDEPilotManager const &) = delete;

private:
  CDEPilotManager() {}
  ~CDEPilotManager() = default;

public:
  // Manager interface
  void init();
  void updateOperations();
  void reloadParametersIfConfigChanged();

  void setActive(const bool active);

  /**
   * @brief TASK-P2-09: a mission-plan guided behaviour takes GUIDED - DE-Pilot
   *  becomes active with DEPILOT_OP_MISSION_GUIDED. Refused (false + reason)
   *  when DE-Pilot already runs another operation (the operator owns it) or
   *  the flight mode is not DE-Pilot compatible.
   */
  bool beginMissionGuided(std::string &reason);
  /// ends DE-Pilot only if it is still in DEPILOT_OP_MISSION_GUIDED
  void endMissionGuided();

  /**
   * @brief TASK-P4B-11: a mission-plan copter hold takes GUIDED - DE-Pilot
   *  becomes active with DEPILOT_OP_MISSION_HOLD. Refused (false + reason)
   *  when DE-Pilot already runs an operator operation; the caller then
   *  holds unowned (today's behaviour) and journals it. A mission guided
   *  (op 4) -> hold transition switches the op in place.
   */
  bool beginMissionHold(std::string &reason);
  /// ends DE-Pilot only if it is still in DEPILOT_OP_MISSION_HOLD
  void endMissionHold();

public:
  // Main Functions - These are the functions we call to trigger operations
  void do_ChangeAltitude(double target_altitude, bool enqueue = false);
  void do_Stabilize(bool enqueue = false);
  void do_Stabilize(uint64_t duration_ms, bool enqueue = false);
  void do_Tracking(bool enqueue = false);
  void do_Land(bool enqueue = false);
  void do_Wait(uint64_t duration_ms, bool enqueue = false);
  void do_SetYaw(double angle, double rate, bool is_clockwise,
                 bool is_relative);
public:
  // Getters & Setters
  inline bool getActive() const {
    return depilotManagerActive(static_cast<int>(m_de_pilot_operation));
  }

  inline bool getAllowRCControl() const { return m_allow_RCControl; }

  inline void setTargetAltitude(double altitude) {
    m_target_altitude = altitude;
  }

  // Operation management
  DRONEENGAGE_PILOT_OPERATION getCurrentOperation() const;
  bool isOperationActive(DRONEENGAGE_PILOT_OPERATION operation) const;

  // Queue management
  void clearOperationQueue();
  size_t getOperationQueueSize() const;

  // Target altitude management
  double getTargetAltitude() const;

public:
  void OnFlightModeChanged();

  
private:
  // Internal helper methods
  void setOperation(DRONEENGAGE_PILOT_OPERATION operation);
  void deactivateAllOperations();
  bool isCompatibleMode(bool notify = true);
  bool rejectIfInactive(const char *operation_name) const;
  CDEPilotOperationBase *
  getOperationInstance(DRONEENGAGE_PILOT_OPERATION operation) const;

  // Operation and sub-operation event dispatchers
  void emitOperationEvent(CDEPilotOperationBase& operation);
  void emitSubOperationEvent(const CDEPilotTaskBase& task);

  // Transition policy
  bool canAdvanceFromCurrentOperation() const;
  bool isYawTargetPending() const;

private:
  de::fcb::CFCBFacade& m_fcb_facade = de::fcb::CFCBFacade::getInstance();
            
  // Current operation state
  CDEPilotOperationBase *m_operation_instance = nullptr;
  double m_target_altitude = 0.0;

  // Operation queue
  std::queue<DepilotQueuedOperation> m_operation_queue;

  bool m_allow_RCControl = true;
  DRONEENGAGE_PILOT_OPERATION m_de_pilot_operation = DEPILOT_OP_DISABLED;
};

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_MANAGER_H_
