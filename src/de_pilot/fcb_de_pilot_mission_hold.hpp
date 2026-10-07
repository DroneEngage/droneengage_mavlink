#ifndef FCB_DE_PILOT_MISSION_HOLD_H_
#define FCB_DE_PILOT_MISSION_HOLD_H_

#include "fcb_de_pilot_operation_base.hpp"
#include <string>

namespace de {
namespace fcb {
namespace depilot {

/**
 * @brief DE-Pilot operation for a mission-plan hold (TASK-P4B-11): a
 *  copter hold entered through the nav adapter (upload_start, "hold",
 *  "pause", guided on_end:"hold", mode "loiter") is GUIDED with a pinned
 *  target, owned by this operation so every DE component (GCS, mission
 *  load guard, RC override) sees one owner.
 *
 *  The pin target and re-pin live in CNavAdapter - this operation only
 *  holds ownership. It never completes by itself: CNavAdapter ends it
 *  (CDEPilotManager::endMissionHold). If an operator switches DE-Pilot to
 *  another operation or disables it, CNavAdapter sees the change and ends
 *  the hold with why:"depilot" (the operator took over).
 */
class CDEPilotMissionHold : public CDEPilotOperationBase {
public:
  static CDEPilotMissionHold &getInstance() {
    static CDEPilotMissionHold instance;
    return instance;
  }

  CDEPilotMissionHold(CDEPilotMissionHold const &) = delete;
  void operator=(CDEPilotMissionHold const &) = delete;

private:
  CDEPilotMissionHold() {
    m_my_operation = DEPILOT_OP_MISSION_HOLD;
  }

public:
  void init() override {}
  void update() override {}           // CNavAdapter owns the pinned target
  void uninit() override {}
  void readConfigParameters() override {}
  void reloadParametersIfConfigChanged() override {}
  void setPhase(int phase) override { m_generic_phase = phase; }
  int getPhase() const override { return m_generic_phase; }
  void setActive(bool active) override { m_active = active; }
  bool getActive() const override { return m_active; }
  bool isCompleted() override { return false; }   // queued ops wait for it
  std::string getName() const override { return "Mission Hold"; }
};

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_MISSION_HOLD_H_
