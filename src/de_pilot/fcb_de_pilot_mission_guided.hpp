#ifndef FCB_DE_PILOT_MISSION_GUIDED_H_
#define FCB_DE_PILOT_MISSION_GUIDED_H_

#include "fcb_de_pilot_operation_base.hpp"
#include <string>

namespace de {
namespace fcb {
namespace depilot {

/**
 * @brief DE-Pilot operation for a mission-plan guided behaviour (TASK-P2-09
 *  orbit / goto started by the mission supervisor through the nav adapter).
 *
 *  DE-Pilot is the higher-level "DE flies the drone" mode: while a plan
 *  behaviour owns GUIDED, DE-Pilot is active with this operation so every
 *  DE component (GCS, mission load guard, RC override) sees one owner.
 *  The setpoints, lease and max timers stay in CNavAdapter - this operation
 *  only holds ownership. It never completes by itself: CNavAdapter ends it
 *  (CDEPilotManager::endMissionGuided). If an operator switches DE-Pilot to
 *  another operation or disables it, CNavAdapter sees the change and ends
 *  the behaviour with why:"depilot" (no on_end - the operator took over).
 */
class CDEPilotMissionGuided : public CDEPilotOperationBase {
public:
  static CDEPilotMissionGuided &getInstance() {
    static CDEPilotMissionGuided instance;
    return instance;
  }

  CDEPilotMissionGuided(CDEPilotMissionGuided const &) = delete;
  void operator=(CDEPilotMissionGuided const &) = delete;

private:
  CDEPilotMissionGuided() {
    m_my_operation = DEPILOT_OP_MISSION_GUIDED;
  }

public:
  void init() override {}
  void update() override {}           // CNavAdapter streams the setpoints
  void uninit() override {}
  void readConfigParameters() override {}
  void reloadParametersIfConfigChanged() override {}
  void setPhase(int phase) override { m_generic_phase = phase; }
  int getPhase() const override { return m_generic_phase; }
  void setActive(bool active) override { m_active = active; }
  bool getActive() const override { return m_active; }
  bool isCompleted() override { return false; }   // queued ops wait for it
  std::string getName() const override { return "Mission Guided"; }
};

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_MISSION_GUIDED_H_
