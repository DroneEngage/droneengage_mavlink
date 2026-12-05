#ifndef FCB_DE_PILOT_IDLE_H_
#define FCB_DE_PILOT_IDLE_H_

#include "fcb_de_pilot_operation_base.hpp"
#include <string>
#include <cstdint>

namespace de {
namespace fcb {
namespace depilot {

class CDEPilotIdle : public CDEPilotOperationBase {
public:
  static CDEPilotIdle &getInstance() {
    static CDEPilotIdle instance;
    return instance;
  }

  CDEPilotIdle(CDEPilotIdle const &) = delete;
  void operator=(CDEPilotIdle const &) = delete;

private:
  CDEPilotIdle() {
    m_my_operation = DEPILOT_OP_IDLE;
  }

public:
  void init() override {}
  void update() override {}
  void uninit() override {}
  void readConfigParameters() override {}
  void reloadParametersIfConfigChanged() override {}
  void setPhase(int phase) override { m_generic_phase = phase; }
  int getPhase() const override { return m_generic_phase; }
  void setActive(bool active) override { m_active = active; }
  bool getActive() const override { return m_active; }
  bool isCompleted() override { return false; }
  std::string getName() const override { return "idle"; }
};

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_IDLE_H_