#ifndef FCB_DE_PILOT_TRACKING_H_
#define FCB_DE_PILOT_TRACKING_H_

#include "fcb_de_pilot_operation_base.hpp"
#include <string>
#include <cstdint>

namespace de {
namespace fcb {
namespace depilot {

class CDEPilotTracking : public CDEPilotOperationBase {
public:
  static CDEPilotTracking &getInstance() {
    static CDEPilotTracking instance;
    return instance;
  }

  CDEPilotTracking(CDEPilotTracking const &) = delete;
  void operator=(CDEPilotTracking const &) = delete;

private:
  CDEPilotTracking() {
    m_my_operation = DEPILOT_OP_TRACKING;
  }

public:
  ~CDEPilotTracking() {}

  public:
  // Base class interface implementation
  void init() override;
  void update() override;
  void uninit() override;
  void readConfigParameters() override;
  void reloadParametersIfConfigChanged() override;
  void setPhase(int phase) override;
  int getPhase() const override;
  void setActive(bool active) override;
  bool getActive() const override;
  bool isCompleted() override;
  bool isYawSupported() const override { return true; }
  std::string getName() const override { return "object tracking"; }

  public:
  // Class-specific interface
  void startTracking();
  void stopTracking();
  bool isTrackingActive() const;
  void updateTrackingTimestamp(); // Called by CTrackingManager when tracking data is received
  void processTrackingData(double x_ratio, double yz_ratio);

private:
  enum TrackingPhase { 
    PHASE_IDLE, 
    PHASE_ARM_CHECK,
    PHASE_ARMED,
    PHASE_INITIALIZING, 
    PHASE_TRACKING, 
    PHASE_COMPLETE 
  };

  // Tracking-specific member variables
  TrackingPhase m_phase = PHASE_IDLE;
  
  // Configuration parameters
  // GL-0404 A2: a detection must never start the motors on its own -
  // auto-engage is off unless the operator enables it in the config
  bool m_auto_enable_on_detection = false;
  uint64_t m_tracking_timeout_us = 5000000; // 5 seconds timeout
  uint64_t m_last_tracking_update_time_us = 0; // same monotonic us clock as the timeout
};

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_TRACKING_H_
