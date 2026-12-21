#ifndef FCB_DE_PILOT_YAW_CONTROL_H_
#define FCB_DE_PILOT_YAW_CONTROL_H_

#include "fcb_de_pilot_task_base.hpp"
#include "advanced_pid_controller.hpp"
#include <cstdint>
#include "../defines.hpp"

namespace de {
namespace fcb {
namespace depilot {

struct FCAttitudeDemand;

class CDEPilotYawControl : public CDEPilotTaskBase {
public:
  static CDEPilotYawControl &getInstance() {
    static CDEPilotYawControl instance;
    return instance;
  }

  CDEPilotYawControl(CDEPilotYawControl const &) = delete;
  void operator=(CDEPilotYawControl const &) = delete;

private:
  CDEPilotYawControl() {}

public:
  ~CDEPilotYawControl() {}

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
  bool isCompleted();

  // Task interface
  std::string getName() const override { return std::string("yaw_control"); }
  DEPILOT_TASK_STATE getTaskState() const override { return m_task_state; }
  void setTaskState(DEPILOT_TASK_STATE state) override { m_task_state = state; }
  std::string getEventContext() const override;

  // YAW control interface
  void setYawTarget(double angle, double rate, bool is_clockwise, bool is_relative);
  void clearYawTarget();
  bool isYawControlActive() const;
  void updateYawControl();
  void applyYawToAttitudeDemand(FCAttitudeDemand *demand, int flying_mode);

private:
  // Helper to compute the desired yaw rate in deg/s using sqrt_controller
  float calculateDesiredYawRateDeg(double angle_error_rad) const;

private:
  enum YawControlPhase { PHASE_IDLE, PHASE_ACTIVE, PHASE_COMPLETE };

  // YAW control phase
  YawControlPhase m_phase = PHASE_IDLE;

  // Yaw control member variables
  bool m_yaw_control_enabled = false;
  double m_target_yaw_angle = 0.0; // absolute target heading, deg - a relative request resolves at request time
  double m_target_yaw_rate = 0.0;  // requested rate limit, deg/s (0 = use m_default_yaw_rate)
  bool m_is_clockwise = true;      // Direction: true = clockwise, false = counter-clockwise
  bool m_is_relative = false;      // Mode: true = relative, false = absolute
  bool m_yaw_command_sent = false; // CONDITION_YAW already sent for the current target

  // Measured yaw rate from the adapter feedback, rad/s clockwise
  double m_current_yaw_rate = 0.0;
  // Configuration parameters
  double m_default_yaw_rate = 30.0; // deg/sec
  double m_yaw_deadband = 0.05;     // rad (~2.86 degrees) - angle error deadband

  // Yaw controller parameters in the degrees domain: m_yaw_p is the
  // angle-domain gain of the sqrt_controller (deg -> deg/s). The
  // controller-specific trim loop lives in the flight-controller adapter.
  double m_yaw_p = 8.0;               // sqrt_controller angle-domain gain
  double m_yaw_max_accel = 180.0;     // deg/s^2 - max angular acceleration for sqrt_controller
};

} // namespace depilot
} // namespace fcb
} // namespace de

#endif // FCB_DE_PILOT_YAW_CONTROL_H_
