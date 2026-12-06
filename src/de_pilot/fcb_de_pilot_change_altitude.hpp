#ifndef FCB_DE_PILOT_CHANGE_ALTITUDE_H_
#define FCB_DE_PILOT_CHANGE_ALTITUDE_H_

#include <cstdint>
#include <string>
#include "fcb_de_pilot_operation_base.hpp"
#include "fcb_de_pilot_altitude_logic.hpp"
#include "advanced_pid_controller.hpp"

namespace de {
namespace fcb {
namespace depilot {

class CDEPilotChangeAltitude : public CDEPilotOperationBase {
public:
    static CDEPilotChangeAltitude &getInstance() {
        static CDEPilotChangeAltitude instance;
        return instance;
    }

    CDEPilotChangeAltitude(CDEPilotChangeAltitude const &) = delete;
    void operator=(CDEPilotChangeAltitude const &) = delete;

private:
    CDEPilotChangeAltitude() 
        : m_throttle_pid_controller(0.5, 0.0, 0.0, 0.01, 400.0, 500.0, 150.0, true, 0.2) {
        m_my_operation = DEPILOT_OP_CHANGE_ALTITUDE;
        // Initialize with default PID parameters
        // Parameters: kp, ki, kd, dt, integral_max, max_min_value, feedforward_gain, advanced_antiwindup, derivative_filter_alpha
        // integral_max: 400.0 (matches original max_integral = 4.0 * 100 scale factor)
        // max_min_value: 500.0 (PWM output limit)
        // Will be reconfigured in readConfigParameters()
    }

public:
    ~CDEPilotChangeAltitude() {}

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
    void startWithParameter(double parameter) override;
    void startAltitudeChange(double target_altitude);
    bool isCompleted() override;
    bool isYawSupported() const override { return true; }
    std::string getName() const override { return "change_altitude"; }

private:
    // Class-specific interface
    
    void updateTakeoff();
    void abortAltitudeChange(const std::string &failure_reason = std::string());
    void notifyAltitudeStart(double target_altitude);
    void notifyAltitudeTerminal(bool failure, const std::string &detail);
    bool isTakeoffComplete() const;
    bool isTakeoffActive() const;
    bool isAltitudeReached() const;
    bool isAltitudeControlActive() const;
    void stopAltitudeControl();
    void determineAscendDescendPhase();
    void sendNeutralSticks();
    void sendAltHoldSticks(double current_altitude, uint64_t now_us,
                           const ANDRUAV_VEHICLE_INFO &vehicle_info);
    float calculateClimbRate(double current_altitude);
private:
    enum AltitudeControlPhase {
        PHASE_IDLE,
        PHASE_ARM_CHECK,
        PHASE_ARMED,
        PHASE_ASCENDING,
        PHASE_DESCENDING,
        PHASE_COMPLETE,
        PHASE_ABORTED
    };

    // Takeoff-specific member variables (base class provides m_active, m_generic_phase, m_phase_start_time, m_last_update_time)
    AltitudeControlPhase m_phase = PHASE_IDLE;
    double m_target_altitude = 0.0;
    double m_start_altitude = 0.0;
    uint64_t m_start_time = 0;
    
    // PID controller state (replaced by advanced PID controller)
    // double m_last_error = 0.0;  // Now managed by CAdvancedPIDController
    // double m_integral = 0.0;     // Now managed by CAdvancedPIDController
    
    // Advanced PID controller for throttle control
    CAdvancedPIDController m_throttle_pid_controller;
    
    // Configuration parameters
    double m_max_climb_rate = 2.5;          // m/s
    uint64_t m_timeout_ms = 10000;          // ms - smart timeout based on climb rate
    double m_pid_p = 0.5;
    double m_pid_i = 0.0;  // Disabled - use only P control
    double m_pid_d = 0.0;  // Disabled - use only P control
    double m_deadband = 0.5;                // meters
    double m_max_accel = 2.5;               // m/s^2 - max acceleration/deceleration for sqrt_controller

    // Climb rate tracking for smart timeout - the climb rate itself
    // comes straight from GLOBAL_POSITION_INT.vz each cycle (GL-0404 C17)
    double m_current_climb_rate = 0.0;
    uint64_t m_zero_climb_rate_start_time = 0;  // Track when climb rate became zero
    // last trim-PID update, us - the PID gets the measured dt (GL-0404 C15)
    uint64_t m_throttle_pid_last_update_us = 0;

    // Guided altitude command dedup (B10): the command goes out once per
    // target altitude, not on every 100 ms update cycle
    bool m_guided_altitude_command_sent = false;
    double m_guided_command_altitude = 0.0;

    // Operator text notice budget (GL-0404 D20): one start notice and one
    // terminal completion/failure notice for one altitude operation
    AltitudeOperatorNoticeState m_operator_notice_state;

};

} // namespace depilot
} // namespace fcb
} // namespace de

#endif
