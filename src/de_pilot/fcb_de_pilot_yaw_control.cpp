#include "fcb_de_pilot_yaw_control.hpp"
#include "fcb_de_pilot_yaw_logic.hpp"
#include "fcb_de_pilot_stick_params.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../fcb_main.hpp"
#include "../de_common/de_databus/de_facade_base.hpp"
#include <sstream>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <mavlink_command.h>
#include <mavlink_sdk.h>
#include <vehicle.h>
#include "../defines.hpp"

using namespace de::fcb::depilot;

void CDEPilotYawControl::init() {
  readConfigParameters();

  m_active = false;
  m_phase = PHASE_IDLE;
  m_phase_start_time = get_time_usec_monotonic() / 1000;
  m_last_update_time = m_phase_start_time;
  m_generic_phase = static_cast<int>(m_phase);

  m_yaw_control_enabled = false;
  m_target_yaw_angle = 0.0;
  m_target_yaw_rate = 0.0;
  m_yaw_command_sent = false;

  m_yaw_pid_controller.reset();

  m_current_yaw_rate = 0.0;
  m_yaw_pid_last_update_us = 0;
  setTaskState(DEPILOT_TASK_STATE::REQUESTED);

  std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPilotYawControl: Initialized"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

void CDEPilotYawControl::update() {
  updateYawControl();
}

void CDEPilotYawControl::uninit() {
  m_yaw_control_enabled = false;
  m_target_yaw_angle = 0.0;
  m_target_yaw_rate = 0.0;
  m_yaw_command_sent = false;
  m_active = false;
  m_phase = PHASE_IDLE;
  m_generic_phase = static_cast<int>(m_phase);
  setTaskState(DEPILOT_TASK_STATE::CANCELLED);
}

void CDEPilotYawControl::readConfigParameters() {
  de::CConfigFile &cConfigFile = de::CConfigFile::getInstance();
  const Json_de &jsonConfig = cConfigFile.GetConfigJSON();

  if (jsonConfig.contains("de_pilot")) {
    const Json_de &de_pilot_root = jsonConfig["de_pilot"];

    if (de_pilot_root.contains("stabilization")) {
      const Json_de &stabilization_config = de_pilot_root["stabilization"];

      if (stabilization_config.contains("default_yaw_rate")) {
        m_default_yaw_rate = stabilization_config["default_yaw_rate"].get<double>();
      }
      if (stabilization_config.contains("yaw_p")) {
        m_yaw_p = stabilization_config["yaw_p"].get<double>();
      }
      if (stabilization_config.contains("yaw_trim_p")) {
        m_yaw_trim_p = stabilization_config["yaw_trim_p"].get<double>();
      }
      if (stabilization_config.contains("yaw_trim_i")) {
        m_yaw_trim_i = stabilization_config["yaw_trim_i"].get<double>();
      }
      if (stabilization_config.contains("yaw_trim_d")) {
        m_yaw_trim_d = stabilization_config["yaw_trim_d"].get<double>();
      }
      if (stabilization_config.contains("yaw_max_accel")) {
        m_yaw_max_accel = stabilization_config["yaw_max_accel"].get<double>();
      }
      if (stabilization_config.contains("yaw_deadband")) {
        m_yaw_deadband = stabilization_config["yaw_deadband"].get<double>();
      }

      // Configure the trim PID with its own small gains - the dt is
      // measured each update cycle (GL-0404 C15), not fixed
      m_yaw_pid_controller.setPID(m_yaw_trim_p, m_yaw_trim_i, m_yaw_trim_d);
    }
  }
}

void CDEPilotYawControl::reloadParametersIfConfigChanged() {
  readConfigParameters();
  m_yaw_pid_controller.setPID(m_yaw_trim_p, m_yaw_trim_i, m_yaw_trim_d);
}

void CDEPilotYawControl::setPhase(int phase) {
  const YawControlPhase old_phase = m_phase;
  m_generic_phase = phase;
  m_phase = static_cast<YawControlPhase>(phase);
  m_phase_start_time = get_time_usec_monotonic() / 1000;
  
  std::cout << _INFO_CONSOLE_BOLD_TEXT 
            << "DEPilotYawControl: Phase changed from " << old_phase 
            << " to " << m_phase 
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
            
  // Send context notification for phase change
  std::string target;
  target = "_GD_";
  std::string phase_names[] = {"IDLE", "ACTIVE", "COMPLETED"};
  std::string old_phase_name = (old_phase >= 0 && old_phase < 3) ? phase_names[old_phase] : "UNKNOWN";
  std::string new_phase_name = (m_phase >= 0 && m_phase < 3) ? phase_names[m_phase] : "UNKNOWN";
  std::string notification_msg = "DE-Pilot: Yaw control phase changed from " + old_phase_name + " to " + new_phase_name;
  
  de::comm::CFacade_Base::getInstance().sendErrorMessage(
      target,
      ERROR_USER_DEFINED,
      ERROR_TYPE_ERROR_MODULE,
      NOTIFICATION_TYPE_INFO,
      notification_msg);
}

int CDEPilotYawControl::getPhase() const {
  return m_generic_phase;
}

void CDEPilotYawControl::setActive(bool active) {
  const bool old_active = m_active;
  m_active = active;
  if (active) {
    m_phase = PHASE_ACTIVE;
    m_phase_start_time = get_time_usec_monotonic() / 1000;
    std::cout << _INFO_CONSOLE_BOLD_TEXT 
              << "DEPilotYawControl: Yaw control activated (was " 
              << (old_active ? "active" : "inactive") << ")"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
              
    // Send context notification for activation
    std::string target;
    target = "_GD_";
    std::string notification_msg = "DE-Pilot: Yaw control activated";
    
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        target,
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        notification_msg);
  } else {
    m_phase = PHASE_IDLE;
    std::cout << _INFO_CONSOLE_BOLD_TEXT 
              << "DEPilotYawControl: Yaw control deactivated"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
              
    // Send context notification for deactivation
    std::string target;
    target = "_GD_";
    std::string notification_msg = "DE-Pilot: Yaw control deactivated";
    
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        target,
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        notification_msg);
  }
  m_generic_phase = static_cast<int>(m_phase);
}

bool CDEPilotYawControl::getActive() const {
  return m_active;
}

bool CDEPilotYawControl::isCompleted() {
  return m_task_state == DEPILOT_TASK_STATE::COMPLETED;
}

void CDEPilotYawControl::setYawTarget(double angle, double rate, bool is_clockwise, bool is_relative) {
  // Validate angle range
  if (angle < -360.0 || angle > 360.0) {
    std::string target;
    target = "_GD_";
    std::string error_msg;
    error_msg = "DE-Pilot: Invalid yaw angle " + std::to_string(angle) + " - must be between -360 and 360 degrees";
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        target,
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        error_msg);
    return;
  }
  
  // B7: resolve a relative request to an absolute heading once, here -
  // target = heading at request + angle (sign from is_clockwise). The
  // GUIDED command and the RC loop then steer one fixed heading and the
  // angle is never added again.
  double heading_at_request_deg = 0.0;
  if (is_relative) {
    const auto &attitude = mavlinksdk::CVehicle::getInstance().getMsgAttitude();
    heading_at_request_deg = wrapAngleRad(attitude.yaw) * 180.0 / M_PI;
  }
  m_target_yaw_angle = resolveYawTargetDeg(angle, heading_at_request_deg,
                                           is_clockwise, is_relative);
  m_target_yaw_rate = rate; // B7: the requested rate is the limit
  m_is_clockwise = is_clockwise;
  m_is_relative = is_relative;
  m_yaw_command_sent = false; // B7: new target - send CONDITION_YAW once
  m_yaw_pid_last_update_us = 0;
  m_yaw_control_enabled = true;
  m_active = true;
  m_phase = PHASE_ACTIVE;
  m_generic_phase = static_cast<int>(m_phase);
  setTaskState(DEPILOT_TASK_STATE::ACTIVE);
#ifdef DEBUG
  std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPilotYawControl: Yaw target set"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
  std::cout << "  - Target angle: " << m_target_yaw_angle << " deg" << std::endl;
  std::cout << "  - Direction: " << (is_clockwise ? "Clockwise" : "Counter-clockwise") << std::endl;
  std::cout << "  - Mode: " << (is_relative ? "Relative" : "Absolute") << std::endl;
#endif  
}

void CDEPilotYawControl::clearYawTarget() {
  m_yaw_control_enabled = false;
  m_target_yaw_angle = 0.0;
  m_target_yaw_rate = 0.0;
  m_yaw_command_sent = false;
  m_active = false;
  m_phase = PHASE_IDLE;
  m_generic_phase = static_cast<int>(m_phase);
  setTaskState(DEPILOT_TASK_STATE::CANCELLED);

  std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPilotYawControl: Yaw control cleared"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

bool CDEPilotYawControl::isYawControlActive() const {
  return m_yaw_control_enabled;
}

void CDEPilotYawControl::updateYawControl() {
  if (!m_yaw_control_enabled) {
    return;
  }

  const auto &attitude = mavlinksdk::CVehicle::getInstance().getMsgAttitude();
  double current_heading = attitude.yaw;

  while (current_heading < 0)
    current_heading += 2 * M_PI;
  while (current_heading >= 2 * M_PI)
    current_heading -= 2 * M_PI;

  const uint64_t now = get_time_usec_monotonic();
  // GL-0404 C17: the yaw rate comes straight from ATTITUDE.yawspeed
  // (rad/s), not from a heading difference every 0.2 s
  m_current_yaw_rate = attitude.yawspeed;

  // B6: arrival inside the heading deadband completes the yaw task. The
  // pending flag must clear here; otherwise a queued operation without yaw
  // support (Land/IDLE) waits forever.
  const double target_heading = wrapAngleRad(m_target_yaw_angle * M_PI / 180.0);
  const double angle_error = angleErrorRad(target_heading - wrapAngleRad(attitude.yaw));
  if (yawTargetReached(angle_error, m_yaw_deadband)) {
    m_yaw_control_enabled = false;
    m_active = false;
    m_phase = PHASE_COMPLETE;
    m_generic_phase = static_cast<int>(m_phase);
    m_yaw_pid_controller.reset();
    m_yaw_pid_last_update_us = 0;
    setTaskState(DEPILOT_TASK_STATE::COMPLETED);

    std::cout << _SUCCESS_CONSOLE_TEXT_
              << "DEPilotYawControl: Yaw target reached"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return;
  }

  // Log yaw control progress every 3 seconds
  static uint64_t last_yaw_progress_log = 0;
  if (now - last_yaw_progress_log > 3000000) { // 3 seconds
    std::cout << _INFO_CONSOLE_BOLD_TEXT 
              << "DEPilotYawControl: Active - target: " << m_target_yaw_angle 
              << "°, current: " << (current_heading * 180.0 / M_PI) 
              << "°, rate: " << (m_current_yaw_rate * 180.0 / M_PI) << "°/s"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    last_yaw_progress_log = now;
    
    // Send context notification for yaw progress
    std::string target;
    target = "_GD_";
    double current_heading_deg = current_heading * 180.0 / M_PI;
    double current_yaw_rate_deg = m_current_yaw_rate * 180.0 / M_PI;
    std::string notification_msg = "DE-Pilot: Yaw control active - target: " + 
                                 std::to_string(m_target_yaw_angle) + "°, current: " +
                                 std::to_string(current_heading_deg) + "°, rate: " +
                                 std::to_string(current_yaw_rate_deg) + "°/s";
    
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        target,
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        notification_msg);
  }

  m_last_update_time = get_time_usec_monotonic() / 1000;
}

void CDEPilotYawControl::applyYawToRCChannels(uint16_t rc_channels[], int flying_mode) {
  if (!m_yaw_control_enabled) {
    return;
  }


  if (flying_mode != VEHICLE_MODE_GUIDED && flying_mode != VEHICLE_MODE_BRAKE) {
    const auto &attitude = mavlinksdk::CVehicle::getInstance().getMsgAttitude();
    const double current_heading = wrapAngleRad(attitude.yaw);
    const uint64_t now = get_time_usec_monotonic();

    // B7: m_target_yaw_angle is already the resolved absolute heading -
    // a relative request was folded into it in setYawTarget.
    const double target_heading = wrapAngleRad(m_target_yaw_angle * M_PI / 180.0);

    const double angle_error = angleErrorRad(target_heading - current_heading);

    const AltHoldStickConfig stick = altHoldStickConfig();

    uint16_t pwm = yawPwmForYawRate(stick.stick_params, 0.0); // channel trim
    float desired_yaw_rate_degs = 0.0;
    double rate_error_degs = 0.0;
    double trim_pwm = 0.0;

    // Check if within deadband - if so, send neutral and let ArduPilot stabilize
    if (std::abs(angle_error) < m_yaw_deadband) {
      // Within deadband - send neutral PWM and reset PID; the timestamp
      // resets too or the first dt after the deadband is the whole gap
      m_yaw_pid_controller.reset();
      m_yaw_pid_last_update_us = 0;
#ifdef DEBUG
      std::cout << "  - YAW Control (RC): WITHIN DEADBAND - Neutral" << std::endl;
#endif
    } else {
      // GL-0404 C16/C17: the sqrt_controller desired yaw rate maps
      // straight to the yaw stick position ArduPilot reads back as that
      // rate (PILOT_Y_RATE), and the trim PID only nudges it on the
      // measured rate error. Everything is in the degrees domain now.
      desired_yaw_rate_degs = calculateDesiredYawRateDeg(angle_error);
      const double current_yaw_rate_degs = m_current_yaw_rate * 180.0 / M_PI;
      rate_error_degs = desired_yaw_rate_degs - current_yaw_rate_degs;

      // Measured dt for the trim PID (GL-0404 C15)
      m_yaw_pid_controller.setDeltaTime(
          measuredPidDt(now, m_yaw_pid_last_update_us));
      m_yaw_pid_last_update_us = now;

      trim_pwm = m_yaw_pid_controller.calculate(rate_error_degs, 0.0);

      pwm = stickPwmWithTrim(
          yawPwmForYawRate(stick.stick_params, desired_yaw_rate_degs),
          trim_pwm, stick.yaw_trim_max,
          stick.stick_params.yaw_min_pwm, stick.stick_params.yaw_max_pwm);
    }

#ifdef DEBUG
    std::cout << "  - YAW Control (RC):" << std::endl;
    std::cout << "    - Current heading: " << current_heading << " rad" << std::endl;
    std::cout << "    - Target heading: " << target_heading << " rad" << std::endl;
    std::cout << "    - Angle error: " << angle_error << " rad" << std::endl;
    std::cout << "    - Current yaw rate: " << m_current_yaw_rate << " rad/s" << std::endl;
    std::cout << "    - Desired yaw rate: " << desired_yaw_rate_degs << " deg/s" << std::endl;
    std::cout << "    - Rate error: " << rate_error_degs << " deg/s" << std::endl;
    std::cout << "    - Trim PID output: " << trim_pwm << " PWM" << std::endl;
    std::cout << "    - PWM: " << pwm << std::endl;
#endif

    rc_channels[m_fcbMain.getRCChannelsMapInfo().rcmap_yaw] = pwm;
  } else {
#ifdef DEBUG
    std::cout << "  - YAW Control (MAVLink): angle=" << m_target_yaw_angle << std::endl;
#endif
    // B7: CONDITION_YAW goes out once per target - repeating it every
    // cycle re-adds the angle and spins the drone. The target is already
    // resolved to an absolute heading, and the command takes degrees.
    if (yawCommandDue(m_yaw_command_sent)) {
      const double target_angle_deg = m_target_yaw_angle;
      const double turn_rate_deg =
          effectiveYawRateDeg(m_target_yaw_rate, m_default_yaw_rate);

      mavlinksdk::CMavlinkCommand::getInstance().setYawCondition(
          target_angle_deg, turn_rate_deg, m_is_clockwise, false);
      m_yaw_command_sent = true;
    }
  }
}

std::string CDEPilotYawControl::getEventContext() const {
  std::ostringstream oss;
  oss << "{"
      << "\"angle\":" << m_target_yaw_angle << ","
      << "\"rate\":" << effectiveYawRateDeg(m_target_yaw_rate, m_default_yaw_rate) << ","
      << "\"is_clockwise\":" << (m_is_clockwise ? "true" : "false") << ","
      << "\"is_relative\":" << (m_is_relative ? "true" : "false")
      << "}";
  return oss.str();
}

float CDEPilotYawControl::calculateDesiredYawRateDeg(double angle_error_rad) const {
  const double error = angle_error_rad * 180.0 / M_PI;
  const double p_gain = m_yaw_p;
  const double max_accel = m_yaw_max_accel;
  // B7: the requested rate is the limit; 0 falls back to the default
  const double max_rate = effectiveYawRateDeg(m_target_yaw_rate, m_default_yaw_rate);

  // GL-0404 C17: the whole yaw chain works in the degrees domain - the
  // desired rate stays in deg/s for the stick mapping and the trim PID
  const double desired_rate_deg = CAdvancedPIDController::sqrt_controller(
      error, p_gain, max_accel, max_rate);

  return static_cast<float>(desired_rate_deg);
}
