#include "fcb_de_pilot_yaw_control.hpp"
#include "fcb_de_pilot_yaw_logic.hpp"
#include "fcb_de_pilot_fc_adapter.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../fcb_main.hpp"
#include "../de_common/de_databus/de_facade_base.hpp"
#include <sstream>
#include <algorithm>
#include <cmath>
#include <iostream>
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

  m_current_yaw_rate = 0.0;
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
  fcPilotAdapter().resetYawLoop();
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
      if (stabilization_config.contains("yaw_max_accel")) {
        m_yaw_max_accel = stabilization_config["yaw_max_accel"].get<double>();
      }
      if (stabilization_config.contains("yaw_deadband")) {
        m_yaw_deadband = stabilization_config["yaw_deadband"].get<double>();
      }

    }
  }
}

void CDEPilotYawControl::reloadParametersIfConfigChanged() {
  readConfigParameters();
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
  } else {
    m_phase = PHASE_IDLE;
    std::cout << _INFO_CONSOLE_BOLD_TEXT 
              << "DEPilotYawControl: Yaw control deactivated"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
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
    const FCAdapterFeedback feedback = fcPilotAdapter().readFeedback();
    if (!feedback.yaw_rad.valid) {
      de::comm::CFacade_Base::getInstance().sendErrorMessage(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
          ERROR_USER_DEFINED,
          ERROR_TYPE_ERROR_MODULE,
          NOTIFICATION_TYPE_WARNING,
          "DE-Pilot: Relative yaw request rejected - yaw feedback unavailable or stale");
      return;
    }
    heading_at_request_deg = wrapAngleRad(feedback.yaw_rad.value) * 180.0 / M_PI;
  }
  m_target_yaw_angle = resolveYawTargetDeg(angle, heading_at_request_deg,
                                           is_clockwise, is_relative);
  m_target_yaw_rate = rate; // B7: the requested rate is the limit
  m_is_clockwise = is_clockwise;
  m_is_relative = is_relative;
  m_yaw_command_sent = false; // B7: new target - send CONDITION_YAW once
  fcPilotAdapter().resetYawLoop();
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
  fcPilotAdapter().resetYawLoop();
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

  const FCAdapterFeedback feedback = fcPilotAdapter().readFeedback();
  if (!feedback.yaw_rad.valid || !feedback.yaw_rate_rads.valid) {
    return;
  }

  double current_heading = feedback.yaw_rad.value;

  while (current_heading < 0)
    current_heading += 2 * M_PI;
  while (current_heading >= 2 * M_PI)
    current_heading -= 2 * M_PI;

  // The yaw rate comes from the adapter feedback in rad/s clockwise,
  // not from a heading difference every 0.2 s.
  m_current_yaw_rate = feedback.yaw_rate_rads.value;

  // B6: arrival inside the heading deadband completes the yaw task. The
  // pending flag must clear here; otherwise a queued operation without yaw
  // support (Land/IDLE) waits forever.
  const double target_heading = wrapAngleRad(m_target_yaw_angle * M_PI / 180.0);
  const double angle_error = angleErrorRad(target_heading - wrapAngleRad(feedback.yaw_rad.value));
  if (yawTargetReached(angle_error, m_yaw_deadband)) {
    m_yaw_control_enabled = false;
    m_active = false;
    m_phase = PHASE_COMPLETE;
    m_generic_phase = static_cast<int>(m_phase);
    fcPilotAdapter().resetYawLoop();
    setTaskState(DEPILOT_TASK_STATE::COMPLETED);

    std::cout << _SUCCESS_CONSOLE_TEXT_
              << "DEPilotYawControl: Yaw target reached"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    return;
  }

#ifdef DEBUG
  // Log yaw control progress at most once every 5 seconds
  const uint64_t now = get_time_usec_monotonic();
  static uint64_t last_yaw_progress_log = 0;
  if (now - last_yaw_progress_log > 5000000) { // 5 seconds
    std::cout << _INFO_CONSOLE_BOLD_TEXT 
              << "DEPilotYawControl: Active - target: " << m_target_yaw_angle 
              << "°, current: " << (current_heading * 180.0 / M_PI) 
              << "°, rate: " << (m_current_yaw_rate * 180.0 / M_PI) << "°/s"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    last_yaw_progress_log = now;
  }
#endif

  m_last_update_time = get_time_usec_monotonic() / 1000;
}

void CDEPilotYawControl::applyYawToAttitudeDemand(FCAttitudeDemand *demand, int flying_mode) {
  if (!m_yaw_control_enabled) {
    return;
  }


  if (flying_mode != VEHICLE_MODE_GUIDED && flying_mode != VEHICLE_MODE_BRAKE) {
    if (demand == nullptr) return;

    const FCAdapterFeedback feedback = fcPilotAdapter().readFeedback();
    if (!feedback.yaw_rad.valid) {
      demand->yaw_rate_degs = 0.0;
      demand->close_yaw_loop = false;
      return;
    }

    const double current_heading = wrapAngleRad(feedback.yaw_rad.value);

    // B7: m_target_yaw_angle is already the resolved absolute heading -
    // a relative request was folded into it in setYawTarget.
    const double target_heading = wrapAngleRad(m_target_yaw_angle * M_PI / 180.0);

    const double angle_error = angleErrorRad(target_heading - current_heading);

    // Check if within deadband - if so, send neutral and let the flight
    // controller stabilize. The adapter clears its trim state because
    // close_yaw_loop is false.
    if (std::abs(angle_error) < m_yaw_deadband) {
      demand->yaw_rate_degs = 0.0;
      demand->close_yaw_loop = false;
#ifdef DEBUG
      std::cout << "  - YAW Control (attitude demand): WITHIN DEADBAND - Neutral" << std::endl;
#endif
    } else {
      // GL-0404 C16/C17: the sqrt_controller desired yaw rate is the
      // physical demand at the adapter boundary. The adapter owns the
      // controller-specific stick conversion and the small trim loop.
      demand->yaw_rate_degs = calculateDesiredYawRateDeg(angle_error);
      demand->close_yaw_loop = true;
    }

#ifdef DEBUG
    std::cout << "  - YAW Control (attitude demand):" << std::endl;
    std::cout << "    - Current heading: " << current_heading << " rad" << std::endl;
    std::cout << "    - Target heading: " << target_heading << " rad" << std::endl;
    std::cout << "    - Angle error: " << angle_error << " rad" << std::endl;
    std::cout << "    - Current yaw rate: " << m_current_yaw_rate << " rad/s" << std::endl;
    std::cout << "    - Desired yaw rate: " << demand->yaw_rate_degs << " deg/s" << std::endl;
#endif
  } else {
#ifdef DEBUG
    std::cout << "  - YAW Control (guided target): angle=" << m_target_yaw_angle << std::endl;
#endif
    // B7: the absolute-heading command goes out once per target. The
    // adapter decides whether its controller supports that capability.
    if (yawCommandDue(m_yaw_command_sent)) {
      const double target_angle_deg = m_target_yaw_angle;
      const double turn_rate_deg =
          effectiveYawRateDeg(m_target_yaw_rate, m_default_yaw_rate);

      if (fcPilotAdapter().sendGuidedYawTarget(
              target_angle_deg, turn_rate_deg, m_is_clockwise)) {
        m_yaw_command_sent = true;
      }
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
  // desired rate stays in deg/s at the flight-controller adapter boundary
  const double desired_rate_deg = CAdvancedPIDController::sqrt_controller(
      error, p_gain, max_accel, max_rate);

  return static_cast<float>(desired_rate_deg);
}
