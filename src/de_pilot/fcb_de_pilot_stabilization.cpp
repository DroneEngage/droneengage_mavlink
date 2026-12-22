#include "fcb_de_pilot_stabilization.hpp"
#include "fcb_de_pilot_altitude_logic.hpp"
#include "fcb_de_pilot_fc_adapter.hpp"
#include "fcb_de_pilot_yaw_control.hpp"
#include "../de_common/de_databus/configFile.hpp"
#include "../de_common/helpers/colors.hpp"
#include "../de_common/helpers/helpers.hpp"
#include "../fcb_main.hpp"
#include "../de_common/de_databus/de_facade_base.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

using namespace de::fcb::depilot;

// Base class interface implementation
void CDEPilotStabilization::init() {
  // Read configuration parameters first
  readConfigParameters();

  // Initialize stabilization system
  m_active = false;
  m_phase = PHASE_IDLE;
  m_phase_start_time = get_time_usec_monotonic() / 1000;
  m_last_update_time = m_phase_start_time;
  m_generic_phase = static_cast<int>(m_phase);
}

void CDEPilotStabilization::update() { updateStabilization(); }

void CDEPilotStabilization::uninit() {
  stopStabilization();
  m_active = false;
  m_phase = PHASE_IDLE;
  m_generic_phase = static_cast<int>(m_phase);
}

bool CDEPilotStabilization::isCompleted() {
  if (m_stabilize_duration_ms == 0) {
    return true; // Infinite stabilization: always considered completed
  }
  
  if (m_phase != PHASE_STABILIZING) {
    return (m_phase == PHASE_COMPLETE);
  }
  
  uint64_t current_time = get_time_usec_monotonic() / 1000;
  const uint64_t elapsed_time = current_time - m_phase_start_time;
  
  // Log progress every 5 seconds for timed stabilization
  static uint64_t last_progress_log = 0;
  if (current_time - last_progress_log > 5000) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT 
              << "DEPILOT: Stabilization progress - " 
              << elapsed_time << "ms elapsed of " << m_stabilize_duration_ms << "ms"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    last_progress_log = current_time;
  }
  
  if (elapsed_time >= m_stabilize_duration_ms) {
    m_phase = PHASE_COMPLETE;
    m_generic_phase = static_cast<int>(m_phase);
    std::cout << _INFO_CONSOLE_BOLD_TEXT 
              << "DEPILOT: Stabilization duration completed after " 
              << elapsed_time << " ms (target: " << m_stabilize_duration_ms << " ms)"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    de::comm::CFacade_Base::getInstance().sendErrorMessage(
        std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
        ERROR_USER_DEFINED,
        ERROR_TYPE_ERROR_MODULE,
        NOTIFICATION_TYPE_INFO,
        "DE-Pilot: Stabilization completed");
    return true;
  }
  
  return false;
}

void CDEPilotStabilization::setPhase(int phase) {
  const StabilizationPhase old_phase = m_phase;
  m_generic_phase = phase;
  m_phase = static_cast<StabilizationPhase>(phase);
  m_phase_start_time = get_time_usec_monotonic() / 1000;
  
  std::cout << _INFO_CONSOLE_BOLD_TEXT 
            << "DEPILOT: Phase changed from " << old_phase 
            << " to " << m_phase 
            << _NORMAL_CONSOLE_TEXT_ << std::endl;
}

int CDEPilotStabilization::getPhase() const { return m_generic_phase; }

void CDEPilotStabilization::setActive(bool active) {
  const bool old_active = m_active;
  if (active) {
    if (!old_active && (m_phase == PHASE_IDLE || m_phase == PHASE_COMPLETE)) {
      startStabilization();
    }
    m_active = true;
    m_phase_start_time = get_time_usec_monotonic() / 1000;
    std::cout << _INFO_CONSOLE_BOLD_TEXT 
              << "DEPILOT: Stabilization activated (was " 
              << (old_active ? "active" : "inactive") << ")"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  } else {
    m_active = false;
    std::cout << _INFO_CONSOLE_BOLD_TEXT 
              << "DEPILOT: Stabilization deactivated"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }
}

bool CDEPilotStabilization::getActive() const { return m_active; }

void CDEPilotStabilization::readConfigParameters() {
}

void CDEPilotStabilization::reloadParametersIfConfigChanged() {
  readConfigParameters();
}

void CDEPilotStabilization::startWithParameter(double parameter) {
  startStabilization(static_cast<uint64_t>(parameter));
}

void CDEPilotStabilization::startStabilization() {
  startStabilization(0); // 0 = infinite stabilization
}

void CDEPilotStabilization::startStabilization(uint64_t duration_ms) {
  if (m_active) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT
              << "DEPILOT: Stabilization already in progress - resetting timer"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    // Reset timer and duration even if already active
    m_stabilize_duration_ms = duration_ms;
    m_phase = PHASE_STABILIZING;
    m_generic_phase = static_cast<int>(m_phase);
    m_phase_start_time = get_time_usec_monotonic() / 1000;
    m_last_update_time = m_phase_start_time;
    if (duration_ms == 0) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPILOT: Continuing stabilization (infinite)"
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
    } else {
      std::cout << _INFO_CONSOLE_BOLD_TEXT 
                << "DEPILOT: Reset stabilization duration to " 
                << duration_ms << " ms" << _NORMAL_CONSOLE_TEXT_ << std::endl;
    }
    return;
  }

  m_stabilize_duration_ms = duration_ms;
  if (duration_ms == 0) {
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPILOT: Starting stabilization"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
  } else {
    std::cout << _INFO_CONSOLE_BOLD_TEXT 
              << "DEPILOT: Starting stabilization with minimum duration " 
              << duration_ms << " ms" << _NORMAL_CONSOLE_TEXT_ << std::endl;
  }

  de::comm::CFacade_Base::getInstance().sendErrorMessage(
      std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
      ERROR_USER_DEFINED,
      ERROR_TYPE_ERROR_MODULE,
      NOTIFICATION_TYPE_INFO,
      "DE-Pilot: Stabilization started");

  m_active = true;
  m_phase = PHASE_STABILIZING;
  m_generic_phase = static_cast<int>(m_phase);
  m_phase_start_time = get_time_usec_monotonic() / 1000;
  m_last_update_time = m_phase_start_time;
  m_arm_wait_start_time = 0;
  m_arm_wait_log_time_us = 0;
  m_arm_wait_warning_sent = false;
}

void CDEPilotStabilization::updateStabilization() {
  if (m_phase == PHASE_IDLE || m_phase == PHASE_COMPLETE) {
    return;
  }

  const ANDRUAV_VEHICLE_INFO &vehicle_info = m_fcbMain.getAndruavVehicleInfo();
  const uint64_t now = get_time_usec_monotonic();

  if (!vehicle_info.is_armed) {
    if (armWaitConsoleLogDue(now, m_arm_wait_log_time_us)) {
      std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPILOT: Waiting for arm..."
                << _NORMAL_CONSOLE_TEXT_ << std::endl;
      m_arm_wait_log_time_us = now;
    }

    // Send one warning when this wait episode passes 10 seconds
    if (m_arm_wait_start_time == 0) {
      m_arm_wait_start_time = now;
    } else if (!m_arm_wait_warning_sent && armWaitWarnDue(now, m_arm_wait_start_time)) { // 10 seconds
      de::comm::CFacade_Base::getInstance().sendErrorMessage(
          std::string(ANDRUAV_PROTOCOL_SENDER_ALL),
          ERROR_USER_DEFINED,
          ERROR_TYPE_ERROR_MODULE,
          NOTIFICATION_TYPE_WARNING,
          "DE-Pilot: Stabilization waiting for arm - drone may not be armed");
      m_arm_wait_warning_sent = true;
    }
#ifdef DE_BETAFLIGHT
    fcPilotAdapter().sendAttitudeDemand(neutralFCAttitudeDemand());
#endif
    return;
  }

  // Armed again - reset the arm-wait timer (B12: the old else branch
  // reset a leaked heap variable, not the timer)
  m_arm_wait_start_time = 0;
  m_arm_wait_log_time_us = 0;
  m_arm_wait_warning_sent = false;

  
  switch (m_phase) {
  case PHASE_STABILIZING: {
#ifdef DEBUG    
  const FCAdapterFeedback feedback = fcPilotAdapter().readFeedback();
  
    std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPILOT: Stabilizing altitude"
              << _NORMAL_CONSOLE_TEXT_ << std::endl;
    std::cout << "  - Current flight mode: " << vehicle_info.flying_mode
              << std::endl;
    if (feedback.altitude_m.valid) {
      std::cout << "  - Current altitude: " << feedback.altitude_m.value << "m"
                << std::endl;
    } else {
      std::cout << "  - Current altitude: unavailable or stale"
                << std::endl;
    }
#endif
    // Update YAW control service
    CDEPilotYawControl::getInstance().updateYawControl();

    // In ALT-HOLD mode, send a neutral demand to stop climbing/descending
    if (vehicle_info.flying_mode != VEHICLE_MODE_GUIDED &&
        vehicle_info.flying_mode != VEHICLE_MODE_BRAKE) {
#ifdef DEBUG          
      std::cout << "  - ALT-HOLD mode: Sending a neutral demand to maintain "
                   "altitude"
                << std::endl;
#endif
      FCAttitudeDemand demand = neutralFCAttitudeDemand();

      // Apply YAW control from service. The adapter owns the stick
      // conversion and the small yaw trim loop.
      CDEPilotYawControl::getInstance().applyYawToAttitudeDemand(
          &demand, vehicle_info.flying_mode);

      fcPilotAdapter().sendAttitudeDemand(demand);
    } else {
#ifdef DEBUG      
      std::cout << "  - GUIDED mode: Flight controller handles stabilization"
                << std::endl;
#endif
      // Apply YAW control from service. The adapter handles guided targets.
      CDEPilotYawControl::getInstance().applyYawToAttitudeDemand(nullptr, vehicle_info.flying_mode);
    }

    m_last_update_time = now;

    // Stabilization runs indefinitely - no timeout
    // It will continue sending the neutral demand to maintain altitude
    // until manually stopped or switched to another operation
  } break;

  default:
    break;
  }
}

void CDEPilotStabilization::stopStabilization() {
  std::cout << _INFO_CONSOLE_BOLD_TEXT << "DEPILOT: Stopping stabilization"
            << _NORMAL_CONSOLE_TEXT_ << std::endl;

  m_active = false;
  setPhase(PHASE_COMPLETE);
}

bool CDEPilotStabilization::isStabilizationActive() const {
  return m_phase != PHASE_IDLE && m_phase != PHASE_COMPLETE;
}

